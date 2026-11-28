//! Shared host/ARM acquisition and readout path. No external wiring switches.

use crate::agc::{
    self,
    Agc,
    GainControl,
};
use crate::iq::{
    Accumulator,
    DemodulatedSample,
    demodulate_block,
};
use crate::measurement::{
    AmplifiedMidpoint,
    DiagnosticEvidence,
    ExcitationEvidence,
    InputCalibration,
    InputChannel,
    MeasuredWindow,
    Measurement,
    MeasurementError,
    MidpointInputs,
    MidpointNormalization,
    PeakVolts,
    PhaseCalibration,
    Polarity,
    Readout,
    RmsVolts,
    SensorIntegrity,
    SeparateSecondaries,
    SignalLimits,
    VoltsPerAdcCount,
};
use crate::pga::PgaGain;
use crate::sampling::{
    AdcSampleBuffer,
    DmaEvent,
};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ReadoutMode {
    #[default]
    Separate,
    Midpoint,
}

impl ReadoutMode {
    pub fn toggled(self) -> Self {
        match self {
            Self::Separate => Self::Midpoint,
            Self::Midpoint => Self::Separate,
        }
    }
}

/// A profile declares an independently measured excitation route and calibrated
/// input scales/limits. It must not be populated from a guessed board pinmap.
/// Each gain pair needs its own phase calibration; absence is a real setup state.
#[derive(Clone, Copy, Debug)]
pub struct MidpointProfile {
    inputs:        MidpointInputs,
    normalization: MidpointNormalization,
    polarity:      Polarity,
    phases:        [[Option<PhaseCalibration>; 6]; 6],
}

impl MidpointProfile {
    pub fn new(inputs: MidpointInputs, normalization: MidpointNormalization, polarity: Polarity) -> Self {
        Self {
            inputs,
            normalization,
            polarity,
            phases: [[None; 6]; 6],
        }
    }

    /// Calibrate off-null through MidpointInputs, or supply an independently
    /// established phase. Do not infer phase from the current midpoint sample.
    pub fn set_phase(&mut self, a: PgaGain, b: PgaGain, phase: PhaseCalibration) {
        self.phases[a.as_bits() as usize][b.as_bits() as usize] = Some(phase);
    }

    fn readout(self, window: &MeasuredWindow) -> Result<Readout, ReadoutError> {
        let phase = self.phases[window.gain_a.as_bits() as usize][window.gain_b.as_bits() as usize]
            .ok_or(ReadoutError::PhaseUncalibrated)?;
        Ok(Readout::Midpoint(AmplifiedMidpoint::new(
            self.inputs,
            phase,
            self.polarity,
            self.normalization,
        )))
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ReadoutError {
    MidpointSetup,
    PhaseUncalibrated,
    Measurement(MeasurementError),
}

#[derive(Clone, Copy, Debug)]
pub struct ReadoutFrame {
    pub mode:    ReadoutMode,
    pub window:  MeasuredWindow,
    pub reading: Result<Measurement, ReadoutError>,
}

/// 64 coherent DMA periods (25.6 ms at 2.5 kHz excitation).
pub const SMOOTHING_BLOCKS: u32 = 64;

/// Two blocks cover the half-buffer already in flight when PGA is written and
/// a possibly pending completed half. This assumes interrupts serviced within
/// one DMA period; sampling rejects a missed half or transfer error.
/// This is acquisition quarantine, separate from the AGC decision lockout.
const TRANSITION_BLOCKS: u8 = 2;

pub struct Firmware {
    blocks_per_window: u32,
    mode:              ReadoutMode,
    midpoint:          Option<MidpointProfile>,
    separate:          Readout,
    accum:             Accumulator,
    agc:               Agc,
    dma_sequence:      u32,
    gains:             Option<(PgaGain, PgaGain)>,
    discard:           u8,
    evidence:          Option<DiagnosticEvidence>,
}

impl Firmware {
    pub fn new(blocks_per_window: u32, midpoint: Option<MidpointProfile>) -> Self {
        assert!(blocks_per_window > 0);
        // Separate ratio cancels this common nominal ADC scale. These are not
        // measured board voltages; no mechanical calibration is implied.
        let input = |channel| {
            InputCalibration::new(channel, VoltsPerAdcCount(3.3 / 4096.0), Polarity::Normal).unwrap()
        };
        let limits = SignalLimits::new(PeakVolts(0.000001), RmsVolts(3.3)).unwrap();
        let separate = Readout::Separate(
            SeparateSecondaries::new(
                input(InputChannel::A),
                input(InputChannel::B),
                limits,
                limits,
                Polarity::Normal,
            )
            .unwrap(),
        );
        Self {
            blocks_per_window,
            midpoint,
            separate,
            mode: ReadoutMode::Separate,
            accum: Accumulator::new(),
            agc: Agc::new(),
            dma_sequence: 0,
            gains: None,
            discard: TRANSITION_BLOCKS,
            evidence: None,
        }
    }

    pub fn mode(&self) -> ReadoutMode {
        self.mode
    }

    pub fn select_mode(&mut self, mode: ReadoutMode) {
        if self.mode != mode {
            self.mode = mode;
            self.agc = Agc::new();
            self.invalidate();
        }
    }

    /// Call on a lost/uncertain DMA block; partial coherent windows cannot
    /// survive missing samples or an unknown acquisition gain.
    pub fn invalidate(&mut self) {
        self.accum = Accumulator::new();
        self.evidence = None;
        self.discard = TRANSITION_BLOCKS;
    }

    pub fn measure_window(&self, window: MeasuredWindow, evidence: DiagnosticEvidence) -> ReadoutFrame {
        let readout = match self.mode {
            ReadoutMode::Separate => Ok(self.separate),
            ReadoutMode::Midpoint => {
                self.midpoint
                    .ok_or(ReadoutError::MidpointSetup)
                    .and_then(|profile| profile.readout(&window))
            }
        };
        let reading = readout.and_then(|config| {
            config
                .measure(&window, evidence)
                .map_err(ReadoutError::Measurement)
        });
        ReadoutFrame {
            mode: self.mode,
            window,
            reading,
        }
    }

    /// Handle a checked DMA copy. A loss invalidates both the partial window
    /// here and the caller's latest frame. Idle leaves the latest frame intact.
    pub fn push_dma<G: GainControl>(
        &mut self,
        event: DmaEvent<&AdcSampleBuffer>,
        pga: &mut G,
        mode: ReadoutMode,
        evidence: DiagnosticEvidence,
    ) -> DmaEvent<ReadoutFrame> {
        match event {
            DmaEvent::Idle => DmaEvent::Idle,
            DmaEvent::Lost(reason) => {
                self.invalidate();
                DmaEvent::Lost(reason)
            }
            DmaEvent::Ready(block) => {
                self.dma_sequence = self.dma_sequence.wrapping_add(1);
                let sample = demodulate_block(block, self.dma_sequence);
                self.select_mode(mode);
                match self.push(sample, pga, evidence) {
                    Some(frame) => DmaEvent::Ready(frame),
                    None => DmaEvent::Idle,
                }
            }
        }
    }

    /// Input is a complete coherent DMA period. Only this controller changes
    /// PGA. The returned frame owns acquired gains, even if AGC just changed
    /// the hardware. No caller should pair it with current/next PGA settings.
    pub fn push<G: GainControl>(
        &mut self,
        sample: DemodulatedSample,
        pga: &mut G,
        evidence: DiagnosticEvidence,
    ) -> Option<ReadoutFrame> {
        let gains = (pga.gain_a(), pga.gain_b());
        if self.gains.is_some_and(|previous| previous != gains) {
            self.invalidate();
            self.agc = Agc::new();
        }
        self.gains = Some(gains);
        if self.discard > 0 {
            self.discard -= 1;
            return None;
        }
        self.accum.push(&sample);
        self.evidence = Some(match self.evidence {
            None => evidence,
            Some(previous) => merge_evidence(previous, evidence),
        });
        if self.accum.count() < self.blocks_per_window {
            return None;
        }
        let window = MeasuredWindow {
            sample: self.accum.drain_average(sample.sequence),
            gain_a: gains.0,
            gain_b: gains.1,
        };
        let evidence = self.evidence.take().expect("nonempty window has evidence");
        let frame = self.measure_window(window, evidence);
        let changed = match (self.mode, pga.allows_automatic_gain()) {
            (ReadoutMode::Separate, true) => agc::tick(&mut self.agc, &window.sample, pga),
            (ReadoutMode::Midpoint, true) if self.midpoint.is_some() => {
                agc::tick_independent(&mut self.agc, &window.sample, pga)
            }
            _ => (false, false),
        };
        if changed.0 || changed.1 {
            self.invalidate();
            self.gains = Some((pga.gain_a(), pga.gain_b()));
        }
        Some(frame)
    }
}

/// Faults persist for the whole window; successful evidence must cover every
/// constituent block. No independent proof is synthesized for an empty window.
fn merge_evidence(a: DiagnosticEvidence, b: DiagnosticEvidence) -> DiagnosticEvidence {
    let excitation = match (a.excitation, b.excitation) {
        (ExcitationEvidence::Absent, _) | (_, ExcitationEvidence::Absent) => ExcitationEvidence::Absent,
        (ExcitationEvidence::Unverified, _) | (_, ExcitationEvidence::Unverified) => {
            ExcitationEvidence::Unverified
        }
        _ => ExcitationEvidence::Present,
    };
    let sensor = match (a.sensor, b.sensor) {
        (SensorIntegrity::Fault, _) | (_, SensorIntegrity::Fault) => SensorIntegrity::Fault,
        (SensorIntegrity::Unverified, _) | (_, SensorIntegrity::Unverified) => SensorIntegrity::Unverified,
        _ => SensorIntegrity::Confirmed,
    };
    DiagnosticEvidence { excitation, sensor }
}
