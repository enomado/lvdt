//! Shared host/ARM acquisition and readout path. No external wiring switches.

use crate::agc::{
    self,
    Agc,
    GainControl,
};
use crate::iq::{
    Accumulator,
    DemodulatedSample,
    REFERENCE_MAGNITUDE,
    WindowEnergy,
    channel_quality,
    demodulate_block,
};
use crate::lut::IQ_AMPLITUDE;
use crate::measurement::{
    AmplifiedMidpoint,
    ConfigurationError,
    DiagnosticEvidence,
    ElectricalReading,
    ExcitationEvidence,
    InputChannel,
    InputFault,
    MeasuredWindow,
    Measurement,
    MeasurementError,
    MidpointInputs,
    MidpointNormalization,
    PeakVolts,
    PhaseCalibration,
    Polarity,
    Readout,
    SensorIntegrity,
    SeparateReading,
    VoltsPerAdcCount,
};
use crate::mechanical_scale::{
    MechanicalScale,
    Micrometers,
    PositionUnavailable,
};
use crate::pga::PgaGain;
use crate::readout_config::{
    SEPARATE_VOLTS_PER_COUNT,
    separate_readout,
};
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
    pga_scales:    Option<[[VoltsPerAdcCount; 6]; 2]>,
}

impl MidpointProfile {
    pub fn new(inputs: MidpointInputs, normalization: MidpointNormalization, polarity: Polarity) -> Self {
        Self {
            inputs,
            normalization,
            polarity,
            phases: [[None; 6]; 6],
            pga_scales: None,
        }
    }

    /// Calibrate off-null through MidpointInputs, or supply an independently
    /// established phase. Do not infer phase from the current midpoint sample.
    pub fn set_phase(&mut self, a: PgaGain, b: PgaGain, phase: PhaseCalibration) {
        self.phases[a.as_bits() as usize][b.as_bits() as usize] = Some(phase);
    }

    /// Scales in `PgaGain::ALL` order, with the base volts/count multiplied
    /// by nominal/actual PGA. The readout divides by nominal PGA as usual,
    /// removing actual PGA from both the fundamental and the RMS residual.
    pub fn set_pga_scales(
        &mut self,
        a: [VoltsPerAdcCount; 6],
        b: [VoltsPerAdcCount; 6],
    ) -> Result<(), ConfigurationError> {
        for (index, gain) in PgaGain::ALL.into_iter().enumerate() {
            for scale in [a[index], b[index]] {
                if !scale.0.is_finite() || scale.0 / f32::from(gain.as_num()) <= 0.0 {
                    return Err(ConfigurationError::InvalidScale);
                }
            }
        }
        self.pga_scales = Some([a, b]);
        Ok(())
    }

    pub fn normalization(&self) -> MidpointNormalization {
        self.normalization
    }

    fn readout(&self, window: &MeasuredWindow) -> Result<Readout, ReadoutError> {
        let a = window.gain_a.as_bits() as usize;
        let b = window.gain_b.as_bits() as usize;
        let phase = self.phases[a][b].ok_or(ReadoutError::PhaseUncalibrated)?;
        let inputs = match &self.pga_scales {
            Some([scales_a, scales_b]) => self.inputs.with_pga_scales(scales_a[a], scales_b[b]),
            None => self.inputs,
        };
        Ok(Readout::Midpoint(AmplifiedMidpoint::new(
            inputs,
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
    /// Shared decision for publishing a numerical reading from this window.
    pub reading: Result<Measurement, ReadoutError>,
    /// Energy split for the acquired ADC periods, including rejected readings.
    pub energy:  WindowEnergy,
}

impl ReadoutFrame {
    /// Position of the published reading under the board's mechanical
    /// scale, the same conversion as `adc-replay --mechanical`. Software
    /// f64 bisection, a few tens of thousands of instructions on the
    /// Cortex-M4F: call it from the frame's consumers, not the DMA handler.
    pub fn position(&self, scale: &MechanicalScale) -> Result<Micrometers, PositionUnavailable> {
        match self.reading {
            Ok(measurement) => scale.locate(measurement.electrical),
            Err(_) => Err(PositionUnavailable::NoReading),
        }
    }
}

// The original Position floor was 1e6 for the sum of gain-corrected IQ
// magnitudes. Convert it to the nominal input scale of SeparateReading.
const SEPARATE_MIN_COMBINED_PEAK: PeakVolts =
    PeakVolts(1.0e6 * (SEPARATE_VOLTS_PER_COUNT.0 * (IQ_AMPLITUDE as f32 / REFERENCE_MAGNITUDE)));

/// 64 coherent DMA periods (25.6 ms at 2.5 kHz excitation).
pub const SMOOTHING_BLOCKS: u32 = 64;

/// Two blocks cover the half-buffer already in flight when PGA is written and
/// a possibly pending completed half. This assumes interrupts serviced within
/// one DMA period; sampling rejects a missed half or transfer error.
/// This is acquisition quarantine, separate from the AGC decision lockout.
pub(crate) const TRANSITION_BLOCKS: u8 = 2;

#[derive(Debug)]
pub struct MixedGainOutsideQuarantine;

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
        Self {
            blocks_per_window,
            midpoint,
            separate: separate_readout(),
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
                    .as_ref()
                    .ok_or(ReadoutError::MidpointSetup)
                    .and_then(|profile| profile.readout(&window))
            }
        };
        let reading = readout.and_then(|config| {
            let measurement = config
                .measure(&window, evidence)
                .map_err(ReadoutError::Measurement)?;
            if let ElectricalReading::Separate(reading) = measurement.electrical {
                qualify_separate(&window, reading)?;
            }
            Ok(measurement)
        });
        ReadoutFrame {
            mode: self.mode,
            window,
            reading,
            energy: WindowEnergy::default(),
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
                let Some(gains) = self.prepare_dma_block(pga, mode) else {
                    return DmaEvent::Idle;
                };
                let sample = demodulate_block(block, self.dma_sequence);
                match self.accumulate_block(sample, gains, pga, evidence) {
                    Some(frame) => DmaEvent::Ready(frame),
                    None => DmaEvent::Idle,
                }
            }
        }
    }

    /// Replay a complete DMA period acquired across PGA settings. The supplied
    /// pair is the settled setting for the transition, as on the live path.
    pub fn discard_mixed_dma_block(
        &mut self,
        pga: &impl GainControl,
        mode: ReadoutMode,
    ) -> Result<(), MixedGainOutsideQuarantine> {
        if self.prepare_dma_block(pga, mode).is_some() {
            self.invalidate();
            return Err(MixedGainOutsideQuarantine);
        }
        Ok(())
    }

    fn prepare_dma_block(&mut self, pga: &impl GainControl, mode: ReadoutMode) -> Option<(PgaGain, PgaGain)> {
        // Quarantine still consumes a successfully acquired period.
        self.dma_sequence = self.dma_sequence.wrapping_add(1);
        self.select_mode(mode);
        self.prepare_block(pga)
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
        let gains = self.prepare_block(pga)?;
        self.accumulate_block(sample, gains, pga, evidence)
    }

    /// Capture the acquired gains and consume one period of any quarantine.
    fn prepare_block(&mut self, pga: &impl GainControl) -> Option<(PgaGain, PgaGain)> {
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
        Some(gains)
    }

    fn accumulate_block<G: GainControl>(
        &mut self,
        sample: DemodulatedSample,
        gains: (PgaGain, PgaGain),
        pga: &mut G,
        evidence: DiagnosticEvidence,
    ) -> Option<ReadoutFrame> {
        self.accum.push(&sample);
        self.evidence = Some(match self.evidence {
            None => evidence,
            Some(previous) => merge_evidence(previous, evidence),
        });
        if self.accum.count() < self.blocks_per_window {
            return None;
        }
        let energy = self.accum.energy_fractions();
        let average = self.accum.drain_average(sample.sequence);
        let evidence = self.evidence.take().expect("nonempty window has evidence");
        let frame = self.window_frame(average, energy, gains, evidence);
        let changed = if pga.allows_automatic_gain() {
            tick_agc(self.mode, self.midpoint.is_some(), &mut self.agc, &average, pga)
        } else {
            (false, false)
        };
        if changed.0 || changed.1 {
            self.invalidate();
            self.gains = Some((pga.gain_a(), pga.gain_b()));
        }
        Some(frame)
    }

    fn window_frame(
        &self,
        average: DemodulatedSample,
        energy: WindowEnergy,
        gains: (PgaGain, PgaGain),
        evidence: DiagnosticEvidence,
    ) -> ReadoutFrame {
        let window = MeasuredWindow {
            sample: average,
            gain_a: gains.0,
            gain_b: gains.1,
        };
        let mut frame = self.measure_window(window, evidence);
        frame.energy = energy;
        frame
    }

    /// Frame of one complete window in the selected mode, as `push_dma`
    /// publishes it once `blocks_per_window` blocks acquired at `gains`
    /// follow the quarantine. `sequence` numbers the last block. The host
    /// recomputes a window the board reported from the recorded blocks;
    /// the window state, quarantine and AGC of this controller stay as
    /// they are.
    pub fn measure_blocks<'a>(
        &self,
        blocks: impl IntoIterator<Item = &'a AdcSampleBuffer>,
        sequence: u32,
        gains: (PgaGain, PgaGain),
        evidence: DiagnosticEvidence,
    ) -> ReadoutFrame {
        let mut accum = Accumulator::new();
        for block in blocks {
            accum.push(&demodulate_block(block, sequence));
        }
        assert_eq!(
            accum.count(),
            self.blocks_per_window,
            "window takes blocks_per_window blocks"
        );
        let energy = accum.energy_fractions();
        let average = accum.drain_average(sequence);
        self.window_frame(average, energy, gains, evidence)
    }

    /// PGA pair the AGC of this mode writes after the window of `frame`
    /// when it starts the window in state `agc`, or the window's own pair
    /// when it holds. Separate steps both inputs together, Midpoint with a
    /// profile steps each one, Midpoint without a profile keeps its gains.
    /// The host predicts the board's next pair from a recomputed window.
    pub fn next_gains(&self, mut agc: Agc, frame: &ReadoutFrame) -> (PgaGain, PgaGain) {
        let mut pga = PlannedPga(frame.window.gain_a, frame.window.gain_b);
        tick_agc(
            self.mode,
            self.midpoint.is_some(),
            &mut agc,
            &frame.window.sample,
            &mut pga,
        );
        (pga.0, pga.1)
    }
}

/// The AGC step of `push`: one decision per complete window.
fn tick_agc(
    mode: ReadoutMode,
    has_midpoint: bool,
    agc: &mut Agc,
    average: &DemodulatedSample,
    pga: &mut impl GainControl,
) -> (bool, bool) {
    match mode {
        ReadoutMode::Separate => agc::tick(agc, average, pga),
        ReadoutMode::Midpoint if has_midpoint => agc::tick_independent(agc, average, pga),
        ReadoutMode::Midpoint => (false, false),
    }
}

/// PGA pair that `next_gains` lets the AGC write.
struct PlannedPga(PgaGain, PgaGain);

impl GainControl for PlannedPga {
    fn gain_a(&self) -> PgaGain {
        self.0
    }

    fn gain_b(&self) -> PgaGain {
        self.1
    }

    fn set_gain_a(&mut self, gain: PgaGain) {
        self.0 = gain;
    }

    fn set_gain_b(&mut self, gain: PgaGain) {
        self.1 = gain;
    }
}

fn qualify_separate(window: &MeasuredWindow, reading: SeparateReading) -> Result<(), ReadoutError> {
    let sample = &window.sample;
    for (channel, iq, stats) in [
        (InputChannel::A, sample.a, sample.stats_a),
        (InputChannel::B, sample.b, sample.stats_b),
    ] {
        // The calibrated observation has already rejected clipping. Separate
        // also requires a minimum ADC fundamental and relative signal purity.
        let quality = channel_quality(iq, stats);
        let fault = if quality.low_signal {
            InputFault::LowFundamental
        } else if quality.distortion {
            InputFault::ExcessDistortion
        } else {
            continue;
        };
        return Err(ReadoutError::Measurement(MeasurementError::Input {
            channel,
            fault,
        }));
    }
    if reading.first_peak.0 + reading.second_peak.0 <= SEPARATE_MIN_COMBINED_PEAK.0 {
        return Err(ReadoutError::Measurement(MeasurementError::LowCombinedAmplitude));
    }
    Ok(())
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
