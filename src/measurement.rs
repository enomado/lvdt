//! Electrical readout contracts; no pin routing, switching, AGC or mechanical scale.
//!
//! IQ uses the firmware sine/cosine basis: positive Q leads positive I.
//! Voltages below are fundamental **peak** amplitudes at the declared input
//! reference plane, before the PGA and any fixed gain included in its calibration.

use crate::iq::{
    ChannelStats,
    DemodulatedSample,
    Iq,
    REFERENCE_MAGNITUDE,
};
use crate::lut::{
    IQ_AMPLITUDE,
    LUT_LEN,
};
use crate::pga::PgaGain;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PeakVolts(pub f32);

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RmsVolts(pub f32);

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VoltsPerAdcCount(pub f32);

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Radians(pub f32);

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ratio(pub f32);

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum InputChannel {
    A,
    B,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Polarity {
    Normal,
    Inverted,
}

impl Polarity {
    fn sign(self) -> f32 {
        match self {
            Self::Normal => 1.0,
            Self::Inverted => -1.0,
        }
    }
}

/// Gain must describe the acquired window, not the next AGC setting.
/// All constituent blocks must have the same gains and coherent LUT phase;
/// discard transition blocks and drain/reset the accumulator at a gain change.
#[derive(Clone, Copy, Debug)]
pub struct MeasuredWindow {
    pub sample: DemodulatedSample,
    pub gain_a: PgaGain,
    pub gain_b: PgaGain,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ConfigurationError {
    InvalidScale,
    InvalidLimit,
    InvalidPhase,
    SameInput,
}

/// `volts_per_count` includes ADC volts/count divided by any fixed analog
/// gain or monitor divider. Dynamic PGA gain is removed separately per window.
/// Polarity defines the positive voltage terminals, not winding connectivity.
#[derive(Clone, Copy, Debug)]
pub struct InputCalibration {
    channel:         InputChannel,
    volts_per_count: VoltsPerAdcCount,
    polarity:        Polarity,
}

impl InputCalibration {
    pub fn new(
        channel: InputChannel,
        volts_per_count: VoltsPerAdcCount,
        polarity: Polarity,
    ) -> Result<Self, ConfigurationError> {
        if !positive_finite(volts_per_count.0) {
            return Err(ConfigurationError::InvalidScale);
        }
        Ok(Self {
            channel,
            volts_per_count,
            polarity,
        })
    }

    fn observe(self, window: &MeasuredWindow) -> Result<Observation, MeasurementError> {
        let (iq, stats, gain) = match self.channel {
            InputChannel::A => (window.sample.a, window.sample.stats_a, window.gain_a),
            InputChannel::B => (window.sample.b, window.sample.stats_b, window.gain_b),
        };
        let fault = |fault| {
            MeasurementError::Input {
                channel: self.channel,
                fault,
            }
        };
        if stats.sat_count > 0 {
            return Err(fault(InputFault::Clipping));
        }
        if stats.sq_sum < 0 || stats.abs_sum < 0 {
            return Err(fault(InputFault::InvalidStatistics));
        }
        let input_scale = self.volts_per_count.0 / gain.as_num() as f32;
        // Exact LUT projection normalization: a sampled copy of the integer
        // sine LUT yields IQ_AMPLITUDE counts peak, including LUT rounding.
        let scale = input_scale * (IQ_AMPLITUDE as f32 / REFERENCE_MAGNITUDE) * self.polarity.sign();
        let voltage = VoltageIq {
            in_phase:   PeakVolts(iq.i as f32 * scale),
            quadrature: PeakVolts(iq.q as f32 * scale),
        };
        // Orthogonal sine/cosine vectors have the same squared norm. Residual
        // includes DC relative to ADC_MID_SCALE, noise, harmonics and phase
        // variation within an averaged window. f64 avoids cancellation of a
        // tiny residual under a strong fundamental. Never divide by signal
        // magnitude: the midpoint's fundamental is allowed to be exactly zero.
        let residual_rms = residual_counts_rms(iq, stats) * input_scale;
        if !voltage.magnitude().0.is_finite() || !residual_rms.is_finite() {
            return Err(MeasurementError::NonFinite);
        }
        Ok(Observation {
            voltage,
            residual_rms: RmsVolts(residual_rms),
        })
    }
}

fn residual_counts_rms(iq: Iq, stats: ChannelStats) -> f32 {
    let i = iq.i as f64;
    let q = iq.q as f64;
    // REFERENCE_MAGNITUDE_I64 preserves the integer norm in this subtraction.
    let fundamental_energy = (i * i + q * q) / crate::iq::REFERENCE_MAGNITUDE_I64 as f64;
    libm::sqrt(((stats.sq_sum as f64 - fundamental_energy) / LUT_LEN as f64).max(0.0)) as f32
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VoltageIq {
    pub in_phase:   PeakVolts,
    pub quadrature: PeakVolts,
}

impl VoltageIq {
    pub fn magnitude(self) -> PeakVolts {
        PeakVolts(libm::hypotf(self.in_phase.0, self.quadrature.0))
    }
}

struct Observation {
    voltage:      VoltageIq,
    residual_rms: RmsVolts,
}

/// Absolute limits at the input calibration reference plane. Residual is an
/// RMS voltage, not THD; it remains meaningful near a differential null.
#[derive(Clone, Copy, Debug)]
pub struct SignalLimits {
    minimum_peak:     PeakVolts,
    maximum_residual: RmsVolts,
}

impl SignalLimits {
    pub fn new(minimum_peak: PeakVolts, maximum_residual: RmsVolts) -> Result<Self, ConfigurationError> {
        if !nonnegative_finite(minimum_peak.0) || !nonnegative_finite(maximum_residual.0) {
            return Err(ConfigurationError::InvalidLimit);
        }
        Ok(Self {
            minimum_peak,
            maximum_residual,
        })
    }

    fn check(self, input: InputCalibration, window: &MeasuredWindow) -> Result<VoltageIq, MeasurementError> {
        let observed = input.observe(window)?;
        let fault = |fault| {
            MeasurementError::Input {
                channel: input.channel,
                fault,
            }
        };
        if observed.voltage.magnitude().0 < self.minimum_peak.0 {
            return Err(fault(InputFault::LowFundamental));
        }
        if observed.residual_rms.0 > self.maximum_residual.0 {
            return Err(fault(InputFault::ExcessResidual));
        }
        Ok(observed.voltage)
    }
}

/// These are independent evidence for this window, never inferred from a
/// midpoint null. Present excitation alone does not prove sensor continuity.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ExcitationEvidence {
    Unverified,
    Present,
    Absent,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SensorIntegrity {
    Unverified,
    Confirmed,
    Fault,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct DiagnosticEvidence {
    pub excitation: ExcitationEvidence,
    pub sensor:     SensorIntegrity,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum InputFault {
    Clipping,
    LowFundamental,
    ExcessResidual,
    ExcessDistortion,
    InvalidStatistics,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum MeasurementError {
    NoExcitation,
    SensorFault,
    LowCombinedAmplitude,
    Input {
        channel: InputChannel,
        fault:   InputFault,
    },
    InvalidCalibrationLevel,
    CalibrationSignalTooSmall,
    NonFinite,
}

/// Electrical ratio of separate secondary magnitudes: (second-first)/sum.
/// Input terminal polarities affect IQ phase, but not this magnitude ratio.
#[derive(Clone, Copy, Debug)]
pub struct SeparateSecondaries {
    first:           InputCalibration,
    second:          InputCalibration,
    first_limits:    SignalLimits,
    second_limits:   SignalLimits,
    output_polarity: Polarity,
}

impl SeparateSecondaries {
    pub fn new(
        first: InputCalibration,
        second: InputCalibration,
        first_limits: SignalLimits,
        second_limits: SignalLimits,
        output_polarity: Polarity,
    ) -> Result<Self, ConfigurationError> {
        if first.channel == second.channel {
            return Err(ConfigurationError::SameInput);
        }
        if first_limits.minimum_peak.0 == 0.0 || second_limits.minimum_peak.0 == 0.0 {
            return Err(ConfigurationError::InvalidLimit);
        }
        Ok(Self {
            first,
            second,
            first_limits,
            second_limits,
            output_polarity,
        })
    }
}

/// Phase of a known positive electrical midpoint response relative to the
/// measured reference, in the firmware IQ basis. No implicit zero-phase default.
#[derive(Clone, Copy, Debug)]
pub struct PhaseCalibration {
    offset: Radians,
}

impl PhaseCalibration {
    pub fn new(offset: Radians) -> Result<Self, ConfigurationError> {
        if !offset.0.is_finite() {
            return Err(ConfigurationError::InvalidPhase);
        }
        Ok(Self { offset })
    }

    pub fn offset(self) -> Radians {
        self.offset
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum MidpointNormalization {
    InputPeakVolts,
    ReferencePeakRatio,
}

#[derive(Clone, Copy, Debug)]
pub struct MidpointInputs {
    signal:           InputCalibration,
    reference:        InputCalibration,
    signal_limits:    SignalLimits,
    reference_limits: SignalLimits,
}

impl MidpointInputs {
    /// `reference` must be an independent excitation monitor. An arbitrary
    /// second signal or the DAC command is not evidence of actual excitation.
    /// This logical assignment does not declare an available hardware route.
    pub fn new(
        signal: InputCalibration,
        reference: InputCalibration,
        maximum_signal_residual: RmsVolts,
        reference_limits: SignalLimits,
    ) -> Result<Self, ConfigurationError> {
        if signal.channel == reference.channel {
            return Err(ConfigurationError::SameInput);
        }
        if reference_limits.minimum_peak.0 == 0.0 {
            return Err(ConfigurationError::InvalidLimit);
        }
        let signal_limits = SignalLimits::new(PeakVolts(0.0), maximum_signal_residual)?;
        Ok(Self {
            signal,
            reference,
            signal_limits,
            reference_limits,
        })
    }

    pub(crate) fn with_pga_scales(mut self, a: VoltsPerAdcCount, b: VoltsPerAdcCount) -> Self {
        for input in [&mut self.signal, &mut self.reference] {
            input.volts_per_count = match input.channel {
                InputChannel::A => a,
                InputChannel::B => b,
            };
        }
        self
    }

    /// Calibrate at a known positive electrical response, away from the null.
    /// Input polarity is already applied; output polarity remains a separate
    /// choice of coordinate direction. Store/reuse this phase, never learn it
    /// anew at each position (that would turn both directions positive).
    pub fn calibrate_phase(
        self,
        positive_window: &MeasuredWindow,
        minimum_signal: PeakVolts,
        evidence: DiagnosticEvidence,
    ) -> Result<PhaseCalibration, MeasurementError> {
        check_evidence(evidence)?;
        if !positive_finite(minimum_signal.0) {
            return Err(MeasurementError::InvalidCalibrationLevel);
        }
        let signal = self.signal_limits.check(self.signal, positive_window)?;
        let reference = self.reference_limits.check(self.reference, positive_window)?;
        if signal.magnitude().0 < minimum_signal.0 {
            return Err(MeasurementError::CalibrationSignalTooSmall);
        }
        // A branch crossing can change this difference by 2pi, which leaves
        // the subsequent sine/cosine rotation unchanged.
        Ok(PhaseCalibration {
            offset: Radians(
                libm::atan2f(signal.quadrature.0, signal.in_phase.0)
                    - libm::atan2f(reference.quadrature.0, reference.in_phase.0),
            ),
        })
    }
}

/// Validated inputs can be calibrated before constructing a readout; no
/// temporary/default phase is needed to acquire a PhaseCalibration.
#[derive(Clone, Copy, Debug)]
pub struct AmplifiedMidpoint {
    inputs:          MidpointInputs,
    phase:           PhaseCalibration,
    output_polarity: Polarity,
    normalization:   MidpointNormalization,
}

impl AmplifiedMidpoint {
    pub fn new(
        inputs: MidpointInputs,
        phase: PhaseCalibration,
        output_polarity: Polarity,
        normalization: MidpointNormalization,
    ) -> Self {
        Self {
            inputs,
            phase,
            output_polarity,
            normalization,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub enum Readout {
    Separate(SeparateSecondaries),
    Midpoint(AmplifiedMidpoint),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SeparateReading {
    pub first_peak:          PeakVolts,
    pub second_peak:         PeakVolts,
    pub difference_over_sum: Ratio,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RatioIq {
    pub in_phase:   Ratio,
    pub quadrature: Ratio,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MidpointResponse {
    InputPeakVolts(VoltageIq),
    ReferencePeakRatio(RatioIq),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MidpointReading {
    pub response:       MidpointResponse,
    pub reference_peak: PeakVolts,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ElectricalReading {
    Separate(SeparateReading),
    Midpoint(MidpointReading),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Measurement {
    pub electrical: ElectricalReading,
    pub evidence:   DiagnosticEvidence,
}

impl Measurement {
    /// Qualification of electrical data only; no claim of mechanical calibration.
    pub fn is_verified(self) -> bool {
        self.evidence.excitation == ExcitationEvidence::Present
            && self.evidence.sensor == SensorIntegrity::Confirmed
    }
}

impl Readout {
    pub fn measure(
        self,
        window: &MeasuredWindow,
        mut evidence: DiagnosticEvidence,
    ) -> Result<Measurement, MeasurementError> {
        check_evidence(evidence)?;
        let electrical = match self {
            Self::Separate(config) => {
                let first = config.first_limits.check(config.first, window)?.magnitude();
                let second = config.second_limits.check(config.second, window)?.magnitude();
                // Divide first to avoid overflow of the sum for finite inputs.
                let scale = first.0.max(second.0);
                let a = first.0 / scale;
                let b = second.0 / scale;
                ElectricalReading::Separate(SeparateReading {
                    first_peak:          first,
                    second_peak:         second,
                    difference_over_sum: Ratio(config.output_polarity.sign() * (b - a) / (b + a)),
                })
            }
            Self::Midpoint(config) => {
                let signal = config.inputs.signal_limits.check(config.inputs.signal, window)?;
                let reference = config
                    .inputs
                    .reference_limits
                    .check(config.inputs.reference, window)?;
                let reference_peak = reference.magnitude();
                evidence.excitation = ExcitationEvidence::Present;
                // z = signal * conj(reference)/|reference| * exp(-j phase).
                // Never atan2(signal): direction and a valid zero survive.
                let ri = reference.in_phase.0 / reference_peak.0;
                let rq = reference.quadrature.0 / reference_peak.0;
                let i = signal.in_phase.0 * ri + signal.quadrature.0 * rq;
                let q = signal.quadrature.0 * ri - signal.in_phase.0 * rq;
                let c = libm::cosf(config.phase.offset.0);
                let s = libm::sinf(config.phase.offset.0);
                let sign = config.output_polarity.sign();
                let in_phase = sign * (i * c + q * s);
                let quadrature = sign * (q * c - i * s);
                let response = match config.normalization {
                    MidpointNormalization::InputPeakVolts => {
                        MidpointResponse::InputPeakVolts(VoltageIq {
                            in_phase:   PeakVolts(in_phase),
                            quadrature: PeakVolts(quadrature),
                        })
                    }
                    MidpointNormalization::ReferencePeakRatio => {
                        MidpointResponse::ReferencePeakRatio(RatioIq {
                            in_phase:   Ratio(in_phase / reference_peak.0),
                            quadrature: Ratio(quadrature / reference_peak.0),
                        })
                    }
                };
                let (i, q) = match response {
                    MidpointResponse::InputPeakVolts(v) => (v.in_phase.0, v.quadrature.0),
                    MidpointResponse::ReferencePeakRatio(v) => (v.in_phase.0, v.quadrature.0),
                };
                if !i.is_finite() || !q.is_finite() {
                    return Err(MeasurementError::NonFinite);
                }
                ElectricalReading::Midpoint(MidpointReading {
                    response,
                    reference_peak,
                })
            }
        };
        Ok(Measurement { electrical, evidence })
    }
}

fn check_evidence(evidence: DiagnosticEvidence) -> Result<(), MeasurementError> {
    if evidence.sensor == SensorIntegrity::Fault {
        return Err(MeasurementError::SensorFault);
    }
    if evidence.excitation == ExcitationEvidence::Absent {
        return Err(MeasurementError::NoExcitation);
    }
    Ok(())
}

fn nonnegative_finite(value: f32) -> bool {
    value.is_finite() && value >= 0.0
}

fn positive_finite(value: f32) -> bool {
    value.is_finite() && value > 0.0
}
