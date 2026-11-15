//! Contract tests use independently synthesized voltages, ADC quantization and
//! the real IQ implementation. They do not assume a sensor geometry/material.

use lvdt::iq::{
    Accumulator,
    demodulate_block,
    pack_dual_adc,
};
use lvdt::lut::{
    ADC_MID_SCALE,
    LUT_LEN,
};
use lvdt::measurement::{
    AmplifiedMidpoint,
    ConfigurationError,
    DiagnosticEvidence,
    ElectricalReading,
    ExcitationEvidence,
    InputCalibration,
    InputChannel,
    InputFault,
    MeasuredWindow,
    Measurement,
    MeasurementError,
    MidpointInputs,
    MidpointNormalization,
    MidpointResponse,
    PeakVolts,
    PhaseCalibration,
    Polarity,
    Radians,
    Readout,
    RmsVolts,
    SensorIntegrity,
    SeparateSecondaries,
    SignalLimits,
    VoltsPerAdcCount,
};
use lvdt::pga::PgaGain;

const ADC_VOLTS_PER_COUNT: f64 = 1.65 / 2048.0;
const UNVERIFIED: DiagnosticEvidence = DiagnosticEvidence {
    excitation: ExcitationEvidence::Unverified,
    sensor:     SensorIntegrity::Unverified,
};
const VERIFIED: DiagnosticEvidence = DiagnosticEvidence {
    excitation: ExcitationEvidence::Present,
    sensor:     SensorIntegrity::Confirmed,
};

#[derive(Clone, Copy, Default)]
struct Wave {
    i:     f64,
    q:     f64,
    dc:    f64,
    third: f64,
}

impl Wave {
    fn polar(peak: f64, phase: f64) -> Self {
        Self {
            i: peak * phase.cos(),
            q: peak * phase.sin(),
            ..Self::default()
        }
    }

    fn value(self, phase: f64) -> f64 {
        self.i * phase.sin() + self.q * phase.cos() + self.dc + self.third * (3.0 * phase).sin()
    }
}

#[derive(Clone, Copy)]
struct FrontEnd {
    gain_a:  PgaGain,
    gain_b:  PgaGain,
    fixed_a: f64,
    fixed_b: f64,
}

impl FrontEnd {
    fn inputs(self) -> (InputCalibration, InputCalibration) {
        (
            input(InputChannel::A, self.fixed_a, Polarity::Normal),
            input(InputChannel::B, self.fixed_b, Polarity::Normal),
        )
    }

    fn capture(self, a: Wave, b: Wave) -> MeasuredWindow {
        let mut block = [0; LUT_LEN];
        for (k, pair) in block.iter_mut().enumerate() {
            let phase = std::f64::consts::TAU * k as f64 / LUT_LEN as f64;
            let quantize = |volts: f64| {
                let code = ADC_MID_SCALE + (volts / ADC_VOLTS_PER_COUNT).round() as i32;
                code.clamp(0, 4095) as u16
            };
            *pair = pack_dual_adc(
                quantize(a.value(phase) * self.fixed_a * self.gain_a.as_num() as f64),
                quantize(b.value(phase) * self.fixed_b * self.gain_b.as_num() as f64),
            );
        }
        MeasuredWindow {
            sample: demodulate_block(&block, 42),
            gain_a: self.gain_a,
            gain_b: self.gain_b,
        }
    }
}

const FRONT: FrontEnd = FrontEnd {
    gain_a:  PgaGain::X16,
    gain_b:  PgaGain::X4,
    fixed_a: 1.7,
    fixed_b: 0.8,
};

fn input(channel: InputChannel, fixed_gain: f64, polarity: Polarity) -> InputCalibration {
    InputCalibration::new(
        channel,
        VoltsPerAdcCount((ADC_VOLTS_PER_COUNT / fixed_gain) as f32),
        polarity,
    )
    .unwrap()
}

fn limits() -> SignalLimits {
    SignalLimits::new(PeakVolts(0.02), RmsVolts(0.003)).unwrap()
}

fn midpoint(
    front: FrontEnd,
    phase: f32,
    polarity: Polarity,
    normalization: MidpointNormalization,
) -> AmplifiedMidpoint {
    AmplifiedMidpoint::new(
        midpoint_inputs(front),
        PhaseCalibration::new(Radians(phase)).unwrap(),
        polarity,
        normalization,
    )
}

fn midpoint_inputs(front: FrontEnd) -> MidpointInputs {
    let (signal, reference) = front.inputs();
    MidpointInputs::new(signal, reference, RmsVolts(0.003), limits()).unwrap()
}

fn response(measurement: Measurement) -> (f32, f32, f32) {
    let ElectricalReading::Midpoint(reading) = measurement.electrical else {
        panic!("expected midpoint")
    };
    let (i, q) = match reading.response {
        MidpointResponse::InputPeakVolts(v) => (v.in_phase.0, v.quadrature.0),
        MidpointResponse::ReferencePeakRatio(v) => (v.in_phase.0, v.quadrature.0),
    };
    (i, q, reading.reference_peak.0)
}

fn close(actual: f32, expected: f32, tolerance: f32) {
    assert!(
        (actual - expected).abs() < tolerance,
        "actual={actual}, expected={expected}, tolerance={tolerance}"
    );
}

#[test]
fn separate_secondaries_remove_each_gain_and_preserve_declared_order() {
    let front = FrontEnd {
        gain_a:  PgaGain::X2,
        gain_b:  PgaGain::X8,
        fixed_a: 3.0,
        fixed_b: 0.5,
    };
    let window = front.capture(Wave::polar(0.1, 0.4), Wave::polar(0.15, -2.2));
    let (a, b) = front.inputs();
    for (first, second, polarity, expected) in [
        (a, b, Polarity::Normal, 0.2),
        (b, a, Polarity::Normal, -0.2),
        (a, b, Polarity::Inverted, -0.2),
    ] {
        let config = SeparateSecondaries::new(first, second, limits(), limits(), polarity).unwrap();
        let result = Readout::Separate(config).measure(&window, VERIFIED).unwrap();
        assert!(result.is_verified());
        let ElectricalReading::Separate(value) = result.electrical else {
            panic!("expected separate")
        };
        close(value.difference_over_sum.0, expected, 0.0004);
        close(
            value.first_peak.0,
            if expected < 0.0 && polarity == Polarity::Normal {
                0.15
            } else {
                0.1
            },
            0.0001,
        );
    }
    // No independent excitation evidence: do not silently certify the sensor.
    let config = SeparateSecondaries::new(a, b, limits(), limits(), Polarity::Normal).unwrap();
    let result = Readout::Separate(config).measure(&window, UNVERIFIED).unwrap();
    assert!(!result.is_verified());
    assert_eq!(result.evidence, UNVERIFIED);
    let silent = front.capture(Wave::default(), Wave::polar(0.15, 0.0));
    assert_eq!(
        Readout::Separate(config).measure(&silent, VERIFIED),
        Err(MeasurementError::Input {
            channel: InputChannel::A,
            fault:   InputFault::LowFundamental,
        })
    );
}

#[test]
fn calibrated_midpoint_preserves_both_directions_zero_and_quadrature() {
    let inputs = midpoint_inputs(FRONT);
    let phase_offset = 0.73;
    let positive = FRONT.capture(Wave::polar(0.025, -2.9 + phase_offset), Wave::polar(0.2, -2.9));
    let phase = inputs
        .calibrate_phase(&positive, PeakVolts(0.01), VERIFIED)
        .unwrap();
    close((phase.offset().0 - phase_offset as f32).sin(), 0.0, 0.001);
    let config = midpoint(
        FRONT,
        phase.offset().0,
        Polarity::Normal,
        MidpointNormalization::InputPeakVolts,
    );
    // Keep the single calibration while excitation phase crosses the atan2 branch.
    for reference_phase in [-3.05, -1.2, 0.0, 2.98] {
        for signed_peak in [-0.018, 0.0, 0.018] {
            let window = FRONT.capture(
                Wave::polar(signed_peak, reference_phase + phase_offset),
                Wave::polar(0.2, reference_phase),
            );
            let reading = Readout::Midpoint(config).measure(&window, VERIFIED).unwrap();
            assert!(reading.is_verified());
            let (i, q, reference) = response(reading);
            close(i, signed_peak as f32, 0.00004);
            close(q, 0.0, 0.00004);
            close(reference, 0.2, 0.0001);
        }
    }
    // A response 90 degrees off the calibrated axis must not become position.
    let window = FRONT.capture(
        Wave::polar(0.015, phase_offset + std::f64::consts::FRAC_PI_2),
        Wave::polar(0.2, 0.0),
    );
    let (i, q, _) = response(Readout::Midpoint(config).measure(&window, VERIFIED).unwrap());
    close(i, 0.0, 0.00004);
    close(q, 0.015, 0.00004);
}

#[test]
fn reference_normalization_cancels_common_drive_but_voltage_keeps_it() {
    for gain_a in [PgaGain::X2, PgaGain::X16, PgaGain::X64] {
        for gain_b in [PgaGain::X2, PgaGain::X8] {
            let front = FrontEnd {
                gain_a,
                gain_b,
                fixed_a: 1.0,
                fixed_b: 0.5,
            };
            for drive in [0.5, 1.0, 1.3] {
                let window = front.capture(Wave::polar(0.01 * drive, 1.5), Wave::polar(0.1 * drive, 1.1));
                for norm in [
                    MidpointNormalization::InputPeakVolts,
                    MidpointNormalization::ReferencePeakRatio,
                ] {
                    let config = midpoint(front, 0.4, Polarity::Normal, norm);
                    let (i, q, reference) =
                        response(Readout::Midpoint(config).measure(&window, UNVERIFIED).unwrap());
                    let expected = match norm {
                        MidpointNormalization::InputPeakVolts => 0.01 * drive as f32,
                        MidpointNormalization::ReferencePeakRatio => 0.1,
                    };
                    let tolerance = if norm == MidpointNormalization::InputPeakVolts {
                        0.00008
                    } else {
                        0.0015
                    };
                    close(i, expected, tolerance);
                    close(q, 0.0, tolerance);
                    close(reference, 0.1 * drive as f32, 0.0002);
                }
            }
        }
    }
}

#[test]
fn input_selection_and_polarities_are_independent_of_normalization() {
    let window = FRONT.capture(Wave::polar(-0.018, 0.6), Wave::polar(-0.2, 0.0));
    let corrected_a = input(InputChannel::A, FRONT.fixed_a, Polarity::Inverted);
    let corrected_b = input(InputChannel::B, FRONT.fixed_b, Polarity::Inverted);
    for polarity in [Polarity::Normal, Polarity::Inverted] {
        let config = AmplifiedMidpoint::new(
            MidpointInputs::new(corrected_a, corrected_b, RmsVolts(0.003), limits()).unwrap(),
            PhaseCalibration::new(Radians(0.6)).unwrap(),
            polarity,
            MidpointNormalization::ReferencePeakRatio,
        );
        let (i, q, _) = response(Readout::Midpoint(config).measure(&window, VERIFIED).unwrap());
        close(i, if polarity == Polarity::Normal { 0.09 } else { -0.09 }, 0.0003);
        close(q, 0.0, 0.0003);
    }
    // Physically exchange ADC inputs, including their fixed and PGA gains.
    let swapped_front = FrontEnd {
        gain_a:  FRONT.gain_b,
        gain_b:  FRONT.gain_a,
        fixed_a: FRONT.fixed_b,
        fixed_b: FRONT.fixed_a,
    };
    let swapped = swapped_front.capture(Wave::polar(0.2, 0.0), Wave::polar(0.018, 0.6));
    let (a, b) = swapped_front.inputs();
    let config = AmplifiedMidpoint::new(
        MidpointInputs::new(b, a, RmsVolts(0.003), limits()).unwrap(),
        PhaseCalibration::new(Radians(0.6)).unwrap(),
        Polarity::Normal,
        MidpointNormalization::ReferencePeakRatio,
    );
    close(
        response(Readout::Midpoint(config).measure(&swapped, VERIFIED).unwrap()).0,
        0.09,
        0.0003,
    );
}

#[test]
fn zero_is_allowed_but_not_evidence_of_sensor_continuity() {
    let config = Readout::Midpoint(midpoint(
        FRONT,
        0.6,
        Polarity::Normal,
        MidpointNormalization::ReferencePeakRatio,
    ));
    let null = FRONT.capture(Wave::default(), Wave::polar(0.2, 0.0));
    let reading = config.measure(&null, UNVERIFIED).unwrap();
    assert_eq!(response(reading), (0.0, 0.0, response(reading).2));
    assert_eq!(reading.evidence.excitation, ExcitationEvidence::Present);
    assert_eq!(reading.evidence.sensor, SensorIntegrity::Unverified);
    assert!(!reading.is_verified());
    assert!(config.measure(&null, VERIFIED).unwrap().is_verified());
    assert_eq!(
        config.measure(
            &null,
            DiagnosticEvidence {
                sensor: SensorIntegrity::Fault,
                ..VERIFIED
            }
        ),
        Err(MeasurementError::SensorFault)
    );
    assert_eq!(
        config.measure(
            &null,
            DiagnosticEvidence {
                excitation: ExcitationEvidence::Absent,
                ..VERIFIED
            }
        ),
        Err(MeasurementError::NoExcitation)
    );
    let no_monitor = FRONT.capture(Wave::default(), Wave::default());
    assert_eq!(
        config.measure(&no_monitor, UNVERIFIED),
        Err(MeasurementError::Input {
            channel: InputChannel::B,
            fault:   InputFault::LowFundamental,
        })
    );
    // A tiny differential signal is allowed even below individual-winding thresholds.
    let tiny = FRONT.capture(Wave::polar(0.0001, 0.6), Wave::polar(0.2, 0.0));
    let (i, q, _) = response(config.measure(&tiny, UNVERIFIED).unwrap());
    close(i, 0.0005, 0.00008);
    close(q, 0.0, 0.00008);
}

#[test]
fn clipping_and_absolute_residual_are_faults_even_at_a_midpoint_null() {
    let config = Readout::Midpoint(midpoint(
        FRONT,
        0.0,
        Polarity::Normal,
        MidpointNormalization::InputPeakVolts,
    ));
    for (a, b, expected) in [
        (
            Wave {
                dc: 0.1,
                ..Wave::default()
            },
            Wave::polar(0.2, 0.0),
            (InputChannel::A, InputFault::Clipping),
        ),
        (
            Wave {
                dc: 0.005,
                ..Wave::default()
            },
            Wave::polar(0.2, 0.0),
            (InputChannel::A, InputFault::ExcessResidual),
        ),
        (
            Wave {
                third: 0.006,
                ..Wave::default()
            },
            Wave::polar(0.2, 0.0),
            (InputChannel::A, InputFault::ExcessResidual),
        ),
        (
            Wave::default(),
            Wave::polar(0.8, 0.0),
            (InputChannel::B, InputFault::Clipping),
        ),
        (
            Wave::default(),
            Wave {
                third: 0.01,
                ..Wave::polar(0.2, 0.0)
            },
            (InputChannel::B, InputFault::ExcessResidual),
        ),
    ] {
        assert_eq!(
            config.measure(&FRONT.capture(a, b), UNVERIFIED),
            Err(MeasurementError::Input {
                channel: expected.0,
                fault:   expected.1,
            })
        );
    }
    // Noise/offset budget is absolute and explicit; it is not a percent of zero.
    let quiet = FRONT.capture(
        Wave {
            dc: 0.001,
            third: 0.001,
            ..Wave::default()
        },
        Wave::polar(0.2, 0.0),
    );
    let (i, q, _) = response(config.measure(&quiet, UNVERIFIED).unwrap());
    close(i, 0.0, 0.00003);
    close(q, 0.0, 0.00003);
}

#[test]
fn averaged_windows_keep_residual_and_intermittent_clipping_evidence() {
    let config = Readout::Midpoint(midpoint(
        FRONT,
        0.0,
        Polarity::Normal,
        MidpointNormalization::InputPeakVolts,
    ));
    let reference = Wave::polar(0.2, 0.0);
    let mut accumulator = Accumulator::new();
    let mut window = FRONT.capture(Wave::polar(0.02, 0.0), reference);
    for _ in 0..8 {
        accumulator.push(&window.sample);
    }
    window.sample = accumulator.drain_average(8);
    let (i, q, _) = response(config.measure(&window, VERIFIED).unwrap());
    close(i, 0.02, 0.00004);
    close(q, 0.0, 0.00004);

    // Phase/polarity variation can cancel averaged IQ while substantial
    // signal energy remains. That is not the quiet electrical midpoint null.
    accumulator.push(&FRONT.capture(Wave::polar(0.02, 0.0), reference).sample);
    accumulator.push(&FRONT.capture(Wave::polar(-0.02, 0.0), reference).sample);
    window.sample = accumulator.drain_average(10);
    assert_eq!(window.sample.a.i, 0);
    assert_eq!(
        config.measure(&window, VERIFIED),
        Err(MeasurementError::Input {
            channel: InputChannel::A,
            fault:   InputFault::ExcessResidual,
        })
    );

    accumulator.push(
        &FRONT
            .capture(
                Wave {
                    dc: 0.1,
                    ..Wave::default()
                },
                reference,
            )
            .sample,
    );
    for _ in 0..63 {
        accumulator.push(&FRONT.capture(Wave::default(), reference).sample);
    }
    window.sample = accumulator.drain_average(74);
    assert_eq!(
        config.measure(&window, VERIFIED),
        Err(MeasurementError::Input {
            channel: InputChannel::A,
            fault:   InputFault::Clipping,
        })
    );
}

#[test]
fn phase_calibration_rejects_null_weak_reference_and_faults() {
    let config = midpoint_inputs(FRONT);
    let null = FRONT.capture(Wave::default(), Wave::polar(0.2, 0.0));
    assert_eq!(
        config
            .calibrate_phase(&null, PeakVolts(0.01), VERIFIED)
            .unwrap_err(),
        MeasurementError::CalibrationSignalTooSmall
    );
    for minimum in [0.0, -0.01, f32::NAN, f32::INFINITY] {
        assert_eq!(
            config
                .calibrate_phase(&null, PeakVolts(minimum), VERIFIED)
                .unwrap_err(),
            MeasurementError::InvalidCalibrationLevel
        );
    }
    let weak_reference = FRONT.capture(Wave::polar(0.02, 0.0), Wave::polar(0.005, 0.0));
    assert_eq!(
        config
            .calibrate_phase(&weak_reference, PeakVolts(0.01), VERIFIED)
            .unwrap_err(),
        MeasurementError::Input {
            channel: InputChannel::B,
            fault:   InputFault::LowFundamental,
        }
    );
    assert_eq!(
        config
            .calibrate_phase(
                &null,
                PeakVolts(0.01),
                DiagnosticEvidence {
                    sensor: SensorIntegrity::Fault,
                    ..VERIFIED
                }
            )
            .unwrap_err(),
        MeasurementError::SensorFault
    );
}

#[test]
fn configurations_reject_ambiguous_inputs_nonfinite_values_and_zero_reference_floor() {
    for value in [0.0, -1.0, f32::NAN, f32::INFINITY] {
        assert_eq!(
            InputCalibration::new(InputChannel::A, VoltsPerAdcCount(value), Polarity::Normal).unwrap_err(),
            ConfigurationError::InvalidScale
        );
    }
    for value in [-1.0, f32::NAN, f32::INFINITY] {
        assert_eq!(
            SignalLimits::new(PeakVolts(value), RmsVolts(0.01)).unwrap_err(),
            ConfigurationError::InvalidLimit
        );
        assert_eq!(
            SignalLimits::new(PeakVolts(0.01), RmsVolts(value)).unwrap_err(),
            ConfigurationError::InvalidLimit
        );
    }
    assert_eq!(
        PhaseCalibration::new(Radians(f32::NAN)).unwrap_err(),
        ConfigurationError::InvalidPhase
    );
    let (a, b) = FRONT.inputs();
    assert_eq!(
        MidpointInputs::new(a, a, RmsVolts(0.003), limits(),).unwrap_err(),
        ConfigurationError::SameInput
    );
    assert_eq!(
        SeparateSecondaries::new(b, b, limits(), limits(), Polarity::Normal).unwrap_err(),
        ConfigurationError::SameInput
    );
    let zero_floor = SignalLimits::new(PeakVolts(0.0), RmsVolts(0.003)).unwrap();
    assert_eq!(
        MidpointInputs::new(a, b, RmsVolts(0.003), zero_floor,).unwrap_err(),
        ConfigurationError::InvalidLimit
    );
    assert_eq!(
        SeparateSecondaries::new(a, b, zero_floor, limits(), Polarity::Normal).unwrap_err(),
        ConfigurationError::InvalidLimit
    );
}
