//! Electrical stimuli verify acquisition/AGC/UI contracts, not a sensor model.
//! All gain-dependent phases and ideal biased front ends below are test fixtures.

use lvdt::agc::{
    AgcAction,
    GainControl,
    decide,
};
use lvdt::display::{
    ScreenMode,
    format_frame,
};
use lvdt::firmware::{
    Firmware,
    MidpointProfile,
    ReadoutError,
    ReadoutFrame,
    ReadoutMode,
};
use lvdt::iq::{
    DemodulatedSample,
    demodulate_block,
    pack_dual_adc,
};
use lvdt::lut::{
    ADC_MID_SCALE,
    LUT_LEN,
};
use lvdt::measurement::{
    DiagnosticEvidence,
    ElectricalReading,
    ExcitationEvidence,
    InputCalibration,
    InputChannel,
    InputFault,
    MeasuredWindow,
    MeasurementError,
    MidpointInputs,
    MidpointNormalization,
    MidpointResponse,
    PeakVolts,
    PhaseCalibration,
    Polarity,
    Radians,
    RmsVolts,
    SensorIntegrity,
    SignalLimits,
    VoltsPerAdcCount,
};
use lvdt::pga::PgaGain;
use lvdt::sampling::{
    AdcSampleBuffer,
    DmaEvent,
};

const UNVERIFIED: DiagnosticEvidence = DiagnosticEvidence {
    excitation: ExcitationEvidence::Unverified,
    sensor:     SensorIntegrity::Unverified,
};

#[derive(Clone, Copy, Default)]
struct Wave {
    i:  f64,
    q:  f64,
    dc: f64,
}

impl Wave {
    fn polar(peak: f64, phase: f64) -> Self {
        Self {
            i:  peak * phase.cos(),
            q:  peak * phase.sin(),
            dc: 0.0,
        }
    }
}

#[derive(Debug)]
struct Pga(PgaGain, PgaGain);

impl GainControl for Pga {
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

fn adc_block(pga: &Pga, waves: [Wave; 2]) -> AdcSampleBuffer {
    let mut block = [0; LUT_LEN];
    for (k, pair) in block.iter_mut().enumerate() {
        let angle = std::f64::consts::TAU * k as f64 / LUT_LEN as f64;
        let quantize = |wave: Wave, gain: PgaGain| {
            let volts = (wave.i * angle.sin() + wave.q * angle.cos() + wave.dc) * gain.as_num() as f64;
            (ADC_MID_SCALE + (volts * 2048.0 / 1.65).round() as i32).clamp(0, 4095) as u16
        };
        *pair = pack_dual_adc(quantize(waves[0], pga.0), quantize(waves[1], pga.1));
    }
    block
}

fn capture(pga: &Pga, waves: [Wave; 2], sequence: u32) -> MeasuredWindow {
    MeasuredWindow {
        sample: demodulate_block(&adc_block(pga, waves), sequence),
        gain_a: pga.0,
        gain_b: pga.1,
    }
}

fn inputs() -> MidpointInputs {
    let input =
        |channel| InputCalibration::new(channel, VoltsPerAdcCount(1.65 / 2048.0), Polarity::Normal).unwrap();
    MidpointInputs::new(
        input(InputChannel::A),
        input(InputChannel::B),
        RmsVolts(0.0002),
        SignalLimits::new(PeakVolts(0.01), RmsVolts(0.0002)).unwrap(),
    )
    .unwrap()
}

fn ideal_profile(phase: f32) -> MidpointProfile {
    let mut profile = MidpointProfile::new(
        inputs(),
        MidpointNormalization::ReferencePeakRatio,
        Polarity::Normal,
    );
    // Explicit test assumption: gain has no phase response. Production has no
    // such default and must declare calibration for each used pair.
    for a in PgaGain::ALL {
        for b in PgaGain::ALL {
            profile.set_phase(a, b, PhaseCalibration::new(Radians(phase)).unwrap());
        }
    }
    profile
}

fn midpoint(blocks: u32, profile: MidpointProfile) -> Firmware {
    let mut firmware = Firmware::new(blocks, Some(profile));
    firmware.select_mode(ReadoutMode::Midpoint);
    firmware
}

fn response(frame: ReadoutFrame) -> (f32, f32) {
    let measurement = frame.reading.unwrap();
    assert!(!measurement.is_verified());
    assert_eq!(measurement.evidence.sensor, SensorIntegrity::Unverified);
    assert_eq!(measurement.evidence.excitation, ExcitationEvidence::Present);
    let ElectricalReading::Midpoint(reading) = measurement.electrical else {
        panic!("midpoint")
    };
    let MidpointResponse::ReferencePeakRatio(value) = reading.response else {
        panic!("ratio")
    };
    (value.in_phase.0, value.quadrature.0)
}

#[test]
fn unconfigured_mode_is_explicit_and_never_invents_a_reference_or_changes_gain() {
    let mut firmware = Firmware::new(3, lvdt::readout_config::midpoint_profile());
    assert_eq!(firmware.mode(), ReadoutMode::Separate);
    firmware.select_mode(firmware.mode().toggled());
    let mut pga = Pga(PgaGain::X2, PgaGain::X8);
    let sample = capture(&pga, [Wave::default(), Wave::polar(0.1, 0.0)], 0).sample;
    let mut frames = 0;
    for _ in 0..11 {
        if let Some(frame) = firmware.push(sample, &mut pga, UNVERIFIED) {
            frames += 1;
            assert_eq!(frame.reading, Err(ReadoutError::MidpointSetup));
            for mode in [
                ScreenMode::Status,
                ScreenMode::Position,
                ScreenMode::Phase,
                ScreenMode::Raw,
            ] {
                let (top, bot) = format_frame(&frame, mode);
                assert_eq!(top.as_str(), "MID SETUP");
                assert_eq!(bot.as_str(), "NO PROFILE");
            }
        }
    }
    assert_eq!(frames, 3);
    assert_eq!((pga.0, pga.1), (PgaGain::X2, PgaGain::X8));
    firmware.select_mode(firmware.mode().toggled());
    assert_eq!(firmware.mode(), ReadoutMode::Separate);
}

#[test]
fn published_window_owns_old_gain_and_two_transition_blocks_are_quarantined() {
    let mut firmware = Firmware::new(4, None);
    let mut pga = Pga(PgaGain::X2, PgaGain::X2);
    let wave = [Wave::polar(0.04, 0.0); 2];
    for sequence in 0..5 {
        assert!(
            firmware
                .push(capture(&pga, wave, sequence).sample, &mut pga, UNVERIFIED)
                .is_none()
        );
    }
    let frame = firmware
        .push(capture(&pga, wave, 5).sample, &mut pga, UNVERIFIED)
        .unwrap();
    assert_eq!(
        (frame.window.gain_a, frame.window.gain_b),
        (PgaGain::X2, PgaGain::X2)
    );
    assert_eq!((pga.0, pga.1), (PgaGain::X4, PgaGain::X4));
    let ElectricalReading::Separate(value) = frame.reading.unwrap().electrical else {
        panic!("separate")
    };
    assert!((value.first_peak.0 - 0.04).abs() < 0.0001);
    // Arbitrarily corrupt in-flight halves must affect neither IQ nor rails
    // counters of the next homogeneous window.
    for sequence in 6..8 {
        let corrupt = capture(&pga, [Wave::polar(10.0, 0.0); 2], sequence).sample;
        assert!(firmware.push(corrupt, &mut pga, UNVERIFIED).is_none());
    }
    for sequence in 8..11 {
        assert!(
            firmware
                .push(capture(&pga, wave, sequence).sample, &mut pga, UNVERIFIED)
                .is_none()
        );
    }
    let next = firmware
        .push(capture(&pga, wave, 11).sample, &mut pga, UNVERIFIED)
        .unwrap();
    assert_eq!(next.window.gain_a, PgaGain::X4);
    assert_eq!(next.window.sample.stats_a.sat_count, 0);
    let ElectricalReading::Separate(value) = next.reading.unwrap().electrical else {
        panic!("separate")
    };
    assert!((value.first_peak.0 - 0.04).abs() < 0.0001);
}

#[test]
fn lost_blocks_mode_changes_and_external_gain_changes_drop_partial_windows() {
    let mut firmware = Firmware::new(3, None);
    let mut pga = Pga(PgaGain::X2, PgaGain::X2);
    let old = capture(&pga, [Wave::polar(0.3, 0.0), Wave::polar(0.2, 0.0)], 0).sample;
    for _ in 0..3 {
        assert!(firmware.push(old, &mut pga, UNVERIFIED).is_none());
    }
    // One old block is now in the accumulator.
    firmware.invalidate();
    let fresh = capture(&pga, [Wave::polar(0.2, 0.0), Wave::polar(0.3, 0.0)], 10).sample;
    for _ in 0..4 {
        assert!(firmware.push(fresh, &mut pga, UNVERIFIED).is_none());
    }
    let frame = firmware.push(fresh, &mut pga, UNVERIFIED).unwrap();
    let ElectricalReading::Separate(value) = frame.reading.unwrap().electrical else {
        panic!("separate")
    };
    assert!((value.difference_over_sum.0 - 0.2).abs() < 0.0002);
    assert!(firmware.push(old, &mut pga, UNVERIFIED).is_none());
    firmware.select_mode(ReadoutMode::Midpoint);
    firmware.select_mode(ReadoutMode::Separate);
    for _ in 0..4 {
        assert!(firmware.push(fresh, &mut pga, UNVERIFIED).is_none());
    }
    assert!(
        firmware
            .push(fresh, &mut pga, UNVERIFIED)
            .unwrap()
            .reading
            .is_ok()
    );
    assert!(firmware.push(old, &mut pga, UNVERIFIED).is_none());
    pga.0 = PgaGain::X4;
    pga.1 = PgaGain::X4;
    let fresh = capture(&pga, [Wave::polar(0.2, 0.0), Wave::polar(0.3, 0.0)], 20).sample;
    for _ in 0..4 {
        assert!(firmware.push(fresh, &mut pga, UNVERIFIED).is_none());
    }
    let frame = firmware.push(fresh, &mut pga, UNVERIFIED).unwrap();
    let ElectricalReading::Separate(value) = frame.reading.unwrap().electrical else {
        panic!("separate")
    };
    assert_eq!(frame.window.gain_a, PgaGain::X4);
    assert!((value.difference_over_sum.0 - 0.2).abs() < 0.0002);
}

#[test]
fn dma_mode_change_counts_quarantine_and_restarts_the_partial_window() {
    let mut firmware = Firmware::new(3, Some(ideal_profile(0.0)));
    let mut pga = Pga(PgaGain::X2, PgaGain::X2);
    let old = adc_block(&pga, [Wave::polar(0.4, 0.0), Wave::polar(0.2, 0.0)]);
    let fresh = adc_block(&pga, [Wave::polar(0.25, 0.0), Wave::polar(0.35, 0.0)]);
    let clipped = [0; LUT_LEN];
    let (separate, midpoint) = (ReadoutMode::Separate, ReadoutMode::Midpoint);

    // Two startup periods and one period of a Separate window.
    for _ in 0..3 {
        let event = firmware.push_dma(DmaEvent::Ready(&old), &mut pga, separate, UNVERIFIED);
        assert!(matches!(event, DmaEvent::Idle));
    }
    let event = firmware.push_dma(DmaEvent::Idle, &mut pga, midpoint, UNVERIFIED);
    assert!(matches!(event, DmaEvent::Idle));
    assert_eq!(firmware.mode(), separate);

    for block in [&clipped, &clipped, &fresh, &fresh] {
        let event = firmware.push_dma(DmaEvent::Ready(block), &mut pga, midpoint, UNVERIFIED);
        assert!(matches!(event, DmaEvent::Idle));
    }
    let event = firmware.push_dma(DmaEvent::Ready(&fresh), &mut pga, midpoint, UNVERIFIED);
    let DmaEvent::Ready(frame) = event else {
        panic!("first complete Midpoint window");
    };
    assert_eq!(frame.mode, midpoint);
    assert!(frame.reading.is_ok());
    assert_eq!(frame.window.sample, demodulate_block(&fresh, 8));
}

#[test]
fn independent_agc_amplifies_null_without_overloading_reference_and_preserves_acquired_gains() {
    let mut firmware = midpoint(4, ideal_profile(0.0));
    let mut pga = Pga(PgaGain::X2, PgaGain::X16);
    let mut frames = 0;
    for sequence in 0..160 {
        let acquired = (pga.0, pga.1);
        let window = capture(&pga, [Wave::default(), Wave::polar(0.08, 0.0)], sequence);
        if let Some(frame) = firmware.push(window.sample, &mut pga, UNVERIFIED) {
            frames += 1;
            assert_eq!((frame.window.gain_a, frame.window.gain_b), acquired);
            assert_eq!(response(frame), (0.0, 0.0));
            let (top, bot) = format_frame(&frame, ScreenMode::Phase);
            assert_eq!(top.as_str(), "MI?+0.00e0r");
            assert_eq!(bot.as_str(), "MQ?+0.00e0r");
        }
    }
    assert!(frames > 20);
    assert_eq!((pga.0, pga.1), (PgaGain::X64, PgaGain::X8));
}

#[test]
fn calibrated_rectangular_response_keeps_direction_at_gain_changes_and_phase_branch_crossings() {
    let firmware = midpoint(64, ideal_profile(0.31));
    for (a, b) in [
        (PgaGain::X2, PgaGain::X2),
        (PgaGain::X16, PgaGain::X4),
        (PgaGain::X64, PgaGain::X8),
    ] {
        for drift in [-3.14, -0.6, 0.0, 3.1] {
            for direction in [-1.0, 0.0, 1.0] {
                let frame = firmware.measure_window(
                    capture(
                        &Pga(a, b),
                        [
                            Wave::polar(direction * 0.004, drift + 0.31),
                            Wave::polar(0.1, drift),
                        ],
                        0,
                    ),
                    UNVERIFIED,
                );
                let (i, q) = response(frame);
                assert!((i - direction as f32 * 0.04).abs() < 0.0008, "{a:?}/{b:?}: {i}");
                assert!(q.abs() < 0.0008, "{a:?}/{b:?}: {q}");
                for screen in [
                    ScreenMode::Status,
                    ScreenMode::Position,
                    ScreenMode::Phase,
                    ScreenMode::Raw,
                ] {
                    let (top, bot) = format_frame(&frame, screen);
                    assert!(top.len() <= 12 && bot.len() <= 12, "{top} / {bot}");
                    assert!(top.contains('?') || bot.contains('?'));
                }
            }
        }
    }
}

#[test]
fn phase_is_selected_for_acquired_gain_pair_and_missing_phase_blocks_output() {
    let mut profile = MidpointProfile::new(
        inputs(),
        MidpointNormalization::ReferencePeakRatio,
        Polarity::Normal,
    );
    for (gain, theta) in [(PgaGain::X2, 0.1), (PgaGain::X4, 0.4)] {
        // Keep this phase-selection check above the ADC quantization floor:
        // at 0.04/0.1 V the X4 fixture alone has 2.4e-4 ratio error.
        let positive = capture(
            &Pga(gain, PgaGain::X2),
            [Wave::polar(0.12, theta), Wave::polar(0.3, 0.0)],
            0,
        );
        profile.set_phase(
            gain,
            PgaGain::X2,
            inputs()
                .calibrate_phase(&positive, PeakVolts(0.01), UNVERIFIED)
                .unwrap(),
        );
    }
    let firmware = midpoint(64, profile);
    for (gain, theta) in [(PgaGain::X2, 0.1), (PgaGain::X4, 0.4)] {
        let frame = firmware.measure_window(
            capture(
                &Pga(gain, PgaGain::X2),
                [Wave::polar(-0.12, theta), Wave::polar(0.3, 0.0)],
                0,
            ),
            UNVERIFIED,
        );
        let (i, q) = response(frame);
        assert!(
            (i + 0.4).abs() < 0.0002 && q.abs() < 0.0002,
            "{gain:?}: i={i}, q={q}"
        );
    }
    let frame = firmware.measure_window(
        capture(
            &Pga(PgaGain::X8, PgaGain::X2),
            [Wave::default(), Wave::polar(0.1, 0.0)],
            0,
        ),
        UNVERIFIED,
    );
    assert_eq!(frame.reading, Err(ReadoutError::PhaseUncalibrated));
    assert_eq!(format_frame(&frame, ScreenMode::Position).0.as_str(), "MID PHASE");
}

#[test]
fn reference_failure_external_fault_and_residual_are_not_mistaken_for_a_valid_null() {
    let firmware = midpoint(64, ideal_profile(0.0));
    let pga = Pga(PgaGain::X64, PgaGain::X8);
    let missing_ref = firmware.measure_window(capture(&pga, [Wave::default(); 2], 0), UNVERIFIED);
    assert_eq!(
        missing_ref.reading,
        Err(ReadoutError::Measurement(MeasurementError::Input {
            channel: InputChannel::B,
            fault:   InputFault::LowFundamental,
        }))
    );
    assert_eq!(
        format_frame(&missing_ref, ScreenMode::Position).1.as_str(),
        "B LOW"
    );
    let null = capture(&pga, [Wave::default(), Wave::polar(0.1, 0.0)], 0);
    assert_eq!(response(firmware.measure_window(null, UNVERIFIED)), (0.0, 0.0));
    for (evidence, error) in [
        (
            DiagnosticEvidence {
                sensor: SensorIntegrity::Fault,
                ..UNVERIFIED
            },
            MeasurementError::SensorFault,
        ),
        (
            DiagnosticEvidence {
                excitation: ExcitationEvidence::Absent,
                ..UNVERIFIED
            },
            MeasurementError::NoExcitation,
        ),
    ] {
        let frame = firmware.measure_window(null, evidence);
        assert_eq!(frame.reading, Err(ReadoutError::Measurement(error)));
        assert_eq!(format_frame(&frame, ScreenMode::Phase).0.as_str(), "MID --");
    }
    let noisy_null = capture(
        &pga,
        [
            Wave {
                dc: 0.0005,
                ..Wave::default()
            },
            Wave::polar(0.1, 0.0),
        ],
        0,
    );
    let frame = firmware.measure_window(noisy_null, UNVERIFIED);
    assert_eq!(
        frame.reading,
        Err(ReadoutError::Measurement(MeasurementError::Input {
            channel: InputChannel::A,
            fault:   InputFault::ExcessResidual,
        }))
    );
    assert_eq!(format_frame(&frame, ScreenMode::Raw).1.as_str(), "A RESIDUAL");
}

#[test]
fn one_clipped_block_survives_averaging_and_downshifts_only_its_channel() {
    let mut firmware = midpoint(64, ideal_profile(0.0));
    let mut pga = Pga(PgaGain::X64, PgaGain::X8);
    let healthy = capture(&pga, [Wave::default(), Wave::polar(0.1, 0.0)], 0).sample;
    for _ in 0..2 {
        assert!(firmware.push(healthy, &mut pga, UNVERIFIED).is_none());
    }
    let mut clipped = healthy;
    clipped.stats_a.sat_count = 1; // same IQ, one ADC rail touch in this window
    assert!(firmware.push(clipped, &mut pga, UNVERIFIED).is_none());
    for _ in 0..62 {
        assert!(firmware.push(healthy, &mut pga, UNVERIFIED).is_none());
    }
    let frame = firmware.push(healthy, &mut pga, UNVERIFIED).unwrap();
    assert_eq!(frame.window.sample.stats_a.sat_count, 1);
    assert_eq!(
        frame.reading,
        Err(ReadoutError::Measurement(MeasurementError::Input {
            channel: InputChannel::A,
            fault:   InputFault::Clipping,
        }))
    );
    assert_eq!(
        (frame.window.gain_a, pga.0, pga.1),
        (PgaGain::X64, PgaGain::X32, PgaGain::X8)
    );
    assert_eq!(format_frame(&frame, ScreenMode::Raw).1.as_str(), "A CLIP");
}

#[test]
fn agc_uses_total_energy_when_fundamental_is_small() {
    let pga = Pga(PgaGain::X2, PgaGain::X2);
    let sample: DemodulatedSample = capture(
        &pga,
        [Wave {
            dc: 0.6,
            ..Wave::default()
        }; 2],
        0,
    )
    .sample;
    assert_eq!(sample.a.i, 0);
    assert_eq!(sample.a.q, 0);
    assert_eq!(sample.stats_a.sat_count, 0);
    assert_eq!(decide(sample.a, sample.stats_a), AgcAction::StepDown);
    let sample = capture(
        &pga,
        [Wave {
            dc: 0.15,
            ..Wave::default()
        }; 2],
        0,
    )
    .sample;
    assert_eq!(decide(sample.a, sample.stats_a), AgcAction::Hold);
}

#[test]
fn independent_evidence_covers_the_whole_window_and_does_not_leak_after_reset() {
    let mut firmware = midpoint(4, ideal_profile(0.0));
    let mut pga = Pga(PgaGain::X64, PgaGain::X8);
    let healthy = capture(&pga, [Wave::default(), Wave::polar(0.1, 0.0)], 0).sample;
    let confirmed = DiagnosticEvidence {
        excitation: ExcitationEvidence::Present,
        sensor:     SensorIntegrity::Confirmed,
    };
    for _ in 0..2 {
        assert!(firmware.push(healthy, &mut pga, confirmed).is_none());
    }
    for fault in [
        DiagnosticEvidence {
            sensor: SensorIntegrity::Fault,
            ..confirmed
        },
        DiagnosticEvidence {
            excitation: ExcitationEvidence::Absent,
            ..confirmed
        },
        UNVERIFIED,
    ] {
        assert!(firmware.push(healthy, &mut pga, fault).is_none());
        for _ in 0..2 {
            assert!(firmware.push(healthy, &mut pga, confirmed).is_none());
        }
        let frame = firmware.push(healthy, &mut pga, confirmed).unwrap();
        if fault.sensor == SensorIntegrity::Fault {
            assert_eq!(
                frame.reading,
                Err(ReadoutError::Measurement(MeasurementError::SensorFault))
            );
        } else if fault.excitation == ExcitationEvidence::Absent {
            assert_eq!(
                frame.reading,
                Err(ReadoutError::Measurement(MeasurementError::NoExcitation))
            );
        } else {
            assert!(!frame.reading.unwrap().is_verified());
        }
    }
    // Reset removes evidence along with its samples, and only new fully
    // confirmed evidence can produce verified data in this synthetic test.
    assert!(
        firmware
            .push(
                healthy,
                &mut pga,
                DiagnosticEvidence {
                    sensor: SensorIntegrity::Fault,
                    ..confirmed
                }
            )
            .is_none()
    );
    firmware.invalidate();
    for _ in 0..5 {
        assert!(firmware.push(healthy, &mut pga, confirmed).is_none());
    }
    assert!(
        firmware
            .push(healthy, &mut pga, confirmed)
            .unwrap()
            .reading
            .unwrap()
            .is_verified()
    );
}

#[test]
fn midpoint_text_keeps_sign_units_and_qualification_inside_oled_width_at_numeric_limits() {
    let firmware = midpoint(64, ideal_profile(0.0));
    let original = firmware.measure_window(
        capture(
            &Pga(PgaGain::X64, PgaGain::X8),
            [Wave::default(), Wave::polar(0.1, 0.0)],
            0,
        ),
        UNVERIFIED,
    );
    for number in [
        0.0,
        -0.0,
        f32::MAX,
        -f32::MAX,
        f32::MIN_POSITIVE,
        -f32::MIN_POSITIVE,
        f32::from_bits(1),
        -f32::from_bits(1),
        1.0e-9,
        -1.0e-10,
    ] {
        for volts in [false, true] {
            let mut frame = original;
            let measurement = frame.reading.as_mut().unwrap();
            let ElectricalReading::Midpoint(reading) = &mut measurement.electrical else {
                panic!("midpoint")
            };
            reading.response = if volts {
                MidpointResponse::InputPeakVolts(lvdt::measurement::VoltageIq {
                    in_phase:   PeakVolts(number),
                    quadrature: PeakVolts(-number),
                })
            } else {
                MidpointResponse::ReferencePeakRatio(lvdt::measurement::RatioIq {
                    in_phase:   lvdt::measurement::Ratio(number),
                    quadrature: lvdt::measurement::Ratio(-number),
                })
            };
            for text in [
                format_frame(&frame, ScreenMode::Position).0,
                format_frame(&frame, ScreenMode::Phase).1,
            ] {
                assert!(text.len() <= 12, "{number}: {text}");
                assert!(text.contains('?'));
                assert!(text.ends_with(if volts { 'v' } else { 'r' }));
                assert!(text.contains('+') || text.contains('-'));
            }
        }
    }
}
