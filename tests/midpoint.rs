//! Feed the coupled-circuit study into the actual firmware IQ and OLED paths.
//! Channel B is an ideal excitation monitor here, not a claimed board pinmap.

use std::convert::Infallible;
use std::process::Command;

use embedded_graphics::Pixel;
use embedded_graphics::draw_target::DrawTarget;
use embedded_graphics::pixelcolor::BinaryColor;
use embedded_graphics::prelude::{
    OriginDimensions,
    Size,
};
use lvdt::display::{
    ScreenMode,
    render,
};
use lvdt::firmware::{
    Firmware,
    MidpointProfile,
    ReadoutFrame,
    ReadoutMode,
};
use lvdt::iq::{
    DemodulatedSample,
    channel_quality,
    demodulate_block,
    pack_dual_adc,
};
use lvdt::lut::{
    ADC_MID_SCALE,
    LUT_LEN,
};
use lvdt::measurement::{
    AmplifiedMidpoint,
    DiagnosticEvidence,
    ElectricalReading,
    ExcitationEvidence,
    InputCalibration,
    InputChannel,
    MeasuredWindow,
    MidpointInputs,
    MidpointNormalization,
    MidpointResponse,
    PeakVolts,
    Polarity,
    Readout,
    RmsVolts,
    SensorIntegrity,
    SeparateSecondaries,
    SignalLimits,
    VoltsPerAdcCount,
};
use lvdt::pga::PgaGain;

#[derive(Clone, Copy)]
struct Millivolts(f64);

#[derive(Clone, Copy)]
struct Micrometers(f64);

#[derive(Clone, Copy)]
struct RmsPhasor {
    real: Millivolts,
    imag: Millivolts,
}

struct Midpoint {
    x:          Micrometers,
    real:       Millivolts,
    imag:       Millivolts,
    separate_a: RmsPhasor,
    separate_b: RmsPhasor,
}

fn study() -> Vec<Midpoint> {
    let output = Command::new("python3")
        .env("PYTHONDONTWRITEBYTECODE", "1")
        .arg(concat!(env!("CARGO_MANIFEST_DIR"), "/scripts/midpoint_study.py"))
        .args(["--drive-v-rms", "0.1", "--gain", "16"])
        .output()
        .expect("run the standard-library Python circuit study");
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let csv = String::from_utf8(output.stdout).unwrap();
    let mut lines = csv.lines();
    let header: Vec<_> = lines.next().unwrap().split(',').collect();
    let column = |name| header.iter().position(|field| *field == name).unwrap();
    let mut count = 0;
    let mut samples = Vec::new();
    for line in lines {
        count += 1;
        let fields: Vec<_> = line.split(',').collect();
        if fields[column("polarity")] == "-1" {
            samples.push(Midpoint {
                x:          Micrometers(fields[column("x_um")].parse().unwrap()),
                real:       Millivolts(fields[column("midpoint_real_mv")].parse().unwrap()),
                imag:       Millivolts(fields[column("midpoint_imag_mv")].parse().unwrap()),
                separate_a: RmsPhasor {
                    real: Millivolts(fields[column("separate_1_real_mv")].parse().unwrap()),
                    imag: Millivolts(fields[column("separate_1_imag_mv")].parse().unwrap()),
                },
                separate_b: RmsPhasor {
                    real: Millivolts(fields[column("separate_2_real_mv")].parse().unwrap()),
                    imag: Millivolts(fields[column("separate_2_imag_mv")].parse().unwrap()),
                },
            });
        }
    }
    assert_eq!(count, 10);
    assert_eq!(samples.len(), 5);
    samples
}

fn adc(sample: &Midpoint) -> DemodulatedSample {
    adc_phasors(
        RmsPhasor {
            real: sample.real,
            imag: sample.imag,
        },
        RmsPhasor {
            real: Millivolts(100.0),
            imag: Millivolts(0.0),
        },
        PgaGain::X16,
        PgaGain::X2,
    )
}

fn adc_phasors(a: RmsPhasor, b: RmsPhasor, gain_a: PgaGain, gain_b: PgaGain) -> DemodulatedSample {
    let mut block = [0; LUT_LEN];
    for (k, pair) in block.iter_mut().enumerate() {
        let angle = std::f64::consts::TAU * k as f64 / LUT_LEN as f64;
        // Ideal AC front end, biased at 1.65 V. Inputs are the solved loaded
        // circuit voltages, never open-circuit sources substituted for a loop.
        let volts = |phasor: RmsPhasor, gain: PgaGain| {
            std::f64::consts::SQRT_2
                * gain.as_num() as f64
                * (phasor.real.0 * angle.sin() + phasor.imag.0 * angle.cos())
                / 1000.0
        };
        let a_v = volts(a, gain_a);
        let b_v = volts(b, gain_b);
        let quantise = |v: f64| {
            let code = ADC_MID_SCALE + (v * 2048.0 / 1.65).round() as i32;
            assert!((3..4093).contains(&code), "test must not hide ADC clipping");
            code as u16
        };
        *pair = pack_dual_adc(quantise(a_v), quantise(b_v));
    }
    demodulate_block(&block, 0)
}

#[derive(Debug, PartialEq)]
struct Screen([bool; 128 * 32]);

impl OriginDimensions for Screen {
    fn size(&self) -> Size {
        Size::new(128, 32)
    }
}

impl DrawTarget for Screen {
    type Color = BinaryColor;
    type Error = Infallible;

    fn draw_iter<I>(&mut self, pixels: I) -> Result<(), Self::Error>
    where
        I: IntoIterator<Item = Pixel<BinaryColor>>,
    {
        for Pixel(point, color) in pixels {
            if (0..128).contains(&point.x) && (0..32).contains(&point.y) {
                self.0[point.y as usize * 128 + point.x as usize] = color == BinaryColor::On;
            }
        }
        Ok(())
    }
}

fn screen(frame: &ReadoutFrame, mode: ScreenMode) -> Screen {
    let mut output = Screen([false; 128 * 32]);
    render(&mut output, Some(frame), ReadoutMode::Midpoint, mode, None).unwrap();
    output
}

fn firmware(positive: &DemodulatedSample) -> Firmware {
    let input =
        |channel| InputCalibration::new(channel, VoltsPerAdcCount(1.65 / 2048.0), Polarity::Normal).unwrap();
    let inputs = MidpointInputs::new(
        input(InputChannel::A),
        input(InputChannel::B),
        RmsVolts(0.0002),
        SignalLimits::new(PeakVolts(0.05), RmsVolts(0.0002)).unwrap(),
    )
    .unwrap();
    let phase = inputs
        .calibrate_phase(&window(*positive), PeakVolts(0.001), unverified())
        .unwrap();
    let mut profile = MidpointProfile::new(
        inputs,
        MidpointNormalization::ReferencePeakRatio,
        Polarity::Normal,
    );
    profile.set_phase(PgaGain::X16, PgaGain::X2, phase);
    let mut firmware = Firmware::new(64, Some(profile));
    firmware.select_mode(ReadoutMode::Midpoint);
    firmware
}

fn window(sample: DemodulatedSample) -> MeasuredWindow {
    MeasuredWindow {
        sample,
        gain_a: PgaGain::X16,
        gain_b: PgaGain::X2,
    }
}

fn unverified() -> DiagnosticEvidence {
    DiagnosticEvidence {
        excitation: ExcitationEvidence::Unverified,
        sensor:     SensorIntegrity::Unverified,
    }
}

#[test]
fn midpoint_direction_survives_iq_and_selected_midpoint_position_screen() {
    let samples = study();
    let at = |x: Micrometers| adc(samples.iter().find(|s| (s.x.0 - x.0).abs() < 1e-9).unwrap());
    let left = at(Micrometers(-10.0));
    let right = at(Micrometers(10.0));
    for sample in [&left, &right] {
        assert!(channel_quality(sample.a, sample.stats_a).ok());
        assert!(channel_quality(sample.b, sample.stats_b).ok());
    }
    assert!(left.a.i < 0 && right.a.i > 0);
    assert_eq!(left.a.i, -right.a.i);
    assert_eq!(left.a.q, -right.a.q);
    let firmware = firmware(&right);
    let left = firmware.measure_window(window(left), unverified());
    let right = firmware.measure_window(window(right), unverified());
    assert!(left.reading.is_ok() && right.reading.is_ok());
    assert_ne!(
        screen(&left, ScreenMode::Position),
        screen(&right, ScreenMode::Position)
    );
    assert_ne!(
        screen(&left, ScreenMode::Phase),
        screen(&right, ScreenMode::Phase)
    );
}

#[test]
fn valid_midpoint_null_bypasses_individual_winding_quality_in_selected_readout() {
    let samples = study();
    let centre = adc(samples.iter().find(|sample| sample.x.0 == 0.0).unwrap());
    assert_eq!(centre.a.magnitude(), 0.0);
    assert!(channel_quality(centre.a, centre.stats_a).low_signal);
    assert!(channel_quality(centre.b, centre.stats_b).ok());
    let positive = adc(samples.iter().find(|sample| sample.x.0 == 10.0).unwrap());
    let frame = firmware(&positive).measure_window(window(centre), unverified());
    assert!(frame.reading.is_ok());
    assert!(!frame.reading.unwrap().is_verified());
    let (i, q) = lvdt::display::format_frame(&frame, ScreenMode::Position);
    assert_eq!(i.as_str(), "MI?+0.00e0r");
    assert_eq!(q.as_str(), "MQ?+0.00e0r");

    // A frame belonging to another selection cannot flash old numbers while
    // the newly selected readout is acquiring its first homogeneous window.
    let mut stale = frame;
    stale.mode = ReadoutMode::Separate;
    let mut output = Screen([false; 128 * 32]);
    render(
        &mut output,
        Some(&stale),
        ReadoutMode::Midpoint,
        ScreenMode::Position,
        None,
    )
    .unwrap();
    let mut waiting = Screen([false; 128 * 32]);
    render(
        &mut waiting,
        None,
        ReadoutMode::Midpoint,
        ScreenMode::Position,
        None,
    )
    .unwrap();
    assert_eq!(output, waiting);
    assert_ne!(output, screen(&frame, ScreenMode::Position));
}

#[test]
fn coupled_midpoint_has_signed_calibrated_electrical_readout_including_null() {
    let samples = study();
    let positive = samples.iter().find(|sample| sample.x.0 == 10.0).unwrap();
    let window = |sample| {
        MeasuredWindow {
            sample: adc(sample),
            gain_a: PgaGain::X16,
            gain_b: PgaGain::X2,
        }
    };
    let input =
        |channel| InputCalibration::new(channel, VoltsPerAdcCount(1.65 / 2048.0), Polarity::Normal).unwrap();
    let evidence = DiagnosticEvidence {
        excitation: ExcitationEvidence::Unverified,
        sensor:     SensorIntegrity::Unverified,
    };
    let inputs = MidpointInputs::new(
        input(InputChannel::A),
        input(InputChannel::B),
        RmsVolts(0.0002),
        SignalLimits::new(PeakVolts(0.05), RmsVolts(0.0002)).unwrap(),
    )
    .unwrap();
    let phase = inputs
        .calibrate_phase(&window(positive), PeakVolts(0.001), evidence)
        .unwrap();
    let config = Readout::Midpoint(AmplifiedMidpoint::new(
        inputs,
        phase,
        Polarity::Normal,
        MidpointNormalization::ReferencePeakRatio,
    ));
    let positive_norm = positive.real.0.hypot(positive.imag.0);
    for sample in &samples {
        let reading = config.measure(&window(sample), evidence).unwrap();
        assert_eq!(reading.evidence.excitation, ExcitationEvidence::Present);
        // Neither the model nor a reference monitor measures sensor continuity.
        assert!(!reading.is_verified());
        let ElectricalReading::Midpoint(value) = reading.electrical else {
            panic!("midpoint")
        };
        let MidpointResponse::ReferencePeakRatio(value) = value.response else {
            panic!("ratio")
        };
        // Independent phasor oracle at the modeled terminals: signed RMS
        // projection / drive RMS. Peak/RMS factors cancel in this ratio.
        let expected_i = (sample.real.0 * positive.real.0 + sample.imag.0 * positive.imag.0)
            / positive_norm
            / 1000.0
            / 0.1;
        let expected_q = (sample.imag.0 * positive.real.0 - sample.real.0 * positive.imag.0)
            / positive_norm
            / 1000.0
            / 0.1;
        assert!((value.in_phase.0 as f64 - expected_i).abs() < 0.00015);
        assert!((value.quadrature.0 as f64 - expected_q).abs() < 0.00015);
        if sample.x.0 == 0.0 {
            assert_eq!(value.in_phase.0, 0.0);
            assert_eq!(value.quadrature.0, 0.0);
        } else {
            assert_eq!(value.in_phase.0.is_sign_positive(), sample.x.0.is_sign_positive());
        }
    }
}

#[test]
fn coupled_separate_secondaries_keep_loaded_magnitude_ratio() {
    let input =
        |channel| InputCalibration::new(channel, VoltsPerAdcCount(1.65 / 2048.0), Polarity::Normal).unwrap();
    let limits = SignalLimits::new(PeakVolts(0.05), RmsVolts(0.0002)).unwrap();
    let config = Readout::Separate(
        SeparateSecondaries::new(
            input(InputChannel::A),
            input(InputChannel::B),
            limits,
            limits,
            Polarity::Normal,
        )
        .unwrap(),
    );
    for sample in study() {
        let gain_a = PgaGain::X2;
        let gain_b = PgaGain::X4;
        let window = MeasuredWindow {
            sample: adc_phasors(sample.separate_a, sample.separate_b, gain_a, gain_b),
            gain_a,
            gain_b,
        };
        let reading = config
            .measure(
                &window,
                DiagnosticEvidence {
                    excitation: ExcitationEvidence::Unverified,
                    sensor:     SensorIntegrity::Unverified,
                },
            )
            .unwrap();
        assert!(!reading.is_verified());
        let ElectricalReading::Separate(value) = reading.electrical else {
            panic!("separate")
        };
        let a = sample.separate_a.real.0.hypot(sample.separate_a.imag.0);
        let b = sample.separate_b.real.0.hypot(sample.separate_b.imag.0);
        assert!((value.difference_over_sum.0 as f64 - (b - a) / (b + a)).abs() < 0.00015);
        assert!((value.first_peak.0 as f64 - std::f64::consts::SQRT_2 * a / 1000.0).abs() < 0.0001);
        assert!((value.second_peak.0 as f64 - std::f64::consts::SQRT_2 * b / 1000.0).abs() < 0.0001);
    }
}
