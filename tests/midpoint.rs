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
use lvdt::pga::PgaGain;

#[derive(Clone, Copy)]
struct Millivolts(f64);

#[derive(Clone, Copy)]
struct Micrometers(f64);

struct Midpoint {
    x:    Micrometers,
    real: Millivolts,
    imag: Millivolts,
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
                x:    Micrometers(fields[column("x_um")].parse().unwrap()),
                real: Millivolts(fields[column("midpoint_real_mv")].parse().unwrap()),
                imag: Millivolts(fields[column("midpoint_imag_mv")].parse().unwrap()),
            });
        }
    }
    assert_eq!(count, 10);
    assert_eq!(samples.len(), 5);
    samples
}

fn adc(sample: &Midpoint) -> DemodulatedSample {
    let mut block = [0; LUT_LEN];
    for (k, pair) in block.iter_mut().enumerate() {
        let angle = std::f64::consts::TAU * k as f64 / LUT_LEN as f64;
        // Ideal AC front end: bias 1.65 V, gain 16 on M-R, gain 2 on a
        // 0.1 V RMS source monitor; actual board bias/headroom is unverified.
        let a_v = std::f64::consts::SQRT_2
            * PgaGain::X16.as_num() as f64
            * (sample.real.0 * angle.sin() + sample.imag.0 * angle.cos())
            / 1000.0;
        let b_v = std::f64::consts::SQRT_2 * PgaGain::X2.as_num() as f64 * 0.1 * angle.sin();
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

fn screen(sample: &DemodulatedSample, mode: ScreenMode) -> Screen {
    let mut output = Screen([false; 128 * 32]);
    render(&mut output, sample, PgaGain::X16, PgaGain::X2, mode).unwrap();
    output
}

#[test]
fn midpoint_direction_survives_iq_but_is_lost_in_current_position_screen() {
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
    assert_eq!(
        screen(&left, ScreenMode::Position),
        screen(&right, ScreenMode::Position)
    );
    assert_ne!(
        screen(&left, ScreenMode::Phase),
        screen(&right, ScreenMode::Phase)
    );
}

#[test]
fn valid_midpoint_null_is_rejected_by_current_individual_winding_quality() {
    let samples = study();
    let centre = adc(samples.iter().find(|sample| sample.x.0 == 0.0).unwrap());
    assert_eq!(centre.a.magnitude(), 0.0);
    assert!(channel_quality(centre.a, centre.stats_a).low_signal);
    assert!(channel_quality(centre.b, centre.stats_b).ok());
}
