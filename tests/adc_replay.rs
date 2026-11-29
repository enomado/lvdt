use std::f64::consts::TAU;
use std::io::Write;
use std::process::{
    Command,
    Output,
    Stdio,
};

use lvdt::iq::pack_dual_adc;
use lvdt::lut::{
    ADC_MID_SCALE,
    LUT_LEN,
};

fn adc_word(k: usize, amplitude_a: f64, amplitude_b: f64) -> u32 {
    let sine = (TAU * k as f64 / LUT_LEN as f64).sin();
    // Quantize a common period before scaling. At 400/800 counts and
    // gains 4/8 the input amplitudes then match exactly, including rounding.
    let shared_period = (sine * 200.0).round();
    let adc = |amplitude: f64| (ADC_MID_SCALE as f64 + shared_period * (amplitude / 200.0)) as u16;
    pack_dual_adc(adc(amplitude_a), adc(amplitude_b))
}

fn record(bytes: &mut Vec<u8>, blocks: std::ops::RangeInclusive<u32>, a: f64, b: f64) {
    for number in blocks {
        bytes.extend(number.to_le_bytes());
        for k in 0..LUT_LEN {
            bytes.extend(adc_word(k, a, b).to_le_bytes());
        }
    }
}

fn replay(mode: &str, [gain_a, gain_b]: [&str; 2], bytes: &[u8]) -> Output {
    replay_with_gains(mode, &[gain_a, gain_b], bytes)
}

fn replay_with_gains(mode: &str, gains: &[&str], bytes: &[u8]) -> Output {
    let mut child = Command::new(env!("CARGO_BIN_EXE_lvdt"))
        .args(["adc-replay", mode])
        .args(gains)
        .arg("-")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    child.stdin.take().unwrap().write_all(bytes).unwrap();
    child.wait_with_output().unwrap()
}

#[test]
fn per_block_gains_reject_invalid_and_partial_records() {
    for (tail, expected) in [
        (&[4][..], "TruncatedBlockGains block=1 expected_bytes=2"),
        (&[3, 8][..], "InvalidBlockGain block=1 channel=A gain=3"),
        (&[4, 0][..], "InvalidBlockGain block=1 channel=B gain=0"),
        (&[0x83, 8][..], "InvalidBlockGain block=1 channel=A gain=3"),
        (&[4, 8, 0][..], "TruncatedBlock block=1 expected_bytes=512"),
        (&[0x84, 8, 0][..], "TruncatedBlock block=1 expected_bytes=512"),
    ] {
        let mut bytes = 1u32.to_le_bytes().to_vec();
        bytes.extend(tail);
        let output = replay_with_gains("separate", &["--block-gains"], &bytes);
        assert!(!output.status.success());
        assert!(output.stdout.is_empty());
        let stderr = String::from_utf8(output.stderr).unwrap();
        assert!(stderr.contains(expected), "{stderr}");
    }
}

fn assert_ratio(line: &str, expected_prefix: &str, expected_ratio: f32) {
    let (line, _) = line.split_once(" inter_period_a=").unwrap();
    let reading = line
        .strip_prefix(expected_prefix)
        .unwrap_or_else(|| panic!("{line}"));
    let ratio: f32 = reading.split_whitespace().next().unwrap().parse().unwrap();
    if expected_ratio == 0.0 {
        assert_eq!(ratio, 0.0, "{line}");
    } else {
        assert!((ratio - expected_ratio).abs() < 0.0002, "{line}");
    }
    assert!(line.ends_with("sensor=Unverified"), "{line}");
}

#[test]
fn mixed_gain_block_consumes_quarantine_and_is_rejected_outside_it() {
    const RECORD_SIZE: usize = 4 + 2 + LUT_LEN * 4;
    let mut bytes = Vec::new();
    for number in 1u32..=132 {
        let (pair, a, b) = match number {
            1..=66 => ([2, 2], 400.0, 800.0),
            67..=68 => ([4, 4], 2000.0, 0.0),
            _ => ([4, 4], 800.0, 400.0),
        };
        bytes.extend(number.to_le_bytes());
        bytes.extend(pair);
        for k in 0..LUT_LEN {
            bytes.extend(adc_word(k, a, b).to_le_bytes());
        }
    }
    let replay = |bytes: &[u8]| replay_with_gains("separate", &["--block-gains"], bytes);
    let legacy = replay(&bytes);
    assert!(legacy.status.success(), "{legacy:?}");

    bytes[66 * RECORD_SIZE + 4] |= 0x80;
    let mixed = replay(&bytes);
    assert!(mixed.status.success(), "{mixed:?}");
    assert_eq!(mixed.stdout, legacy.stdout);
    let stdout = String::from_utf8(mixed.stdout).unwrap();
    let lines: Vec<_> = stdout.lines().collect();
    assert_eq!(lines.len(), 2, "{stdout}");
    assert_ratio(
        lines[0],
        "frame block=66 sequence=66 mode=Separate gain_a=2 gain_b=2 ratio=",
        1.0 / 3.0,
    );
    assert_ratio(
        lines[1],
        "frame block=132 sequence=132 mode=Separate gain_a=4 gain_b=4 ratio=",
        -1.0 / 3.0,
    );

    bytes[68 * RECORD_SIZE + 4] |= 0x80;
    let outside = replay(&bytes[..69 * RECORD_SIZE]);
    assert!(!outside.status.success(), "{outside:?}");
    assert_eq!(
        outside.stderr,
        b"adc-replay: MixedGainOutsideQuarantine block=69\n"
    );
    assert_eq!(outside.stdout, format!("{}\n", lines[0]).as_bytes());
}

#[test]
fn midpoint_sign_null_gap_lost_reference_and_truncated_block() {
    let mut bytes = Vec::new();
    record(&mut bytes, 1..=66, -200.0, 800.0);
    record(&mut bytes, 67..=130, 0.0, 800.0);
    record(&mut bytes, 131..=135, -200.0, 800.0);
    record(&mut bytes, 136..=140, -1200.0, 800.0);
    // The two blocks after the gap still carry the old signal.
    record(&mut bytes, 143..=144, -200.0, 800.0);
    record(&mut bytes, 145..=208, 200.0, 800.0);
    record(&mut bytes, 209..=272, 0.0, 0.0);
    record(&mut bytes, 273..=400, 200.0, 800.0);
    bytes.pop().unwrap();

    let output = replay("midpoint-synthetic", ["4", "8"], &bytes);
    assert!(!output.status.success());
    let stderr = String::from_utf8(output.stderr).unwrap();
    assert!(
        stderr.contains("TruncatedBlock block=400 expected_bytes=512"),
        "{stderr}"
    );
    let stdout = String::from_utf8(output.stdout).unwrap();
    let lines: Vec<_> = stdout.lines().collect();
    assert_eq!(lines.len(), 6, "{stdout}");
    assert_ratio(
        lines[0],
        "frame block=66 sequence=66 mode=Midpoint gain_a=4 gain_b=8 ratio=",
        -0.5,
    );
    assert_ratio(
        lines[1],
        "frame block=130 sequence=130 mode=Midpoint gain_a=4 gain_b=8 ratio=",
        0.0,
    );
    assert_eq!(lines[2], "unavailable reason=Gap first_missing=141 missing=2");
    assert_ratio(
        lines[3],
        "frame block=208 sequence=206 mode=Midpoint gain_a=4 gain_b=8 ratio=",
        0.5,
    );
    assert_eq!(
        lines[4],
        "frame block=272 sequence=270 mode=Midpoint gain_a=4 gain_b=8 unavailable reason=Measurement(Input { channel: B, fault: LowFundamental }) inter_period_a=undefined in_period_residual_a=undefined inter_period_b=undefined in_period_residual_b=undefined"
    );
    assert!(lines[3].contains("inter_period_a=0.000000"), "{}", lines[3]);
    assert_ratio(
        lines[5],
        "frame block=336 sequence=334 mode=Midpoint gain_a=4 gain_b=8 ratio=",
        0.5,
    );
}

#[test]
fn separate_uses_recorded_gains_without_agc_and_midpoint_reports_missing_profile() {
    let mut bytes = Vec::new();
    record(&mut bytes, 1..=66, 800.0, 800.0);
    record(&mut bytes, 67..=130, 400.0, 800.0);
    record(&mut bytes, 131..=194, 200.0, 800.0);

    let output = replay("separate", ["4", "8"], &bytes);
    assert!(output.status.success(), "{:?}", output);
    let stdout = String::from_utf8(output.stdout).unwrap();
    let lines: Vec<_> = stdout.lines().collect();
    assert_eq!(lines.len(), 3, "{stdout}");
    for ((line, block), expected) in lines
        .into_iter()
        .zip([66, 130, 194])
        .zip([-1.0 / 3.0, 0.0, 1.0 / 3.0])
    {
        assert_ratio(
            line,
            &format!("frame block={block} sequence={block} mode=Separate gain_a=4 gain_b=8 ratio="),
            expected,
        );
    }

    let output = replay("midpoint", ["4", "8"], &bytes[..66 * (4 + LUT_LEN * 4)]);
    assert!(output.status.success(), "{:?}", output);
    assert_eq!(
        String::from_utf8(output.stdout)
            .unwrap()
            .split_once(" inter_period_a=")
            .unwrap()
            .0,
        "frame block=66 sequence=66 mode=Midpoint gain_a=4 gain_b=8 unavailable reason=MidpointSetup"
    );
}

#[test]
fn separate_withholds_weak_windows_and_publishes_fresh_zero() {
    let mut bytes = Vec::new();
    record(&mut bytes, 1..=66, 400.0, 800.0);
    record(&mut bytes, 67..=130, 10.0, 800.0);
    record(&mut bytes, 131..=194, 100.0, 100.0);
    record(&mut bytes, 195..=258, 400.0, 400.0);

    let output = replay("separate", ["64", "64"], &bytes);
    assert!(output.status.success(), "{output:?}");
    let stdout = String::from_utf8(output.stdout).unwrap();
    let lines: Vec<_> = stdout.lines().collect();
    assert_eq!(lines.len(), 4, "{stdout}");
    assert_ratio(
        lines[0],
        "frame block=66 sequence=66 mode=Separate gain_a=64 gain_b=64 ratio=",
        1.0 / 3.0,
    );
    assert_eq!(
        lines[1].split_once(" inter_period_a=").unwrap().0,
        "frame block=130 sequence=130 mode=Separate gain_a=64 gain_b=64 unavailable reason=Measurement(Input { channel: A, fault: LowFundamental })"
    );
    assert_eq!(
        lines[2].split_once(" inter_period_a=").unwrap().0,
        "frame block=194 sequence=194 mode=Separate gain_a=64 gain_b=64 unavailable reason=Measurement(LowCombinedAmplitude)"
    );
    assert_ratio(
        lines[3],
        "frame block=258 sequence=258 mode=Separate gain_a=64 gain_b=64 ratio=",
        0.0,
    );
}

#[test]
fn gap_at_end_discards_published_frame_and_partial_window() {
    let mut bytes = Vec::new();
    record(&mut bytes, 1..=70, 800.0, 800.0);
    record(&mut bytes, 72..=75, 200.0, 800.0);
    let output = replay("separate", ["4", "8"], &bytes);
    assert!(output.status.success(), "{:?}", output);
    let stdout = String::from_utf8(output.stdout).unwrap();
    let lines: Vec<_> = stdout.lines().collect();
    assert_eq!(lines.len(), 3, "{stdout}");
    assert!(lines[0].starts_with("frame block=66 "));
    assert_eq!(lines[1], "unavailable reason=Gap first_missing=71 missing=1");
    assert_eq!(lines[2], "unavailable reason=IncompleteWindow");
}

#[test]
fn empty_recording_truncated_number_and_duplicate_number_are_distinct() {
    let output = replay("separate", ["4", "8"], &[]);
    assert!(output.status.success(), "{:?}", output);
    assert_eq!(output.stdout, b"unavailable reason=EmptyRecording\n");
    let output = replay("separate", ["4", "8"], &[1, 0]);
    assert!(!output.status.success());
    assert!(
        String::from_utf8(output.stderr)
            .unwrap()
            .contains("TruncatedBlockNumber")
    );
    let mut bytes = Vec::new();
    record(&mut bytes, 1..=1, 800.0, 800.0);
    bytes.extend(1u32.to_le_bytes());
    let output = replay("separate", ["4", "8"], &bytes);
    assert!(!output.status.success());
    assert!(
        String::from_utf8(output.stderr)
            .unwrap()
            .contains("InvalidBlockNumber block=1")
    );
}
