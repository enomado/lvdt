use std::f64::consts::TAU;
use std::io::Write;
use std::process::{
    Command,
    Output,
    Stdio,
};

use lvdt::agc::GainControl;
use lvdt::display::{
    ScreenMode,
    format_frame,
    format_screen,
};
use lvdt::firmware::{
    Firmware,
    ReadoutMode,
    SMOOTHING_BLOCKS,
};
use lvdt::iq::pack_dual_adc;
use lvdt::lut::{
    ADC_MID_SCALE,
    LUT_LEN,
};
use lvdt::measurement::{
    DiagnosticEvidence,
    ExcitationEvidence,
    SensorIntegrity,
};
use lvdt::mechanical_scale::PositionUnavailable;
use lvdt::pga::PgaGain;
use lvdt::sampling::{
    AdcSampleBuffer,
    DmaEvent,
};
use lvdt::usb_cdc::stream::LINE_BYTES;
use lvdt::usb_cdc::{
    BlockNumber,
    format_sample,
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

/// Separate ratio (B − A)/(B + A) = 0.004 per µm of a linear transducer at
/// equal gains, with 1500 counts of common-mode amplitude.
const RATIO_PER_UM: f64 = 0.004;

fn record_position(
    bytes: &mut Vec<u8>,
    blocks: std::ops::RangeInclusive<u32>,
    position_um: impl Fn(u32) -> f64,
) {
    for number in blocks {
        let ratio = RATIO_PER_UM * position_um(number);
        record(bytes, number..=number, 1500. * (1. - ratio), 1500. * (1. + ratio));
    }
}

fn field(line: &str, key: &str) -> f64 {
    line.split_whitespace()
        .find_map(|field| field.strip_prefix(key))
        .unwrap_or_else(|| panic!("{key} missing: {line}"))
        .parse()
        .unwrap()
}

/// Runs `mechanical-points separate` on a recording at fixed gains 2/2.
/// `tag` keeps the files of concurrently running tests apart.
fn mechanical_points(tag: &str, plan: &str, max_spread: &str, bytes: &[u8]) -> (Output, Option<String>) {
    mechanical_points_with(tag, plan, &["--max-spread", max_spread], bytes)
}

/// `mechanical-points separate` with the `options` between the plateau
/// file and the gains.
fn mechanical_points_with(tag: &str, plan: &str, options: &[&str], bytes: &[u8]) -> (Output, Option<String>) {
    let dir = std::env::temp_dir();
    let [plan_path, table_path] = ["plateaus", "table"]
        .map(|name| dir.join(format!("lvdt-points-{tag}-{name}-{}.txt", std::process::id())));
    std::fs::write(&plan_path, plan).unwrap();
    let _ = std::fs::remove_file(&table_path);
    let mut child = Command::new(env!("CARGO_BIN_EXE_lvdt"))
        .args(["mechanical-points", "separate", "--plateaus"])
        .arg(&plan_path)
        .args(options)
        .args(["2", "2", "-"])
        .arg(&table_path)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    // A rejected plateau file ends the command before it reads stdin.
    let sent = child.stdin.take().unwrap().write_all(bytes);
    let output = child.wait_with_output().unwrap();
    if output.status.success() {
        sent.unwrap();
    }
    let table = std::fs::read_to_string(&table_path).ok();
    let _ = std::fs::remove_file(&plan_path);
    let _ = std::fs::remove_file(&table_path);
    (output, table)
}

/// Backlash of the down pass in `two_way_recording`.
const BACKLASH_UM: f64 = 1.5;
const TWO_WAY_UP: [i32; 9] = [-40, -30, -20, -10, 0, 10, 20, 30, 40];
const TWO_WAY_DOWN: [i32; 7] = [30, 20, 10, 0, -10, -20, -30];

/// A continuous recording of 200-block plateaus: up from −40 to +40 µm,
/// then down from +30 to −30 µm, where backlash leaves the core 1.5 µm
/// above the indicated coordinate. Every 20 µm of the up pass is a fit
/// point. Returns the recording and its plateau file.
fn two_way_recording() -> (Vec<u8>, String) {
    cycle_recording(&[0.])
}

/// `two_way_recording` repeated once per offset: in cycle c the core stands
/// `offsets[c]` µm above where it stood in the single pass, on both passes.
/// The plateau file numbers the cycles only if there are several, so one
/// offset gives the plain five-column file.
fn cycle_recording(offsets: &[f64]) -> (Vec<u8>, String) {
    let mut bytes = Vec::new();
    let mut plan = String::from("lvdt-plateaus-v1\n");
    let pass = TWO_WAY_UP.iter().map(|&x| (x, "up", f64::from(x))).chain(
        TWO_WAY_DOWN
            .iter()
            .map(|&x| (x, "down", f64::from(x) + BACKLASH_UM)),
    );
    let plateaus = offsets.iter().enumerate().flat_map(|(cycle, offset)| {
        pass.clone()
            .map(move |(x, approach, actual)| (cycle + 1, x, approach, actual + offset))
    });
    for (index, (cycle, x, approach, actual)) in plateaus.enumerate() {
        let first = 1 + 200 * index as u32;
        let last = first + 199;
        record_position(&mut bytes, first..=last, |_| actual);
        let role = if approach == "up" && x % 20 == 0 {
            "fit"
        } else {
            "check"
        };
        plan.push_str(&format!("{x} {approach} {first} {last} {role}"));
        if offsets.len() > 1 {
            plan.push_str(&format!(" {cycle}"));
        }
        plan.push('\n');
    }
    (bytes, plan)
}

#[test]
fn repeated_cycles_report_repeatability_two_way_offset_and_check_limit() {
    let (up, down) = (TWO_WAY_UP, TWO_WAY_DOWN);
    // Cycles stand 0.2 µm below, at and above the single pass. The table
    // takes their mean, so it sees the single pass.
    let (single_bytes, single_plan) = cycle_recording(&[0.]);
    let (_, single_table) = mechanical_points("cycles-single", &single_plan, "0.0001", &single_bytes);
    let single_table = single_table.unwrap();
    let run = |offset: f64, tag| {
        let (bytes, plan) = cycle_recording(&[-offset, 0., offset]);
        assert!(plan.lines().nth(1).unwrap().ends_with(" fit 1"), "{plan}");
        let (output, table) = mechanical_points_with(
            tag,
            &plan,
            &["--max-spread", "0.0001", "--max-check-error", "2"],
            &bytes,
        );
        let report = String::from_utf8(output.stdout.clone()).unwrap();
        eprintln!("offset {offset}:\n{report}");
        (output, report, table.unwrap())
    };
    let (output, report, table) = run(0.2, "cycles");
    assert!(output.status.success(), "{output:?}");
    let points = |table: &str| -> Vec<(f64, f64)> {
        table
            .lines()
            .skip(1)
            .filter(|l| !l.starts_with('#'))
            .map(|l| {
                let (x, e) = l.split_once(' ').unwrap();
                (x.parse().unwrap(), e.parse().unwrap())
            })
            .collect()
    };
    let (averaged, single) = (points(&table), points(&single_table));
    assert_eq!(averaged.len(), 5, "{table}");
    for ((x, e), (single_x, single_e)) in averaged.iter().zip(&single) {
        assert_eq!(x, single_x);
        // Within ADC quantization of the synthetic recording: 0.02 µm.
        assert!(
            (e - single_e).abs() < 0.02 * RATIO_PER_UM,
            "{table}\n{single_table}"
        );
    }
    // The endpoint tolerance reaches the windows of the outer cycles.
    let tolerance = field(table.lines().next().unwrap(), "end_tolerance=");
    assert!((tolerance / RATIO_PER_UM - 0.2).abs() < 0.02, "{table}");

    let lines: Vec<_> = report.lines().collect();
    let plateau_lines = lines.iter().filter(|l| l.starts_with("plateau ")).count();
    assert_eq!(plateau_lines, 3 * (up.len() + down.len()), "{report}");
    let repeatability: Vec<_> = lines.iter().filter(|l| l.starts_with("repeatability ")).collect();
    assert_eq!(repeatability.len(), up.len() + down.len(), "{report}");
    for line in &repeatability {
        assert!(line.contains(" cycles=3 "), "{line}");
        // Between cycles the core stood 0.4 µm apart.
        assert!((field(line, "range_um=") - 0.4).abs() < 0.05, "{line}");
    }
    let summary = lines
        .iter()
        .find(|l| l.starts_with("repeatability_summary "))
        .unwrap();
    assert!(summary.contains(" points=16 "), "{summary}");
    assert!((field(summary, "max_range_um=") - 0.4).abs() < 0.05, "{summary}");
    let approach: Vec<_> = lines.iter().filter(|l| l.starts_with("approach ")).collect();
    assert_eq!(approach.len(), down.len(), "{report}");
    for line in &approach {
        // The cycle offsets are common to both passes and cancel.
        assert!(
            (field(line, "up_minus_down_um=") + BACKLASH_UM).abs() < 0.05,
            "{line}"
        );
    }
    // The worst check is a down plateau of the upper cycle: backlash plus offset.
    let check = lines.iter().find(|l| l.starts_with("check_summary ")).unwrap();
    assert!(check.contains(" plateaus=33 "), "{check}");
    assert!(check.contains(" at_approach=down at_cycle=3 "), "{check}");
    assert!(check.ends_with(" unread_in_travel=0 beyond_travel=0"), "{check}");
    assert!((field(check, "max_abs_error_um=") - 1.7).abs() < 0.05, "{check}");

    // At ±1 µm between cycles the down checks of the upper cycle exceed the
    // 2 µm limit. The command fails but keeps the table and the report.
    let (output, report, table) = run(1., "cycles-inflated");
    assert!(!output.status.success());
    assert_eq!(points(&table).len(), 5, "{table}");
    let check = report.lines().find(|l| l.starts_with("check_summary ")).unwrap();
    assert!((field(check, "max_abs_error_um=") - 2.5).abs() < 0.05, "{check}");
    let summary = report
        .lines()
        .find(|l| l.starts_with("repeatability_summary "))
        .unwrap();
    assert!((field(summary, "max_range_um=") - 2.).abs() < 0.05, "{summary}");
    let error = String::from_utf8(output.stderr).unwrap();
    assert!(error.contains("мкм down цикл 3: ошибка +"), "{error}");
    assert!(error.contains("выше --max-check-error 2"), "{error}");
    assert!(error.contains("таблица записана в "), "{error}");
    // Only down checks of cycle 3 exceed 2 µm: 1.5 + 1 against 1.5 + 0.
    assert!(
        !error.contains("цикл 2:") && !error.contains(" up цикл"),
        "{error}"
    );
}

#[test]
fn mechanical_points_average_settled_plateaus_and_report_two_way_offset() {
    // The first 2 blocks are quarantine, so windows end at 66, 130, …: only
    // the first plateau starts with an aligned window, every later one has
    // a window that straddles its edge.
    let (up, down) = (TWO_WAY_UP, TWO_WAY_DOWN);
    let fit = |x: i32| x % 20 == 0;
    let (bytes, plan) = two_way_recording();
    let (output, table) = mechanical_points("offset", &plan, "0.0001", &bytes);
    assert!(output.status.success(), "{output:?}");
    let report = String::from_utf8(output.stdout).unwrap();
    let table = table.unwrap();

    // The table holds the fit plateaus in recording order, one line each,
    // matching the frames of `adc-replay` on the same plateau.
    let replay = replay("separate", ["2", "2"], &bytes);
    let frames = String::from_utf8(replay.stdout).unwrap();
    let frame_ratio = |block: u32| {
        let line = frames
            .lines()
            .find(|l| l.starts_with(&format!("frame block={block} ")))
            .unwrap();
        field(line, "ratio=")
    };
    let points: Vec<_> = table.lines().skip(1).filter(|l| !l.starts_with('#')).collect();
    assert_eq!(table.lines().next(), Some("lvdt-mechanical-v1 separate-ratio"));
    assert_eq!(points.len(), 5, "{table}");
    for (line, (index, x)) in points.iter().zip(up.iter().enumerate().filter(|(_, &x)| fit(x))) {
        // The last whole window of each plateau ends at its last full 64.
        let last = 200 * (index as u32 + 1);
        let block = last - (last - 2) % 64;
        assert_eq!(*line, format!("{x} {:.6}", frame_ratio(block)), "{table}");
    }

    let lines: Vec<_> = report.lines().collect();
    let plateau_lines: Vec<_> = lines.iter().filter(|l| l.starts_with("plateau ")).collect();
    assert_eq!(plateau_lines.len(), up.len() + down.len(), "{report}");
    for line in &plateau_lines {
        // Identical periods within a plateau: every window reads alike.
        assert_eq!(field(line, "spread="), 0., "{line}");
        assert!(field(line, "frames=") >= 2., "{line}");
        let x = field(line, "position_um=");
        let actual = if line.contains(" approach=up ") {
            x
        } else {
            x + BACKLASH_UM
        };
        let reading = field(line, "reading_um=");
        assert!((reading - actual).abs() < 0.05, "{line}");
    }
    assert!(plateau_lines[0].contains(" frames=3 "), "{report}");
    assert!(
        lines
            .iter()
            .any(|l| l.starts_with("calibration axis=separate-ratio degree=1 points=5 "))
    );
    let approach: Vec<_> = lines.iter().filter(|l| l.starts_with("approach ")).collect();
    assert_eq!(approach.len(), down.len(), "{report}");
    for line in &approach {
        let difference = field(line, "up_minus_down_um=");
        assert!((difference + BACKLASH_UM).abs() < 0.05, "{line}");
    }
    let summary = lines.iter().find(|l| l.starts_with("approach_summary ")).unwrap();
    assert!(summary.contains(" coordinates=7 "), "{summary}");
    assert!((field(summary, "max_abs_up_minus_down_um=") - BACKLASH_UM).abs() < 0.05);
    eprintln!("{report}");
}

// `lvdt mechanical-calibration --rust` output for the tables of
// `firmware_scale_inverts_live_frames_like_adc_replay`. The generated code
// names its types through `mechanical_scale`, as in `readout_config`.
mod generated_line {
    use lvdt::mechanical_scale;
    include!("data/mechanical_line.rs");
}
mod generated_quintic {
    use lvdt::mechanical_scale;
    include!("data/mechanical_quintic.rs");
}

/// GainControl of a recording at fixed gains: like `adc-replay` with
/// `gain-a gain-b`, AGC requests are not applied.
struct FixedGains(PgaGain, PgaGain);

impl GainControl for FixedGains {
    fn gain_a(&self) -> PgaGain {
        self.0
    }
    fn gain_b(&self) -> PgaGain {
        self.1
    }
    fn set_gain_a(&mut self, _: PgaGain) {
    }
    fn set_gain_b(&mut self, _: PgaGain) {
    }
}

#[test]
fn firmware_scale_inverts_live_frames_like_adc_replay() {
    // A saturating characteristic e = 0.004 x − 4·10⁻⁷ x³ that a line
    // cannot follow. Fit plateaus every 10 µm on ±40 µm, an interior check
    // plateau and one 1.5 µm past the upper end. The core jitters by
    // ±0.05 µm in 50-block steps, so endpoint windows scatter around the
    // table mean and need the end tolerance.
    let ratio = |x: f64| 0.004 * x - 4e-7 * x * x * x;
    let jitter = |block: u32| 0.05 * (f64::from(block / 50 % 3) - 1.);
    let coordinates = [-40., -30., -20., -10., 0., 10., 20., 30., 40., -13.5, 41.5];
    let mut bytes = Vec::new();
    let mut plan = String::new();
    for (index, x) in coordinates.into_iter().enumerate() {
        let first = 1 + 400 * index as u32;
        let last = first + 399;
        for block in first..=last {
            let r = ratio(x + jitter(block));
            record(&mut bytes, block..=block, 1500. * (1. - r), 1500. * (1. + r));
        }
        let role = if index < 9 { "fit" } else { "check" };
        plan.push_str(&format!("{x} up {first} {last} {role}\n"));
    }
    let dir = std::env::temp_dir();
    for (tag, header, code, generated) in [
        (
            "line",
            "",
            include_str!("data/mechanical_line.rs"),
            generated_line::mechanical_calibration as fn() -> _,
        ),
        (
            "quintic",
            " degree=5",
            include_str!("data/mechanical_quintic.rs"),
            generated_quintic::mechanical_calibration,
        ),
    ] {
        let (output, table) = mechanical_points_with(
            &format!("scale-{tag}"),
            &format!("lvdt-plateaus-v1{header}\n{plan}"),
            &["--max-spread", "0.01"],
            &bytes,
        );
        assert!(output.status.success(), "{output:?}");
        let table = table.unwrap();
        assert!(table.contains(" end_tolerance="), "{table}");
        let path = dir.join(format!("lvdt-scale-{tag}-{}.txt", std::process::id()));
        std::fs::write(&path, &table).unwrap();

        // The committed code is what the generator prints for this table.
        let rust = Command::new(env!("CARGO_BIN_EXE_lvdt"))
            .args(["mechanical-calibration", "--rust"])
            .arg(&path)
            .output()
            .unwrap();
        assert!(rust.status.success(), "{rust:?}");
        let rust = String::from_utf8(rust.stdout).unwrap();
        assert!(
            rust == code,
            "tests/data/mechanical_{tag}.rs отстал от генератора, новый текст:\n{rust}"
        );

        // Positions printed by `adc-replay --mechanical`, by frame block.
        let mut child = Command::new(env!("CARGO_BIN_EXE_lvdt"))
            .args(["adc-replay", "separate", "--mechanical"])
            .arg(&path)
            .args(["2", "2", "-"])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        child.stdin.take().unwrap().write_all(&bytes).unwrap();
        let replay = child.wait_with_output().unwrap();
        let _ = std::fs::remove_file(&path);
        assert!(replay.status.success());
        let replay: Vec<(u32, String)> = String::from_utf8(replay.stdout)
            .unwrap()
            .lines()
            .filter_map(|line| {
                let position = line
                    .split_whitespace()
                    .find(|f| f.starts_with("position_um=") || f.starts_with("position_unavailable="))?;
                Some((field(line, "block=") as u32, position.to_owned()))
            })
            .collect();

        // The firmware path: the same blocks through `Firmware`, and the
        // generated scale applied to each valid frame.
        let scale = generated().unwrap();
        let mut firmware = Firmware::new(SMOOTHING_BLOCKS, None);
        let mut pga = FixedGains(PgaGain::X2, PgaGain::X2);
        let evidence = DiagnosticEvidence {
            excitation: ExcitationEvidence::Unverified,
            sensor:     SensorIntegrity::Unverified,
        };
        let mut located = Vec::new();
        for (index, chunk) in bytes.chunks_exact(4 + 4 * LUT_LEN).enumerate() {
            let mut block: AdcSampleBuffer = [0; LUT_LEN];
            for (sample, word) in block.iter_mut().zip(chunk[4..].chunks_exact(4)) {
                *sample = u32::from_le_bytes(word.try_into().unwrap());
            }
            let event = firmware.push_dma(DmaEvent::Ready(&block), &mut pga, ReadoutMode::Separate, evidence);
            if let DmaEvent::Ready(frame) = event {
                // The board's USB CDC line ends in the replay's field; a
                // rejected window, which the replay prints without one,
                // says NoReading.
                let position = frame.position(&scale);
                let mut line = heapless::String::<LINE_BYTES>::new();
                format_sample(
                    frame.window.sample,
                    BlockNumber(index as u32 + 1),
                    Some(position),
                    &mut line,
                )
                .unwrap();
                let field = line.trim_end().rsplit(' ').next().unwrap().to_owned();
                let (top, bottom) = format_screen(&frame, ScreenMode::Position, Some(&scale));
                let Ok(_) = frame.reading else {
                    assert_eq!(field, "position_unavailable=NoReading");
                    assert_eq!(
                        (top, bottom),
                        format_frame(&frame, ScreenMode::Position),
                        "отвергнутое окно сохраняет электрический экран"
                    );
                    continue;
                };
                // The OLED shows the same position to two decimals above
                // the electrical readout.
                assert_eq!(bottom, format_frame(&frame, ScreenMode::Position).0);
                match position {
                    Ok(x) => assert_eq!(top.as_str(), format!("X?{:>+8.2}um", x.0)),
                    Err(PositionUnavailable::OutsideCalibration) => assert_eq!(top.as_str(), "OUT OF RANGE"),
                    Err(other) => unreachable!("Separate под Separate: {other:?}"),
                }
                located.push((index as u32 + 1, field));
            }
        }
        assert_eq!(located, replay, "{tag}");

        // Every settled endpoint window reads, the plateau past the end
        // does not, and the interior check lands near its coordinate.
        let settled = |plateau: u32| {
            located
                .iter()
                .filter(move |(block, _)| (block - 64) / 400 == plateau && (block - 64) % 400 <= 400 - 64)
        };
        let ends: Vec<_> = settled(0).chain(settled(8)).collect();
        assert!(ends.len() >= 2 * 5, "{tag}: {ends:?}");
        assert!(
            ends.iter().all(|(_, p)| p.starts_with("position_um=")),
            "{tag}: {ends:?}"
        );
        assert!(
            settled(10).all(|(_, p)| p == "position_unavailable=OutsideCalibration"),
            "{tag}"
        );
        let check: Vec<f64> = settled(9)
            .map(|(_, p)| p.strip_prefix("position_um=").unwrap().parse().unwrap())
            .collect();
        let worst = check.iter().map(|x| (x + 13.5).abs()).fold(0., f64::max);
        eprintln!(
            "{tag}: {} frames, check plateau at −13.5 µm off by {worst:.3} µm",
            located.len()
        );
        match tag {
            // The line misses the cubic term by about 1 µm here.
            "line" => assert!(worst > 0.3, "{worst}"),
            _ => assert!(worst < 0.1, "{worst}"),
        }
    }
}

/// Plateaus at −10, 0 and 10 µm. The core creeps by 1 µm across the
/// second one, and block 451 of the third is missing.
fn creep_recording() -> Vec<u8> {
    let mut bytes = Vec::new();
    record_position(&mut bytes, 1..=200, |_| -10.);
    record_position(&mut bytes, 201..=400, |block| f64::from(block - 201) / 200.);
    record_position(&mut bytes, 401..=450, |_| 10.);
    record_position(&mut bytes, 452..=600, |_| 10.);
    bytes
}

/// Runs `mechanical-points separate --find-plateaus` at fixed gains 2/2.
fn find_plateaus(max_spread: &str, bytes: &[u8]) -> Output {
    let mut child = Command::new(env!("CARGO_BIN_EXE_lvdt"))
        .args([
            "mechanical-points",
            "separate",
            "--find-plateaus",
            "--max-spread",
            max_spread,
            "2",
            "2",
            "-",
        ])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    child.stdin.take().unwrap().write_all(bytes).unwrap();
    child.wait_with_output().unwrap()
}

/// First and last block of each draft plateau line.
fn draft_blocks(draft: &str) -> Vec<[u32; 2]> {
    draft
        .lines()
        .skip(1)
        .filter(|l| !l.starts_with('#'))
        .map(|line| {
            let fields: Vec<_> = line.split_whitespace().collect();
            assert_eq!(fields[..2], ["?", "?"], "{line}");
            assert_eq!(fields[4], "?", "{line}");
            [fields[2].parse().unwrap(), fields[3].parse().unwrap()]
        })
        .collect()
}

#[test]
fn every_window_of_a_noisy_endpoint_plateau_reads_within_end_tolerance() {
    // Fit plateaus of 600 blocks every 20 µm on ±40 µm, then a check plateau
    // 1.5 µm past the upper end. The core jitters by ±0.05 µm in 50-block
    // steps, so the windows of one plateau read differently and about half
    // of them fall beyond its mean.
    let jitter = |block: u32| 0.05 * (f64::from(block / 50 % 3) - 1.);
    let coordinates = [-40., -20., 0., 20., 40., 41.5];
    let mut bytes = Vec::new();
    let mut plan = String::from("lvdt-plateaus-v1\n");
    for (index, x) in coordinates.into_iter().enumerate() {
        let first = 1 + 600 * index as u32;
        let last = first + 599;
        record_position(&mut bytes, first..=last, |block| x + jitter(block));
        let role = if x == 41.5 { "check" } else { "fit" };
        plan.push_str(&format!("{x} up {first} {last} {role}\n"));
    }
    let (output, table) = mechanical_points("noisy", &plan, "0.01", &bytes);
    assert!(output.status.success(), "{output:?}");
    let table = table.unwrap();
    let header = table.lines().next().unwrap();
    let tolerance = field(header, "end_tolerance=");
    assert!(tolerance > 0., "{table}");
    let report = String::from_utf8(output.stdout).unwrap();
    assert!(
        report.contains(&format!(" end_tolerance={tolerance:.9e}")),
        "{report}"
    );
    let beyond = report.lines().find(|l| l.contains("position_um=41.5 ")).unwrap();
    assert!(beyond.ends_with(" reading=OutsideCalibration"), "{beyond}");

    // Live windows through `adc-replay --mechanical` with this table, and
    // with the same table without the tolerance.
    let path = std::env::temp_dir().join(format!("lvdt-noisy-table-{}.txt", std::process::id()));
    let windows = |table: &str| {
        std::fs::write(&path, table).unwrap();
        let mut child = Command::new(env!("CARGO_BIN_EXE_lvdt"))
            .args(["adc-replay", "separate", "--mechanical"])
            .arg(&path)
            .args(["2", "2", "-"])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        child.stdin.take().unwrap().write_all(&bytes).unwrap();
        let output = child.wait_with_output().unwrap();
        assert!(output.status.success());
        let frames = String::from_utf8(output.stdout).unwrap();
        // Endpoint windows with all 64 blocks inside the plateau, and the
        // readable count of the plateau past the end.
        let mut ends = Vec::new();
        let mut beyond_readable = 0;
        for line in frames.lines().filter(|l| l.starts_with("frame ")) {
            let block = field(line, "block=") as u32;
            let plateau = (block - 64) / 600;
            if (block - 64) % 600 > 600 - 64 {
                continue;
            }
            match plateau {
                0 | 4 => ends.push(line.contains(" position_um=")),
                5 => beyond_readable += usize::from(line.contains(" position_um=")),
                _ => (),
            }
        }
        (ends, beyond_readable)
    };
    let (ends, beyond_readable) = windows(&table);
    let without = table.replace(&format!(" end_tolerance={tolerance:.6}"), "");
    assert_ne!(without, table);
    let (ends_without, _) = windows(&without);
    let _ = std::fs::remove_file(&path);
    assert!(ends.len() >= 2 * 8, "{}", ends.len());
    assert!(ends.iter().all(|&readable| readable), "{ends:?}");
    assert_eq!(beyond_readable, 0);
    // Without the tolerance some endpoint windows fall past the mean.
    let outside = ends_without.iter().filter(|&&readable| !readable).count();
    eprintln!(
        "end_tolerance={tolerance}: {} endpoint windows readable, {outside} of {} outside without it",
        ends.len(),
        ends_without.len()
    );
    assert!(outside > 0 && outside < ends_without.len(), "{ends_without:?}");
}

#[test]
fn draft_plateaus_reproduce_the_report_once_coordinates_are_filled_in() {
    let (bytes, plan) = two_way_recording();
    let output = find_plateaus("0.0001", &bytes);
    assert!(output.status.success(), "{output:?}");
    let draft = String::from_utf8(output.stdout).unwrap();
    assert!(draft.starts_with("lvdt-plateaus-v1\n"), "{draft}");
    let found = draft_blocks(&draft);
    let planned: Vec<Vec<&str>> = plan
        .lines()
        .skip(1)
        .map(|l| l.split_whitespace().collect())
        .collect();
    assert_eq!(found.len(), planned.len(), "{draft}");
    // Each draft plateau lies inside the planned one: the windows that
    // straddle a move are left out.
    let mut filled = String::from("lvdt-plateaus-v1\n");
    for ([first, last], planned) in found.iter().zip(&planned) {
        let [x, approach, planned_first, planned_last, role] = planned[..] else {
            unreachable!()
        };
        assert!(
            planned_first.parse::<u32>().unwrap() <= *first && *last <= planned_last.parse().unwrap(),
            "{draft}"
        );
        filled.push_str(&format!("{x} {approach} {first} {last} {role}\n"));
    }
    // The placeholders keep the draft itself from loading.
    let (output, table) = mechanical_points("draft-raw", &draft, "0.0001", &bytes);
    assert!(!output.status.success() && table.is_none());
    assert!(
        String::from_utf8(output.stderr)
            .unwrap()
            .contains("строка 4: координата")
    );

    let report = |plan: &str, tag| {
        let (output, _) = mechanical_points(tag, plan, "0.0001", &bytes);
        assert!(output.status.success(), "{output:?}");
        let text = String::from_utf8(output.stdout).unwrap();
        text.lines()
            .map(|line| {
                line.split_whitespace()
                    .filter(|f| !f.starts_with("blocks="))
                    .collect::<Vec<_>>()
                    .join(" ")
            })
            .collect::<Vec<_>>()
    };
    assert_eq!(report(&filled, "draft-filled"), report(&plan, "draft-plan"));

    // The creeping plateau yields no draft line and does not join a
    // neighbour; the gap splits off the window before it.
    let output = find_plateaus("0.0001", &creep_recording());
    assert!(output.status.success(), "{output:?}");
    let draft = String::from_utf8(output.stdout).unwrap();
    assert_eq!(draft_blocks(&draft), [[3, 194], [454, 581]], "{draft}");
}

#[test]
fn mechanical_points_reject_creeping_and_interrupted_plateaus_without_a_table() {
    let bytes = creep_recording();
    let plan = "lvdt-plateaus-v1\n-10 up 1 200 fit\n0 up 201 400 fit\n10 up 401 600 fit\n";
    let (output, table) = mechanical_points("creep", plan, "0.0001", &bytes);
    assert!(!output.status.success());
    assert!(table.is_none());
    let error = String::from_utf8(output.stderr).unwrap();
    assert!(
        error.contains("строка 3: площадка 0 мкм up цикл 1: разброс "),
        "{error}"
    );
    assert!(
        error.contains(
            "строка 4: площадка 10 мкм up цикл 1: разрыв записи внутри площадки, нет блоков 451–451"
        ),
        "{error}"
    );
    assert!(!error.contains("строка 2"), "{error}");

    // A dead input gives windows, but none with a readout.
    let mut bytes = Vec::new();
    record(&mut bytes, 1..=200, 0., 0.);
    let (output, table) = mechanical_points("dead", "lvdt-plateaus-v1\n0 up 1 200 fit\n", "0.0001", &bytes);
    assert!(!output.status.success() && table.is_none());
    let error = String::from_utf8(output.stderr).unwrap();
    assert!(
        error.contains("нет валидного кадра в блоках 1–200 (кадров с отказом 3)"),
        "{error}"
    );
}
