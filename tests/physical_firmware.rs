//! Coupled transient magnetics -> loaded terminal waveforms -> ADC -> actual
//! Firmware::push (64 periods, live PGA) -> electrical reading -> OLED text.
//! Ideal monitor/bias/gain fixtures are not a board profile or sensor fit.

use std::fs;
use std::io::Write;
use std::path::PathBuf;
use std::process::{
    Command,
    Stdio,
};
use std::sync::OnceLock;

use lvdt::agc::GainControl;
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
    SMOOTHING_BLOCKS,
};
use lvdt::iq::{
    DemodulatedSample,
    demodulate_block,
    pack_dual_adc,
};
use lvdt::lut::{
    ADC_MID_SCALE,
    IQ_AMPLITUDE,
    LUT_LEN,
};
use lvdt::measurement::{
    DiagnosticEvidence,
    ElectricalReading,
    ExcitationEvidence,
    InputCalibration,
    InputChannel,
    InputFault,
    Measurement,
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
use lvdt::readout_config::separate_readout;
use lvdt::sampling::{
    AdcSampleBuffer,
    DmaEvent,
};

const UNKNOWN: DiagnosticEvidence = DiagnosticEvidence {
    excitation: ExcitationEvidence::Unverified,
    sensor:     SensorIntegrity::Unverified,
};

struct ReadoutSetup {
    mode:  ReadoutMode,
    swap:  bool,
    phase: f32,
    fixed: [f64; 2],
}

struct Case {
    name:     String,
    setup:    ReadoutSetup,
    expected: [f64; 2],
    peaks:    [f64; 2],
    samples:  Vec<[f64; 2]>,
}

struct AdcSampleOffset(f64);

struct DriveStep {
    setup:   ReadoutSetup,
    settled: [f64; 2],
    periods: Vec<Vec<[f64; 2]>>,
    offset:  AdcSampleOffset,
}

struct Study {
    cases:       Vec<Case>,
    drive_steps: Vec<DriveStep>,
    loss:        Vec<[f64; 2]>,
}

/// CSV records of `scripts/physical_firmware_study.py` with the given arguments.
fn model_fixture(args: &[&str]) -> String {
    let output = Command::new("python3")
        .env("PYTHONDONTWRITEBYTECODE", "1")
        .arg(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/scripts/physical_firmware_study.py"
        ))
        .args(args)
        .output()
        .expect("Python 3 coupled transient model");
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    String::from_utf8(output.stdout).unwrap()
}

fn study() -> &'static Study {
    static STUDY: OnceLock<Study> = OnceLock::new();
    STUDY.get_or_init(|| {
        let fixture = model_fixture(&[]);
        let mut result = Study {
            cases:       Vec::new(),
            drive_steps: Vec::new(),
            loss:        Vec::new(),
        };
        let mut loss = false;
        for line in fixture.lines() {
            let f: Vec<_> = line.split(',').collect();
            let number = |k: usize| f[k].parse::<f64>().unwrap();
            let mode = |k: usize| {
                match f[k] {
                    "separate" => ReadoutMode::Separate,
                    "midpoint" => ReadoutMode::Midpoint,
                    value => panic!("unknown topology: {value}"),
                }
            };
            match f[0] {
                "case" => {
                    result.cases.push(Case {
                        name:     f[1].into(),
                        setup:    ReadoutSetup {
                            mode:  mode(2),
                            swap:  f[3] == "1",
                            phase: number(4) as f32,
                            fixed: [number(5), number(6)],
                        },
                        expected: [number(7), number(8)],
                        peaks:    [number(9), number(10)],
                        samples:  Vec::new(),
                    })
                }
                "drive_step" => {
                    result.drive_steps.push(DriveStep {
                        setup:   ReadoutSetup {
                            mode:  mode(1),
                            swap:  false,
                            phase: number(2) as f32,
                            fixed: [number(3), number(4)],
                        },
                        settled: [number(5), number(6)],
                        periods: Vec::new(),
                        offset:  AdcSampleOffset(number(7)),
                    })
                }
                "period" => result.drive_steps.last_mut().unwrap().periods.push(Vec::new()),
                "loss" => loss = true,
                "sample" if loss => result.loss.push([number(1), number(2)]),
                "sample" => {
                    let samples = match result.drive_steps.last_mut() {
                        Some(step) => step.periods.last_mut().unwrap(),
                        None => &mut result.cases.last_mut().unwrap().samples,
                    };
                    samples.push([number(1), number(2)]);
                }
                _ => panic!("unknown fixture record"),
            }
        }
        assert_eq!(result.cases.len(), 37);
        assert_eq!(result.loss.len(), 66 * LUT_LEN);
        for case in &result.cases {
            assert_eq!(case.samples.len(), LUT_LEN);
        }
        assert_eq!(result.drive_steps.len(), 6);
        for step in &result.drive_steps {
            assert!(step.periods.len() >= 3);
            assert!(step.periods.iter().all(|period| period.len() == LUT_LEN));
        }
        result
    })
}

fn case(name: &str) -> &'static Case {
    study().cases.iter().find(|c| c.name == name).unwrap()
}

struct Pga {
    a:      PgaGain,
    b:      PgaGain,
    writes: [u32; 2],
}

impl Pga {
    fn new(a: PgaGain, b: PgaGain) -> Self {
        Self { a, b, writes: [0; 2] }
    }

    fn gains(&self) -> (PgaGain, PgaGain) {
        (self.a, self.b)
    }
}

impl GainControl for Pga {
    fn gain_a(&self) -> PgaGain {
        self.a
    }
    fn gain_b(&self) -> PgaGain {
        self.b
    }
    fn set_gain_a(&mut self, gain: PgaGain) {
        self.writes[0] += 1;
        self.a = gain;
    }
    fn set_gain_b(&mut self, gain: PgaGain) {
        self.writes[1] += 1;
        self.b = gain;
    }
}

fn firmware(case: &Case, residual: f32, normalization: MidpointNormalization) -> Firmware {
    firmware_with_blocks(&case.setup, residual, normalization, SMOOTHING_BLOCKS)
}

fn firmware_with_blocks(
    setup: &ReadoutSetup,
    residual: f32,
    normalization: MidpointNormalization,
    blocks: u32,
) -> Firmware {
    let channel = |k| if k == 0 { InputChannel::A } else { InputChannel::B };
    let input = |k: usize| {
        InputCalibration::new(
            channel(k),
            VoltsPerAdcCount((3.3 / 4096. / setup.fixed[k]) as f32),
            Polarity::Normal,
        )
        .unwrap()
    };
    let (s, r) = if setup.swap { (1, 0) } else { (0, 1) };
    let inputs = MidpointInputs::new(
        input(s),
        input(r),
        RmsVolts(residual),
        SignalLimits::new(PeakVolts(0.0001), RmsVolts(residual)).unwrap(),
    )
    .unwrap();
    let mut profile = MidpointProfile::new(inputs, normalization, Polarity::Normal);
    // Explicit ideal gain/phase law: instantaneous PGA multiplication; every
    // acquired pair is calibrated. The production None profile stays untouched.
    for a in PgaGain::ALL {
        for b in PgaGain::ALL {
            profile.set_phase(a, b, PhaseCalibration::new(Radians(setup.phase)).unwrap());
        }
    }
    let mut firmware = Firmware::new(blocks, Some(profile));
    firmware.select_mode(setup.mode);
    firmware
}

// Input-plane volts: apply declared fixed gain and CURRENT PGA before rounding.
// Noise/DC are added before these gains too. No sine replaces model harmonics.
fn adc(
    pga: &Pga,
    fixed: [f64; 2],
    values: &[[f64; 2]],
    sequence: u32,
    noise: f64,
    dc: f64,
) -> DemodulatedSample {
    demodulate_block(&adc_words(pga, fixed, values, sequence, noise, dc), sequence)
}

fn adc_words(
    pga: &Pga,
    fixed: [f64; 2],
    values: &[[f64; 2]],
    sequence: u32,
    noise: f64,
    dc: f64,
) -> AdcSampleBuffer {
    let mut packed = [0; LUT_LEN];
    for (k, pair) in packed.iter_mut().enumerate() {
        let code = |channel: usize, gain: PgaGain| {
            // Deterministic uniform pseudonoise, different at every block/sample.
            let mut bits =
                (sequence as u64 * 256 + k as u64 * 2 + channel as u64 + 1).wrapping_mul(0x9e3779b97f4a7c15);
            bits = (bits ^ (bits >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
            let random = ((bits ^ (bits >> 27)) >> 11) as f64 / (1u64 << 53) as f64 * 2. - 1.;
            let v = (values[k][channel] + random * noise + if channel == 0 { dc } else { 0. })
                * fixed[channel]
                * gain.as_num() as f64;
            (ADC_MID_SCALE + (v * 4096. / 3.3).round() as i32).clamp(0, 4095) as u16
        };
        *pair = pack_dual_adc(code(0, pga.a), code(1, pga.b));
    }
    packed
}

fn reading(frame: &ReadoutFrame) -> [f64; 2] {
    electrical_components(frame.reading.unwrap())
}

fn electrical_components(measurement: Measurement) -> [f64; 2] {
    assert!(!measurement.is_verified());
    match measurement.electrical {
        ElectricalReading::Separate(v) => [v.difference_over_sum.0 as f64, 0.],
        ElectricalReading::Midpoint(v) => {
            match v.response {
                MidpointResponse::ReferencePeakRatio(v) => [v.in_phase.0 as f64, v.quadrature.0 as f64],
                MidpointResponse::InputPeakVolts(v) => [v.in_phase.0 as f64, v.quadrature.0 as f64],
            }
        }
    }
}

struct Run {
    frames:  Vec<ReadoutFrame>,
    changes: usize,
    gains:   (PgaGain, PgaGain),
}

fn run(case: &Case, start: PgaGain, noise: f64, dc: f64, normalization: MidpointNormalization) -> Run {
    let residual = if case.name.contains("nonlinear") {
        0.5
    } else {
        0.04
    };
    let mut firmware = firmware(case, residual, normalization);
    let mut pga = Pga::new(start, start);
    let mut frames = Vec::new();
    let mut changes = 0;
    let mut last_change = 0;
    let mut previous_frame = None;
    // 5 steps at most, each <=2 windows plus two discarded periods. 1024
    // periods is a bounded convergence check, not an unbounded settling loop.
    for sequence in 0..1024 {
        let old = pga.gains();
        if let Some(frame) = firmware.push(
            adc(&pga, case.setup.fixed, &case.samples, sequence, noise, dc),
            &mut pga,
            UNKNOWN,
        ) {
            assert_eq!((frame.window.gain_a, frame.window.gain_b), old);
            if let Some(previous) = previous_frame {
                assert!(sequence - previous == 64 || sequence - previous == 66);
            } else {
                assert_eq!(sequence, 65);
            }
            previous_frame = Some(sequence);
            frames.push(frame);
        }
        if old != pga.gains() {
            changes += 1;
            last_change = sequence;
        }
    }
    assert!(last_change < 850, "AGC did not settle for {}", case.name);
    assert!(changes <= 5, "AGC oscillates for {}", case.name);
    assert!(frames.len() >= 15);
    Run {
        frames,
        changes,
        gains: pga.gains(),
    }
}

#[test]
fn physical_waveforms_cover_both_readouts_wiring_phase_drive_load_and_convergence() {
    let mut maximum_error: f64 = 0.;
    for case in &study().cases {
        let result = run(
            case,
            PgaGain::X2,
            0.,
            0.,
            MidpointNormalization::ReferencePeakRatio,
        );
        let frame = result.frames.last().unwrap();
        let (top, bottom) = format_frame(frame, ScreenMode::Position);
        let measurement = if case.name.starts_with("separate_nonlinear_") {
            assert_eq!(
                frame.reading,
                Err(ReadoutError::Measurement(MeasurementError::Input {
                    channel: InputChannel::A,
                    fault:   InputFault::ExcessDistortion,
                })),
                "{}",
                case.name
            );
            assert_eq!(top.as_str(), "POS    --  ");
            // Keep checking the electrical projection of the distorted window
            // against the same numerical oracle even though it cannot publish.
            separate_readout().measure(&frame.window, UNKNOWN).unwrap()
        } else {
            frame
                .reading
                .unwrap_or_else(|error| panic!("{}: {error:?}", case.name))
        };
        let actual = electrical_components(measurement);
        for k in 0..2 {
            let error = (actual[k] - case.expected[k]).abs();
            maximum_error = maximum_error.max(error);
            assert!(
                error < 0.00035,
                "{} axis {k}: {actual:?} != {:?}, error {error}",
                case.name,
                case.expected
            );
        }
        let (a, b) = match measurement.electrical {
            ElectricalReading::Separate(v) => {
                // Firmware's common nominal scale is intentional; cancel the
                // test's common divider when comparing terminal peak volts.
                (
                    v.first_peak.0 as f64 / case.setup.fixed[0],
                    v.second_peak.0 as f64 / case.setup.fixed[1],
                )
            }
            ElectricalReading::Midpoint(v) => {
                (
                    actual[0].hypot(actual[1]) * v.reference_peak.0 as f64,
                    v.reference_peak.0 as f64,
                )
            }
        };
        // Deterministic quantization bound: projecting errors <=LSB/2 onto
        // two orthogonal harmonics gives a vector norm <=LSB/sqrt(2).
        // The rounded LUT adds a bound proportional to the whole waveform,
        // which matters for a weak fundamental with large saturated peaks.
        // No random cancellation of quantization error is assumed.
        let peak_bound = |channel: usize| {
            let gain = if channel == 0 {
                frame.window.gain_a
            } else {
                frame.window.gain_b
            };
            let lsb = 3.3 / 4096. / case.setup.fixed[channel] / gain.as_num() as f64;
            let peak = case.samples.iter().map(|v| v[channel].abs()).fold(0., f64::max);
            lsb / std::f64::consts::SQRT_2 + peak * 0.001
        };
        let (s, r) = if case.setup.swap && case.setup.mode == ReadoutMode::Midpoint {
            (1, 0)
        } else {
            (0, 1)
        };
        assert!(
            (a - case.peaks[0]).abs() < peak_bound(s),
            "{} peak a {a} expected {} bound {}",
            case.name,
            case.peaks[0],
            peak_bound(s)
        );
        assert!(
            (b - case.peaks[1]).abs() < peak_bound(r),
            "{} peak b {b} expected {} bound {}",
            case.name,
            case.peaks[1],
            peak_bound(r)
        );
        if case.setup.mode == ReadoutMode::Midpoint {
            assert!(top.starts_with("MI?"));
            assert!(bottom.starts_with("MQ?"));
            assert!(top.ends_with('r') && bottom.ends_with('r'));
            if case.name == "midpoint_0" || case.name == "midpoint_open" {
                assert_eq!(top.as_str(), "MI?+0.00e0r");
                assert_eq!(result.gains.0, PgaGain::X64);
                assert!(result.gains.1.as_num() < PgaGain::X64.as_num());
            }
        }
    }
    eprintln!(
        "{} coupled-waveform scenarios: max firmware/oracle ratio error {maximum_error:.8e}",
        study().cases.len()
    );
    // Physical symmetry/sign invariants are independent of any demodulator.
    assert!(case("midpoint_-10").expected[0] < 0.);
    assert!(case("midpoint_10").expected[0] > 0.);
    assert!(case("midpoint_reverse").expected[0] < 0.);
    assert!(case("midpoint_agree").expected[0].abs() > 1.);
    assert!((case("midpoint_swap").expected[0] - case("midpoint_10").expected[0]).abs() < 1e-12);
    assert!((case("separate_swap").expected[0] + case("separate_10").expected[0]).abs() < 1e-12);
    for mode in ["midpoint", "separate"] {
        let base = case(&format!("{mode}_10")).expected[0];
        assert!((case(&format!("{mode}_drift")).expected[0] - base).abs() < 0.00001);
        assert!((case(&format!("{mode}_load")).expected[0] - base).abs() > 0.001);
    }
}

#[test]
fn physical_position_and_drive_step_preserves_signed_windows_across_agc() {
    use PgaGain::{
        X2,
        X4,
        X8,
    };

    // Contract of the acquisition path: 2 startup/transition blocks and a
    // full 64-period window. Keep expected publication boundaries independent.
    const FIRST_FRAME: u32 = 66;
    const GAIN_CHANGE: u32 = 130;
    const FRESH_FRAME: u32 = 196;
    const EXTERNAL_CHANGE: u32 = 210;
    const RECOVERED_FRAME: u32 = 275;
    for (topology, before, after, first_sign) in [
        ("separate", (X4, X4), (X2, X2), 1.),
        ("midpoint", (X8, X4), (X4, X4), -1.),
    ] {
        let initial = case(&format!("{topology}_-10"));
        let moved = case(&format!("{topology}_step"));
        assert_eq!(initial.setup.fixed, moved.setup.fixed);
        assert_eq!(initial.setup.phase, moved.setup.phase);
        let mut firmware = firmware(initial, 0.04, MidpointNormalization::ReferencePeakRatio);
        let mut pga = Pga::new(before.0, before.1);
        let mut recording = Vec::new();
        let mut expected_lines = Vec::new();

        for block in 1..=RECOVERED_FRAME {
            // One uninterrupted acquisition. The sensor is at rest on each
            // plateau, with a pre-settled, phase-aligned waveform on the first
            // period of the new position and excitation.
            let stimulus = if (FIRST_FRAME + 1..EXTERNAL_CHANGE).contains(&block) {
                moved
            } else {
                initial
            };
            if block == EXTERNAL_CHANGE {
                // An external PGA change interrupts an already partial window.
                pga = Pga::new(before.0, before.1);
            }
            // Both settling blocks after either change rail A. Their metadata
            // carries the new PGA pair from the first affected block.
            let dc = if (GAIN_CHANGE + 1..=GAIN_CHANGE + 2).contains(&block)
                || (EXTERNAL_CHANGE..=EXTERNAL_CHANGE + 1).contains(&block)
            {
                1.
            } else {
                0.
            };
            let acquired = (pga.gain_a(), pga.gain_b());
            assert_eq!(
                acquired,
                if (GAIN_CHANGE + 1..EXTERNAL_CHANGE).contains(&block) {
                    after
                } else {
                    before
                }
            );
            let words = adc_words(&pga, stimulus.setup.fixed, &stimulus.samples, block, 0., dc);
            if dc != 0. {
                assert!(demodulate_block(&words, block).stats_a.sat_count > 0);
            }
            recording.extend(block.to_le_bytes());
            recording.extend([acquired.0.as_num(), acquired.1.as_num()]);
            for word in &words {
                recording.extend(word.to_le_bytes());
            }
            let event = firmware.push_dma(DmaEvent::Ready(&words), &mut pga, initial.setup.mode, UNKNOWN);
            let next = (pga.gain_a(), pga.gain_b());
            assert_eq!(
                next,
                if (GAIN_CHANGE..EXTERNAL_CHANGE).contains(&block) {
                    after
                } else {
                    before
                }
            );

            if !matches!(block, FIRST_FRAME | GAIN_CHANGE | FRESH_FRAME | RECOVERED_FRAME) {
                assert!(
                    matches!(event, DmaEvent::Idle),
                    "{topology} block {block}: {event:?}"
                );
                continue;
            }
            let DmaEvent::Ready(frame) = event else {
                panic!("{topology} block {block}: expected a fresh frame, got {event:?}");
            };
            assert_eq!(frame.mode, initial.setup.mode);
            assert_eq!((frame.window.gain_a, frame.window.gain_b), acquired);
            // Each accepted window repeats one waveform at one gain pair.
            // Its integer I/Q and statistics must exactly match one clean
            // ADC period; the two rail blocks must leave no trace.
            assert_eq!(frame.window.sample, demodulate_block(&words, block));
            let measurement = frame.reading.unwrap();
            let actual = electrical_components(measurement);
            let sign = if matches!(block, FIRST_FRAME | RECOVERED_FRAME) {
                first_sign
            } else {
                -first_sign
            };
            assert_eq!(actual[0].signum(), sign);
            assert!(
                (actual[0] - stimulus.expected[0]).hypot(actual[1] - stimulus.expected[1]) < 0.00035,
                "{topology} block {block}: {actual:?} != {:?}",
                stimulus.expected
            );
            let [ratio, quadrature] = actual;
            let mut line = format!(
                "frame block={block} sequence={} mode={:?} gain_a={} gain_b={} ratio={ratio:+.6}",
                frame.window.sample.sequence,
                frame.mode,
                frame.window.gain_a.as_num(),
                frame.window.gain_b.as_num(),
            );
            if frame.mode == ReadoutMode::Midpoint {
                line.push_str(&format!(" quadrature={quadrature:+.6}"));
            }
            line.push_str(&format!(
                " excitation={:?} sensor={:?}",
                measurement.evidence.excitation, measurement.evidence.sensor,
            ));
            expected_lines.push(line);
            eprintln!("{topology} block {block}: {acquired:?} -> {next:?}, reading {actual:?}");
        }

        let stdout = replay_capture(&initial.setup, &recording);
        let readings: Vec<_> = stdout
            .lines()
            .map(|line| line.split_once(" inter_period_a=").unwrap().0)
            .collect();
        assert_eq!(readings, expected_lines);
    }
}

fn replay_capture(setup: &ReadoutSetup, recording: &[u8]) -> String {
    replay_stdin(&mut replay_command(setup), recording)
}

fn replay_command(setup: &ReadoutSetup) -> Command {
    let mut command = Command::new(env!("CARGO_BIN_EXE_lvdt"));
    command.arg("adc-replay");
    if setup.mode == ReadoutMode::Midpoint {
        command.args(["midpoint-synthetic", "--synthetic-calibration"]);
        command.args(setup.fixed.map(|gain| (3.3 / 4096. / gain).to_string()));
        command.arg(setup.phase.to_string());
    } else {
        command.arg("separate");
    }
    command
}

fn replay_stdin(command: &mut Command, recording: &[u8]) -> String {
    replay_stdin_args(command.args(["--block-gains", "-"]), recording)
}

/// Runs a command that already names stdin as its recording.
fn replay_stdin_args(command: &mut Command, recording: &[u8]) -> String {
    let mut child = command
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let sent = child.stdin.take().unwrap().write_all(recording);
    let output = child.wait_with_output().unwrap();
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    sent.unwrap();
    String::from_utf8(output.stdout).unwrap()
}

struct MeasurementFile(PathBuf);

impl Drop for MeasurementFile {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.0);
    }
}

/// Stationary plateaus recorded at PGA ×2/×4. One omitted block between
/// plateaus starts a fresh window, so each plateau yields one frame.
fn plateau_recording(periods: &[AdcSampleBuffer]) -> Vec<u8> {
    let blocks = SMOOTHING_BLOCKS + 2;
    let mut recording = Vec::new();
    for (index, period) in periods.iter().enumerate() {
        let first = 1 + index as u32 * (blocks + 1);
        for block in first..first + blocks {
            recording.extend(block.to_le_bytes());
            recording.extend([2, 4]);
            for word in period {
                recording.extend(word.to_le_bytes());
            }
        }
    }
    recording
}

fn field(line: &str, key: &str) -> f64 {
    line.split_whitespace()
        .find_map(|field| field.strip_prefix(key))
        .unwrap_or_else(|| panic!("{key} missing: {line}"))
        .parse::<f64>()
        .unwrap()
}

/// Writes the point table and returns the `mechanical-calibration` summary.
fn mechanical_calibration(path: &MeasurementFile, points: &str) -> String {
    fs::write(&path.0, points).unwrap();
    let fit = Command::new(env!("CARGO_BIN_EXE_lvdt"))
        .arg("mechanical-calibration")
        .arg(&path.0)
        .output()
        .unwrap();
    assert!(fit.status.success(), "{fit:?}");
    String::from_utf8(fit.stdout).unwrap()
}

#[test]
fn mechanical_calibration_preserves_displacement_on_held_out_model_positions() {
    let path =
        MeasurementFile(std::env::temp_dir().join(format!("lvdt-mechanical-{}.txt", std::process::id())));
    // The model solves the loaded windings at each of these coordinates.
    // Fit three independently placed plateaus and check three others, including the centre.
    let coordinates = [-10, 5, 10, -5, 0, 7, 30];
    for (mode, slope_sign) in [("separate", -1.), ("midpoint", 1.)] {
        let setup = &case(&format!("{mode}_10")).setup;
        let pga = Pga::new(PgaGain::X2, PgaGain::X4);
        let mut periods: Vec<_> = coordinates
            .into_iter()
            .map(|position| {
                adc_words(
                    &pga,
                    setup.fixed,
                    &case(&format!("{mode}_{position}")).samples,
                    0,
                    0.,
                    0.,
                )
            })
            .collect();
        // A missing signal or reference cannot produce a displacement.
        periods.push([pack_dual_adc(2048, 2048); LUT_LEN]);
        let recording = plateau_recording(&periods);
        let electrical = replay_capture(setup, &recording);
        let mut points = format!("lvdt-mechanical-v1 {mode}-ratio\n");
        for (position, line) in coordinates
            .into_iter()
            .zip(electrical.lines().filter(|l| l.starts_with("frame ")))
            .take(3)
        {
            points.push_str(&format!("{position} {:.6}\n", field(line, "ratio=")));
        }
        let summary = mechanical_calibration(&path, &points);
        assert!(summary.contains(" degree=1 "), "{summary}");
        assert!(!summary.contains("linear_max_fit_error_um"), "{summary}");
        assert_eq!(field(&summary, "slope_per_um=").signum(), slope_sign);
        assert!(field(&summary, "max_fit_error_um=") < 0.05, "{summary}");
        eprint!("{mode}: {summary}");
        let calibrated = replay_stdin(replay_command(setup).arg("--mechanical").arg(&path.0), &recording);
        let frames: Vec<_> = calibrated.lines().filter(|l| l.starts_with("frame ")).collect();
        assert_eq!(frames.len(), 8, "{calibrated}");
        // The calibration endpoints came from the rounded electrical CLI output.
        for (line, expected) in frames[..6].iter().zip(coordinates) {
            let position = field(line, "position_um=");
            let error = position - f64::from(expected);
            assert!(error.abs() < 0.05, "{mode} {expected}: {line}");
            if expected != 0 {
                assert_eq!(position.signum(), f64::from(expected).signum());
            }
            eprintln!("{mode} x={expected:+} µm, error={error:+.6} µm");
        }
        assert!(frames[6].contains(" position_unavailable=OutsideCalibration"));
        assert!(frames[7].contains(" unavailable reason=Measurement("));
        assert!(!frames[7].contains("position_"));
    }
}

/// Bench measurement file for the fixed scales and phase of `setup`: signal
/// on A, normal polarities, nominal PGA stages and the given signal residual
/// limit. Equivalent to `midpoint-synthetic --synthetic-calibration` apart
/// from the limits.
fn nominal_midpoint_profile(setup: &ReadoutSetup, signal_residual_rms_v: f64) -> String {
    let mut measurements = format!(
        "format = lvdt-midpoint-v1\nsignal_channel = A\noutput_polarity = normal\n\
         normalization = reference_ratio\npositive_phase_rad = {}\n\
         signal.max_residual_rms_v = {signal_residual_rms_v}\nreference.max_residual_rms_v = 0.04\n\
         reference.min_peak_v = 0.0001\n",
        setup.phase,
    );
    for (channel, name) in ['a', 'b'].into_iter().enumerate() {
        let scale = 3.3 / 4096. / setup.fixed[channel];
        measurements.push_str(&format!(
            "{name}.volts_per_count = {scale}\n{name}.polarity = normal\n"
        ));
        for nominal in PgaGain::ALL.map(PgaGain::as_num) {
            measurements.push_str(&format!(
                "{name}.pga.{nominal}.gain = {nominal}\n{name}.pga.{nominal}.phase_rad = 0\n"
            ));
        }
    }
    measurements
}

/// History behind a travel point.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TravelPass {
    /// `travel`: periodic solution from the demagnetized state, no memory.
    Independent,
    /// `travel-passes`: the core moved up from −70 µm, or back down from
    /// +70 µm, with the material state carried between positions.
    Up,
    Down,
}

/// One stationary position of a saturated travel sweep.
struct TravelPoint {
    pass:        TravelPass,
    position_um: f64,
    /// Part of the calibration table; the other positions only check it.
    fit:         bool,
    setup:       ReadoutSetup,
    /// Independent floating projection of the same terminal samples.
    expected:    f64,
    /// Largest |J|/Js of any magnetic path over the period.
    saturation:  f64,
    samples:     Vec<[f64; 2]>,
}

/// Parses `travel` or `travel-passes` records. A `pass` record carries the
/// direction as an extra third field; the remaining fields match `travel`.
fn travel_points(argument: &str) -> Vec<TravelPoint> {
    let mut points = Vec::<TravelPoint>::new();
    for line in model_fixture(&[argument]).lines() {
        let f: Vec<_> = line.split(',').collect();
        let number = |k: usize| f[k].parse::<f64>().unwrap();
        let (pass, at) = match (f[0], f.get(2).copied()) {
            ("travel", _) => (TravelPass::Independent, 2),
            ("pass", Some("up")) => (TravelPass::Up, 3),
            ("pass", Some("down")) => (TravelPass::Down, 3),
            ("sample", _) => {
                points.last_mut().unwrap().samples.push([number(1), number(2)]);
                continue;
            }
            _ => panic!("unknown travel record {line}"),
        };
        points.push(TravelPoint {
            pass,
            position_um: number(at),
            fit: f[at + 1] == "1",
            setup: ReadoutSetup {
                mode:  if f[1] == "separate" {
                    ReadoutMode::Separate
                } else {
                    ReadoutMode::Midpoint
                },
                swap:  false,
                phase: number(at + 2) as f32,
                fixed: [number(at + 3), number(at + 4)],
            },
            expected: number(at + 5),
            saturation: number(at + 7),
            samples: Vec::new(),
        });
    }
    assert_eq!(points.len(), if argument == "travel" { 28 } else { 56 });
    assert!(points.iter().all(|p| p.samples.len() == LUT_LEN));
    points
}

fn travel() -> &'static [TravelPoint] {
    static TRAVEL: OnceLock<Vec<TravelPoint>> = OnceLock::new();
    TRAVEL.get_or_init(|| travel_points("travel"))
}

/// `adc-replay` for a travel setup. Midpoint judges harmonics by the
/// profile's absolute residual limit: saturation leaves up to ~80 mV RMS
/// outside the fundamental at the ends, so the nominal profile written to
/// `profile` gets a limit above it. Separate keeps its fixed 2 % distortion
/// limit.
fn travel_replay(setup: &ReadoutSetup, profile: &MeasurementFile) -> Command {
    travel_command("adc-replay", setup, profile)
}

/// `subcommand` with the readout options of `travel_replay`.
fn travel_command(subcommand: &str, setup: &ReadoutSetup, profile: &MeasurementFile) -> Command {
    let mut command = Command::new(env!("CARGO_BIN_EXE_lvdt"));
    command.arg(subcommand);
    if setup.mode == ReadoutMode::Separate {
        command.arg("separate");
    } else {
        fs::write(&profile.0, nominal_midpoint_profile(setup, 0.2)).unwrap();
        command.args(["midpoint", "--profile"]).arg(&profile.0);
    }
    command
}

/// Records each point as a plateau at PGA ×2/×4 without clipping, replays it
/// and checks every frame against the independent projection. Returns the
/// recording and the frame ratios in point order.
fn replay_travel(points: &[&TravelPoint], profile: &MeasurementFile) -> (Vec<u8>, Vec<f64>) {
    let setup = &points[0].setup;
    let pga = Pga::new(PgaGain::X2, PgaGain::X4);
    let periods: Vec<_> = points
        .iter()
        .map(|p| {
            for (channel, gain) in [(0, 2.), (1, 4.)] {
                let peak = p
                    .samples
                    .iter()
                    .map(|s| (s[channel] * p.setup.fixed[channel] * gain).abs());
                assert!(
                    peak.fold(0., f64::max) < 1.5,
                    "ADC clipping at {} µm",
                    p.position_um
                );
            }
            adc_words(&pga, p.setup.fixed, &p.samples, 0, 0., 0.)
        })
        .collect();
    let recording = plateau_recording(&periods);
    let electrical = replay_stdin(&mut travel_replay(setup, profile), &recording);
    let ratios: Vec<f64> = electrical
        .lines()
        .filter(|l| l.starts_with("frame "))
        .map(|l| field(l, "ratio="))
        .collect();
    assert_eq!(ratios.len(), points.len(), "{electrical}");
    for (point, ratio) in points.iter().zip(&ratios) {
        assert!(
            (ratio - point.expected).abs() < 1e-4,
            "{:?} {} µm: firmware {ratio}, projection {}",
            point.pass,
            point.position_um,
            point.expected
        );
    }
    (recording, ratios)
}

#[test]
fn polynomial_mechanical_calibration_removes_saturated_travel_nonlinearity() {
    let path = MeasurementFile(std::env::temp_dir().join(format!("lvdt-travel-{}.txt", std::process::id())));
    let profile =
        MeasurementFile(std::env::temp_dir().join(format!("lvdt-travel-profile-{}.txt", std::process::id())));
    for mode in [ReadoutMode::Separate, ReadoutMode::Midpoint] {
        let name = if mode == ReadoutMode::Separate {
            "separate"
        } else {
            "midpoint"
        };
        let points: Vec<_> = travel().iter().filter(|p| p.setup.mode == mode).collect();
        // Both ends of the ±70 µm sweep drive the core close to Js; the centre
        // stays near half of it.
        for point in &points {
            let limit = if point.position_um.abs() == 70. { 0.93 } else { 0. };
            assert!(
                point.saturation > limit,
                "{name} {}: {}",
                point.position_um,
                point.saturation
            );
        }
        let setup = &points[0].setup;
        let replay = || travel_replay(setup, &profile);
        let (recording, ratios) = replay_travel(&points, &profile);
        // The saturated characteristic is monotone over the whole travel.
        let mut by_position: Vec<_> = points.iter().zip(&ratios).collect();
        by_position.sort_by(|a, b| a.0.position_um.total_cmp(&b.0.position_um));
        let sign = (by_position.last().unwrap().1 - by_position[0].1).signum();
        assert!(
            by_position.windows(2).all(|w| sign * (w[1].1 - w[0].1) > 0.),
            "{name}: {ratios:?}"
        );

        let mut table = String::new();
        for (point, ratio) in points.iter().zip(&ratios).filter(|(p, _)| p.fit) {
            table.push_str(&format!("{} {ratio:.6}\n", point.position_um));
        }
        let mut worst = Vec::new();
        let mut summaries = Vec::new();
        for header in ["", " degree=3", " degree=5"] {
            let summary = mechanical_calibration(
                &path,
                &format!("lvdt-mechanical-v1 {name}-ratio{header}\n{table}"),
            );
            let calibrated = replay_stdin(replay().arg("--mechanical").arg(&path.0), &recording);
            let frames: Vec<_> = calibrated.lines().filter(|l| l.starts_with("frame ")).collect();
            assert_eq!(frames.len(), points.len(), "{calibrated}");
            let mut max_error: f64 = 0.;
            for (point, line) in points.iter().zip(frames).filter(|(p, _)| !p.fit) {
                let error = field(line, "position_um=") - point.position_um;
                eprintln!("{name}{header} x={:+} µm error={error:+.4} µm", point.position_um);
                max_error = max_error.max(error.abs());
            }
            eprint!("{name}: {summary}");
            worst.push(max_error);
            summaries.push(summary);
        }
        let [linear, cubic, quintic] = worst[..] else {
            unreachable!()
        };
        // The straight line misses the S-shaped characteristic by about 1 µm.
        // A cubic removes the odd bend of the middle, while the knee near the
        // saturated ends needs the fifth power. Each summary reports the
        // line's residual over the same points as nonlinearity.
        assert!(linear > 0.9, "{name}: linear {linear}");
        assert!(cubic < linear / 2., "{name}: linear {linear}, cubic {cubic}");
        assert!(
            quintic < linear / 5. && quintic < cubic,
            "{name}: linear {linear}, quintic {quintic}"
        );
        for summary in &summaries[1..] {
            assert_eq!(
                field(summary, "linear_max_fit_error_um="),
                field(&summaries[0], "max_fit_error_um=")
            );
        }
        eprintln!(
            "{name}: held-out max error linear {linear:.4} µm, cubic {cubic:.4} µm, quintic {quintic:.4} µm"
        );
    }
}

#[test]
fn one_calibration_reads_both_travel_directions_of_pinned_core_alike() {
    let path = MeasurementFile(std::env::temp_dir().join(format!("lvdt-passes-{}.txt", std::process::id())));
    let profile =
        MeasurementFile(std::env::temp_dir().join(format!("lvdt-passes-profile-{}.txt", std::process::id())));
    let [plan_path, table_path] = ["plateaus", "table"].map(|name| {
        MeasurementFile(std::env::temp_dir().join(format!("lvdt-passes-{name}-{}.txt", std::process::id())))
    });
    let history = travel_points("travel-passes");
    for mode in [ReadoutMode::Separate, ReadoutMode::Midpoint] {
        let name = if mode == ReadoutMode::Separate {
            "separate"
        } else {
            "midpoint"
        };
        let points: Vec<_> = history.iter().filter(|p| p.setup.mode == mode).collect();
        let [up, down] = [TravelPass::Up, TravelPass::Down].map(|pass| {
            points
                .iter()
                .copied()
                .filter(|p| p.pass == pass)
                .collect::<Vec<_>>()
        });
        assert_eq!((up.len(), down.len()), (14, 14));
        assert!(up.windows(2).all(|w| w[0].position_um < w[1].position_um));
        assert!(down.windows(2).all(|w| w[0].position_um > w[1].position_um));
        // Pinning and viscosity are active: at the same coordinates and drive
        // the characteristic differs from the memoryless sweep.
        let stationary = |x: f64| {
            travel()
                .iter()
                .find(|p| p.setup.mode == mode && p.position_um == x)
                .unwrap()
        };
        let change = (up[0].expected - stationary(-70.).expected).abs();
        assert!(change > 0.01, "{name}: {change}");
        assert!(up[0].saturation > 0.97 && up[13].saturation > 0.97, "{name}");

        let (recording, ratios) = replay_travel(&points, &profile);
        // One table from the up pass, degree 5, applied to both passes.
        let mut table = format!("lvdt-mechanical-v1 {name}-ratio degree=5\n");
        for (point, ratio) in points.iter().zip(&ratios) {
            if point.pass == TravelPass::Up && point.fit {
                table.push_str(&format!("{} {ratio:.6}\n", point.position_um));
            }
        }
        let summary = mechanical_calibration(&path, &table);
        eprint!("{name}: {summary}");
        let calibrated = replay_stdin(
            travel_replay(&points[0].setup, &profile)
                .arg("--mechanical")
                .arg(&path.0),
            &recording,
        );
        let positions: Vec<f64> = calibrated
            .lines()
            .filter(|l| l.starts_with("frame "))
            .map(|l| field(l, "position_um="))
            .collect();
        assert_eq!(positions.len(), points.len(), "{calibrated}");
        let reading = |pass, x: f64| {
            let index = points
                .iter()
                .position(|p| p.pass == pass && p.position_um == x)
                .unwrap();
            (ratios[index], positions[index])
        };
        let mut worst = [0f64; 3];
        for point in &up {
            let x = point.position_um;
            let [(ratio_up, at_up), (ratio_down, at_down)] =
                [TravelPass::Up, TravelPass::Down].map(|pass| reading(pass, x));
            let [error_up, error_down, difference] = [at_up - x, at_down - x, at_up - at_down];
            eprintln!(
                "{name} x={x:+} µm fit={} up={error_up:+.4} down={error_down:+.4} up−down={difference:+.6} µm \
                 ratio up−down={:+.3e}",
                point.fit,
                ratio_up - ratio_down
            );
            if !point.fit {
                worst[0] = worst[0].max(error_up.abs());
                worst[1] = worst[1].max(error_down.abs());
            }
            worst[2] = worst[2].max(difference.abs());
        }
        eprintln!(
            "{name}: held-out max error up {:.4} µm, down {:.4} µm; max up−down {:.6} µm",
            worst[0], worst[1], worst[2]
        );
        // Every path swings past its pinning band each period, so the periodic
        // state is unique and the two approaches read alike to the printed
        // precision. What remains is the quintic's error at held-out points,
        // the same on both passes: pinning sharpens the knee at the ends
        // (0.34 µm at −62 µm for Separate).
        assert!(worst[2] <= 1e-3, "{name}: {worst:?}");
        assert!(worst[0] == worst[1] && worst[0] < 0.4, "{name}: {worst:?}");

        // The same table from the recording and a plateau file instead of by
        // hand: the blocks of each plateau as laid out by `plateau_recording`.
        let mut plan = String::from("lvdt-plateaus-v1 degree=5\n");
        for (index, point) in points.iter().enumerate() {
            let first = 1 + index as u32 * (SMOOTHING_BLOCKS + 3);
            let approach = if point.pass == TravelPass::Up {
                "up"
            } else {
                "down"
            };
            let role = if point.pass == TravelPass::Up && point.fit {
                "fit"
            } else {
                "check"
            };
            plan.push_str(&format!(
                "{} {approach} {first} {} {role}\n",
                point.position_um,
                first + SMOOTHING_BLOCKS + 1
            ));
        }
        fs::write(&plan_path.0, plan).unwrap();
        let _ = fs::remove_file(&table_path.0);
        let mut command = travel_command("mechanical-points", &points[0].setup, &profile);
        command
            .arg("--plateaus")
            .arg(&plan_path.0)
            .args(["--max-spread", "0", "--block-gains", "-"])
            .arg(&table_path.0);
        let report = replay_stdin_args(&mut command, &recording);
        let generated = fs::read_to_string(&table_path.0).unwrap();
        let generated: String = generated
            .lines()
            .filter(|l| !l.starts_with('#'))
            .map(|l| format!("{l}\n"))
            .collect();
        assert_eq!(generated, table, "{name}");
        assert!(report.contains(&summary), "{name}: {report}");
        let plateaus: Vec<_> = report.lines().filter(|l| l.starts_with("plateau ")).collect();
        assert_eq!(plateaus.len(), points.len(), "{report}");
        for ((line, point), position) in plateaus.iter().zip(&points).zip(&positions) {
            assert_eq!(field(line, "position_um="), point.position_um, "{line}");
            assert!(line.contains(" frames=1 "), "{line}");
            // The calibration from the generated table reads like `--mechanical`.
            assert_eq!(field(line, "reading_um="), *position, "{line}");
        }
        let differences: Vec<_> = report.lines().filter(|l| l.starts_with("approach ")).collect();
        assert_eq!(differences.len(), up.len(), "{report}");
        for line in differences {
            let x = field(line, "position_um=");
            let (_, at_up) = reading(TravelPass::Up, x);
            let (_, at_down) = reading(TravelPass::Down, x);
            assert!(
                (field(line, "up_minus_down_um=") - (at_up - at_down)).abs() <= 1.5e-6,
                "{line}"
            );
        }
        let two_way = report
            .lines()
            .find(|l| l.starts_with("approach_summary "))
            .unwrap();
        assert!(field(two_way, "max_abs_up_minus_down_um=") <= 1e-3, "{two_way}");
    }
}

#[derive(Clone, Copy)]
struct BenchStage {
    gain:  f64,
    shift: usize,
}

#[test]
fn bench_profile_replays_signed_coupled_model() {
    let path = MeasurementFile(std::env::temp_dir().join(format!("lvdt-bench-{}.txt", std::process::id())));
    let generate = |text: &str| {
        fs::write(&path.0, text).unwrap();
        Command::new(env!("CARGO_BIN_EXE_lvdt"))
            .arg("midpoint-profile")
            .arg(&path.0)
            .output()
            .unwrap()
    };
    for measured in [false, true] {
        let setup = &case(if measured { "midpoint_swap" } else { "midpoint_10" }).setup;
        let signal = usize::from(setup.swap);
        let stages = [0, 1].map(|channel| {
            PgaGain::ALL.map(|nominal| {
                let index = nominal.as_bits() as usize;
                let (ratio, shift) = if measured {
                    // Distinguish both channels and stages. An integer time
                    // rotation applies the declared phase to the full waveform.
                    (
                        1.10 - 0.3 * channel as f64 + 0.02 * index as f64,
                        3 * channel + 2 * index,
                    )
                } else {
                    (1.0, 0)
                };
                BenchStage {
                    gain: f64::from(nominal.as_num()) * ratio,
                    shift,
                }
            })
        });
        let channel_name = if setup.swap { "B" } else { "A" };
        let output_polarity = if measured { "inverted" } else { "normal" };
        let residual_limit = if measured { 0.009 } else { 0.04 };
        let mut measurements = format!(
            "format = lvdt-midpoint-v1\nsignal_channel = {channel_name}\noutput_polarity = {output_polarity}\n\
             normalization = reference_ratio\npositive_phase_rad = {}\n\
             signal.max_residual_rms_v = {residual_limit}\nreference.max_residual_rms_v = 0.04\n\
             reference.min_peak_v = 0.0001\n",
            setup.phase,
        );
        let polarities = if measured { [1., -1.] } else { [1., 1.] };
        for (channel, name) in ['a', 'b'].into_iter().enumerate() {
            let scale = 3.3 / 4096. / setup.fixed[channel];
            let polarity = if polarities[channel] < 0. {
                "inverted"
            } else {
                "normal"
            };
            measurements.push_str(&format!(
                "{name}.volts_per_count = {scale}\n{name}.polarity = {polarity}\n"
            ));
            for (nominal, stage) in PgaGain::ALL.into_iter().zip(stages[channel]) {
                let nominal = nominal.as_num();
                let phase = std::f64::consts::TAU * stage.shift as f64 / LUT_LEN as f64;
                measurements.push_str(&format!(
                    "{name}.pga.{nominal}.gain = {}\n{name}.pga.{nominal}.phase_rad = {phase}\n",
                    stage.gain,
                ));
            }
        }
        let generated = generate(&measurements);
        assert!(generated.status.success(), "{generated:?}");
        let code = String::from_utf8(generated.stdout).unwrap();
        assert!(code.contains("pub fn midpoint_profile()"));
        assert_eq!(code.matches("profile.set_phase(").count(), 36);

        let cases = [
            "midpoint_-10",
            "midpoint_0",
            "midpoint_10",
            "midpoint_load",
            "midpoint_reverse",
        ];
        let mut recording = Vec::new();
        let mut block = 0u32;
        for (index, name) in cases
            .into_iter()
            .enumerate()
            .chain(measured.then_some((5, "midpoint_0")))
        {
            let stimulus = case(name);
            let mut gains = if index % 2 == 0 {
                [PgaGain::X2, PgaGain::X4]
            } else {
                [PgaGain::X4, PgaGain::X8]
            };
            if setup.swap {
                gains.swap(0, 1);
            }
            let [a, b] = gains;
            let pga = Pga::new(a, b);
            let acquired = [0, 1].map(|ch| stages[ch][gains[ch].as_bits() as usize]);
            let fixed = [0, 1].map(|ch| {
                setup.fixed[ch] * acquired[ch].gain / f64::from(gains[ch].as_num()) * polarities[ch]
            });
            let samples: [[f64; 2]; LUT_LEN] = std::array::from_fn(|k| {
                [0, 1].map(|ch| {
                    let original = ch ^ signal;
                    let k = (k + acquired[ch].shift) % LUT_LEN;
                    let dc = if index == cases.len() && ch == signal {
                        0.01
                    } else {
                        0.
                    };
                    stimulus.samples[k][original] + dc
                })
            });
            let words = adc_words(&pga, fixed, &samples, 0, 0., 0.);
            for _ in 0..66 {
                block += 1;
                recording.extend(block.to_le_bytes());
                recording.extend(gains.map(PgaGain::as_num));
                for word in words {
                    recording.extend(word.to_le_bytes());
                }
            }
        }

        let stdout = replay_stdin(
            Command::new(env!("CARGO_BIN_EXE_lvdt"))
                .args(["adc-replay", "midpoint", "--profile"])
                .arg(&path.0),
            &recording,
        );
        let frames: Vec<_> = stdout.lines().collect();
        assert_eq!(frames.len(), cases.len() + usize::from(measured), "{stdout}");
        let mut max_error: f64 = 0.;
        for (index, (line, name)) in frames.iter().zip(cases).enumerate() {
            let number = (index + 1) * 66;
            assert!(line.starts_with(&format!("frame block={number} sequence={number} mode=Midpoint ")));
            let value = |key| {
                line.split_whitespace()
                    .find_map(|field| field.strip_prefix(key))
                    .unwrap_or_else(|| panic!("{name}: {line}"))
                    .parse::<f64>()
                    .unwrap()
            };
            let actual = [value("ratio="), value("quadrature=")];
            let sign = if measured { -1. } else { 1. };
            let expected = case(name).expected.map(|component| sign * component);
            let error = (actual[0] - expected[0]).hypot(actual[1] - expected[1]);
            max_error = max_error.max(error);
            assert!(error < 0.00035, "{name} {actual:?} != {expected:?}");
        }
        eprintln!("bench profile signal {channel_name}: max MI/MQ error {max_error:.8e}");
        if measured {
            let line = frames.last().unwrap();
            assert!(line.contains("channel: B, fault: ExcessResidual"), "{line}");
        } else {
            for (from, to, problem) in [
                (
                    "b.pga.64.phase_rad = 0\n",
                    "",
                    "не заполнено поле b.pga.64.phase_rad",
                ),
                ("a.pga.2.gain = 2", "a.pga.2.gain = 0", "поле a.pga.2.gain"),
                (
                    "reference.min_peak_v = 0.0001",
                    "reference.min_peak_v = 0",
                    "поле reference.min_peak_v",
                ),
                (
                    "signal.max_residual_rms_v = 0.04",
                    "signal.max_residual_rms_v = -1",
                    "поле signal.max_residual_rms_v",
                ),
                (
                    "a.pga.2.phase_rad = 0",
                    "a.pga.2.phase_rad = NaN",
                    "поле a.pga.2.phase_rad",
                ),
                (
                    "a.pga.2.phase_rad = 0",
                    "a.pga.2.phase_rad = 0\na.pga.2.phase_rad = 0",
                    "поле a.pga.2.phase_rad повторяется",
                ),
                (
                    "a.pga.2.phase_rad = 0",
                    "a.pga.2.phase_rad = 0\na.phase = 0",
                    "неизвестное поле a.phase",
                ),
            ] {
                assert!(measurements.contains(from));
                let invalid = generate(&measurements.replacen(from, to, 1));
                assert!(!invalid.status.success());
                assert!(invalid.stdout.is_empty());
                assert!(
                    String::from_utf8_lossy(&invalid.stderr).contains(problem),
                    "{invalid:?}"
                );
            }
        }
    }
}

// Project the original ADC codes over the entire window with analytic
// sin/cos. The per-axis error bound covers the half-LSB rounding of each
// LUT weight and the final integer division in the firmware.
fn check_adc_iq(sample: &DemodulatedSample, periods: &[AdcSampleBuffer]) -> ([[f64; 2]; 2], f64) {
    let count = (periods.len() * LUT_LEN) as f64;
    let scale = f64::from(IQ_AMPLITUDE) * LUT_LEN as f64 / 2.;
    let mut actual = [[0.; 2]; 2];
    let mut max_error: f64 = 0.;
    for (channel, iq) in [sample.a, sample.b].into_iter().enumerate() {
        let mut sum_i = 0.;
        let mut sum_q = 0.;
        let mut sum_abs = 0.;
        for period in periods {
            for (k, word) in period.iter().enumerate() {
                let adc = ((word >> (16 * channel)) & 0x0fff) as i32 - ADC_MID_SCALE;
                let (sin, cos) = (std::f64::consts::TAU * k as f64 / LUT_LEN as f64).sin_cos();
                sum_i += f64::from(adc) * sin;
                sum_q += f64::from(adc) * cos;
                sum_abs += f64::from(adc.abs());
            }
        }
        actual[channel] = [f64::from(iq.i) / scale, f64::from(iq.q) / scale];
        let bound = sum_abs / count / f64::from(IQ_AMPLITUDE) + 1. / scale;
        for (actual, expected) in actual[channel].into_iter().zip([sum_i, sum_q]) {
            let error = (actual - 2. * expected / count).abs();
            assert!(
                error <= bound,
                "channel {channel}: I/Q error {error} exceeds {bound}"
            );
            max_error = max_error.max(error);
        }
    }
    (actual, max_error)
}

// Fit ideal sin/cos to the packed ADC codes, then measure the errors in sample
// space. No firmware LUT, projected energy counters or quality flags are used.
fn project_adc_energy(periods: &[AdcSampleBuffer]) -> [[f64; 2]; 2] {
    let basis: [_; LUT_LEN] =
        std::array::from_fn(|k| (std::f64::consts::TAU * k as f64 / LUT_LEN as f64).sin_cos());
    let norm = LUT_LEN as f64 / 2.;
    [0, 16].map(|shift| {
        let mut total = 0.;
        let mut within = 0.;
        let mut fits = Vec::new();
        for period in periods {
            let adc = period.map(|word| f64::from(((word >> shift) & 0x0fff) as i32 - ADC_MID_SCALE));
            let (i, q) = adc
                .iter()
                .zip(basis)
                .fold((0., 0.), |(i, q), (x, (s, c))| (i + x * s, q + x * c));
            let (i, q) = (i / norm, q / norm);
            for (x, (s, c)) in adc.into_iter().zip(basis) {
                total += x * x;
                within += (x - (i * s + q * c)).powi(2);
            }
            fits.push((i, q));
        }
        let count = periods.len() as f64;
        let i_avg = fits.iter().map(|(i, _)| i).sum::<f64>() / count;
        let q_avg = fits.iter().map(|(_, q)| q).sum::<f64>() / count;
        let between = fits
            .iter()
            .map(|(i, q)| (i - i_avg).powi(2) + (q - q_avg).powi(2))
            .sum::<f64>()
            * norm;
        [between / total, within / total]
    })
}

#[test]
fn replay_splits_step_and_stationary_third_harmonic_at_comparable_residual() {
    let step = study()
        .drive_steps
        .iter()
        .find(|step| step.setup.mode == ReadoutMode::Separate && step.offset.0 == 0.)
        .unwrap();
    let pga = Pga::new(PgaGain::X4, PgaGain::X4);
    let step_window: Vec<_> = (3_u32..=66)
        .map(|block| {
            let period = if block < 29 {
                0
            } else {
                ((block - 28) as usize).min(step.periods.len() - 1)
            };
            adc_words(&pga, step.setup.fixed, &step.periods[period], block, 0., 0.)
        })
        .collect();
    let step_energy = project_adc_energy(&step_window);
    let third = step_energy.map(|[between, within]| {
        let combined = between + within;
        (combined / (1. - combined)).sqrt()
    });
    let harmonic = std::array::from_fn(|k| {
        let angle = std::f64::consts::TAU * k as f64 / LUT_LEN as f64;
        let adc = |amplitude: f64, third: f64| {
            (f64::from(ADC_MID_SCALE) + amplitude * (angle.sin() + third * (3. * angle).sin())).round() as u16
        };
        pack_dual_adc(adc(500., third[0]), adc(420., third[1]))
    });
    let harmonic_window = [harmonic; SMOOTHING_BLOCKS as usize];
    let harmonic_energy = project_adc_energy(&harmonic_window);
    for ([modulation, step_residual], [variation, harmonic_residual]) in
        step_energy.into_iter().zip(harmonic_energy)
    {
        assert!(
            modulation > 0.02 && modulation > 20. * step_residual,
            "{step_energy:?}"
        );
        assert!(variation < 1e-12 && (modulation + step_residual - harmonic_residual).abs() < 0.0002);
    }

    // Rails in both startup blocks expose any contribution from quarantine.
    let mut recording = Vec::new();
    let quarantine = [[pack_dual_adc(4095, 0); LUT_LEN]; 2];
    for (block, period) in (1_u32..).zip(quarantine.iter().chain(&step_window).chain(&harmonic_window)) {
        recording.extend(block.to_le_bytes());
        recording.extend([4, 4]);
        for word in period {
            recording.extend(word.to_le_bytes());
        }
    }
    let output = replay_capture(&step.setup, &recording);
    let lines: Vec<_> = output.lines().collect();
    assert_eq!(lines.len(), 2, "{output}");
    for ((line, block), expected) in lines
        .into_iter()
        .zip([66, 130])
        .zip([step_energy, harmonic_energy])
    {
        let prefix = format!(
            "frame block={block} sequence={block} mode=Separate gain_a=4 gain_b=4 unavailable reason=Measurement(Input {{ channel: A, fault: ExcessDistortion }}) "
        );
        let fields = line.strip_prefix(&prefix).unwrap_or_else(|| panic!("{line}"));
        let names = [
            "inter_period_a=",
            "in_period_residual_a=",
            "inter_period_b=",
            "in_period_residual_b=",
        ];
        let values: Vec<_> = fields.split_whitespace().collect();
        assert_eq!(values.len(), names.len(), "{line}");
        for ((field, name), expected) in values.into_iter().zip(names).zip(expected.into_iter().flatten()) {
            let actual = field.strip_prefix(name).unwrap().parse::<f64>().unwrap();
            // Quantized LUT weights shift the projection of the third harmonic.
            assert!(
                (actual - expected).abs() < 0.00008,
                "{field}, ADC projection {expected:.8}"
            );
        }
        println!("{line}, ADC projection {expected:.8?}");
    }
}

#[test]
fn physical_excitation_step_inside_window_advances_state_and_drives_agc() {
    use PgaGain::{
        X4,
        X8,
    };

    const MIXED_FRAME: u32 = 66;
    let mut inside_period = [Vec::new(), Vec::new()];
    for step in &study().drive_steps {
        let setup = &step.setup;
        let offset = step.offset.0;
        let (before, transition) = step.periods.split_first().unwrap();
        let settled = transition.last().unwrap();
        let (sign, late_channel, late_fault) = match setup.mode {
            ReadoutMode::Separate => (-1., InputChannel::A, InputFault::ExcessDistortion),
            ReadoutMode::Midpoint => (1., InputChannel::B, InputFault::ExcessResidual),
        };
        let scenarios: &[_] = if offset == 0. {
            &[(4, X4, 130), (29, X8, 132)]
        } else {
            &[(4, X4, 130)]
        };
        for &(change_block, next_gain, fresh_frame) in scenarios {
            let last_integrated_block = change_block + transition.len() as u32 - 1;
            assert!(last_integrated_block <= MIXED_FRAME);
            let mut firmware = firmware_with_blocks(
                setup,
                0.04,
                MidpointNormalization::ReferencePeakRatio,
                SMOOTHING_BLOCKS,
            );
            let mut pga = Pga::new(X4, X4);
            let mut window = Vec::new();

            for block in 1_u32..=fresh_frame {
                let values = match block.checked_sub(change_block) {
                    None => before,
                    Some(offset) => transition.get(offset as usize).unwrap_or(settled),
                };
                let acquired = if block <= MIXED_FRAME { X4 } else { next_gain };
                assert_eq!(pga.gains(), (acquired, acquired));
                let words = adc_words(&pga, setup.fixed, values, block, 0., 0.);
                if (3..=MIXED_FRAME).contains(&block) || block > fresh_frame - SMOOTHING_BLOCKS {
                    window.push(words);
                }
                let event = firmware.push_dma(DmaEvent::Ready(&words), &mut pga, setup.mode, UNKNOWN);
                assert_eq!(
                    pga.writes,
                    [u32::from(next_gain == X8 && block >= MIXED_FRAME); 2]
                );
                if block != MIXED_FRAME && block != fresh_frame {
                    assert!(
                        matches!(event, DmaEvent::Idle),
                        "{:?} block {block}: {event:?}",
                        setup.mode
                    );
                    continue;
                }
                let DmaEvent::Ready(frame) = event else {
                    panic!("{:?} block {block}: {event:?}", setup.mode);
                };
                assert_eq!(frame.mode, setup.mode);
                assert_eq!(frame.window.sample.sequence, block);
                assert_eq!((frame.window.gain_a, frame.window.gain_b), (acquired, acquired));
                assert_eq!(pga.gains(), (next_gain, next_gain));
                assert_eq!(window.len(), SMOOTHING_BLOCKS as usize);
                let sample = &frame.window.sample;
                let (iq, projection_error) = check_adc_iq(sample, &window);
                window.clear();

                if setup.mode == ReadoutMode::Separate {
                    let result = match frame.reading {
                        Ok(value) => format!("ratio={:+.6}", electrical_components(value)[0]),
                        Err(reason) => format!("unavailable reason={reason:?}"),
                    };
                    // run_drive_step.py compares the integer frame and per-channel writes.
                    println!(
                        "DRIVE STEP {change_block} {offset} {block} {} {} {} {} {} {} {} {} {result}",
                        frame.window.gain_a.as_num(),
                        frame.window.gain_b.as_num(),
                        pga.writes[0],
                        pga.writes[1],
                        sample.a.i,
                        sample.a.q,
                        sample.b.i,
                        sample.b.q,
                    );
                }

                if block == MIXED_FRAME {
                    if offset != 0. {
                        let topology = match setup.mode {
                            ReadoutMode::Separate => 0,
                            ReadoutMode::Midpoint => 1,
                        };
                        inside_period[topology].push(iq);
                    }
                    let result = if next_gain == X8 {
                        let error = ReadoutError::Measurement(MeasurementError::Input {
                            channel: late_channel,
                            fault:   late_fault,
                        });
                        assert_eq!(frame.reading, Err(error));
                        format!("{error:?}")
                    } else {
                        let value = reading(&frame);
                        assert_eq!(value[0].signum(), sign);
                        format!("{value:?}")
                    };
                    let energy_pct = [sample.stats_a, sample.stats_b].map(|stats| {
                        (2. * f64::from(stats.sq_sum) / LUT_LEN as f64).sqrt() * 100.
                            / f64::from(IQ_AMPLITUDE)
                    });
                    eprintln!(
                        "{:?} drive step #{change_block} at ADC offset {offset}, periodic by #{last_integrated_block}: mixed I/Q {iq:.4?}, \
                         max projection error {projection_error:.4} ADC counts; \
                         peak-equivalent energy {energy_pct:.2?}%; {result}; ×4 -> ×{}",
                        setup.mode,
                        next_gain.as_num()
                    );
                } else {
                    let value = reading(&frame);
                    let error = (value[0] - step.settled[0]).hypot(value[1] - step.settled[1]);
                    assert_eq!(value[0].signum(), sign);
                    assert!(
                        error < 0.00035,
                        "{:?} block {block}: {value:?}, error {error}",
                        setup.mode
                    );
                    eprintln!(
                        "{:?} settled #{block}: {value:.8?}, error {error:.8e} V/V",
                        setup.mode
                    );
                }
            }
        }
    }
    for comparison in inside_period {
        let [early, late] = comparison.as_slice() else {
            panic!("expected both offsets inside one ADC interval");
        };
        let [di, dq] = [early[0][0] - late[0][0], early[0][1] - late[0][1]];
        assert!(di.hypot(dq) > 0.01, "mixed frame A I/Q difference: {di}, {dq}");
    }
}

#[test]
fn model_noise_offset_averaging_and_peak_voltage_normalization() {
    let case = case("midpoint_10");
    let result = run(
        case,
        PgaGain::X2,
        0.0005,
        0.0002,
        MidpointNormalization::ReferencePeakRatio,
    );
    let value = reading(result.frames.last().unwrap());
    assert!((value[0] - case.expected[0]).abs() < 0.0002);
    assert!(value[1].abs() < 0.0002);
    let peak = run(case, PgaGain::X2, 0., 0., MidpointNormalization::InputPeakVolts);
    assert!((reading(peak.frames.last().unwrap())[0] - case.peaks[0]).abs() < 0.00001);
    let centre = run(
        self::case("midpoint_0"),
        PgaGain::X2,
        0.0005,
        0.0002,
        MidpointNormalization::ReferencePeakRatio,
    );
    assert!(reading(centre.frames.last().unwrap())[0].abs() < 0.0002);
    // Strong offset is an absolute residual error even with a small/zero IQ.
    let offset = run(
        self::case("midpoint_0"),
        PgaGain::X2,
        0.,
        0.05,
        MidpointNormalization::ReferencePeakRatio,
    );
    let frame = offset.frames.last().unwrap();
    assert_eq!(
        frame.reading,
        Err(ReadoutError::Measurement(MeasurementError::Input {
            channel: InputChannel::A,
            fault:   InputFault::ExcessResidual,
        }))
    );
    assert_eq!(format_frame(frame, ScreenMode::Position).1.as_str(), "A RESIDUAL");
}

#[test]
fn physical_noisy_window_reduces_error_against_single_period_measurements() {
    let case = case("midpoint_10");
    let mut averaged = firmware(case, 0.04, MidpointNormalization::ReferencePeakRatio);
    // Same configured Readout and ADC samples; only accumulation length differs.
    let mut single = firmware_with_blocks(&case.setup, 0.04, MidpointNormalization::ReferencePeakRatio, 1);
    let mut long_pga = Pga::new(PgaGain::X8, PgaGain::X4);
    let mut short_pga = Pga::new(PgaGain::X8, PgaGain::X4);
    let mut squared_error = 0.;
    let mut count = 0;
    let mut average = None;
    for sequence in 0..66 {
        let sample = adc(
            &long_pga,
            case.setup.fixed,
            &case.samples,
            sequence,
            0.0005,
            0.0002,
        );
        average = averaged.push(sample, &mut long_pga, UNKNOWN);
        if let Some(frame) = single.push(sample, &mut short_pga, UNKNOWN) {
            let v = reading(&frame);
            squared_error += (v[0] - case.expected[0]).powi(2) + v[1].powi(2);
            count += 1;
        }
        assert_eq!(long_pga.gains(), (PgaGain::X8, PgaGain::X4));
        assert_eq!(short_pga.gains(), (PgaGain::X8, PgaGain::X4));
    }
    assert_eq!(count, 64);
    let v = reading(&average.unwrap());
    let error = (v[0] - case.expected[0]).hypot(v[1]);
    let single_rms = (squared_error / count as f64).sqrt();
    assert!(
        error < single_rms / 4.,
        "64-period error {error}, single-period RMS {single_rms}"
    );
    eprintln!("noise: single-period RMS ratio error {single_rms:.8e}, 64-period error {error:.8e}");
}

#[test]
fn independently_confirmed_physical_centre_is_valid_but_open_lead_stays_unverified() {
    let centre = case("midpoint_0");
    let open = case("midpoint_open");
    assert_eq!(centre.samples, open.samples);
    let mut firmware = firmware(centre, 0.04, MidpointNormalization::ReferencePeakRatio);
    let mut pga = Pga::new(PgaGain::X64, PgaGain::X4);
    let mut frame = None;
    for sequence in 0..66 {
        frame = firmware.push(
            adc(&pga, centre.setup.fixed, &centre.samples, sequence, 0., 0.),
            &mut pga,
            DiagnosticEvidence {
                sensor: SensorIntegrity::Confirmed,
                ..UNKNOWN
            },
        );
    }
    let frame = frame.unwrap();
    assert!(frame.reading.unwrap().is_verified());
    let (i, q) = format_frame(&frame, ScreenMode::Position);
    assert_eq!(i.as_str(), "MI.+0.00e0r");
    assert_eq!(q.as_str(), "MQ.+0.00e0r");
}

#[test]
fn clipping_from_loaded_model_is_rejected_then_agc_recovers_with_new_adc_gains() {
    for name in ["midpoint_10", "separate_10"] {
        let case = case(name);
        let result = run(
            case,
            PgaGain::X64,
            0.,
            0.,
            MidpointNormalization::ReferencePeakRatio,
        );
        assert!(result.changes >= 3);
        let first = &result.frames[0];
        assert!(matches!(
            first.reading,
            Err(ReadoutError::Measurement(MeasurementError::Input {
                fault: InputFault::Clipping,
                ..
            }))
        ));
        let last = result.frames.last().unwrap();
        assert_eq!(last.window.sample.stats_a.sat_count, 0);
        assert_eq!(last.window.sample.stats_b.sat_count, 0);
        assert!((reading(last)[0] - case.expected[0]).abs() < 0.00035);
    }
}

#[test]
fn physical_source_loss_and_open_signal_lead_do_not_become_verified_nulls() {
    let case = case("midpoint_nonlinear_512");
    let mut firmware = firmware(case, 0.04, MidpointNormalization::ReferencePeakRatio);
    let mut pga = Pga::new(PgaGain::X2, PgaGain::X2);
    // First acquire a normal physical window. Continue the magnetic model from
    // exactly its final settled state through all 66 source-off periods.
    for sequence in 0..66 {
        firmware.push(
            adc(&pga, case.setup.fixed, &case.samples, sequence, 0., 0.),
            &mut pga,
            UNKNOWN,
        );
    }
    let mut frames = Vec::new();
    for (k, values) in study().loss.chunks_exact(LUT_LEN).enumerate() {
        if let Some(frame) = firmware.push(
            adc(&pga, case.setup.fixed, values, 66 + k as u32, 0., 0.),
            &mut pga,
            UNKNOWN,
        ) {
            frames.push(frame);
        }
    }
    assert_eq!(frames.len(), 1);
    let frame = frames.last().unwrap();
    assert_eq!(
        frame.reading,
        Err(ReadoutError::Measurement(MeasurementError::Input {
            channel: InputChannel::B,
            fault:   InputFault::LowFundamental,
        }))
    );
    assert_eq!(format_frame(frame, ScreenMode::Position).1.as_str(), "B LOW");
    // The same physical absent monitor with independent evidence can name the
    // cause. An open amplifier lead with a working source remains unknowable
    // from its biased-zero ADC alone until independent continuity says Fault.
    for (name, evidence, error, text) in [
        (
            "midpoint_nonlinear_512",
            DiagnosticEvidence {
                excitation: ExcitationEvidence::Absent,
                ..UNKNOWN
            },
            MeasurementError::NoExcitation,
            "NO EXCIT",
        ),
        (
            "midpoint_open",
            DiagnosticEvidence {
                sensor: SensorIntegrity::Fault,
                ..UNKNOWN
            },
            MeasurementError::SensorFault,
            "SENSOR FAULT",
        ),
    ] {
        let case = self::case(name);
        let mut firmware = self::firmware(case, 0.04, MidpointNormalization::ReferencePeakRatio);
        let mut pga = Pga::new(PgaGain::X2, PgaGain::X2);
        let mut frame = None;
        let values = if evidence.excitation == ExcitationEvidence::Absent {
            &study().loss[study().loss.len() - LUT_LEN..]
        } else {
            &case.samples
        };
        for sequence in 0..66 {
            frame = firmware.push(
                adc(&pga, case.setup.fixed, values, sequence, 0., 0.),
                &mut pga,
                evidence,
            );
        }
        let frame = frame.unwrap();
        assert_eq!(frame.reading, Err(ReadoutError::Measurement(error)));
        assert_eq!(format_frame(&frame, ScreenMode::Position).1.as_str(), text);
    }
}
