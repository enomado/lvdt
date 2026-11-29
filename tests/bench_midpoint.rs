//! Rehearsal of the Midpoint bench of docs/BENCH.md on the coupled model.
//!
//! The bench measures the front end of each input: the fixed gain before the
//! PGA, the wiring polarity, the actual gain and phase of every PGA stage and
//! the residual limits. Here those numbers come from the coupled model
//! (`scripts/physical_firmware_study.py travel`) and a front end whose stages
//! differ from nominal. `lvdt midpoint-profile` turns them into the Rust
//! profile committed as `tests/data/midpoint_bench_profile.rs`. The board
//! model runs `Firmware` with that profile and its AGC while the core stands
//! on the model's travel positions, and streams blocks and lines through the
//! firmware's USB CDC `Writer`. `adc-capture midpoint --profile` reads the
//! stream from a pseudo-terminal with the measurement file and recomputes
//! every line and AGC decision of the board.
//!
//! The same recording then passes `mechanical-points --find-plateaus`,
//! `mechanical-points` with the filled plateau file and
//! `mechanical-calibration --rust`. The generated scale, committed as
//! `tests/data/mechanical_bench_midpoint.rs`, goes into the board model, and
//! the capture with `--mechanical` recomputes the position of every line.

use std::collections::BTreeMap;
use std::f64::consts::TAU;
use std::fs;
use std::io::Write;
use std::path::{
    Path,
    PathBuf,
};
use std::process::{
    Command,
    Output,
    Stdio,
};
use std::time::Duration;

use lvdt::firmware::{
    Firmware,
    MidpointProfile,
    ReadoutFrame,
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
    ElectricalReading,
    ExcitationEvidence,
    MidpointResponse,
    SensorIntegrity,
};
use lvdt::mechanical_scale::MechanicalScale;
use lvdt::pga::PgaGain;
use lvdt::sampling::{
    AdcSampleBuffer,
    DmaEvent,
};
use lvdt::usb_cdc::stream::{
    self,
    ADC_RECORD_BYTES,
    AdcQueue,
    Capture,
    InPacket,
    LINE_BYTES,
    SampleQueue,
    StreamLink,
    Writer,
};
use lvdt::usb_cdc::{
    BlockNumber,
    MIXED_GAIN_FLAG,
    format_sample,
};
use serialport::{
    SerialPort,
    TTYPort,
};

#[path = "support/board.rs"]
mod board;
#[path = "support/coupled.rs"]
mod coupled;

use board::BoardPga;
use coupled::{
    ReadoutSetup,
    TravelCycle,
    TravelPass,
    TravelPoint,
    travel_points,
};

mod generated {
    use lvdt::{
        firmware,
        measurement,
        pga,
    };
    include!("data/midpoint_bench_profile.rs");

    use lvdt::mechanical_scale;
    include!("data/mechanical_bench_midpoint.rs");
}

/// Profile and scale of the two-approach bench on `travel-passes`: the
/// material memory gives the model another off-null phase.
mod generated_passes {
    use lvdt::{
        firmware,
        measurement,
        pga,
    };
    include!("data/midpoint_passes_profile.rs");

    use lvdt::mechanical_scale;
    include!("data/mechanical_passes_midpoint.rs");
}

/// Scale of the repeatability bench on `travel-passes --cycles 2`: the same
/// material memory and profile as `generated_passes`, but the table means
/// of its own recording differ from those of the full travel in the sixth
/// decimal.
mod generated_cycles {
    use lvdt::mechanical_scale;
    include!("data/mechanical_cycles_midpoint.rs");
}

const EVIDENCE: DiagnosticEvidence = DiagnosticEvidence {
    excitation: ExcitationEvidence::Unverified,
    sensor:     SensorIntegrity::Unverified,
};
/// Ten windows per position: room for the AGC to walk the signal PGA
/// between ×2 and ×64 while the rest of the plateau still reads.
const PLATEAU_BLOCKS: u32 = 640;
/// Saturation at the ends of the travel leaves up to ~80 mV RMS outside the
/// fundamental of the signal input, see `travel_replay` in
/// tests/physical_firmware.rs. The bench sets the limits above what the
/// sensor itself produces.
const SIGNAL_RESIDUAL_RMS_V: f64 = 0.2;
const REFERENCE_RESIDUAL_RMS_V: f64 = 0.04;
/// Largest |MI|, |MQ| error of a settled board window against the model's
/// floating projection, as in `bench_profile_replays_signed_coupled_model`.
const READING_ERROR: f64 = 0.00035;
/// `--max-spread` of the plateaus: windows of one position differ only by
/// the ADC quantization at the stages the AGC chose.
const MAX_SPREAD: &str = "0.0002";
/// Acceptance limit of the check plateaus. A quintic over the seven table
/// positions misses the saturated knee by 0.078 µm in docs/MECHANICAL.md.
const MAX_CHECK_ERROR_UM: &str = "0.1";

/// A PGA stage as the bench measures it: the actual gain and the delay of
/// the stage, in whole samples of the DMA period, so that the declared phase
/// applies to the full waveform harmonics included.
#[derive(Clone, Copy)]
struct Stage {
    gain:  f64,
    shift: usize,
}

/// Front end of one input between the terminal and the ADC.
struct Input {
    /// Gain of the divider and amplifier before the PGA, V/V.
    fixed:    f64,
    /// −1 for an input wired with the opposite sign.
    polarity: f64,
    /// By `PgaGain::as_bits`.
    stages:   [Stage; 6],
}

impl Input {
    /// ADC code of sample `k` of `samples` on channel `channel` at stage `gain`.
    fn code(&self, samples: &[[f64; 2]], channel: usize, gain: PgaGain, k: usize) -> u16 {
        let stage = self.stages[gain.as_bits() as usize];
        let volts = samples[(k + stage.shift) % LUT_LEN][channel] * self.fixed * self.polarity * stage.gain;
        (f64::from(ADC_MID_SCALE) + volts * 4096. / 3.3)
            .round()
            .clamp(0., 4095.) as u16
    }
}

/// The bench of this rehearsal: signal on A and reference on B as in the
/// model, B wired inverted, every stage off its nominal gain and phase by a
/// different amount on each input.
fn front_end(setup: &ReadoutSetup) -> [Input; 2] {
    assert!(!setup.swap);
    [0, 1].map(|channel| {
        Input {
            fixed:    setup.fixed[channel],
            polarity: if channel == 1 { -1. } else { 1. },
            stages:   PgaGain::ALL.map(|nominal| {
                let index = nominal.as_bits() as usize;
                Stage {
                    gain:  f64::from(nominal.as_num()) * (1.10 - 0.3 * channel as f64 + 0.02 * index as f64),
                    shift: 3 * channel + 2 * index,
                }
            }),
        }
    })
}

/// The table «Исходные данные» of docs/BENCH.md for this front end in the
/// format of docs/BENCH_PROFILE.md.
fn measurements(setup: &ReadoutSetup, inputs: &[Input; 2]) -> String {
    let mut text = format!(
        "format = lvdt-midpoint-v1\nsignal_channel = A\noutput_polarity = normal\n\
         normalization = reference_ratio\npositive_phase_rad = {}\n\
         signal.max_residual_rms_v = {SIGNAL_RESIDUAL_RMS_V}\n\
         reference.max_residual_rms_v = {REFERENCE_RESIDUAL_RMS_V}\n\
         reference.min_peak_v = 0.0001\n",
        setup.phase,
    );
    for (input, name) in inputs.iter().zip(['a', 'b']) {
        let polarity = if input.polarity < 0. { "inverted" } else { "normal" };
        text.push_str(&format!(
            "{name}.volts_per_count = {}\n{name}.polarity = {polarity}\n",
            3.3 / 4096. / input.fixed
        ));
        for (nominal, stage) in PgaGain::ALL.into_iter().zip(input.stages) {
            let nominal = nominal.as_num();
            text.push_str(&format!(
                "{name}.pga.{nominal}.gain = {}\n{name}.pga.{nominal}.phase_rad = {}\n",
                stage.gain,
                TAU * stage.shift as f64 / LUT_LEN as f64
            ));
        }
    }
    text
}

/// The loop of `adc_dma` in src/main.rs on the coupled model: AGC writes the
/// PGA after a frame, the write lands a quarter into the next period, and the
/// two periods after it are recorded as mixed. Blocks and lines go out
/// through the firmware's USB CDC `Writer`, which the host reads at once.
struct Board {
    inputs:    [Input; 2],
    firmware:  Firmware,
    pga:       BoardPga,
    in_flight: Option<((PgaGain, PgaGain), usize)>,
    mixed:     Vec<u32>,
    number:    u32,
    recording: Vec<u8>,
    /// PGA pairs after each AGC step, by the frame block that made it.
    steps:     Vec<(u32, (PgaGain, PgaGain))>,
    capture:   Capture<'static>,
    writer:    Writer<'static>,
    /// COBS stream of the CDC port.
    wire:      Vec<u8>,
}

impl Board {
    /// Board flashed with the bench profile `profile` and the mechanical
    /// scale `mechanical`, which its lines `M` carry.
    fn new(inputs: [Input; 2], profile: MidpointProfile, mechanical: Option<MechanicalScale>) -> Self {
        // The queues and the link live as long as the test process, like
        // the board's statics.
        let link: &'static StreamLink = Box::leak(Box::new(StreamLink::new()));
        let (capture, writer) = stream::split(
            link,
            Box::leak(Box::new(AdcQueue::new())),
            Box::leak(Box::new(SampleQueue::new())),
            mechanical,
        );
        link.set_open(true);
        Self {
            inputs,
            firmware: Firmware::new(SMOOTHING_BLOCKS, Some(profile)),
            // `pga::configure` starts both stages at ×2.
            pga: BoardPga(PgaGain::X2, PgaGain::X2),
            in_flight: None,
            mixed: Vec::new(),
            number: 0,
            recording: Vec::new(),
            steps: Vec::new(),
            capture,
            writer,
            wire: Vec::new(),
        }
    }

    fn drain(&mut self) {
        loop {
            let before = self.wire.len();
            self.writer.advance(InPacket::Idle, |packet| {
                self.wire.extend_from_slice(packet);
                true
            });
            if self.wire.len() == before {
                break;
            }
        }
    }

    /// One period of the terminal volts `samples` through the front end:
    /// samples before `switch` at the stages `before`, the rest at `after`.
    fn period(
        &self,
        samples: &[[f64; 2]],
        before: (PgaGain, PgaGain),
        after: (PgaGain, PgaGain),
        switch: usize,
    ) -> AdcSampleBuffer {
        core::array::from_fn(|k| {
            let (a, b) = if k < switch { before } else { after };
            pack_dual_adc(
                self.inputs[0].code(samples, 0, a, k),
                self.inputs[1].code(samples, 1, b, k),
            )
        })
    }

    /// One period of the core standing at `point`, and the frame it ends.
    fn acquire(&mut self, point: &TravelPoint) -> Option<ReadoutFrame> {
        self.number += 1;
        let acquired = (self.pga.0, self.pga.1);
        let (before, switch) = self.in_flight.take().unwrap_or((acquired, 0));
        let block = self.period(&point.samples, before, acquired, switch);
        let outcome = self.firmware.push_dma(
            DmaEvent::Ready(&block),
            &mut self.pga,
            ReadoutMode::Midpoint,
            EVIDENCE,
        );
        let mixed = self.mixed.contains(&self.number);
        self.recording.extend(self.number.to_le_bytes());
        self.recording.extend([
            acquired.0.as_num() | if mixed { MIXED_GAIN_FLAG } else { 0 },
            acquired.1.as_num(),
        ]);
        for word in block {
            self.recording.extend(word.to_le_bytes());
        }
        assert!(self.capture.record_dma(DmaEvent::Ready(&block), acquired));
        let frame = match outcome {
            DmaEvent::Ready(frame) => frame,
            _ => {
                self.drain();
                return None;
            }
        };
        let after = (self.pga.0, self.pga.1);
        if after != acquired {
            self.capture.gain_changed();
            self.in_flight = Some((acquired, LUT_LEN / 4));
            self.mixed.extend([self.number + 1, self.number + 2]);
            self.steps.push((self.number, after));
        }
        assert!(self.capture.record_frame(&frame));
        self.drain();
        Some(frame)
    }
}

/// A published frame: the plateau of the core, the number of the window's
/// last block and the frame.
type Frame = (usize, u32, ReadoutFrame);

/// The bench run: the core stands `PLATEAU_BLOCKS` periods on every point
/// of `travel` in order.
fn run_board(
    travel: &[TravelPoint],
    profile: MidpointProfile,
    mechanical: Option<MechanicalScale>,
) -> (Board, Vec<Frame>) {
    let mut board = Board::new(front_end(&travel[0].setup), profile, mechanical);
    let mut frames = Vec::new();
    for (plateau, point) in travel.iter().enumerate() {
        for _ in 0..PLATEAU_BLOCKS {
            if let Some(frame) = board.acquire(point) {
                frames.push((plateau, board.number, frame));
            }
        }
    }
    (board, frames)
}

/// Whether all 64 blocks of the window ending at `block` lie on one plateau
/// and none of them was acquired across a PGA change or in its quarantine.
fn settled_window(board: &Board, block: u32) -> bool {
    let first = block + 1 - SMOOTHING_BLOCKS;
    let quarantined = board.mixed.iter().any(|mixed| (first..=block).contains(mixed));
    (first - 1) / PLATEAU_BLOCKS == (block - 1) / PLATEAU_BLOCKS && !quarantined
}

struct TempDirectory(PathBuf);

impl Drop for TempDirectory {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

/// `adc-capture` with `args` reading `wire` from a pseudo-terminal.
fn capture_from_port(args: &[&std::ffi::OsStr], blocks: usize, wire: &[u8], recording: &Path) -> Output {
    let (mut master, slave) = TTYPort::pair().unwrap();
    master.set_timeout(Duration::from_secs(3)).unwrap();
    let child = Command::new(env!("CARGO_BIN_EXE_lvdt"))
        .arg("adc-capture")
        .args(args)
        .args(["--port", &slave.name().unwrap(), "--blocks", &blocks.to_string()])
        .arg(recording)
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    // The test holds the slave end open, so a write would block once the
    // pseudo-terminal buffer fills: a capture that refused its arguments
    // gets an empty `wire`.
    for chunk in wire.chunks(4096) {
        master.write_all(chunk).unwrap();
    }
    child.wait_with_output().unwrap()
}

fn midpoint_profile(path: &Path) -> Output {
    Command::new(env!("CARGO_BIN_EXE_lvdt"))
        .arg("midpoint-profile")
        .arg(path)
        .output()
        .unwrap()
}

fn field(line: &str, key: &str) -> f64 {
    line.split_whitespace()
        .find_map(|field| field.strip_prefix(key))
        .unwrap_or_else(|| panic!("{key} missing: {line}"))
        .parse()
        .unwrap()
}

/// Field that ends the board's USB CDC line `M` for a frame. The block
/// number does not enter the field.
fn line_position(frame: &ReadoutFrame, scale: &MechanicalScale) -> String {
    let mut line = heapless::String::<LINE_BYTES>::new();
    format_sample(
        frame.window.sample,
        BlockNumber(1),
        Some(frame.position(scale)),
        &mut line,
    )
    .unwrap();
    line.trim_end().rsplit(' ').next().unwrap().to_owned()
}

/// In-phase and quadrature ratio of a published Midpoint frame.
fn ratios(frame: &ReadoutFrame) -> [f64; 2] {
    let measurement = frame.reading.as_ref().unwrap();
    let ElectricalReading::Midpoint(midpoint) = measurement.electrical else {
        panic!("Separate frame under Midpoint: {measurement:?}");
    };
    let MidpointResponse::ReferencePeakRatio(ratio) = midpoint.response else {
        panic!("profile normalizes by the reference peak");
    };
    [f64::from(ratio.in_phase.0), f64::from(ratio.quadrature.0)]
}

#[test]
fn bench_profile_from_coupled_model_runs_board_and_capture() {
    let mut travel: Vec<_> = travel_points(&["travel"], 28)
        .into_iter()
        .filter(|p| p.setup.mode == ReadoutMode::Midpoint)
        .collect();
    travel.sort_by(|a, b| a.position_um.total_cmp(&b.position_um));
    assert_eq!(travel.len(), 14);
    let setup = &travel[0].setup;
    let directory = std::env::temp_dir().join(format!("lvdt-bench-midpoint-{}", std::process::id()));
    fs::create_dir(&directory).unwrap();
    let temp = TempDirectory(directory);
    let path = |name: &str| temp.0.join(name);

    // 1. The bench numbers give the firmware profile: the generator's text is
    // the committed one the board model runs.
    let bench = measurements(setup, &front_end(setup));
    fs::write(path("bench.txt"), &bench).unwrap();
    let generated = midpoint_profile(&path("bench.txt"));
    assert!(generated.status.success(), "{generated:?}");
    let rust = String::from_utf8(generated.stdout).unwrap();
    assert!(
        rust == include_str!("data/midpoint_bench_profile.rs"),
        "tests/data/midpoint_bench_profile.rs отстал от генератора, новый текст:\n{rust}"
    );

    // 2. The core stands on every travel position of the model, up the
    // travel through the differential null.
    let (board, frames) = run_board(&travel, generated::midpoint_profile().unwrap(), None);
    let plateau_of = |block: u32| travel[((block - 1) / PLATEAU_BLOCKS) as usize].position_um;
    let steps: Vec<_> = board
        .steps
        .iter()
        .map(|&(block, (a, b))| (plateau_of(block), a.as_num(), b.as_num()))
        .collect();
    eprintln!("AGC steps (position µm, A, B): {steps:?}");
    // The AGC drives the signal input alone: up to ×64 on the null plateau
    // and back down as the core moves on. The reference keeps its ×2.
    assert!(steps.iter().all(|&(_, _, b)| b == 2), "{steps:?}");
    assert!(steps.contains(&(0., 64, 2)), "{steps:?}");
    let highest = steps.iter().map(|&(_, a, _)| a).max().unwrap();
    assert_eq!(highest, 64);
    assert!(steps.len() >= 8, "{steps:?}");
    // Every settled window reads the model's projection: the profile undoes
    // the gain, phase and polarity of each stage the AGC chose. A window the
    // board refused is one its AGC answered with a step, or one in the
    // lockout right after a step.
    let mut worst: f64 = 0.;
    let mut settled = vec![0; travel.len()];
    let mut refused = Vec::new();
    let stepped = |block: u32| board.steps.iter().any(|&(step, _)| step == block);
    for (index, (plateau, block, frame)) in frames.iter().enumerate() {
        if !settled_window(&board, *block) {
            continue;
        }
        let point = &travel[*plateau];
        if let Err(error) = &frame.reading {
            let locked = index > 0 && stepped(frames[index - 1].1);
            assert!(
                stepped(*block) || locked,
                "{} µm block {block}: {error:?} without an AGC step",
                point.position_um
            );
            refused.push((point.position_um, *block, format!("{error:?}")));
            continue;
        }
        let [mi, mq] = ratios(frame);
        let error = (mi - point.expected).hypot(mq - point.quadrature);
        assert!(
            error < READING_ERROR,
            "{} µm block {block}: board {mi} {mq}, model {} {}",
            point.position_um,
            point.expected,
            point.quadrature
        );
        worst = worst.max(error);
        settled[*plateau] += 1;
    }
    eprintln!(
        "{} frames, settled readings per plateau {settled:?}, worst MI/MQ error {worst:.3e}, \
         refused before a step {refused:?}",
        frames.len()
    );
    assert!(settled.iter().all(|&count| count >= 3), "{settled:?}");

    // 3. The capture with the bench file recomputes every line and every AGC
    // decision of the board, the steps of the signal input at the null
    // included.
    let blocks = board.number as usize;
    assert_eq!(board.recording.len(), blocks * ADC_RECORD_BYTES);
    let captured = capture_from_port(
        &[
            "midpoint".as_ref(),
            "--profile".as_ref(),
            path("bench.txt").as_os_str(),
        ],
        blocks,
        &board.wire,
        &path("capture.adc"),
    );
    assert!(captured.status.success(), "{captured:?}");
    assert!(fs::read(path("capture.adc")).unwrap() == board.recording);
    let check = String::from_utf8(captured.stderr).unwrap();
    eprintln!("{check}");
    assert!(
        check.starts_with(&format!(
            "usb adc_blocks={blocks} malformed_records=0 truncated_record=false missing_blocks=0 "
        )),
        "{check}"
    );
    assert!(
        check.contains(&format!(
            "board_lines matched={0} mismatched=0 unmatched=0 positions=0 other_axis=0 without_position={0}\n\
             board_agc matched={0} steps={1} mismatched=0 unmatched=0 unresolved=0\n",
            frames.len(),
            board.steps.len(),
        )),
        "{check}"
    );

    // 4. A bench file without a stage the AGC passed through is refused when
    // the profile is built, and the capture does not start with it.
    let missing = format!("a.pga.{highest}.gain");
    let line = bench.lines().find(|line| line.starts_with(&missing)).unwrap();
    fs::write(path("partial.txt"), bench.replacen(&format!("{line}\n"), "", 1)).unwrap();
    let refused = midpoint_profile(&path("partial.txt"));
    assert!(
        !refused.status.success() && refused.stdout.is_empty(),
        "{refused:?}"
    );
    let problem = format!("не заполнено поле {missing}");
    assert!(
        String::from_utf8_lossy(&refused.stderr).contains(&problem),
        "{refused:?}"
    );
    // The port stays silent: a capture that started would wait for blocks
    // and fail on the timeout, not on the profile.
    let refused = capture_from_port(
        &[
            "midpoint".as_ref(),
            "--profile".as_ref(),
            path("partial.txt").as_os_str(),
        ],
        blocks,
        &[],
        &path("partial.adc"),
    );
    assert!(!refused.status.success(), "{refused:?}");
    assert!(
        String::from_utf8_lossy(&refused.stderr).contains(&problem),
        "{refused:?}"
    );
    assert!(!path("partial.adc").exists());

    // 5. Draft plateau file from the recording. Each draft plateau lies
    // within one plateau of the bench; the operator keeps the longest piece
    // of each. A PGA step whose windows read alike stays inside a piece:
    // the replay skips its quarantine, the draft splits only at a gap, a
    // refused window or a spread above the limit.
    let profiled = |command: &str| {
        let mut command_line = Command::new(env!("CARGO_BIN_EXE_lvdt"));
        command_line
            .args([command, "midpoint", "--profile"])
            .arg(path("bench.txt"));
        command_line
    };
    let draft = profiled("mechanical-points")
        .args(["--find-plateaus", "--max-spread", MAX_SPREAD, "--block-gains"])
        .arg(path("capture.adc"))
        .output()
        .unwrap();
    assert!(draft.status.success(), "{draft:?}");
    let draft = String::from_utf8(draft.stdout).unwrap();
    let mut pieces: BTreeMap<usize, [u32; 2]> = BTreeMap::new();
    for line in draft.lines().skip(1).filter(|l| !l.starts_with('#')) {
        let fields: Vec<_> = line.split_whitespace().collect();
        let piece: [u32; 2] = [fields[2].parse().unwrap(), fields[3].parse().unwrap()];
        let plateau = ((piece[0] - 1) / PLATEAU_BLOCKS) as usize;
        assert_eq!(plateau, ((piece[1] - 1) / PLATEAU_BLOCKS) as usize, "{line}");
        let longest = pieces.entry(plateau).or_insert(piece);
        if piece[1] - piece[0] > longest[1] - longest[0] {
            *longest = piece;
        }
    }
    assert_eq!(pieces.len(), travel.len(), "{draft}");

    // 6. The filled plateau file: the model's table positions fit, the
    // others check the scale.
    let mut plan = String::from("lvdt-plateaus-v1 degree=5\n");
    for (&plateau, [first, last]) in &pieces {
        let point = &travel[plateau];
        let role = if point.fit { "fit" } else { "check" };
        plan.push_str(&format!("{} up {first} {last} {role}\n", point.position_um));
    }
    fs::write(path("plateaus.txt"), &plan).unwrap();
    let points = profiled("mechanical-points")
        .arg("--plateaus")
        .arg(path("plateaus.txt"))
        .args([
            "--max-spread",
            MAX_SPREAD,
            "--max-check-error",
            MAX_CHECK_ERROR_UM,
            "--block-gains",
        ])
        .arg(path("capture.adc"))
        .arg(path("travel.txt"))
        .output()
        .unwrap();
    assert!(points.status.success(), "{points:?}");
    let report = String::from_utf8(points.stdout).unwrap();
    let table = fs::read_to_string(path("travel.txt")).unwrap();
    eprintln!("{plan}{table}{report}");
    assert!(
        table.starts_with("lvdt-mechanical-v1 midpoint-ratio degree=5"),
        "{table}"
    );
    let summary = report
        .lines()
        .find(|line| line.starts_with("check_summary "))
        .unwrap();
    assert!(summary.starts_with("check_summary plateaus=7 "), "{summary}");
    let check_error = field(summary, "max_abs_error_um=");

    // 7. The generated firmware scale is the committed one.
    let rust = Command::new(env!("CARGO_BIN_EXE_lvdt"))
        .args(["mechanical-calibration", "--rust"])
        .arg(path("travel.txt"))
        .output()
        .unwrap();
    assert!(rust.status.success(), "{rust:?}");
    let rust = String::from_utf8(rust.stdout).unwrap();
    assert!(
        rust == include_str!("data/mechanical_bench_midpoint.rs"),
        "tests/data/mechanical_bench_midpoint.rs отстал от генератора, новый текст:\n{rust}"
    );

    // 8. The board flashed with the profile and this scale runs the bench
    // again. Its windows, AGC and stream are those of the first run; the
    // capture with the same files finds the board's position in every line.
    let scale = generated::mechanical_calibration().unwrap();
    let (calibrated, located) = run_board(&travel, generated::midpoint_profile().unwrap(), Some(scale));
    assert!(calibrated.recording == board.recording);
    let captured = capture_from_port(
        &[
            "midpoint".as_ref(),
            "--profile".as_ref(),
            path("bench.txt").as_os_str(),
            "--mechanical".as_ref(),
            path("travel.txt").as_os_str(),
        ],
        blocks,
        &calibrated.wire,
        &path("calibrated.adc"),
    );
    assert!(captured.status.success(), "{captured:?}");
    assert!(fs::read(path("calibrated.adc")).unwrap() == board.recording);
    let check = String::from_utf8(captured.stderr).unwrap();
    eprintln!("{check}");
    assert!(
        check.contains(&format!(
            "board_lines matched={0} mismatched=0 unmatched=0 positions={0} other_axis=0 without_position=0\n\
             board_agc matched={0} steps={1} mismatched=0 unmatched=0 unresolved=0\n",
            located.len(),
            calibrated.steps.len(),
        )),
        "{check}"
    );
    // The host's positions by frame block are the board's.
    let host: Vec<(u32, String)> = String::from_utf8(captured.stdout)
        .unwrap()
        .lines()
        .filter_map(|line| {
            let position = line
                .split_whitespace()
                .find(|f| f.starts_with("position_um=") || f.starts_with("position_unavailable="))?;
            Some((field(line, "block=") as u32, position.to_owned()))
        })
        .collect();
    let live: Vec<(u32, String)> = located
        .iter()
        .filter(|(_, _, frame)| frame.reading.is_ok())
        .map(|(_, block, frame)| (*block, line_position(frame, &scale)))
        .collect();
    assert_eq!(live, host);
    // Every settled window of a plateau the table covers reads where the
    // core stood in the model, within the error of the check plateaus.
    let mut worst = [0f64; 2];
    for (plateau, block, frame) in &located {
        let point = &travel[*plateau];
        if !settled_window(&calibrated, *block) || frame.reading.is_err() {
            continue;
        }
        let x = frame.position(&scale).unwrap().0;
        let error = (x - point.position_um).abs();
        worst[usize::from(!point.fit)] = worst[usize::from(!point.fit)].max(error);
    }
    eprintln!(
        "worst reading error fit {:.4} µm, check {:.4} µm, check_summary {check_error} µm",
        worst[0], worst[1]
    );
    assert!(worst[1] <= check_error + 1e-6, "{worst:?} {summary}");
    assert!(worst[0] <= worst[1], "{worst:?}");
}

/// Committed generator output `tests/data/{name}`. A stale file fails the
/// test, and the new text lands in the target's test directory to be copied.
fn assert_generated(name: &str, generated: &str, committed: &str) {
    if generated != committed {
        let fresh = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
        fs::write(&fresh, generated).unwrap();
        panic!(
            "tests/data/{name} отстал от генератора, новый текст: {}",
            fresh.display()
        );
    }
}

/// Backlash of the core on the down pass of the two-approach bench, µm.
const BACKLASH_UM: f64 = 2.;
/// Control error of the same history without backlash and without the
/// board's PGA: the Midpoint column of
/// `one_calibration_reads_both_travel_directions_of_pinned_core_alike`
/// in docs/MECHANICAL.md, «Подход с двух сторон». The quintic misses the
/// knee near −62 µm alike here; the board differs only by the ADC
/// quantization at the stages its AGC chose.
const PASSES_CHECK_ERROR_UM: f64 = 0.213;
/// How far the board's control error may stray from it by quantization.
const QUANTIZATION_UM: f64 = 0.01;

/// Midpoint points of a `travel-passes` history in the order the core visits
/// them.
fn midpoint_passes(args: &[&str], count: usize) -> Vec<TravelPoint> {
    let travel: Vec<_> = travel_points(args, 2 * count)
        .into_iter()
        .filter(|p| p.setup.mode == ReadoutMode::Midpoint)
        .collect();
    assert_eq!(travel.len(), count);
    travel
}

/// A `travel-passes` history through the board, read by the mechanical
/// scale of the board's first rising pass.
struct TwoWayBench {
    /// `mechanical-points` over the recording of the board without a scale.
    report:   String,
    /// Positions the board with the scale published in settled windows,
    /// by plateau; a plateau whose core stands beyond the table is missing.
    readings: BTreeMap<usize, Vec<f64>>,
}

/// Steps of the bench common to every `travel-passes` history, the material
/// memory giving the profile of `generated_passes`. `scale_file` names the
/// committed scale of the history in tests/data/: the board reads with
/// `scale` once the generator output matches `committed_scale`.
fn two_way_bench(
    travel: &[TravelPoint],
    temp: &Path,
    scale_file: &str,
    committed_scale: &str,
    scale: impl FnOnce() -> MechanicalScale,
) -> TwoWayBench {
    let setup = &travel[0].setup;
    let path = |name: &str| temp.join(name);

    // 1. The bench numbers of this history give its own firmware profile.
    let bench = measurements(setup, &front_end(setup));
    fs::write(path("bench.txt"), &bench).unwrap();
    let generated = midpoint_profile(&path("bench.txt"));
    assert!(generated.status.success(), "{generated:?}");
    assert_generated(
        "midpoint_passes_profile.rs",
        &String::from_utf8(generated.stdout).unwrap(),
        include_str!("data/midpoint_passes_profile.rs"),
    );

    // 2. The board reads every settled window as the model projects it, and
    // the capture recomputes all its lines and AGC decisions.
    let (board, frames) = run_board(travel, generated_passes::midpoint_profile().unwrap(), None);
    let mut worst: f64 = 0.;
    for (plateau, block, frame) in &frames {
        if !settled_window(&board, *block) || frame.reading.is_err() {
            continue;
        }
        let point = &travel[*plateau];
        let [mi, mq] = ratios(frame);
        worst = worst.max((mi - point.expected).hypot(mq - point.quadrature));
    }
    eprintln!("{} frames, worst MI/MQ error {worst:.3e}", frames.len());
    assert!(worst < READING_ERROR, "{worst}");
    let blocks = board.number as usize;
    let bench_path = path("bench.txt");
    let profile_args: [&std::ffi::OsStr; 3] =
        ["midpoint".as_ref(), "--profile".as_ref(), bench_path.as_os_str()];
    let captured = capture_from_port(&profile_args, blocks, &board.wire, &path("capture.adc"));
    assert!(captured.status.success(), "{captured:?}");
    let check = String::from_utf8(captured.stderr).unwrap();
    // The decision after a window shows in the headers of blocks N+1 … N+3:
    // a window ending in the last three blocks of the recording keeps it
    // unchecked, see docs/ADC_REPLAY.md.
    let cut = frames
        .iter()
        .filter(|(_, block, _)| *block as usize + 3 > blocks)
        .count();
    assert!(cut <= 1);
    assert!(
        check.contains(&format!(
            "board_lines matched={0} mismatched=0 unmatched=0 positions=0 other_axis=0 without_position={0}\n\
             board_agc matched={1} steps={2} mismatched=0 unmatched={cut} unresolved=0\n",
            frames.len(),
            frames.len() - cut,
            board.steps.len(),
        )),
        "{check}"
    );

    // 3. Plateaus from the recording, the longest piece of each. The plan
    // names the plateau coordinate and the cycle on every pass, as the bench
    // operator does; the rising pass of the first cycle fits the table and
    // every other plateau checks.
    let profiled = |command: &str| {
        let mut command_line = Command::new(env!("CARGO_BIN_EXE_lvdt"));
        command_line
            .args([command, "midpoint", "--profile"])
            .arg(path("bench.txt"));
        command_line
    };
    let draft = profiled("mechanical-points")
        .args(["--find-plateaus", "--max-spread", MAX_SPREAD, "--block-gains"])
        .arg(path("capture.adc"))
        .output()
        .unwrap();
    assert!(draft.status.success(), "{draft:?}");
    let draft = String::from_utf8(draft.stdout).unwrap();
    let mut pieces: BTreeMap<usize, [u32; 2]> = BTreeMap::new();
    for line in draft.lines().skip(1).filter(|l| !l.starts_with('#')) {
        let fields: Vec<_> = line.split_whitespace().collect();
        let piece: [u32; 2] = [fields[2].parse().unwrap(), fields[3].parse().unwrap()];
        let plateau = ((piece[0] - 1) / PLATEAU_BLOCKS) as usize;
        assert_eq!(plateau, ((piece[1] - 1) / PLATEAU_BLOCKS) as usize, "{line}");
        let longest = pieces.entry(plateau).or_insert(piece);
        if piece[1] - piece[0] > longest[1] - longest[0] {
            *longest = piece;
        }
    }
    assert_eq!(pieces.len(), travel.len(), "{draft}");
    let mut plan = String::from("lvdt-plateaus-v1 degree=5\n");
    for (&plateau, [first, last]) in &pieces {
        let point = &travel[plateau];
        let (approach, role) = match point.pass {
            TravelPass::Up if point.fit && point.cycle == TravelCycle(1) => ("up", "fit"),
            TravelPass::Up => ("up", "check"),
            _ => ("down", "check"),
        };
        plan.push_str(&format!(
            "{} {approach} {first} {last} {role} {}\n",
            point.plateau_um, point.cycle.0
        ));
    }
    fs::write(path("plateaus.txt"), &plan).unwrap();
    let points = profiled("mechanical-points")
        .arg("--plateaus")
        .arg(path("plateaus.txt"))
        .args(["--max-spread", MAX_SPREAD, "--block-gains"])
        .arg(path("capture.adc"))
        .arg(path("travel.txt"))
        .output()
        .unwrap();
    assert!(points.status.success(), "{points:?}");
    let report = String::from_utf8(points.stdout).unwrap();
    eprintln!("{plan}{report}");

    // 4. The scale of the rising pass, committed, goes into the board, and
    // the capture finds the board's position in every line.
    let rust = Command::new(env!("CARGO_BIN_EXE_lvdt"))
        .args(["mechanical-calibration", "--rust"])
        .arg(path("travel.txt"))
        .output()
        .unwrap();
    assert!(rust.status.success(), "{rust:?}");
    assert_generated(
        scale_file,
        &String::from_utf8(rust.stdout).unwrap(),
        committed_scale,
    );
    let scale = scale();
    let (calibrated, located) = run_board(travel, generated_passes::midpoint_profile().unwrap(), Some(scale));
    assert!(calibrated.recording == board.recording);
    let mut mechanical_args = profile_args.to_vec();
    let table = path("travel.txt");
    mechanical_args.extend(["--mechanical".as_ref(), table.as_os_str()]);
    let captured = capture_from_port(
        &mechanical_args,
        blocks,
        &calibrated.wire,
        &path("calibrated.adc"),
    );
    assert!(captured.status.success(), "{captured:?}");
    let check = String::from_utf8(captured.stderr).unwrap();
    assert!(
        check.contains(&format!(
            "board_lines matched={0} mismatched=0 unmatched=0 positions={0} other_axis=0 without_position=0\n",
            located.len(),
        )),
        "{check}"
    );
    let host: Vec<(u32, String)> = String::from_utf8(captured.stdout)
        .unwrap()
        .lines()
        .filter_map(|line| {
            let position = line
                .split_whitespace()
                .find(|f| f.starts_with("position_um=") || f.starts_with("position_unavailable="))?;
            Some((field(line, "block=") as u32, position.to_owned()))
        })
        .collect();
    let live: Vec<(u32, String)> = located
        .iter()
        .filter(|(_, _, frame)| frame.reading.is_ok())
        .map(|(_, block, frame)| (*block, line_position(frame, &scale)))
        .collect();
    assert_eq!(live, host);

    let mut readings: BTreeMap<usize, Vec<f64>> = BTreeMap::new();
    for (plateau, block, frame) in &located {
        if settled_window(&calibrated, *block) {
            if let Ok(x) = frame.position(&scale) {
                readings.entry(*plateau).or_default().push(x.0);
            }
        }
    }
    TwoWayBench { report, readings }
}

/// Largest |error_um| of the rising check plateaus of cycle 1: how far the
/// scale misses the core where the core stands on the plateau.
fn rising_check_error(report: &str) -> f64 {
    report
        .lines()
        .filter(|line| line.starts_with("plateau ") && line.contains(" approach=up cycle=1 role=check "))
        .map(|line| field(line, "error_um=").abs())
        .fold(0f64, f64::max)
}

fn mean(values: &[f64]) -> f64 {
    values.iter().sum::<f64>() / values.len() as f64
}

/// The bench of docs/BENCH.md approached from both sides. The core rises
/// over the 14 plateaus of `travel-passes` and comes back down standing
/// `BACKLASH_UM` above each one, the material state carried throughout.
/// The scale fit on the rising pass reads the true core position on both:
/// the report's `up_minus_down_um` is −B within the scale error, and it is
/// the difference of the board's own readings on the two approaches.
#[test]
fn bench_two_approaches_read_the_backlash_of_the_core() {
    let backlash = BACKLASH_UM.to_string();
    let travel = midpoint_passes(&["travel-passes", "--backlash-um", &backlash], 28);
    let directory = std::env::temp_dir().join(format!("lvdt-bench-passes-{}", std::process::id()));
    fs::create_dir(&directory).unwrap();
    let temp = TempDirectory(directory);
    let TwoWayBench { report, readings } = two_way_bench(
        &travel,
        &temp.0,
        "mechanical_passes_midpoint.rs",
        include_str!("data/mechanical_passes_midpoint.rs"),
        || generated_passes::mechanical_calibration().unwrap(),
    );

    // 5. The rising checks of the report miss the core as in the history
    // without backlash. The board reads where the core stood on both passes
    // within that error. The down plateau at +70 µm leaves the core above
    // the table: no position there.
    let check_error = rising_check_error(&report);
    eprintln!("rising check error {check_error:.4} µm, without backlash and PGA {PASSES_CHECK_ERROR_UM} µm");
    assert!(
        (check_error - PASSES_CHECK_ERROR_UM).abs() < QUANTIZATION_UM,
        "{check_error}"
    );
    let mut worst = 0f64;
    for (plateau, point) in travel.iter().enumerate() {
        match readings.get(&plateau) {
            Some(values) => {
                for x in values {
                    worst = worst.max((x - point.position_um).abs());
                }
            }
            None => {
                assert!(
                    point.pass == TravelPass::Down && point.plateau_um == 70.,
                    "{} µm {:?}: no settled position",
                    point.position_um,
                    point.pass
                )
            }
        }
    }
    eprintln!("worst board reading against the core {worst:.4} µm");
    assert!(worst <= check_error, "{worst}");

    // 6. The report's two-way difference is the board's and the backlash.
    let mut compared = 0;
    for line in report
        .lines()
        .filter(|line| line.starts_with("approach position_um="))
    {
        let x = field(line, "position_um=");
        let up = travel
            .iter()
            .position(|p| p.pass == TravelPass::Up && p.plateau_um == x)
            .unwrap();
        let down = travel
            .iter()
            .position(|p| p.pass == TravelPass::Down && p.plateau_um == x)
            .unwrap();
        if x == 70. {
            assert!(line.ends_with(" up_minus_down=OutsideCalibration"), "{line}");
            continue;
        }
        let difference = field(line, "up_minus_down_um=");
        let board = mean(&readings[&up]) - mean(&readings[&down]);
        assert!((difference - board).abs() < 0.005, "{line}: board {board:+.6}");
        assert!((difference + BACKLASH_UM).abs() <= 2. * check_error, "{line}");
        compared += 1;
    }
    assert_eq!(compared, 13, "{report}");
    // The summary takes the 13 that read and names the one that does not.
    let summary = report
        .lines()
        .find(|line| line.starts_with("approach_summary "))
        .unwrap();
    assert!(
        summary.starts_with("approach_summary coordinates=14 max_abs_up_minus_down_um=")
            && summary.ends_with(" unreadable=1"),
        "{summary}"
    );
}

/// Drift of the core from one cycle of the repeatability bench to the
/// next, µm.
const CYCLE_OFFSET_UM: f64 = 3.;

/// The bench of docs/BENCH.md run twice over a shortened travel: the seven
/// fit coordinates and two checks, up and down with `BACKLASH_UM`, the second
/// cycle standing `CYCLE_OFFSET_UM` higher, the material state carried
/// through both. The scale of the first rising pass reads the true core on
/// every pass. The report's repeatability over the two cycles of a plateau
/// is the drift D, and the two approaches of each cycle differ by −B.
#[test]
fn bench_cycles_repeat_by_the_drift_of_the_core() {
    let [backlash, offset] = [BACKLASH_UM, CYCLE_OFFSET_UM].map(|value| value.to_string());
    let travel = midpoint_passes(
        &[
            "travel-passes",
            "--cycles",
            "2",
            "--cycle-offset-um",
            &offset,
            "--backlash-um",
            &backlash,
            "--points",
            "fit+2",
        ],
        36,
    );
    let directory = std::env::temp_dir().join(format!("lvdt-bench-cycles-{}", std::process::id()));
    fs::create_dir(&directory).unwrap();
    let temp = TempDirectory(directory);
    let TwoWayBench { report, readings } = two_way_bench(
        &travel,
        &temp.0,
        "mechanical_cycles_midpoint.rs",
        include_str!("data/mechanical_cycles_midpoint.rs"),
        || generated_cycles::mechanical_calibration().unwrap(),
    );
    eprintln!("{report}");

    // 5. The board reads where the core stood on every pass and cycle within
    // the scale error of the full travel, worst at the knee near −62 µm. The
    // two checks of the shortened travel lie away from it. Every pass at
    // +70 µm but the first rising one leaves the core above the table.
    let check_error = rising_check_error(&report);
    eprintln!("rising check error {check_error:.4} µm");
    assert!(check_error <= PASSES_CHECK_ERROR_UM, "{check_error}");
    let mut worst = 0f64;
    for (plateau, point) in travel.iter().enumerate() {
        match readings.get(&plateau) {
            Some(values) => {
                for x in values {
                    worst = worst.max((x - point.position_um).abs());
                }
            }
            None => {
                assert!(
                    point.plateau_um == 70. && (point.pass, point.cycle) != (TravelPass::Up, TravelCycle(1)),
                    "{} µm {:?} {:?}: no settled position",
                    point.position_um,
                    point.pass,
                    point.cycle
                )
            }
        }
    }
    eprintln!("worst board reading against the core {worst:.4} µm");
    assert!(worst <= PASSES_CHECK_ERROR_UM + QUANTIZATION_UM, "{worst}");

    // The board's mean reading of a plateau, by coordinate, pass and cycle.
    let board = |x: f64, pass: TravelPass, cycle: u32| {
        let plateau = travel
            .iter()
            .position(|p| p.plateau_um == x && p.pass == pass && p.cycle == TravelCycle(cycle))
            .unwrap();
        readings.get(&plateau).map(|values| mean(values))
    };
    let approach = |line: &str| {
        if line.contains(" approach=up ") {
            TravelPass::Up
        } else {
            TravelPass::Down
        }
    };

    // 6. The report's repeatability of a plateau over the two cycles is the
    // board's and the drift D, the second cycle reading higher.
    let mut compared = 0;
    for line in report
        .lines()
        .filter(|line| line.starts_with("repeatability position_um="))
    {
        let x = field(line, "position_um=");
        assert!(line.contains(" cycles=2"), "{line}");
        let (Some(first), Some(second)) = (board(x, approach(line), 1), board(x, approach(line), 2)) else {
            assert!(x == 70. && line.ends_with(" range=OutsideCalibration"), "{line}");
            continue;
        };
        let range = field(line, "range_um=");
        assert!(
            (range - (second - first)).abs() < 0.005,
            "{line}: board {first:+.6} {second:+.6}"
        );
        assert!((range - CYCLE_OFFSET_UM).abs() <= 2. * worst, "{line}");
        compared += 1;
    }
    assert_eq!(compared, 16, "{report}");
    let summary = report
        .lines()
        .find(|line| line.starts_with("repeatability_summary "))
        .unwrap();
    assert!(
        summary.starts_with("repeatability_summary points=18 max_range_um=")
            && summary.ends_with(" unreadable=2"),
        "{summary}"
    );

    // 7. The two approaches differ by −B in each cycle, and so do the means
    // over the cycles that the report compares.
    for cycle in [1, 2] {
        for x in [-70., -45., -33., -20., 0., 20., 38., 45.] {
            let up = board(x, TravelPass::Up, cycle).unwrap();
            let down = board(x, TravelPass::Down, cycle).unwrap();
            assert!(
                (up - down + BACKLASH_UM).abs() <= 2. * worst,
                "{x} µm cycle {cycle}: up {up:+.6} down {down:+.6}"
            );
        }
    }
    let mut compared = 0;
    for line in report
        .lines()
        .filter(|line| line.starts_with("approach position_um="))
    {
        let x = field(line, "position_um=");
        if x == 70. {
            assert!(line.ends_with(" up_minus_down=OutsideCalibration"), "{line}");
            continue;
        }
        let difference = field(line, "up_minus_down_um=");
        let [up, down] = [TravelPass::Up, TravelPass::Down]
            .map(|pass| (board(x, pass, 1).unwrap() + board(x, pass, 2).unwrap()) / 2.);
        assert!((difference - (up - down)).abs() < 0.005, "{line}");
        assert!((difference + BACKLASH_UM).abs() <= 2. * worst, "{line}");
        compared += 1;
    }
    assert_eq!(compared, 8, "{report}");
    let summary = report
        .lines()
        .find(|line| line.starts_with("approach_summary "))
        .unwrap();
    assert!(
        summary.starts_with("approach_summary coordinates=9 max_abs_up_minus_down_um=")
            && summary.ends_with(" unreadable=1"),
        "{summary}"
    );
}
