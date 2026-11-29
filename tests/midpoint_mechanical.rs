//! Mechanical scale on the Midpoint readout of a board.
//!
//! A board model runs `Firmware` with the profile of
//! `adc-replay midpoint-synthetic` and its AGC while the core stands on
//! plateaus through the differential null. The recording with per-block
//! gains gives a `midpoint-ratio` table through `mechanical-points`, the
//! table gives Rust code through `mechanical-calibration --rust`, and the
//! generated scale, committed as `tests/data/mechanical_midpoint.rs`,
//! converts the board's frames like `adc-replay --mechanical`.

use std::ffi::OsStr;
use std::io::Write;
use std::path::PathBuf;
use std::process::{
    Command,
    Output,
    Stdio,
};

use lvdt::display::{
    ScreenMode,
    format_frame,
    format_screen,
};
use lvdt::firmware::{
    Firmware,
    MidpointProfile,
    ReadoutFrame,
    ReadoutMode,
    SMOOTHING_BLOCKS,
};
use lvdt::lut::LUT_LEN;
use lvdt::measurement::{
    DiagnosticEvidence,
    ExcitationEvidence,
    InputCalibration,
    InputChannel,
    MidpointInputs,
    MidpointNormalization,
    PeakVolts,
    PhaseCalibration,
    Polarity,
    Radians,
    RmsVolts,
    SensorIntegrity,
    SignalLimits,
    VoltsPerAdcCount,
};
use lvdt::mechanical_scale::{
    Axis,
    MechanicalScale,
    PositionUnavailable,
};
use lvdt::pga::PgaGain;
use lvdt::sampling::DmaEvent;
use lvdt::usb_cdc::stream::{
    self,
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

#[path = "support/board.rs"]
mod board;

use board::BoardPga;

mod generated {
    use lvdt::mechanical_scale;
    include!("data/mechanical_midpoint.rs");
}

/// Midpoint readout I = A/B of the signal over the reference input, both in
/// phase. It bends like the Separate characteristic of the other mechanical
/// tests and reaches |I| ≈ 0.81 at ±40 µm.
fn ratio(x: f64) -> f64 {
    6. * (0.004 * x - 4e-7 * x * x * x)
}

/// Reference peak at unit gain, ADC counts: 1200 at the starting ×4.
const AMPLITUDE: f64 = 300.;
/// Fit plateaus every 10 µm on ±40 µm, an interior check plateau and one
/// 1.5 µm past the upper end.
const COORDINATES: [f64; 11] = [-40., -30., -20., -10., 0., 10., 20., 30., 40., -13.5, 41.5];
/// Ten windows: room for the AGC to walk the signal PGA to the null and
/// back while the rest of the plateau still reads.
const PLATEAU_BLOCKS: u32 = 640;
const RECORD_BYTES: usize = 4 + 2 + 4 * LUT_LEN;
const EVIDENCE: DiagnosticEvidence = DiagnosticEvidence {
    excitation: ExcitationEvidence::Unverified,
    sensor:     SensorIntegrity::Unverified,
};

/// The core jitters by ±0.05 µm in 50-block steps, so windows of one
/// plateau scatter around its mean and the endpoints need the tolerance.
fn jitter(block: u32) -> f64 {
    0.05 * (f64::from(block / 50 % 3) - 1.)
}

/// Board profile of `adc-replay midpoint-synthetic` without
/// `--synthetic-calibration`: the nominal ADC scale on signal A and
/// reference B, zero phase at every PGA pair, a 1 mV residual and peak
/// floor. `adc_replay` lives in the host binary, so the test repeats the
/// profile; the frame-by-frame comparison with the replay fails if the two
/// drift apart.
fn synthetic_profile(normalization: MidpointNormalization) -> MidpointProfile {
    let input =
        |channel| InputCalibration::new(channel, VoltsPerAdcCount(3.3 / 4096.0), Polarity::Normal).unwrap();
    let residual = RmsVolts(0.001);
    let inputs = MidpointInputs::new(
        input(InputChannel::A),
        input(InputChannel::B),
        residual,
        SignalLimits::new(PeakVolts(0.001), residual).unwrap(),
    )
    .unwrap();
    let mut profile = MidpointProfile::new(inputs, normalization, Polarity::Normal);
    for a in PgaGain::ALL {
        for b in PgaGain::ALL {
            profile.set_phase(a, b, PhaseCalibration::new(Radians(0.0)).unwrap());
        }
    }
    profile
}

/// The loop of `adc_dma` in src/main.rs: AGC writes the PGA after a frame,
/// the write lands a quarter into the next period, and the two periods
/// after it are recorded as mixed, as `adc-capture` stores them. Blocks and
/// lines go out through the firmware's USB CDC `Writer`, which a host
/// reads at once.
struct Board {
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
    fn new(normalization: MidpointNormalization) -> Self {
        // The queues and the link live as long as the test process, like
        // the board's statics.
        let link: &'static StreamLink = Box::leak(Box::new(StreamLink::new()));
        let (capture, writer) = stream::split(
            link,
            Box::leak(Box::new(AdcQueue::new())),
            Box::leak(Box::new(SampleQueue::new())),
            None,
        );
        link.set_open(true);
        Self {
            firmware: Firmware::new(SMOOTHING_BLOCKS, Some(synthetic_profile(normalization))),
            pga: BoardPga(PgaGain::X4, PgaGain::X4),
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

    /// The host reads everything the writer has.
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

    /// One period of the core at `x` µm in `mode`, and the frame it ends.
    fn acquire(&mut self, x: f64, mode: ReadoutMode) -> Option<ReadoutFrame> {
        self.number += 1;
        let acquired = (self.pga.0, self.pga.1);
        let (before, switch) = self.in_flight.take().unwrap_or((acquired, 0));
        let block = board::period(AMPLITUDE, [ratio(x), 1.], before, acquired, switch);
        let outcome = self
            .firmware
            .push_dma(DmaEvent::Ready(&block), &mut self.pga, mode, EVIDENCE);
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

struct TempFile(PathBuf);

impl Drop for TempFile {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

fn temp(name: &str) -> TempFile {
    TempFile(std::env::temp_dir().join(format!(
        "lvdt-midpoint-mechanical-{name}-{}.txt",
        std::process::id()
    )))
}

/// Runs `lvdt` with `input` on stdin and requires success.
fn lvdt_stdin(args: &[&OsStr], input: &[u8]) -> Output {
    let mut child = Command::new(env!("CARGO_BIN_EXE_lvdt"))
        .args(args)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    child.stdin.take().unwrap().write_all(input).unwrap();
    let output = child.wait_with_output().unwrap();
    assert!(output.status.success(), "{args:?}: {output:?}");
    output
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

/// Plateau index of a frame whose 64 blocks all lie on one plateau.
fn settled_plateau(block: u32) -> Option<u32> {
    let first = block - SMOOTHING_BLOCKS + 1;
    let plateau = (first - 1) / PLATEAU_BLOCKS;
    (plateau == (block - 1) / PLATEAU_BLOCKS).then_some(plateau)
}

#[test]
fn midpoint_scale_from_board_recording_reads_frames_like_adc_replay() {
    let mut board = Board::new(MidpointNormalization::ReferencePeakRatio);
    let mut plan = String::from("lvdt-plateaus-v1 degree=5\n");
    let mut frames = Vec::new();
    for (index, x) in COORDINATES.into_iter().enumerate() {
        let first = board.number + 1;
        for _ in 0..PLATEAU_BLOCKS {
            let block = board.number + 1;
            if let Some(frame) = board.acquire(x + jitter(block), ReadoutMode::Midpoint) {
                frames.push((board.number, frame));
            }
        }
        let role = if index < 9 { "fit" } else { "check" };
        plan.push_str(&format!("{x} up {first} {} {role}\n", board.number));
    }
    // Near the null the AGC raises the signal PGA alone, and lowers it
    // again as the core moves on; the reference stays at ×4.
    let steps: Vec<_> = board
        .steps
        .iter()
        .map(|(_, (a, b))| (a.as_num(), b.as_num()))
        .collect();
    eprintln!(
        "AGC steps: {:?}",
        board
            .steps
            .iter()
            .map(|(n, (a, _))| (n, a.as_num()))
            .collect::<Vec<_>>()
    );
    assert!(steps.iter().all(|&(_, b)| b == 4), "{steps:?}");
    assert!(steps.iter().any(|&(a, _)| a >= 16), "{steps:?}");
    assert!(steps.len() >= 4, "{steps:?}");
    let recording = board.recording.clone();
    assert_eq!(recording.len(), RECORD_BYTES * board.number as usize);

    // `adc-capture` stores the stream as this recording and recomputes the
    // board's windows and its independent AGC decisions: all ten steps of
    // the signal PGA and every hold. The capture ends here, before the mode
    // switch below: lines without a position do not say which mode the
    // board read.
    let capture_file = temp("capture");
    let captured = lvdt_stdin(
        &[
            "adc-capture".as_ref(),
            "midpoint-synthetic".as_ref(),
            "--file".as_ref(),
            "-".as_ref(),
            capture_file.0.as_os_str(),
        ],
        &board.wire,
    );
    assert!(std::fs::read(&capture_file.0).unwrap() == recording);
    let check = String::from_utf8(captured.stderr).unwrap();
    assert!(
        check.contains(&format!(
            "board_lines matched={0} mismatched=0 unmatched=0 positions=0 other_axis=0 without_position={0}\n\
             board_agc matched={0} steps=10 mismatched=0 unmatched=0 unresolved=0\n",
            frames.len(),
        )),
        "{check}"
    );

    // Bench commands on the recording.
    let plan_file = temp("plateaus");
    let table_file = temp("table");
    std::fs::write(&plan_file.0, &plan).unwrap();
    lvdt_stdin(
        &[
            "mechanical-points".as_ref(),
            "midpoint-synthetic".as_ref(),
            "--plateaus".as_ref(),
            plan_file.0.as_os_str(),
            "--max-spread".as_ref(),
            "0.01".as_ref(),
            "--block-gains".as_ref(),
            "-".as_ref(),
            table_file.0.as_os_str(),
        ],
        &recording,
    );
    let table = std::fs::read_to_string(&table_file.0).unwrap();
    assert!(table.starts_with("lvdt-mechanical-v1 midpoint-ratio "), "{table}");

    let rust = Command::new(env!("CARGO_BIN_EXE_lvdt"))
        .args(["mechanical-calibration", "--rust"])
        .arg(&table_file.0)
        .output()
        .unwrap();
    assert!(rust.status.success(), "{rust:?}");
    let rust = String::from_utf8(rust.stdout).unwrap();
    assert!(
        rust == include_str!("data/mechanical_midpoint.rs"),
        "tests/data/mechanical_midpoint.rs отстал от генератора, новый текст:\n{rust}"
    );

    // Positions of `adc-replay midpoint-synthetic --mechanical`, by frame block.
    let replay = lvdt_stdin(
        &[
            "adc-replay".as_ref(),
            "midpoint-synthetic".as_ref(),
            "--mechanical".as_ref(),
            table_file.0.as_os_str(),
            "--block-gains".as_ref(),
            "-".as_ref(),
        ],
        &recording,
    );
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

    // The board's frames under the generated scale: line `M` and OLED.
    let scale = generated::mechanical_calibration().unwrap();
    let mut located = Vec::new();
    for (block, frame) in &frames {
        assert_eq!(frame.mode, ReadoutMode::Midpoint);
        let field = line_position(frame, &scale);
        let electrical = format_frame(frame, ScreenMode::Position);
        let (top, bottom) = format_screen(frame, ScreenMode::Position, Some(&scale));
        let Ok(_) = frame.reading else {
            assert_eq!(field, "position_unavailable=NoReading");
            assert_eq!(
                (top, bottom),
                electrical,
                "отвергнутое окно сохраняет электрический экран"
            );
            continue;
        };
        // The position takes the top line, the in-phase ratio it came from
        // moves below it.
        assert!(
            electrical.0.starts_with("MI?") && electrical.0.ends_with('r'),
            "{electrical:?}"
        );
        assert_eq!(bottom, electrical.0);
        match frame.position(&scale) {
            Ok(x) => assert_eq!(top.as_str(), format!("X?{:>+8.2}um", x.0)),
            Err(PositionUnavailable::OutsideCalibration) => assert_eq!(top.as_str(), "OUT OF RANGE"),
            Err(other) => unreachable!("Midpoint под midpoint-ratio: {other:?}"),
        }
        located.push((*block, field));
    }
    assert_eq!(located, replay);

    // Every settled endpoint window reads, the plateau past the end does
    // not, and the interior check lands near its coordinate.
    let settled = |plateau: u32| {
        located
            .iter()
            .filter(move |(block, _)| settled_plateau(*block) == Some(plateau))
    };
    let ends: Vec<_> = settled(0).chain(settled(8)).collect();
    assert!(ends.len() >= 2 * 5, "{ends:?}");
    assert!(
        ends.iter().all(|(_, p)| p.starts_with("position_um=")),
        "{ends:?}"
    );
    let beyond: Vec<_> = settled(10).collect();
    assert!(!beyond.is_empty());
    assert!(
        beyond
            .iter()
            .all(|(_, p)| p == "position_unavailable=OutsideCalibration"),
        "{beyond:?}"
    );
    let check: Vec<f64> = settled(9)
        .map(|(_, p)| p.strip_prefix("position_um=").unwrap().parse().unwrap())
        .collect();
    assert!(check.len() >= 5, "{check:?}");
    let worst = check.iter().map(|x| (x + 13.5).abs()).fold(0., f64::max);
    let null: Vec<f64> = settled(4)
        .map(|(_, p)| p.strip_prefix("position_um=").unwrap().parse().unwrap())
        .collect();
    eprintln!(
        "midpoint: {} frames, null plateau {null:?}, check plateau at −13.5 µm off by {worst:.3} µm",
        located.len()
    );
    assert!(worst < 0.1, "{worst}");
    assert!(null.len() >= 5 && null.iter().all(|x| x.abs() < 0.1), "{null:?}");

    // `LL` to Separate on the +40 µm plateau. Both inputs are strong, so the
    // Separate windows read, but a midpoint-ratio scale has no position for
    // them: the line says OtherAxis and the screen stays electrical. The
    // switch quarantines two blocks before 64 fresh ones.
    let start = board.number;
    let mut separate = Vec::new();
    for _ in 0..400 {
        let block = board.number + 1;
        let Some(frame) = board.acquire(40. + jitter(block), ReadoutMode::Separate) else {
            continue;
        };
        assert_eq!(frame.mode, ReadoutMode::Separate);
        assert!(frame.reading.is_ok(), "{:?}", frame.reading);
        assert_eq!(frame.position(&scale), Err(PositionUnavailable::OtherAxis));
        assert_eq!(line_position(&frame, &scale), "position_unavailable=OtherAxis");
        assert_eq!(
            format_screen(&frame, ScreenMode::Position, Some(&scale)),
            format_frame(&frame, ScreenMode::Position)
        );
        separate.push(board.number - start);
    }
    assert_eq!(separate[0], 66, "{separate:?}");
    assert!(separate.len() >= 5, "{separate:?}");

    // `LL` back to Midpoint on the −40 µm plateau: the first window after
    // the quarantine reads the endpoint again.
    let start = board.number;
    let (offset, frame) = (0..400)
        .find_map(|_| {
            let block = board.number + 1;
            board
                .acquire(-40. + jitter(block), ReadoutMode::Midpoint)
                .map(|frame| (board.number - start, frame))
        })
        .unwrap();
    assert_eq!(offset, 66);
    let x = frame.position(&scale).unwrap();
    assert!((x.0 + 40.).abs() < 0.1, "{x:?}");
}

#[test]
fn midpoint_scale_applies_only_to_its_normalization() {
    let scale = generated::mechanical_calibration().unwrap();
    assert_eq!(scale.axis(), Axis::MidpointRatio);
    // The startup check of the board in src/main.rs.
    assert!(scale.applies_to(Some(MidpointNormalization::ReferencePeakRatio)));
    assert!(!scale.applies_to(Some(MidpointNormalization::InputPeakVolts)));
    assert!(!scale.applies_to(None));
    let [low, high] = scale.endpoints();
    let peak_volts = MechanicalScale::new(
        Axis::MidpointPeakVolts,
        *scale.curve(),
        scale.domain(),
        low,
        high,
        scale.end_tolerance(),
    )
    .unwrap();
    assert!(!peak_volts.applies_to(Some(MidpointNormalization::ReferencePeakRatio)));
    assert!(!peak_volts.applies_to(None));
    assert!(peak_volts.applies_to(Some(MidpointNormalization::InputPeakVolts)));

    // A board with a peak-voltage profile publishes Midpoint frames of the
    // other axis: the ratio scale has no position for them.
    let mut board = Board::new(MidpointNormalization::InputPeakVolts);
    let frames: Vec<_> = (0..400)
        .filter_map(|_| {
            let block = board.number + 1;
            board.acquire(20. + jitter(block), ReadoutMode::Midpoint)
        })
        .collect();
    assert!(frames.len() >= 5, "{}", frames.len());
    for frame in &frames {
        assert!(frame.reading.is_ok(), "{:?}", frame.reading);
        assert_eq!(frame.position(&scale), Err(PositionUnavailable::OtherAxis));
        assert_eq!(line_position(frame, &scale), "position_unavailable=OtherAxis");
    }
}
