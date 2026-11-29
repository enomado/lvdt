//! Rehearsal of the bench path of docs/MECHANICAL.md without a board.
//!
//! A board model runs `Firmware` with AGC on synthetic ADC periods and
//! streams them through the firmware's USB CDC `Writer`. The stream goes
//! through a pseudo-terminal into `adc-capture`; the recording then passes
//! `mechanical-points --find-plateaus`, `mechanical-points` with the filled
//! plateau file, and `mechanical-calibration --rust`. The generated scale is
//! committed as `tests/data/mechanical_rehearsal.rs` and applied to the
//! board's live frames.

use std::collections::BTreeMap;
use std::fs;
use std::io::Write;
use std::ops::Range;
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
    ReadoutFrame,
    ReadoutMode,
    SMOOTHING_BLOCKS,
};
use lvdt::lut::LUT_LEN;
use lvdt::measurement::{
    DiagnosticEvidence,
    ExcitationEvidence,
    SensorIntegrity,
};
use lvdt::mechanical_scale::MechanicalScale;
use lvdt::pga::PgaGain;
use lvdt::sampling::{
    AdcSampleBuffer,
    DmaEvent,
    DmaLoss,
};
use lvdt::usb_cdc::stream::{
    self,
    AdcQueue,
    InPacket,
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

use board::BoardPga;

mod generated {
    use lvdt::mechanical_scale;
    include!("data/mechanical_rehearsal.rs");
}

/// Separate ratio of the core at x µm: a saturating characteristic that a
/// line cannot follow, as in `tests/adc_replay.rs`.
fn ratio(x: f64) -> f64 {
    0.004 * x - 4e-7 * x * x * x
}

const PLATEAU_BLOCKS: u32 = 320;
const BACKLASH_UM: f64 = 1.5;
const UP: [i32; 7] = [-30, -20, -10, 0, 10, 20, 30];
const DOWN: [i32; 5] = [20, 10, 0, -10, -20];
/// Per cycle: the core's offset from the indicated coordinate and the
/// secondary amplitude at unit gain, in ADC counts. At ×4 the first cycle
/// sits mid-range; the second is weak and AGC steps up to ×8; there the
/// third clips and AGC steps back down.
const CYCLES: [(f64, f64); 3] = [(-0.1, 250.), (0., 100.), (0.1, 250.)];

struct Plateau {
    x:        i32,
    approach: &'static str,
    cycle:    usize,
    blocks:   [u32; 2],
    role:     &'static str,
}

/// One DMA period of the core at `x` µm, see `board::period`.
fn period(
    x: f64,
    amplitude: f64,
    before: (PgaGain, PgaGain),
    after: (PgaGain, PgaGain),
    switch: usize,
) -> AdcSampleBuffer {
    let r = ratio(x);
    board::period(amplitude, [1. - r, 1. + r], before, after, switch)
}

fn drain(writer: &mut Writer<'_>, wire: &mut Vec<u8>) {
    loop {
        let before = wire.len();
        writer.advance(InPacket::Idle, |packet| {
            wire.extend_from_slice(packet);
            true
        });
        if wire.len() == before {
            break;
        }
    }
}

struct Board {
    /// COBS stream as the host reads it from the CDC port.
    wire:      Vec<u8>,
    /// The `A` payloads in order, which `adc-capture` stores.
    recording: Vec<u8>,
    plateaus:  Vec<Plateau>,
    /// Published frames by the number of their last block.
    frames:    Vec<(u32, ReadoutFrame)>,
    /// Blocks acquired across a PGA change or in its quarantine.
    mixed:     Vec<u32>,
    gains:     Vec<(u32, PgaGain)>,
    /// Blocks the full ADC queue dropped instead of sending.
    dropped:   Vec<u32>,
}

/// A block that reaches the host other than the firmware used it.
#[derive(Clone, Copy, PartialEq)]
enum Damage {
    Intact,
    /// One byte of a sample flipped.
    Sample(u32),
    /// Channel A's PGA in the header replaced by ×16, the mixed mark kept.
    GainA(u32),
    /// The DMA overran: the period never reached the firmware.
    DmaLoss(u32),
}

/// The loop of `adc_dma` in src/main.rs on a model of the bench: the core
/// stands on plateaus up the travel and back down, three times. The board
/// converts frames with `mechanical`. While the block number is in `stall`
/// the host reads nothing, so the ADC queue fills and drops blocks. The
/// `damage` happens after the firmware used the intact block.
fn run_board(mechanical: Option<MechanicalScale>, stall: Range<u32>, damage: Damage) -> Board {
    let link = StreamLink::new();
    let (mut adc, mut samples) = (AdcQueue::new(), SampleQueue::new());
    let (mut capture, mut writer) = stream::split(&link, &mut adc, &mut samples, mechanical);
    link.set_open(true);
    let mut firmware = Firmware::new(SMOOTHING_BLOCKS, None);
    let mut pga = BoardPga(PgaGain::X4, PgaGain::X4);
    let evidence = DiagnosticEvidence {
        excitation: ExcitationEvidence::Unverified,
        sensor:     SensorIntegrity::Unverified,
    };
    let mut board = Board {
        wire:      Vec::new(),
        recording: Vec::new(),
        plateaus:  Vec::new(),
        frames:    Vec::new(),
        mixed:     Vec::new(),
        gains:     Vec::new(),
        dropped:   Vec::new(),
    };
    let mut in_flight = None;
    let mut number = 0;
    for (cycle, &(offset, amplitude)) in CYCLES.iter().enumerate() {
        let pass = UP
            .iter()
            .map(|&x| (x, "up", f64::from(x)))
            .chain(DOWN.iter().map(|&x| (x, "down", f64::from(x) + BACKLASH_UM)));
        for (x, approach, actual) in pass {
            board.plateaus.push(Plateau {
                x,
                approach,
                cycle: cycle + 1,
                blocks: [number + 1, number + PLATEAU_BLOCKS],
                role: if approach == "up" { "fit" } else { "check" },
            });
            for _ in 0..PLATEAU_BLOCKS {
                number += 1;
                if damage == Damage::DmaLoss(number) {
                    // The firmware drops its window, the capture reserves
                    // the number and counts the loss for `S`.
                    let loss = DmaEvent::Lost(DmaLoss::Overrun);
                    let outcome = firmware.push_dma(loss, &mut pga, ReadoutMode::Separate, evidence);
                    assert!(matches!(outcome, DmaEvent::Lost(_)));
                    assert!(capture.record_dma(loss, (pga.0, pga.1)));
                    if !stall.contains(&number) {
                        drain(&mut writer, &mut board.wire);
                    }
                    continue;
                }
                let acquired = (pga.0, pga.1);
                // The CSR writes land a quarter into the next period.
                let (before, switch) = in_flight.take().unwrap_or((acquired, 0));
                let block = period(actual + offset, amplitude, before, acquired, switch);
                let event = DmaEvent::Ready(&block);
                let outcome = firmware.push_dma(event, &mut pga, ReadoutMode::Separate, evidence);
                let mut block = block;
                let mut header = acquired;
                match damage {
                    // Bit 11 of the first channel's sample: a 2048-count step.
                    Damage::Sample(damaged) if damaged == number => block[LUT_LEN / 3] ^= 0x0800,
                    Damage::GainA(damaged) if damaged == number => header.0 = PgaGain::X16,
                    _ => {}
                }
                if capture.record_dma(DmaEvent::Ready(&block), header) {
                    let mixed = board.mixed.contains(&number);
                    board.recording.extend(number.to_le_bytes());
                    board.recording.extend([
                        header.0.as_num() | if mixed { MIXED_GAIN_FLAG } else { 0 },
                        header.1.as_num(),
                    ]);
                    for word in block {
                        board.recording.extend(word.to_le_bytes());
                    }
                } else {
                    board.dropped.push(number);
                }
                if let DmaEvent::Ready(frame) = outcome {
                    if acquired != (pga.0, pga.1) {
                        capture.gain_changed();
                        in_flight = Some((acquired, LUT_LEN / 4));
                        board.mixed.extend([number + 1, number + 2]);
                        board.gains.push((number, pga.0));
                    }
                    assert!(capture.record_frame(&frame));
                    board.frames.push((number, frame));
                }
                if !stall.contains(&number) {
                    drain(&mut writer, &mut board.wire);
                }
            }
        }
    }
    board
}

struct TempDirectory(PathBuf);

impl Drop for TempDirectory {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn lvdt(args: &[&str], paths: &[&Path]) -> Output {
    let output = Command::new(env!("CARGO_BIN_EXE_lvdt"))
        .args(args)
        .args(paths)
        .output()
        .unwrap();
    assert!(output.status.success(), "{args:?}: {output:?}");
    output
}

fn text(bytes: Vec<u8>) -> String {
    String::from_utf8(bytes).unwrap()
}

fn field<'a>(line: &'a str, key: &str) -> Option<&'a str> {
    line.split_whitespace().find_map(|field| field.strip_prefix(key))
}

#[test]
fn bench_path_from_board_stream_to_generated_scale() {
    let board = run_board(None, 0..0, Damage::Intact);
    assert!(board.dropped.is_empty());
    let gains: Vec<_> = board.gains.iter().map(|(_, gain)| gain.as_num()).collect();
    assert_eq!(gains, [8, 4], "AGC: {:?}", board.gains);
    let directory = std::env::temp_dir().join(format!("lvdt-rehearsal-{}", std::process::id()));
    fs::create_dir(&directory).unwrap();
    let temp = TempDirectory(directory);
    let path = |name: &str| temp.0.join(name);

    // 1. adc-capture reads the stream from the port and stores the blocks.
    let (mut master, slave) = TTYPort::pair().unwrap();
    master.set_timeout(Duration::from_secs(3)).unwrap();
    let blocks = (board.recording.len() / (6 + 4 * LUT_LEN)).to_string();
    let child = Command::new(env!("CARGO_BIN_EXE_lvdt"))
        .args([
            "adc-capture",
            "separate",
            "--port",
            &slave.name().unwrap(),
            "--blocks",
            &blocks,
        ])
        .arg(path("capture.adc"))
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    for chunk in board.wire.chunks(4096) {
        master.write_all(chunk).unwrap();
    }
    let captured = child.wait_with_output().unwrap();
    assert!(captured.status.success(), "{captured:?}");
    assert!(fs::read(path("capture.adc")).unwrap() == board.recording);
    let usb = text(captured.stderr);
    assert!(
        usb.starts_with(&format!("usb adc_blocks={blocks} malformed_records=0 ")),
        "{usb}"
    );

    // 2. Draft plateau file. No draft plateau holds a block acquired across
    // a PGA change, and each lies within one plateau of the bench.
    let draft = lvdt(
        &[
            "mechanical-points",
            "separate",
            "--find-plateaus",
            "--max-spread",
            "0.0002",
            "--block-gains",
        ],
        &[&path("capture.adc")],
    );
    let draft = text(draft.stdout);
    let mut filled: BTreeMap<usize, [u32; 2]> = BTreeMap::new();
    for line in draft.lines().skip(1).filter(|l| !l.starts_with('#')) {
        let fields: Vec<_> = line.split_whitespace().collect();
        let piece: [u32; 2] = [fields[2].parse().unwrap(), fields[3].parse().unwrap()];
        assert!(
            !board
                .mixed
                .iter()
                .any(|block| (piece[0]..=piece[1]).contains(block)),
            "{line}: {:?}",
            board.mixed
        );
        let index = board
            .plateaus
            .iter()
            .position(|p| p.blocks[0] <= piece[0] && piece[1] <= p.blocks[1])
            .unwrap_or_else(|| panic!("{line}: вне площадок"));
        // The operator keeps the longest piece of a plateau that a PGA
        // change split.
        let longest = filled.entry(index).or_insert(piece);
        if piece[1] - piece[0] > longest[1] - longest[0] {
            *longest = piece;
        }
    }
    assert_eq!(filled.len(), board.plateaus.len(), "{draft}");
    // Both PGA changes fall on plateaus, so the draft had to cut them out.
    let on_plateaus = board
        .gains
        .iter()
        .filter(|(block, _)| {
            board
                .plateaus
                .iter()
                .any(|p| p.blocks[0] <= *block && *block < p.blocks[1])
        })
        .count();
    assert_eq!(on_plateaus, board.gains.len(), "{:?}", board.gains);

    // 3. The filled plateau file yields the table and passes the checks.
    let mut plan = String::from("lvdt-plateaus-v1 degree=5\n");
    for (&index, [first, last]) in &filled {
        let p = &board.plateaus[index];
        plan.push_str(&format!(
            "{} {} {first} {last} {} {}\n",
            p.x, p.approach, p.role, p.cycle
        ));
    }
    fs::write(path("plateaus.txt"), &plan).unwrap();
    let points = Command::new(env!("CARGO_BIN_EXE_lvdt"))
        .args(["mechanical-points", "separate", "--plateaus"])
        .arg(path("plateaus.txt"))
        .args([
            "--max-spread",
            "0.0002",
            "--max-check-error",
            "2",
            "--block-gains",
        ])
        .arg(path("capture.adc"))
        .arg(path("travel.txt"))
        .output()
        .unwrap();
    assert!(points.status.success(), "{points:?}");
    let report = text(points.stdout);
    let table = fs::read_to_string(path("travel.txt")).unwrap();
    eprintln!("{plan}{table}{report}");

    // The table points are the cycle means of settled windows that
    // `adc-replay --block-gains` prints for the same recording.
    let replay = text(
        lvdt(
            &["adc-replay", "separate", "--block-gains"],
            &[&path("capture.adc")],
        )
        .stdout,
    );
    let windows: Vec<(u32, f64)> = replay
        .lines()
        .filter_map(|line| {
            let ratio = field(line, "ratio=")?;
            Some((
                field(line, "block=").unwrap().parse().unwrap(),
                ratio.parse().unwrap(),
            ))
        })
        .collect();
    let mut cycle_means: BTreeMap<i32, Vec<f64>> = BTreeMap::new();
    for (&index, [first, last]) in &filled {
        let p = &board.plateaus[index];
        if p.role != "fit" {
            continue;
        }
        let settled: Vec<f64> = windows
            .iter()
            .filter(|(block, _)| first + SMOOTHING_BLOCKS - 1 <= *block && block <= last)
            .map(|(_, ratio)| *ratio)
            .collect();
        assert!(settled.len() >= 2, "{} {}: {settled:?}", p.x, p.cycle);
        cycle_means
            .entry(p.x)
            .or_default()
            .push(settled.iter().sum::<f64>() / settled.len() as f64);
    }
    let expected: Vec<String> = cycle_means
        .iter()
        .map(|(x, means)| format!("{x} {:.6}", means.iter().sum::<f64>() / means.len() as f64))
        .collect();
    let rows: Vec<String> = table
        .lines()
        .skip(1)
        .map(|line| {
            line.split('#')
                .next()
                .unwrap()
                .split_whitespace()
                .collect::<Vec<_>>()
                .join(" ")
        })
        .filter(|row| !row.is_empty())
        .collect();
    assert_eq!(rows, expected, "{table}");

    // 4. The generated firmware scale is the committed one.
    let rust = text(lvdt(&["mechanical-calibration", "--rust"], &[&path("travel.txt")]).stdout);
    assert!(
        rust == include_str!("data/mechanical_rehearsal.rs"),
        "tests/data/mechanical_rehearsal.rs отстал от генератора, новый текст:\n{rust}"
    );

    // 5. On the board this scale reads the live frames as the host reads
    // the recording with the table.
    let scale = generated::mechanical_calibration().unwrap();
    fs::write(path("stream.cobs"), &board.wire).unwrap();
    let host = Command::new(env!("CARGO_BIN_EXE_lvdt"))
        .args(["adc-capture", "separate", "--mechanical"])
        .arg(path("travel.txt"))
        .arg("--file")
        .arg(path("stream.cobs"))
        .arg(path("again.adc"))
        .output()
        .unwrap();
    assert!(host.status.success(), "{host:?}");
    // The board ran without a scale: its lines carry no position, and their
    // A/B fields match the host's recomputation of every window.
    let check = text(host.stderr.clone());
    assert!(
        check.contains(&format!(
            "board_lines matched={0} mismatched=0 unmatched=0 positions=0 other_axis=0 without_position={0}\n",
            board.frames.len()
        )),
        "{check}"
    );
    // The host's AGC on the same windows predicts both of the board's PGA
    // steps and every hold, the first window included: it holds either way.
    assert!(
        check.contains(&format!(
            "board_agc matched={} steps=2 mismatched=0 unmatched=0 unresolved=0\n",
            board.frames.len()
        )),
        "{check}"
    );
    let host: Vec<(u32, String)> = text(host.stdout)
        .lines()
        .filter_map(|line| {
            let position = line
                .split_whitespace()
                .find(|f| f.starts_with("position_um=") || f.starts_with("position_unavailable="))?;
            Some((
                field(line, "block=").unwrap().parse().unwrap(),
                position.to_owned(),
            ))
        })
        .collect();
    let live: Vec<(u32, String)> = board
        .frames
        .iter()
        .filter(|(_, frame)| frame.reading.is_ok())
        .map(|(number, frame)| {
            let mut line = heapless::String::<{ stream::LINE_BYTES }>::new();
            format_sample(
                frame.window.sample,
                BlockNumber(*number),
                Some(frame.position(&scale)),
                &mut line,
            )
            .unwrap();
            (*number, line.trim_end().rsplit(' ').next().unwrap().to_owned())
        })
        .collect();
    assert_eq!(live, host);
    // Every settled window reads where the core stood, including the cycle
    // offset and, on the down pass, the backlash.
    let mut worst = [0f64; 2];
    for (&index, [first, last]) in &filled {
        let p = &board.plateaus[index];
        let backlash = if p.approach == "up" { 0. } else { BACKLASH_UM };
        let actual = f64::from(p.x) + backlash + CYCLES[p.cycle - 1].0;
        for (_, position) in live
            .iter()
            .filter(|(block, _)| first + SMOOTHING_BLOCKS - 1 <= *block && block <= last)
        {
            let x: f64 = position.strip_prefix("position_um=").unwrap().parse().unwrap();
            let pass = usize::from(p.approach == "down");
            worst[pass] = worst[pass].max((x - actual).abs());
        }
    }
    eprintln!(
        "{} frames, {} plateaus, PGA {:?}; worst reading error up {:.3} µm, down {:.3} µm",
        live.len(),
        filled.len(),
        board.gains,
        worst[0],
        worst[1]
    );
    assert!(worst[0] < 0.2 && worst[1] < 0.2, "{worst:?}");

    // 6. The board flashed with this scale runs the bench again, and the
    // host stalls for 200 blocks inside the third plateau of the second
    // cycle. The capture with the same table recomputes the window of
    // every line `M` and finds the board's position in each window that
    // reached it whole.
    let stall = 4 * PLATEAU_BLOCKS + 3 * PLATEAU_BLOCKS + 100..4 * PLATEAU_BLOCKS + 3 * PLATEAU_BLOCKS + 300;
    let calibrated = run_board(Some(scale), stall.clone(), Damage::Intact);
    assert!(!calibrated.dropped.is_empty());
    assert!(
        calibrated
            .dropped
            .iter()
            .all(|block| (stall.start..=stall.end).contains(block)),
        "{:?}",
        calibrated.dropped
    );
    let whole = |block: u32| {
        !calibrated
            .dropped
            .iter()
            .any(|lost| (block + 1 - SMOOTHING_BLOCKS..=block).contains(lost))
    };
    let expected_matched = calibrated
        .frames
        .iter()
        .filter(|(block, _)| whole(*block))
        .count();
    let expected_unmatched = calibrated.frames.len() - expected_matched;
    assert!(expected_unmatched >= 3, "{expected_unmatched}");
    // Capture of a board stream through a pseudo-terminal, with the host
    // table or without one.
    let capture = |board: &Board, table: Option<&Path>, name: &str| {
        let (mut master, slave) = TTYPort::pair().unwrap();
        master.set_timeout(Duration::from_secs(3)).unwrap();
        let blocks = (board.recording.len() / (6 + 4 * LUT_LEN)).to_string();
        let mut command = Command::new(env!("CARGO_BIN_EXE_lvdt"));
        command.args(["adc-capture", "separate"]);
        if let Some(table) = table {
            command.arg("--mechanical").arg(table);
        }
        let child = command
            .args(["--port", &slave.name().unwrap(), "--blocks", &blocks])
            .arg(path(name))
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .unwrap();
        for chunk in board.wire.chunks(4096) {
            master.write_all(chunk).unwrap();
        }
        child.wait_with_output().unwrap()
    };
    let same = capture(&calibrated, Some(&path("travel.txt")), "calibrated.adc");
    assert!(same.status.success(), "{same:?}");
    assert!(fs::read(path("calibrated.adc")).unwrap() == calibrated.recording);
    let check = text(same.stderr);
    assert!(
        check.contains(&format!(
            "board_lines matched={expected_matched} mismatched=0 unmatched={expected_unmatched} \
             positions={expected_matched} other_axis=0 without_position=0\n"
        )),
        "{check}"
    );
    // Every block the stall hid is one the USB queue dropped; the DMA lost
    // none.
    assert!(
        check.starts_with(&format!(
            "usb adc_blocks={} malformed_records=0 truncated_record=false missing_blocks={1} \
             dropped_adc_first=0 dropped_adc_last={1} dropped_adc_delta={1} \
             dma_lost_first=0 dma_lost_last=0 dma_lost_delta=0\n",
            calibrated.recording.len() / (6 + 4 * LUT_LEN),
            calibrated.dropped.len(),
        )),
        "{check}"
    );
    // The stall hides the records after some windows; the rest compare.
    let agc = check.lines().find(|line| line.starts_with("board_agc ")).unwrap();
    assert!(
        agc.contains(" steps=2 mismatched=0 ") && !agc.contains(" unmatched=0 "),
        "{check}"
    );
    eprintln!("{check}");
    // Without the table the same lines compare by their A/B fields.
    let electrical = capture(&calibrated, None, "electrical.adc");
    assert!(electrical.status.success(), "{electrical:?}");
    let check = text(electrical.stderr);
    assert!(
        check.contains(&format!(
            "board_lines matched={expected_matched} mismatched=0 unmatched={expected_unmatched} \
             positions=0 other_axis=0 without_position=0\n"
        )),
        "{check}"
    );
    // The replay restarts its windows after the gap, so it reports other
    // windows than the board around the stall; the check compares the
    // board's own windows.
    assert!(text(same.stdout).contains("unavailable reason=Gap "));

    // A host table of another degree reads the same windows differently:
    // the capture names the lines and fails after the replay.
    let line_plan = plan.replacen("degree=5", "degree=1", 1);
    fs::write(path("plateaus-line.txt"), &line_plan).unwrap();
    let line = Command::new(env!("CARGO_BIN_EXE_lvdt"))
        .args(["mechanical-points", "separate", "--plateaus"])
        .arg(path("plateaus-line.txt"))
        .args(["--max-spread", "0.0002", "--block-gains"])
        .arg(path("capture.adc"))
        .arg(path("line.txt"))
        .output()
        .unwrap();
    assert!(line.status.success(), "{line:?}");
    let other = capture(&calibrated, Some(&path("line.txt")), "other.adc");
    assert!(!other.status.success(), "{other:?}");
    assert!(!other.stdout.is_empty(), "кадры replay выводятся до ошибки");
    let check = text(other.stderr);
    let summary = check
        .lines()
        .find(|line| line.starts_with("board_lines "))
        .unwrap();
    let mismatched: usize = field(summary, "mismatched=").unwrap().parse().unwrap();
    let matched: usize = field(summary, "matched=").unwrap().parse().unwrap();
    assert!(mismatched > expected_matched / 2, "{check}");
    assert_eq!(matched + mismatched, expected_matched, "{check}");
    assert!(check.contains("\nline_mismatch board=\""), "{check}");
    eprintln!("{check}");
    assert!(
        check.contains(&format!(
            "строки M платы расходятся с пересчётом хоста в {mismatched} из {expected_matched} сопоставленных"
        )),
        "{check}"
    );

    // 7. One byte of block 100 is flipped on the way to the host, after the
    // firmware averaged the intact block into the window ending at 130.
    // Only that line differs, in its A/B fields, even without a table.
    let corrupted = run_board(Some(scale), 0..0, Damage::Sample(100));
    assert!(corrupted.dropped.is_empty());
    let damaged = capture(&corrupted, None, "corrupted.adc");
    assert!(!damaged.status.success(), "{damaged:?}");
    let check = text(damaged.stderr);
    assert!(
        check.contains(&format!(
            "board_lines matched={} mismatched=1 unmatched=0 positions=0 other_axis=0 without_position=0\n",
            corrupted.frames.len() - 1
        )),
        "{check}"
    );
    assert!(check.contains("\nline_mismatch board=\"130 "), "{check}");
    // The AGC decision after that window does not compare: the host does
    // not hold the board's window.
    assert!(
        check.contains(&format!(
            "board_agc matched={} steps=2 mismatched=0 unmatched=1 unresolved=0\n",
            corrupted.frames.len() - 1
        )),
        "{check}"
    );
    eprintln!("{check}");

    // 8. The header of the first record after the first PGA step names
    // ×16 for channel A instead of the ×8 the AGC wrote. The lines all
    // match; the decision after that window does not.
    let (step, _) = board.gains[0];
    let relabelled = run_board(Some(scale), 0..0, Damage::GainA(step + 1));
    let wrong = capture(&relabelled, None, "relabelled.adc");
    assert!(!wrong.status.success(), "{wrong:?}");
    let check = text(wrong.stderr);
    assert!(
        check.contains(&format!(
            "board_lines matched={0} mismatched=0 unmatched=0 positions=0 other_axis=0 without_position=0\n\
             board_agc matched={1} steps=1 mismatched=1 unmatched=0 unresolved=0\n\
             agc_mismatch block={step} window=4/4 predicted=8/8m,8/8m,8/8 recorded=16/8m,8/8m,8/8\n",
            relabelled.frames.len(),
            relabelled.frames.len() - 1,
        )),
        "{check}"
    );
    assert!(
        check.contains("решения AGC платы расходятся с пересчётом хоста после 1 из "),
        "{check}"
    );
    eprintln!("{check}");

    // 9. The DMA overruns once inside the first cycle while the host reads
    // everything: the one missing number is the board's DMA loss, not the
    // USB queue's. The board restarts its window, and its lines and AGC
    // decisions around the loss still match.
    let lossy = run_board(Some(scale), 0..0, Damage::DmaLoss(2000));
    let lost = capture(&lossy, None, "lossy.adc");
    assert!(lost.status.success(), "{lost:?}");
    let check = text(lost.stderr);
    assert!(
        check.starts_with(&format!(
            "usb adc_blocks={} malformed_records=0 truncated_record=false missing_blocks=1 \
             dropped_adc_first=0 dropped_adc_last=0 dropped_adc_delta=0 \
             dma_lost_first=0 dma_lost_last=1 dma_lost_delta=1\n\
             board_lines matched={1} mismatched=0 unmatched=0 positions=0 other_axis=0 without_position=0\n\
             board_agc matched={1} steps=2 mismatched=0 unmatched=0 unresolved=0\n",
            lossy.recording.len() / (6 + 4 * LUT_LEN),
            lossy.frames.len(),
        )),
        "{check}"
    );
    assert!(text(lost.stdout).contains("unavailable reason=Gap first_missing=2000 missing=1\n"));
    eprintln!("{check}");
}
