//! Запись сырых блоков из потока USB CDC.

use std::collections::VecDeque;
use std::error::Error;
use std::ffi::OsString;
use std::fs::File;
use std::io::{
    self,
    BufReader,
    BufWriter,
    Read,
    Seek,
    Write,
};
use std::num::NonZeroUsize;
use std::path::Path;
use std::time::Duration;

use lvdt::agc::Agc;
use lvdt::firmware::{
    Firmware,
    ReadoutFrame,
    SMOOTHING_BLOCKS,
};
use lvdt::pga::PgaGain;
use lvdt::usb_cdc::stream::{
    ADC_RECORD_BYTES,
    LINE_BYTES,
    WIRE_BYTES,
};
use lvdt::usb_cdc::{
    BlockNumber,
    format_sample,
};

use crate::adc_replay::{
    EVIDENCE,
    RecordedBlock,
    RecordingGains,
    ReplayMode,
    for_each_block,
    replay,
};
use crate::mechanical::Calibration;

pub const USAGE: &str = "Использование: lvdt adc-capture <separate|midpoint|midpoint-synthetic> [калибровка] [--mechanical <файл-точек>] \
                         <--port <порт> --blocks <число>|--file <файл|->> <новая-запись.adc>\n\
                         Калибровка задаётся как в adc-replay. Дефис вместо файла читает stdin. \
                         Формат потока описан в docs/ADC_REPLAY.md.";

const PORT_TIMEOUT: Duration = Duration::from_secs(3);

pub fn run(args: &[OsString], out: &mut impl Write) -> Result<(), Box<dyn Error>> {
    if args == ["--help"] {
        writeln!(out, "{USAGE}")?;
        return Ok(());
    }
    let (mode, args) = ReplayMode::parse(args, USAGE)?;
    let (input, source, limit, path): (Box<dyn Read>, _, _, _) = match args {
        [option, source, path] if option == "--file" => {
            let reader: Box<dyn Read> = if source == "-" {
                Box::new(io::stdin().lock())
            } else {
                let file = File::open(source)
                    .map_err(|error| format!("{}: {error}", Path::new(source).display()))?;
                Box::new(file)
            };
            (reader, source, None, path)
        }
        [option, source, blocks, count, path] if option == "--port" && blocks == "--blocks" => {
            let count = count
                .to_str()
                .and_then(|count| count.parse::<NonZeroUsize>().ok())
                .ok_or("--blocks требует положительного целого числа")?;
            let port_name = source.to_str().ok_or("имя порта должно быть в UTF-8")?;
            let port = serialport::new(port_name, 115_200)
                .dtr_on_open(true)
                .timeout(PORT_TIMEOUT)
                .open()
                .map_err(|error| format!("{port_name}: {error}"))?;
            (port, source, Some(count), path)
        }
        _ => return Err(USAGE.into()),
    };

    let path = Path::new(path);
    let file_error = |error| format!("{}: {error}", path.display());
    let mut file = File::options()
        .read(true)
        .write(true)
        .create_new(true)
        .open(path)
        .map_err(file_error)?;
    let (report, read_result) = record_stream(input, BufWriter::new(&mut file), limit).map_err(file_error)?;
    report.write(io::stderr().lock())?;
    // A damaged recording skips the check; the replay below reports it.
    file.rewind().map_err(file_error)?;
    let firmware = mode.window_firmware();
    let mut checker = LineChecker::new(&report.lines, &firmware, mode.mechanical());
    let check = for_each_block(BufReader::new(&mut file), &RecordingGains::PerBlock, |block| {
        checker.push(block)
    })
    .ok()
    .map(|()| checker.finish());
    file.rewind().map_err(file_error)?;
    replay(BufReader::new(file), &mut *out, mode, RecordingGains::PerBlock)?;
    out.flush()?;
    if let Some(check) = &check {
        check.write(io::stderr().lock())?;
    }
    read_result.map_err(|error| format!("{}: {error}", Path::new(source).display()))?;
    if let Some(limit) = limit.filter(|limit| report.blocks < limit.get()) {
        return Err(format!(
            "{}: конец потока после {} из {limit} блоков",
            Path::new(source).display(),
            report.blocks
        )
        .into());
    }
    let Some(check) = check else {
        return Ok(());
    };
    if check.mismatched > 0 {
        return Err(format!(
            "строки M платы расходятся с пересчётом хоста в {} из {} сопоставленных",
            check.mismatched,
            check.matched + check.mismatched
        )
        .into());
    }
    if check.agc.mismatched > 0 {
        return Err(format!(
            "решения AGC платы расходятся с пересчётом хоста после {} из {} сопоставленных окон",
            check.agc.mismatched,
            check.agc.matched + check.agc.mismatched
        )
        .into());
    }
    Ok(())
}

/// A measurement line `M` of the board.
struct BoardLine {
    /// The line without `\r\n`; empty when it is not UTF-8.
    text:     String,
    /// `seq`, the firmware's number of the window's last block.
    sequence: Option<u32>,
    /// `block=` of the line; streams written before the field lack it.
    block:    Option<BlockNumber>,
    /// Position field; a board without a mechanical calibration has none.
    position: Option<String>,
}

impl BoardLine {
    fn parse(line: &[u8]) -> Self {
        let text = std::str::from_utf8(line).unwrap_or("").trim_end().to_owned();
        let mut fields = text.split_whitespace();
        let sequence = fields.next().and_then(|seq| seq.parse().ok());
        let block = fields
            .clone()
            .find_map(|field| field.strip_prefix("block="))
            .and_then(|number| number.parse().ok())
            .map(BlockNumber);
        let position = fields
            .find(|field| field.starts_with("position_um=") || field.starts_with("position_unavailable="))
            .map(str::to_owned);
        Self {
            text,
            sequence,
            block,
            position,
        }
    }

    /// The fields up to `block=N`: the window's A/B amplitudes and phases.
    fn electrical(&self) -> &str {
        self.text
            .split_once(" position_")
            .map_or(&self.text, |(electrical, _)| electrical)
    }
}

/// Mismatching lines printed in full.
const MISMATCH_EXAMPLES: usize = 5;

/// Board lines against the host's recomputation of the same windows.
#[derive(Default)]
struct LineCheck {
    matched:          usize,
    mismatched:       usize,
    /// The window is not wholly in the recording, or the line has no
    /// `seq` or `block=`.
    unmatched:        usize,
    /// Compared lines whose position was compared too: the board line has
    /// one and the host has the table.
    positions:        usize,
    /// Compared lines of a board reading the other mode (`OtherAxis`),
    /// which the host does not replay; their A/B fields still compare.
    other_axis:       usize,
    without_position: usize,
    examples:         Vec<String>,
    agc:              AgcCheck,
}

/// The board's AGC decisions against the host's for the same windows.
///
/// After a window the board's AGC writes the next PGA pair; the capture
/// marks the two quarantined records `N+1`, `N+2` mixed and stores the new
/// pair in their headers, see `stream::Capture::gain_changed`. So the
/// headers of `N+1 ..= N+3` show the decision: the new pair with the mixed
/// mark on the first two, or the window's pair unmarked.
#[derive(Default)]
struct AgcCheck {
    matched:    usize,
    /// Matched windows whose decision changed the pair.
    steps:      usize,
    mismatched: usize,
    /// The window is not compared: its line is not matched or reads the
    /// other mode, or the recording lacks a record of `N+1 ..= N+3`.
    unmatched:  usize,
    /// The AGC lockout of the window is unknown and decides the pair:
    /// no line of the board's previous window, or no records after it.
    unresolved: usize,
    examples:   Vec<String>,
}

/// The line of the board's window before the current one.
struct PreviousWindow {
    block:   BlockNumber,
    /// PGA channels its AGC decision changed, from the recording; None
    /// when the records are missing or the board read the other mode.
    changed: Option<(bool, bool)>,
}

impl PreviousWindow {
    /// AGC state at the start of the window ending at `block`. Windows take
    /// `SMOOTHING_BLOCKS` blocks, so a window ending less than two of them
    /// later has no board window in between, whatever losses restarted it.
    fn state_before(&self, block: BlockNumber) -> Option<Agc> {
        let distance = block.0.checked_sub(self.block.0)?;
        (SMOOTHING_BLOCKS..2 * SMOOTHING_BLOCKS)
            .contains(&distance)
            .then_some(self.changed?)
            .map(Agc::after_window)
    }
}

/// Every AGC state a window can start in: one window of lockout per channel.
const AGC_STATES: [(bool, bool); 4] = [(false, false), (true, false), (false, true), (true, true)];

/// Headers of the records after a window: pair and mixed mark.
type NextHeaders = [((PgaGain, PgaGain), bool); 3];

/// Headers of `block + 1 ..= block + 3`, when all three are recorded.
fn next_headers(blocks: &[RecordedBlock], block: BlockNumber) -> Option<NextHeaders> {
    let end = blocks.binary_search_by_key(&block, |b| b.number).ok()?;
    let next = blocks.get(end + 1..end + 4)?;
    let consecutive = (1..)
        .zip(next)
        .all(|(offset, record)| block.0.checked_add(offset) == Some(record.number.0));
    consecutive.then(|| core::array::from_fn(|k| (next[k].gains, next[k].mixed)))
}

/// Headers the capture writes after a window that acquired at `window`
/// and left the AGC at `next`.
fn expected_headers(window: (PgaGain, PgaGain), next: (PgaGain, PgaGain)) -> NextHeaders {
    let step = next != window;
    [(next, step), (next, step), (next, false)]
}

fn format_headers(headers: &NextHeaders) -> String {
    headers
        .iter()
        .map(|((a, b), mixed)| format!("{}/{}{}", a.as_num(), b.as_num(), if *mixed { "m" } else { "" }))
        .collect::<Vec<_>>()
        .join(",")
}

impl AgcCheck {
    /// Compares the decision after one window that the host recomputed as
    /// the board's line shows it. With an unknown `state` the decision
    /// compares when every possible lockout gives the same pair.
    fn compare(
        &mut self,
        firmware: &Firmware,
        frame: &ReadoutFrame,
        block: BlockNumber,
        state: Option<Agc>,
        recorded: Option<NextHeaders>,
    ) {
        let Some(recorded) = recorded else {
            self.unmatched += 1;
            return;
        };
        let window = (frame.window.gain_a, frame.window.gain_b);
        let mut predictions = match state {
            Some(state) => vec![firmware.next_gains(state, frame)],
            None => {
                AGC_STATES
                    .map(|changed| firmware.next_gains(Agc::after_window(changed), frame))
                    .to_vec()
            }
        };
        predictions.dedup();
        let [next] = predictions[..] else {
            self.unresolved += 1;
            return;
        };
        let expected = expected_headers(window, next);
        if expected == recorded {
            self.matched += 1;
            self.steps += usize::from(next != window);
        } else {
            self.mismatched += 1;
            if self.examples.len() < MISMATCH_EXAMPLES {
                self.examples.push(format!(
                    "agc_mismatch block={} window={}/{} predicted={} recorded={}",
                    block.0,
                    window.0.as_num(),
                    window.1.as_num(),
                    format_headers(&expected),
                    format_headers(&recorded),
                ));
            }
        }
    }

    fn write(&self, mut diagnostics: impl Write) -> io::Result<()> {
        writeln!(
            diagnostics,
            "board_agc matched={} steps={} mismatched={} unmatched={} unresolved={}",
            self.matched, self.steps, self.mismatched, self.unmatched, self.unresolved,
        )?;
        for example in &self.examples {
            writeln!(diagnostics, "{example}")?;
        }
        Ok(())
    }
}

impl LineCheck {
    /// The window of a line with `block=N` is the records `N − 63 ..= N`,
    /// see `usb_cdc::format_sample`. The host recomputes it with the line's
    /// `seq`, formats the line like the board and compares the text: the
    /// A/B fields always, the position when both sides have one.
    ///
    /// The AGC decision after a window compares when the A/B fields match:
    /// then the host holds the board's window. The lockout it starts with
    /// follows from the change after the board's previous window.
    #[cfg(test)]
    fn run(
        lines: &[BoardLine],
        blocks: &[RecordedBlock],
        firmware: &Firmware,
        calibration: Option<&Calibration>,
    ) -> Self {
        let mut checker = LineChecker::new(lines, firmware, calibration);
        for block in blocks {
            checker.push(block.clone());
        }
        checker.finish()
    }

    /// Checks the next line in stream order. `blocks` holds every record
    /// of `N − 63 ..= N + 3` that the recording has; `previous` is the
    /// line before it and becomes this one.
    fn check_line(
        &mut self,
        line: &BoardLine,
        blocks: &[RecordedBlock],
        previous: &mut Option<PreviousWindow>,
        firmware: &Firmware,
        calibration: Option<&Calibration>,
    ) {
        let check = self;
        let state = line
            .block
            .zip(previous.as_ref())
            .and_then(|(block, previous)| previous.state_before(block));
        let other_axis = line.position.as_deref() == Some("position_unavailable=OtherAxis");
        let recorded = line.block.and_then(|block| next_headers(blocks, block));
        if let Some(block) = line.block {
            let changed = blocks
                .binary_search_by_key(&block, |b| b.number)
                .ok()
                .zip(recorded)
                .filter(|_| !other_axis)
                .map(|(end, [.., (next, _)])| {
                    let window = blocks[end].gains;
                    (next.0 != window.0, next.1 != window.1)
                });
            *previous = Some(PreviousWindow { block, changed });
        }
        let Some((sequence, block, window)) = line
            .sequence
            .zip(line.block)
            .and_then(|(sequence, block)| Some((sequence, block, board_window(blocks, block)?)))
        else {
            check.unmatched += 1;
            check.agc.unmatched += 1;
            return;
        };
        let last = window.last().expect("a window holds SMOOTHING_BLOCKS records");
        let frame = firmware.measure_blocks(window.iter().map(|b| &b.words), sequence, last.gains, EVIDENCE);
        let position = match (line.position.as_deref(), calibration) {
            (None, _) => {
                check.without_position += 1;
                None
            }
            (Some("position_unavailable=OtherAxis"), _) => {
                check.other_axis += 1;
                None
            }
            (Some(_), Some(calibration)) => {
                check.positions += 1;
                Some(calibration.position(&frame))
            }
            (Some(_), None) => None,
        };
        let board = if position.is_some() {
            line.text.as_str()
        } else {
            line.electrical()
        };
        let mut host = heapless::String::<LINE_BYTES>::new();
        format_sample(frame.window.sample, block, position, &mut host)
            .expect("measurement line fits LINE_BYTES");
        let host = host.trim_end();
        let electrical = host
            .split_once(" position_")
            .map_or(host, |(electrical, _)| electrical);
        if electrical == line.electrical() && !other_axis {
            check.agc.compare(firmware, &frame, block, state, recorded);
        } else {
            check.agc.unmatched += 1;
        }
        if host == board {
            check.matched += 1;
        } else {
            check.mismatched += 1;
            if check.examples.len() < MISMATCH_EXAMPLES {
                check
                    .examples
                    .push(format!("line_mismatch board=\"{board}\" host=\"{host}\""));
            }
        }
    }

    fn write(&self, mut diagnostics: impl Write) -> io::Result<()> {
        writeln!(
            diagnostics,
            "board_lines matched={} mismatched={} unmatched={} positions={} other_axis={} without_position={}",
            self.matched,
            self.mismatched,
            self.unmatched,
            self.positions,
            self.other_axis,
            self.without_position,
        )?;
        for example in &self.examples {
            writeln!(diagnostics, "{example}")?;
        }
        self.agc.write(diagnostics)
    }
}

/// Records a line needs: its window and the three after it.
const CHECK_SPAN: usize = SMOOTHING_BLOCKS as usize + 3;

/// `LineCheck` in one pass over the recording. It holds the last
/// `CHECK_SPAN` records and checks a line `block=N` as soon as no record
/// of `N − 63 ..= N + 3` can still arrive. Lines go in stream order, which
/// is the board's window order.
struct LineChecker<'a> {
    lines:       &'a [BoardLine],
    next:        usize,
    blocks:      VecDeque<RecordedBlock>,
    /// Most records held at once.
    held:        usize,
    previous:    Option<PreviousWindow>,
    check:       LineCheck,
    firmware:    &'a Firmware,
    calibration: Option<&'a Calibration>,
}

impl<'a> LineChecker<'a> {
    fn new(lines: &'a [BoardLine], firmware: &'a Firmware, calibration: Option<&'a Calibration>) -> Self {
        Self {
            lines,
            next: 0,
            blocks: VecDeque::with_capacity(CHECK_SPAN),
            held: 0,
            previous: None,
            check: LineCheck::default(),
            firmware,
            calibration,
        }
    }

    /// Takes the next record; numbers increase strictly.
    fn push(&mut self, block: RecordedBlock) {
        let number = block.number.0;
        // Lines whose last record precedes this one have all they can get.
        self.check_lines(|end| end < number);
        if self.blocks.len() == CHECK_SPAN {
            // The lines left end at `number − 3` or later, so their
            // windows start at `number − 66` or later: the dropped record
            // is older than the 66 records held after it.
            self.blocks.pop_front();
        }
        self.blocks.push_back(block);
        self.held = self.held.max(self.blocks.len());
        self.check_lines(|end| end <= number);
    }

    fn finish(mut self) -> LineCheck {
        self.check_lines(|_| true);
        self.check
    }

    /// Checks lines in order while the last record they need, `N + 3`,
    /// satisfies `complete`. A line without `block=` needs none.
    fn check_lines(&mut self, complete: impl Fn(u32) -> bool) {
        while let Some(line) = self.lines.get(self.next) {
            if line
                .block
                .is_some_and(|block| !complete(block.0.saturating_add(3)))
            {
                break;
            }
            self.check.check_line(
                line,
                self.blocks.make_contiguous(),
                &mut self.previous,
                self.firmware,
                self.calibration,
            );
            self.next += 1;
        }
    }
}

/// Records `block − SMOOTHING_BLOCKS + 1 ..= block` when all are in the
/// recording and settled at one PGA pair, as the board's window was.
fn board_window(blocks: &[RecordedBlock], block: BlockNumber) -> Option<&[RecordedBlock]> {
    let end = blocks.binary_search_by_key(&block, |b| b.number).ok()?;
    let span = SMOOTHING_BLOCKS as usize - 1;
    let window = &blocks[end.checked_sub(span)?..=end];
    // Numbers increase strictly, so the expected first number means that no
    // record in between is missing.
    let complete = Some(window[0].number.0) == block.0.checked_sub(span as u32);
    let settled = window.iter().all(|b| !b.mixed && b.gains == window[0].gains);
    (complete && settled).then_some(window)
}

#[derive(Default)]
struct Report {
    blocks:    usize,
    /// Numbers of the first and the last `A` record.
    numbers:   Option<(u32, u32)>,
    malformed: usize,
    truncated: bool,
    dropped:   Option<StatusCounter>,
    /// The second counter of `S`; firmware before it sends only the first.
    lost_dma:  Option<StatusCounter>,
    lines:     Vec<BoardLine>,
}

/// One counter of the `S` records: the first and the last value, and the
/// sum of increments modulo 2³².
struct StatusCounter {
    first: u32,
    last:  u32,
    delta: u64,
}

impl StatusCounter {
    fn update(counter: &mut Option<Self>, bytes: &[u8]) {
        let count = u32::from_le_bytes(bytes.try_into().expect("a counter takes four bytes"));
        let status = counter.get_or_insert(Self {
            first: count,
            last:  count,
            delta: 0,
        });
        status.delta += u64::from(count.wrapping_sub(status.last));
        status.last = count;
    }

    fn write(counter: &Option<Self>, name: &str, mut diagnostics: impl Write) -> io::Result<()> {
        match counter {
            Some(status) => {
                write!(
                    diagnostics,
                    " {name}_first={} {name}_last={} {name}_delta={}",
                    status.first, status.last, status.delta,
                )
            }
            None => write!(diagnostics, " {name}=unreported"),
        }
    }
}

impl Report {
    fn accept(&mut self, frame: Option<&[u8]>, output: &mut impl Write) -> io::Result<()> {
        match frame {
            Some([b'A', raw @ ..]) if raw.len() == ADC_RECORD_BYTES => {
                output.write_all(raw)?;
                self.blocks += 1;
                let number = u32::from_le_bytes(raw[..4].try_into().unwrap());
                let first = self.numbers.map_or(number, |(first, _)| first);
                self.numbers = Some((first, number));
            }
            Some([b'S', counters @ ..]) if matches!(counters.len(), 4 | 8) => {
                let (dropped, lost) = counters.split_at(4);
                StatusCounter::update(&mut self.dropped, dropped);
                if !lost.is_empty() {
                    StatusCounter::update(&mut self.lost_dma, lost);
                }
            }
            Some([b'M', line @ ..]) => self.lines.push(BoardLine::parse(line)),
            _ => self.malformed += 1,
        }
        Ok(())
    }

    /// Numbers absent between the first and the last record: blocks the
    /// USB queue dropped and numbers reserved for DMA losses.
    fn missing_blocks(&self) -> u64 {
        self.numbers.map_or(0, |(first, last)| {
            (u64::from(last) + 1).saturating_sub(u64::from(first) + self.blocks as u64)
        })
    }

    fn write(&self, mut diagnostics: impl Write) -> io::Result<()> {
        write!(
            diagnostics,
            "usb adc_blocks={} malformed_records={} truncated_record={} missing_blocks={}",
            self.blocks,
            self.malformed,
            self.truncated,
            self.missing_blocks(),
        )?;
        StatusCounter::write(&self.dropped, "dropped_adc", &mut diagnostics)?;
        StatusCounter::write(&self.lost_dma, "dma_lost", &mut diagnostics)?;
        writeln!(diagnostics)
    }
}

fn record_stream(
    mut input: impl Read,
    mut output: impl Write,
    limit: Option<NonZeroUsize>,
) -> io::Result<(Report, io::Result<()>)> {
    let mut report = Report::default();
    let mut chunk = [0; 8192];
    // A damaged packet can be arbitrarily long. Retain at most one record
    // and resume at the next delimiter, even across read boundaries.
    let mut encoded = [0; WIRE_BYTES - 1];
    let mut decoded = [0; 1 + ADC_RECORD_BYTES];
    let mut length = 0;
    let input_result = 'read: loop {
        let count = match input.read(&mut chunk) {
            Ok(0) => break Ok(()),
            Ok(count) => count,
            Err(error) if error.kind() == io::ErrorKind::Interrupted => continue,
            Err(error) => break Err(error),
        };
        for &byte in &chunk[..count] {
            if byte != 0 {
                if length < encoded.len() {
                    encoded[length] = byte;
                }
                length = (length + 1).min(encoded.len() + 1);
            } else if length != 0 {
                let frame = encoded
                    .get(..length)
                    .and_then(|frame| decode_cobs(frame, &mut decoded));
                report.accept(frame, &mut output)?;
                length = 0;
                if limit.is_some_and(|limit| report.blocks == limit.get()) {
                    break 'read Ok(());
                }
            }
        }
    };
    report.truncated = length != 0;
    output.flush()?;
    Ok((report, input_result))
}

fn decode_cobs<'a>(mut enc: &[u8], decoded: &'a mut [u8]) -> Option<&'a [u8]> {
    let mut out = &mut *decoded;
    while let Some((&code, tail)) = enc.split_first() {
        // The caller splits at zero delimiters, so the code is always nonzero.
        let run = usize::from(code) - 1;
        let (bytes, rest) = tail.split_at_checked(run)?;
        let (run, rest_out) = out.split_at_mut_checked(run)?;
        run.copy_from_slice(bytes);
        enc = rest;
        out = rest_out;
        if code != 255 && !enc.is_empty() {
            let (zero, rest_out) = out.split_first_mut()?;
            *zero = 0;
            out = rest_out;
        }
    }
    let unused = out.len();
    Some(&decoded[..decoded.len() - unused])
}

#[cfg(test)]
mod tests {
    use std::io;

    use lvdt::firmware::{
        Firmware,
        ReadoutMode,
        SMOOTHING_BLOCKS,
    };
    use lvdt::iq::pack_dual_adc;
    use lvdt::lut::{
        ADC_MID_SCALE,
        SINE_LUT_I16,
    };
    use lvdt::mechanical_scale::PositionUnavailable;
    use lvdt::pga::PgaGain;
    use lvdt::usb_cdc::stream::{
        ADC_RECORD_BYTES,
        LINE_BYTES,
    };
    use lvdt::usb_cdc::{
        BlockNumber,
        format_sample,
    };

    use super::{
        BoardLine,
        CHECK_SPAN,
        LineCheck,
        LineChecker,
        Report,
    };
    use crate::adc_replay::{
        EVIDENCE,
        RecordedBlock,
    };
    use crate::mechanical::Calibration;

    #[test]
    fn lines_compare_by_window_and_old_lines_stay_unmatched() {
        // Blocks 7..=70 hold one window of in-phase sines, A at half of B.
        let words = SINE_LUT_I16.map(|sine| {
            let sample = |divisor| (i32::from(ADC_MID_SCALE) + i32::from(sine) / divisor) as u16;
            pack_dual_adc(sample(32), sample(16))
        });
        let blocks: Vec<RecordedBlock> = (7..=70)
            .map(|number| {
                RecordedBlock {
                    number: BlockNumber(number),
                    gains: (PgaGain::X2, PgaGain::X2),
                    mixed: false,
                    words,
                }
            })
            .collect();
        let calibration =
            Calibration::parse("lvdt-mechanical-v1 separate-ratio\n-10 -0.5\n0 0\n10 0.5\n").unwrap();
        let mut firmware = Firmware::new(SMOOTHING_BLOCKS, None);
        firmware.select_mode(ReadoutMode::Separate);
        let frame = firmware.measure_blocks(
            blocks.iter().map(|b| &b.words),
            68,
            (PgaGain::X2, PgaGain::X2),
            EVIDENCE,
        );
        let line = |position| {
            let mut text = heapless::String::<LINE_BYTES>::new();
            format_sample(frame.window.sample, BlockNumber(70), position, &mut text).unwrap();
            BoardLine::parse(text.as_bytes())
        };
        let x = calibration.position(&frame);
        assert!(x.is_ok(), "{x:?}");
        let board = line(Some(x));
        assert!(board.text.starts_with("68 ") && board.text.contains(" block=70 position_um="));
        let mut corrupted = line(Some(x));
        corrupted.text = corrupted.text.replacen("68 ", "68 1", 1);
        // A board without a table and a board reading the other mode still
        // compare their A/B fields.
        let bare = line(None);
        assert_eq!(
            (bare.block, bare.position.as_deref()),
            (Some(BlockNumber(70)), None)
        );
        let other = line(Some(Err(PositionUnavailable::OtherAxis)));
        assert_eq!(other.electrical(), bare.text);
        // Lines from firmware before `block=`, and a window that starts
        // before the recording.
        let old = BoardLine::parse(b"66 12.000 1.0 13.000 2.0 position_um=+1.000000\r\n");
        assert_eq!(old.block, None);
        let early = BoardLine::parse(b"6 12.000 1.0 13.000 2.0 block=69\r\n");

        let lines = [board, corrupted, bare, other, old, early];
        let check = LineCheck::run(&lines, &blocks, &firmware, Some(&calibration));
        let counts = |check: &LineCheck| {
            [
                check.matched,
                check.mismatched,
                check.unmatched,
                check.positions,
                check.other_axis,
                check.without_position,
            ]
        };
        assert_eq!(counts(&check), [3, 1, 2, 2, 1, 1]);
        assert_eq!(check.examples.len(), 1);
        assert!(
            check.examples[0].starts_with("line_mismatch board=\"68 1"),
            "{:?}",
            check.examples
        );
        // Without the host table only the A/B fields compare: the
        // corrupted line still differs there.
        let check = LineCheck::run(&lines, &blocks, &firmware, None);
        assert_eq!(counts(&check), [3, 1, 2, 0, 1, 1]);
    }

    #[test]
    fn usb_summary_separates_dma_losses_from_dropped_blocks() {
        let a = |number: u32| {
            let mut frame = vec![b'A'];
            frame.extend(number.to_le_bytes());
            frame.resize(1 + ADC_RECORD_BYTES, 0);
            frame
        };
        let s = |counters: &[u32]| {
            let mut frame = vec![b'S'];
            for counter in counters {
                frame.extend(counter.to_le_bytes());
            }
            frame
        };
        let summary = |frames: &[Vec<u8>]| {
            let mut report = Report::default();
            for frame in frames {
                report.accept(Some(frame), &mut io::sink()).unwrap();
            }
            let mut text = Vec::new();
            report.write(&mut text).unwrap();
            String::from_utf8(text).unwrap()
        };
        // The USB queue dropped block 3, a DMA loss reserved number 5.
        assert_eq!(
            summary(&[s(&[0, 0]), a(1), a(2), a(4), s(&[1, 0]), a(6), s(&[1, 1])]),
            "usb adc_blocks=4 malformed_records=0 truncated_record=false missing_blocks=2 \
             dropped_adc_first=0 dropped_adc_last=1 dropped_adc_delta=1 \
             dma_lost_first=0 dma_lost_last=1 dma_lost_delta=1\n"
        );
        // Firmware before the DMA counter, a status of other length, and a
        // stream without status.
        assert_eq!(
            summary(&[a(1), s(&[1]), a(3), vec![b'S', 1, 0]]),
            "usb adc_blocks=2 malformed_records=1 truncated_record=false missing_blocks=1 \
             dropped_adc_first=1 dropped_adc_last=1 dropped_adc_delta=0 dma_lost=unreported\n"
        );
        assert_eq!(
            summary(&[]),
            "usb adc_blocks=0 malformed_records=0 truncated_record=false missing_blocks=0 \
             dropped_adc=unreported dma_lost=unreported\n"
        );
    }

    #[test]
    fn long_recording_checks_lines_with_a_bounded_buffer() {
        // Inputs at a quarter and a half of the reference: the AGC holds.
        let words = SINE_LUT_I16.map(|sine| {
            let sample = |divisor| (i32::from(ADC_MID_SCALE) + i32::from(sine) / divisor) as u16;
            pack_dual_adc(sample(4), sample(2))
        });
        let gains = (PgaGain::X2, PgaGain::X2);
        let firmware = Firmware::new(SMOOTHING_BLOCKS, None);
        let frame = firmware.measure_blocks(std::iter::repeat_n(&words, 64), 0, gains, EVIDENCE);
        // A line at the end of every window. The recording lost 4995..=5005:
        // the records after window 4931..=4994 and part of the next window.
        let ends: Vec<u32> = (66..=9997).step_by(64).collect();
        let lines: Vec<BoardLine> = ends
            .iter()
            .map(|&end| {
                let mut sample = frame.window.sample;
                sample.sequence = end;
                let mut text = heapless::String::<LINE_BYTES>::new();
                format_sample(sample, BlockNumber(end), None, &mut text).unwrap();
                BoardLine::parse(text.as_bytes())
            })
            .collect();
        let lost = 4995..=5005;
        let mut checker = LineChecker::new(&lines, &firmware, None);
        for number in (1..=10_000).filter(|number| !lost.contains(number)) {
            checker.push(RecordedBlock {
                number: BlockNumber(number),
                gains,
                mixed: false,
                words,
            });
        }
        assert_eq!(checker.held, CHECK_SPAN);
        let check = checker.finish();
        let whole = |end: u32| !(end - 63..=end).any(|n| lost.contains(&n));
        let followed = |end: u32| !(end + 1..=end + 3).any(|n| lost.contains(&n));
        let matched = ends.iter().filter(|&&end| whole(end)).count();
        let compared = ends.iter().filter(|&&end| whole(end) && followed(end)).count();
        assert!(matched < ends.len() && compared < matched, "{matched} {compared}");
        assert_eq!(
            [check.matched, check.mismatched, check.unmatched],
            [matched, 0, ends.len() - matched]
        );
        assert_eq!(
            [
                check.agc.matched,
                check.agc.steps,
                check.agc.mismatched,
                check.agc.unmatched,
                check.agc.unresolved
            ],
            [compared, 0, 0, ends.len() - compared, 0]
        );
    }

    #[test]
    fn agc_decisions_compare_with_the_records_after_each_window() {
        // Weak inputs: a free AGC steps up after every window. The board
        // stepped ×2 → ×4 after window 1..=64, held in the locked window
        // 67..=130 and stepped to ×8 after 131..=194.
        let words = SINE_LUT_I16.map(|sine| {
            let sample = (i32::from(ADC_MID_SCALE) + i32::from(sine) / 10) as u16;
            pack_dual_adc(sample, sample)
        });
        let header = |number| {
            match number {
                1..=64 => (PgaGain::X2, false),
                65 | 66 => (PgaGain::X4, true),
                67..=194 => (PgaGain::X4, false),
                195 | 196 => (PgaGain::X8, true),
                _ => (PgaGain::X8, false),
            }
        };
        let mut blocks: Vec<RecordedBlock> = (1..=197)
            .map(|number| {
                let (gain, mixed) = header(number);
                RecordedBlock {
                    number: BlockNumber(number),
                    gains: (gain, gain),
                    mixed,
                    words,
                }
            })
            .collect();
        let firmware = Firmware::new(SMOOTHING_BLOCKS, None);
        let lines = [64, 130, 194].map(|end: u32| {
            let window = &blocks[end as usize - 64..end as usize];
            let frame =
                firmware.measure_blocks(window.iter().map(|b| &b.words), end, window[0].gains, EVIDENCE);
            let mut text = heapless::String::<LINE_BYTES>::new();
            format_sample(frame.window.sample, BlockNumber(end), None, &mut text).unwrap();
            BoardLine::parse(text.as_bytes())
        });
        let agc = |blocks: &[RecordedBlock]| {
            let check = LineCheck::run(&lines, blocks, &firmware, None);
            assert_eq!(check.matched, 3);
            let agc = check.agc;
            (
                [
                    agc.matched,
                    agc.steps,
                    agc.mismatched,
                    agc.unmatched,
                    agc.unresolved,
                ],
                agc.examples,
            )
        };
        // The first window has no previous line: free it steps, locked it
        // holds, so it stays unresolved. The second starts locked by the
        // step after the first, the third free.
        assert_eq!(agc(&blocks), ([2, 1, 0, 0, 1], vec![]));
        // The recording ends before block 197: the last decision is unseen.
        assert_eq!(agc(&blocks[..195]), ([1, 0, 0, 1, 1], vec![]));
        blocks[195].gains = (PgaGain::X16, PgaGain::X16);
        assert_eq!(
            agc(&blocks),
            (
                [1, 0, 1, 0, 1],
                vec![
                    "agc_mismatch block=194 window=4/4 predicted=8/8m,8/8m,8/8 recorded=8/8m,16/16m,8/8"
                        .to_owned()
                ]
            )
        );
    }
}
