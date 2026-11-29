//! Запись сырых блоков из потока USB CDC.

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

use lvdt::firmware::{
    Firmware,
    SMOOTHING_BLOCKS,
};
use lvdt::usb_cdc::stream::{
    ADC_RECORD_BYTES,
    WIRE_BYTES,
};
use lvdt::usb_cdc::{
    BlockNumber,
    write_position,
};

use crate::adc_replay::{
    EVIDENCE,
    RecordedBlock,
    RecordingGains,
    ReplayMode,
    read_blocks,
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
    let check = mode.window_check().and_then(|(firmware, calibration)| {
        let blocks = read_blocks(BufReader::new(&mut file), &RecordingGains::PerBlock).ok()?;
        Some(LineCheck::run(&report.lines, &blocks, &firmware, calibration))
    });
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
    if let Some(check) = check.filter(|check| check.mismatched > 0) {
        return Err(format!(
            "положение платы расходится с пересчётом хоста в {} из {} сопоставленных строк M",
            check.mismatched,
            check.matched + check.mismatched
        )
        .into());
    }
    Ok(())
}

/// A measurement line `M` of the board, as far as the check needs it.
struct BoardLine {
    /// `block=` of the line; streams written before the field lack it.
    block:    Option<BlockNumber>,
    /// Position field; a board without a mechanical calibration has none.
    position: Option<String>,
}

impl BoardLine {
    fn parse(line: &[u8]) -> Self {
        let text = std::str::from_utf8(line).unwrap_or("");
        let block = text
            .split_whitespace()
            .find_map(|field| field.strip_prefix("block="))
            .and_then(|number| number.parse().ok())
            .map(BlockNumber);
        let position = text
            .split_whitespace()
            .find(|field| field.starts_with("position_um=") || field.starts_with("position_unavailable="))
            .map(str::to_owned);
        Self { block, position }
    }
}

/// Mismatching lines printed in full.
const MISMATCH_EXAMPLES: usize = 5;

/// Board positions against the host's conversion of the same windows.
#[derive(Default)]
struct LineCheck {
    matched:          usize,
    mismatched:       usize,
    /// The window is not wholly in the recording, or the line has no
    /// `block=`.
    unmatched:        usize,
    /// The board read in the other mode, which the host cannot replay.
    other_axis:       usize,
    without_position: usize,
    examples:         Vec<String>,
}

impl LineCheck {
    /// The window of a line with `block=N` is the records `N − 63 ..= N`,
    /// see `usb_cdc::format_sample`. Its position under the host table is
    /// formatted like the board's field and compared as text.
    fn run(
        lines: &[BoardLine],
        blocks: &[RecordedBlock],
        firmware: &Firmware,
        calibration: &Calibration,
    ) -> Self {
        let mut check = Self::default();
        for line in lines {
            let Some(board) = &line.position else {
                check.without_position += 1;
                continue;
            };
            if board == "position_unavailable=OtherAxis" {
                check.other_axis += 1;
                continue;
            }
            let Some((block, window)) = line
                .block
                .and_then(|block| Some((block, board_window(blocks, block)?)))
            else {
                check.unmatched += 1;
                continue;
            };
            let last = window.last().expect("a window holds SMOOTHING_BLOCKS records");
            // The sequence number only labels the frame; the position does
            // not depend on it.
            let frame =
                firmware.measure_blocks(window.iter().map(|b| &b.words), block.0, last.gains, EVIDENCE);
            let mut host = String::new();
            write_position(&mut host, calibration.position(&frame)).expect("String accepts any text");
            if host == *board {
                check.matched += 1;
            } else {
                check.mismatched += 1;
                if check.examples.len() < MISMATCH_EXAMPLES {
                    check.examples.push(format!(
                        "mechanical_mismatch block={} board={board} host={host}",
                        block.0
                    ));
                }
            }
        }
        check
    }

    fn write(&self, mut diagnostics: impl Write) -> io::Result<()> {
        writeln!(
            diagnostics,
            "mechanical_lines matched={} mismatched={} unmatched={} other_axis={} without_position={}",
            self.matched, self.mismatched, self.unmatched, self.other_axis, self.without_position,
        )?;
        for example in &self.examples {
            writeln!(diagnostics, "{example}")?;
        }
        Ok(())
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
    malformed: usize,
    truncated: bool,
    dropped:   Option<DropCounter>,
    lines:     Vec<BoardLine>,
}

struct DropCounter {
    first: u32,
    last:  u32,
    delta: u64,
}

impl Report {
    fn accept(&mut self, frame: Option<&[u8]>, output: &mut impl Write) -> io::Result<()> {
        match frame {
            Some([b'A', raw @ ..]) if raw.len() == ADC_RECORD_BYTES => {
                output.write_all(raw)?;
                self.blocks += 1;
            }
            Some([b'S', a, b, c, d]) => {
                let count = u32::from_le_bytes([*a, *b, *c, *d]);
                let status = self.dropped.get_or_insert(DropCounter {
                    first: count,
                    last:  count,
                    delta: 0,
                });
                status.delta += u64::from(count.wrapping_sub(status.last));
                status.last = count;
            }
            Some([b'M', line @ ..]) => self.lines.push(BoardLine::parse(line)),
            _ => self.malformed += 1,
        }
        Ok(())
    }

    fn write(&self, mut diagnostics: impl Write) -> io::Result<()> {
        write!(
            diagnostics,
            "usb adc_blocks={} malformed_records={} truncated_record={}",
            self.blocks, self.malformed, self.truncated,
        )?;
        match &self.dropped {
            Some(status) => {
                writeln!(
                    diagnostics,
                    " dropped_adc_first={} dropped_adc_last={} dropped_adc_delta={}",
                    status.first, status.last, status.delta,
                )
            }
            None => writeln!(diagnostics, " dropped_adc=unreported"),
        }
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
    use lvdt::firmware::{
        Firmware,
        ReadoutMode,
        SMOOTHING_BLOCKS,
    };
    use lvdt::usb_cdc::BlockNumber;

    use super::{
        BoardLine,
        LineCheck,
    };
    use crate::mechanical::Calibration;

    #[test]
    fn lines_without_block_or_window_stay_unmatched() {
        // A stream from firmware before `block=`: five fields and the position.
        let old = BoardLine::parse(b"66 12.000 1.0 13.000 2.0 position_um=+1.000000\r\n");
        assert_eq!(old.block, None);
        assert_eq!(old.position.as_deref(), Some("position_um=+1.000000"));
        let bare = BoardLine::parse(b"66 12.000 1.0 13.000 2.0 block=70\r\n");
        assert_eq!(
            (bare.block, bare.position.as_deref()),
            (Some(BlockNumber(70)), None)
        );
        let other = BoardLine::parse(b"66 12.000 1.0 13.000 2.0 block=70 position_unavailable=OtherAxis\r\n");
        let missing =
            BoardLine::parse(b"66 12.000 1.0 13.000 2.0 block=70 position_unavailable=NoReading\r\n");
        let early = BoardLine::parse(b"6 12.000 1.0 13.000 2.0 block=6 position_unavailable=NoReading\r\n");

        let calibration =
            Calibration::parse("lvdt-mechanical-v1 separate-ratio\n-10 -0.5\n0 0\n10 0.5\n").unwrap();
        let mut firmware = Firmware::new(SMOOTHING_BLOCKS, None);
        firmware.select_mode(ReadoutMode::Separate);
        let check = LineCheck::run(&[old, bare, other, missing, early], &[], &firmware, &calibration);
        assert_eq!(
            [
                check.matched,
                check.mismatched,
                check.unmatched,
                check.other_axis,
                check.without_position
            ],
            [0, 0, 3, 1, 1]
        );
    }
}
