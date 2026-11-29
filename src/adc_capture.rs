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

use lvdt::usb_cdc::stream::{
    ADC_RECORD_BYTES,
    WIRE_BYTES,
};

use crate::adc_replay::{
    RecordingGains,
    ReplayMode,
    replay,
};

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
    file.rewind().map_err(file_error)?;
    replay(BufReader::new(file), &mut *out, mode, RecordingGains::PerBlock)?;
    out.flush()?;
    read_result.map_err(|error| format!("{}: {error}", Path::new(source).display()))?;
    if let Some(limit) = limit.filter(|limit| report.blocks < limit.get()) {
        return Err(format!(
            "{}: конец потока после {} из {limit} блоков",
            Path::new(source).display(),
            report.blocks
        )
        .into());
    }
    Ok(())
}

#[derive(Default)]
struct Report {
    blocks:    usize,
    malformed: usize,
    truncated: bool,
    dropped:   Option<DropCounter>,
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
            Some([b'M', ..]) => (),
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
