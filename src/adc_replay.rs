//! Хостовое воспроизведение блоков из ADC12_COMMON.CDR.

use std::error::Error;
use std::ffi::OsStr;
use std::fs::File;
use std::io::{
    self,
    BufRead,
    BufReader,
    Write,
};
use std::path::Path;
use std::process::ExitCode;

use lvdt::agc::GainControl;
use lvdt::firmware::{
    Firmware,
    MidpointProfile,
    ReadoutFrame,
    ReadoutMode,
    SMOOTHING_BLOCKS,
};
use lvdt::measurement::{
    DiagnosticEvidence,
    ElectricalReading,
    ExcitationEvidence,
    InputCalibration,
    InputChannel,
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
use lvdt::readout_config;
use lvdt::sampling::{
    AdcSampleBuffer,
    DmaEvent,
    DmaLoss,
};

const USAGE: &str = "Использование: lvdt adc-replay <separate|midpoint|midpoint-synthetic> <gain-a> <gain-b> <файл|->\n\
                     Ступени PGA: 2, 4, 8, 16, 32, 64. Дефис читает stdin. Формат и пример в docs/ADC_REPLAY.md.";

const EVIDENCE: DiagnosticEvidence = DiagnosticEvidence {
    excitation: ExcitationEvidence::Unverified,
    sensor:     SensorIntegrity::Unverified,
};

#[derive(Clone, Copy, PartialEq, PartialOrd)]
struct BlockNumber(u32);

struct RecordedGain {
    a: PgaGain,
    b: PgaGain,
}

impl GainControl for RecordedGain {
    fn allows_automatic_gain(&self) -> bool {
        false
    }

    fn gain_a(&self) -> PgaGain {
        self.a
    }

    fn gain_b(&self) -> PgaGain {
        self.b
    }

    fn set_gain_a(&mut self, _: PgaGain) {
        unreachable!("усиление A задано записью");
    }

    fn set_gain_b(&mut self, _: PgaGain) {
        unreachable!("усиление B задано записью");
    }
}

pub fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("adc-replay: {error}");
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<(), Box<dyn Error>> {
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    let mut out = io::stdout().lock();
    if args.is_empty() || args == ["--help"] || args == ["adc-replay", "--help"] {
        writeln!(out, "{USAGE}")?;
        return Ok(());
    }
    let [command, mode, gain_a, gain_b, path] = args.as_slice() else {
        return Err(USAGE.into());
    };
    if command != "adc-replay" {
        return Err(USAGE.into());
    }
    let mut pga = RecordedGain {
        a: parse_gain(gain_a)?,
        b: parse_gain(gain_b)?,
    };
    let (mode, profile) = match mode.to_str() {
        Some("separate") => (ReadoutMode::Separate, None),
        Some("midpoint") => (ReadoutMode::Midpoint, readout_config::midpoint_profile()),
        Some("midpoint-synthetic") => (ReadoutMode::Midpoint, Some(synthetic_profile(&pga))),
        _ => return Err(format!("неизвестный режим {mode:?}\n{USAGE}").into()),
    };
    let mut firmware = Firmware::new(SMOOTHING_BLOCKS, profile);
    if path == "-" {
        replay(io::stdin().lock(), &mut out, &mut firmware, mode, &mut pga)?;
    } else {
        let path = Path::new(path);
        let file = File::open(path).map_err(|error| format!("{}: {error}", path.display()))?;
        replay(BufReader::new(file), &mut out, &mut firmware, mode, &mut pga)?;
    }
    out.flush()?;
    Ok(())
}

fn parse_gain(argument: &OsStr) -> Result<PgaGain, Box<dyn Error>> {
    let factor = argument.to_str().and_then(|value| value.parse::<u8>().ok());
    PgaGain::ALL
        .into_iter()
        .find(|gain| Some(gain.as_num()) == factor)
        .ok_or_else(|| format!("недопустимая ступень PGA {argument:?}\n{USAGE}").into())
}

fn synthetic_profile(pga: &RecordedGain) -> MidpointProfile {
    let input =
        |channel| InputCalibration::new(channel, VoltsPerAdcCount(3.3 / 4096.0), Polarity::Normal).unwrap();
    let residual = RmsVolts(0.001);
    let limits = SignalLimits::new(PeakVolts(0.001), residual).unwrap();
    let inputs =
        MidpointInputs::new(input(InputChannel::A), input(InputChannel::B), residual, limits).unwrap();
    let mut profile = MidpointProfile::new(
        inputs,
        MidpointNormalization::ReferencePeakRatio,
        Polarity::Normal,
    );
    profile.set_phase(pga.a, pga.b, PhaseCalibration::new(Radians(0.0)).unwrap());
    profile
}

fn replay(
    mut input: impl BufRead,
    mut output: impl Write,
    firmware: &mut Firmware,
    mode: ReadoutMode,
    pga: &mut RecordedGain,
) -> io::Result<()> {
    let mut previous: Option<BlockNumber> = None;
    let mut has_frame = false;
    let mut payload = [0; size_of::<AdcSampleBuffer>()];
    let mut block: AdcSampleBuffer = [0; lvdt::lut::LUT_LEN];
    while !input.fill_buf()?.is_empty() {
        let mut number = [0; size_of::<u32>()];
        read_record_part(&mut input, &mut number, || "TruncatedBlockNumber".into())?;
        let number = BlockNumber(u32::from_le_bytes(number));
        if number.0 == 0 || previous.is_some_and(|last| number <= last) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!(
                    "InvalidBlockNumber block={} (номера должны строго возрастать от 1)",
                    number.0
                ),
            ));
        }
        if let Some(last) = previous {
            if number.0 - last.0 > 1 {
                firmware.push_dma(DmaEvent::Lost(DmaLoss::Overrun), pga, mode, EVIDENCE);
                has_frame = false;
                writeln!(
                    output,
                    "unavailable reason=Gap first_missing={} missing={}",
                    last.0 + 1,
                    number.0 - last.0 - 1
                )?;
            }
        }
        let expected = payload.len();
        read_record_part(&mut input, &mut payload, || {
            format!("TruncatedBlock block={} expected_bytes={expected}", number.0)
        })?;
        for (sample, word) in block.iter_mut().zip(payload.chunks_exact(size_of::<u32>())) {
            *sample = u32::from_le_bytes(word.try_into().unwrap());
        }
        if let DmaEvent::Ready(frame) = firmware.push_dma(DmaEvent::Ready(&block), pga, mode, EVIDENCE) {
            write_frame(&mut output, number, frame)?;
            has_frame = true;
        }
        previous = Some(number);
    }
    if previous.is_none() {
        writeln!(output, "unavailable reason=EmptyRecording")?;
    } else if !has_frame {
        writeln!(output, "unavailable reason=IncompleteWindow")?;
    }
    Ok(())
}

fn read_record_part(
    input: &mut impl BufRead,
    bytes: &mut [u8],
    truncated: impl FnOnce() -> String,
) -> io::Result<()> {
    input.read_exact(bytes).map_err(|error| {
        if error.kind() == io::ErrorKind::UnexpectedEof {
            io::Error::new(io::ErrorKind::UnexpectedEof, truncated())
        } else {
            error
        }
    })
}

fn write_frame(mut out: impl Write, block: BlockNumber, frame: ReadoutFrame) -> io::Result<()> {
    write!(
        out,
        "frame block={} sequence={} mode={:?} gain_a={} gain_b={}",
        block.0,
        frame.window.sample.sequence,
        frame.mode,
        frame.window.gain_a.as_num(),
        frame.window.gain_b.as_num()
    )?;
    match frame.reading {
        Ok(reading) => {
            match reading.electrical {
                ElectricalReading::Separate(value) => {
                    write!(out, " ratio={:+.6}", value.difference_over_sum.0)
                }
                ElectricalReading::Midpoint(value) => {
                    match value.response {
                        MidpointResponse::ReferencePeakRatio(iq) => {
                            write!(
                                out,
                                " ratio={:+.6} quadrature={:+.6}",
                                iq.in_phase.0, iq.quadrature.0
                            )
                        }
                        MidpointResponse::InputPeakVolts(iq) => {
                            write!(
                                out,
                                " peak_v={:+.6} quadrature_v={:+.6}",
                                iq.in_phase.0, iq.quadrature.0
                            )
                        }
                    }
                }
            }?;
            writeln!(
                out,
                " excitation={:?} sensor={:?}",
                reading.evidence.excitation, reading.evidence.sensor
            )
        }
        Err(reason) => writeln!(out, " unavailable reason={reason:?}"),
    }
}
