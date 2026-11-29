//! Хостовое воспроизведение блоков из ADC12_COMMON.CDR.

use std::error::Error;
use std::ffi::{
    OsStr,
    OsString,
};
use std::fs::File;
use std::io::{
    self,
    BufRead,
    BufReader,
    Write,
};
use std::path::Path;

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
use lvdt::mechanical_scale::Axis;
use lvdt::pga::PgaGain;
use lvdt::readout_config;
use lvdt::sampling::{
    AdcSampleBuffer,
    DmaEvent,
    DmaLoss,
};
use lvdt::usb_cdc::{
    BlockNumber,
    MIXED_GAIN_FLAG,
};

use crate::bench_profile;
use crate::mechanical::Calibration;

pub const USAGE: &str = "Использование: lvdt adc-replay <separate|midpoint|midpoint-synthetic> [калибровка] [--mechanical <файл-точек>] <gain-a gain-b|--block-gains> <файл|->\n\
                     Для midpoint: --profile <файл-измерений>. Формат в docs/BENCH_PROFILE.md.\n\
                     Для midpoint-synthetic: --synthetic-calibration <вольт-на-отсчёт-A> <вольт-на-отсчёт-B> <фаза-в-радианах>.\n\
                     Ступени PGA: 2, 4, 8, 16, 32, 64. Дефис читает stdin. Формат и пример в docs/ADC_REPLAY.md.";

/// Diagnostic evidence of a recorded block: the board has no independent
/// excitation or sensor check, so its frames carry the same.
pub const EVIDENCE: DiagnosticEvidence = DiagnosticEvidence {
    excitation: ExcitationEvidence::Unverified,
    sensor:     SensorIntegrity::Unverified,
};

/// What a recording yields, in block order.
pub enum ReplayEvent {
    /// A window of `SMOOTHING_BLOCKS` consecutive accepted blocks ending at
    /// this block. A gap or a PGA change restarts the window, so it covers
    /// exactly the blocks `block − SMOOTHING_BLOCKS + 1 ..= block`.
    Frame(BlockNumber, ReadoutFrame),
    /// Blocks `first_missing ..= last_missing` are absent; the window restarts.
    Gap {
        first_missing: BlockNumber,
        last_missing:  BlockNumber,
    },
}

#[derive(Clone, Copy)]
pub struct RecordedGain {
    a: PgaGain,
    b: PgaGain,
}

pub enum RecordingGains {
    Fixed(RecordedGain),
    PerBlock,
}

impl RecordingGains {
    fn read_block(&self, input: &mut impl BufRead, number: BlockNumber) -> io::Result<(RecordedGain, bool)> {
        match self {
            Self::Fixed(pair) => Ok((*pair, false)),
            Self::PerBlock => {
                let mut factors = [0; 2];
                read_record_part(input, &mut factors, || {
                    format!("TruncatedBlockGains block={} expected_bytes=2", number.0)
                })?;
                let gain = |factor, channel| {
                    gain_from_factor(factor).ok_or_else(|| {
                        io::Error::new(
                            io::ErrorKind::InvalidData,
                            format!(
                                "InvalidBlockGain block={} channel={channel} gain={factor}",
                                number.0
                            ),
                        )
                    })
                };
                let pair = RecordedGain {
                    a: gain(factors[0] & !MIXED_GAIN_FLAG, 'A')?,
                    b: gain(factors[1], 'B')?,
                };
                Ok((pair, factors[0] & MIXED_GAIN_FLAG != 0))
            }
        }
    }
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

pub struct ReplayMode {
    mode:       ReadoutMode,
    profile:    Option<MidpointProfile>,
    mechanical: Option<Calibration>,
}

impl ReplayMode {
    pub fn parse<'a>(args: &'a [OsString], usage: &str) -> Result<(Self, &'a [OsString]), Box<dyn Error>> {
        let [mode, rest @ ..] = args else {
            return Err(usage.into());
        };
        let (mode, profile, rest) = match mode.to_str() {
            Some("separate") => (ReadoutMode::Separate, None, rest),
            Some("midpoint") => {
                match rest {
                    [option, path, recording @ ..] if option == "--profile" => {
                        (
                            ReadoutMode::Midpoint,
                            Some(bench_profile::load(Path::new(path))?),
                            recording,
                        )
                    }
                    [option] if option == "--profile" => {
                        return Err("--profile: укажите файл измерений".into());
                    }
                    _ => (ReadoutMode::Midpoint, readout_config::midpoint_profile(), rest),
                }
            }
            Some("midpoint-synthetic") => {
                let (profile, rest) = synthetic_profile(rest)?;
                (ReadoutMode::Midpoint, Some(profile), rest)
            }
            _ => return Err(format!("неизвестный режим {mode:?}\n{usage}").into()),
        };
        let (mechanical, rest) = match rest {
            [option, path, rest @ ..] if option == "--mechanical" => {
                let axis = Axis::for_readout(mode, profile.as_ref().map(MidpointProfile::normalization))
                    .ok_or("--mechanical требует электрического профиля для midpoint")?;
                let calibration = Calibration::load(Path::new(path))?;
                calibration.check_axis(axis)?;
                (Some(calibration), rest)
            }
            [option] if option == "--mechanical" => {
                return Err("--mechanical: укажите файл точек".into());
            }
            _ => (None, rest),
        };
        Ok((
            Self {
                mode,
                profile,
                mechanical,
            },
            rest,
        ))
    }

    /// Electrical readout that a mechanical table for this mode holds, or
    /// None for midpoint without an electrical profile.
    pub fn axis(&self) -> Option<Axis> {
        Axis::for_readout(
            self.mode,
            self.profile.as_ref().map(MidpointProfile::normalization),
        )
    }

    pub fn has_mechanical(&self) -> bool {
        self.mechanical.is_some()
    }

    /// A controller of this mode and profile that recomputes single
    /// windows, see `Firmware::measure_blocks`.
    pub fn window_firmware(&self) -> Firmware {
        let mut firmware = Firmware::new(SMOOTHING_BLOCKS, self.profile);
        firmware.select_mode(self.mode);
        firmware
    }

    /// The table of `--mechanical`.
    pub fn mechanical(&self) -> Option<&Calibration> {
        self.mechanical.as_ref()
    }

    /// Readout mode and electrical profile for `replay_events`.
    pub fn into_readout(self) -> (ReadoutMode, Option<MidpointProfile>) {
        (self.mode, self.profile)
    }
}

/// Recording source after the mode options: `<gain-a gain-b|--block-gains> <файл|->`.
pub fn parse_recording<'a>(
    args: &'a [OsString],
    usage: &str,
) -> Result<(RecordingGains, &'a OsString), Box<dyn Error>> {
    match args {
        [option, path] if option == "--block-gains" => Ok((RecordingGains::PerBlock, path)),
        [gain_a, gain_b, path] => {
            Ok((
                RecordingGains::Fixed(RecordedGain {
                    a: parse_gain(gain_a, usage)?,
                    b: parse_gain(gain_b, usage)?,
                }),
                path,
            ))
        }
        _ => Err(usage.into()),
    }
}

/// Opens a recording file, or stdin for `-`.
pub fn open_recording(path: &OsStr) -> Result<Box<dyn BufRead>, Box<dyn Error>> {
    if path == "-" {
        return Ok(Box::new(io::stdin().lock()));
    }
    let path = Path::new(path);
    let file = File::open(path).map_err(|error| format!("{}: {error}", path.display()))?;
    Ok(Box::new(BufReader::new(file)))
}

pub fn run(args: &[OsString], out: &mut impl Write) -> Result<(), Box<dyn Error>> {
    if args == ["--help"] {
        writeln!(out, "{USAGE}")?;
        return Ok(());
    }
    let (mode, recording) = ReplayMode::parse(args, USAGE)?;
    let (gains, path) = parse_recording(recording, USAGE)?;
    replay(open_recording(path)?, &mut *out, mode, gains)?;
    out.flush()?;
    Ok(())
}

fn parse_gain(argument: &OsStr, usage: &str) -> Result<PgaGain, Box<dyn Error>> {
    argument
        .to_str()
        .and_then(|value| value.parse().ok())
        .and_then(gain_from_factor)
        .ok_or_else(|| format!("недопустимая ступень PGA {argument:?}\n{usage}").into())
}

fn gain_from_factor(factor: u8) -> Option<PgaGain> {
    PgaGain::ALL.into_iter().find(|gain| gain.as_num() == factor)
}

fn synthetic_profile(args: &[OsString]) -> Result<(MidpointProfile, &[OsString]), Box<dyn Error>> {
    let parse = |argument: &OsStr| {
        argument
            .to_str()
            .and_then(|value| value.parse::<f32>().ok())
            .ok_or_else(|| format!("недопустимый параметр синтетической калибровки {argument:?}"))
    };
    const ADC_SCALE: f32 = 3.3 / 4096.0;
    let (scale_a, scale_b, phase, recording) = match args {
        [option, a, b, phase, recording @ ..] if option == "--synthetic-calibration" => {
            (parse(a)?, parse(b)?, parse(phase)?, recording)
        }
        _ => (ADC_SCALE, ADC_SCALE, 0.0, args),
    };
    let input = |channel, scale| {
        InputCalibration::new(channel, VoltsPerAdcCount(scale), Polarity::Normal)
            .map_err(|_| format!("недопустимый масштаб синтетического канала {channel:?}: {scale}"))
    };
    let phase = PhaseCalibration::new(Radians(phase))
        .map_err(|_| format!("недопустимая фаза синтетической калибровки: {phase}"))?;
    let residual = RmsVolts(0.001);
    let limits = SignalLimits::new(PeakVolts(0.001), residual).unwrap();
    let inputs = MidpointInputs::new(
        input(InputChannel::A, scale_a)?,
        input(InputChannel::B, scale_b)?,
        residual,
        limits,
    )
    .unwrap();
    let mut profile = MidpointProfile::new(
        inputs,
        MidpointNormalization::ReferencePeakRatio,
        Polarity::Normal,
    );
    for a in PgaGain::ALL {
        for b in PgaGain::ALL {
            profile.set_phase(a, b, phase);
        }
    }
    Ok((profile, recording))
}

pub fn replay(
    input: impl BufRead,
    mut output: impl Write,
    mode: ReplayMode,
    gains: RecordingGains,
) -> io::Result<()> {
    let ReplayMode {
        mode,
        profile,
        mechanical,
    } = mode;
    let mut has_frame = false;
    let any_block = replay_events(input, mode, profile, gains, |event| {
        match event {
            ReplayEvent::Frame(number, frame) => {
                write_frame(&mut output, number, frame, mechanical.as_ref())?;
                has_frame = true;
            }
            ReplayEvent::Gap {
                first_missing,
                last_missing,
            } => {
                has_frame = false;
                writeln!(
                    output,
                    "unavailable reason=Gap first_missing={} missing={}",
                    first_missing.0,
                    last_missing.0 - first_missing.0 + 1
                )?;
            }
        }
        Ok(())
    })?;
    if !any_block {
        writeln!(output, "unavailable reason=EmptyRecording")?;
    } else if !has_frame {
        writeln!(output, "unavailable reason=IncompleteWindow")?;
    }
    Ok(())
}

/// Runs the recording through the firmware readout and reports frames and
/// gaps in block order. Returns whether the recording held any block.
pub fn replay_events(
    mut input: impl BufRead,
    mode: ReadoutMode,
    profile: Option<MidpointProfile>,
    gains: RecordingGains,
    mut on_event: impl FnMut(ReplayEvent) -> io::Result<()>,
) -> io::Result<bool> {
    let mut firmware = Firmware::new(SMOOTHING_BLOCKS, profile);
    let mut previous: Option<BlockNumber> = None;
    let mut block: AdcSampleBuffer = [0; lvdt::lut::LUT_LEN];
    while let Some(RecordHeader {
        number,
        mut pga,
        mixed,
    }) = read_header(&mut input, &gains, previous)?
    {
        if let Some(last) = previous {
            if number.0 - last.0 > 1 {
                firmware.push_dma(DmaEvent::Lost(DmaLoss::Overrun), &mut pga, mode, EVIDENCE);
                on_event(ReplayEvent::Gap {
                    first_missing: BlockNumber(last.0 + 1),
                    last_missing:  BlockNumber(number.0 - 1),
                })?;
            }
        }
        read_words(&mut input, number, &mut block)?;
        previous = Some(number);
        if mixed {
            firmware.discard_mixed_dma_block(&pga, mode).map_err(|_| {
                io::Error::new(
                    io::ErrorKind::InvalidData,
                    format!("MixedGainOutsideQuarantine block={}", number.0),
                )
            })?;
            continue;
        }
        if let DmaEvent::Ready(frame) = firmware.push_dma(DmaEvent::Ready(&block), &mut pga, mode, EVIDENCE) {
            on_event(ReplayEvent::Frame(number, frame))?;
        }
    }
    Ok(previous.is_some())
}

/// A block of a recording with the PGA pair it was acquired at.
#[derive(Clone)]
pub struct RecordedBlock {
    pub number: BlockNumber,
    pub gains:  (PgaGain, PgaGain),
    pub mixed:  bool,
    pub words:  AdcSampleBuffer,
}

/// Passes the blocks of a recording in order, checked like `replay_events`
/// checks them. One block at a time: a bench session takes millions.
pub fn for_each_block(
    mut input: impl BufRead,
    gains: &RecordingGains,
    mut on_block: impl FnMut(RecordedBlock),
) -> io::Result<()> {
    let mut previous = None;
    while let Some(header) = read_header(&mut input, gains, previous)? {
        let mut words = [0; lvdt::lut::LUT_LEN];
        read_words(&mut input, header.number, &mut words)?;
        previous = Some(header.number);
        on_block(RecordedBlock {
            number: header.number,
            gains: (header.pga.a, header.pga.b),
            mixed: header.mixed,
            words,
        });
    }
    Ok(())
}

struct RecordHeader {
    number: BlockNumber,
    pga:    RecordedGain,
    mixed:  bool,
}

/// Number and gains of the next record, or None at the end of the input.
/// Numbers must increase strictly from 1.
fn read_header(
    input: &mut impl BufRead,
    gains: &RecordingGains,
    previous: Option<BlockNumber>,
) -> io::Result<Option<RecordHeader>> {
    if input.fill_buf()?.is_empty() {
        return Ok(None);
    }
    let mut number = [0; size_of::<u32>()];
    read_record_part(input, &mut number, || "TruncatedBlockNumber".into())?;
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
    let (pga, mixed) = gains.read_block(input, number)?;
    Ok(Some(RecordHeader { number, pga, mixed }))
}

fn read_words(input: &mut impl BufRead, number: BlockNumber, block: &mut AdcSampleBuffer) -> io::Result<()> {
    let mut payload = [0; size_of::<AdcSampleBuffer>()];
    let expected = payload.len();
    read_record_part(input, &mut payload, || {
        format!("TruncatedBlock block={} expected_bytes={expected}", number.0)
    })?;
    for (sample, word) in block.iter_mut().zip(payload.chunks_exact(size_of::<u32>())) {
        *sample = u32::from_le_bytes(word.try_into().unwrap());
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

fn write_frame(
    mut out: impl Write,
    block: BlockNumber,
    frame: ReadoutFrame,
    mechanical: Option<&Calibration>,
) -> io::Result<()> {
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
            write!(
                out,
                " excitation={:?} sensor={:?}",
                reading.evidence.excitation, reading.evidence.sensor
            )?;
            if let Some(calibration) = mechanical {
                calibration.write_position(&mut out, reading.electrical)?;
            }
        }
        Err(reason) => write!(out, " unavailable reason={reason:?}")?,
    }
    for (channel, energy) in [('a', frame.energy.a), ('b', frame.energy.b)] {
        if let Some(energy) = energy {
            write!(
                out,
                " inter_period_{channel}={:.6} in_period_residual_{channel}={:.6}",
                energy.inter_period, energy.in_period_residual,
            )?;
        } else {
            write!(
                out,
                " inter_period_{channel}=undefined in_period_residual_{channel}=undefined"
            )?;
        }
    }
    writeln!(out)
}
