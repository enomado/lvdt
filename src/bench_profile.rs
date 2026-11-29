//! Хостовая загрузка измерений входного тракта средней точки.

use std::collections::BTreeMap;
use std::error::Error;
use std::ffi::OsString;
use std::fs;
use std::io::Write;
use std::path::Path;

use lvdt::firmware::MidpointProfile;
use lvdt::measurement::{
    InputCalibration,
    InputChannel,
    MidpointInputs,
    MidpointNormalization,
    PeakVolts,
    PhaseCalibration,
    Polarity,
    Radians,
    RmsVolts,
    SignalLimits,
    VoltsPerAdcCount,
};
use lvdt::pga::PgaGain;

pub const USAGE: &str = "Использование: lvdt midpoint-profile <файл-измерений>\n\
                         Выводит Rust-функцию для src/readout_config.rs. Формат в docs/BENCH_PROFILE.md.";

struct BenchInput {
    channel:    InputChannel,
    scale:      VoltsPerAdcCount,
    polarity:   Polarity,
    pga_scales: [VoltsPerAdcCount; 6],
    pga_phases: [Radians; 6],
}

struct BenchProfile {
    a: BenchInput,
    b: BenchInput,
    signal_channel: InputChannel,
    output_polarity: Polarity,
    normalization: MidpointNormalization,
    positive_phase: Radians,
    signal_residual: RmsVolts,
    reference_residual: RmsVolts,
    reference_minimum: PeakVolts,
}

pub fn run(args: &[OsString], out: &mut impl Write) -> Result<(), Box<dyn Error>> {
    match args {
        [option] if option == "--help" => writeln!(out, "{USAGE}")?,
        [path] => read_measurements(Path::new(path))?.write_rust(out)?,
        _ => return Err(USAGE.into()),
    }
    out.flush()?;
    Ok(())
}

pub fn load(path: &Path) -> Result<MidpointProfile, Box<dyn Error>> {
    Ok(read_measurements(path)?.build())
}

fn read_measurements(path: &Path) -> Result<BenchProfile, String> {
    fs::read_to_string(path)
        .map_err(|error| error.to_string())
        .and_then(|text| BenchProfile::parse(&text))
        .map_err(|error| format!("{}: {error}", path.display()))
}

struct Fields<'a>(BTreeMap<&'a str, &'a str>);

impl<'a> Fields<'a> {
    fn parse(text: &'a str) -> Result<Self, String> {
        let mut fields = BTreeMap::new();
        for (index, line) in text.lines().enumerate() {
            let line = line.split_once('#').map_or(line, |(value, _)| value).trim();
            if line.is_empty() {
                continue;
            }
            let (key, value) = line
                .split_once('=')
                .ok_or_else(|| format!("строка {}: ожидается поле = значение", index + 1))?;
            let key = key.trim();
            if key.is_empty() {
                return Err(format!("строка {}: отсутствует имя поля", index + 1));
            }
            if fields.insert(key, value.trim()).is_some() {
                return Err(format!("строка {}: поле {key} повторяется", index + 1));
            }
        }
        Ok(Self(fields))
    }

    fn value(&mut self, key: &str) -> Result<&'a str, String> {
        match self.0.remove(key) {
            Some(value) if !value.is_empty() => Ok(value),
            _ => Err(format!("не заполнено поле {key}")),
        }
    }

    fn choice<T: Copy>(&mut self, key: &str, choices: &[(&str, T)]) -> Result<T, String> {
        let value = self.value(key)?;
        choices
            .iter()
            .find(|(label, _)| *label == value)
            .map(|(_, choice)| *choice)
            .ok_or_else(|| format!("поле {key}: недопустимое значение {value:?}"))
    }

    fn polarity(&mut self, key: &str) -> Result<Polarity, String> {
        self.choice(
            key,
            &[("normal", Polarity::Normal), ("inverted", Polarity::Inverted)],
        )
    }

    fn number(&mut self, key: &str) -> Result<f32, String> {
        let value = self.value(key)?;
        value
            .parse::<f32>()
            .ok()
            .filter(|value| value.is_finite())
            .ok_or_else(|| format!("поле {key}: ожидается конечное число, получено {value:?}"))
    }

    fn positive(&mut self, key: &str) -> Result<f32, String> {
        let value = self.number(key)?;
        if value <= 0.0 {
            return Err(format!("поле {key}: ожидается число больше нуля"));
        }
        Ok(value)
    }

    fn residual(&mut self, key: &str) -> Result<RmsVolts, String> {
        let value = self.number(key)?;
        if value < 0.0 {
            return Err(format!("поле {key}: ожидается число не меньше нуля"));
        }
        Ok(RmsVolts(value))
    }
}

impl BenchInput {
    fn parse(fields: &mut Fields, name: &str, channel: InputChannel) -> Result<Self, String> {
        let scale_key = format!("{name}.volts_per_count");
        let scale = VoltsPerAdcCount(fields.positive(&scale_key)?);
        let polarity = fields.polarity(&format!("{name}.polarity"))?;
        let mut pga_scales = [scale; 6];
        let mut pga_phases = [Radians(0.0); 6];
        for (index, gain) in PgaGain::ALL.into_iter().enumerate() {
            let nominal = gain.as_num();
            let gain_key = format!("{name}.pga.{nominal}.gain");
            let actual = fields.positive(&gain_key)?;
            let corrected = (f64::from(scale.0) * f64::from(nominal) / f64::from(actual)) as f32;
            if !corrected.is_finite() || corrected / f32::from(nominal) == 0.0 {
                return Err(format!(
                    "поля {scale_key} и {gain_key}: масштаб вне диапазона f32"
                ));
            }
            pga_scales[index] = VoltsPerAdcCount(corrected);
            pga_phases[index] = Radians(fields.number(&format!("{name}.pga.{nominal}.phase_rad"))?);
        }
        Ok(Self {
            channel,
            scale,
            polarity,
            pga_scales,
            pga_phases,
        })
    }

    fn calibration(&self) -> InputCalibration {
        InputCalibration::new(self.channel, self.scale, self.polarity).unwrap()
    }
}

impl BenchProfile {
    fn parse(text: &str) -> Result<Self, String> {
        let mut fields = Fields::parse(text)?;
        fields.choice("format", &[("lvdt-midpoint-v1", ())])?;
        let profile = Self {
            signal_channel: fields.choice(
                "signal_channel",
                &[("A", InputChannel::A), ("B", InputChannel::B)],
            )?,
            output_polarity: fields.polarity("output_polarity")?,
            normalization: fields.choice(
                "normalization",
                &[
                    ("peak_volts", MidpointNormalization::InputPeakVolts),
                    ("reference_ratio", MidpointNormalization::ReferencePeakRatio),
                ],
            )?,
            positive_phase: Radians(fields.number("positive_phase_rad")?),
            signal_residual: fields.residual("signal.max_residual_rms_v")?,
            reference_residual: fields.residual("reference.max_residual_rms_v")?,
            reference_minimum: PeakVolts(fields.positive("reference.min_peak_v")?),
            a: BenchInput::parse(&mut fields, "a", InputChannel::A)?,
            b: BenchInput::parse(&mut fields, "b", InputChannel::B)?,
        };
        if let Some((&key, _)) = fields.0.first_key_value() {
            return Err(format!("неизвестное поле {key}"));
        }
        Ok(profile)
    }

    fn roles(&self) -> (&BenchInput, &BenchInput) {
        match self.signal_channel {
            InputChannel::A => (&self.a, &self.b),
            InputChannel::B => (&self.b, &self.a),
        }
    }

    fn phases(&self) -> impl Iterator<Item = (PgaGain, PgaGain, Radians)> + '_ {
        PgaGain::ALL.into_iter().flat_map(move |a| {
            PgaGain::ALL.into_iter().map(move |b| {
                let a_phase = self.a.pga_phases[a.as_bits() as usize];
                let b_phase = self.b.pga_phases[b.as_bits() as usize];
                let (signal, reference) = match self.signal_channel {
                    InputChannel::A => (a_phase, b_phase),
                    InputChannel::B => (b_phase, a_phase),
                };
                // Limit the phase passed to the f32 rotation and avoid overflow
                // while combining independently measured angles.
                let wrap = |phase: Radians| f64::from(phase.0) % std::f64::consts::TAU;
                let phase =
                    (wrap(self.positive_phase) + wrap(signal) - wrap(reference)) % std::f64::consts::TAU;
                (a, b, Radians(phase as f32))
            })
        })
    }

    fn build(&self) -> MidpointProfile {
        let (signal, reference) = self.roles();
        let limits = SignalLimits::new(self.reference_minimum, self.reference_residual).unwrap();
        let inputs = MidpointInputs::new(
            signal.calibration(),
            reference.calibration(),
            self.signal_residual,
            limits,
        )
        .unwrap();
        let mut profile = MidpointProfile::new(inputs, self.normalization, self.output_polarity);
        profile
            .set_pga_scales(self.a.pga_scales, self.b.pga_scales)
            .unwrap();
        for (a, b, phase) in self.phases() {
            profile.set_phase(a, b, PhaseCalibration::new(phase).unwrap());
        }
        profile
    }

    fn write_rust(&self, out: &mut impl Write) -> std::io::Result<()> {
        let (signal, reference) = self.roles();
        writeln!(out, "// Сгенерировано командой lvdt midpoint-profile.")?;
        // Types come through the `firmware`, `measurement` and `pga` modules
        // imported by the including module: `crate::` in
        // src/readout_config.rs, `lvdt::` in a host test.
        writeln!(
            out,
            "pub fn midpoint_profile() -> Option<firmware::MidpointProfile> {{"
        )?;
        writeln!(out, "    use firmware::MidpointProfile;")?;
        writeln!(
            out,
            "    use measurement::{{InputCalibration, InputChannel, MidpointInputs, MidpointNormalization, PeakVolts, PhaseCalibration, Polarity, Radians, RmsVolts, SignalLimits, VoltsPerAdcCount}};"
        )?;
        writeln!(out, "    use pga::PgaGain;")?;
        for (role, input) in [("signal", signal), ("reference", reference)] {
            writeln!(
                out,
                "    let {role} = InputCalibration::new(InputChannel::{:?}, VoltsPerAdcCount({:?}), Polarity::{:?}).unwrap();",
                input.channel, input.scale.0, input.polarity,
            )?;
        }
        writeln!(
            out,
            "    let limits = SignalLimits::new(PeakVolts({:?}), RmsVolts({:?})).unwrap();",
            self.reference_minimum.0, self.reference_residual.0
        )?;
        writeln!(
            out,
            "    let inputs = MidpointInputs::new(signal, reference, RmsVolts({:?}), limits).unwrap();",
            self.signal_residual.0
        )?;
        writeln!(
            out,
            "    let mut profile = MidpointProfile::new(inputs, MidpointNormalization::{:?}, Polarity::{:?});",
            self.normalization, self.output_polarity
        )?;
        writeln!(out, "    profile.set_pga_scales(")?;
        for input in [&self.a, &self.b] {
            writeln!(
                out,
                "        {:?}.map(VoltsPerAdcCount),",
                input.pga_scales.map(|scale| scale.0)
            )?;
        }
        writeln!(out, "    ).unwrap();")?;
        for (a, b, phase) in self.phases() {
            writeln!(
                out,
                "    profile.set_phase(PgaGain::{a:?}, PgaGain::{b:?}, PhaseCalibration::new(Radians({:?})).unwrap());",
                phase.0
            )?;
        }
        writeln!(out, "    Some(profile)\n}}")
    }
}
