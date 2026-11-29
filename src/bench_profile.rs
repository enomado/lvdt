//! Хостовая загрузка измерений входного тракта средней точки.

use std::collections::BTreeMap;
use std::error::Error;
use std::ffi::OsString;
use std::fs;
use std::io::Write;
use std::path::Path;

use lvdt::firmware::MidpointProfile;
use lvdt::iq::ADC_FULL_SCALE;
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

    /// Angle within [−π, π]. A measured phase shift is reported in this
    /// range; a value outside it is a unit error (degrees, a full turn too
    /// many) rather than a phase the stage could have.
    fn angle(&mut self, key: &str) -> Result<Radians, String> {
        let value = self.number(key)?;
        if value.abs() > std::f32::consts::PI {
            return Err(format!("поле {key}: угол {value} рад вне [−π, π]"));
        }
        Ok(Radians(value))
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
            // Neighbouring nominal stages differ by ×2 (×2…×64, RM0440
            // §16.3.5). A gain outside (N/√2, N·√2) is nearer the nominal of
            // a neighbouring stage: the stage was mislabelled or measured on
            // another setting, not off by resistor tolerance. The same bound
            // keeps the stages strictly increasing. The datasheet tolerance
            // of the PGA gain is tighter and is not checked here yet.
            let (low, high) = (
                f64::from(nominal) / std::f64::consts::SQRT_2,
                f64::from(nominal) * std::f64::consts::SQRT_2,
            );
            if !(low < f64::from(actual) && f64::from(actual) < high) {
                return Err(format!(
                    "поле {gain_key}: усиление {actual} вне ({low:.3}, {high:.3}), \
                     ближе к номиналу соседней ступени, чем к ×{nominal}"
                ));
            }
            let corrected = (f64::from(scale.0) * f64::from(nominal) / f64::from(actual)) as f32;
            if !corrected.is_finite() || corrected / f32::from(nominal) == 0.0 {
                return Err(format!(
                    "поля {scale_key} и {gain_key}: масштаб вне диапазона f32"
                ));
            }
            pga_scales[index] = VoltsPerAdcCount(corrected);
            pga_phases[index] = fields.angle(&format!("{name}.pga.{nominal}.phase_rad"))?;
        }
        Ok(Self {
            channel,
            scale,
            polarity,
            pga_scales,
            pga_phases,
        })
    }

    /// Widest span of the input plane, in volts, that the ADC codes
    /// 0…`ADC_FULL_SCALE` cover on any stage. A count of stage N reads
    /// `pga_scales[N] / N = scale / actual` volts, so the stage with the
    /// smallest measured gain spans most.
    fn widest_span(&self) -> f64 {
        PgaGain::ALL
            .into_iter()
            .zip(self.pga_scales)
            .map(|(gain, scale)| f64::from(ADC_FULL_SCALE) * f64::from(scale.0) / f64::from(gain.as_num()))
            .fold(0.0, f64::max)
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
            positive_phase: fields.angle("positive_phase_rad")?,
            signal_residual: fields.residual("signal.max_residual_rms_v")?,
            reference_residual: fields.residual("reference.max_residual_rms_v")?,
            reference_minimum: PeakVolts(fields.positive("reference.min_peak_v")?),
            a: BenchInput::parse(&mut fields, "a", InputChannel::A)?,
            b: BenchInput::parse(&mut fields, "b", InputChannel::B)?,
        };
        if let Some((&key, _)) = fields.0.first_key_value() {
            return Err(format!("неизвестное поле {key}"));
        }
        profile.check_full_scale()?;
        Ok(profile)
    }

    /// Refuse limits the ADC full scale makes meaningless. A sample confined
    /// to a span W deviates from its mean by at most W/2 RMS, and its
    /// fundamental peaks at most at (4/π)·W/2, the square wave between the
    /// rails. A residual limit above W/2 never trips; a reference minimum
    /// above (4/π)·W/2 refuses every window. W is taken on the stage that
    /// spans most, so no PGA choice of the AGC could make the limit work.
    fn check_full_scale(&self) -> Result<(), String> {
        let (signal, reference) = self.roles();
        let half = |input: &BenchInput| input.widest_span() / 2.0;
        for (key, limit, input) in [
            ("signal.max_residual_rms_v", self.signal_residual, signal),
            ("reference.max_residual_rms_v", self.reference_residual, reference),
        ] {
            if f64::from(limit.0) > half(input) {
                return Err(format!(
                    "поле {key}: {} В RMS больше половины шкалы ADC входа {:?} ({:.4} В), \
                     предел не сработает",
                    limit.0,
                    input.channel,
                    half(input)
                ));
            }
        }
        let peak = 4.0 / std::f64::consts::PI * half(reference);
        if f64::from(self.reference_minimum.0) > peak {
            return Err(format!(
                "поле reference.min_peak_v: {} В больше наибольшей основной гармоники \
                 в шкале ADC входа {:?} ({peak:.4} В), опора не пройдёт ни в одном окне",
                self.reference_minimum.0, reference.channel
            ));
        }
        Ok(())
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

#[cfg(test)]
mod tests {
    use super::BenchProfile;

    /// Measurements whose spans are round: on the smallest stage A spans
    /// 4095 · 0.001 / 2.0475 = 2 V and B 4095 · 0.004 / 1.638 = 10 V.
    /// The other stages are 5 % off nominal and span less.
    fn measurements() -> Vec<(String, String)> {
        let mut fields: Vec<(String, String)> = [
            ("format", "lvdt-midpoint-v1"),
            ("signal_channel", "A"),
            ("output_polarity", "normal"),
            ("normalization", "reference_ratio"),
            ("positive_phase_rad", "-0.03"),
            ("signal.max_residual_rms_v", "0.2"),
            ("reference.max_residual_rms_v", "0.04"),
            ("reference.min_peak_v", "0.0001"),
            ("a.volts_per_count", "0.001"),
            ("a.polarity", "normal"),
            ("b.volts_per_count", "0.004"),
            ("b.polarity", "inverted"),
        ]
        .map(|(key, value)| (key.to_owned(), value.to_owned()))
        .into();
        for (name, smallest) in [("a", "2.0475"), ("b", "1.638")] {
            for (index, nominal) in [2, 4, 8, 16, 32, 64].into_iter().enumerate() {
                let gain = if nominal == 2 {
                    smallest.to_owned()
                } else {
                    format!("{}", f64::from(nominal) * 1.05)
                };
                fields.push((format!("{name}.pga.{nominal}.gain"), gain));
                fields.push((
                    format!("{name}.pga.{nominal}.phase_rad"),
                    format!("{}", 0.01 * index as f64),
                ));
            }
        }
        fields
    }

    fn parse_with(changes: &[(&str, &str)]) -> Result<BenchProfile, String> {
        let mut fields = measurements();
        for (key, value) in changes {
            fields.iter_mut().find(|(field, _)| field == key).unwrap().1 = (*value).to_owned();
        }
        let text: String = fields
            .iter()
            .map(|(key, value)| format!("{key} = {value}\n"))
            .collect();
        BenchProfile::parse(&text)
    }

    #[track_caller]
    fn refused(changes: &[(&str, &str)], field: &str, reason: &str) {
        let error = parse_with(changes)
            .err()
            .unwrap_or_else(|| panic!("{changes:?} принят"));
        assert!(
            error.starts_with(&format!("поле {field}: ")) && error.contains(reason),
            "{changes:?}: {error}"
        );
    }

    #[test]
    fn measurements_within_limits_build_a_profile() {
        parse_with(&[]).unwrap().build();
        // Each bound itself is admitted.
        parse_with(&[
            ("a.pga.8.phase_rad", "3.14159265"),
            ("positive_phase_rad", "-3.14159265"),
            ("a.pga.16.gain", "11.32"),
            ("b.pga.16.gain", "22.62"),
            ("signal.max_residual_rms_v", "0.999"),
            ("reference.max_residual_rms_v", "4.99"),
            ("reference.min_peak_v", "6.36"),
        ])
        .unwrap()
        .build();
    }

    #[test]
    fn stage_gain_must_be_nearest_its_own_nominal() {
        // ×3 measured on the ×16 stage: nearer ×2 and ×4.
        refused(
            &[("a.pga.16.gain", "3")],
            "a.pga.16.gain",
            "ближе к номиналу соседней ступени",
        );
        // The bound is N/√2 … N·√2, open on both ends.
        refused(
            &[("b.pga.16.gain", "11.31")],
            "b.pga.16.gain",
            "вне (11.314, 22.627)",
        );
        refused(
            &[("b.pga.16.gain", "22.63")],
            "b.pga.16.gain",
            "вне (11.314, 22.627)",
        );
        // Stages out of order: ×4 and ×8 measured on swapped settings.
        refused(
            &[("a.pga.4.gain", "8.4"), ("a.pga.8.gain", "4.2")],
            "a.pga.4.gain",
            "чем к ×4",
        );
    }

    #[test]
    fn phases_must_lie_within_half_a_turn() {
        refused(
            &[("b.pga.32.phase_rad", "3.1416")],
            "b.pga.32.phase_rad",
            "вне [−π, π]",
        );
        // Degrees instead of radians.
        refused(
            &[("a.pga.2.phase_rad", "-12")],
            "a.pga.2.phase_rad",
            "вне [−π, π]",
        );
        refused(
            &[("positive_phase_rad", "6.2")],
            "positive_phase_rad",
            "вне [−π, π]",
        );
    }

    #[test]
    fn limits_must_be_reachable_within_the_adc_full_scale() {
        // The signal A spans 2 V on ×2: a residual above 1 V RMS cannot occur.
        refused(
            &[("signal.max_residual_rms_v", "1.001")],
            "signal.max_residual_rms_v",
            "больше половины шкалы ADC входа A (1.0000 В)",
        );
        // The reference B spans 10 V: residual up to 5 V RMS, fundamental up
        // to 4/π · 5 = 6.3662 V.
        refused(
            &[("reference.max_residual_rms_v", "5.01")],
            "reference.max_residual_rms_v",
            "входа B (5.0000 В)",
        );
        refused(
            &[("reference.min_peak_v", "6.37")],
            "reference.min_peak_v",
            "входа B (6.3662 В)",
        );
        // The roles follow signal_channel: with B as the signal its 5 V
        // bound applies and A's 1 V one bounds the reference.
        parse_with(&[("signal_channel", "B"), ("signal.max_residual_rms_v", "4.99")]).unwrap();
        refused(
            &[("signal_channel", "B"), ("reference.min_peak_v", "1.28")],
            "reference.min_peak_v",
            "входа A (1.2732 В)",
        );
    }
}
