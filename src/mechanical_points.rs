//! Mechanical calibration table from a bench recording of stationary plateaus.
//!
//! The bench holds the core at independently measured coordinates. A plateau
//! file names each coordinate, the approach direction and the recorded blocks
//! during which the core stood still. Every complete window inside those
//! blocks is a settled readout; their mean becomes one table point.

use std::error::Error;
use std::ffi::OsString;
use std::fs::{
    self,
    File,
};
use std::io::Write;
use std::path::Path;

use lvdt::firmware::SMOOTHING_BLOCKS;

use crate::adc_replay::{
    BlockNumber,
    ReplayEvent,
    ReplayMode,
    open_recording,
    parse_recording,
    replay_events,
};
use crate::mechanical::{
    Axis,
    Calibration,
    ElectricalValue,
    Micrometers,
};

pub const USAGE: &str = "Использование: lvdt mechanical-points <separate|midpoint|midpoint-synthetic> [калибровка] \
                         --plateaus <файл-площадок> --max-spread <отсчёт> <gain-a gain-b|--block-gains> <запись.adc|-> \
                         <новая-таблица.txt>\n\
                         Калибровка задаётся как в adc-replay. Формат площадок в docs/MECHANICAL.md.";

const PLATEAU_HEADER: &str = "lvdt-plateaus-v1";

#[derive(Clone, Copy, PartialEq, Eq)]
enum Approach {
    Up,
    Down,
}

impl Approach {
    fn name(self) -> &'static str {
        match self {
            Self::Up => "up",
            Self::Down => "down",
        }
    }
}

/// `Fit` plateaus form the table; `Check` plateaus only test it.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Role {
    Fit,
    Check,
}

impl Role {
    fn name(self) -> &'static str {
        match self {
            Self::Fit => "fit",
            Self::Check => "check",
        }
    }
}

struct Plateau {
    line:     usize,
    position: Micrometers,
    approach: Approach,
    first:    BlockNumber,
    last:     BlockNumber,
    role:     Role,
}

impl Plateau {
    fn describe(&self) -> String {
        format!(
            "строка {}: площадка {} мкм {}",
            self.line,
            self.position.0,
            self.approach.name()
        )
    }
}

/// Plateaus sorted by block, pairwise disjoint, each at least one window long.
struct PlateauPlan {
    /// `degree=N` from the header, copied into the table header and checked
    /// by `Calibration::parse`.
    degree:   Option<String>,
    plateaus: Vec<Plateau>,
}

impl PlateauPlan {
    fn load(path: &Path) -> Result<Self, Box<dyn Error>> {
        let result = fs::read_to_string(path)
            .map_err(|error| error.to_string())
            .and_then(|input| Self::parse(&input));
        result.map_err(|error| format!("{}: {error}", path.display()).into())
    }

    fn parse(input: &str) -> Result<Self, String> {
        let mut lines = input.lines().enumerate().filter_map(|(index, line)| {
            let line = line.split('#').next().unwrap().trim();
            (!line.is_empty()).then_some((index + 1, line))
        });
        let header: Vec<_> = lines
            .next()
            .map_or(Vec::new(), |(_, line)| line.split_whitespace().collect());
        let degree = match header[..] {
            [PLATEAU_HEADER] => None,
            [PLATEAU_HEADER, field] if field.starts_with("degree=") => Some(field.to_owned()),
            [PLATEAU_HEADER, ..] => {
                return Err(format!("в заголовке {PLATEAU_HEADER} допустимо только degree=N"));
            }
            _ => return Err(format!("ожидался заголовок {PLATEAU_HEADER}")),
        };
        let mut plateaus = Vec::new();
        for (line, text) in lines {
            let fields: Vec<_> = text.split_whitespace().collect();
            let [position, approach, first, last, role] = fields[..] else {
                return Err(format!(
                    "строка {line}: нужны координата в мкм, up|down, первый и последний блок, fit|check"
                ));
            };
            let position = position
                .parse::<f64>()
                .ok()
                .filter(|x| x.is_finite())
                .ok_or(format!("строка {line}: координата должна быть конечным числом"))?;
            let approach = match approach {
                "up" => Approach::Up,
                "down" => Approach::Down,
                _ => return Err(format!("строка {line}: направление подхода up или down")),
            };
            let block = |text: &str| {
                text.parse::<u32>()
                    .ok()
                    .filter(|&number| number >= 1)
                    .map(BlockNumber)
                    .ok_or(format!("строка {line}: номер блока — целое число от 1"))
            };
            let (first, last) = (block(first)?, block(last)?);
            let role = match role {
                "fit" => Role::Fit,
                "check" => Role::Check,
                _ => return Err(format!("строка {line}: роль площадки fit или check")),
            };
            // A settled readout needs one whole window inside the plateau.
            if last.0 < first.0 || last.0 - first.0 + 1 < SMOOTHING_BLOCKS {
                return Err(format!(
                    "строка {line}: площадка {}–{} короче окна из {SMOOTHING_BLOCKS} блоков",
                    first.0, last.0
                ));
            }
            plateaus.push(Plateau {
                line,
                position: Micrometers(position),
                approach,
                first,
                last,
                role,
            });
        }
        if plateaus.is_empty() {
            return Err("нет площадок".into());
        }
        plateaus.sort_by_key(|p| p.first);
        for pair in plateaus.windows(2) {
            if pair[1].first <= pair[0].last {
                return Err(format!(
                    "площадки на строках {} и {} пересекаются по блокам",
                    pair[0].line, pair[1].line
                ));
            }
        }
        for (index, a) in plateaus.iter().enumerate() {
            if let Some(b) = plateaus[index + 1..]
                .iter()
                .find(|b| b.position == a.position && b.approach == a.approach)
            {
                return Err(format!(
                    "строки {} и {}: повтор координаты {} мкм с подходом {}",
                    a.line,
                    b.line,
                    a.position.0,
                    a.approach.name()
                ));
            }
        }
        Ok(Self { degree, plateaus })
    }
}

/// Settled readouts of one plateau.
#[derive(Default)]
struct Collected {
    values:  Vec<f64>,
    /// Windows inside the plateau without an electrical readout.
    invalid: usize,
    /// Missing blocks that fall inside the plateau.
    gap:     Option<[BlockNumber; 2]>,
}

/// Per-plateau mean of settled readouts.
struct Summary {
    mean:    ElectricalValue,
    /// max − min of the settled readouts.
    spread:  f64,
    frames:  usize,
    invalid: usize,
}

struct Collector<'a> {
    plateaus:  &'a [Plateau],
    collected: Vec<Collected>,
}

impl<'a> Collector<'a> {
    fn new(plateaus: &'a [Plateau]) -> Self {
        Self {
            plateaus,
            collected: plateaus.iter().map(|_| Collected::default()).collect(),
        }
    }

    /// A window ending at `block` belongs to the plateau that holds all of
    /// its blocks. Windows that straddle a plateau edge saw the core move.
    fn frame(&mut self, block: BlockNumber, value: Option<ElectricalValue>) {
        let start = block.0 + 1 - SMOOTHING_BLOCKS;
        let Some(index) = self
            .plateaus
            .iter()
            .position(|p| p.first.0 <= start && block <= p.last)
        else {
            return;
        };
        let collected = &mut self.collected[index];
        match value {
            Some(value) => collected.values.push(value.0),
            None => collected.invalid += 1,
        }
    }

    fn gap(&mut self, first: BlockNumber, last: BlockNumber) {
        for (plateau, collected) in self.plateaus.iter().zip(&mut self.collected) {
            if first <= plateau.last && plateau.first <= last && collected.gap.is_none() {
                collected.gap = Some([first.max(plateau.first), last.min(plateau.last)]);
            }
        }
    }

    /// Fails with every plateau that has a gap, no valid window or a spread
    /// above `max_spread`.
    fn finish(self, max_spread: f64) -> Result<Vec<Summary>, String> {
        let mut failures = Vec::new();
        let mut summaries = Vec::new();
        for (plateau, collected) in self.plateaus.iter().zip(self.collected) {
            if let Some([first, last]) = collected.gap {
                failures.push(format!(
                    "{}: разрыв записи внутри площадки, нет блоков {}–{}",
                    plateau.describe(),
                    first.0,
                    last.0
                ));
                continue;
            }
            if collected.values.is_empty() {
                failures.push(format!(
                    "{}: нет валидного кадра в блоках {}–{} (кадров с отказом {})",
                    plateau.describe(),
                    plateau.first.0,
                    plateau.last.0,
                    collected.invalid
                ));
                continue;
            }
            let values = &collected.values;
            let low = values.iter().copied().fold(f64::INFINITY, f64::min);
            let high = values.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let spread = high - low;
            if spread > max_spread {
                failures.push(format!(
                    "{}: разброс {spread:.6} по {} кадрам выше --max-spread {max_spread}",
                    plateau.describe(),
                    values.len()
                ));
                continue;
            }
            summaries.push(Summary {
                mean: ElectricalValue(values.iter().sum::<f64>() / values.len() as f64),
                spread,
                frames: values.len(),
                invalid: collected.invalid,
            });
        }
        if failures.is_empty() {
            Ok(summaries)
        } else {
            Err(failures.join("\n"))
        }
    }
}

/// Table text in the `lvdt-mechanical-v1` format. Means are printed with
/// six decimals like `adc-replay` frames, so a plateau of one window gives
/// the line that would be copied from the replay by hand.
fn table(axis: Axis, plan: &PlateauPlan, summaries: &[Summary]) -> String {
    let mut text = format!("lvdt-mechanical-v1 {}", axis.name());
    if let Some(degree) = &plan.degree {
        text.push(' ');
        text.push_str(degree);
    }
    text.push_str("\n# mechanical-points: среднее установившихся окон площадок fit\n");
    for (plateau, summary) in plan.plateaus.iter().zip(summaries) {
        if plateau.role == Role::Fit {
            text.push_str(&format!("{} {:.6}\n", plateau.position.0, summary.mean.0));
        }
    }
    text
}

fn write_report(
    mut out: impl Write,
    plan: &PlateauPlan,
    summaries: &[Summary],
    calibration: &Calibration,
) -> std::io::Result<()> {
    let readings: Vec<_> = summaries.iter().map(|s| calibration.reading(s.mean)).collect();
    for ((plateau, summary), reading) in plan.plateaus.iter().zip(summaries).zip(&readings) {
        write!(
            out,
            "plateau position_um={} approach={} role={} blocks={}-{} frames={} invalid={} mean={:+.6} spread={:.6} \
             spread_um={:.6}",
            plateau.position.0,
            plateau.approach.name(),
            plateau.role.name(),
            plateau.first.0,
            plateau.last.0,
            summary.frames,
            summary.invalid,
            summary.mean.0,
            summary.spread,
            // Spread over the local slope: the travel it would take to explain it.
            summary.spread / calibration.slope(plateau.position).0.abs(),
        )?;
        match reading {
            Some(x) => {
                writeln!(
                    out,
                    " reading_um={:+.6} error_um={:+.6}",
                    x.0,
                    x.0 - plateau.position.0
                )?
            }
            None => writeln!(out, " reading=OutsideCalibration")?,
        }
    }
    calibration.write_summary(&mut out)?;

    // The model does not produce a two-way difference; only the bench does.
    let reading_at = |position: Micrometers, approach| {
        plan.plateaus
            .iter()
            .position(|p| p.position == position && p.approach == approach)
            .map(|index| readings[index])
    };
    let mut both: Vec<_> = plan
        .plateaus
        .iter()
        .filter(|p| p.approach == Approach::Up && reading_at(p.position, Approach::Down).is_some())
        .map(|p| p.position)
        .collect();
    both.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut worst: Option<f64> = None;
    for position in &both {
        let up = reading_at(*position, Approach::Up).unwrap();
        let down = reading_at(*position, Approach::Down).unwrap();
        write!(out, "approach position_um={}", position.0)?;
        match (up, down) {
            (Some(up), Some(down)) => {
                let difference = up.0 - down.0;
                worst = Some(worst.unwrap_or(0.).max(difference.abs()));
                writeln!(
                    out,
                    " up_um={:+.6} down_um={:+.6} up_minus_down_um={difference:+.6}",
                    up.0, down.0
                )?;
            }
            _ => writeln!(out, " up_minus_down=OutsideCalibration")?,
        }
    }
    if !both.is_empty() {
        write!(out, "approach_summary coordinates={}", both.len())?;
        match worst {
            Some(worst) => writeln!(out, " max_abs_up_minus_down_um={worst:.6}")?,
            None => writeln!(out, " max_abs_up_minus_down=OutsideCalibration")?,
        }
    }
    Ok(())
}

pub fn run(args: &[OsString], out: &mut impl Write) -> Result<(), Box<dyn Error>> {
    if args == ["--help"] {
        writeln!(out, "{USAGE}")?;
        return Ok(());
    }
    let (mode, rest) = ReplayMode::parse(args, USAGE)?;
    if mode.has_mechanical() {
        return Err("--mechanical не применяется: команда сама строит таблицу точек".into());
    }
    let axis = mode
        .axis()
        .ok_or("mechanical-points требует электрического профиля для midpoint")?;
    let [plateaus_option, plan_path, spread_option, max_spread, rest @ ..] = rest else {
        return Err(USAGE.into());
    };
    if plateaus_option != "--plateaus" || spread_option != "--max-spread" {
        return Err(USAGE.into());
    }
    let max_spread = max_spread
        .to_str()
        .and_then(|value| value.parse::<f64>().ok())
        .filter(|value| value.is_finite() && *value >= 0.)
        .ok_or("--max-spread требует конечного неотрицательного числа")?;
    let [recording @ .., table_path] = rest else {
        return Err(USAGE.into());
    };
    let (gains, source) = parse_recording(recording, USAGE)?;
    let plan = PlateauPlan::load(Path::new(plan_path))?;

    let (readout, profile) = mode.into_readout();
    let mut collector = Collector::new(&plan.plateaus);
    let any_block = replay_events(open_recording(source)?, readout, profile, gains, |event| {
        match event {
            ReplayEvent::Frame(block, frame) => {
                let value = frame.reading.ok().map(|reading| {
                    let (frame_axis, value) = Axis::response(reading.electrical);
                    assert!(frame_axis == axis, "ось задана режимом воспроизведения");
                    value
                });
                collector.frame(block, value);
            }
            ReplayEvent::Gap {
                first_missing,
                last_missing,
            } => collector.gap(first_missing, last_missing),
        }
        Ok(())
    })
    .map_err(|error| format!("{}: {error}", Path::new(source).display()))?;
    if !any_block {
        return Err(format!("{}: запись пуста", Path::new(source).display()).into());
    }
    let summaries = collector.finish(max_spread)?;

    let text = table(axis, &plan, &summaries);
    let table_path = Path::new(table_path);
    let table_error = |error: String| format!("{}: {error}", table_path.display());
    File::options()
        .write(true)
        .create_new(true)
        .open(table_path)
        .and_then(|mut file| file.write_all(text.as_bytes()))
        .map_err(|error| table_error(error.to_string()))?;
    let calibration = Calibration::parse(&text).map_err(table_error)?;
    write_report(&mut *out, &plan, &summaries, &calibration)?;
    out.flush()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use lvdt::firmware::SMOOTHING_BLOCKS;

    use super::{
        BlockNumber,
        Collector,
        ElectricalValue,
        PlateauPlan,
    };

    const PLAN: &str = "lvdt-plateaus-v1 degree=3\n\
                        # x approach first last role\n\
                        -10 up 1 200 fit\n\
                        10 up 201 400 check # adjacent plateau\n";

    #[test]
    fn plan_rejects_short_overlapping_duplicate_and_malformed_plateaus() {
        let window = SMOOTHING_BLOCKS;
        for (body, message) in [
            ("", "нет площадок"),
            (&format!("0 up 1 {} fit", window - 1) as &str, "короче окна"),
            ("0 up 10 9 fit", "короче окна"),
            ("0 up 0 100 fit", "номер блока"),
            ("0 left 1 100 fit", "up или down"),
            ("0 up 1 100 keep", "fit или check"),
            ("inf up 1 100 fit", "конечным числом"),
            ("0 up 1 100", "нужны координата"),
            ("0 up 1 100 fit\n5 down 100 200 fit", "пересекаются"),
            ("0 up 101 200 check\n0 up 1 100 fit", "повтор координаты 0"),
        ] {
            let error = PlateauPlan::parse(&format!("lvdt-plateaus-v1\n{body}"))
                .err()
                .unwrap();
            assert!(error.contains(message), "{body}: {error}");
        }
        assert!(
            PlateauPlan::parse("lvdt-plateaus-v1 cubic\n0 up 1 100 fit")
                .err()
                .unwrap()
                .contains("degree=N")
        );
        assert!(
            PlateauPlan::parse("0 up 1 100 fit")
                .err()
                .unwrap()
                .contains("заголовок")
        );
        // One coordinate in both directions is a two-way pair, not a repeat.
        let plan = PlateauPlan::parse("lvdt-plateaus-v1\n0 down 101 200 check\n0 up 1 100 fit").unwrap();
        assert_eq!(plan.plateaus[0].first, BlockNumber(1));
    }

    #[test]
    fn windows_inside_plateaus_average_and_edge_windows_are_ignored() {
        let plan = PlateauPlan::parse(PLAN).unwrap();
        assert_eq!(plan.degree.as_deref(), Some("degree=3"));
        let mut collector = Collector::new(&plan.plateaus);
        let window = SMOOTHING_BLOCKS;
        // Ends at the first block that completes a window inside plateau 1.
        collector.frame(BlockNumber(window), Some(ElectricalValue(1.)));
        collector.frame(BlockNumber(window + 100), Some(ElectricalValue(3.)));
        collector.frame(BlockNumber(window + 120), None);
        // Starts in plateau 1 and ends in plateau 2: the core moved.
        collector.frame(BlockNumber(230), Some(ElectricalValue(100.)));
        collector.frame(BlockNumber(200 + window), Some(ElectricalValue(-2.)));
        collector.frame(BlockNumber(400), Some(ElectricalValue(-2.5)));
        // Outside every plateau.
        collector.frame(BlockNumber(500), Some(ElectricalValue(7.)));
        let summaries = collector.finish(2.).unwrap();
        assert_eq!((summaries[0].mean.0, summaries[0].spread), (2., 2.));
        assert_eq!((summaries[0].frames, summaries[0].invalid), (2, 1));
        assert_eq!((summaries[1].mean.0, summaries[1].frames), (-2.25, 2));
    }

    #[test]
    fn gap_missing_window_and_spread_fail_with_every_plateau() {
        let plan = PlateauPlan::parse(PLAN).unwrap();
        let mut collector = Collector::new(&plan.plateaus);
        collector.frame(BlockNumber(100), Some(ElectricalValue(0.)));
        collector.frame(BlockNumber(180), Some(ElectricalValue(0.5)));
        collector.frame(BlockNumber(330), None);
        let error = collector.finish(0.4).err().unwrap();
        assert!(
            error.contains("строка 3: площадка -10 мкм up: разброс 0.500000 по 2 кадрам"),
            "{error}"
        );
        assert!(
            error.contains(
                "строка 4: площадка 10 мкм up: нет валидного кадра в блоках 201–400 (кадров с отказом 1)"
            ),
            "{error}"
        );

        // A gap between plateaus is harmless, inside one it is not.
        let mut collector = Collector::new(&plan.plateaus);
        collector.gap(BlockNumber(401), BlockNumber(410));
        collector.frame(BlockNumber(100), Some(ElectricalValue(0.)));
        collector.gap(BlockNumber(150), BlockNumber(250));
        collector.frame(BlockNumber(400), Some(ElectricalValue(0.)));
        let error = collector.finish(1.).err().unwrap();
        assert!(
            error
                .contains("строка 3: площадка -10 мкм up: разрыв записи внутри площадки, нет блоков 150–200"),
            "{error}"
        );
        assert!(
            error.contains("строка 4: площадка 10 мкм up: разрыв записи внутри площадки, нет блоков 201–250"),
            "{error}"
        );
    }
}
