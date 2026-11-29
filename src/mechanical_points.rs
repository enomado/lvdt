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
use lvdt::mechanical_scale::{
    Axis,
    ElectricalValue,
    Micrometers,
};
use lvdt::usb_cdc::BlockNumber;

use crate::adc_replay::{
    ReplayEvent,
    ReplayMode,
    open_recording,
    parse_recording,
    replay_events,
};
use crate::mechanical::Calibration;

pub const USAGE: &str = "Использование: lvdt mechanical-points <separate|midpoint|midpoint-synthetic> [калибровка] \
                         --plateaus <файл-площадок> --max-spread <отсчёт> [--max-check-error <мкм>] \
                         <gain-a gain-b|--block-gains> <запись.adc|-> <новая-таблица.txt>\n\
                         Черновик файла площадок: lvdt mechanical-points <режим> [калибровка] --find-plateaus \
                         --max-spread <отсчёт> <gain-a gain-b|--block-gains> <запись.adc|->\n\
                         Калибровка задаётся как в adc-replay. Формат площадок в docs/MECHANICAL.md.";

const PLATEAU_HEADER: &str = "lvdt-plateaus-v1";

/// A draft plateau needs this many consecutive steady windows. A single
/// window cannot be told from one that straddles a move between two
/// plateaus and happens to read steady.
const MIN_DRAFT_WINDOWS: usize = 2;

/// Consumer of the windows and gaps of a recording, in block order.
trait WindowSink {
    /// Window of `SMOOTHING_BLOCKS` blocks ending at `block`, with its
    /// readout or None for a window without one.
    fn frame(&mut self, block: BlockNumber, value: Option<ElectricalValue>);
    fn gap(&mut self, first: BlockNumber, last: BlockNumber);
}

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

/// Pass of the bench over the travel, numbered from 1. A plateau line
/// without a cycle column belongs to cycle 1.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
struct Cycle(u32);

struct Plateau {
    line:     usize,
    position: Micrometers,
    approach: Approach,
    first:    BlockNumber,
    last:     BlockNumber,
    role:     Role,
    cycle:    Cycle,
}

impl Plateau {
    fn describe(&self) -> String {
        format!(
            "строка {}: площадка {} мкм {} цикл {}",
            self.line,
            self.position.0,
            self.approach.name(),
            self.cycle.0
        )
    }

    /// Same coordinate and approach: repeats of one point over cycles.
    fn same_point(&self, other: &Self) -> bool {
        self.position == other.position && self.approach == other.approach
    }
}

/// Indices of the plateaus accepted by `keep`, grouped by coordinate and
/// approach. Groups and their members follow the order of `plateaus`.
fn point_groups(plateaus: &[Plateau], keep: impl Fn(&Plateau) -> bool) -> Vec<Vec<usize>> {
    let mut groups: Vec<Vec<usize>> = Vec::new();
    for (index, plateau) in plateaus.iter().enumerate().filter(|(_, p)| keep(p)) {
        match groups
            .iter_mut()
            .find(|group| plateaus[group[0]].same_point(plateau))
        {
            Some(group) => group.push(index),
            None => groups.push(vec![index]),
        }
    }
    groups
}

fn mean(values: impl ExactSizeIterator<Item = f64>) -> f64 {
    let count = values.len();
    assert!(count > 0, "среднее пустой группы");
    values.sum::<f64>() / count as f64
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
            let (position, approach, first, last, role, cycle) = match fields[..] {
                [position, approach, first, last, role] => (position, approach, first, last, role, None),
                [position, approach, first, last, role, cycle] => {
                    (position, approach, first, last, role, Some(cycle))
                }
                _ => {
                    return Err(format!(
                        "строка {line}: нужны координата в мкм, up|down, первый и последний блок, fit|check \
                         и необязательный номер цикла"
                    ));
                }
            };
            let cycle = match cycle {
                None => Cycle(1),
                Some(text) => {
                    text.parse::<u32>()
                        .ok()
                        .filter(|&number| number >= 1)
                        .map(Cycle)
                        .ok_or(format!("строка {line}: номер цикла — целое число от 1"))?
                }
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
                cycle,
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
                .find(|b| b.same_point(a) && b.cycle == a.cycle)
            {
                return Err(format!(
                    "строки {} и {}: повтор координаты {} мкм с подходом {} в цикле {}",
                    a.line,
                    b.line,
                    a.position.0,
                    a.approach.name(),
                    a.cycle.0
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
    /// Smallest and largest settled readout.
    low:     f64,
    high:    f64,
    frames:  usize,
    invalid: usize,
}

impl Summary {
    /// max − min of the settled readouts.
    fn spread(&self) -> f64 {
        self.high - self.low
    }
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
}

impl WindowSink for Collector<'_> {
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
}

impl Collector<'_> {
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
                mean: ElectricalValue(mean(values.iter().copied())),
                low,
                high,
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

/// Run of consecutive valid windows whose readouts stay within the spread
/// limit, with no gap or failed window between them.
struct Segment {
    /// End block of the first window; the segment starts its window earlier.
    first_end: BlockNumber,
    last:      BlockNumber,
    values:    Vec<f64>,
    low:       f64,
    high:      f64,
}

impl Segment {
    fn first(&self) -> BlockNumber {
        BlockNumber(self.first_end.0 + 1 - SMOOTHING_BLOCKS)
    }

    fn mean(&self) -> f64 {
        mean(self.values.iter().copied())
    }
}

/// Finds draft plateaus greedily: a segment grows while max − min of its
/// windows stays within `max_spread`, so a creeping core splits into short
/// segments instead of joining a neighbour.
struct PlateauFinder {
    max_spread: f64,
    current:    Option<Segment>,
    found:      Vec<Segment>,
}

impl PlateauFinder {
    fn new(max_spread: f64) -> Self {
        Self {
            max_spread,
            current: None,
            found: Vec::new(),
        }
    }

    fn close(&mut self) {
        if let Some(segment) = self.current.take() {
            if segment.values.len() >= MIN_DRAFT_WINDOWS {
                self.found.push(segment);
            }
        }
    }

    fn finish(mut self) -> Vec<Segment> {
        self.close();
        self.found
    }
}

impl WindowSink for PlateauFinder {
    fn frame(&mut self, block: BlockNumber, value: Option<ElectricalValue>) {
        let Some(ElectricalValue(value)) = value else {
            self.close();
            return;
        };
        if let Some(segment) = &mut self.current {
            let (low, high) = (segment.low.min(value), segment.high.max(value));
            if high - low <= self.max_spread {
                segment.values.push(value);
                (segment.low, segment.high, segment.last) = (low, high, block);
                return;
            }
            self.close();
        }
        self.current = Some(Segment {
            first_end: block,
            last:      block,
            values:    vec![value],
            low:       value,
            high:      value,
        });
    }

    fn gap(&mut self, _: BlockNumber, _: BlockNumber) {
        self.close();
    }
}

/// Plateau file with placeholders for what only the bench knows. The `?`
/// fields keep the draft from loading until the operator fills them in.
fn write_draft(mut out: impl Write, segments: &[Segment], max_spread: f64) -> std::io::Result<()> {
    writeln!(out, "{PLATEAU_HEADER}")?;
    writeln!(
        out,
        "# Черновик --find-plateaus: не менее {MIN_DRAFT_WINDOWS} окон подряд с разбросом не выше {max_spread}."
    )?;
    writeln!(
        out,
        "# Замените ? координатой в мкм, подходом up|down и ролью fit|check, лишние строки удалите."
    )?;
    for segment in segments {
        writeln!(
            out,
            "? ? {} {} ?  # mean={:+.6} spread={:.6} windows={}",
            segment.first().0,
            segment.last.0,
            segment.mean(),
            segment.high - segment.low,
            segment.values.len()
        )?;
    }
    Ok(())
}

/// Replays the recording into `sink`, keeping the readout of `axis`.
fn observe(
    mode: ReplayMode,
    axis: Axis,
    recording: &[OsString],
    sink: &mut impl WindowSink,
) -> Result<(), Box<dyn Error>> {
    let (gains, source) = parse_recording(recording, USAGE)?;
    let (readout, profile) = mode.into_readout();
    let source = Path::new(source);
    let any_block = replay_events(
        open_recording(source.as_os_str())?,
        readout,
        profile,
        gains,
        |event| {
            match event {
                ReplayEvent::Frame(block, frame) => {
                    let value = frame.reading.ok().map(|reading| {
                        let (frame_axis, value) = Axis::response(reading.electrical);
                        assert!(frame_axis == axis, "ось задана режимом воспроизведения");
                        value
                    });
                    sink.frame(block, value);
                }
                ReplayEvent::Gap {
                    first_missing,
                    last_missing,
                } => sink.gap(first_missing, last_missing),
            }
            Ok(())
        },
    )
    .map_err(|error| format!("{}: {error}", source.display()))?;
    if !any_block {
        return Err(format!("{}: запись пуста", source.display()).into());
    }
    Ok(())
}

/// One table line: the fit plateaus of a coordinate and approach over all
/// cycles.
struct TablePoint {
    position:  Micrometers,
    /// Mean of the cycle means, each cycle weighted alike whatever its
    /// window count. One cycle gives its plateau mean unchanged.
    mean:      f64,
    /// Largest distance of any settled window of any cycle from `mean`, so
    /// the cycle-to-cycle spread counts as well as the spread within one.
    deviation: f64,
}

fn table_points(plan: &PlateauPlan, summaries: &[Summary]) -> Vec<TablePoint> {
    point_groups(&plan.plateaus, |p| p.role == Role::Fit)
        .into_iter()
        .map(|group| {
            let mean = mean(group.iter().map(|&index| summaries[index].mean.0));
            let deviation = group
                .iter()
                .map(|&index| (summaries[index].high - mean).max(mean - summaries[index].low))
                .fold(0., f64::max);
            TablePoint {
                position: plan.plateaus[group[0]].position,
                mean,
                deviation,
            }
        })
        .collect()
}

/// Excess beyond the endpoint means that still covers every settled window
/// of the two outermost fit points: their largest deviation from the table
/// mean plus the 5·10⁻⁷ rounding of the printed mean, rounded up to the
/// printed six decimals with one more unit for the decimal round trip. None
/// if both endpoints read alike in every window of every cycle; the
/// printed-endpoint rule of the calibration then covers the rounding.
fn end_tolerance(points: &[TablePoint]) -> Option<f64> {
    let ends = [
        points.iter().min_by(|a, b| a.position.0.total_cmp(&b.position.0)),
        points.iter().max_by(|a, b| a.position.0.total_cmp(&b.position.0)),
    ];
    let deviation = ends
        .into_iter()
        .flatten()
        .map(|point| point.deviation)
        .fold(0., f64::max);
    (deviation > 0.).then(|| ((deviation + 5e-7) * 1e6).ceil() / 1e6 + 1e-6)
}

/// Table text in the `lvdt-mechanical-v1` format. Means are printed with
/// six decimals like `adc-replay` frames, so a plateau of one window gives
/// the line that would be copied from the replay by hand.
fn table(axis: Axis, plan: &PlateauPlan, summaries: &[Summary]) -> String {
    let points = table_points(plan, summaries);
    let mut text = format!("lvdt-mechanical-v1 {}", axis.name());
    if let Some(degree) = &plan.degree {
        text.push(' ');
        text.push_str(degree);
    }
    if let Some(tolerance) = end_tolerance(&points) {
        text.push_str(&format!(" end_tolerance={tolerance:.6}"));
    }
    text.push_str("\n# mechanical-points: среднее установившихся окон площадок fit по циклам\n");
    for point in &points {
        text.push_str(&format!("{} {:.6}\n", point.position.0, point.mean));
    }
    text
}

/// Outcome of the check plateaus against the table.
struct CheckErrors {
    plateaus:         usize,
    /// Largest |reading − coordinate| over the readable check plateaus,
    /// with the index of its plateau.
    worst:            Option<(f64, usize)>,
    /// Check plateaus within the span of the fit coordinates that do not
    /// read. The table should cover them, so they count as failed checks.
    unread_in_travel: Vec<usize>,
    /// Check plateaus beyond the fit span that do not read, as expected.
    beyond_travel:    usize,
}

impl CheckErrors {
    fn new(plan: &PlateauPlan, readings: &[Option<Micrometers>]) -> Self {
        let fit = plan.plateaus.iter().filter(|p| p.role == Role::Fit);
        let low = fit.clone().map(|p| p.position.0).fold(f64::INFINITY, f64::min);
        let high = fit.map(|p| p.position.0).fold(f64::NEG_INFINITY, f64::max);
        let mut errors = Self {
            plateaus:         0,
            worst:            None,
            unread_in_travel: Vec::new(),
            beyond_travel:    0,
        };
        for (index, plateau) in plan.plateaus.iter().enumerate() {
            if plateau.role != Role::Check {
                continue;
            }
            errors.plateaus += 1;
            match readings[index] {
                Some(reading) => {
                    let error = (reading.0 - plateau.position.0).abs();
                    if errors.worst.is_none_or(|(worst, _)| error > worst) {
                        errors.worst = Some((error, index));
                    }
                }
                None if (low..=high).contains(&plateau.position.0) => errors.unread_in_travel.push(index),
                None => errors.beyond_travel += 1,
            }
        }
        errors
    }

    /// Every check plateau that breaks `limit`, or why the limit cannot be
    /// judged; empty if the checks pass.
    fn failures(
        &self,
        plan: &PlateauPlan,
        readings: &[Option<Micrometers>],
        limit: Micrometers,
    ) -> Vec<String> {
        if self.worst.is_none() && self.unread_in_travel.is_empty() {
            return vec!["нет читаемой контрольной площадки для --max-check-error".into()];
        }
        let mut failures = Vec::new();
        for (index, plateau) in plan.plateaus.iter().enumerate() {
            if plateau.role != Role::Check {
                continue;
            }
            match readings[index] {
                Some(reading) if (reading.0 - plateau.position.0).abs() > limit.0 => {
                    failures.push(format!(
                        "{}: ошибка {:+.6} мкм выше --max-check-error {}",
                        plateau.describe(),
                        reading.0 - plateau.position.0,
                        limit.0
                    ))
                }
                _ => (),
            }
        }
        for &index in &self.unread_in_travel {
            failures.push(format!(
                "{}: вне калибровки внутри хода таблицы",
                plan.plateaus[index].describe()
            ));
        }
        failures
    }
}

/// Mean reading of a group, None if any member does not read.
fn group_reading(group: &[usize], readings: &[Option<Micrometers>]) -> Option<f64> {
    let values: Option<Vec<f64>> = group.iter().map(|&index| readings[index].map(|x| x.0)).collect();
    values.map(|values| mean(values.into_iter()))
}

fn write_report(
    mut out: impl Write,
    plan: &PlateauPlan,
    summaries: &[Summary],
    readings: &[Option<Micrometers>],
    checks: &CheckErrors,
    calibration: &Calibration,
) -> std::io::Result<()> {
    for ((plateau, summary), reading) in plan.plateaus.iter().zip(summaries).zip(readings) {
        write!(
            out,
            "plateau position_um={} approach={} cycle={} role={} blocks={}-{} frames={} invalid={} mean={:+.6} \
             spread={:.6} spread_um={:.6}",
            plateau.position.0,
            plateau.approach.name(),
            plateau.cycle.0,
            plateau.role.name(),
            plateau.first.0,
            plateau.last.0,
            summary.frames,
            summary.invalid,
            summary.mean.0,
            summary.spread(),
            // Spread over the local slope: the travel it would take to explain it.
            summary.spread() / calibration.slope(plateau.position).0.abs(),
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
    write_cycles(&mut out, plan, readings)?;
    write_check_summary(out, plan, checks)
}

/// Largest readable value of a summary and the members that do not read.
/// A summary names both: the largest alone would hide a coordinate that
/// fell outside the calibration, and `OutsideCalibration` alone would hide
/// the ones that read.
#[derive(Default)]
struct Worst {
    value:      Option<f64>,
    unreadable: usize,
}

impl Worst {
    fn read(&mut self, value: f64) {
        self.value = Some(self.value.map_or(value, |worst| worst.max(value)));
    }

    fn write(&self, mut out: impl Write, name: &str) -> std::io::Result<()> {
        match self.value {
            Some(worst) => write!(out, " {name}_um={worst:.6}")?,
            None => write!(out, " {name}=OutsideCalibration")?,
        }
        writeln!(out, " unreadable={}", self.unreadable)
    }
}

/// `repeatability` and `approach` lines with their summaries.
fn write_cycles(
    mut out: impl Write,
    plan: &PlateauPlan,
    readings: &[Option<Micrometers>],
) -> std::io::Result<()> {
    // Every role takes part: a point repeated over cycles shows how well the
    // bench and the transducer return to it, whatever the table does with it.
    let mut groups = point_groups(&plan.plateaus, |_| true);
    groups.sort_by(|a, b| {
        let (a, b) = (&plan.plateaus[a[0]], &plan.plateaus[b[0]]);
        a.position
            .0
            .total_cmp(&b.position.0)
            .then((a.approach == Approach::Down).cmp(&(b.approach == Approach::Down)))
    });
    let repeated: Vec<_> = groups.iter().filter(|group| group.len() >= 2).collect();
    let mut worst_range = Worst::default();
    for group in &repeated {
        let plateau = &plan.plateaus[group[0]];
        write!(
            out,
            "repeatability position_um={} approach={} cycles={}",
            plateau.position.0,
            plateau.approach.name(),
            group.len()
        )?;
        match group_reading(group, readings) {
            Some(mean_reading) => {
                let values = group.iter().map(|&index| readings[index].unwrap().0);
                let low = values.clone().fold(f64::INFINITY, f64::min);
                let high = values.fold(f64::NEG_INFINITY, f64::max);
                worst_range.read(high - low);
                writeln!(out, " mean_um={mean_reading:+.6} range_um={:.6}", high - low)?;
            }
            None => {
                worst_range.unreadable += 1;
                writeln!(out, " range=OutsideCalibration")?;
            }
        }
    }
    if !repeated.is_empty() {
        write!(out, "repeatability_summary points={}", repeated.len())?;
        worst_range.write(&mut out, "max_range")?;
    }

    // The model does not produce a two-way difference; only the bench does.
    // Each side is the mean over its cycles, so a cycle offset common to both
    // passes cancels.
    let group_at = |position: Micrometers, approach| {
        groups.iter().find(|group| {
            let plateau = &plan.plateaus[group[0]];
            plateau.position == position && plateau.approach == approach
        })
    };
    let both: Vec<_> = groups
        .iter()
        .map(|group| &plan.plateaus[group[0]])
        .filter(|p| p.approach == Approach::Up && group_at(p.position, Approach::Down).is_some())
        .map(|p| p.position)
        .collect();
    let mut worst = Worst::default();
    for position in &both {
        let up = group_reading(group_at(*position, Approach::Up).unwrap(), readings);
        let down = group_reading(group_at(*position, Approach::Down).unwrap(), readings);
        write!(out, "approach position_um={}", position.0)?;
        match (up, down) {
            (Some(up), Some(down)) => {
                let difference = up - down;
                worst.read(difference.abs());
                writeln!(
                    out,
                    " up_um={up:+.6} down_um={down:+.6} up_minus_down_um={difference:+.6}"
                )?;
            }
            _ => {
                worst.unreadable += 1;
                writeln!(out, " up_minus_down=OutsideCalibration")?;
            }
        }
    }
    if !both.is_empty() {
        write!(out, "approach_summary coordinates={}", both.len())?;
        worst.write(&mut out, "max_abs_up_minus_down")?;
    }
    Ok(())
}

fn write_check_summary(mut out: impl Write, plan: &PlateauPlan, checks: &CheckErrors) -> std::io::Result<()> {
    if checks.plateaus > 0 {
        write!(out, "check_summary plateaus={}", checks.plateaus)?;
        match checks.worst {
            Some((error, index)) => {
                let plateau = &plan.plateaus[index];
                write!(
                    out,
                    " max_abs_error_um={error:.6} at_position_um={} at_approach={} at_cycle={}",
                    plateau.position.0,
                    plateau.approach.name(),
                    plateau.cycle.0
                )?
            }
            None => write!(out, " max_abs_error=OutsideCalibration")?,
        }
        writeln!(
            out,
            " unread_in_travel={} beyond_travel={}",
            checks.unread_in_travel.len(),
            checks.beyond_travel
        )?;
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
    let (plan_path, rest) = match rest {
        [option, rest @ ..] if option == "--find-plateaus" => (None, rest),
        [option, path, rest @ ..] if option == "--plateaus" => (Some(path), rest),
        _ => return Err(USAGE.into()),
    };
    let [spread_option, max_spread, rest @ ..] = rest else {
        return Err(USAGE.into());
    };
    if spread_option != "--max-spread" {
        return Err(USAGE.into());
    }
    let max_spread = max_spread
        .to_str()
        .and_then(|value| value.parse::<f64>().ok())
        .filter(|value| value.is_finite() && *value >= 0.)
        .ok_or("--max-spread требует конечного неотрицательного числа")?;
    let (max_check_error, rest) = match rest {
        [option, limit, rest @ ..] if option == "--max-check-error" => {
            if plan_path.is_none() {
                return Err("--max-check-error проверяет таблицу и не применяется к --find-plateaus".into());
            }
            let limit = limit
                .to_str()
                .and_then(|value| value.parse::<f64>().ok())
                .filter(|value| value.is_finite() && *value >= 0.)
                .ok_or("--max-check-error требует конечного неотрицательного числа мкм")?;
            (Some(Micrometers(limit)), rest)
        }
        _ => (None, rest),
    };

    let Some(plan_path) = plan_path else {
        let mut finder = PlateauFinder::new(max_spread);
        observe(mode, axis, rest, &mut finder)?;
        let segments = finder.finish();
        if segments.is_empty() {
            return Err(format!(
                "в записи нет {MIN_DRAFT_WINDOWS} окон подряд с разбросом не выше {max_spread}"
            )
            .into());
        }
        write_draft(&mut *out, &segments, max_spread)?;
        out.flush()?;
        return Ok(());
    };
    let [recording @ .., table_path] = rest else {
        return Err(USAGE.into());
    };
    let plan = PlateauPlan::load(Path::new(plan_path))?;
    let mut collector = Collector::new(&plan.plateaus);
    observe(mode, axis, recording, &mut collector)?;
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
    let readings: Vec<_> = summaries.iter().map(|s| calibration.reading(s.mean)).collect();
    let checks = CheckErrors::new(&plan, &readings);
    write_report(&mut *out, &plan, &summaries, &readings, &checks, &calibration)?;
    out.flush()?;
    // The table and the report stay, so a failed check can be examined.
    if let Some(limit) = max_check_error {
        let failures = checks.failures(&plan, &readings, limit);
        if !failures.is_empty() {
            return Err(format!(
                "{}\nтаблица записана в {}",
                failures.join("\n"),
                table_path.display()
            )
            .into());
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use lvdt::firmware::SMOOTHING_BLOCKS;

    use super::{
        Axis,
        BlockNumber,
        CheckErrors,
        Collector,
        Cycle,
        ElectricalValue,
        Micrometers,
        PlateauFinder,
        PlateauPlan,
        Summary,
        WindowSink,
        table,
        table_points,
        write_cycles,
    };

    /// Both summaries take the largest over the members that read and
    /// count the rest; with none readable the value is `OutsideCalibration`.
    #[test]
    fn cycle_summaries_take_the_readable_and_count_the_rest() {
        let plan = PlateauPlan::parse(
            "lvdt-plateaus-v1\n\
             0 up 1 100 fit 1\n\
             0 up 101 200 fit 2\n\
             10 up 201 300 fit 1\n\
             10 up 301 400 fit 2\n\
             0 down 401 500 check 1\n\
             10 down 501 600 check 1\n",
        )
        .unwrap();
        let summaries = |readings: [Option<f64>; 6]| {
            let readings = readings.map(|x| x.map(Micrometers));
            let mut out = Vec::new();
            write_cycles(&mut out, &plan, &readings).unwrap();
            String::from_utf8(out)
                .unwrap()
                .lines()
                .filter(|line| line.contains("_summary "))
                .map(str::to_owned)
                .collect::<Vec<_>>()
        };
        // The second cycle of 10 µm up falls outside: its range and its
        // two-way difference do not read, those of 0 µm do.
        assert_eq!(
            summaries([Some(0.1), Some(0.3), Some(10.2), None, Some(1.1), Some(12.)]),
            [
                "repeatability_summary points=2 max_range_um=0.200000 unreadable=1",
                "approach_summary coordinates=2 max_abs_up_minus_down_um=0.900000 unreadable=1",
            ]
        );
        assert_eq!(
            summaries([Some(0.1), Some(0.3), Some(10.2), Some(10.4), Some(1.1), Some(12.)]),
            [
                "repeatability_summary points=2 max_range_um=0.200000 unreadable=0",
                "approach_summary coordinates=2 max_abs_up_minus_down_um=1.700000 unreadable=0",
            ]
        );
        assert_eq!(
            summaries([None; 6]),
            [
                "repeatability_summary points=2 max_range=OutsideCalibration unreadable=2",
                "approach_summary coordinates=2 max_abs_up_minus_down=OutsideCalibration unreadable=2",
            ]
        );
    }

    #[test]
    fn finder_keeps_steady_runs_and_splits_creep_failures_and_gaps() {
        let window = SMOOTHING_BLOCKS;
        let mut finder = PlateauFinder::new(0.125);
        let mut end = window;
        let feed = |finder: &mut PlateauFinder, end: &mut u32, values: &[Option<f64>]| {
            for value in values {
                finder.frame(BlockNumber(*end), value.map(ElectricalValue));
                *end += window;
            }
        };
        // Steady: max − min equals the limit exactly (dyadic values).
        feed(
            &mut finder,
            &mut end,
            &[Some(1.), Some(1.0625), Some(0.9375), Some(1.)],
        );
        // A straddling window, then creep by 0.25 per window: no pair stays
        // within the limit, so nothing joins the neighbours.
        feed(
            &mut finder,
            &mut end,
            &[Some(1.5), Some(2.), Some(2.25), Some(2.5), Some(2.75)],
        );
        feed(&mut finder, &mut end, &[Some(3.), Some(3.)]);
        // A failed window and a gap end a run.
        feed(&mut finder, &mut end, &[None, Some(4.), Some(4.), Some(4.)]);
        finder.gap(BlockNumber(end), BlockNumber(end));
        end += 1 + window;
        feed(&mut finder, &mut end, &[Some(4.), Some(4.)]);
        let found = finder.finish();
        let summary: Vec<_> = found
            .iter()
            .map(|s| (s.first().0, s.last.0, s.values.len(), s.mean()))
            .collect();
        let w = window;
        assert_eq!(
            summary,
            [
                (1, 4 * w, 4, 1.),
                (9 * w + 1, 11 * w, 2, 3.),
                (12 * w + 1, 15 * w, 3, 4.),
                (16 * w + 2, 18 * w + 1, 2, 4.),
            ]
        );
    }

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
            ("0 up 1 100 fit 1 extra", "нужны координата"),
            ("0 up 1 100 fit 0", "номер цикла"),
            ("0 up 1 100 fit -1", "номер цикла"),
            ("0 up 1 100 fit\n5 down 100 200 fit", "пересекаются"),
            (
                "0 up 101 200 check\n0 up 1 100 fit",
                "повтор координаты 0 мкм с подходом up в цикле 1",
            ),
            // A line without a cycle is cycle 1.
            ("0 up 101 200 check 1\n0 up 1 100 fit", "в цикле 1"),
            ("0 up 101 200 fit 2\n0 up 1 100 fit 2", "в цикле 2"),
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
        // So is one coordinate and approach in two cycles.
        let plan = PlateauPlan::parse("lvdt-plateaus-v1\n0 up 101 200 fit 2\n0 up 1 100 fit").unwrap();
        assert_eq!(
            plan.plateaus.iter().map(|p| p.cycle).collect::<Vec<_>>(),
            [Cycle(1), Cycle(2)]
        );
    }

    #[test]
    fn table_averages_cycle_means_and_end_tolerance_covers_every_cycle() {
        let plan = PlateauPlan::parse(
            "lvdt-plateaus-v1\n\
             -10 up 1 100 fit 1\n\
             10 up 101 200 fit 1\n\
             0 up 201 300 check 1\n\
             -10 up 301 400 fit 2\n\
             10 up 401 500 fit 2\n",
        )
        .unwrap();
        let summary = |mean: f64, low: f64, high: f64| {
            Summary {
                mean: ElectricalValue(mean),
                low,
                high,
                frames: 2,
                invalid: 0,
            }
        };
        // Cycle 2 reads −10 µm 0.25 higher. Within one cycle the windows
        // stay 0.0625 and 0.125 from their mean, but the table point is the
        // mean of both cycles, −0.875, and the highest window of cycle 2 is
        // 0.25 above it.
        let summaries = [
            summary(-1., -1.0625, -0.9375),
            summary(1., 1., 1.),
            summary(0., 0., 0.),
            summary(-0.75, -0.75, -0.625),
            summary(1., 1., 1.),
        ];
        let points = table_points(&plan, &summaries);
        let rows: Vec<_> = points
            .iter()
            .map(|p| (p.position.0, p.mean, p.deviation))
            .collect();
        assert_eq!(rows, [(-10., -0.875, 0.25), (10., 1., 0.)]);
        assert_eq!(
            table(Axis::SeparateRatio, &plan, &summaries),
            "lvdt-mechanical-v1 separate-ratio end_tolerance=0.250002\n\
             # mechanical-points: среднее установившихся окон площадок fit по циклам\n\
             -10 -0.875000\n\
             10 1.000000\n"
        );
    }

    #[test]
    fn check_errors_fail_beyond_limit_and_unread_inside_travel_only() {
        let plan = PlateauPlan::parse(
            "lvdt-plateaus-v1\n\
             -10 up 1 100 fit\n\
             10 up 101 200 fit\n\
             0 up 201 300 check\n\
             5 down 301 400 check\n\
             12 up 401 500 check\n",
        )
        .unwrap();
        let readings = [
            Some(Micrometers(-10.)),
            Some(Micrometers(10.)),
            Some(Micrometers(0.25)),
            Some(Micrometers(3.5)),
            None,
        ];
        let checks = CheckErrors::new(&plan, &readings);
        assert_eq!(checks.plateaus, 3);
        assert_eq!(checks.worst, Some((1.5, 3)));
        assert!(checks.unread_in_travel.is_empty());
        assert_eq!(checks.beyond_travel, 1);
        assert!(checks.failures(&plan, &readings, Micrometers(1.5)).is_empty());
        let failures = checks.failures(&plan, &readings, Micrometers(1.));
        assert_eq!(failures.len(), 1, "{failures:?}");
        assert!(
            failures[0].contains("строка 5: площадка 5 мкм down цикл 1: ошибка -1.500000 мкм"),
            "{failures:?}"
        );

        // Unread inside the fit span is a failed check whatever the limit.
        let readings = [readings[0], readings[1], None, readings[3], None];
        let checks = CheckErrors::new(&plan, &readings);
        assert_eq!(checks.unread_in_travel, [2]);
        let failures = checks.failures(&plan, &readings, Micrometers(2.));
        assert_eq!(failures.len(), 1, "{failures:?}");
        assert!(failures[0].contains("вне калибровки внутри хода"), "{failures:?}");

        // Only a check beyond the travel: nothing to judge the limit by.
        let plan = PlateauPlan::parse(
            "lvdt-plateaus-v1\n-10 up 1 100 fit\n10 up 101 200 fit\n12 up 201 300 check\n",
        )
        .unwrap();
        let readings = [readings[0], readings[1], None];
        let checks = CheckErrors::new(&plan, &readings);
        assert_eq!(checks.beyond_travel, 1);
        assert!(checks.failures(&plan, &readings, Micrometers(1.))[0].contains("нет читаемой"));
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
        assert_eq!((summaries[0].mean.0, summaries[0].spread()), (2., 2.));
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
            error.contains("строка 3: площадка -10 мкм up цикл 1: разброс 0.500000 по 2 кадрам"),
            "{error}"
        );
        assert!(
            error.contains(
                "строка 4: площадка 10 мкм up цикл 1: нет валидного кадра в блоках 201–400 (кадров с отказом 1)"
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
            error.contains(
                "строка 3: площадка -10 мкм up цикл 1: разрыв записи внутри площадки, нет блоков 150–200"
            ),
            "{error}"
        );
        assert!(
            error.contains(
                "строка 4: площадка 10 мкм up цикл 1: разрыв записи внутри площадки, нет блоков 201–250"
            ),
            "{error}"
        );
    }
}
