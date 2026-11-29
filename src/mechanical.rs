//! Polynomial mechanical calibration at the host readout boundary.
//!
//! The host fits e(x) to a bench table and proves it monotone around the
//! travel; inverting a readout is `lvdt::mechanical_scale`, shared with the
//! firmware.

use std::error::Error;
use std::ffi::OsString;
use std::fs;
use std::io::Write;
use std::path::Path;

use lvdt::firmware::ReadoutFrame;
use lvdt::measurement::ElectricalReading;
use lvdt::mechanical_scale::{
    Axis,
    EXTRAPOLATION_LIMIT,
    ElectricalPerMicrometer,
    ElectricalValue,
    MAX_DEGREE,
    MAX_TRAVEL,
    MechanicalScale,
    Micrometers,
    Normalized,
    Polynomial,
    PositionUnavailable,
    ScaleError,
    horner,
};

pub const USAGE: &str = "Использование: lvdt mechanical-calibration [--rust] <файл-точек>. С --rust печатает \
                         функцию readout_config::mechanical_calibration для прошивки. Формат в docs/MECHANICAL.md.";

/// Polynomial degree of e(x), 1..=MAX_DEGREE.
#[derive(Clone, Copy, PartialEq, Eq)]
struct Degree(usize);

#[derive(Clone, Copy)]
struct Point {
    position: Micrometers,
    response: ElectricalValue,
}

/// Least squares with the coordinate as the independent variable.
/// Precondition: points are sorted with distinct coordinates and there are
/// more points than coefficients.
fn fit_polynomial(points: &[Point], degree: Degree) -> Option<Polynomial> {
    let first = points.first().unwrap().position.0;
    let last = points.last().unwrap().position.0;
    let mut curve = Polynomial {
        centre:       Micrometers((first + last) / 2.),
        half_span:    Micrometers((last - first) / 2.),
        coefficients: [0.; MAX_DEGREE + 1],
    };
    let size = degree.0 + 1;
    // Augmented normal equations [VᵀV | Vᵀe] for the basis 1, u, …, u^degree.
    let mut rows = [[0.; MAX_DEGREE + 2]; MAX_DEGREE + 1];
    for point in points {
        let u = curve.normalize(point.position).0;
        for (i, row) in rows.iter_mut().take(size).enumerate() {
            for (j, cell) in row.iter_mut().take(size).enumerate() {
                *cell += u.powi((i + j) as i32);
            }
            row[size] += u.powi(i as i32) * point.response.0;
        }
    }
    // Gaussian elimination with partial pivoting.
    for column in 0..size {
        let pivot = (column..size)
            .max_by(|&a, &b| rows[a][column].abs().total_cmp(&rows[b][column].abs()))
            .unwrap();
        rows.swap(column, pivot);
        if rows[column][column] == 0. {
            return None;
        }
        for row in column + 1..size {
            let factor = rows[row][column] / rows[column][column];
            for k in column..=size {
                rows[row][k] -= factor * rows[column][k];
            }
        }
    }
    for row in (0..size).rev() {
        let known = (row + 1..size)
            .map(|k| rows[row][k] * curve.coefficients[k])
            .sum::<f64>();
        curve.coefficients[row] = (rows[row][size] - known) / rows[row][row];
    }
    curve.coefficients.iter().all(|c| c.is_finite()).then_some(curve)
}

/// Largest interval around the calibrated span u ∈ [−1, 1], capped at
/// ±EXTRAPOLATION_LIMIT, on which e(u) is strictly monotone. Returns the
/// interval and +1 or −1 for the direction, or None if the slope changes
/// sign inside the calibrated span or the curve is flat across it.
fn monotone_interval(curve: &Polynomial) -> Option<([Normalized; 2], f64)> {
    let turns = sign_changes(&curve.derivative(), -EXTRAPOLATION_LIMIT, EXTRAPOLATION_LIMIT);
    if turns.iter().any(|r| r.abs() <= 1.) {
        return None;
    }
    let low = turns
        .iter()
        .copied()
        .filter(|&r| r < -1.)
        .fold(-EXTRAPOLATION_LIMIT, f64::max);
    let high = turns
        .iter()
        .copied()
        .filter(|&r| r > 1.)
        .fold(EXTRAPOLATION_LIMIT, f64::min);
    // The slope keeps one sign on [−1, 1], so the ends give the direction.
    let rise = curve.value(Normalized(1.)).0 - curve.value(Normalized(-1.)).0;
    (rise != 0.).then_some(([Normalized(low), Normalized(high)], rise.signum()))
}

/// Ascending points of (low, high) where Σ c_k u^k changes sign. Between
/// consecutive sign changes of its derivative the polynomial is monotone, so
/// each such piece holds at most one sign change, found by bisection. The
/// recursion ends at a constant. A root of even multiplicity does not change
/// the sign and is not reported: a slope touching zero keeps e(u) strictly
/// monotone.
fn sign_changes(coefficients: &[f64], low: f64, high: f64) -> Vec<f64> {
    let Some(degree) = coefficients.iter().rposition(|&c| c != 0.) else {
        return Vec::new();
    };
    if degree == 0 {
        return Vec::new();
    }
    let derivative: Vec<f64> = (1..=degree).map(|k| k as f64 * coefficients[k]).collect();
    let mut ends = vec![low];
    ends.extend(sign_changes(&derivative, low, high));
    ends.push(high);
    let mut roots = Vec::new();
    for piece in ends.windows(2) {
        let [mut below, mut above] = [piece[0], piece[1]];
        let start = horner(coefficients, below);
        if start * horner(coefficients, above) >= 0. {
            continue;
        }
        loop {
            let middle = (below + above) / 2.;
            if middle <= below || middle >= above {
                break;
            }
            if start * horner(coefficients, middle) > 0. {
                below = middle;
            } else {
                above = middle;
            }
        }
        roots.push((below + above) / 2.);
    }
    roots
}

pub struct Calibration {
    degree:       Degree,
    /// Inversion shared with the firmware.
    scale:        MechanicalScale,
    max_error:    Micrometers,
    /// Maximum inversion error of the best straight line through the same
    /// points: the nonlinearity that a higher degree removes.
    linear_error: Micrometers,
    count:        usize,
}

impl Calibration {
    pub fn load(path: &Path) -> Result<Self, Box<dyn Error>> {
        let result = fs::read_to_string(path)
            .map_err(|error| error.to_string())
            .and_then(|input| Self::parse(&input));
        result.map_err(|error| format!("{}: {error}", path.display()).into())
    }

    pub fn parse(input: &str) -> Result<Self, String> {
        let mut lines = input.lines().enumerate().filter_map(|(index, line)| {
            let line = line.split('#').next().unwrap().trim();
            (!line.is_empty()).then_some((index + 1, line))
        });
        let header = lines
            .next()
            .map_or(Vec::new(), |(_, line)| line.split_whitespace().collect());
        let axis = match header.get(..2) {
            Some(["lvdt-mechanical-v1", "separate-ratio"]) => Axis::SeparateRatio,
            Some(["lvdt-mechanical-v1", "midpoint-ratio"]) => Axis::MidpointRatio,
            Some(["lvdt-mechanical-v1", "midpoint-peak-v"]) => Axis::MidpointPeakVolts,
            _ => return Err("ожидался заголовок lvdt-mechanical-v1 с типом электрического отсчёта".into()),
        };
        let mut degree = None;
        let mut end_tolerance = None;
        for &field in &header[2..] {
            let (repeated, name) = if let Some(value) = field.strip_prefix("degree=") {
                let value = value
                    .parse::<usize>()
                    .ok()
                    .filter(|degree| (1..=MAX_DEGREE).contains(degree))
                    .map(Degree)
                    .ok_or(format!(
                        "в заголовке ожидалось degree=N с N от 1 до {MAX_DEGREE}, получено {field}"
                    ))?;
                (degree.replace(value).is_some(), "degree")
            } else if let Some(value) = field.strip_prefix("end_tolerance=") {
                let value = parse_finite(value)
                    .filter(|tolerance| *tolerance >= 0.)
                    .map(ElectricalValue)
                    .ok_or(format!(
                        "end_tolerance должен быть конечным неотрицательным числом, получено {field}"
                    ))?;
                (end_tolerance.replace(value).is_some(), "end_tolerance")
            } else {
                return Err(format!(
                    "неизвестное поле заголовка {field}: допустимы degree=N с N от 1 до {MAX_DEGREE} \
                     и end_tolerance=<отсчёт>"
                ));
            };
            if repeated {
                return Err(format!("повтор поля {name} в заголовке"));
            }
        }
        let degree = degree.unwrap_or(Degree(1));
        let end_tolerance = end_tolerance.unwrap_or(ElectricalValue(0.));
        let mut points = Vec::new();
        for (line, text) in lines {
            let mut fields = text.split_whitespace();
            let position = fields.next().and_then(parse_finite);
            let response = fields.next().and_then(parse_finite);
            let (Some(position), Some(response), None) = (position, response, fields.next()) else {
                return Err(format!(
                    "строка {line}: нужны конечные числа для координаты и электрического отсчёта"
                ));
            };
            points.push(Point {
                position: Micrometers(position),
                response: ElectricalValue(response),
            });
        }
        let mut calibration = Self::fit(axis, degree, &mut points)?;
        let scale = &calibration.scale;
        let [low, high] = scale.endpoints();
        calibration.scale =
            MechanicalScale::new(axis, *scale.curve(), scale.domain(), low, high, end_tolerance).map_err(
                |error| {
                    assert!(
                        error == ScaleError::ToleranceBeyondCurve,
                        "остальное проверено без допуска"
                    );
                    format!(
                        "end_tolerance={} выходит за участок монотонности полинома",
                        end_tolerance.0
                    )
                },
            )?;
        Ok(calibration)
    }

    fn fit(axis: Axis, degree: Degree, points: &mut [Point]) -> Result<Self, String> {
        // One redundant point per fit, so that the fit residual is meaningful.
        let required = degree.0 + 2;
        if points.len() < required {
            return Err(format!(
                "нужно не менее {required} независимых координат хода для степени {}",
                degree.0
            ));
        }
        points.sort_unstable_by(|a, b| a.position.0.total_cmp(&b.position.0));
        let first = points.first().unwrap().response.0;
        let last = points.last().unwrap().response.0;
        let increasing = last > first;
        for pair in points.windows(2) {
            let [a, b] = [pair[0], pair[1]];
            if a.position.0 == b.position.0 {
                return Err(format!("повтор координаты {} мкм", a.position.0));
            }
            if (increasing && b.response.0 <= a.response.0) || (!increasing && b.response.0 >= a.response.0) {
                return Err(format!(
                    "немонотонная характеристика между {} и {} мкм",
                    a.position.0, b.position.0
                ));
            }
        }

        let numeric = "ноль или наклон вне численного диапазона";
        let curve = fit_polynomial(points, degree).ok_or(numeric)?;
        let (domain, _) = monotone_interval(&curve)
            .filter(|&(_, direction)| (direction > 0.) == increasing)
            .ok_or(format!(
                "полином степени {} немонотонен внутри хода: уменьшите степень или добавьте точки",
                degree.0
            ))?;
        let scale = MechanicalScale::new(
            axis,
            curve,
            domain,
            ElectricalValue(first.min(last)),
            ElectricalValue(first.max(last)),
            ElectricalValue(0.),
        )
        .map_err(|error| {
            match error {
                ScaleError::EndpointsBeyondCurve => {
                    format!(
                        "полином степени {} не доходит до концевых отсчётов на участке монотонности",
                        degree.0
                    )
                }
                ScaleError::NotFinite | ScaleError::Flat => numeric.into(),
                ScaleError::TravelRange => {
                    format!(
                        "координаты хода с экстраполяцией выходят за ±{} мкм",
                        MAX_TRAVEL.0
                    )
                }
                ScaleError::Domain | ScaleError::ToleranceBeyondCurve => {
                    unreachable!("участок монотонности покрывает ход, допуск нулевой")
                }
            }
        })?;
        let mut calibration = Self {
            degree,
            scale,
            max_error: Micrometers(0.),
            linear_error: Micrometers(0.),
            count: points.len(),
        };
        for point in points.iter() {
            let error = (calibration.scale.invert(point.response).0 - point.position.0).abs();
            if !error.is_finite() {
                return Err("остаток вне численного диапазона".into());
            }
            calibration.max_error.0 = calibration.max_error.0.max(error);
        }
        calibration.linear_error = if degree == Degree(1) {
            calibration.max_error
        } else {
            Self::fit(axis, Degree(1), points)?.max_error
        };
        Ok(calibration)
    }

    pub fn check_axis(&self, axis: Axis) -> Result<(), String> {
        if self.scale.axis() == axis {
            Ok(())
        } else {
            Err(format!(
                "механическая калибровка для {}, ожидается {}",
                self.scale.axis().name(),
                axis.name()
            ))
        }
    }

    pub fn write_position(&self, mut out: impl Write, reading: ElectricalReading) -> std::io::Result<()> {
        let (axis, response) = Axis::response(reading);
        assert!(
            axis == self.scale.axis(),
            "тип электрического отсчёта проверен при загрузке калибровки"
        );
        match self.scale.position(response) {
            Some(position) => write!(out, " position_um={:+.6}", position.0),
            None => write!(out, " position_unavailable=OutsideCalibration"),
        }
    }

    /// Position of a frame as the board computes it under the scale
    /// generated from this table.
    pub fn position(&self, frame: &ReadoutFrame) -> Result<Micrometers, PositionUnavailable> {
        frame.position(&self.scale)
    }

    /// Position of an electrical readout of this axis, or None outside the
    /// calibrated range, with the same acceptance as `write_position`.
    pub fn reading(&self, response: ElectricalValue) -> Option<Micrometers> {
        self.scale.position(response)
    }

    /// de/dx of the fitted curve.
    pub fn slope(&self, x: Micrometers) -> ElectricalPerMicrometer {
        self.scale.curve().slope(x)
    }

    /// One-line summary printed by `mechanical-calibration`.
    pub fn write_summary(&self, mut out: impl Write) -> std::io::Result<()> {
        let zero = Micrometers(0.);
        let curve = self.scale.curve();
        write!(
            out,
            "calibration axis={} degree={} points={} electrical_zero={:+.9e} slope_per_um={:+.9e} max_fit_error_um={:.9e}",
            self.scale.axis().name(),
            self.degree.0,
            self.count,
            curve.value(curve.normalize(zero)).0,
            curve.slope(zero).0,
            self.max_error.0
        )?;
        if self.degree != Degree(1) {
            write!(out, " linear_max_fit_error_um={:.9e}", self.linear_error.0)?;
        }
        let tolerance = self.scale.end_tolerance().0;
        if tolerance > 0. {
            write!(out, " end_tolerance={tolerance:.9e}")?;
        }
        writeln!(out)
    }

    /// `readout_config::mechanical_calibration` for the firmware. `{:?}`
    /// prints the shortest decimal that parses back to the same f64, so the
    /// board rebuilds this exact scale and inverts like `write_position`.
    pub fn write_rust(&self, mut out: impl Write) -> std::io::Result<()> {
        let scale = &self.scale;
        let curve = scale.curve();
        let [low, high] = scale.endpoints();
        let [first, last] = scale.domain();
        writeln!(
            out,
            "// Сгенерировано командой lvdt mechanical-calibration --rust: {}, степень {}, точек {}.",
            scale.axis().name(),
            self.degree.0,
            self.count
        )?;
        writeln!(
            out,
            "pub fn mechanical_calibration() -> Option<mechanical_scale::MechanicalScale> {{"
        )?;
        writeln!(out, "    use mechanical_scale::{{")?;
        for name in [
            "Axis",
            "ElectricalValue",
            "MechanicalScale",
            "Micrometers",
            "Normalized",
            "Polynomial",
        ] {
            writeln!(out, "        {name},")?;
        }
        writeln!(out, "    }};")?;
        writeln!(out)?;
        writeln!(out, "    let curve = Polynomial {{")?;
        writeln!(out, "        centre:       Micrometers({:?}),", curve.centre.0)?;
        writeln!(out, "        half_span:    Micrometers({:?}),", curve.half_span.0)?;
        writeln!(out, "        coefficients: [")?;
        for coefficient in curve.coefficients {
            writeln!(out, "            {coefficient:?},")?;
        }
        writeln!(out, "        ],")?;
        writeln!(out, "    }};")?;
        writeln!(
            out,
            "    let domain = [Normalized({:?}), Normalized({:?})];",
            first.0, last.0
        )?;
        writeln!(out, "    let scale = MechanicalScale::new(")?;
        writeln!(out, "        Axis::{:?},", scale.axis())?;
        writeln!(out, "        curve,")?;
        writeln!(out, "        domain,")?;
        for value in [low.0, high.0, scale.end_tolerance().0] {
            writeln!(out, "        ElectricalValue({value:?}),")?;
        }
        writeln!(out, "    );")?;
        writeln!(out, "    Some(scale.unwrap())")?;
        writeln!(out, "}}")
    }
}

fn parse_finite(text: &str) -> Option<f64> {
    text.parse::<f64>().ok().filter(|value| value.is_finite())
}

pub fn run(args: &[OsString], out: &mut impl Write) -> Result<(), Box<dyn Error>> {
    match args {
        [help] if help == "--help" => writeln!(out, "{USAGE}")?,
        [rust, path] if rust == "--rust" => Calibration::load(Path::new(path))?.write_rust(out)?,
        [path] => Calibration::load(Path::new(path))?.write_summary(out)?,
        _ => return Err(USAGE.into()),
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use lvdt::mechanical_scale::{
        ElectricalValue,
        Micrometers,
    };

    use super::Calibration;

    #[test]
    fn fits_all_points_with_a_signed_slope_and_a_nonzero_intercept() {
        // The interior point shifts the best-fit zero and slope away from
        // the line through the endpoints. Deliberately supply unsorted rows.
        let data = "lvdt-mechanical-v1 midpoint-peak-v\n3 -2\n-2 8\n0 5 # independent coordinate\n";
        let fit = Calibration::parse(data).unwrap();
        let zero = Micrometers(0.);
        let curve = fit.scale.curve();
        assert!((curve.slope(zero).0 - (-77. / 38.)).abs() < 1e-12);
        assert!((curve.value(curve.normalize(zero)).0 - 165. / 38.).abs() < 1e-12);
        // Inversion of the line itself.
        let e = 165. / 38. - 77. / 38. * 1.25;
        assert!((fit.scale.invert(ElectricalValue(e)).0 - 1.25).abs() < 1e-12);
    }

    #[test]
    fn cubic_and_quintic_recover_saturating_characteristics_that_a_line_cannot() {
        // e = 0.4 x − 0.002 x³ is strictly decreasing in slope but monotone on ±8.
        let cubic = |x: f64| 0.4 * x - 0.002 * x * x * x;
        let mut data = String::from("lvdt-mechanical-v1 separate-ratio degree=3\n");
        for x in [-8., -5., -2., 0., 3., 6., 8.] {
            data.push_str(&format!("{x} {}\n", cubic(x)));
        }
        let fit = Calibration::parse(&data).unwrap();
        assert!(fit.max_error.0 < 1e-9, "{}", fit.max_error.0);
        assert!(fit.linear_error.0 > 0.3, "{}", fit.linear_error.0);
        for x in [-7.3, -1., 0.5, 4.4] {
            assert!((fit.scale.invert(ElectricalValue(cubic(x))).0 - x).abs() < 1e-9);
        }
        let line = Calibration::parse(&data.replace(" degree=3", "")).unwrap();
        assert_eq!(line.max_error.0, fit.linear_error.0);

        // A quintic term that a cubic cannot follow; still monotone on ±8.
        let quintic = |x: f64| cubic(x) + 5e-6 * x.powi(5);
        let mut data = String::from("lvdt-mechanical-v1 separate-ratio degree=5\n");
        for x in [-8., -6., -3., -1., 0., 2., 5., 8.] {
            data.push_str(&format!("{x} {}\n", quintic(x)));
        }
        let fit = Calibration::parse(&data).unwrap();
        assert!(fit.max_error.0 < 1e-9, "{}", fit.max_error.0);
        for x in [-7.3, -1.5, 0.5, 6.9] {
            assert!((fit.scale.invert(ElectricalValue(quintic(x))).0 - x).abs() < 1e-9);
        }
        let cubic_fit = Calibration::parse(&data.replace("degree=5", "degree=3")).unwrap();
        assert!(cubic_fit.max_error.0 > 1e-3, "{}", cubic_fit.max_error.0);
    }

    #[test]
    fn sign_changes_isolates_simple_roots_and_skips_even_ones() {
        // Coefficients of Π (u − r), lowest power first.
        let expand = |roots: &[f64]| {
            roots.iter().fold(vec![1.], |c: Vec<f64>, r| {
                let mut next = vec![0.; c.len() + 1];
                for (k, value) in c.iter().enumerate() {
                    next[k + 1] += value;
                    next[k] -= r * value;
                }
                next
            })
        };
        let roots = super::sign_changes(&expand(&[0.9, -2., 0.3, 0.2]), -3., 3.);
        assert_eq!(roots.len(), 4, "{roots:?}");
        for (found, expected) in roots.iter().zip([-2., 0.2, 0.3, 0.9]) {
            assert!((found - expected).abs() < 1e-12, "{roots:?}");
        }
        // The double root at 0.5 does not change the sign.
        let roots = super::sign_changes(&expand(&[0.5, 0.5, -1.5]), -3., 3.);
        assert!(roots.len() == 1 && (roots[0] + 1.5).abs() < 1e-12, "{roots:?}");
        assert!(super::sign_changes(&[2.], -3., 3.).is_empty());
    }

    #[test]
    fn rejects_insufficient_duplicate_and_nonmonotonic_points() {
        for (header, data, message) in [
            ("", "", "не менее 3 "),
            ("", "-1 -1\n1 1", "не менее 3 "),
            (" degree=3", "0 0\n1 1\n2 2\n3 3", "не менее 5 "),
            ("", "0 0\n1 1\n-0 -1", "повтор координаты"),
            ("", "0 0\n1 2\n2 1", "немонотонная"),
            ("", "0 0\n1 0\n2 1", "немонотонная"),
            ("", "0 0\n1 0\n2 0", "немонотонная"),
            ("", "0 0\n1 NaN\n2 2", "строка 3"),
            ("", "0 0\n1 1\n2 2 extra", "строка 4"),
            (" degree=6", "0 0\n1 1\n2 2", "degree=N"),
            (" degree=0", "0 0\n1 1\n2 2", "degree=N"),
            (" cubic", "0 0\n1 1\n2 2", "degree=N"),
            (" degree=2 x", "0 0\n1 1\n2 2", "неизвестное поле заголовка x"),
            (" degree=1 degree=1", "0 0\n1 1\n2 2", "повтор поля degree"),
            (" end_tolerance=-0.1", "0 0\n1 1\n2 2", "конечным неотрицательным"),
            (" end_tolerance=NaN", "0 0\n1 1\n2 2", "конечным неотрицательным"),
            (
                " end_tolerance=0.1 degree=1 end_tolerance=0.2",
                "0 0\n1 1\n2 2",
                "повтор поля end_tolerance",
            ),
            // Inversion of the line e = x on −1…1 reaches ±3 at most.
            (" end_tolerance=2.5", "-1 -1\n0 0\n1 1", "выходит за участок"),
            // Monotone points, but the best quadratic turns back inside the
            // travel: its vertex lies between the last two coordinates.
            (" degree=2", "0 0\n1 10\n2 10.1\n3 10.2", "немонотонен"),
            // e = x + x(x²−1)(x²−4)/2 passes through the monotone points
            // −63, −2, …, 2, 63 but turns back between 1 and 2 and between
            // −2 and −1, where the slope 1 + (5x⁴ − 15x² + 4)/2 is negative.
            (
                " degree=5",
                "-3 -63\n-2 -2\n-1 -1\n0 0\n1 1\n2 2\n3 63",
                "немонотонен",
            ),
        ] {
            let input = format!("lvdt-mechanical-v1 separate-ratio{header}\n{data}");
            let error = Calibration::parse(&input).err().unwrap();
            assert!(error.contains(message), "{error}");
        }
    }

    #[test]
    fn range_accepts_printed_endpoints_and_preserves_precise_limits() {
        let fit = Calibration::parse("lvdt-mechanical-v1 separate-ratio\n-1 -0.1\n0 0\n1 0.1").unwrap();
        assert!(fit.reading(ElectricalValue(-0.1000004)).is_some());
        assert!(fit.reading(ElectricalValue(0.1000004)).is_some());
        assert!(fit.reading(ElectricalValue(0.1000006)).is_none());

        let small =
            Calibration::parse("lvdt-mechanical-v1 midpoint-peak-v\n-1 -1e-10\n0 0\n1 1e-10").unwrap();
        assert!(small.reading(ElectricalValue(1e-9)).is_none());
        // Inside the curve's range but past an endpoint that has more than
        // six decimals: no printed value equals it.
        let fine =
            Calibration::parse("lvdt-mechanical-v1 separate-ratio\n-1 -0.1000001\n0 0\n1 0.1000001").unwrap();
        assert!(fine.reading(ElectricalValue(0.1000002)).is_none());
        assert!(fine.reading(ElectricalValue(0.1000001)).is_some());
    }

    #[test]
    fn end_tolerance_widens_both_ends_and_extrapolates_the_curve() {
        let fit =
            Calibration::parse("lvdt-mechanical-v1 separate-ratio end_tolerance=0.001\n-1 -0.1\n0 0\n1 0.1")
                .unwrap();
        for (response, position) in [(0.1009, 1.009), (-0.1009, -1.009)] {
            let reading = fit.reading(ElectricalValue(response)).unwrap();
            assert!((reading.0 - position).abs() < 1e-9, "{}", reading.0);
        }
        assert!(fit.reading(ElectricalValue(0.1011)).is_none());
        assert!(fit.reading(ElectricalValue(-0.1011)).is_none());
        // The largest accepted excess stays inside the extrapolation limit.
        let wide =
            Calibration::parse("lvdt-mechanical-v1 separate-ratio end_tolerance=2\n-1 -1\n0 0\n1 1").unwrap();
        assert!((wide.reading(ElectricalValue(3.)).unwrap().0 - 3.).abs() < 1e-9);
        let mut summary = Vec::new();
        fit.write_summary(&mut summary).unwrap();
        assert!(
            String::from_utf8(summary)
                .unwrap()
                .ends_with(" end_tolerance=1.000000000e-3\n")
        );
    }
}
