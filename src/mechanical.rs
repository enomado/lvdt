//! Linear mechanical calibration at the host readout boundary.

use std::error::Error;
use std::ffi::OsString;
use std::fs;
use std::io::Write;
use std::path::Path;

use lvdt::firmware::ReadoutMode;
use lvdt::measurement::{
    ElectricalReading,
    MidpointNormalization,
    MidpointResponse,
};

pub const USAGE: &str =
    "Использование: lvdt mechanical-calibration <файл-точек>. Формат в docs/MECHANICAL.md.";

#[derive(Clone, Copy)]
struct Micrometers(f64);

#[derive(Clone, Copy)]
struct ElectricalValue(f64);

#[derive(Clone, Copy)]
struct ElectricalPerMicrometer(f64);

#[derive(Clone, Copy)]
struct Point {
    position: Micrometers,
    response: ElectricalValue,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Axis {
    SeparateRatio,
    MidpointRatio,
    MidpointPeakVolts,
}

impl Axis {
    fn name(self) -> &'static str {
        match self {
            Self::SeparateRatio => "separate-ratio",
            Self::MidpointRatio => "midpoint-ratio",
            Self::MidpointPeakVolts => "midpoint-peak-v",
        }
    }

    pub fn for_readout(mode: ReadoutMode, normalization: Option<MidpointNormalization>) -> Option<Self> {
        match (mode, normalization) {
            (ReadoutMode::Separate, _) => Some(Self::SeparateRatio),
            (ReadoutMode::Midpoint, Some(MidpointNormalization::ReferencePeakRatio)) => {
                Some(Self::MidpointRatio)
            }
            (ReadoutMode::Midpoint, Some(MidpointNormalization::InputPeakVolts)) => {
                Some(Self::MidpointPeakVolts)
            }
            (ReadoutMode::Midpoint, None) => None,
        }
    }

    fn response(reading: ElectricalReading) -> (Self, ElectricalValue) {
        let (axis, value) = match reading {
            ElectricalReading::Separate(value) => (Self::SeparateRatio, value.difference_over_sum.0),
            ElectricalReading::Midpoint(value) => {
                match value.response {
                    MidpointResponse::ReferencePeakRatio(iq) => (Self::MidpointRatio, iq.in_phase.0),
                    MidpointResponse::InputPeakVolts(iq) => (Self::MidpointPeakVolts, iq.in_phase.0),
                }
            }
        };
        (axis, ElectricalValue(f64::from(value)))
    }
}

pub struct Calibration {
    axis:      Axis,
    zero:      ElectricalValue,
    slope:     ElectricalPerMicrometer,
    low:       ElectricalValue,
    high:      ElectricalValue,
    max_error: Micrometers,
    count:     usize,
}

impl Calibration {
    pub fn load(path: &Path) -> Result<Self, Box<dyn Error>> {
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
        let axis = match lines.next().map(|(_, line)| line) {
            Some("lvdt-mechanical-v1 separate-ratio") => Axis::SeparateRatio,
            Some("lvdt-mechanical-v1 midpoint-ratio") => Axis::MidpointRatio,
            Some("lvdt-mechanical-v1 midpoint-peak-v") => Axis::MidpointPeakVolts,
            _ => return Err("ожидался заголовок lvdt-mechanical-v1 с типом электрического отсчёта".into()),
        };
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
        Self::fit(axis, &mut points)
    }

    fn fit(axis: Axis, points: &mut [Point]) -> Result<Self, String> {
        if points.len() < 3 {
            return Err("нужно не менее трёх независимых координат хода".into());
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

        // Coordinate is the independent variable. Fit e = zero + slope * x
        // around the means, then invert the fit when a readout arrives.
        let n = points.len() as f64;
        let mean_x = points.iter().map(|p| p.position.0).sum::<f64>() / n;
        let mean_e = points.iter().map(|p| p.response.0).sum::<f64>() / n;
        let (variance, covariance) = points.iter().fold((0., 0.), |(variance, covariance), p| {
            let dx = p.position.0 - mean_x;
            (variance + dx * dx, covariance + dx * (p.response.0 - mean_e))
        });
        let slope_per_um = covariance / variance;
        let zero = ElectricalValue(mean_e - slope_per_um * mean_x);
        if !slope_per_um.is_finite() || slope_per_um == 0. || !zero.0.is_finite() {
            return Err("ноль или наклон вне численного диапазона".into());
        }
        let mut calibration = Self {
            axis,
            zero,
            slope: ElectricalPerMicrometer(slope_per_um),
            low: ElectricalValue(first.min(last)),
            high: ElectricalValue(first.max(last)),
            max_error: Micrometers(0.),
            count: points.len(),
        };
        for point in points {
            let error = (calibration.position(point.response).0 - point.position.0).abs();
            if !error.is_finite() {
                return Err("остаток вне численного диапазона".into());
            }
            calibration.max_error.0 = calibration.max_error.0.max(error);
        }
        Ok(calibration)
    }

    pub fn check_axis(&self, axis: Axis) -> Result<(), String> {
        if self.axis == axis {
            Ok(())
        } else {
            Err(format!(
                "механическая калибровка для {}, ожидается {}",
                self.axis.name(),
                axis.name()
            ))
        }
    }

    fn position(&self, response: ElectricalValue) -> Micrometers {
        Micrometers((response.0 - self.zero.0) / self.slope.0)
    }

    pub fn write_position(&self, mut out: impl Write, reading: ElectricalReading) -> std::io::Result<()> {
        let (axis, response) = Axis::response(reading);
        assert!(
            axis == self.axis,
            "тип электрического отсчёта проверен при загрузке калибровки"
        );
        let position = self.position(response).0;
        if !position.is_finite() || !self.contains(response) {
            return write!(out, " position_unavailable=OutsideCalibration");
        }
        write!(out, " position_um={position:+.6}")
    }

    fn contains(&self, response: ElectricalValue) -> bool {
        let edge = if response.0 < self.low.0 {
            self.low
        } else if response.0 > self.high.0 {
            self.high
        } else {
            return true;
        };
        // A copied replay value has six decimals. Accept the measured endpoint
        // when its printed value matches the table, including its rounding.
        format!("{:.6}", response.0).parse::<f64>().unwrap() == edge.0
    }
}

fn parse_finite(text: &str) -> Option<f64> {
    text.parse::<f64>().ok().filter(|value| value.is_finite())
}

pub fn run(args: &[OsString], out: &mut impl Write) -> Result<(), Box<dyn Error>> {
    if args == ["--help"] {
        writeln!(out, "{USAGE}")?;
        return Ok(());
    }
    let [path] = args else {
        return Err(USAGE.into());
    };
    let fit = Calibration::load(Path::new(path))?;
    writeln!(
        out,
        "calibration axis={} points={} electrical_zero={:+.9e} slope_per_um={:+.9e} max_fit_error_um={:.9e}",
        fit.axis.name(),
        fit.count,
        fit.zero.0,
        fit.slope.0,
        fit.max_error.0
    )?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::{
        Calibration,
        ElectricalValue,
    };

    #[test]
    fn fits_all_points_with_a_signed_slope_and_a_nonzero_intercept() {
        // The interior point shifts the best-fit zero and slope away from
        // the line through the endpoints. Deliberately supply unsorted rows.
        let data = "lvdt-mechanical-v1 midpoint-peak-v\n3 -2\n-2 8\n0 5 # independent coordinate\n";
        let fit = Calibration::parse(data).unwrap();
        assert!((fit.slope.0 - (-77. / 38.)).abs() < 1e-12);
        assert!((fit.zero.0 - 165. / 38.).abs() < 1e-12);
    }

    #[test]
    fn rejects_insufficient_duplicate_and_nonmonotonic_points() {
        for (data, message) in [
            ("", "не менее трёх"),
            ("-1 -1\n1 1", "не менее трёх"),
            ("0 0\n1 1\n-0 -1", "повтор координаты"),
            ("0 0\n1 2\n2 1", "немонотонная"),
            ("0 0\n1 0\n2 1", "немонотонная"),
            ("0 0\n1 0\n2 0", "немонотонная"),
            ("0 0\n1 NaN\n2 2", "строка 3"),
            ("0 0\n1 1\n2 2 extra", "строка 4"),
        ] {
            let input = format!("lvdt-mechanical-v1 separate-ratio\n{data}");
            let error = Calibration::parse(&input).err().unwrap();
            assert!(error.contains(message), "{error}");
        }
    }

    #[test]
    fn range_accepts_printed_endpoints_and_preserves_precise_limits() {
        let fit = Calibration::parse("lvdt-mechanical-v1 separate-ratio\n-1 -0.1\n0 0\n1 0.1").unwrap();
        assert!(fit.contains(ElectricalValue(-0.1000004)));
        assert!(fit.contains(ElectricalValue(0.1000004)));
        assert!(!fit.contains(ElectricalValue(0.1000006)));

        let small =
            Calibration::parse("lvdt-mechanical-v1 midpoint-peak-v\n-1 -1e-10\n0 0\n1 1e-10").unwrap();
        assert!(!small.contains(ElectricalValue(1e-9)));
    }
}
