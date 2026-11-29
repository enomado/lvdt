//! Mechanical scale of the electrical readout, shared by the host and the
//! firmware.
//!
//! The host fits e(x), the electrical readout as a polynomial of the core
//! position, to a bench table (`mechanical-calibration`) and proves that it
//! is monotone around the calibrated travel. This module keeps only what
//! inverting a readout needs: the curve, its monotone domain and the
//! accepted electrical range. The board gets the same values as Rust code
//! from `lvdt mechanical-calibration --rust`, so a readout inverts to the
//! same position on the host and on the board.
//!
//! Arithmetic is in f64 on both sides. On the Cortex-M4F that is software
//! floating point; a position costs a bisection of `BISECTION_STEPS` steps
//! of Horner's scheme, so it belongs outside the DMA handler: the board
//! converts a frame in the display and USB writer tasks.

use crate::firmware::ReadoutMode;
use crate::measurement::{
    ElectricalReading,
    MidpointNormalization,
    MidpointResponse,
};

/// Highest supported degree of e(x). A saturating core bends the
/// characteristic mostly near the travel ends; on the coupled model a cubic
/// leaves 0.38 µm at held-out positions within ±70 µm and a quintic 0.16 µm.
/// Higher degrees with few points mostly follow noise.
pub const MAX_DEGREE: usize = 5;

/// Inversion may extrapolate the fitted curve at most one calibrated span
/// beyond each end, in the normalized coordinate where the ends are ±1. It
/// only has to reach measured endpoint readouts that lie off the curve by
/// their fit residual.
pub const EXTRAPOLATION_LIMIT: f64 = 3.;

/// Halvings of the inversion bracket. The domain is at most
/// 2·EXTRAPOLATION_LIMIT = 6 wide in u, so after 48 steps the bracket is
/// below 6·2⁻⁴⁸ ≈ 2.1·10⁻¹⁴ and the midpoint is off the root by less than
/// half of that. In µm that is half_span · 1.1·10⁻¹⁴: 1.1·10⁻¹⁰ µm even for
/// a 10 mm half span, four orders below the printed 10⁻⁶ µm. The bracket
/// stays wider than two ulps of |u| ≤ 3 (8.9·10⁻¹⁶), so every step still
/// halves it. A fixed count bounds the software-float cost of a position,
/// where bisecting to adjacent doubles took up to about 1100 steps near
/// u = 0 because the bracket shrank into subnormal numbers.
pub const BISECTION_STEPS: u32 = 48;

/// Bound on |x| over the extrapolated domain, 10 m. It is far beyond any
/// LVDT travel and keeps a printed position within 16 characters, so a
/// USB CDC measurement line has a fixed upper length.
pub const MAX_TRAVEL: Micrometers = Micrometers(1e7);

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Micrometers(pub f64);

/// Readout of the calibration axis: a ratio or volts, see `Axis`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ElectricalValue(pub f64);

#[derive(Clone, Copy, Debug)]
pub struct ElectricalPerMicrometer(pub f64);

/// Travel coordinate mapped to −1..+1 over the calibrated span.
#[derive(Clone, Copy, Debug, PartialEq, PartialOrd)]
pub struct Normalized(pub f64);

/// Electrical field of a frame that a calibration converts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Axis {
    SeparateRatio,
    MidpointRatio,
    MidpointPeakVolts,
}

impl Axis {
    pub fn name(self) -> &'static str {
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

    pub fn response(reading: ElectricalReading) -> (Self, ElectricalValue) {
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

/// e(x) = Σ c_k u^k with u = (x − centre) / half_span. On the calibration
/// coordinates |u| ≤ 1, which keeps the normal equations of the host fit
/// well conditioned. Coefficients above the fitted degree are zero.
#[derive(Clone, Copy, Debug)]
pub struct Polynomial {
    pub centre:       Micrometers,
    pub half_span:    Micrometers,
    pub coefficients: [f64; MAX_DEGREE + 1],
}

impl Polynomial {
    pub fn normalize(&self, x: Micrometers) -> Normalized {
        Normalized((x.0 - self.centre.0) / self.half_span.0)
    }

    pub fn coordinate(&self, u: Normalized) -> Micrometers {
        Micrometers(self.centre.0 + self.half_span.0 * u.0)
    }

    pub fn value(&self, u: Normalized) -> ElectricalValue {
        ElectricalValue(horner(&self.coefficients, u.0))
    }

    /// de/du as coefficients of 1, u, …, u^(MAX_DEGREE−1).
    pub fn derivative(&self) -> [f64; MAX_DEGREE] {
        core::array::from_fn(|k| (k + 1) as f64 * self.coefficients[k + 1])
    }

    pub fn slope(&self, x: Micrometers) -> ElectricalPerMicrometer {
        let u = self.normalize(x).0;
        ElectricalPerMicrometer(horner(&self.derivative(), u) / self.half_span.0)
    }
}

/// Σ c_k u^k.
pub fn horner(coefficients: &[f64], u: f64) -> f64 {
    coefficients.iter().rev().fold(0., |sum, c| sum * u + c)
}

/// Why a calibration cannot be built from its parts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ScaleError {
    /// A coefficient, span, domain end or readout is not finite, or the
    /// span is not positive.
    NotFinite,
    /// The domain does not cover the calibrated span u ∈ [−1, 1] or leaves
    /// the extrapolation limit.
    Domain,
    /// The curve has the same value at both ends of the calibrated span.
    Flat,
    /// The endpoint readouts lie beyond the curve's range on the domain.
    EndpointsBeyondCurve,
    /// The end tolerance is negative or reaches beyond the curve's range.
    ToleranceBeyondCurve,
    /// The extrapolated domain reaches beyond ±MAX_TRAVEL.
    TravelRange,
}

/// Rounds to six decimals like `format!("{:.6}")` followed by parsing: the
/// nearest double to the nearest multiple of 10⁻⁶. `value · 10⁶` is rounded
/// once in binary, so a value within one ulp of a half unit may round the
/// other way than the decimal formatter; the readouts never hit that.
/// Precondition: |value| < 9·10¹² so the scaled value fits an i64.
fn printed_six_decimals(value: f64) -> f64 {
    let scaled = value * 1e6;
    let half = if scaled < 0. { -0.5 } else { 0.5 };
    // Casting truncates towards zero; adding the signed half first rounds
    // half away from zero like the formatter on an exact tie.
    ((scaled + half) as i64) as f64 / 1e6
}

/// Inversion of a monotone e(x) on part of the travel.
///
/// Invariants established by `new`: `curve` is finite, `domain` covers
/// [−1, 1] within ±EXTRAPOLATION_LIMIT, `image` is the curve's range over
/// `domain` and contains [low − end_tolerance, high + end_tolerance].
/// `new` does not test monotonicity on `domain`; the host proves it by
/// root isolation of the derivative before it builds the scale.
#[derive(Clone, Copy, Debug)]
pub struct MechanicalScale {
    axis:          Axis,
    curve:         Polynomial,
    /// Monotone interval of `curve` used for inversion, and its direction.
    domain:        [Normalized; 2],
    direction:     f64,
    /// Electrical range accepted for a position: the measured endpoint
    /// readouts, low ≤ high.
    low:           ElectricalValue,
    high:          ElectricalValue,
    image:         [ElectricalValue; 2],
    /// Accepted excess beyond [low, high]: the scatter of live windows
    /// around an endpoint mean.
    end_tolerance: ElectricalValue,
}

impl MechanicalScale {
    pub fn new(
        axis: Axis,
        curve: Polynomial,
        domain: [Normalized; 2],
        low: ElectricalValue,
        high: ElectricalValue,
        end_tolerance: ElectricalValue,
    ) -> Result<Self, ScaleError> {
        let finite = curve.coefficients.iter().all(|c| c.is_finite())
            && curve.centre.0.is_finite()
            && curve.half_span.0.is_finite()
            && curve.half_span.0 > 0.
            && domain.iter().all(|u| u.0.is_finite())
            && [low, high, end_tolerance].iter().all(|e| e.0.is_finite());
        if !finite || low.0 > high.0 {
            return Err(ScaleError::NotFinite);
        }
        if !(-EXTRAPOLATION_LIMIT <= domain[0].0 && domain[0].0 <= -1. && 1. <= domain[1].0)
            || EXTRAPOLATION_LIMIT < domain[1].0
        {
            return Err(ScaleError::Domain);
        }
        if (curve.centre.0.abs() + EXTRAPOLATION_LIMIT * curve.half_span.0) > MAX_TRAVEL.0 {
            return Err(ScaleError::TravelRange);
        }
        // The slope keeps one sign on the domain, so the ends give the direction.
        let rise = curve.value(Normalized(1.)).0 - curve.value(Normalized(-1.)).0;
        if rise == 0. {
            return Err(ScaleError::Flat);
        }
        let ends = domain.map(|u| curve.value(u).0);
        let image = [
            ElectricalValue(ends[0].min(ends[1])),
            ElectricalValue(ends[0].max(ends[1])),
        ];
        if !(image[0].0 <= low.0 && high.0 <= image[1].0) {
            return Err(ScaleError::EndpointsBeyondCurve);
        }
        // Readouts up to the tolerance beyond an endpoint still invert on
        // the monotone domain, so they extrapolate a little past the travel.
        if !(end_tolerance.0 >= 0.
            && image[0].0 <= low.0 - end_tolerance.0
            && high.0 + end_tolerance.0 <= image[1].0)
        {
            return Err(ScaleError::ToleranceBeyondCurve);
        }
        Ok(Self {
            axis,
            curve,
            domain,
            direction: if rise > 0. { 1. } else { -1. },
            low,
            high,
            image,
            end_tolerance,
        })
    }

    pub fn axis(&self) -> Axis {
        self.axis
    }

    /// Whether some readout mode of a board with this Midpoint
    /// normalization produces frames of this axis. A Midpoint calibration
    /// for a board without a matching profile would never yield a position.
    pub fn applies_to(&self, midpoint: Option<MidpointNormalization>) -> bool {
        [ReadoutMode::Separate, ReadoutMode::Midpoint]
            .into_iter()
            .any(|mode| Axis::for_readout(mode, midpoint) == Some(self.axis))
    }

    pub fn curve(&self) -> &Polynomial {
        &self.curve
    }

    pub fn domain(&self) -> [Normalized; 2] {
        self.domain
    }

    /// Measured endpoint readouts, low ≤ high.
    pub fn endpoints(&self) -> [ElectricalValue; 2] {
        [self.low, self.high]
    }

    pub fn end_tolerance(&self) -> ElectricalValue {
        self.end_tolerance
    }

    /// Position of a readout of this axis, or None outside the accepted
    /// range.
    pub fn position(&self, response: ElectricalValue) -> Option<Micrometers> {
        self.contains(response).then(|| self.invert(response))
    }

    /// Position of the electrical field of a frame.
    pub fn locate(&self, reading: ElectricalReading) -> Result<Micrometers, PositionUnavailable> {
        let (axis, response) = Axis::response(reading);
        if axis != self.axis {
            return Err(PositionUnavailable::OtherAxis);
        }
        self.position(response)
            .ok_or(PositionUnavailable::OutsideCalibration)
    }

    /// Unique root of e(x) = response on the monotone domain, by
    /// `BISECTION_STEPS` halvings. A response outside `image` returns the
    /// nearest domain end; `position` accepts only responses inside it.
    pub fn invert(&self, response: ElectricalValue) -> Micrometers {
        let [mut below, mut above] = self.domain.map(|u| u.0);
        for _ in 0..BISECTION_STEPS {
            let middle = (below + above) / 2.;
            if self.direction * (self.curve.value(Normalized(middle)).0 - response.0) < 0. {
                below = middle;
            } else {
                above = middle;
            }
        }
        self.curve.coordinate(Normalized((below + above) / 2.))
    }

    /// Inside the curve's range and within the end tolerance of the
    /// measured endpoints. A readout copied from a replay has six decimals,
    /// so an endpoint is also accepted when the readout printed that way
    /// equals the table value, including its rounding.
    fn contains(&self, response: ElectricalValue) -> bool {
        if !(self.image[0].0 <= response.0 && response.0 <= self.image[1].0) {
            return false;
        }
        let tolerance = self.end_tolerance.0;
        let edge = if response.0 < self.low.0 - tolerance {
            self.low
        } else if response.0 > self.high.0 + tolerance {
            self.high
        } else {
            return true;
        };
        printed_six_decimals(response.0) == edge.0
    }
}

/// Why a frame has no position. The board names the variant after
/// `position_unavailable=` in a USB CDC measurement line.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PositionUnavailable {
    /// The window was rejected and has no electrical reading; the reason is
    /// in the frame, see `adc-replay`.
    NoReading,
    /// The readout lies beyond the calibrated travel.
    OutsideCalibration,
    /// The frame carries a different electrical field than the calibration,
    /// for example a Midpoint frame under a Separate calibration.
    OtherAxis,
}

#[cfg(test)]
mod tests {
    use super::printed_six_decimals;

    #[test]
    fn six_decimal_rounding_matches_the_formatter() {
        for value in [
            0.1000004,
            -0.1000004,
            0.1000006,
            0.12345649,
            -0.12345651,
            0.00000049,
            -0.00000051,
            1e-10,
            0.123456789,
            -3.0000004999,
            0.15997463,
        ] {
            let formatted: f64 = std::format!("{value:.6}").parse().unwrap();
            assert_eq!(printed_six_decimals(value), formatted, "{value}");
        }
        // The documented exception: the double nearest 0.1234565 lies just
        // below the tie, but its product with 10⁶ rounds onto it.
        let formatted: f64 = std::format!("{:.6}", 0.1234565).parse().unwrap();
        assert_eq!((formatted, printed_six_decimals(0.1234565)), (0.123456, 0.123457));
    }
}
