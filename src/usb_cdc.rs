use crate::iq::DemodulatedSample;
use crate::mechanical_scale::{
    Micrometers,
    PositionUnavailable,
};

#[cfg(target_arch = "arm")]
pub mod arm;
pub mod stream;

/// The remaining seven bits hold the numeric PGA factor for channel A.
pub const MIXED_GAIN_FLAG: u8 = 0x80;

/// Number of an `A` record: the board numbers acquired DMA blocks from 1
/// after reset, skipping at least one number per DMA loss. A recording of
/// `A` payloads keeps them, so numbers increase strictly in a recording.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct BlockNumber(pub u32);

/// `seq A_mag_pct A_phase_mrad B_mag_pct B_phase_mrad block=N[ position]\r\n`
///
/// `*_mag_pct` — magnitude as % of the ideal full-swing loopback reference
/// (`iq::REFERENCE_MAGNITUDE`). `*_phase_mrad` — phase in milliradians
/// relative to the DAC excitation (0 ≡ in-phase with the LUT, negative ≡ the
/// sampled signal lags excitation).
///
/// `block` is the `A` record number of the window's last block. The window
/// is the `SMOOTHING_BLOCKS` records `N − 63 ..= N`: the firmware restarts a
/// window on every DMA loss, and a loss skips at least one `A` number, so
/// the window's blocks carry consecutive numbers. The host recomputes it from
/// a recording with `adc-capture --mechanical`.
///
/// `position` is None on a board without a mechanical calibration, and the
/// line ends after `block=`. With a calibration the line ends in the field
/// `adc-replay --mechanical` prints for the frame, see `write_position`.
pub fn format_sample<const N: usize>(
    sample: DemodulatedSample,
    block: BlockNumber,
    position: Option<Result<Micrometers, PositionUnavailable>>,
    out: &mut heapless::String<N>,
) -> Result<(), core::fmt::Error> {
    use core::fmt::Write;

    let a = sample.a.deviation();
    let b = sample.b.deviation();
    write!(
        out,
        "{} {:.3} {:.1} {:.3} {:.1} block={}",
        sample.sequence, a.mag_pct, a.phase_mrad, b.mag_pct, b.phase_mrad, block.0,
    )?;
    if let Some(position) = position {
        out.write_char(' ')?;
        write_position(out, position)?;
    }
    out.write_str("\r\n")
}

/// Position field of a measurement line: `position_um=` with six decimals,
/// or `position_unavailable=` with the reason. The host formats its own
/// conversion of a window the same way to compare it with the board's.
pub fn write_position(
    out: &mut impl core::fmt::Write,
    position: Result<Micrometers, PositionUnavailable>,
) -> core::fmt::Result {
    match position {
        Ok(x) => write!(out, "position_um={:+.6}", x.0),
        Err(reason) => write!(out, "position_unavailable={reason:?}"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::iq::Iq;
    use crate::lut::SINE_LUT_I16;

    #[test]
    fn formats_usb_line_full_loopback() {
        // Synthesize an Iq that corresponds to perfect in-phase loopback so
        // we can pin the human-readable values.
        let i: i32 = SINE_LUT_I16.iter().map(|s| (*s as i32).pow(2)).sum();
        let sample = DemodulatedSample {
            sequence: 3,
            a: Iq { i, q: 0 },
            b: Iq { i: i / 2, q: 0 },
            ..Default::default()
        };
        let mut line = heapless::String::<64>::new();
        format_sample(sample, BlockNumber(5), None, &mut line).unwrap();
        assert_eq!(line.as_str(), "3 100.000 0.0 50.000 0.0 block=5\r\n");
    }

    #[test]
    fn appends_position_field_of_the_replay() {
        let sample = DemodulatedSample {
            sequence: u32::MAX,
            a: Iq { i: -1, q: 0 },
            b: Iq { i: -1, q: 0 },
            ..Default::default()
        };
        let mut line = heapless::String::<{ stream::LINE_BYTES }>::new();
        let block = BlockNumber(u32::MAX);
        format_sample(sample, block, Some(Ok(Micrometers(-12345.0000004))), &mut line).unwrap();
        assert!(
            line.ends_with(" block=4294967295 position_um=-12345.000000\r\n"),
            "{line}"
        );
        for (reason, field) in [
            (PositionUnavailable::OutsideCalibration, "OutsideCalibration"),
            (PositionUnavailable::OtherAxis, "OtherAxis"),
            (PositionUnavailable::NoReading, "NoReading"),
        ] {
            line.clear();
            format_sample(sample, block, Some(Err(reason)), &mut line).unwrap();
            let expected = std::format!(" block=4294967295 position_unavailable={field}\r\n");
            assert!(line.ends_with(&expected), "{line}");
        }
    }
}
