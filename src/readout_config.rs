//! Input calibration and readout configuration for the board.

use crate::measurement::{
    InputCalibration,
    InputChannel,
    PeakVolts,
    Polarity,
    Readout,
    RmsVolts,
    SeparateSecondaries,
    SignalLimits,
    VoltsPerAdcCount,
};
use crate::{
    firmware,
    mechanical_scale,
};
// The generated `midpoint_profile` names its types through `firmware`,
// `measurement` and `pga`; the `None` stub uses only `firmware`.
#[allow(unused_imports)]
use crate::{
    measurement,
    pga,
};

pub(crate) const SEPARATE_VOLTS_PER_COUNT: VoltsPerAdcCount = VoltsPerAdcCount(3.3 / 4096.0);

/// Electrical model for the separate secondaries. The common nominal ADC
/// scale cancels in the ratio. Firmware applies publication limits to the
/// calculated reading when it constructs a frame.
pub fn separate_readout() -> Readout {
    let input = |channel| InputCalibration::new(channel, SEPARATE_VOLTS_PER_COUNT, Polarity::Normal).unwrap();
    let limits = SignalLimits::new(PeakVolts(0.000001), RmsVolts(3.3)).unwrap();
    Readout::Separate(
        SeparateSecondaries::new(
            input(InputChannel::A),
            input(InputChannel::B),
            limits,
            limits,
            Polarity::Normal,
        )
        .unwrap(),
    )
}

/// Generate from bench measurements with `lvdt midpoint-profile`.
/// See docs/BENCH_PROFILE.md for the required monitor route and calibration.
/// No independent sensor continuity source is implemented on this board.
/// The generated function names its types through the module imports above.
pub fn midpoint_profile() -> Option<firmware::MidpointProfile> {
    None
}

/// Mechanical scale of the board: position in µm from the electrical
/// readout. Replace with the output of `lvdt mechanical-calibration --rust`
/// for a bench table, see docs/MECHANICAL.md. The generated function names
/// its types through the `mechanical_scale` import above. None until the
/// travel of this sensor has been measured on the bench.
pub fn mechanical_calibration() -> Option<mechanical_scale::MechanicalScale> {
    None
}
