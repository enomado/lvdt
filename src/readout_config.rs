//! Input calibration and readout configuration for the board.

use crate::firmware::MidpointProfile;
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

/// Populate only after declaring the measured monitor route, A/B roles,
/// volts/count including fixed gains/dividers, polarities, absolute residual
/// limits and off-null phase for each used PGA pair. See docs/MIDPOINT.md.
/// No independent sensor continuity source is implemented on this board.
pub fn midpoint_profile() -> Option<MidpointProfile> {
    None
}
