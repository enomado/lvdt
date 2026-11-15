//! Board-specific midpoint setup boundary. UI selection cannot establish wiring.

use crate::firmware::MidpointProfile;

/// Populate only after declaring the measured monitor route, A/B roles,
/// volts/count including fixed gains/dividers, polarities, absolute residual
/// limits and off-null phase for each used PGA pair. See docs/MIDPOINT.md.
/// No independent sensor continuity source is implemented on this board.
pub fn midpoint_profile() -> Option<MidpointProfile> {
    None
}
