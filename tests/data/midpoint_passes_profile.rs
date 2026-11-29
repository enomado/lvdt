// Сгенерировано командой lvdt midpoint-profile.
pub fn midpoint_profile() -> Option<firmware::MidpointProfile> {
    use firmware::MidpointProfile;
    use measurement::{InputCalibration, InputChannel, MidpointInputs, MidpointNormalization, PeakVolts, PhaseCalibration, Polarity, Radians, RmsVolts, SignalLimits, VoltsPerAdcCount};
    use pga::PgaGain;
    let signal = InputCalibration::new(InputChannel::A, VoltsPerAdcCount(0.0016113281), Polarity::Normal).unwrap();
    let reference = InputCalibration::new(InputChannel::B, VoltsPerAdcCount(0.0064453124), Polarity::Inverted).unwrap();
    let limits = SignalLimits::new(PeakVolts(0.0001), RmsVolts(0.04)).unwrap();
    let inputs = MidpointInputs::new(signal, reference, RmsVolts(0.2), limits).unwrap();
    let mut profile = MidpointProfile::new(inputs, MidpointNormalization::ReferencePeakRatio, Polarity::Normal);
    profile.set_pga_scales(
        [0.0014648438, 0.0014386858, 0.0014134457, 0.001389076, 0.0013655324, 0.0013427733].map(VoltsPerAdcCount),
        [0.008056641, 0.007860137, 0.007672991, 0.0074945493, 0.0073242188, 0.0071614585].map(VoltsPerAdcCount),
    ).unwrap();
    profile.set_phase(PgaGain::X2, PgaGain::X2, PhaseCalibration::new(Radians(-0.14912026)).unwrap());
    profile.set_phase(PgaGain::X2, PgaGain::X4, PhaseCalibration::new(Radians(-0.24729502)).unwrap());
    profile.set_phase(PgaGain::X2, PgaGain::X8, PhaseCalibration::new(Radians(-0.34546977)).unwrap());
    profile.set_phase(PgaGain::X2, PgaGain::X16, PhaseCalibration::new(Radians(-0.44364455)).unwrap());
    profile.set_phase(PgaGain::X2, PgaGain::X32, PhaseCalibration::new(Radians(-0.54181933)).unwrap());
    profile.set_phase(PgaGain::X2, PgaGain::X64, PhaseCalibration::new(Radians(-0.63999414)).unwrap());
    profile.set_phase(PgaGain::X4, PgaGain::X2, PhaseCalibration::new(Radians(-0.05094548)).unwrap());
    profile.set_phase(PgaGain::X4, PgaGain::X4, PhaseCalibration::new(Radians(-0.14912024)).unwrap());
    profile.set_phase(PgaGain::X4, PgaGain::X8, PhaseCalibration::new(Radians(-0.247295)).unwrap());
    profile.set_phase(PgaGain::X4, PgaGain::X16, PhaseCalibration::new(Radians(-0.3454698)).unwrap());
    profile.set_phase(PgaGain::X4, PgaGain::X32, PhaseCalibration::new(Radians(-0.44364455)).unwrap());
    profile.set_phase(PgaGain::X4, PgaGain::X64, PhaseCalibration::new(Radians(-0.54181933)).unwrap());
    profile.set_phase(PgaGain::X8, PgaGain::X2, PhaseCalibration::new(Radians(0.047229294)).unwrap());
    profile.set_phase(PgaGain::X8, PgaGain::X4, PhaseCalibration::new(Radians(-0.050945472)).unwrap());
    profile.set_phase(PgaGain::X8, PgaGain::X8, PhaseCalibration::new(Radians(-0.14912024)).unwrap());
    profile.set_phase(PgaGain::X8, PgaGain::X16, PhaseCalibration::new(Radians(-0.24729502)).unwrap());
    profile.set_phase(PgaGain::X8, PgaGain::X32, PhaseCalibration::new(Radians(-0.34546977)).unwrap());
    profile.set_phase(PgaGain::X8, PgaGain::X64, PhaseCalibration::new(Radians(-0.44364458)).unwrap());
    profile.set_phase(PgaGain::X16, PgaGain::X2, PhaseCalibration::new(Radians(0.14540406)).unwrap());
    profile.set_phase(PgaGain::X16, PgaGain::X4, PhaseCalibration::new(Radians(0.047229294)).unwrap());
    profile.set_phase(PgaGain::X16, PgaGain::X8, PhaseCalibration::new(Radians(-0.050945472)).unwrap());
    profile.set_phase(PgaGain::X16, PgaGain::X16, PhaseCalibration::new(Radians(-0.14912026)).unwrap());
    profile.set_phase(PgaGain::X16, PgaGain::X32, PhaseCalibration::new(Radians(-0.247295)).unwrap());
    profile.set_phase(PgaGain::X16, PgaGain::X64, PhaseCalibration::new(Radians(-0.3454698)).unwrap());
    profile.set_phase(PgaGain::X32, PgaGain::X2, PhaseCalibration::new(Radians(0.24357884)).unwrap());
    profile.set_phase(PgaGain::X32, PgaGain::X4, PhaseCalibration::new(Radians(0.14540407)).unwrap());
    profile.set_phase(PgaGain::X32, PgaGain::X8, PhaseCalibration::new(Radians(0.04722931)).unwrap());
    profile.set_phase(PgaGain::X32, PgaGain::X16, PhaseCalibration::new(Radians(-0.050945472)).unwrap());
    profile.set_phase(PgaGain::X32, PgaGain::X32, PhaseCalibration::new(Radians(-0.14912023)).unwrap());
    profile.set_phase(PgaGain::X32, PgaGain::X64, PhaseCalibration::new(Radians(-0.24729504)).unwrap());
    profile.set_phase(PgaGain::X64, PgaGain::X2, PhaseCalibration::new(Radians(0.3417536)).unwrap());
    profile.set_phase(PgaGain::X64, PgaGain::X4, PhaseCalibration::new(Radians(0.24357882)).unwrap());
    profile.set_phase(PgaGain::X64, PgaGain::X8, PhaseCalibration::new(Radians(0.14540406)).unwrap());
    profile.set_phase(PgaGain::X64, PgaGain::X16, PhaseCalibration::new(Radians(0.04722928)).unwrap());
    profile.set_phase(PgaGain::X64, PgaGain::X32, PhaseCalibration::new(Radians(-0.050945472)).unwrap());
    profile.set_phase(PgaGain::X64, PgaGain::X64, PhaseCalibration::new(Radians(-0.14912029)).unwrap());
    Some(profile)
}
