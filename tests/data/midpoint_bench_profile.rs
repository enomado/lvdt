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
    profile.set_phase(PgaGain::X2, PgaGain::X2, PhaseCalibration::new(Radians(-0.17517371)).unwrap());
    profile.set_phase(PgaGain::X2, PgaGain::X4, PhaseCalibration::new(Radians(-0.27334848)).unwrap());
    profile.set_phase(PgaGain::X2, PgaGain::X8, PhaseCalibration::new(Radians(-0.37152323)).unwrap());
    profile.set_phase(PgaGain::X2, PgaGain::X16, PhaseCalibration::new(Radians(-0.469698)).unwrap());
    profile.set_phase(PgaGain::X2, PgaGain::X32, PhaseCalibration::new(Radians(-0.56787276)).unwrap());
    profile.set_phase(PgaGain::X2, PgaGain::X64, PhaseCalibration::new(Radians(-0.6660476)).unwrap());
    profile.set_phase(PgaGain::X4, PgaGain::X2, PhaseCalibration::new(Radians(-0.076998934)).unwrap());
    profile.set_phase(PgaGain::X4, PgaGain::X4, PhaseCalibration::new(Radians(-0.1751737)).unwrap());
    profile.set_phase(PgaGain::X4, PgaGain::X8, PhaseCalibration::new(Radians(-0.27334848)).unwrap());
    profile.set_phase(PgaGain::X4, PgaGain::X16, PhaseCalibration::new(Radians(-0.37152326)).unwrap());
    profile.set_phase(PgaGain::X4, PgaGain::X32, PhaseCalibration::new(Radians(-0.469698)).unwrap());
    profile.set_phase(PgaGain::X4, PgaGain::X64, PhaseCalibration::new(Radians(-0.5678728)).unwrap());
    profile.set_phase(PgaGain::X8, PgaGain::X2, PhaseCalibration::new(Radians(0.021175837)).unwrap());
    profile.set_phase(PgaGain::X8, PgaGain::X4, PhaseCalibration::new(Radians(-0.07699893)).unwrap());
    profile.set_phase(PgaGain::X8, PgaGain::X8, PhaseCalibration::new(Radians(-0.1751737)).unwrap());
    profile.set_phase(PgaGain::X8, PgaGain::X16, PhaseCalibration::new(Radians(-0.27334848)).unwrap());
    profile.set_phase(PgaGain::X8, PgaGain::X32, PhaseCalibration::new(Radians(-0.37152323)).unwrap());
    profile.set_phase(PgaGain::X8, PgaGain::X64, PhaseCalibration::new(Radians(-0.46969804)).unwrap());
    profile.set_phase(PgaGain::X16, PgaGain::X2, PhaseCalibration::new(Radians(0.119350605)).unwrap());
    profile.set_phase(PgaGain::X16, PgaGain::X4, PhaseCalibration::new(Radians(0.021175837)).unwrap());
    profile.set_phase(PgaGain::X16, PgaGain::X8, PhaseCalibration::new(Radians(-0.07699893)).unwrap());
    profile.set_phase(PgaGain::X16, PgaGain::X16, PhaseCalibration::new(Radians(-0.17517371)).unwrap());
    profile.set_phase(PgaGain::X16, PgaGain::X32, PhaseCalibration::new(Radians(-0.27334845)).unwrap());
    profile.set_phase(PgaGain::X16, PgaGain::X64, PhaseCalibration::new(Radians(-0.37152326)).unwrap());
    profile.set_phase(PgaGain::X32, PgaGain::X2, PhaseCalibration::new(Radians(0.21752538)).unwrap());
    profile.set_phase(PgaGain::X32, PgaGain::X4, PhaseCalibration::new(Radians(0.11935062)).unwrap());
    profile.set_phase(PgaGain::X32, PgaGain::X8, PhaseCalibration::new(Radians(0.021175852)).unwrap());
    profile.set_phase(PgaGain::X32, PgaGain::X16, PhaseCalibration::new(Radians(-0.07699893)).unwrap());
    profile.set_phase(PgaGain::X32, PgaGain::X32, PhaseCalibration::new(Radians(-0.17517368)).unwrap());
    profile.set_phase(PgaGain::X32, PgaGain::X64, PhaseCalibration::new(Radians(-0.27334848)).unwrap());
    profile.set_phase(PgaGain::X64, PgaGain::X2, PhaseCalibration::new(Radians(0.31570014)).unwrap());
    profile.set_phase(PgaGain::X64, PgaGain::X4, PhaseCalibration::new(Radians(0.21752536)).unwrap());
    profile.set_phase(PgaGain::X64, PgaGain::X8, PhaseCalibration::new(Radians(0.119350605)).unwrap());
    profile.set_phase(PgaGain::X64, PgaGain::X16, PhaseCalibration::new(Radians(0.021175822)).unwrap());
    profile.set_phase(PgaGain::X64, PgaGain::X32, PhaseCalibration::new(Radians(-0.07699893)).unwrap());
    profile.set_phase(PgaGain::X64, PgaGain::X64, PhaseCalibration::new(Radians(-0.17517374)).unwrap());
    Some(profile)
}
