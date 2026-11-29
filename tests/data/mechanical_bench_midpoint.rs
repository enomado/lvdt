// Сгенерировано командой lvdt mechanical-calibration --rust: midpoint-ratio, степень 5, точек 7.
pub fn mechanical_calibration() -> Option<mechanical_scale::MechanicalScale> {
    use mechanical_scale::{
        Axis,
        ElectricalValue,
        MechanicalScale,
        Micrometers,
        Normalized,
        Polynomial,
    };

    let curve = Polynomial {
        centre:       Micrometers(0.0),
        half_span:    Micrometers(70.0),
        coefficients: [
            -6.748901893970425e-7,
            0.40353738636195163,
            1.7092324643938802e-6,
            0.04337163348195748,
            -1.0132152777720067e-6,
            -0.006817019843909064,
        ],
    };
    let domain = [Normalized(-2.417353457926888), Normalized(2.417277911031057)];
    let scale = MechanicalScale::new(
        Axis::MidpointRatio,
        curve,
        domain,
        ElectricalValue(-0.440092),
        ElectricalValue(0.440092),
        ElectricalValue(0.0),
    );
    Some(scale.unwrap())
}
