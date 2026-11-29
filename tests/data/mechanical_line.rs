// Сгенерировано командой lvdt mechanical-calibration --rust: separate-ratio, степень 1, точек 9.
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
        half_span:    Micrometers(40.0),
        coefficients: [
            -4.444444444448889e-7,
            0.14112493333333334,
            0.0,
            0.0,
            0.0,
            0.0,
        ],
    };
    let domain = [Normalized(-3.0), Normalized(3.0)];
    let scale = MechanicalScale::new(
        Axis::SeparateRatio,
        curve,
        domain,
        ElectricalValue(-0.134403),
        ElectricalValue(0.134401),
        ElectricalValue(7.6e-5),
    );
    Some(scale.unwrap())
}
