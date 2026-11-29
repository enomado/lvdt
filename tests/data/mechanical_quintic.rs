// Сгенерировано командой lvdt mechanical-calibration --rust: separate-ratio, степень 5, точек 9.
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
            1.8741258741091114e-6,
            0.16011201212121282,
            -1.4806526806382866e-5,
            -0.025973575757578173,
            1.2531468531326459e-5,
            0.00026453333333503585,
        ],
    };
    let domain = [Normalized(-1.4595895096715834), Normalized(1.4606583031860207)];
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
