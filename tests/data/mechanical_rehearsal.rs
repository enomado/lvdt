// Сгенерировано командой lvdt mechanical-calibration --rust: separate-ratio, степень 5, точек 7.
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
        half_span:    Micrometers(30.0),
        coefficients: [
            -3.2802191362376605e-17,
            0.11999279999999965,
            2.3960283000092397e-16,
            -0.010821374999999031,
            -2.129389891686795e-16,
            4.65749999994009e-5,
        ],
    };
    let domain = [Normalized(-1.9492906794303142), Normalized(1.9492906794302245)];
    let scale = MechanicalScale::new(
        Axis::SeparateRatio,
        curve,
        domain,
        ElectricalValue(-0.109218),
        ElectricalValue(0.109218),
        ElectricalValue(0.000303),
    );
    Some(scale.unwrap())
}
