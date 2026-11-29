// Сгенерировано командой lvdt mechanical-calibration --rust: midpoint-ratio, степень 5, точек 9.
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
            4.727272726959129e-6,
            0.9601233892773903,
            -6.593939393710407e-5,
            -0.15462317016317498,
            6.787878787668732e-5,
            0.000848410256414219,
        ],
    };
    let domain = [Normalized(-1.4522787119708758), Normalized(1.4532679586901405)];
    let scale = MechanicalScale::new(
        Axis::MidpointRatio,
        curve,
        domain,
        ElectricalValue(-0.806345),
        ElectricalValue(0.806353),
        ElectricalValue(0.000575),
    );
    Some(scale.unwrap())
}
