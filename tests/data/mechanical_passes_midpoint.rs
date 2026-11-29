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
            6.748901892264683e-7,
            0.42231705221107396,
            -1.709232462891977e-6,
            0.04686208320326857,
            1.0132152763816432e-6,
            -0.01891213541434254,
        ],
    };
    let domain = [Normalized(-1.7273021551792436), Normalized(1.727322627541092)];
    let scale = MechanicalScale::new(
        Axis::MidpointRatio,
        curve,
        domain,
        ElectricalValue(-0.450267),
        ElectricalValue(0.450267),
        ElectricalValue(0.0),
    );
    Some(scale.unwrap())
}
