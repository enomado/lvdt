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
            1.012335283835378e-6,
            0.422319426826457,
            -2.563848694523136e-6,
            0.046853962604984783,
            1.5198229147827763e-6,
            -0.01890638943144188,
        ],
    };
    let domain = [Normalized(-1.7274237558124068), Normalized(1.7274544752995653)];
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
