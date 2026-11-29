use core::fmt::Write as _;

use embedded_graphics::Drawable;
use embedded_graphics::draw_target::DrawTarget;
use embedded_graphics::mono_font::MonoTextStyleBuilder;
use embedded_graphics::pixelcolor::BinaryColor;
use embedded_graphics::prelude::Point;
use embedded_graphics::text::{
    Baseline,
    Text,
};
use profont::PROFONT_14_POINT;

use crate::firmware::{
    ReadoutError,
    ReadoutFrame,
    ReadoutMode,
};
use crate::iq::{
    ChannelStats,
    DemodulatedSample,
    Iq,
    REFERENCE_MAGNITUDE_I64,
    channel_quality,
};
use crate::measurement::{
    ElectricalReading,
    InputChannel,
    InputFault,
    MeasurementError,
    MidpointResponse,
};
use crate::mechanical_scale::{
    MechanicalScale,
    Micrometers,
    PositionUnavailable,
};
use crate::pga::PgaGain;

#[cfg(any(target_arch = "arm", test))]
pub mod oled;

/// Режим экрана. Переключается одной USER‑кнопкой по «фонарным» паттернам:
/// short → Status (по умолчанию), double‑short → Phase, long → Position,
/// long+short+short → Raw debug. LL отдельно меняет способ съёма в main.rs.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum ScreenMode {
    /// Раздельно: магнитуда/качество/gain. Средняя точка: измеренная опора.
    #[default]
    Status,
    /// Раздельно: фаза относительно DAC. Средняя точка: калиброванные I/Q.
    Phase,
    /// Раздельно: `(B−A)/(B+A)`. Средняя точка: знаковые I/Q в В или В/В.
    Position,
    /// Раздельно: рельсы/форма. Средняя точка: приобретённые gain и рельсы.
    Raw,
}

pub fn render<D>(
    display: &mut D,
    frame: Option<&ReadoutFrame>,
    selected: ReadoutMode,
    mode: ScreenMode,
    mechanical: Option<&MechanicalScale>,
) -> Result<(), D::Error>
where
    D: DrawTarget<Color = BinaryColor>,
{
    // PROFONT_14_POINT — 10×17, ширина та же что у FONT_10X20, но высота
    // 17 → две строки 0+15 укладываются в 32 px без жёсткой обрезки снизу,
    // и нули без слеша (типографически приятнее).
    let style = MonoTextStyleBuilder::new()
        .font(&PROFONT_14_POINT)
        .text_color(BinaryColor::On)
        .build();

    let (top, bot) = match frame.filter(|frame| frame.mode == selected) {
        Some(frame) => format_screen(frame, mode, mechanical),
        None => {
            (
                line(match selected {
                    ReadoutMode::Separate => "SEP WAIT",
                    ReadoutMode::Midpoint => "MID WAIT",
                }),
                line("ACQUIRING"),
            )
        }
    };

    Text::with_baseline(&top, Point::new(0, 0), style, Baseline::Top).draw(display)?;
    Text::with_baseline(&bot, Point::new(0, 15), style, Baseline::Top).draw(display)?;
    Ok(())
}

pub type Line = heapless::String<16>;

fn line(text: &str) -> Line {
    Line::try_from(text).unwrap()
}

/// Screen of a frame on a board with an optional mechanical scale. With a
/// scale the position screen shows µm, or `OUT OF RANGE` past the
/// calibrated travel, above the electrical readout it was converted from.
/// Frames without a reading or of another axis keep the electrical screen.
/// The conversion is a software-float bisection; it runs only for the
/// position screen and only in the display task.
pub fn format_screen(
    frame: &ReadoutFrame,
    mode: ScreenMode,
    mechanical: Option<&MechanicalScale>,
) -> (Line, Line) {
    let electrical = format_frame(frame, mode);
    let (ScreenMode::Position, Some(scale)) = (mode, mechanical) else {
        return electrical;
    };
    let top = match frame.position(scale) {
        Ok(x) => {
            let verified = frame.reading.is_ok_and(|measurement| measurement.is_verified());
            position_line(if verified { '.' } else { '?' }, x)
        }
        Err(PositionUnavailable::OutsideCalibration) => line("OUT OF RANGE"),
        Err(PositionUnavailable::OtherAxis | PositionUnavailable::NoReading) => return electrical,
    };
    (top, electrical.0)
}

fn position_line(qualification: char, x: Micrometers) -> Line {
    // 12 columns, "X?+1234.56um": the value gets eight, with two decimals
    // below 1 cm, one below 10 cm and none beyond.
    let decimals = match x.0.abs() {
        magnitude if magnitude < 9999.995 => 2,
        magnitude if magnitude < 99999.95 => 1,
        _ => 0,
    };
    let mut text = Line::new();
    // |x| ≤ MAX_TRAVEL = 10⁷ µm takes at most 13 of the 16 characters.
    write!(&mut text, "X{}{:>+8.*}um", qualification, decimals, x.0).unwrap();
    text
}

/// Text and raster rendering share one formatter; midpoint never uses the
/// individual-winding low-signal/THD diagnostic for its differential null.
pub fn format_frame(frame: &ReadoutFrame, mode: ScreenMode) -> (Line, Line) {
    let window = &frame.window;
    let demod = &window.sample;
    if frame.mode == ReadoutMode::Separate {
        return match mode {
            ScreenMode::Status => format_status(demod, window.gain_a, window.gain_b),
            ScreenMode::Phase => format_phase(demod, window.gain_a, window.gain_b),
            ScreenMode::Position => format_position(frame),
            ScreenMode::Raw => format_raw(demod),
        };
    }
    let measurement = match frame.reading {
        Ok(measurement) => measurement,
        Err(error) => {
            return (
                line(match error {
                    ReadoutError::MidpointSetup => "MID SETUP",
                    ReadoutError::PhaseUncalibrated => "MID PHASE",
                    ReadoutError::Measurement(_) => "MID --",
                }),
                match error {
                    ReadoutError::MidpointSetup => line("NO PROFILE"),
                    ReadoutError::PhaseUncalibrated => gain_line(window.gain_a, window.gain_b),
                    ReadoutError::Measurement(error) => measurement_error_line(error),
                },
            );
        }
    };
    let ElectricalReading::Midpoint(value) = measurement.electrical else {
        unreachable!("frame mode matches readout")
    };
    let qualification = if measurement.is_verified() { '.' } else { '?' };
    match mode {
        ScreenMode::Position | ScreenMode::Phase => {
            // Rectangular response is defined at zero. No atan2 of the
            // differential input, phase unwrapping or direction by magnitude.
            let (i, q, unit) = match value.response {
                MidpointResponse::InputPeakVolts(v) => (v.in_phase.0, v.quadrature.0, 'v'),
                MidpointResponse::ReferencePeakRatio(v) => (v.in_phase.0, v.quadrature.0, 'r'),
            };
            (
                component_line('I', qualification, i, unit),
                component_line('Q', qualification, q, unit),
            )
        }
        ScreenMode::Status => {
            let mut top = Line::new();
            write!(&mut top, "MID{} REF", qualification).unwrap();
            (
                top,
                component_line('R', qualification, value.reference_peak.0, 'v'),
            )
        }
        ScreenMode::Raw => {
            let mut bot = Line::new();
            write!(
                &mut bot,
                "{}A{:03} B{:03}",
                qualification,
                demod.stats_a.sat_count.min(999),
                demod.stats_b.sat_count.min(999)
            )
            .unwrap();
            (gain_line(window.gain_a, window.gain_b), bot)
        }
    }
}

fn component_line(axis: char, qualification: char, value: f32, unit: char) -> Line {
    let mut text = Line::new();
    // A two-digit negative exponent consumes one extra OLED column.
    if value != 0.0 && value.abs() < 1.0e-9 {
        write!(&mut text, "M{}{}{:+.1e}{}", axis, qualification, value, unit).unwrap();
    } else {
        write!(&mut text, "M{}{}{:+.2e}{}", axis, qualification, value, unit).unwrap();
    }
    text
}

fn gain_line(a: PgaGain, b: PgaGain) -> Line {
    let mut text = Line::new();
    write!(&mut text, "Ax{} Bx{}", a.as_num(), b.as_num()).unwrap();
    text
}

fn measurement_error_line(error: MeasurementError) -> Line {
    match error {
        MeasurementError::NoExcitation => line("NO EXCIT"),
        MeasurementError::SensorFault => line("SENSOR FAULT"),
        MeasurementError::LowCombinedAmplitude => line("LOW SUM"),
        MeasurementError::Input { channel, fault } => {
            let mut text = Line::new();
            write!(
                &mut text,
                "{} {}",
                match channel {
                    InputChannel::A => 'A',
                    InputChannel::B => 'B',
                },
                match fault {
                    InputFault::Clipping => "CLIP",
                    InputFault::LowFundamental => "LOW",
                    InputFault::ExcessResidual => "RESIDUAL",
                    InputFault::ExcessDistortion => "DISTORTION",
                    InputFault::InvalidStatistics => "BAD STATS",
                }
            )
            .unwrap();
            text
        }
        MeasurementError::InvalidCalibrationLevel | MeasurementError::CalibrationSignalTooSmall => {
            line("CAL LEVEL")
        }
        MeasurementError::NonFinite => line("NONFINITE"),
    }
}

fn format_status(demod: &DemodulatedSample, gain_a: PgaGain, gain_b: PgaGain) -> (Line, Line) {
    let a = demod.a.deviation();
    let b = demod.b.deviation();
    let qa = channel_quality(demod.a, demod.stats_a);
    let qb = channel_quality(demod.b, demod.stats_b);
    (
        format_channel('A', qa.symbol(), gain_a, a.mag_pct),
        format_channel('B', qb.symbol(), gain_b, b.mag_pct),
    )
}

fn format_channel(label: char, symbol: char, gain: PgaGain, mag_pct: f32) -> Line {
    // 12 cols × 10 px FONT_10X20 ровно влезает в 128px ширину OLED:
    //   "AS x64 100.0%" не лезет, поэтому жертвуем разрядом процента
    //   и выкидываем разделитель: "ASx64 100.0%" = 12 chars exactly.
    // {:<2} right‑pads gain до двух знаков, чтобы '×2' и '×64' выглядели в столбик.
    let mut buf = Line::new();
    let _ = write!(
        &mut buf,
        "{}{}x{:<2}{:>6.1}%",
        label,
        symbol,
        gain.as_num(),
        mag_pct
    );
    buf
}

fn format_phase(demod: &DemodulatedSample, gain_a: PgaGain, gain_b: PgaGain) -> (Line, Line) {
    let a = demod.a.deviation();
    let b = demod.b.deviation();
    let qa = channel_quality(demod.a, demod.stats_a);
    let qb = channel_quality(demod.b, demod.stats_b);
    (
        if qa.ok() {
            format_phase_line('A', qa.symbol(), gain_a, a.phase_mrad)
        } else {
            line("A phase --")
        },
        if qb.ok() {
            format_phase_line('B', qb.symbol(), gain_b, b.phase_mrad)
        } else {
            line("B phase --")
        },
    )
}

fn format_phase_line(label: char, symbol: char, gain: PgaGain, phase_mrad: f32) -> Line {
    // Градусы влезают компактнее, чем mrad: ±180 — 4 знака со знаком.
    // "A.x64 -180d" = 11 chars; gain x2 → "A.x2  -180d" = 11.
    let phase_deg = phase_mrad * (180.0 / core::f32::consts::PI / 1000.0);
    // Клампим в [-180,180] на случай шумовых atan2 выбросов.
    let phase_deg = phase_deg.clamp(-180.0, 180.0);
    let mut buf = Line::new();
    let _ = write!(
        &mut buf,
        "{}{}x{:<2}{:>+5.0}d",
        label,
        symbol,
        gain.as_num(),
        phase_deg,
    );
    buf
}

fn format_position(frame: &ReadoutFrame) -> (Line, Line) {
    let mut top = Line::new();
    if let Ok(measurement) = frame.reading {
        let ElectricalReading::Separate(value) = measurement.electrical else {
            unreachable!("separate screen")
        };
        let pos_pct = value.difference_over_sum.0 * 100.0;
        // "POS? +12.34%" и "POS?-100.00%" укладываются в 12 колонок.
        let qualification = if measurement.is_verified() { '.' } else { '?' };
        let _ = write!(
            &mut top,
            "POS{}{:>+7.2}%",
            qualification,
            pos_pct.clamp(-100.0, 100.0)
        );
    } else {
        let _ = write!(&mut top, "POS    --  ");
    }
    if let Err(ReadoutError::Measurement(error @ MeasurementError::LowCombinedAmplitude)) = frame.reading {
        return (top, measurement_error_line(error));
    }

    let window = &frame.window;
    let demod = &window.sample;
    let qa = channel_quality(demod.a, demod.stats_a);
    let qb = channel_quality(demod.b, demod.stats_b);
    // Краткая диагностика каналов в окне, из которого получен результат.
    let mut bot = Line::new();
    let _ = write!(
        &mut bot,
        "A{}x{:<2} B{}x{:<2}",
        qa.symbol(),
        window.gain_a.as_num(),
        qb.symbol(),
        window.gain_b.as_num(),
    );
    (top, bot)
}

fn format_raw(demod: &DemodulatedSample) -> (Line, Line) {
    (
        format_raw_line('A', demod.a, demod.stats_a),
        format_raw_line('B', demod.b, demod.stats_b),
    )
}

fn format_raw_line(label: char, iq: Iq, stats: ChannelStats) -> Line {
    // sat_count трёхзначно при сильном клиппинге + sine purity (~ глиф):
    // fund_energy / total_energy в %. Чистый синус → 99.9, полный square
    // wave → ~81 (8/π² от total в первой гармонике), DC‑offset / асимметричный
    // hard clip → ближе к нулю. Формат: "AS000 ~99.9%" = 12 chars, либо
    // "AS000 ~  --%" при low signal.
    //
    // Почему purity, а не доля гармоник: при обрыве/жёстком клиппинге
    // отношение (total−fund)/total легко уходит к 99.9 и теряет различимость
    // между «много гармоник» и «фундаментала вообще нет». Прямой fund/total
    // монотонно отражает «насколько форма похожа на синус».
    let mag_sq = (iq.i as i64) * (iq.i as i64) + (iq.q as i64) * (iq.q as i64);
    let sat = stats.sat_count.min(999);
    let mut buf = Line::new();

    // При обрыве вторички / отсутствии возбуждения mag_sq → 0, а stats.sq_sum
    // = energy ADC‑шума → не ноль. fund/total → 0, формально валидно, но
    // визуально нет смысла отличать «обрыв» от «жёсткий DC clip» — оба ≈ 0%.
    // Тот же порог 1% от REFERENCE, что и в channel_quality::low_signal.
    let ref_sq = REFERENCE_MAGNITUDE_I64 * REFERENCE_MAGNITUDE_I64;
    if mag_sq < ref_sq / 10_000 {
        let _ = write!(&mut buf, "{}S{:0>3} ~  --%", label, sat);
        return buf;
    }

    let total = stats.sq_sum.max(0) as f32;
    // fund_energy = mag_sq / (IQ_AMPLITUDE^2 · LUT_LEN/2) — тот же делитель,
    // что в channel_quality. Для идеального loopback fund немного >total из‑за
    // округления LUT, поэтому clamp до 99.9 (4 chars width).
    let fund_denom = (crate::lut::IQ_AMPLITUDE as i64).pow(2) * (crate::lut::LUT_LEN as i64 / 2);
    let fund = (mag_sq / fund_denom.max(1)) as f32;
    let sine_pct = if total > 0.0 {
        (fund / total * 100.0).clamp(0.0, 99.9)
    } else {
        0.0
    };
    let _ = write!(&mut buf, "{}S{:0>3} ~{:>4.1}%", label, sat, sine_pct);
    buf
}

#[cfg(test)]
mod tests {
    use super::*;

    fn position(demod: &DemodulatedSample, a: PgaGain, b: PgaGain) -> (Line, Line) {
        let frame = crate::firmware::Firmware::new(1, None).measure_window(
            crate::measurement::MeasuredWindow {
                sample: *demod,
                gain_a: a,
                gain_b: b,
            },
            crate::measurement::DiagnosticEvidence {
                excitation: crate::measurement::ExcitationEvidence::Unverified,
                sensor:     crate::measurement::SensorIntegrity::Unverified,
            },
        );
        format_position(&frame)
    }
    use crate::iq::{
        ChannelStats,
        Iq,
    };
    use crate::lut::{
        ADC_MID_SCALE,
        DAC_SINE_LUT,
        LUT_LEN,
        SINE_LUT_I16,
    };
    use crate::pga::PgaGain;

    #[test]
    fn formats_pct_with_gain() {
        // 12 cols максимум при FONT_10X20 на 128‑pixel OLED. {:<2} пэдит
        // gain до двух знаков пробелом справа, {:>6.1}% даёт 7 chars, префикс
        // "X.xN" — 4 или 5 chars (в зависимости от двузначности gain).
        assert_eq!(
            format_channel('A', '.', PgaGain::X2, 95.4).as_str(),
            "A.x2   95.4%"
        );
        assert_eq!(
            format_channel('B', 'L', PgaGain::X64, 0.0).as_str(),
            "BLx64   0.0%"
        );
        assert_eq!(
            format_channel('A', 'S', PgaGain::X16, 100.0).as_str(),
            "ASx16 100.0%"
        );
    }

    #[test]
    fn phase_line_clamps_and_fits_12_cols() {
        // π rad = 180°. format должен дать ровно ≤12 chars и не вылететь
        // за рельсы из‑за noise atan2.
        let max = format_phase_line('A', '.', PgaGain::X64, 4000.0); // > π
        assert!(max.len() <= 12, "'{}' too wide", max);
        assert_eq!(max.as_str(), "A.x64 +180d");
        let min = format_phase_line('B', 'S', PgaGain::X2, -4000.0);
        assert_eq!(min.as_str(), "BSx2  -180d");
        let zero = format_phase_line('A', '.', PgaGain::X4, 0.0);
        assert_eq!(zero.as_str(), "A.x4    +0d");
    }

    #[test]
    fn position_centred_when_a_eq_b() {
        // Симметрия: оба канала видят полный loopback с одним и тем же
        // gain → POS = 0.00%.
        let mut block = [0_u32; LUT_LEN];
        for (k, sample) in block.iter_mut().enumerate() {
            let centred = (SINE_LUT_I16[k] as i32 * 9 / 10 + ADC_MID_SCALE) as u16;
            *sample = crate::iq::pack_dual_adc(centred, centred);
        }
        let demod = crate::iq::demodulate_block(&block, 0);
        let (top, bot) = position(&demod, PgaGain::X4, PgaGain::X4);
        assert_eq!(top.as_str(), "POS?  +0.00%");
        // bot — qualifier+gains; A и B одинаковые, лишь бы влезло.
        assert!(bot.len() <= 12, "'{}' too wide", bot);
    }

    #[test]
    fn position_skewed_when_b_dominates() {
        // A молчит (mid-scale), B даёт полный синус → POS должен быть +100%.
        let mut block = [0_u32; LUT_LEN];
        for (k, sample) in block.iter_mut().enumerate() {
            let b = (SINE_LUT_I16[k] as i32 * 9 / 10 + ADC_MID_SCALE) as u16;
            *sample = crate::iq::pack_dual_adc(ADC_MID_SCALE as u16, b);
        }
        let demod = crate::iq::demodulate_block(&block, 0);
        let (top, _bot) = position(&demod, PgaGain::X4, PgaGain::X4);
        // Канал A low-signal, поэтому позицию не показываем: это невалидная
        // LVDT-пара, даже если формула дала бы +100%.
        assert_eq!(top.as_str(), "POS    --  ");
    }

    #[test]
    fn position_normalises_by_gain() {
        // Если A на ×4 и B на ×16, и обе вторички видят одинаковую амплитуду
        // на входе, то raw mag_b будет в 4× больше. После нормализации
        // на gain — обе равны, POS должна быть 0.
        // Эмулируем: оба ADC видят DAC sine, gain "виртуально" разные.
        let mut block = [0_u32; LUT_LEN];
        for (k, sample) in block.iter_mut().enumerate() {
            let centred = (SINE_LUT_I16[k] as i32 * 9 / 10 + ADC_MID_SCALE) as u16;
            *sample = crate::iq::pack_dual_adc(centred, centred);
        }
        let demod = crate::iq::demodulate_block(&block, 0);
        // Подменяем mag_b в 4× больше, чтобы сэмулировать «B на gain×4
        // относительно A». normalised_mag должна вернуть равные.
        // Прямо в этом тесте мы передаём демод как есть, но gain_a=X4,
        // gain_b=X16 — на пользовательском уровне это ситуация, где AGC
        // поставил каналы по-разному. Мы хотим проверить, что в случае
        // _одинаковых raw mag_ POS не равна нулю (gain факторит).
        // Здесь raw равны → нормализованные становятся неравными:
        // POS = (mb/16 - ma/4)/(mb/16 + ma/4) при ma=mb даёт
        // (1/16 - 1/4)/(1/16 + 1/4) = (1-4)/(1+4) = -3/5 = -60.00%.
        let (top, _) = position(&demod, PgaGain::X4, PgaGain::X16);
        assert_eq!(top.as_str(), "POS? -60.00%");
    }

    #[test]
    fn position_clipping_renders_dashes() {
        let mut block = [0_u32; LUT_LEN];
        for (k, sample) in block.iter_mut().enumerate() {
            *sample = crate::iq::pack_dual_adc(DAC_SINE_LUT[k], DAC_SINE_LUT[k]);
        }
        let demod = crate::iq::demodulate_block(&block, 0);
        let (top, bot) = position(&demod, PgaGain::X2, PgaGain::X2);
        assert_eq!(top.as_str(), "POS    --  ");
        assert!(bot.as_str().contains('S'), "bot='{}'", bot);
    }

    #[test]
    fn position_harmonic_renders_dashes() {
        let mut block = [0_u32; LUT_LEN];
        for (k, sample) in block.iter_mut().enumerate() {
            let sign: i32 = if SINE_LUT_I16[k] >= 0 { 1 } else { -1 };
            let centred = (1638 * sign + ADC_MID_SCALE) as u16;
            *sample = crate::iq::pack_dual_adc(centred, centred);
        }
        let demod = crate::iq::demodulate_block(&block, 0);
        let (top, bot) = position(&demod, PgaGain::X2, PgaGain::X2);
        assert_eq!(top.as_str(), "POS    --  ");
        assert!(bot.as_str().contains('H'), "bot='{}'", bot);
    }

    #[test]
    fn position_silence_renders_dashes() {
        let demod = crate::iq::DemodulatedSample::default();
        let (top, _) = position(&demod, PgaGain::X2, PgaGain::X2);
        assert_eq!(top.as_str(), "POS    --  ");
    }

    #[test]
    fn position_reports_low_sum_at_high_gain() {
        let block = SINE_LUT_I16.map(|sample| {
            let adc = (ADC_MID_SCALE + i32::from(sample) / 20) as u16;
            crate::iq::pack_dual_adc(adc, adc)
        });
        let demod = crate::iq::demodulate_block(&block, 0);
        assert!(channel_quality(demod.a, demod.stats_a).ok());
        assert!(channel_quality(demod.b, demod.stats_b).ok());
        let (top, bot) = position(&demod, PgaGain::X64, PgaGain::X64);
        assert_eq!((top.as_str(), bot.as_str()), ("POS    --  ", "LOW SUM"));
        let (top, _) = position(&demod, PgaGain::X16, PgaGain::X16);
        assert_eq!(top.as_str(), "POS?  +0.00%");
    }

    #[test]
    fn position_line_fits_12_columns_over_the_travel() {
        for (x, text) in [
            (0.004, "X?   +0.00um"),
            (-1234.567, "X?-1234.57um"),
            (9999.994, "X?+9999.99um"),
            (9999.996, "X?+10000.0um"),
            (-99999.96, "X? -100000um"),
            // MAX_TRAVEL takes one column more than the panel.
            (1e7, "X?+10000000um"),
        ] {
            assert_eq!(position_line('?', Micrometers(x)).as_str(), text, "{x}");
        }
        for x in [0.0, -9999.994, 12345.6, -99999.94, 9_999_999.0] {
            assert_eq!(position_line('.', Micrometers(x)).len(), 12, "{x}");
        }
    }

    #[test]
    fn position_screen_converts_only_readings_of_the_scale_axis() {
        use crate::mechanical_scale::{
            Axis,
            ElectricalValue,
            MechanicalScale,
            Normalized,
            Polynomial,
        };
        // e = x / 100 on ±10 µm.
        let scale = |axis| {
            MechanicalScale::new(
                axis,
                Polynomial {
                    centre:       Micrometers(0.),
                    half_span:    Micrometers(10.),
                    coefficients: [0., 0.1, 0., 0., 0., 0.],
                },
                [Normalized(-1.5), Normalized(1.5)],
                ElectricalValue(-0.1),
                ElectricalValue(0.1),
                ElectricalValue(0.),
            )
            .unwrap()
        };
        let separate = scale(Axis::SeparateRatio);
        let period = |a: i32, b: i32| {
            SINE_LUT_I16.map(|sine| {
                let adc = |amplitude: i32| (ADC_MID_SCALE + i32::from(sine) * amplitude / 2000) as u16;
                crate::iq::pack_dual_adc(adc(a), adc(b))
            })
        };
        let frame = |block| {
            crate::firmware::Firmware::new(1, None).measure_window(
                crate::measurement::MeasuredWindow {
                    sample: crate::iq::demodulate_block(&block, 0),
                    gain_a: PgaGain::X2,
                    gain_b: PgaGain::X2,
                },
                crate::measurement::DiagnosticEvidence {
                    excitation: crate::measurement::ExcitationEvidence::Unverified,
                    sensor:     crate::measurement::SensorIntegrity::Unverified,
                },
            )
        };
        // (B−A)/(B+A) = 0.05 → 5 µm, 0.2 → beyond the table.
        let inside = frame(period(950, 1050));
        let electrical = format_frame(&inside, ScreenMode::Position);
        assert_eq!(electrical.0.as_str(), "POS?  +5.00%");
        let (top, bottom) = format_screen(&inside, ScreenMode::Position, Some(&separate));
        assert_eq!((top.as_str(), &bottom), ("X?   +5.00um", &electrical.0));
        let beyond = frame(period(800, 1200));
        let (top, _) = format_screen(&beyond, ScreenMode::Position, Some(&separate));
        assert_eq!(top.as_str(), "OUT OF RANGE");
        // Other screens, other axes, rejected windows and boards without
        // a scale keep the electrical lines.
        assert_eq!(
            format_screen(&inside, ScreenMode::Status, Some(&separate)),
            format_frame(&inside, ScreenMode::Status)
        );
        assert_eq!(
            format_screen(&inside, ScreenMode::Position, Some(&scale(Axis::MidpointRatio))),
            electrical
        );
        assert_eq!(format_screen(&inside, ScreenMode::Position, None), electrical);
        let silent = frame([crate::iq::pack_dual_adc(ADC_MID_SCALE as u16, ADC_MID_SCALE as u16); LUT_LEN]);
        assert_eq!(
            format_screen(&silent, ScreenMode::Position, Some(&separate)),
            format_frame(&silent, ScreenMode::Position)
        );
    }

    #[test]
    fn raw_line_clean_sine_is_close_to_100pct() {
        // 90% loopback — без рельс, форма практически чистая. sine purity
        // должна упереться в clamp 99.9. (Именно этот сценарий пользователь
        // видит после init.)
        let mut block = [0_u32; LUT_LEN];
        for (k, sample) in block.iter_mut().enumerate() {
            let centred = (SINE_LUT_I16[k] as i32 * 9 / 10 + ADC_MID_SCALE) as u16;
            *sample = crate::iq::pack_dual_adc(centred, centred);
        }
        let demod = crate::iq::demodulate_block(&block, 0);
        let s = format_raw_line('B', demod.b, demod.stats_b);
        assert_eq!(s.len(), 12, "'{}' wrong width", s);
        assert_eq!(s.as_str(), "BS000 ~99.9%");
    }

    #[test]
    fn raw_line_square_wave_is_about_81pct() {
        // ±80% full-scale square (как в quality_square_wave_flags_distortion_only):
        // fund/total = 8/π² ≈ 0.811 для классического square. Видим ~81%,
        // не 99 — теперь сразу понятно «это не синус».
        let mut block = [0_u32; LUT_LEN];
        let amp: i32 = 1638;
        for (k, sample) in block.iter_mut().enumerate() {
            let sign: i32 = if SINE_LUT_I16[k] >= 0 { 1 } else { -1 };
            let centred = (amp * sign + ADC_MID_SCALE) as u16;
            *sample = crate::iq::pack_dual_adc(centred, centred);
        }
        let demod = crate::iq::demodulate_block(&block, 0);
        let s = format_raw_line('A', demod.a, demod.stats_a);
        assert_eq!(s.len(), 12, "'{}' wrong width", s);
        // Приёмочно: 70..90 %. Точное значение зависит от LUT‑квантизации.
        let pct_str = &s[7..11]; // "AS000 ~XX.X%"  → срез "XX.X"
        let pct: f32 = pct_str.trim().parse().unwrap();
        assert!((70.0..90.0).contains(&pct), "expected ~81%, got '{}'", s);
        assert_eq!(demod.stats_a.sat_count, 0); // именно square, не clipping
    }

    #[test]
    fn raw_line_low_signal_shows_dashes() {
        // Обрыв вторички: mag ≈ 0, но stats.sq_sum ≠ 0 от ADC noise.
        // Раньше показывало 99.9% как «вся энергия в гармониках» — теперь
        // прочерки, чтобы не путать с реальным «грязным» сигналом.
        let stats = ChannelStats {
            abs_sum:   0,
            sq_sum:    1_000_000,
            sat_count: 0,
            peak_abs:  0,
        };
        let iq = Iq { i: 100, q: 0 };
        let s = format_raw_line('A', iq, stats);
        assert_eq!(s.len(), 12, "'{}' wrong width", s);
        assert_eq!(s.as_str(), "AS000 ~  --%");
    }
}
