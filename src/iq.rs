use crate::lut::{
    ADC_MID_SCALE,
    IQ_AMPLITUDE,
    LUT_LEN,
    SINE_LUT_I16,
    cos_from_sine_index,
};

/// Допуск к рельсам ADC: значение `<= RAIL_MARGIN` или `>= 4095 − RAIL_MARGIN`
/// считается «прижатым к рельсе» и инкрементит `sat_count`. 2 LSB шире
/// типового шумового пола ADC, чтобы случайный шум на high‑Z пине не давал
/// false‑positive, и при этом любое реальное full‑scale насыщение поймается.
pub const RAIL_MARGIN: u16 = 2;

/// Наибольший код 12-битного ADC: выборка входа лежит в 0…4095.
pub const ADC_FULL_SCALE: u16 = 4095;

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct Iq {
    pub i: i32,
    pub q: i32,
}

/// Сопутствующая статистика канала за тот же блок, что и `Iq`. Считается
/// одним проходом в `demodulate_block` и используется `channel_quality` для
/// детекции клиппинга / потери сигнала / гармонических искажений.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct ChannelStats {
    /// Σ|x_centered| по блоку — линейный детектор амплитуды.
    pub abs_sum:   i32,
    /// Σx_centered² — total energy блока. Сравнивается с fund_energy из
    /// (I²+Q²) по теореме Парсеваля: для чистого синуса должно совпадать,
    /// расхождение = энергия гармоник + шум.
    pub sq_sum:    i32,
    /// Сколько raw‑отсчётов в блоке коснулись рельс ADC. Любой ненулевой —
    /// клиппинг где‑то в тракте до ADC.
    pub sat_count: u16,
    /// Maximum |ADCcentered| over the WHOLE acquired window, not an average.
    /// Narrow magnetic/analog peaks can clip despite a weak fundamental/RMS.
    pub peak_abs:  u16,
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct DemodulatedSample {
    pub a:        Iq,
    pub b:        Iq,
    pub stats_a:  ChannelStats,
    pub stats_b:  ChannelStats,
    pub sequence: u32,
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct Quality {
    /// Хотя бы один отсчёт коснулся рельсы ADC: амплитуда вылетела за
    /// full‑scale, IQ‑magnitude уже не пропорциональна реальной.
    pub clipping:   bool,
    /// |Iq| < 1% от `REFERENCE_MAGNITUDE`: сигнал пропал (обрыв вторички,
    /// разъём, отсутствие возбуждения). Distortion‑метрика на таком уровне
    /// уже бессмысленна — её прячем приоритетом.
    pub low_signal: bool,
    /// >2% полной энергии блока лежит вне основной гармоники. Мягкий
    /// клиппинг, нелинейность фронтенда, посторонняя помеха или повреждённый
    /// датчик — не отличает между ними, но фиксирует, что синус «не синус».
    pub distortion: bool,
}

impl Quality {
    /// Один символ под канал: `S`aturated > `L`ow > `H`armonic > `.` ok.
    /// Приоритет от грубой ошибки к тонкой: клиппинг прячет honest harmonics,
    /// low‑signal делает distortion бессмысленной.
    pub fn symbol(self) -> char {
        if self.clipping {
            'S'
        } else if self.low_signal {
            'L'
        } else if self.distortion {
            'H'
        } else {
            '.'
        }
    }

    /// То же, что `symbol`, но как `&'static str` — для `defmt::info!("{=str}")`,
    /// который не умеет `{=char}` без extra cost.
    pub fn symbol_str(self) -> &'static str {
        if self.clipping {
            "S"
        } else if self.low_signal {
            "L"
        } else if self.distortion {
            "H"
        } else {
            "."
        }
    }

    pub fn ok(self) -> bool {
        !self.clipping && !self.low_signal && !self.distortion
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Deviation {
    /// Magnitude as fraction of `REFERENCE_MAGNITUDE`, in percent.
    /// 100.0 == ideal full-swing loopback, 0.0 == silence.
    pub mag_pct:    f32,
    /// Phase relative to the DAC excitation reference, in milliradians.
    /// 0 == in phase with DAC; negative values mean the sampled signal lags
    /// the excitation (group delay through ADC + analog path).
    pub phase_mrad: f32,
}

/// Sum of squares of `SINE_LUT_I16`.
///
/// This is the value of `Iq::i` we get from `demodulate_block` when the ADC
/// reproduces the DAC excitation perfectly (full-swing loopback, zero phase
/// shift, midscale-centred). Equals `LUT_LEN/2 · IQ_AMPLITUDE²` ≈ 2.68e8 for
/// the current 128-point ±2047 LUT.
pub const REFERENCE_MAGNITUDE_I64: i64 = {
    let mut sum: i64 = 0;
    let mut k = 0;
    while k < LUT_LEN {
        let s = SINE_LUT_I16[k] as i64;
        sum += s * s;
        k += 1;
    }
    sum
};

pub const REFERENCE_MAGNITUDE: f32 = REFERENCE_MAGNITUDE_I64 as f32;

impl Iq {
    fn magnitude_squared(self) -> i64 {
        let i = i64::from(self.i);
        let q = i64::from(self.q);
        i * i + q * q
    }

    pub fn magnitude(self) -> f32 {
        libm::sqrtf((self.i as f32 * self.i as f32) + (self.q as f32 * self.q as f32))
    }

    /// Phase relative to the DAC excitation, in radians, in `(-π, π]`.
    pub fn phase_radians(self) -> f32 {
        libm::atan2f(self.q as f32, self.i as f32)
    }

    pub fn deviation(self) -> Deviation {
        Deviation {
            mag_pct:    self.magnitude() * (100.0 / REFERENCE_MAGNITUDE),
            phase_mrad: self.phase_radians() * 1000.0,
        }
    }
}

/// Shares of the total midscale-centred ADC energy in one window.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EnergyFractions {
    /// Fundamental energy lost when the per-period I/Q vectors are averaged.
    pub inter_period:       f32,
    /// Energy that remains after fitting a fundamental to each period separately.
    pub in_period_residual: f32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WindowEnergy {
    /// Fractions are undefined for a zero-energy channel or an untracked window.
    pub a: Option<EnergyFractions>,
    pub b: Option<EnergyFractions>,
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
struct ChannelAccumulator {
    i:             i64,
    q:             i64,
    abs_sum:       i64,
    sq_sum:        i64,
    // A period can contribute almost 2^57, so a u64 cannot hold every u32-sized window.
    period_mag_sq: u128,
    sat_count:     u16,
    peak_abs:      u16,
}

impl ChannelAccumulator {
    const fn new() -> Self {
        Self {
            i:             0,
            q:             0,
            abs_sum:       0,
            sq_sum:        0,
            period_mag_sq: 0,
            sat_count:     0,
            peak_abs:      0,
        }
    }

    fn push(&mut self, iq: Iq, stats: ChannelStats) {
        self.i += i64::from(iq.i);
        self.q += i64::from(iq.q);
        self.abs_sum += i64::from(stats.abs_sum);
        self.sq_sum += i64::from(stats.sq_sum);
        self.period_mag_sq += iq.magnitude_squared() as u128;
        self.sat_count = self.sat_count.saturating_add(stats.sat_count);
        self.peak_abs = self.peak_abs.max(stats.peak_abs);
    }

    fn energy_fractions(&self, count: u32) -> Option<EnergyFractions> {
        if self.sq_sum == 0 {
            return None;
        }
        // The sine and cosine LUTs are orthogonal and have equal squared norm.
        // Divide both projections by the total energy over all periods.
        let norm = REFERENCE_MAGNITUDE * self.sq_sum as f32;
        let period = (self.period_mag_sq as f32 / norm).min(1.0);
        let i = self.i as f32;
        let q = self.q as f32;
        let coherent = ((i * i + q * q) / (norm * count as f32)).min(period);
        Some(EnergyFractions {
            inter_period:       period - coherent,
            in_period_residual: 1.0 - period,
        })
    }

    fn drain_average(&mut self, count: i64) -> (Iq, ChannelStats) {
        let average = (
            Iq {
                i: (self.i / count) as i32,
                q: (self.q / count) as i32,
            },
            ChannelStats {
                abs_sum:   (self.abs_sum / count) as i32,
                sq_sum:    (self.sq_sum / count) as i32,
                sat_count: self.sat_count,
                peak_abs:  self.peak_abs,
            },
        );
        *self = Self::new();
        average
    }
}

/// Когерентный накопитель I/Q по N подряд идущим блокам.
///
/// `LUT_LEN` сэмплов в одном DMA‑блоке = ровно один период возбуждения, так
/// что фаза LUT в начале каждого блока одна и та же. Сложение I/Q между
/// блоками это эквивалент демодуляции единого окна длиной N·LUT_LEN с тем же
/// LUT, повторённым N раз — то есть когерентное усреднение, сужающее полосу
/// детектора в N раз. После N блоков `drain_average` возвращает усреднённую
/// `DemodulatedSample` (в той же шкале, что и одиночный блок) и сбрасывается.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct Accumulator {
    a:     ChannelAccumulator,
    b:     ChannelAccumulator,
    count: u32,
}

impl Accumulator {
    pub const fn new() -> Self {
        Self {
            a:     ChannelAccumulator::new(),
            b:     ChannelAccumulator::new(),
            count: 0,
        }
    }

    /// Добавляет блок. При попытке превысить `u32::MAX` блоков в окне паникует.
    pub fn push(&mut self, sample: &DemodulatedSample) {
        self.count = self
            .count
            .checked_add(1)
            .expect("I/Q window exceeds u32::MAX blocks");
        self.a.push(sample.a, sample.stats_a);
        self.b.push(sample.b, sample.stats_b);
    }

    pub fn count(&self) -> u32 {
        self.count
    }

    pub(crate) fn energy_fractions(&self) -> WindowEnergy {
        WindowEnergy {
            a: self.a.energy_fractions(self.count),
            b: self.b.energy_fractions(self.count),
        }
    }

    /// Возвращает результат окна с переданным `sequence` и очищает накопитель.
    /// I/Q, сумму модулей и энергию усредняет с округлением к нулю. Касания
    /// рельсов суммирует с насыщением до `u16::MAX`, пик берёт по всему окну.
    ///
    /// # Panics
    ///
    /// При вызове с пустым окном.
    pub fn drain_average(&mut self, sequence: u32) -> DemodulatedSample {
        let count = i64::from(self.count);
        assert!(count != 0, "cannot average an empty I/Q window");
        let (a, stats_a) = self.a.drain_average(count);
        let (b, stats_b) = self.b.drain_average(count);
        self.count = 0;
        DemodulatedSample {
            a,
            b,
            stats_a,
            stats_b,
            sequence,
        }
    }
}

#[inline]
fn touches_rail(raw: u16) -> bool {
    raw <= RAIL_MARGIN || raw >= ADC_FULL_SCALE - RAIL_MARGIN
}

pub fn demodulate_block(samples: &[u32; LUT_LEN], sequence: u32) -> DemodulatedSample {
    let mut out = DemodulatedSample {
        sequence,
        ..DemodulatedSample::default()
    };

    for (k, packed) in samples.iter().copied().enumerate() {
        let raw_a = (packed & 0x0fff) as u16;
        let raw_b = ((packed >> 16) & 0x0fff) as u16;
        let a = raw_a as i32 - ADC_MID_SCALE;
        let b = raw_b as i32 - ADC_MID_SCALE;
        let s = SINE_LUT_I16[k] as i32;
        let c = SINE_LUT_I16[cos_from_sine_index(k)] as i32;

        out.a.i += a * s;
        out.a.q += a * c;
        out.b.i += b * s;
        out.b.q += b * c;

        out.stats_a.abs_sum += a.unsigned_abs() as i32;
        out.stats_a.sq_sum += a * a;
        out.stats_b.abs_sum += b.unsigned_abs() as i32;
        out.stats_b.sq_sum += b * b;
        out.stats_a.peak_abs = out.stats_a.peak_abs.max(a.unsigned_abs() as u16);
        out.stats_b.peak_abs = out.stats_b.peak_abs.max(b.unsigned_abs() as u16);
        if touches_rail(raw_a) {
            out.stats_a.sat_count += 1;
        }
        if touches_rail(raw_b) {
            out.stats_b.sat_count += 1;
        }
    }

    out
}

/// Quality для одного канала. `iq` и `stats` берутся из одной пары
/// `DemodulatedSample::{a,stats_a}` или `{b,stats_b}`. Работает и на
/// одиночном блоке, и на выходе `Accumulator::drain_average` — все три
/// метрики масштабно‑инвариантны относительно деления на N.
pub fn channel_quality(iq: Iq, stats: ChannelStats) -> Quality {
    let mag_sq = iq.magnitude_squared();

    let clipping = stats.sat_count > 0;

    // |Iq| < 1% REFERENCE_MAGNITUDE  ⇔  mag_sq · 100² < REFERENCE_MAGNITUDE²
    // Делим, чтобы не переполнить i64: REFERENCE² ≈ 7.2e16 спокойно влезает.
    let ref_sq = REFERENCE_MAGNITUDE_I64 * REFERENCE_MAGNITUDE_I64;
    let low_signal = mag_sq < ref_sq / 10_000;

    // По Парсевалю: для чистого синуса Σx² == fund_energy. Любой избыток
    // total над fund — энергия гармоник (или шума, что в нашем SNR пренебрежимо).
    // fund_energy = mag_sq / (IQ_AMPLITUDE² · LUT_LEN/2).
    let lut_amp_sq = (IQ_AMPLITUDE as i64) * (IQ_AMPLITUDE as i64);
    let denom = lut_amp_sq * (LUT_LEN as i64 / 2);
    let fund_energy = mag_sq / denom;
    let total_energy = stats.sq_sum as i64;
    // Порог 2% — мимо него проходит ADC noise + LUT rounding (<<1%), но
    // ловится 14% harmonic amplitude (3rd на ~14% даёт ~2% по энергии).
    let distortion = !low_signal
        && total_energy > 0
        && fund_energy < total_energy
        && (total_energy - fund_energy) * 50 > total_energy;

    Quality {
        clipping,
        low_signal,
        distortion,
    }
}

#[inline]
pub fn pack_dual_adc(adc1: u16, adc2: u16) -> u32 {
    ((adc2 as u32) << 16) | adc1 as u32
}

#[inline]
pub fn unpack_dual_adc(packed: u32) -> (i32, i32) {
    let adc1 = (packed & 0x0fff) as i32 - ADC_MID_SCALE;
    let adc2 = ((packed >> 16) & 0x0fff) as i32 - ADC_MID_SCALE;
    (adc1, adc2)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lut::{
        DAC_SINE_LUT,
        SINE_LUT_I16,
    };

    #[test]
    fn unpack_dual_adc_subtracts_midscale() {
        assert_eq!(unpack_dual_adc(pack_dual_adc(2048, 2048)), (0, 0));
        assert_eq!(unpack_dual_adc(pack_dual_adc(4095, 1)), (2047, -2047));
    }

    #[test]
    fn demodulates_in_phase_sine_into_i_axis() {
        let mut block = [0_u32; LUT_LEN];
        for (k, sample) in block.iter_mut().enumerate() {
            *sample = pack_dual_adc(DAC_SINE_LUT[k], DAC_SINE_LUT[k]);
        }

        let iq = demodulate_block(&block, 7);
        let expected_i: i32 = SINE_LUT_I16
            .iter()
            .map(|sample| *sample as i32 * *sample as i32)
            .sum();

        assert_eq!(iq.sequence, 7);
        assert_eq!(iq.a.i, expected_i);
        assert!(iq.a.q.abs() < 10_000);
        assert!((iq.b.i - expected_i).abs() < 50_000);
        assert!(iq.b.q.abs() < 10_000);
    }

    #[test]
    fn reference_constant_matches_lut_sum_of_squares() {
        let expected: i64 = SINE_LUT_I16.iter().map(|s| (*s as i64).pow(2)).sum();
        assert_eq!(REFERENCE_MAGNITUDE_I64, expected);
        // Exact value for the current 128-point ±2047 LUT (the closed-form
        // 128·2047²/2 = 268_173_376 is the asymptotic ideal; the rounded LUT
        // entries land slightly lower).
        assert_eq!(REFERENCE_MAGNITUDE_I64, 268_162_574);
    }

    #[test]
    fn accumulator_average_matches_single_block() {
        let mut block = [0_u32; LUT_LEN];
        for (k, sample) in block.iter_mut().enumerate() {
            *sample = pack_dual_adc(DAC_SINE_LUT[k], DAC_SINE_LUT[k]);
        }
        let single = demodulate_block(&block, 0);

        let mut acc = Accumulator::new();
        for _ in 0..64 {
            acc.push(&single);
        }
        assert_eq!(acc.count(), 64);

        let avg = acc.drain_average(7);
        assert_eq!(acc.count(), 0);
        assert_eq!(avg.sequence, 7);
        // Усреднённый I/Q должен совпасть с одиночным блоком (округление ≤1 LSB).
        assert!((avg.a.i - single.a.i).abs() <= 1);
        assert!((avg.a.q - single.a.q).abs() <= 1);
        assert!((avg.b.i - single.b.i).abs() <= 1);
        assert!((avg.b.q - single.b.q).abs() <= 1);
        let dev = avg.a.deviation();
        assert!((dev.mag_pct - 100.0).abs() < 0.05, "mag_pct={}", dev.mag_pct);
    }

    #[test]
    fn accumulator_averages_asymmetric_blocks_and_clears_the_window() {
        let silence = [pack_dual_adc(2048, 2048); LUT_LEN];
        let mut first = silence;
        let mut second = silence;
        // At 0 and 1/4 period, each impulse contributes entirely to Q or I.
        first[0] = pack_dual_adc(2045, 2057);
        first[LUT_LEN / 4] = pack_dual_adc(0, 2026);
        second[0] = pack_dual_adc(2056, 2032);
        second[LUT_LEN / 4] = pack_dual_adc(2049, 2099);
        let first = demodulate_block(&first, 41);
        let second = demodulate_block(&second, 42);

        let mut acc = Accumulator::new();
        acc.push(&first);
        acc.push(&second);
        assert_eq!(acc.count(), 2);
        assert_eq!(
            acc.drain_average(7),
            DemodulatedSample {
                a:        Iq {
                    i: (-2047 * 2047) / 2,
                    q: (5 * 2047) / 2,
                },
                b:        Iq {
                    i: (29 * 2047) / 2,
                    q: (-7 * 2047) / 2,
                },
                stats_a:  ChannelStats {
                    abs_sum:   1030,
                    sq_sum:    2_097_189,
                    sat_count: 1,
                    peak_abs:  2048,
                },
                stats_b:  ChannelStats {
                    abs_sum:   49,
                    sq_sum:    1711,
                    sat_count: 0,
                    peak_abs:  51,
                },
                sequence: 7,
            }
        );
        assert_eq!(acc.count(), 0);
        acc.push(&second);
        assert_eq!(acc.drain_average(second.sequence), second);
    }

    #[test]
    fn accumulator_saturates_rail_touches_per_channel() {
        let mut block = [pack_dual_adc(0, 2048); LUT_LEN];
        block[0] = pack_dual_adc(0, 4095);
        let sample = demodulate_block(&block, 0);
        let mut acc = Accumulator::new();
        // A accumulates exactly 65536 touches, B one per block.
        let blocks = (u16::MAX as usize + 1) / LUT_LEN;
        for _ in 0..blocks {
            acc.push(&sample);
        }
        let avg = acc.drain_average(1);
        assert_eq!(avg.stats_a.sat_count, u16::MAX);
        assert_eq!(usize::from(avg.stats_b.sat_count), blocks);
    }

    #[test]
    #[should_panic(expected = "cannot average an empty I/Q window")]
    fn accumulator_rejects_empty_window() {
        Accumulator::new().drain_average(0);
    }

    #[test]
    fn deviation_full_loopback_is_100pct_zero_phase() {
        let mut block = [0_u32; LUT_LEN];
        for (k, sample) in block.iter_mut().enumerate() {
            *sample = pack_dual_adc(DAC_SINE_LUT[k], DAC_SINE_LUT[k]);
        }
        let iq = demodulate_block(&block, 0);
        let dev = iq.a.deviation();
        assert!((dev.mag_pct - 100.0).abs() < 0.05, "mag_pct={}", dev.mag_pct);
        assert!(dev.phase_mrad.abs() < 1.0, "phase_mrad={}", dev.phase_mrad);
    }

    #[test]
    fn quality_clean_loopback_is_ok() {
        // 90% full-scale: peaks ≈ ±1842 → не касаются рельс ±2 LSB.
        let mut block = [0_u32; LUT_LEN];
        for (k, sample) in block.iter_mut().enumerate() {
            let centered = (SINE_LUT_I16[k] as i32 * 9 / 10 + ADC_MID_SCALE) as u16;
            *sample = pack_dual_adc(centered, centered);
        }
        let demod = demodulate_block(&block, 0);
        let qa = channel_quality(demod.a, demod.stats_a);
        let qb = channel_quality(demod.b, demod.stats_b);
        assert!(qa.ok(), "qa={:?} stats={:?}", qa, demod.stats_a);
        assert!(qb.ok(), "qb={:?} stats={:?}", qb, demod.stats_b);
        assert_eq!(qa.symbol(), '.');
        assert_eq!(qa.symbol_str(), ".");
    }

    #[test]
    fn quality_silence_flags_low_signal() {
        // Постоянный midscale ⇒ centered=0 повсюду ⇒ I=Q=0, total_energy=0.
        let block = [pack_dual_adc(ADC_MID_SCALE as u16, ADC_MID_SCALE as u16); LUT_LEN];
        let demod = demodulate_block(&block, 0);
        let q = channel_quality(demod.a, demod.stats_a);
        assert!(q.low_signal, "stats={:?}", demod.stats_a);
        assert!(!q.clipping);
        assert!(!q.distortion); // total_energy=0 → distortion guard срабатывает
        assert_eq!(q.symbol(), 'L');
    }

    #[test]
    fn quality_full_swing_dac_lut_flags_clipping() {
        // DAC_SINE_LUT доходит до 4095 и 1 — рельсы ADC. sat_count >= 2.
        let mut block = [0_u32; LUT_LEN];
        for (k, sample) in block.iter_mut().enumerate() {
            *sample = pack_dual_adc(DAC_SINE_LUT[k], DAC_SINE_LUT[k]);
        }
        let demod = demodulate_block(&block, 0);
        let q = channel_quality(demod.a, demod.stats_a);
        assert!(q.clipping, "stats={:?}", demod.stats_a);
        assert!(demod.stats_a.sat_count >= 2);
        assert_eq!(q.symbol(), 'S');
    }

    #[test]
    fn quality_hard_clipped_sine_flags_clipping() {
        // 4× амплитуда, прижатая к рельсам clamp(0,4095) — почти square wave.
        let mut block = [0_u32; LUT_LEN];
        for (k, sample) in block.iter_mut().enumerate() {
            let unclamped = SINE_LUT_I16[k] as i32 * 4;
            let centered = (unclamped + ADC_MID_SCALE).clamp(0, 4095) as u16;
            *sample = pack_dual_adc(centered, centered);
        }
        let demod = demodulate_block(&block, 0);
        let q = channel_quality(demod.a, demod.stats_a);
        assert!(q.clipping);
        // Симвoл S имеет приоритет, distortion может быть и true и false тут —
        // не проверяем; важно что мы не молчим.
        assert_eq!(q.symbol(), 'S');
    }

    #[test]
    fn quality_square_wave_flags_distortion_only() {
        // ±1638 ≈ 80% full-scale → за рельсы не уходит, но это square wave,
        // ~19% энергии в гармониках.
        let mut block = [0_u32; LUT_LEN];
        let amp: i32 = 1638;
        for (k, sample) in block.iter_mut().enumerate() {
            let sign: i32 = if SINE_LUT_I16[k] >= 0 { 1 } else { -1 };
            let centered = (amp * sign + ADC_MID_SCALE) as u16;
            *sample = pack_dual_adc(centered, centered);
        }
        let demod = demodulate_block(&block, 0);
        let q = channel_quality(demod.a, demod.stats_a);
        assert!(!q.clipping, "stats={:?}", demod.stats_a);
        assert!(!q.low_signal);
        assert!(q.distortion);
        assert_eq!(q.symbol(), 'H');
    }

    #[test]
    fn quality_symbol_priority_is_s_l_h_dot() {
        let q = Quality {
            clipping:   true,
            low_signal: true,
            distortion: true,
        };
        assert_eq!(q.symbol(), 'S');
        let q = Quality {
            clipping:   false,
            low_signal: true,
            distortion: true,
        };
        assert_eq!(q.symbol(), 'L');
        let q = Quality {
            clipping:   false,
            low_signal: false,
            distortion: true,
        };
        assert_eq!(q.symbol(), 'H');
        assert_eq!(Quality::default().symbol(), '.');
        assert!(Quality::default().ok());
    }

    #[test]
    fn accumulator_propagates_clipping_through_window() {
        // Один блок с клиппингом среди 64 чистых — accumulator всё равно
        // флагнет S по сумме sat_count.
        let mut clean = [0_u32; LUT_LEN];
        for (k, sample) in clean.iter_mut().enumerate() {
            let centered = (SINE_LUT_I16[k] as i32 * 9 / 10 + ADC_MID_SCALE) as u16;
            *sample = pack_dual_adc(centered, centered);
        }
        let mut dirty = [0_u32; LUT_LEN];
        for (k, sample) in dirty.iter_mut().enumerate() {
            *sample = pack_dual_adc(DAC_SINE_LUT[k], DAC_SINE_LUT[k]);
        }
        let mut acc = Accumulator::new();
        for _ in 0..63 {
            acc.push(&demodulate_block(&clean, 0));
        }
        acc.push(&demodulate_block(&dirty, 0));
        let avg = acc.drain_average(0);
        let q = channel_quality(avg.a, avg.stats_a);
        assert!(q.clipping, "avg.stats_a={:?}", avg.stats_a);
        assert_eq!(q.symbol(), 'S');
    }

    #[test]
    fn deviation_quarter_cycle_lag_is_minus_half_pi() {
        // ADC sees DAC excitation shifted by +LUT_QUARTER samples (i.e. 90°
        // *advance* in time → in cosine projection terms the correlator sees
        // pure cos, so phase = +π/2 rad = +1570 mrad).
        let mut block = [0_u32; LUT_LEN];
        for k in 0..LUT_LEN {
            let shifted = (k + LUT_LEN / 4) & (LUT_LEN - 1);
            block[k] = pack_dual_adc(DAC_SINE_LUT[shifted], DAC_SINE_LUT[shifted]);
        }
        let iq = demodulate_block(&block, 0);
        let dev = iq.a.deviation();
        assert!((dev.mag_pct - 100.0).abs() < 0.05, "mag_pct={}", dev.mag_pct);
        assert!(
            (dev.phase_mrad - 1570.796).abs() < 5.0,
            "phase_mrad={}",
            dev.phase_mrad
        );
    }
}
