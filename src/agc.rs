//! AGC: подбираем gain PGA так, чтобы магнитуда I/Q жила в окне 25–75% от
//! REFERENCE. Раз в окно усреднения (`SMOOTHING_BLOCKS` блоков ≈ 25.6 мс)
//! считаем решение по каждому каналу. Для раздельных вторичек — общая ступень:
//! при клиппинге или «горячем» сигнале любого канала оба идут вниз, вверх
//! оба идут только если оба слабые. Между ступенями lockout
//! `LOCKOUT_WINDOWS`, чтобы не зацикливаться: каждый шаг это фактор 2× по
//! магнитуде, окно 3× даёт запас.
//! Средняя точка и измеренная опора используют `tick_independent`: ноль
//! разностного входа может довести только его PGA до ×64, не перегружая опору.
//!
//! Ширина шагов и пороги выбраны под фиксированные ступени PGA ×2/×4/.../×64
//! ([RM0440 §16.3.5][RM]). Шесть ступеней ×2…×64 дают диапазон изменения
//! усиления 32×; допустимые входные напряжения зависят от смещения и тракта.
//!
//! [RM]: https://www.st.com/resource/en/reference_manual/rm0440-stm32g4xx-stmicroelectronics.pdf

use crate::iq::{
    ChannelStats,
    DemodulatedSample,
    Iq,
    REFERENCE_MAGNITUDE_I64,
    channel_quality,
};
use crate::lut::IQ_AMPLITUDE;
use crate::pga::PgaGain;

#[derive(Debug, Clone, Copy, Eq, PartialEq)]
pub enum AgcAction {
    Hold,
    StepUp,
    StepDown,
}

/// |Iq|² < (25%)² · REFERENCE² ⇔ mag_sq · 16 < ref_sq · 1.
const LOW_NUM: i64 = 1;
const LOW_DEN: i64 = 16;
/// |Iq|² > (75%)² · REFERENCE² ⇔ mag_sq · 16 > ref_sq · 9.
const HIGH_NUM: i64 = 9;
const HIGH_DEN: i64 = 16;
/// После каждой смены gain пропускаем столько окон усреднения, прежде чем
/// принимать следующее решение по этому каналу. Переходные DMA-блоки
/// отбрасывает вызывающий код; этот lockout задаёт лишь гистерезис AGC.
const LOCKOUT_WINDOWS: u8 = 1;

/// Решение AGC по одному каналу. Не зависит от текущего gain — `Pga` сам
/// насыщается на крайних ступенях. Хост‑тестируемо.
pub fn decide(iq: Iq, stats: ChannelStats) -> AgcAction {
    let q = channel_quality(iq, stats);
    if q.clipping {
        // Клиппинг — самый громкий сигнал «опускай gain», игнорируем магнитуду:
        // она при клиппинге занижена и может ввести в заблуждение.
        return AgcAction::StepDown;
    }
    let i = iq.i as i64;
    let qq = iq.q as i64;
    let mag_sq = i * i + qq * qq;
    let ref_sq = REFERENCE_MAGNITUDE_I64 * REFERENCE_MAGNITUDE_I64;
    // Энергия включает DC/шум/гармоники: слабый фундаментал при большом
    // остатке не является основанием поднимать gain до клиппинга.
    let energy = stats.sq_sum as i64;
    if mag_sq.saturating_mul(HIGH_DEN) > ref_sq.saturating_mul(HIGH_NUM)
        || energy * HIGH_DEN > REFERENCE_MAGNITUDE_I64 * HIGH_NUM
        || stats.peak_abs as i32 * 4 > IQ_AMPLITUDE as i32 * 3
    {
        return AgcAction::StepDown;
    }
    if energy >= 0
        && mag_sq.saturating_mul(LOW_DEN) < ref_sq.saturating_mul(LOW_NUM)
        && energy * LOW_DEN < REFERENCE_MAGNITUDE_I64 * LOW_NUM
        // A step doubles every instantaneous sample. Require the predicted
        // peak to stay below the same 75% upper threshold; otherwise a narrow
        // pulse would alternate StepUp/clipping/StepDown forever. Keep the
        // window maximum so a single large period is not averaged away.
        && stats.peak_abs as i32 * 8 <= IQ_AMPLITUDE as i32 * 3
    {
        return AgcAction::StepUp;
    }
    AgcAction::Hold
}

#[derive(Default, Clone, Copy, Debug)]
pub struct Agc {
    lock_a: u8,
    lock_b: u8,
}

impl Agc {
    pub const fn new() -> Self {
        Self { lock_a: 0, lock_b: 0 }
    }

    /// State right after a window whose decision changed the PGA of the
    /// channels `changed`. The host restores the board's state from the
    /// pair its recording shows after that window.
    ///
    /// With a lockout of one window a channel the window left unchanged ends
    /// it unlocked: either its lock ran out in this window, or it was free
    /// and held. `tick` locks both channels on any change and only tests
    /// whether either is locked, so one changed channel locks it the same way.
    pub const fn after_window(changed: (bool, bool)) -> Self {
        const { assert!(LOCKOUT_WINDOWS == 1, "after_window assumes a one-window lockout") };
        Self {
            lock_a: changed.0 as u8,
            lock_b: changed.1 as u8,
        }
    }
}

pub trait GainControl {
    /// Whether AGC may write new gains. A recording supplies acquisition gains
    /// with its samples, so the readout must leave those gains fixed.
    fn allows_automatic_gain(&self) -> bool {
        true
    }

    fn gain_a(&self) -> PgaGain;
    fn gain_b(&self) -> PgaGain;
    fn set_gain_a(&mut self, gain: PgaGain);
    fn set_gain_b(&mut self, gain: PgaGain);
}

#[cfg(target_arch = "arm")]
impl GainControl for crate::pga::Pga {
    fn gain_a(&self) -> PgaGain {
        self.gain_a()
    }

    fn gain_b(&self) -> PgaGain {
        self.gain_b()
    }

    fn set_gain_a(&mut self, gain: PgaGain) {
        self.set_gain_a(gain);
    }

    fn set_gain_b(&mut self, gain: PgaGain) {
        self.set_gain_b(gain);
    }
}

/// Один шаг AGC по обоим каналам. Возвращает `(changed_a, changed_b)` —
/// для дополнительного логирования из вызывающего кода.
///
/// LVDT-пара работает на общей ступени PGA: если любой канал просит вниз,
/// опускаем оба; вверх поднимаем только когда оба канала слабые. Так
/// `(B-A)/(B+A)` не уезжает из-за разного gain, а hot канал не клиппируется
/// ради слабого соседнего.
pub fn tick<G: GainControl>(state: &mut Agc, sample: &DemodulatedSample, pga: &mut G) -> (bool, bool) {
    if state.lock_a > 0 || state.lock_b > 0 {
        state.lock_a = state.lock_a.saturating_sub(1);
        state.lock_b = state.lock_b.saturating_sub(1);
        return (false, false);
    }

    let action = common_action(decide(sample.a, sample.stats_a), decide(sample.b, sample.stats_b));
    let target = common_target_gain(pga.gain_a(), pga.gain_b(), action);
    let ca = pga.gain_a() != target;
    let cb = pga.gain_b() != target;
    if ca {
        pga.set_gain_a(target);
    }
    if cb {
        pga.set_gain_b(target);
    }
    if ca || cb {
        state.lock_a = LOCKOUT_WINDOWS;
        state.lock_b = LOCKOUT_WINDOWS;
    }

    (ca, cb)
}

/// Независимые gain для разностного входа и опоры. Качество/наличие опоры
/// проверяет Readout; AGC сам по себе не подтверждает исправность датчика.
pub fn tick_independent<G: GainControl>(
    state: &mut Agc,
    sample: &DemodulatedSample,
    pga: &mut G,
) -> (bool, bool) {
    let a = independent_target(&mut state.lock_a, pga.gain_a(), decide(sample.a, sample.stats_a));
    let b = independent_target(&mut state.lock_b, pga.gain_b(), decide(sample.b, sample.stats_b));
    let changed = (a != pga.gain_a(), b != pga.gain_b());
    if changed.0 {
        pga.set_gain_a(a);
    }
    if changed.1 {
        pga.set_gain_b(b);
    }
    changed
}

fn independent_target(lock: &mut u8, gain: PgaGain, action: AgcAction) -> PgaGain {
    if *lock > 0 {
        *lock -= 1;
        return gain;
    }
    let target = match action {
        AgcAction::Hold => gain,
        AgcAction::StepUp => gain.step_up(),
        AgcAction::StepDown => gain.step_down(),
    };
    if target != gain {
        *lock = LOCKOUT_WINDOWS;
    }
    target
}

fn common_action(a: AgcAction, b: AgcAction) -> AgcAction {
    match (a, b) {
        (AgcAction::StepDown, _) | (_, AgcAction::StepDown) => AgcAction::StepDown,
        (AgcAction::StepUp, AgcAction::StepUp) => AgcAction::StepUp,
        _ => AgcAction::Hold,
    }
}

fn common_target_gain(a: PgaGain, b: PgaGain, action: AgcAction) -> PgaGain {
    let common = lower_gain(a, b);
    match action {
        AgcAction::Hold => common,
        AgcAction::StepUp => common.step_up(),
        AgcAction::StepDown => common.step_down(),
    }
}

fn lower_gain(a: PgaGain, b: PgaGain) -> PgaGain {
    if a.as_num() <= b.as_num() { a } else { b }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::iq::{
        DemodulatedSample,
        demodulate_block,
        pack_dual_adc,
    };
    use crate::lut::{
        ADC_MID_SCALE,
        DAC_SINE_LUT,
        LUT_LEN,
        SINE_LUT_I16,
    };

    #[derive(Debug)]
    struct MockPga {
        a:      PgaGain,
        b:      PgaGain,
        writes: (u8, u8),
    }

    impl MockPga {
        fn new(a: PgaGain, b: PgaGain) -> Self {
            Self { a, b, writes: (0, 0) }
        }
    }

    impl GainControl for MockPga {
        fn gain_a(&self) -> PgaGain {
            self.a
        }

        fn gain_b(&self) -> PgaGain {
            self.b
        }

        fn set_gain_a(&mut self, gain: PgaGain) {
            self.writes.0 += 1;
            self.a = gain;
        }

        fn set_gain_b(&mut self, gain: PgaGain) {
            self.writes.1 += 1;
            self.b = gain;
        }
    }

    fn demod_for_amplitude(num: i32, den: i32) -> DemodulatedSample {
        let mut block = [0_u32; LUT_LEN];
        for (k, sample) in block.iter_mut().enumerate() {
            let centered = (SINE_LUT_I16[k] as i32 * num / den + ADC_MID_SCALE) as u16;
            *sample = pack_dual_adc(centered, centered);
        }
        demodulate_block(&block, 0)
    }

    fn mixed_sample(a: DemodulatedSample, b: DemodulatedSample) -> DemodulatedSample {
        DemodulatedSample {
            a:        a.a,
            b:        b.b,
            stats_a:  a.stats_a,
            stats_b:  b.stats_b,
            sequence: 0,
        }
    }

    #[test]
    fn clipped_signal_steps_down() {
        // DAC LUT доходит до рельс → sat_count > 0 → клиппинг.
        let mut block = [0_u32; LUT_LEN];
        for (k, sample) in block.iter_mut().enumerate() {
            *sample = pack_dual_adc(DAC_SINE_LUT[k], DAC_SINE_LUT[k]);
        }
        let demod = demodulate_block(&block, 0);
        assert_eq!(decide(demod.a, demod.stats_a), AgcAction::StepDown);
    }

    #[test]
    fn weak_signal_steps_up() {
        // 10% full-scale ⇒ |Iq| ≈ 10% от REFERENCE ⇒ mag² ≈ 1% < 25%·25% = 6.25%.
        let mut block = [0_u32; LUT_LEN];
        for (k, sample) in block.iter_mut().enumerate() {
            let centered = (SINE_LUT_I16[k] as i32 / 10 + ADC_MID_SCALE) as u16;
            *sample = pack_dual_adc(centered, centered);
        }
        let demod = demodulate_block(&block, 0);
        assert_eq!(decide(demod.a, demod.stats_a), AgcAction::StepUp);
    }

    #[test]
    fn medium_signal_holds() {
        // 50% full-scale: mag² = 25% от ref² = 0.25 ∈ [0.0625, 0.5625]. Hold.
        let mut block = [0_u32; LUT_LEN];
        for (k, sample) in block.iter_mut().enumerate() {
            let centered = (SINE_LUT_I16[k] as i32 / 2 + ADC_MID_SCALE) as u16;
            *sample = pack_dual_adc(centered, centered);
        }
        let demod = demodulate_block(&block, 0);
        assert_eq!(decide(demod.a, demod.stats_a), AgcAction::Hold);
    }

    #[test]
    fn hot_signal_steps_down() {
        // 80% full-scale: mag² = 64% > 75%·75% = 56.25% ⇒ StepDown. Без клиппинга.
        let mut block = [0_u32; LUT_LEN];
        for (k, sample) in block.iter_mut().enumerate() {
            let centered = (SINE_LUT_I16[k] as i32 * 4 / 5 + ADC_MID_SCALE) as u16;
            *sample = pack_dual_adc(centered, centered);
        }
        let demod = demodulate_block(&block, 0);
        assert!(demod.stats_a.sat_count == 0, "shouldn't clip at 80%");
        assert_eq!(decide(demod.a, demod.stats_a), AgcAction::StepDown);
    }

    #[test]
    fn rare_peak_keeps_headroom_across_a_whole_averaged_window() {
        use crate::iq::Accumulator;

        let silence = [pack_dual_adc(2048, 2048); LUT_LEN];
        let mut pulse = silence;
        // No rail touch, almost no IQ/average energy: doubling this one
        // sample would exceed the 75% upper range. It must survive averaging.
        pulse[0] = pack_dual_adc(3048, 448);
        let mut accumulator = Accumulator::new();
        accumulator.push(&demodulate_block(&pulse, 0));
        for sequence in 1..64 {
            accumulator.push(&demodulate_block(&silence, sequence));
        }
        let window = accumulator.drain_average(63);
        assert_eq!(window.stats_a.peak_abs, 1000);
        assert_eq!(window.stats_b.peak_abs, 1600);
        assert_eq!(decide(window.a, window.stats_a), AgcAction::Hold);
        assert_eq!(decide(window.b, window.stats_b), AgcAction::StepDown);
        accumulator.push(&demodulate_block(&silence, 64));
        let fresh = accumulator.drain_average(64);
        assert_eq!(fresh.stats_a.peak_abs, 0);
        assert_eq!(fresh.stats_b.peak_abs, 0);
        assert_eq!(decide(fresh.a, fresh.stats_a), AgcAction::StepUp);
    }

    #[test]
    fn common_gain_locks_one_window_after_each_step() {
        // Пики ADC после усиления совпадают со сценарием Renode TIM6 PGA.
        let weak = mixed_sample(demod_for_amplitude(200, 2047), demod_for_amplitude(360, 2047));
        let hot = mixed_sample(demod_for_amplitude(1800, 2047), demod_for_amplitude(1000, 2047));
        assert_eq!(decide(weak.a, weak.stats_a), AgcAction::StepUp);
        assert_eq!(decide(weak.b, weak.stats_b), AgcAction::StepUp);
        assert_eq!(decide(hot.a, hot.stats_a), AgcAction::StepDown);
        assert_eq!(decide(hot.b, hot.stats_b), AgcAction::Hold);
        assert_eq!(hot.stats_a.sat_count, 0);

        let mut agc = Agc::new();
        let mut pga = MockPga::new(PgaGain::X2, PgaGain::X2);

        assert_eq!(tick(&mut agc, &weak, &mut pga), (true, true));
        assert_eq!((pga.gain_a(), pga.gain_b()), (PgaGain::X4, PgaGain::X4));
        assert_eq!(pga.writes, (1, 1));

        assert_eq!(tick(&mut agc, &hot, &mut pga), (false, false));
        assert_eq!((pga.gain_a(), pga.gain_b()), (PgaGain::X4, PgaGain::X4));
        assert_eq!(pga.writes, (1, 1));

        assert_eq!(tick(&mut agc, &hot, &mut pga), (true, true));
        assert_eq!((pga.gain_a(), pga.gain_b()), (PgaGain::X2, PgaGain::X2));
        assert_eq!(pga.writes, (2, 2));

        assert_eq!(tick(&mut agc, &weak, &mut pga), (false, false));
        assert_eq!((pga.gain_a(), pga.gain_b()), (PgaGain::X2, PgaGain::X2));
        assert_eq!(pga.writes, (2, 2));

        assert_eq!(tick(&mut agc, &weak, &mut pga), (true, true));
        assert_eq!((pga.gain_a(), pga.gain_b()), (PgaGain::X4, PgaGain::X4));
        assert_eq!(pga.writes, (3, 3));
    }

    #[test]
    fn state_after_window_follows_the_changed_channels() {
        let locks = |agc: Agc| (agc.lock_a, agc.lock_b);
        let weak = demod_for_amplitude(1, 10);
        let medium = demod_for_amplitude(1, 2);
        // Common step, then the locked window and a free hold.
        let mut agc = Agc::new();
        let mut pga = MockPga::new(PgaGain::X2, PgaGain::X2);
        assert_eq!(tick(&mut agc, &weak, &mut pga), (true, true));
        assert_eq!(locks(agc), locks(Agc::after_window((true, true))));
        assert_eq!(tick(&mut agc, &weak, &mut pga), (false, false));
        assert_eq!(locks(agc), locks(Agc::after_window((false, false))));
        assert_eq!(tick(&mut agc, &medium, &mut pga), (false, false));
        assert_eq!(locks(agc), locks(Agc::after_window((false, false))));
        // Healing one channel locks both; a restored lock of the changed
        // channel alone holds the next window the same way.
        let mut pga = MockPga::new(PgaGain::X4, PgaGain::X16);
        assert_eq!(tick(&mut Agc::new(), &medium, &mut pga), (false, true));
        let mut restored = Agc::after_window((false, true));
        assert_eq!(tick(&mut restored, &weak, &mut pga), (false, false));
        assert_eq!(locks(restored), (0, 0));
        // Independent steps lock only the changed channel.
        let mut agc = Agc::new();
        let mut pga = MockPga::new(PgaGain::X4, PgaGain::X4);
        let sample = mixed_sample(weak, medium);
        assert_eq!(tick_independent(&mut agc, &sample, &mut pga), (true, false));
        assert_eq!(locks(agc), locks(Agc::after_window((true, false))));
        assert_eq!(tick_independent(&mut agc, &weak, &mut pga), (false, true));
        assert_eq!(locks(agc), locks(Agc::after_window((false, true))));
    }

    #[test]
    fn tick_holds_common_gain_when_only_one_channel_is_weak() {
        let weak = demod_for_amplitude(1, 10);
        let medium = demod_for_amplitude(1, 2);
        let sample = mixed_sample(weak, medium);
        let mut agc = Agc::new();
        let mut pga = MockPga::new(PgaGain::X8, PgaGain::X8);

        assert_eq!(tick(&mut agc, &sample, &mut pga), (false, false));
        assert_eq!((pga.gain_a(), pga.gain_b()), (PgaGain::X8, PgaGain::X8));
    }

    #[test]
    fn tick_steps_both_channels_down_if_either_channel_is_hot() {
        let hot = demod_for_amplitude(4, 5);
        let weak = demod_for_amplitude(1, 10);
        let sample = mixed_sample(hot, weak);
        let mut agc = Agc::new();
        let mut pga = MockPga::new(PgaGain::X8, PgaGain::X8);

        assert_eq!(tick(&mut agc, &sample, &mut pga), (true, true));
        assert_eq!((pga.gain_a(), pga.gain_b()), (PgaGain::X4, PgaGain::X4));
    }

    #[test]
    fn tick_heals_mismatched_gains_to_lower_common_step() {
        let sample = demod_for_amplitude(1, 2);
        let mut agc = Agc::new();
        let mut pga = MockPga::new(PgaGain::X4, PgaGain::X16);

        assert_eq!(tick(&mut agc, &sample, &mut pga), (false, true));
        assert_eq!((pga.gain_a(), pga.gain_b()), (PgaGain::X4, PgaGain::X4));
    }
}
