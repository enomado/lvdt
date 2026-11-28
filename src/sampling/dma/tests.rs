use super::*;
use crate::agc::GainControl;
use crate::firmware::{
    Firmware,
    ReadoutMode,
};
use crate::lut::{
    ADC_MID_SCALE,
    IQ_AMPLITUDE,
    SINE_LUT_I16,
};
use crate::measurement::{
    DiagnosticEvidence,
    ExcitationEvidence,
    SensorIntegrity,
};
use crate::pga::PgaGain;

#[derive(Default)]
struct MockDma {
    flags:        u32,
    remaining:    usize,
    before_ack:   Option<(u32, usize)>,
    during_copy:  Option<(u32, usize)>,
    acknowledged: u32,
    copies:       usize,
}

impl DmaIo for MockDma {
    fn read_isr(&mut self) -> u32 {
        self.flags
    }

    fn acknowledge(&mut self, flags: u32) {
        if let Some((arrived, remaining)) = self.before_ack.take() {
            self.flags |= arrived;
            self.remaining = remaining;
        }
        self.acknowledged |= flags;
        self.flags &= !flags;
    }

    fn remaining(&mut self) -> usize {
        self.remaining
    }

    fn copy(&mut self, block: ReadyBlock, out: &mut AdcSampleBuffer) {
        self.copies += 1;
        for (i, word) in out.iter_mut().enumerate() {
            if i == LUT_LEN / 2 {
                if let Some((arrived, remaining)) = self.during_copy.take() {
                    self.flags |= arrived;
                    self.remaining = remaining;
                }
            }
            // Two distinct signals so a stale block would change the average.
            let (a, b) = match block {
                ReadyBlock::First => (1100, 900),
                ReadyBlock::Second => (900, 1100),
            };
            let sin = i32::from(SINE_LUT_I16[i]);
            let a = (ADC_MID_SCALE + a * sin / i32::from(IQ_AMPLITUDE)) as u32;
            let b = (ADC_MID_SCALE + b * sin / i32::from(IQ_AMPLITUDE)) as u32;
            *word = a | (b << 16);
        }
    }
}

#[test]
fn classifies_all_eight_flag_combinations_and_acknowledges_only_observed_flags() {
    let first = ReadyBlock::First;
    let second = ReadyBlock::Second;
    let overrun = DmaLoss::Overrun;
    let error = DmaLoss::TransferError;
    for (flags, expected) in [
        (0, DmaEvent::Idle),
        (HT, DmaEvent::Ready(first)),
        (TC, DmaEvent::Ready(second)),
        (HT | TC, DmaEvent::Lost(overrun)),
        (TE, DmaEvent::Lost(error)),
        (TE | HT, DmaEvent::Lost(error)),
        (TE | TC, DmaEvent::Lost(error)),
        (TE | HT | TC, DmaEvent::Lost(error)),
    ] {
        let other = 1 << 1; // DMA1 channel 1 TC.
        let mut dma = MockDma {
            flags: flags | other,
            remaining: if flags == TC { DMA_BUFFER_LEN } else { LUT_LEN },
            ..MockDma::default()
        };
        let mut out = [0; LUT_LEN];
        let event = match receive(&mut dma, &mut out) {
            DmaEvent::Idle => DmaEvent::Idle,
            DmaEvent::Ready(block) => {
                let quarter = block[LUT_LEN / 4];
                if (quarter & 0xffff) > (quarter >> 16) {
                    DmaEvent::Ready(first)
                } else {
                    DmaEvent::Ready(second)
                }
            }
            DmaEvent::Lost(reason) => DmaEvent::Lost(reason),
        };
        assert_eq!(event, expected, "ISR={flags:#x}");
        assert_eq!(dma.flags, other);
        assert_eq!(dma.acknowledged, flags);
        assert_eq!(dma.copies, usize::from(matches!(expected, DmaEvent::Ready(_))));
    }
}

#[test]
fn leaves_a_boundary_arriving_before_ack_pending_for_the_next_irq() {
    let mut dma = MockDma {
        flags: HT,
        remaining: LUT_LEN,
        before_ack: Some((TC, DMA_BUFFER_LEN)),
        ..MockDma::default()
    };
    let mut out = [0; LUT_LEN];
    assert_eq!(receive(&mut dma, &mut out), DmaEvent::Lost(DmaLoss::Overrun));
    assert_eq!(dma.acknowledged, HT);
    assert_eq!(dma.flags, TC);
    assert_eq!(dma.copies, 0);
    assert!(matches!(receive(&mut dma, &mut out), DmaEvent::Ready(_)));
    assert_eq!(dma.flags, 0);
}

#[test]
fn reports_an_error_arriving_before_ack_or_during_the_copy() {
    for error_before_ack in [true, false] {
        let error = Some((TE, LUT_LEN));
        let mut dma = MockDma {
            flags: HT,
            remaining: LUT_LEN,
            before_ack: if error_before_ack { error } else { None },
            during_copy: if error_before_ack { None } else { error },
            ..MockDma::default()
        };
        let mut out = [0; LUT_LEN];
        assert_eq!(
            receive(&mut dma, &mut out),
            DmaEvent::Lost(DmaLoss::TransferError)
        );
        assert_eq!(dma.acknowledged, HT | TE);
        assert_eq!(dma.flags, 0);
    }
}

#[test]
fn rejects_a_copy_crossing_either_half_boundary_or_a_full_lap() {
    for (flags, remaining, during_copy) in [
        (HT, LUT_LEN, (TC, DMA_BUFFER_LEN)),
        (TC, DMA_BUFFER_LEN, (HT, LUT_LEN)),
        (HT, LUT_LEN, (HT | TC, LUT_LEN)),
        (HT, LUT_LEN, (0, 0)), // CNDTR sampled at circular reload.
    ] {
        let mut dma = MockDma {
            flags,
            remaining,
            during_copy: Some(during_copy),
            ..MockDma::default()
        };
        let mut out = [0; LUT_LEN];
        assert_eq!(receive(&mut dma, &mut out), DmaEvent::Lost(DmaLoss::Overrun));
        assert_eq!(dma.copies, 1);
        assert_eq!(dma.flags, during_copy.0);
    }
}

#[test]
fn dma_loss_drops_the_partial_window_and_publication_recovers_with_fresh_blocks() {
    struct FixedGain;
    impl GainControl for FixedGain {
        fn gain_a(&self) -> PgaGain {
            PgaGain::X2
        }

        fn gain_b(&self) -> PgaGain {
            PgaGain::X2
        }

        fn set_gain_a(&mut self, gain: PgaGain) {
            assert_eq!(gain, self.gain_a());
        }

        fn set_gain_b(&mut self, gain: PgaGain) {
            assert_eq!(gain, self.gain_b());
        }
    }

    let mut dma = MockDma::default();
    let mut out = [0; LUT_LEN];
    let mut firmware = Firmware::new(3, None);
    let mut irq = |dma: &mut MockDma| {
        firmware.push_dma(
            receive(dma, &mut out),
            &mut FixedGain,
            ReadoutMode::Separate,
            DiagnosticEvidence {
                excitation: ExcitationEvidence::Unverified,
                sensor:     SensorIntegrity::Unverified,
            },
        )
    };

    for sequence in 1..=6 {
        (dma.flags, dma.remaining) = if sequence % 2 == 1 {
            (HT, LUT_LEN)
        } else {
            (TC, DMA_BUFFER_LEN)
        };
        let event = irq(&mut dma);
        if sequence == 5 {
            let DmaEvent::Ready(frame) = event else {
                panic!("initial window")
            };
            assert_eq!(frame.window.sample.sequence, sequence);
            assert!(frame.window.sample.a.i > frame.window.sample.b.i);
        } else {
            assert!(matches!(event, DmaEvent::Idle));
        }
    }

    // One old block is in the next window. The candidate changes under DMA.
    dma.flags = HT;
    dma.remaining = LUT_LEN;
    dma.during_copy = Some((TC, DMA_BUFFER_LEN));
    assert!(matches!(irq(&mut dma), DmaEvent::Lost(DmaLoss::Overrun)));
    // Start recovery with the TC left pending by the rejected copy.
    assert!(matches!(irq(&mut dma), DmaEvent::Idle));
    for (flags, remaining) in [(HT, LUT_LEN), (TC, DMA_BUFFER_LEN), (HT, LUT_LEN)] {
        (dma.flags, dma.remaining) = (flags, remaining);
        assert!(matches!(irq(&mut dma), DmaEvent::Idle));
    }
    (dma.flags, dma.remaining) = (TC, DMA_BUFFER_LEN);
    let DmaEvent::Ready(frame) = irq(&mut dma) else {
        panic!("recovered window")
    };
    assert_eq!(frame.window.sample.sequence, 11);
    let mut block = [0; LUT_LEN];
    dma.copy(ReadyBlock::First, &mut block);
    let first = crate::iq::demodulate_block(&block, 0);
    dma.copy(ReadyBlock::Second, &mut block);
    let second = crate::iq::demodulate_block(&block, 0);
    assert_eq!(frame.window.sample.a.i, (first.a.i + 2 * second.a.i) / 3);
    assert_eq!(frame.window.sample.b.i, (first.b.i + 2 * second.b.i) / 3);
}
