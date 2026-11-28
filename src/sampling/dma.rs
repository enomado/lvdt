use super::{
    AdcSampleBuffer,
    DmaEvent,
    DmaLoss,
    LUT_LEN,
    ReadyBlock,
};

pub(super) const DMA_BUFFER_LEN: usize = 2 * LUT_LEN;

// RM0440 Rev 9 §12.6.1–2: DMA1 channel 2 uses the same bit positions in
// ISR and IFCR. IFCR is write-one-to-clear. Avoid CGIF on the active channel
// (ES0430 §2.3.1), and acknowledge only flags observed in the ISR snapshot.
const TC: u32 = 1 << 5;
const HT: u32 = 1 << 6;
const TE: u32 = 1 << 7;
const FLAGS: u32 = HT | TC | TE;

pub(super) trait DmaIo {
    fn read_isr(&mut self) -> u32;
    fn acknowledge(&mut self, flags: u32);
    fn remaining(&mut self) -> usize;
    fn copy(&mut self, block: ReadyBlock, out: &mut AdcSampleBuffer);
}

pub(super) fn receive<'a>(
    dma: &mut impl DmaIo,
    out: &'a mut AdcSampleBuffer,
) -> DmaEvent<&'a AdcSampleBuffer> {
    let flags = dma.read_isr() & FLAGS;
    if flags == 0 {
        return DmaEvent::Idle;
    }
    dma.acknowledge(flags);

    let block = match flags {
        HT => ReadyBlock::First,
        TC => ReadyBlock::Second,
        flags if flags & TE != 0 => return DmaEvent::Lost(DmaLoss::TransferError),
        _ => return DmaEvent::Lost(DmaLoss::Overrun),
    };

    let stable = if block.is_inactive(dma.remaining()) {
        dma.copy(block, out);
        block.is_inactive(dma.remaining())
    } else {
        false
    };

    // Read after the last CNDTR check. A full lap can return CNDTR to the
    // same half, but at least the opposite sticky flag survives our W1C,
    // even if the DMA crosses a boundary before the acknowledgment.
    let pending = dma.read_isr() & FLAGS;
    if pending & TE != 0 {
        dma.acknowledge(pending);
        return DmaEvent::Lost(DmaLoss::TransferError);
    }
    // A late HT/TC stays pending for the next IRQ, which can take that half
    // if it is still stable.
    if stable && pending == 0 {
        DmaEvent::Ready(out)
    } else {
        DmaEvent::Lost(DmaLoss::Overrun)
    }
}

impl ReadyBlock {
    fn is_inactive(self, remaining: usize) -> bool {
        // RM0440 §12.4.4–5: CNDTR counts writes still due and reloads at TC.
        // Treat a zero at the circular reload boundary as ambiguous.
        match self {
            Self::First => (1..=LUT_LEN).contains(&remaining),
            Self::Second => (LUT_LEN + 1..=DMA_BUFFER_LEN).contains(&remaining),
        }
    }
}

#[cfg(test)]
mod tests;
