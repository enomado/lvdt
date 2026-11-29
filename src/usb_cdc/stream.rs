use core::sync::atomic::{
    AtomicU32,
    Ordering,
};

use heapless::spsc::{
    Consumer,
    Producer,
    Queue,
};

use crate::firmware::{
    ReadoutFrame,
    TRANSITION_BLOCKS,
};
use crate::lut::LUT_LEN;
use crate::mechanical_scale::MechanicalScale;
use crate::pga::PgaGain;
use crate::sampling::{
    AdcSampleBuffer,
    DmaEvent,
};
use crate::usb_cdc::{
    BlockNumber,
    MIXED_GAIN_FLAG,
    format_sample,
};

pub const PACKET_BYTES: usize = 64;
const ADC_QUEUE_CAPACITY: usize = 80;
const ADC_RESUME_AT: usize = 8;
const STATUS_INTERVAL: u32 = 64;
pub const ADC_RECORD_BYTES: usize = 6 + 4 * LUT_LEN;
const MAX_PAYLOAD: usize = 1 + ADC_RECORD_BYTES;
pub const WIRE_BYTES: usize = MAX_PAYLOAD + MAX_PAYLOAD / 254 + 2;
/// Longest `M` line: five numeric fields and a position bounded by
/// `mechanical_scale::MAX_TRAVEL` stay well below this.
pub const LINE_BYTES: usize = 128;

pub type AdcQueue = Queue<AdcRecord, { ADC_QUEUE_CAPACITY + 1 }>;
pub type SampleQueue = Queue<SampleRecord, 9>;

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum InPacket {
    Idle,
    Pending,
    Aborted,
}

#[derive(Clone, Copy, Default, PartialEq, Eq)]
struct Session(u32);

impl Session {
    fn is_open(self) -> bool {
        self.0 & 1 != 0
    }
}

#[derive(Default)]
pub struct StreamLink {
    session:     AtomicU32,
    dropped_adc: AtomicU32,
    /// DMA losses of the acquisition, one per `DmaEvent::Lost`, whether or
    /// not a host is reading. Each reserves at least one `A` number.
    lost_dma:    AtomicU32,
}

impl StreamLink {
    pub const fn new() -> Self {
        Self {
            session:     AtomicU32::new(0),
            dropped_adc: AtomicU32::new(0),
            lost_dma:    AtomicU32::new(0),
        }
    }

    // USB_LP is the only writer. A new ID fences off queued data from the
    // previous open even if DTR falls and rises between writer invocations.
    pub fn set_open(&self, open: bool) {
        let old = self.session();
        if open != old.is_open() {
            self.session.store(old.0.wrapping_add(1), Ordering::Relaxed);
        }
    }

    fn session(&self) -> Session {
        Session(self.session.load(Ordering::Relaxed))
    }

    fn drop_adc(&self) {
        self.dropped_adc.fetch_add(1, Ordering::Relaxed);
    }
}

pub struct AdcRecord {
    session: Session,
    number:  BlockNumber,
    gains:   [u8; 2],
    words:   AdcSampleBuffer,
}

/// A published frame. The writer converts it to µm, outside the DMA handler.
pub struct SampleRecord {
    session: Session,
    /// `A` number of the window's last block.
    block:   BlockNumber,
    frame:   ReadoutFrame,
}

pub struct Capture<'a> {
    link:       &'a StreamLink,
    adc:        Producer<'a, AdcRecord>,
    samples:    Producer<'a, SampleRecord>,
    number:     BlockNumber,
    transition: u8,
    congested:  bool,
}

/// `mechanical` is the board's scale; with None the `M` lines carry no
/// position field.
pub fn split<'a>(
    link: &'a StreamLink,
    adc: &'a mut AdcQueue,
    samples: &'a mut SampleQueue,
    mechanical: Option<MechanicalScale>,
) -> (Capture<'a>, Writer<'a>) {
    let (adc_tx, adc_rx) = adc.split();
    let (sample_tx, sample_rx) = samples.split();
    (
        Capture {
            link,
            adc: adc_tx,
            samples: sample_tx,
            number: BlockNumber::default(),
            transition: 0,
            congested: false,
        },
        Writer {
            link,
            adc: adc_rx,
            samples: sample_rx,
            mechanical,
            session: Session::default(),
            status: None,
            record: WireRecord::empty(),
            offset: 0,
        },
    )
}

impl Capture<'_> {
    /// A checked block is copied at most once into a bounded SPSC queue.
    /// Return true when the writer has new work. The acquisition sequence
    /// stays independent of the USB stream and of the replay file numbering.
    pub fn record_dma(&mut self, event: DmaEvent<&AdcSampleBuffer>, gains: (PgaGain, PgaGain)) -> bool {
        let next = self.number.0.checked_add(1);
        let words = match event {
            DmaEvent::Idle => return false,
            DmaEvent::Lost(_) => {
                // Sticky DMA flags cannot tell us the exact number missed.
                // Reserve at least one number so replay resets its window.
                self.number.0 = self.number.0.saturating_add(1);
                self.link.lost_dma.fetch_add(1, Ordering::Relaxed);
                // The status is new work: after a transfer error no later
                // block would wake the writer to send it.
                return self.link.session().is_open();
            }
            DmaEvent::Ready(words) => words,
        };
        let mixed = if self.transition > 0 {
            self.transition -= 1;
            MIXED_GAIN_FLAG
        } else {
            0
        };
        let Some(number) = next else {
            self.link.drop_adc();
            return false;
        };
        self.number = BlockNumber(number);

        let session = self.link.session();
        if !session.is_open() {
            self.congested = false;
            self.link.drop_adc();
            return false;
        }
        if self.congested {
            // Reserve room for a whole replay window through short bursts
            // of backpressure. Isolated losses would keep restarting replay.
            self.congested = self.adc.len() > ADC_RESUME_AT;
        }
        if self.congested || !self.adc.ready() {
            self.congested = true;
            self.link.drop_adc();
            return false;
        }
        // The sole consumer can only free slots while we copy this period.
        self.adc
            .enqueue(AdcRecord {
                session,
                number: self.number,
                gains: [gains.0.as_num() | mixed, gains.1.as_num()],
                words: *words,
            })
            .ok()
            .expect("checked space in ADC queue");
        true
    }

    pub fn gain_changed(&mut self) {
        // The next period may already be in progress at the CSR writes.
        // Mark the two quarantined periods conservatively, using the new
        // settled pair in their headers.
        self.transition = TRANSITION_BLOCKS;
    }

    /// Call after `record_dma` for the block that completed the frame, so
    /// the line names that block's `A` number.
    pub fn record_frame(&mut self, frame: &ReadoutFrame) -> bool {
        let session = self.link.session();
        session.is_open()
            && self
                .samples
                .enqueue(SampleRecord {
                    session,
                    block: self.number,
                    frame: *frame,
                })
                .is_ok()
    }
}

pub struct Writer<'a> {
    link:       &'a StreamLink,
    adc:        Consumer<'a, AdcRecord>,
    samples:    Consumer<'a, SampleRecord>,
    mechanical: Option<MechanicalScale>,
    session:    Session,
    /// Counters of the last `S`; None until the session's first.
    status:     Option<Status>,
    record:     WireRecord,
    offset:     usize,
}

/// Payload of an `S` record: two `u32` LE counters, modulo 2³².
#[derive(Clone, Copy, PartialEq, Eq)]
struct Status {
    dropped_adc: u32,
    lost_dma:    u32,
}

impl Writer<'_> {
    /// Called on IN completion, session change, or new work. Submit at most
    /// one packet. A blocked endpoint leaves the cursor in place.
    pub fn advance(&mut self, packet: InPacket, mut send: impl FnMut(&[u8]) -> bool) {
        let session = self.link.session();
        if self.session != session {
            if self.record.adc && (self.offset < self.record.len || packet != InPacket::Idle) {
                self.link.drop_adc();
            }
            self.session = session;
            self.record = WireRecord::empty();
            self.offset = 0;
            self.status = None;
            while self.adc.peek().is_some_and(|block| block.session != session) {
                self.adc.dequeue();
                self.link.drop_adc();
            }
            while self
                .samples
                .peek()
                .is_some_and(|sample| sample.session != session)
            {
                self.samples.dequeue();
            }
            if session.is_open() {
                // Terminate any partial COBS record left by the old session.
                self.record.len = 1;
            }
        }
        if !session.is_open() || packet == InPacket::Pending {
            return;
        }
        if self.offset == self.record.len && !self.prepare_record() {
            return;
        }
        let end = (self.offset + PACKET_BYTES).min(self.record.len);
        if send(&self.record.bytes[self.offset..end]) {
            self.offset = end;
        }
    }

    fn prepare_record(&mut self) -> bool {
        let status = Status {
            dropped_adc: self.link.dropped_adc.load(Ordering::Relaxed),
            lost_dma:    self.link.lost_dma.load(Ordering::Relaxed),
        };
        if self.status.is_none_or(|last| {
            status.dropped_adc.wrapping_sub(last.dropped_adc) >= STATUS_INTERVAL
                || (status != last && self.adc.is_empty())
        }) {
            self.status = Some(status);
            self.record.encode(false, b'S', |cobs| {
                cobs.push(&status.dropped_adc.to_le_bytes());
                cobs.push(&status.lost_dma.to_le_bytes());
            });
        } else if let Some(record) = self.samples.dequeue() {
            let frame = record.frame;
            // Priority 3: the bisection delays USB_LP by the same amount,
            // bounded by `mechanical_scale::BISECTION_STEPS`.
            let position = self.mechanical.as_ref().map(|scale| frame.position(scale));
            let mut line = heapless::String::<LINE_BYTES>::new();
            format_sample(frame.window.sample, record.block, position, &mut line)
                .expect("measurement line fits LINE_BYTES");
            self.record.encode(false, b'M', |cobs| cobs.push(line.as_bytes()));
        } else if let Some(block) = self.adc.peek() {
            self.record.encode(true, b'A', |cobs| {
                cobs.push(&block.number.0.to_le_bytes());
                cobs.push(&block.gains);
                for word in &block.words {
                    cobs.push(&word.to_le_bytes());
                }
            });
            self.adc.dequeue();
        } else {
            return false;
        }
        self.offset = 0;
        true
    }
}

struct WireRecord {
    bytes: [u8; WIRE_BYTES],
    len:   usize,
    adc:   bool,
}

impl WireRecord {
    const fn empty() -> Self {
        Self {
            bytes: [0; WIRE_BYTES],
            len:   0,
            adc:   false,
        }
    }

    fn encode(&mut self, adc: bool, tag: u8, payload: impl FnOnce(&mut Cobs<'_>)) {
        let mut cobs = Cobs {
            out:  &mut self.bytes,
            code: 0,
            end:  1,
        };
        cobs.push(&[tag]);
        payload(&mut cobs);
        cobs.finish_run();
        cobs.out[cobs.code] = 0;
        self.len = cobs.end;
        self.adc = adc;
    }
}

struct Cobs<'a> {
    out:  &'a mut [u8; WIRE_BYTES],
    code: usize,
    end:  usize,
}

impl Cobs<'_> {
    fn push(&mut self, bytes: &[u8]) {
        for &byte in bytes {
            if byte == 0 {
                self.finish_run();
            } else {
                self.out[self.end] = byte;
                self.end += 1;
                if self.end - self.code == 255 {
                    self.finish_run();
                }
            }
        }
    }

    fn finish_run(&mut self) {
        self.out[self.code] = (self.end - self.code) as u8;
        self.code = self.end;
        self.end += 1;
    }
}

#[cfg(test)]
mod tests;
