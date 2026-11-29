use std::vec::Vec;

use super::*;
use crate::firmware::Firmware;
use crate::iq::{
    DemodulatedSample,
    demodulate_block,
    pack_dual_adc,
};
use crate::lut::{
    ADC_MID_SCALE,
    SINE_LUT_I16,
};
use crate::measurement::{
    DiagnosticEvidence,
    ExcitationEvidence,
    MeasuredWindow,
    SensorIntegrity,
};
use crate::mechanical_scale;
use crate::sampling::DmaLoss;

const WORDS: AdcSampleBuffer = [0x0801_0aff; LUT_LEN];
const GAINS: (PgaGain, PgaGain) = (PgaGain::X4, PgaGain::X8);

mod quintic {
    use crate::mechanical_scale;
    include!("../../../tests/data/mechanical_quintic.rs");
}

/// A Separate frame of one demodulated period at ×2/×2.
fn frame(sample: DemodulatedSample) -> ReadoutFrame {
    Firmware::new(1, None).measure_window(
        MeasuredWindow {
            sample,
            gain_a: PgaGain::X2,
            gain_b: PgaGain::X2,
        },
        DiagnosticEvidence {
            excitation: ExcitationEvidence::Unverified,
            sensor:     SensorIntegrity::Unverified,
        },
    )
}

/// Sine amplitudes 900·(1 ∓ ratio) counts on A and B: (B−A)/(B+A) = ratio.
fn separate_period(ratio: f64) -> AdcSampleBuffer {
    SINE_LUT_I16.map(|sine| {
        let sample = |scale: f64| (f64::from(ADC_MID_SCALE) + f64::from(sine) * 0.45 * scale).round() as u16;
        pack_dual_adc(sample(1. - ratio), sample(1. + ratio))
    })
}

fn packets(writer: &mut Writer<'_>, wire: &mut Vec<u8>) {
    loop {
        let before = wire.len();
        writer.advance(InPacket::Idle, |packet| {
            assert!(packet.len() <= PACKET_BYTES);
            wire.extend(packet);
            true
        });
        if before == wire.len() {
            return;
        }
    }
}

fn decode(wire: &[u8]) -> Vec<Vec<u8>> {
    wire.split(|&byte| byte == 0)
        .filter(|record| !record.is_empty())
        .map(|mut record| {
            let mut out = Vec::new();
            while let Some((&code, rest)) = record.split_first() {
                let run = code as usize - 1;
                out.extend(&rest[..run]);
                record = &rest[run..];
                if code != 255 && !record.is_empty() {
                    out.push(0);
                }
            }
            out
        })
        .collect()
}

fn number(record: &[u8]) -> u32 {
    assert_eq!(record.len(), MAX_PAYLOAD);
    assert_eq!(record[0], b'A');
    u32::from_le_bytes(record[1..5].try_into().unwrap())
}

#[test]
fn records_measurements_and_raw_blocks_after_offline_losses() {
    let link = StreamLink::new();
    let (mut adc, mut samples) = (AdcQueue::new(), SampleQueue::new());
    let (mut capture, mut writer) = split(&link, &mut adc, &mut samples, None);
    assert!(!capture.record_dma(DmaEvent::Ready(&WORDS), GAINS));
    assert!(!capture.record_dma(DmaEvent::Lost(DmaLoss::Overrun), GAINS));
    assert!(!capture.record_dma(DmaEvent::Idle, GAINS));

    link.set_open(true);
    capture.gain_changed();
    for _ in 0..3 {
        assert!(capture.record_dma(DmaEvent::Ready(&WORDS), GAINS));
    }
    assert!(capture.record_frame(&frame(DemodulatedSample {
        sequence: 4,
        ..Default::default()
    })));
    let mut wire = Vec::new();
    // No space in the endpoint. The resynchronization byte must be retried.
    writer.advance(InPacket::Idle, |bytes| {
        assert_eq!(bytes, [0]);
        false
    });
    writer.advance(InPacket::Pending, |_| panic!("wrote while USB IN is pending"));
    packets(&mut writer, &mut wire);
    assert_eq!(wire.first(), Some(&0));
    let records = decode(&wire);
    assert_eq!(records.len(), 5);
    // One block dropped offline, one DMA loss.
    assert_eq!(records[0], b"S\x01\0\0\0\x01\0\0\0");
    // The frame names the `A` number of the block recorded before it, the
    // last of 3..=5 after the offline block 1 and the DMA loss 2.
    assert_eq!(records[1], b"M4 0.000 0.0 0.000 0.0 block=5\r\n");
    for (index, record) in records[2..].iter().enumerate() {
        assert_eq!(number(record), 3 + index as u32);
        assert_eq!(&record[5..7], &[if index < 2 { 0x84 } else { 4 }, 8]);
        assert!(
            record[7..]
                .chunks_exact(4)
                .all(|bytes| bytes == WORDS[0].to_le_bytes())
        );
    }
}

#[test]
fn measurement_lines_carry_the_position_of_a_calibrated_board() {
    let scale = quintic::mechanical_calibration().unwrap();
    let link = StreamLink::new();
    let (mut adc, mut samples) = (AdcQueue::new(), SampleQueue::new());
    let (mut capture, mut writer) = split(&link, &mut adc, &mut samples, Some(scale));
    link.set_open(true);
    let inside = frame(demodulate_block(&separate_period(0.1), 7));
    let beyond = frame(demodulate_block(&separate_period(0.2), 8));
    let rejected = frame(DemodulatedSample {
        sequence: 9,
        ..Default::default()
    });
    assert!(rejected.reading.is_err());
    let x = inside.position(&scale).unwrap();
    // e = 0.004x − 4·10⁻⁷x³ of the table: ratio 0.1 sits near 27 µm.
    assert!((x.0 - 27.).abs() < 1., "{x:?}");
    for frame in [inside, beyond, rejected] {
        assert!(capture.record_frame(&frame));
    }
    let mut wire = Vec::new();
    packets(&mut writer, &mut wire);
    let lines: Vec<_> = decode(&wire)
        .into_iter()
        .filter_map(|record| {
            record
                .strip_prefix(b"M")
                .map(|line| std::string::String::from_utf8(line.to_vec()).unwrap())
        })
        .collect();
    assert_eq!(lines.len(), 3, "{lines:?}");
    fn field(line: &str) -> &str {
        line.trim_end().rsplit(' ').next().unwrap()
    }
    assert_eq!(field(&lines[0]), std::format!("position_um={:+.6}", x.0));
    assert_eq!(field(&lines[1]), "position_unavailable=OutsideCalibration");
    assert_eq!(field(&lines[2]), "position_unavailable=NoReading");
    // A line of the extreme travel of the scale type still fits.
    let mut line = heapless::String::<LINE_BYTES>::new();
    let extreme = DemodulatedSample {
        sequence: u32::MAX,
        ..rejected.window.sample
    };
    format_sample(
        extreme,
        BlockNumber(u32::MAX),
        Some(Ok(mechanical_scale::Micrometers(-mechanical_scale::MAX_TRAVEL.0))),
        &mut line,
    )
    .unwrap();
}

#[test]
fn congestion_counts_drops_and_resumes_with_contiguous_numbers() {
    let link = StreamLink::new();
    let (mut adc, mut samples) = (AdcQueue::new(), SampleQueue::new());
    let (mut capture, mut writer) = split(&link, &mut adc, &mut samples, None);
    link.set_open(true);
    for _ in 0..ADC_QUEUE_CAPACITY {
        assert!(capture.record_dma(DmaEvent::Ready(&WORDS), GAINS));
    }
    for _ in 0..2 {
        assert!(!capture.record_dma(DmaEvent::Ready(&WORDS), GAINS));
    }

    let mut wire = Vec::new();
    // Drain the first few records, which frees slots without emptying the queue.
    for _ in 0..20 {
        writer.advance(InPacket::Idle, |packet| {
            wire.extend(packet);
            true
        });
    }
    assert!(!capture.record_dma(DmaEvent::Ready(&WORDS), GAINS));
    packets(&mut writer, &mut wire);
    for _ in 0..66 {
        assert!(capture.record_dma(DmaEvent::Ready(&WORDS), GAINS));
    }
    packets(&mut writer, &mut wire);
    let records = decode(&wire);
    assert_eq!(records[0], b"S\x02\0\0\0\0\0\0\0");
    assert!(records.iter().any(|record| record == b"S\x03\0\0\0\0\0\0\0"));
    let numbers: Vec<_> = records
        .iter()
        .filter(|record| record[0] == b'A')
        .map(|record| number(record))
        .collect();
    let capacity = ADC_QUEUE_CAPACITY as u32;
    assert!(
        numbers
            .into_iter()
            .eq((1..=capacity).chain(capacity + 4..=capacity + 69))
    );
}

#[test]
fn reconnect_cancels_partial_and_queued_blocks_and_keeps_fresh_blocks() {
    let link = StreamLink::new();
    let (mut adc, mut samples) = (AdcQueue::new(), SampleQueue::new());
    let (mut capture, mut writer) = split(&link, &mut adc, &mut samples, None);
    link.set_open(true);
    let mut wire = Vec::new();
    packets(&mut writer, &mut wire);
    for _ in 0..2 {
        assert!(capture.record_dma(DmaEvent::Ready(&WORDS), GAINS));
    }
    writer.advance(InPacket::Idle, |packet| {
        assert_eq!(packet.len(), PACKET_BYTES);
        wire.extend(packet);
        true
    });

    link.set_open(false);
    assert!(!capture.record_dma(DmaEvent::Ready(&WORDS), GAINS));
    link.set_open(true);
    assert!(capture.record_dma(DmaEvent::Ready(&WORDS), GAINS));
    let mut resumed = Vec::new();
    packets(&mut writer, &mut resumed);
    assert_eq!(resumed.first(), Some(&0));
    let resumed = decode(&resumed);
    assert_eq!(resumed[0], b"S\x03\0\0\0\0\0\0\0");
    assert_eq!(number(&resumed[1]), 4);
    assert_eq!(resumed.len(), 2);
}

#[test]
fn dma_losses_reach_the_host_in_the_status_record() {
    let link = StreamLink::new();
    let (mut adc, mut samples) = (AdcQueue::new(), SampleQueue::new());
    let (mut capture, mut writer) = split(&link, &mut adc, &mut samples, None);
    link.set_open(true);
    let mut wire = Vec::new();
    packets(&mut writer, &mut wire);
    assert!(capture.record_dma(DmaEvent::Ready(&WORDS), GAINS));
    // A transfer error stops the acquisition, so no later block wakes the
    // writer: the loss itself does. The status follows the queued block.
    assert!(capture.record_dma(DmaEvent::Lost(DmaLoss::TransferError), GAINS));
    packets(&mut writer, &mut wire);
    let records = decode(&wire);
    assert_eq!(records.len(), 3);
    assert_eq!(records[0], b"S\0\0\0\0\0\0\0\0");
    assert_eq!(number(&records[1]), 1);
    assert_eq!(records[2], b"S\0\0\0\0\x01\0\0\0");
}

#[test]
fn cobs_handles_maximum_length_without_zero_bytes_in_the_body() {
    let payload = [0xff; ADC_RECORD_BYTES];
    let mut record = WireRecord::empty();
    record.encode(true, b'A', |cobs| cobs.push(&payload));
    let bytes = &record.bytes[..record.len];
    assert_eq!(bytes.len(), WIRE_BYTES);
    assert_eq!(bytes.last(), Some(&0));
    assert!(!bytes[..bytes.len() - 1].contains(&0));
    assert_eq!(&decode(bytes)[0][1..], &payload);
}
