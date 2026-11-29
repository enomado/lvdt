use core::cell::RefCell;
use std::vec::Vec;

use embedded_hal::i2c::{
    ErrorKind,
    ErrorType,
    NoAcknowledgeSource,
    Operation,
};

use super::*;
use crate::display::format_frame;
use crate::firmware::Firmware;
use crate::iq::DemodulatedSample;
use crate::measurement::{
    DiagnosticEvidence,
    ExcitationEvidence,
    MeasuredWindow,
    SensorIntegrity,
};
use crate::pga::PgaGain;

const START_INIT: &[u8] = &[0x00, 0xae];
const DIM_CONTRAST: &[u8] = &[0x00, 0x81, 0x2f];
const DATA: u8 = 0x40;
const FRAME_BYTES: usize = 128 * 32 / 8;

#[derive(Clone, Copy)]
enum NackAt {
    FirstWrite,
    DimContrast,
    SecondDataChunk,
}

#[derive(Default)]
struct BusTrace {
    writes: Vec<Vec<u8>>,
    data:   Vec<u8>,
    nack:   Option<NackAt>,
}

struct TestBus<'a>(&'a RefCell<BusTrace>);

impl ErrorType for TestBus<'_> {
    type Error = ErrorKind;
}

impl I2c for TestBus<'_> {
    fn transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), Self::Error> {
        assert_eq!(address, 0x3c);
        let [Operation::Write(bytes)] = operations else {
            panic!("expected one SSD1306 write");
        };
        let mut trace = self.0.borrow_mut();
        trace.writes.push(bytes.to_vec());
        let is_data = bytes[0] == DATA;
        let rejected = match trace.nack {
            Some(NackAt::FirstWrite) => trace.writes.len() == 1,
            Some(NackAt::DimContrast) => *bytes == DIM_CONTRAST,
            Some(NackAt::SecondDataChunk) => is_data && !trace.data.is_empty(),
            None => false,
        };
        if rejected {
            return Err(ErrorKind::NoAcknowledge(NoAcknowledgeSource::Unknown));
        }
        if is_data {
            trace.data.extend_from_slice(&bytes[1..]);
        }
        Ok(())
    }
}

#[test]
fn retries_initialization_after_repeated_nacks_and_failed_brightness() {
    let trace = RefCell::new(BusTrace::default());
    let mut oled = Oled::new(TestBus(&trace));
    assert!(trace.borrow().writes.is_empty());

    for _ in 0..5 {
        *trace.borrow_mut() = BusTrace {
            nack: Some(NackAt::FirstWrite),
            ..BusTrace::default()
        };
        assert!(matches!(
            oled.refresh(None, ReadoutMode::Separate, ScreenMode::Status, None),
            Err(DisplayError::BusWriteError)
        ));
        assert_eq!(trace.borrow().writes, [START_INIT]);
    }

    *trace.borrow_mut() = BusTrace {
        nack: Some(NackAt::DimContrast),
        ..BusTrace::default()
    };
    assert!(matches!(
        oled.refresh(None, ReadoutMode::Separate, ScreenMode::Status, None),
        Err(DisplayError::BusWriteError)
    ));
    assert_eq!(trace.borrow().writes.first().unwrap(), START_INIT);
    assert_eq!(trace.borrow().writes.last().unwrap(), DIM_CONTRAST);
    assert!(trace.borrow().data.is_empty());

    *trace.borrow_mut() = BusTrace::default();
    oled.refresh(None, ReadoutMode::Separate, ScreenMode::Status, None)
        .unwrap();
    assert_eq!(trace.borrow().writes.first().unwrap(), START_INIT);
    assert!(trace.borrow().writes.iter().any(|bytes| bytes == DIM_CONTRAST));
    assert_eq!(trace.borrow().data.len(), FRAME_BYTES);
}

#[test]
fn redraws_current_screen_in_full_after_partial_frame() {
    let trace = RefCell::new(BusTrace::default());
    let mut oled = Oled::new(TestBus(&trace));
    let frame = Firmware::new(1, None).measure_window(
        MeasuredWindow {
            sample: DemodulatedSample::default(),
            gain_a: PgaGain::X2,
            gain_b: PgaGain::X64,
        },
        DiagnosticEvidence {
            excitation: ExcitationEvidence::Unverified,
            sensor:     SensorIntegrity::Unverified,
        },
    );
    let mut refresh = |mode| oled.refresh(Some(&frame), ReadoutMode::Separate, mode, None);

    let mut reference_frames = Vec::new();
    for (mode, top, bottom) in [
        (ScreenMode::Status, "ALx2    0.0%", "BLx64   0.0%"),
        (ScreenMode::Phase, "A phase --", "B phase --"),
        (ScreenMode::Position, "POS    --  ", "ALx2  BLx64"),
        (ScreenMode::Raw, "AS000 ~  --%", "BS000 ~  --%"),
    ] {
        let (actual_top, actual_bottom) = format_frame(&frame, mode);
        assert_eq!((actual_top.as_str(), actual_bottom.as_str()), (top, bottom));
        *trace.borrow_mut() = BusTrace::default();
        refresh(mode).unwrap();
        assert_eq!(trace.borrow().data.len(), FRAME_BYTES);
        assert!(!reference_frames.contains(&trace.borrow().data));
        reference_frames.push(trace.borrow().data.clone());
    }

    *trace.borrow_mut() = BusTrace {
        nack: Some(NackAt::SecondDataChunk),
        ..BusTrace::default()
    };
    assert!(matches!(
        refresh(ScreenMode::Phase),
        Err(DisplayError::BusWriteError)
    ));
    assert_ne!(trace.borrow().writes.first().unwrap(), START_INIT);
    assert_eq!(trace.borrow().data.len(), 16);

    *trace.borrow_mut() = BusTrace::default();
    refresh(ScreenMode::Raw).unwrap();
    assert_eq!(trace.borrow().writes.first().unwrap(), START_INIT);
    assert!(trace.borrow().writes.iter().any(|bytes| bytes == DIM_CONTRAST));
    assert_eq!(trace.borrow().data, reference_frames[3]);

    *trace.borrow_mut() = BusTrace::default();
    refresh(ScreenMode::Position).unwrap();
    assert_ne!(trace.borrow().writes.first().unwrap(), START_INIT);
    assert_eq!(trace.borrow().data, reference_frames[2]);
}
