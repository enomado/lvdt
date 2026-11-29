#![cfg(unix)]

use std::fs;
use std::io::Write;
use std::path::PathBuf;
use std::process::{
    Command,
    Stdio,
};
use std::time::Duration;

use lvdt::firmware::{
    Firmware,
    SMOOTHING_BLOCKS,
};
use lvdt::iq::pack_dual_adc;
use lvdt::lut::{
    ADC_MID_SCALE,
    SINE_LUT_I16,
};
use lvdt::measurement::{
    DiagnosticEvidence,
    ExcitationEvidence,
    SensorIntegrity,
};
use lvdt::pga::PgaGain;
use lvdt::sampling::{
    AdcSampleBuffer,
    DmaEvent,
    DmaLoss,
};
use lvdt::usb_cdc::stream::{
    self,
    AdcQueue,
    InPacket,
    SampleQueue,
    StreamLink,
    WIRE_BYTES,
    Writer,
};
use serialport::{
    SerialPort,
    TTYPort,
};

struct TempDirectory(PathBuf);

impl Drop for TempDirectory {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn drain(writer: &mut Writer<'_>, wire: &mut Vec<u8>) {
    loop {
        let before = wire.len();
        writer.advance(InPacket::Idle, |packet| {
            wire.extend_from_slice(packet);
            true
        });
        if wire.len() == before {
            break;
        }
    }
}

fn period(a: i32, b: i32) -> AdcSampleBuffer {
    SINE_LUT_I16.map(|sine| {
        let sample = |divisor| (ADC_MID_SCALE as i32 + i32::from(sine) / divisor) as u16;
        pack_dual_adc(sample(a), sample(b))
    })
}

fn fixture() -> (Vec<u8>, Vec<u8>) {
    let link = StreamLink::new();
    let (mut adc, mut samples) = (AdcQueue::new(), SampleQueue::new());
    let (mut capture, mut writer) = stream::split(&link, &mut adc, &mut samples, None);
    let mut wire = Vec::new();
    let mut expected_adc = Vec::new();
    let x2 = PgaGain::X2;
    let x4 = PgaGain::X4;
    // Both inputs below a quarter of the reference: after the window 5..=68
    // the AGC steps ×2 → ×4, as the stream shows. B doubles A sample by
    // sample, so the weak codes keep the ratio at exactly 1/3.
    let before = SINE_LUT_I16.map(|sine| {
        let a = i32::from(sine) / 10;
        pack_dual_adc(
            (ADC_MID_SCALE as i32 + a) as u16,
            (ADC_MID_SCALE as i32 + 2 * a) as u16,
        )
    });
    let after = period(2, 4);

    // Two blocks are lost before the first status. Then a gain change and
    // two different sources of loss exercise the writer used by usb_writer.
    for _ in 0..2 {
        assert!(!capture.record_dma(DmaEvent::Ready(&before), (x2, x2)));
    }
    link.set_open(true);
    for number in 3u32..=202 {
        if number == 69 {
            capture.gain_changed();
        }
        if number == 135 {
            link.set_open(false);
            assert!(!capture.record_dma(DmaEvent::Ready(&after), (x4, x4)));
            continue;
        }
        if number == 136 {
            assert!(!capture.record_dma(DmaEvent::Lost(DmaLoss::Overrun), (x4, x4)));
            link.set_open(true);
            continue;
        }
        let (words, gain) = if number < 69 { (&before, x2) } else { (&after, x4) };
        assert!(capture.record_dma(DmaEvent::Ready(words), (gain, gain)));
        if number == 68 {
            // The window 5..=68 of the identical `before` periods, which
            // `adc-capture` recomputes from the recording to check the line.
            let frame = Firmware::new(SMOOTHING_BLOCKS, None).measure_blocks(
                std::iter::repeat_n(&before, SMOOTHING_BLOCKS as usize),
                68,
                (x2, x2),
                DiagnosticEvidence {
                    excitation: ExcitationEvidence::Unverified,
                    sensor:     SensorIntegrity::Unverified,
                },
            );
            assert!(capture.record_frame(&frame));
        }
        drain(&mut writer, &mut wire);

        expected_adc.extend(number.to_le_bytes());
        let mixed = if matches!(number, 69 | 70) { 0x80 } else { 0 };
        expected_adc.extend([gain.as_num() | mixed, gain.as_num()]);
        for &word in words {
            expected_adc.extend(word.to_le_bytes());
        }
    }
    (wire, expected_adc)
}

#[test]
fn captures_firmware_stream_from_port_and_file_and_matches_replay() {
    let path = std::env::temp_dir().join(format!("lvdt-adc-capture-{}", std::process::id()));
    fs::create_dir(&path).unwrap();
    let temp = TempDirectory(path);
    let (wire, expected_adc) = fixture();

    let wire_path = temp.0.join("stream.cobs");
    // Include an invalid COBS run, an oversized record and a partial tail.
    // The next delimiter must restore framing without changing the ADC file.
    let broken_wire = [&[5, 42, 0][..], &[1; WIRE_BYTES], &[0], &wire, &[4, 42]].concat();
    fs::write(&wire_path, broken_wire).unwrap();
    let captured_file = temp.0.join("file.adc");
    let from_file = Command::new(env!("CARGO_BIN_EXE_lvdt"))
        .args(["adc-capture", "separate", "--file"])
        .arg(&wire_path)
        .arg(&captured_file)
        .output()
        .unwrap();
    assert!(from_file.status.success(), "{from_file:?}");
    assert_eq!(fs::read(&captured_file).unwrap(), expected_adc);
    assert_eq!(
        from_file.stderr,
        b"usb adc_blocks=198 malformed_records=2 truncated_record=true missing_blocks=2 \
          dropped_adc_first=2 dropped_adc_last=3 dropped_adc_delta=1 dma_lost_first=0 dma_lost_last=1 dma_lost_delta=1\n\
          board_lines matched=1 mismatched=0 unmatched=0 positions=0 other_axis=0 without_position=1\n\
          board_agc matched=0 steps=0 mismatched=0 unmatched=0 unresolved=1\n"
    );
    // The stream starts with that window: its lockout is unknown, and a
    // locked AGC would have held. So the step after it is not compared.

    let (mut master, slave) = TTYPort::pair().unwrap();
    master.set_timeout(Duration::from_secs(3)).unwrap();
    let captured_port = temp.0.join("port.adc");
    let child = Command::new(env!("CARGO_BIN_EXE_lvdt"))
        .args([
            "adc-capture",
            "separate",
            "--port",
            &slave.name().unwrap(),
            "--blocks",
            "198",
        ])
        .arg(&captured_port)
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    for chunk in wire.chunks(79) {
        master.write_all(chunk).unwrap();
    }
    let from_port = child.wait_with_output().unwrap();
    assert!(from_port.status.success(), "{from_port:?}");
    assert_eq!(fs::read(&captured_port).unwrap(), expected_adc);
    assert_eq!(
        from_port.stderr,
        b"usb adc_blocks=198 malformed_records=0 truncated_record=false missing_blocks=2 \
          dropped_adc_first=2 dropped_adc_last=3 dropped_adc_delta=1 dma_lost_first=0 dma_lost_last=1 dma_lost_delta=1\n\
          board_lines matched=1 mismatched=0 unmatched=0 positions=0 other_axis=0 without_position=1\n\
          board_agc matched=0 steps=0 mismatched=0 unmatched=0 unresolved=1\n"
    );

    let replay = Command::new(env!("CARGO_BIN_EXE_lvdt"))
        .args(["adc-replay", "separate", "--block-gains"])
        .arg(&captured_port)
        .output()
        .unwrap();
    assert!(replay.status.success(), "{replay:?}");
    assert_eq!(from_file.stdout, replay.stdout);
    assert_eq!(from_port.stdout, replay.stdout);
    let stdout = String::from_utf8(replay.stdout).unwrap();
    let lines: Vec<_> = stdout.lines().collect();
    assert_eq!(lines.len(), 4, "{stdout}");
    assert!(lines[0].starts_with("frame block=68 sequence=66 mode=Separate gain_a=2 gain_b=2 ratio=+"));
    assert!(lines[1].starts_with("frame block=134 sequence=132 mode=Separate gain_a=4 gain_b=4 ratio=-"));
    assert_eq!(lines[2], "unavailable reason=Gap first_missing=135 missing=2");
    assert!(lines[3].starts_with("frame block=202 sequence=198 mode=Separate gain_a=4 gain_b=4 ratio=-"));

    let calibration = temp.0.join("mechanical.txt");
    fs::write(
        &calibration,
        "lvdt-mechanical-v1 separate-ratio\n-10 -0.5\n0 0\n10 0.5\n",
    )
    .unwrap();
    let captured_calibrated = temp.0.join("calibrated.adc");
    let capture = Command::new(env!("CARGO_BIN_EXE_lvdt"))
        .args(["adc-capture", "separate", "--mechanical"])
        .arg(&calibration)
        .arg("--file")
        .arg(&wire_path)
        .arg(&captured_calibrated)
        .output()
        .unwrap();
    let calibrated = Command::new(env!("CARGO_BIN_EXE_lvdt"))
        .args(["adc-replay", "separate", "--mechanical"])
        .arg(&calibration)
        .arg("--block-gains")
        .arg(&captured_calibrated)
        .output()
        .unwrap();
    assert!(capture.status.success(), "{capture:?}");
    assert!(calibrated.status.success(), "{calibrated:?}");
    assert_eq!(capture.stdout, calibrated.stdout);
    assert_eq!(fs::read(&captured_calibrated).unwrap(), expected_adc);
    let with_positions = String::from_utf8(calibrated.stdout).unwrap();
    let positions: Vec<f64> = with_positions
        .split_whitespace()
        .filter_map(|field| field.strip_prefix("position_um="))
        .map(|position| position.parse().unwrap())
        .collect();
    assert_eq!(positions.len(), 3, "{with_positions}");
    for (actual, expected) in positions.into_iter().zip([20. / 3., -20. / 3., -20. / 3.]) {
        assert!((actual - expected).abs() < 0.01, "{with_positions}");
    }

    let wrong_axis = Command::new(env!("CARGO_BIN_EXE_lvdt"))
        .args(["adc-capture", "midpoint-synthetic", "--mechanical"])
        .arg(&calibration)
        .arg("--file")
        .arg(&wire_path)
        .arg(temp.0.join("wrong-axis.adc"))
        .output()
        .unwrap();
    assert!(!wrong_axis.status.success());
    assert!(String::from_utf8_lossy(&wrong_axis.stderr).contains("ожидается midpoint-ratio"));
    assert!(!temp.0.join("wrong-axis.adc").exists());
}

/// A measurement file outside the bench limits stops `midpoint-profile` and
/// `adc-capture --profile` alike, and the capture refuses before it opens the
/// port: the error is the field's, not the missing port's, and no recording
/// appears. The fields are parsed in order, so the phase in turns rather than
/// radians fails before the absent remaining fields.
#[test]
fn capture_refuses_profile_outside_bench_limits_before_opening_port() {
    let directory = std::env::temp_dir().join(format!("lvdt-capture-limits-{}", std::process::id()));
    fs::create_dir(&directory).unwrap();
    let temp = TempDirectory(directory);
    let bench = temp.0.join("bench.txt");
    fs::write(
        &bench,
        "format = lvdt-midpoint-v1\nsignal_channel = A\noutput_polarity = normal\n\
         normalization = reference_ratio\npositive_phase_rad = 6.2\n",
    )
    .unwrap();
    let reason = "поле positive_phase_rad: угол 6.2 рад вне [−π, π]";

    let profile = Command::new(env!("CARGO_BIN_EXE_lvdt"))
        .arg("midpoint-profile")
        .arg(&bench)
        .output()
        .unwrap();
    assert!(!profile.status.success());
    assert!(profile.stdout.is_empty());
    assert!(
        String::from_utf8_lossy(&profile.stderr).contains(reason),
        "{profile:?}"
    );

    let recording = temp.0.join("capture.adc");
    let capture = Command::new(env!("CARGO_BIN_EXE_lvdt"))
        .args(["adc-capture", "midpoint", "--profile"])
        .arg(&bench)
        .arg("--port")
        .arg(temp.0.join("no-such-port"))
        .args(["--blocks", "1"])
        .arg(&recording)
        .output()
        .unwrap();
    assert!(!capture.status.success());
    let stderr = String::from_utf8_lossy(&capture.stderr);
    assert!(
        stderr.contains(reason) && !stderr.contains("no-such-port"),
        "{stderr}"
    );
    assert!(!recording.exists());
}
