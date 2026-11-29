//! ARM instruction-cost bench; no G474 peripherals are configured.
//! Renode's DWT stand-in counts instructions, a board's DWT counts cycles.
#![cfg_attr(target_arch = "arm", no_std)]
#![cfg_attr(target_arch = "arm", no_main)]

#[cfg(not(target_arch = "arm"))]
fn main() {
    eprintln!("Run scripts/renode/run_cost.py for the ARM cost bench");
}

#[cfg(target_arch = "arm")]
mod target {
    use core::hint::black_box;

    use cortex_m::peripheral::DWT;
    use cortex_m_rt::entry;
    use cortex_m_semihosting::{
        debug,
        hprintln,
    };
    use lvdt::agc::GainControl;
    use lvdt::display::{
        ScreenMode,
        format_frame,
        format_screen,
    };
    use lvdt::firmware::{
        Firmware,
        MidpointProfile,
        ReadoutMode,
    };
    use lvdt::iq::{
        demodulate_block,
        pack_dual_adc,
    };
    use lvdt::lut::{
        LUT_LEN,
        SINE_LUT_I16,
        TIM6_ARR,
    };
    use lvdt::measurement::{
        DiagnosticEvidence,
        ExcitationEvidence,
        InputCalibration,
        InputChannel,
        MeasuredWindow,
        MidpointInputs,
        MidpointNormalization,
        PeakVolts,
        PhaseCalibration,
        Polarity,
        Radians,
        RmsVolts,
        SensorIntegrity,
        SignalLimits,
        VoltsPerAdcCount,
    };
    use lvdt::mechanical_scale::PositionUnavailable;
    use lvdt::pga::PgaGain;
    use lvdt::sampling::{
        ReadyBlock,
        snapshot,
    };
    use lvdt::usb_cdc::stream::LINE_BYTES;
    use lvdt::usb_cdc::{
        BlockNumber,
        format_sample,
    };
    use stm32g4xx_hal as _;

    const EVIDENCE: DiagnosticEvidence = DiagnosticEvidence {
        excitation: ExcitationEvidence::Unverified,
        sensor:     SensorIntegrity::Unverified,
    };

    struct Pga(PgaGain, PgaGain);
    impl GainControl for Pga {
        fn gain_a(&self) -> PgaGain {
            self.0
        }
        fn gain_b(&self) -> PgaGain {
            self.1
        }
        fn set_gain_a(&mut self, gain: PgaGain) {
            self.0 = gain;
        }
        fn set_gain_b(&mut self, gain: PgaGain) {
            self.1 = gain;
        }
    }

    #[derive(Default)]
    struct Stat {
        n:   u32,
        sum: u64,
        max: u32,
    }
    impl Stat {
        fn add(&mut self, count: u32) {
            self.n += 1;
            self.sum += u64::from(count);
            self.max = self.max.max(count);
        }
        fn print(&self, name: &str) {
            assert!(self.n > 0);
            hprintln!(
                "{} n={} mean={} max={}",
                name,
                self.n,
                self.sum / u64::from(self.n),
                self.max
            );
        }
    }

    fn count<R>(f: impl FnOnce() -> R) -> (u32, R) {
        // Keep inputs and outputs observable across both counter reads, also with LTO.
        cortex_m::asm::dsb();
        let start = DWT::cycle_count();
        let result = black_box(f());
        cortex_m::asm::dsb();
        (DWT::cycle_count().wrapping_sub(start), result)
    }

    fn profile() -> MidpointProfile {
        // Synthetic cost fixture only; this is never installed as a board profile.
        let input = |channel| {
            InputCalibration::new(channel, VoltsPerAdcCount(3.3 / 4096.0), Polarity::Normal).unwrap()
        };
        let inputs = MidpointInputs::new(
            input(InputChannel::A),
            input(InputChannel::B),
            RmsVolts(0.01),
            SignalLimits::new(PeakVolts(0.01), RmsVolts(0.01)).unwrap(),
        )
        .unwrap();
        let mut profile = MidpointProfile::new(
            inputs,
            MidpointNormalization::ReferencePeakRatio,
            Polarity::Normal,
        );
        for a in PgaGain::ALL {
            for b in PgaGain::ALL {
                profile.set_phase(a, b, PhaseCalibration::new(Radians(0.3)).unwrap());
            }
        }
        profile
    }

    fn wave(a: i32, b: i32, dc: i32, square: bool) -> [u32; LUT_LEN] {
        let mut block = [0; LUT_LEN];
        for (k, pair) in block.iter_mut().enumerate() {
            let s = i32::from(SINE_LUT_I16[k]);
            let s = if square {
                if s >= 0 { 2047 } else { -2047 }
            } else {
                s
            };
            let raw = |amplitude: i32| (2048 + dc + s * amplitude / 2047).clamp(0, 4095) as u16;
            *pair = pack_dual_adc(raw(a), raw(b));
        }
        block
    }

    mod quintic {
        use lvdt::mechanical_scale;
        include!("../tests/data/mechanical_quintic.rs");
    }

    /// Conversion of Separate frames to µm with the quintic test scale, as
    /// the display and USB writer tasks run it outside the DMA handler.
    fn mechanical() {
        let scale = quintic::mechanical_calibration().unwrap();
        let mut position = Stat::default();
        let mut line = Stat::default();
        let mut screen = Stat::default();
        let (mut inside, mut beyond) = (0, 0);
        // (B−A)/(B+A) from −0.16 to +0.16; the table ends at ±0.1344.
        for step in -16..=16 {
            let ratio = step * 10;
            let block = wave(1000 - ratio, 1000 + ratio, 0, false);
            let frame = Firmware::new(1, None).measure_window(
                MeasuredWindow {
                    sample: demodulate_block(&block, 0),
                    gain_a: PgaGain::X2,
                    gain_b: PgaGain::X2,
                },
                EVIDENCE,
            );
            let (n, located) = count(|| black_box(&frame).position(black_box(&scale)));
            position.add(n);
            match located {
                Ok(_) => inside += 1,
                Err(PositionUnavailable::OutsideCalibration) => beyond += 1,
                Err(other) => panic!("ratio {}: {:?}", ratio, other),
            }
            let (n, _) = count(|| {
                let mut text = heapless::String::<LINE_BYTES>::new();
                let position = black_box(&frame).position(black_box(&scale));
                format_sample(
                    frame.window.sample,
                    BlockNumber(u32::MAX),
                    Some(position),
                    &mut text,
                )
                .unwrap();
                text
            });
            line.add(n);
            let (n, _) =
                count(|| format_screen(black_box(&frame), ScreenMode::Position, Some(black_box(&scale))));
            screen.add(n);
        }
        assert!(inside >= 20 && beyond >= 4);
        hprintln!("mechanical inside={} beyond={}", inside, beyond);
        position.print("position");
        line.print("usb line with position");
        screen.print("position screen");
    }

    #[entry]
    fn main() -> ! {
        let mut core = cortex_m::Peripherals::take().unwrap();
        core.DCB.enable_trace();
        core.DWT.enable_cycle_counter();
        let (overhead, ()) = count(|| ());
        hprintln!(
            "LVDT cost: overhead={} budget_cycles={}",
            overhead,
            LUT_LEN as u32 * (u32::from(TIM6_ARR) + 1)
        );
        let mut copy = Stat::default();
        for _ in 0..16 {
            // Actual volatile DMA copy, from zeroed RAM without an active DMA.
            let (n, _) = count(|| snapshot(black_box(ReadyBlock::First)));
            copy.add(n);
        }
        copy.print("snapshot");
        mechanical();
        for (name, a, b, dc, square) in [
            ("clean", 900, 1100, 0, false),
            ("null", 0, 1000, 0, false),
            ("weak", 20, 30, 0, false),
            ("clip", 4000, 3500, 0, false),
            ("dc", 200, 500, 300, false),
            ("harmonic", 900, 1100, 0, true),
        ] {
            let block = black_box(wave(a, b, dc, square));
            let mut iq = Stat::default();
            for sequence in 0..16 {
                let (n, _) = count(|| demodulate_block(black_box(&block), black_box(sequence)));
                iq.add(n);
            }
            hprintln!("wave={}", name);
            iq.print("iq");
            for (mode_name, mode, midpoint) in [
                ("separate", ReadoutMode::Separate, None),
                ("midpoint-setup", ReadoutMode::Midpoint, None),
                ("midpoint-profile", ReadoutMode::Midpoint, Some(profile())),
            ] {
                let mut firmware = Firmware::new(64, black_box(midpoint));
                firmware.select_mode(black_box(mode));
                let mut pga = Pga(PgaGain::X8, PgaGain::X8);
                let mut ordinary = Stat::default();
                let mut publish = Stat::default();
                let mut display = Stat::default();
                let mut good = 0;
                let mut changes = 0;
                for sequence in 0..260 {
                    let previous = (pga.0, pga.1);
                    let (n, frame) = count(|| {
                        let sample = demodulate_block(black_box(&block), black_box(sequence));
                        firmware.select_mode(black_box(mode));
                        firmware.push(sample, black_box(&mut pga), black_box(EVIDENCE))
                    });
                    if previous != (pga.0, pga.1) {
                        changes += 1;
                    }
                    match frame {
                        Some(frame) => {
                            publish.add(n);
                            if frame.reading.is_ok() {
                                good += 1;
                            }
                            for screen in [
                                ScreenMode::Status,
                                ScreenMode::Phase,
                                ScreenMode::Position,
                                ScreenMode::Raw,
                            ] {
                                let (n, _) = count(|| format_frame(black_box(&frame), black_box(screen)));
                                display.add(n);
                            }
                        }
                        None => ordinary.add(n),
                    }
                }
                // A missing publication must fail, rather than report a cheap path.
                assert!(publish.n >= 3 && ordinary.n >= 250);
                if name == "clean" && mode_name != "midpoint-setup" {
                    assert!(good >= 3);
                }
                if name == "clip" && mode_name != "midpoint-setup" {
                    assert!(changes > 0 && good == 0);
                }
                hprintln!("mode={} good={} gain_changes={}", mode_name, good, changes);
                ordinary.print("pipeline ordinary");
                publish.print("pipeline publish");
                display.print("format frame");
            }
        }
        hprintln!("LVDT COST PASS");
        debug::exit(debug::EXIT_SUCCESS);
        loop {
            cortex_m::asm::wfi();
        }
    }

    #[panic_handler]
    fn panic(info: &core::panic::PanicInfo) -> ! {
        hprintln!("LVDT COST FAIL: {}", info);
        debug::exit(debug::EXIT_FAILURE);
        loop {
            cortex_m::asm::wfi();
        }
    }
}
