#![cfg_attr(target_arch = "arm", no_std)]
#![cfg_attr(target_arch = "arm", no_main)]

#[cfg(target_arch = "arm")]
use {
    defmt_rtt as _,
    panic_probe as _,
};

#[cfg(target_arch = "arm")]
rtic_monotonics::systick_monotonic!(Mono, 1_000);

#[cfg(target_arch = "arm")]
#[rtic::app(
    device = stm32g4xx_hal::pac,
    peripherals = true,
    dispatchers = [SAI, COMP1_2_3]
)]
mod app {
    use embedded_hal::digital::InputPin as _;
    use lvdt::button::{
        ButtonAction,
        ButtonFsm,
    };
    use lvdt::display::oled::arm::BoardOled;
    use lvdt::display::{
        ScreenMode,
        oled,
    };
    use lvdt::excitation::{
        self,
        Excitation,
    };
    use lvdt::firmware::{
        Firmware,
        ReadoutFrame,
        ReadoutMode,
        SMOOTHING_BLOCKS,
    };
    use lvdt::measurement::{
        DiagnosticEvidence,
        ExcitationEvidence,
        SensorIntegrity,
    };
    use lvdt::mechanical_scale::MechanicalScale;
    use lvdt::pga::{
        self,
        Pga,
    };
    use lvdt::sampling::{
        self,
        AdcSampleBuffer,
        DmaEvent,
        DmaLoss,
        Sampling,
    };
    use lvdt::usb_cdc::arm::{
        BusStorage,
        Port,
    };
    use lvdt::usb_cdc::stream::{
        self,
        AdcQueue,
        Capture,
        SampleQueue,
        StreamLink,
        Writer,
    };
    use lvdt::{
        clocks,
        readout_config,
    };
    use rtic_monotonics::systick::prelude::*;
    use stm32g4xx_hal::gpio::gpioa::PA15;
    use stm32g4xx_hal::gpio::gpioc::PC13;
    use stm32g4xx_hal::gpio::{
        Debugger,
        Input,
    };
    use stm32g4xx_hal::pac::{
        ADC1,
        ADC2,
        ADC12_COMMON,
        DAC1,
        DMA1,
        GPIOB,
        GPIOC,
        I2C1,
        Interrupt,
        OPAMP,
        TIM6,
    };
    use stm32g4xx_hal::prelude::*;
    use stm32g4xx_hal::rcc::Rcc;

    use crate::Mono;

    const OLED_POWER_SETTLE_MS: u32 = 100;
    const OLED_FRAME_INTERVAL_MS: u32 = 50;
    const OLED_RETRY_INTERVAL_MS: u32 = 250;

    /// Шаг опроса USER‑кнопки. 8 мс — половина DEBOUNCE_MS=15, ловим
    /// фронты надёжно. Опрос прерывает блокирующую передачу кадра OLED.
    const BUTTON_POLL_MS: u32 = 8;
    static USB_LINK: StreamLink = StreamLink::new();

    /// Кнопка USER (K1) на WeAct STM32G47xCxTx Core Board V1.0 — PC13.
    /// Активная **HIGH** (нестандартно для blackpill‑клонов!): по схеме
    /// `PC13 — R4(330Ω) — K1 — 3.3V`, нет внешнего pull‑down. С внутренней
    /// подтяжкой `into_pull_up_input()` пин всегда HIGH и кнопка не
    /// реагирует — нужно `into_pull_down_input()` + `is_high()`.
    /// Если у тебя другой WeAct/плата с active‑low кнопкой, переключи на
    /// `into_pull_up_input()` и `is_low()` ниже в `button_poll`.
    type ButtonPin = PC13<Input>;

    struct UiPeripherals {
        display:    BoardOled,
        button_pin: ButtonPin,
    }

    struct SignalChain {
        excitation: Excitation,
        sampling:   Sampling,
        dma1:       DMA1,
        pga:        Pga,
    }

    #[shared]
    struct Shared {
        latest:       Option<ReadoutFrame>,
        readout_mode: ReadoutMode,
        screen_mode:  ScreenMode,
        usb:          Port,
    }

    #[local]
    struct Local {
        _excitation: Excitation,
        _sampling:   Sampling,
        _dma1:       DMA1,
        display:     BoardOled,
        mechanical:  Option<MechanicalScale>,
        firmware:    Firmware,
        pga:         Pga,
        button_pin:  ButtonPin,
        button_fsm:  ButtonFsm,
        usb_capture: Capture<'static>,
        usb_tx:      Writer<'static>,
    }

    #[init(local = [
        usb_bus: BusStorage = None,
        adc_queue: AdcQueue = AdcQueue::new(),
        sample_queue: SampleQueue = SampleQueue::new(),
    ])]
    fn init(cx: init::Context) -> (Shared, Local) {
        let mut rcc = clocks::configure(cx.device.RCC, cx.device.PWR);
        defmt::info!("lvdt conditioner hello");
        defmt::info!("clocks: {:?}", rcc.clocks);

        Mono::start(cx.core.SYST, clocks::CLOCK_PLAN.sysclk_hz);

        let gpioa = cx.device.GPIOA.split(&mut rcc);
        let ui = configure_ui(
            gpioa.pa15,
            cx.device.GPIOB,
            cx.device.GPIOC,
            cx.device.I2C1,
            &mut rcc,
        );
        let usb = lvdt::usb_cdc::arm::configure(
            cx.local.usb_bus,
            cx.device.USB,
            cx.device.CRS,
            gpioa.pa11.into_alternate(),
            gpioa.pa12.into_alternate(),
            &mut rcc,
        );
        let midpoint = readout_config::midpoint_profile();
        let mechanical = readout_config::mechanical_calibration();
        assert!(
            mechanical.is_none_or(|scale| scale.applies_to(midpoint.map(|profile| profile.normalization()))),
            "mechanical calibration axis has no readout on this board"
        );
        let (usb_capture, usb_tx) =
            stream::split(&USB_LINK, cx.local.adc_queue, cx.local.sample_queue, mechanical);
        let signal = configure_signal_chain(
            cx.device.DMA1,
            cx.device.DAC1,
            cx.device.TIM6,
            cx.device.OPAMP,
            cx.device.ADC1,
            cx.device.ADC2,
            cx.device.ADC12_COMMON,
            &mut rcc,
        );

        let initial_gains = (signal.pga.gain_a(), signal.pga.gain_b());
        defmt::info!(
            "stage 6 + AGC: OPAMP1/2 PGA on PA3/PB14 → ADC1_IN13/ADC2_IN16, init gain x{=u8}/x{=u8}",
            initial_gains.0.as_num(),
            initial_gains.1.as_num(),
        );

        refresh_display::spawn().ok();
        button_poll::spawn().ok();

        (
            Shared {
                latest: None,
                readout_mode: ReadoutMode::Separate,
                screen_mode: ScreenMode::default(),
                usb,
            },
            Local {
                _excitation: signal.excitation,
                _sampling: signal.sampling,
                _dma1: signal.dma1,
                display: ui.display,
                mechanical,
                firmware: Firmware::new(SMOOTHING_BLOCKS, midpoint),
                pga: signal.pga,
                button_pin: ui.button_pin,
                button_fsm: ButtonFsm::new(),
                usb_capture,
                usb_tx,
            },
        )
    }

    fn configure_ui(
        pa15: PA15<Debugger>,
        gpiob: GPIOB,
        gpioc: GPIOC,
        i2c1: I2C1,
        rcc: &mut Rcc,
    ) -> UiPeripherals {
        let gpiob = gpiob.split(rcc);
        let gpioc = gpioc.split(rcc);

        let sda = gpiob.pb9.into_alternate_open_drain();
        let scl = pa15.into_alternate_open_drain();
        let display = oled::arm::configure(i2c1, sda, scl, rcc, Mono::now);

        // USER button K1 = PC13, active HIGH (см. WeAct G474 V1.0 schematic):
        // K1 замыкает PC13 через R4=330Ω на 3.3V, внешнего pull-down нет.
        // Включаем внутренний pull-down, чтобы idle читался как LOW.
        let button_pin = gpioc.pc13.into_pull_down_input();

        UiPeripherals { display, button_pin }
    }

    fn configure_signal_chain(
        mut dma1: DMA1,
        dac1: DAC1,
        tim6: TIM6,
        opamp: OPAMP,
        adc1: ADC1,
        adc2: ADC2,
        adc12_common: ADC12_COMMON,
        rcc: &mut Rcc,
    ) -> SignalChain {
        let excitation = excitation::configure(dac1, tim6, &mut dma1, rcc);
        // PGA поднимаем ДО ADC: SQR1 у sampling указывает на IN13/IN16
        // (внутренние выходы OPAMP'ов), к моменту первого ADC trigger они уже
        // должны выдавать осмысленный сигнал, иначе в первом блоке будут нули.
        let pga = pga::configure(opamp, rcc);
        let sampling = sampling::configure(adc1, adc2, adc12_common, &mut dma1, rcc);

        SignalChain {
            excitation,
            sampling,
            dma1,
            pga,
        }
    }

    #[idle]
    fn idle(_cx: idle::Context) -> ! {
        loop {
            cortex_m::asm::wfi();
        }
    }

    #[task(binds = DMA1_CH2, priority = 5,
           local = [firmware, pga, usb_capture, adc_block: AdcSampleBuffer = [0; lvdt::lut::LUT_LEN]],
           shared = [latest, readout_mode])]
    fn adc_dma(mut cx: adc_dma::Context) {
        let event = sampling::receive_dma(cx.local.adc_block);
        let selected = cx.shared.readout_mode.lock(|m| *m);
        // No independent continuity/excitation source is implemented here.
        // A configured midpoint readout may verify its measured monitor;
        // sensor continuity remains explicitly Unverified.
        let evidence = DiagnosticEvidence {
            excitation: ExcitationEvidence::Unverified,
            sensor:     SensorIntegrity::Unverified,
        };
        let acquired_gains = (cx.local.pga.gain_a(), cx.local.pga.gain_b());
        let outcome = cx
            .local
            .firmware
            .push_dma(event, cx.local.pga, selected, evidence);
        let mut wake_writer = cx.local.usb_capture.record_dma(event, acquired_gains);
        match outcome {
            DmaEvent::Idle => {}
            DmaEvent::Lost(reason) => {
                cx.shared.latest.lock(|l| *l = None);
                match reason {
                    DmaLoss::Overrun => defmt::error!("ADC DMA lost a block; window discarded"),
                    // RM0440 §12.4.7: TE clears EN in hardware. Restarting
                    // requires stopping DMA requests at the source and
                    // reconfiguring the ADC/DMA pair. Report a stopped
                    // acquisition and leave recovery to a device reset.
                    DmaLoss::TransferError => {
                        defmt::error!("ADC DMA transfer error; acquisition stopped, reset required")
                    }
                }
            }
            DmaEvent::Ready(frame) => {
                let next_gains = (cx.local.pga.gain_a(), cx.local.pga.gain_b());
                if acquired_gains != next_gains {
                    cx.local.usb_capture.gain_changed();
                }
                // The writer converts the frame to µm at priority 3.
                wake_writer |= cx.local.usb_capture.record_frame(&frame);
                cx.shared.latest.lock(|l| *l = Some(frame));
                if frame.window.sample.sequence & 0x3ff < SMOOTHING_BLOCKS {
                    defmt::info!(
                        "window={=u32} midpoint={=bool} acquired gain A=x{=u8} B=x{=u8}, next A=x{=u8} B=x{=u8}, readout_ok={=bool} verified={=bool}",
                        frame.window.sample.sequence,
                        selected == ReadoutMode::Midpoint,
                        frame.window.gain_a.as_num(),
                        frame.window.gain_b.as_num(),
                        cx.local.pga.gain_a().as_num(),
                        cx.local.pga.gain_b().as_num(),
                        frame.reading.is_ok(),
                        frame.reading.is_ok_and(|r| r.is_verified()),
                    );
                }
            }
        }
        if wake_writer {
            rtic::pend(Interrupt::COMP7);
        }
    }

    #[task(binds = USB_LP, priority = 3, shared = [usb])]
    fn usb_lp(mut cx: usb_lp::Context) {
        USB_LINK.set_open(cx.shared.usb.lock(Port::poll));
        rtic::pend(Interrupt::COMP7);
    }

    // COMP7 is a software-pended IRQ here. A pend during this task causes
    // another invocation, so a DMA enqueue cannot race with going idle.
    // Same priority as USB_LP and below DMA. No formatting inside a USB lock.
    #[task(binds = COMP7, priority = 3, local = [usb_tx], shared = [usb])]
    fn usb_writer(mut cx: usb_writer::Context) {
        let in_packet = cx.shared.usb.lock(|port| port.in_packet());
        cx.local
            .usb_tx
            .advance(in_packet, |packet| cx.shared.usb.lock(|port| port.send(packet)));
    }

    #[task(priority = 1, local = [display, mechanical], shared = [latest, readout_mode, screen_mode])]
    async fn refresh_display(mut cx: refresh_display::Context) {
        // Give the SSD1306 time to power up while acquisition and UI run.
        Mono::delay(OLED_POWER_SETTLE_MS.millis()).await;
        loop {
            let (snapshot, selected, mode) = (
                &mut cx.shared.latest,
                &mut cx.shared.readout_mode,
                &mut cx.shared.screen_mode,
            )
                .lock(|l, g, m| (*l, *g, *m));
            // Release the shared resources before rendering or touching I²C.
            // The position screen converts the snapshot to µm here, at the
            // lowest priority.
            let delay_ms = if cx
                .local
                .display
                .refresh(snapshot.as_ref(), selected, mode, cx.local.mechanical.as_ref())
                .is_ok()
            {
                OLED_FRAME_INTERVAL_MS
            } else {
                OLED_RETRY_INTERVAL_MS
            };
            Mono::delay(delay_ms.millis()).await;
        }
    }

    /// Опрашивает USER‑кнопку, прогоняет её через `ButtonFsm` и на каждом
    /// распознанном паттерне переключает `screen_mode`. Логика паттернов:
    ///
    /// | паттерн | режим          |
    /// |---------|----------------|
    /// | S       | Status (default) |
    /// | SS      | Phase           |
    /// | L       | Position        |
    /// | LSS     | Raw debug       |
    /// | LL      | Separate ↔ Midpoint (обработка, без коммутации проводов) |
    ///
    /// Любой нераспознанный набор кликов (SSS, LS, ...) тихо отбрасывается
    /// `ButtonFsm::decode` после `INTERCLICK_GAP_MS` без нового нажатия.
    #[task(priority = 2, local = [button_pin, button_fsm], shared = [screen_mode, readout_mode, latest])]
    async fn button_poll(mut cx: button_poll::Context) {
        loop {
            let now_ms = Mono::now().duration_since_epoch().as_millis();
            // Active HIGH (см. doc на ButtonPin): K1 даёт PC13 = 3.3V,
            // pull-down держит idle LOW. `is_high` берёт &mut self в
            // embedded-hal 1.0 — `local` уже даёт &mut.
            let pressed = cx.local.button_pin.is_high().unwrap_or(false);
            if let Some(action) = cx.local.button_fsm.step(now_ms, pressed) {
                if action == ButtonAction::DoubleLong {
                    let selected = (
                        &mut cx.shared.readout_mode,
                        &mut cx.shared.screen_mode,
                        &mut cx.shared.latest,
                    )
                        .lock(|m, screen, latest| {
                            *m = m.toggled();
                            *screen = ScreenMode::Position;
                            *latest = None;
                            *m
                        });
                    defmt::info!(
                        "button LL: midpoint={=bool}; external wiring unchanged",
                        selected == ReadoutMode::Midpoint
                    );
                } else {
                    let new_mode = mode_for_action(action);
                    cx.shared.screen_mode.lock(|m| *m = new_mode);
                    defmt::info!(
                        "button: {=str} → screen={=str}",
                        action_str(action),
                        screen_str(new_mode)
                    );
                }
            }
            Mono::delay(BUTTON_POLL_MS.millis()).await;
        }
    }

    fn mode_for_action(a: ButtonAction) -> ScreenMode {
        match a {
            ButtonAction::Short => ScreenMode::Status,
            ButtonAction::DoubleShort => ScreenMode::Phase,
            ButtonAction::Long => ScreenMode::Position,
            ButtonAction::LongShortShort => ScreenMode::Raw,
            ButtonAction::DoubleLong => unreachable!("handled as readout selection"),
        }
    }

    fn action_str(a: ButtonAction) -> &'static str {
        match a {
            ButtonAction::Short => "S",
            ButtonAction::Long => "L",
            ButtonAction::DoubleShort => "SS",
            ButtonAction::LongShortShort => "LSS",
            ButtonAction::DoubleLong => "LL",
        }
    }

    fn screen_str(m: ScreenMode) -> &'static str {
        match m {
            ScreenMode::Status => "status",
            ScreenMode::Phase => "phase",
            ScreenMode::Position => "position",
            ScreenMode::Raw => "raw",
        }
    }
}

#[cfg(not(target_arch = "arm"))]
mod adc_capture;
#[cfg(not(target_arch = "arm"))]
mod adc_replay;
#[cfg(not(target_arch = "arm"))]
mod bench_profile;
#[cfg(not(target_arch = "arm"))]
mod mechanical;
#[cfg(not(target_arch = "arm"))]
mod mechanical_points;

#[cfg(not(target_arch = "arm"))]
fn main() -> std::process::ExitCode {
    use std::io::{
        self,
        Write,
    };
    use std::process::ExitCode;

    let args: Vec<_> = std::env::args_os().skip(1).collect();
    let mut out = io::stdout().lock();
    let result = match args.as_slice() {
        [command, rest @ ..] if command == "adc-replay" => adc_replay::run(rest, &mut out),
        [command, rest @ ..] if command == "adc-capture" => adc_capture::run(rest, &mut out),
        [command, rest @ ..] if command == "midpoint-profile" => bench_profile::run(rest, &mut out),
        [command, rest @ ..] if command == "mechanical-calibration" => mechanical::run(rest, &mut out),
        [command, rest @ ..] if command == "mechanical-points" => mechanical_points::run(rest, &mut out),
        _ if args.is_empty() || args == ["--help"] => {
            writeln!(
                out,
                "{}\n\n{}\n\n{}\n\n{}\n\n{}",
                adc_replay::USAGE,
                adc_capture::USAGE,
                bench_profile::USAGE,
                mechanical::USAGE,
                mechanical_points::USAGE
            )
            .map_err(Into::into)
        }
        _ => Err("неизвестная команда, см. lvdt --help".into()),
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            let command = args.first().and_then(|arg| arg.to_str()).unwrap_or("lvdt");
            eprintln!("{command}: {error}");
            ExitCode::FAILURE
        }
    }
}
