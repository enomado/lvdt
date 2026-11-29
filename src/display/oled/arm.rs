use embedded_hal::i2c::{
    ErrorKind,
    ErrorType,
    I2c,
    NoAcknowledgeSource,
    Operation,
};
use rtic_monotonics::systick::prelude::fugit::MonotonicTimerInstantU32;
use stm32g4xx_hal::gpio::gpioa::PA15;
use stm32g4xx_hal::gpio::gpiob::PB9;
use stm32g4xx_hal::gpio::{
    Alternate,
    OpenDrain,
};
use stm32g4xx_hal::i2c::{
    I2c as HalI2c,
    I2cExt as _,
};
use stm32g4xx_hal::pac::I2C1;
use stm32g4xx_hal::pac::i2c1::{
    RegisterBlock,
    isr,
};
use stm32g4xx_hal::rcc::Rcc;
use stm32g4xx_hal::time::RateExtU32 as _;

use super::Oled;

// PA15 keeps SCL away from PB8, which is sampled as BOOT0 at reset.
pub type Sda = PB9<Alternate<4, OpenDrain>>;
pub type Scl = PA15<Alternate<4, OpenDrain>>;
pub type BoardOled = Oled<OledBus>;

type Instant = MonotonicTimerInstantU32<1_000>;
// One budget for bus acquisition, all bytes and the automatic STOP.
const WRITE_TIMEOUT_MS: u32 = 25;
const NACK: ErrorKind = ErrorKind::NoAcknowledge(NoAcknowledgeSource::Unknown);

pub struct OledBus {
    _hal: HalI2c<I2C1, Sda, Scl>,
    now:  fn() -> Instant,
}

pub fn configure(i2c1: I2C1, sda: Sda, scl: Scl, rcc: &mut Rcc, now: fn() -> Instant) -> BoardOled {
    Oled::new(OledBus {
        _hal: i2c1.i2c((sda, scl), 400_u32.kHz(), rcc),
        now,
    })
}

impl OledBus {
    fn wait(
        &self,
        i2c: &RegisterBlock,
        started: Instant,
        ready: impl Fn(isr::R) -> bool,
    ) -> Result<(), ErrorKind> {
        loop {
            let status = i2c.isr().read();
            if status.berr().bit_is_set() {
                return Err(ErrorKind::Bus);
            }
            if status.arlo().bit_is_set() {
                return Err(ErrorKind::ArbitrationLoss);
            }
            if status.nackf().bit_is_set() {
                // AUTOEND sends STOP after NACK. Let it finish within the same budget.
                if status.stopf().is_stop() {
                    i2c.icr().write(|w| w.stopcf().clear().nackcf().clear());
                    if status.txe().is_not_empty() {
                        i2c.isr().write(|w| w.txe().flush());
                    }
                    return Err(NACK);
                }
            } else if ready(status) {
                return Ok(());
            }

            // SysTick keeps counting while the low-priority display task polls.
            if (self.now)().as_ticks().wrapping_sub(started.as_ticks()) >= WRITE_TIMEOUT_MS {
                return Err(ErrorKind::Other);
            }
        }
    }

    fn write_transaction(
        &self,
        i2c: &RegisterBlock,
        address: u8,
        bytes: &[u8],
        len: u8,
    ) -> Result<(), ErrorKind> {
        let started = (self.now)();
        self.wait(i2c, started, |status| status.busy().bit_is_clear())?;
        i2c.cr2().write(|w| {
            w.sadd()
                .set(u16::from(address) << 1)
                .nbytes()
                .set(len)
                .autoend()
                .automatic()
                .start()
                .start()
        });
        for &byte in bytes {
            self.wait(i2c, started, |status| status.txis().bit_is_set())?;
            i2c.txdr().write(|w| w.txdata().set(byte));
        }
        self.wait(i2c, started, |status| status.stopf().is_stop())?;
        i2c.icr().write(|w| w.stopcf().clear());
        Ok(())
    }
}

impl ErrorType for OledBus {
    type Error = ErrorKind;
}

impl I2c for OledBus {
    fn transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), Self::Error> {
        // The SSD1306 interface uses one small write per transaction.
        let [Operation::Write(bytes)] = operations else {
            return Err(ErrorKind::Other);
        };
        let len = u8::try_from(bytes.len()).map_err(|_| ErrorKind::Other)?;
        if address > 0x7f {
            return Err(ErrorKind::Other);
        }

        // SAFETY: The private HAL instance owns I2C1 and both pins. It is
        // used only for setup, and these registers belong to the display task.
        let i2c = unsafe { &*I2C1::ptr() };
        let result = self.write_transaction(i2c, address, bytes, len);
        if result.is_err() && result != Err(NACK) {
            // RM0440 §39.4.6: clear PE, read it back, then re-enable.
            // This releases the I2C lines and resets the transfer state.
            i2c.cr1().modify(|_, w| w.pe().clear_bit());
            i2c.cr1().modify(|_, w| w.pe().set_bit());
        }
        result
    }
}
