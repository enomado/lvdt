use display_interface::DisplayError;
use embedded_hal::i2c::I2c;
use ssd1306::mode::BufferedGraphicsMode;
use ssd1306::prelude::{
    Brightness,
    DisplayConfig as _,
    I2CInterface,
};
use ssd1306::rotation::DisplayRotation;
use ssd1306::size::DisplaySize128x32;
use ssd1306::{
    I2CDisplayInterface,
    Ssd1306,
};

use super::{
    ScreenMode,
    render,
};
use crate::firmware::{
    ReadoutFrame,
    ReadoutMode,
};
use crate::mechanical_scale::MechanicalScale;

pub struct Oled<Bus> {
    panel:       Ssd1306<I2CInterface<Bus>, DisplaySize128x32, BufferedGraphicsMode<DisplaySize128x32>>,
    initialized: bool,
}

impl<Bus: I2c> Oled<Bus> {
    pub fn new(bus: Bus) -> Self {
        Self {
            panel:       Ssd1306::new(
                I2CDisplayInterface::new(bus),
                DisplaySize128x32,
                DisplayRotation::Rotate0,
            )
            .into_buffered_graphics_mode(),
            initialized: false,
        }
    }

    pub fn refresh(
        &mut self,
        frame: Option<&ReadoutFrame>,
        selected: ReadoutMode,
        mode: ScreenMode,
        mechanical: Option<&MechanicalScale>,
    ) -> Result<(), DisplayError> {
        let result = self.write_frame(frame, selected, mode, mechanical);
        // A failed transfer can leave both the controller and its RAM in an
        // unknown state. After any error, start the next attempt with init.
        self.initialized = result.is_ok();
        result
    }

    fn write_frame(
        &mut self,
        frame: Option<&ReadoutFrame>,
        selected: ReadoutMode,
        mode: ScreenMode,
        mechanical: Option<&MechanicalScale>,
    ) -> Result<(), DisplayError> {
        if !self.initialized {
            self.panel.init()?;
            self.panel.set_brightness(Brightness::DIM)?;
        }

        // Clear the entire buffer so even a partially sent frame is replaced.
        self.panel.clear_buffer();
        render(&mut self.panel, frame, selected, mode, mechanical)?;
        self.panel.flush()
    }
}

#[cfg(target_arch = "arm")]
pub mod arm;

#[cfg(test)]
mod tests;
