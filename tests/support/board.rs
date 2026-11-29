//! Board model shared by host tests: the PGA pair that the firmware's AGC
//! drives and the DMA periods acquired through it.

// Each test crate that includes this module uses a different part of it.
#![allow(dead_code)]

use std::f64::consts::TAU;

use lvdt::agc::GainControl;
use lvdt::iq::pack_dual_adc;
use lvdt::lut::{
    ADC_MID_SCALE,
    LUT_LEN,
};
use lvdt::pga::PgaGain;
use lvdt::sampling::AdcSampleBuffer;

/// PGA of OPAMP1/OPAMP2: the gains the AGC writes apply from the next period.
pub struct BoardPga(pub PgaGain, pub PgaGain);

impl GainControl for BoardPga {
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

/// One DMA period of in-phase sines on inputs A and B, of peak
/// `amplitude · scales[k]` ADC counts at unit gain. Samples before `switch`
/// are amplified by `before`, the rest by `after`: the period in flight
/// while the DMA handler writes the new PGA pair. Words are rounded to the
/// nearest code and clamped to the 12-bit range, so a hot input clips.
pub fn period(
    amplitude: f64,
    scales: [f64; 2],
    before: (PgaGain, PgaGain),
    after: (PgaGain, PgaGain),
    switch: usize,
) -> AdcSampleBuffer {
    core::array::from_fn(|k| {
        let (a, b) = if k < switch { before } else { after };
        let sine = (TAU * k as f64 / LUT_LEN as f64).sin();
        let adc = |gain: PgaGain, scale: f64| {
            let value = f64::from(ADC_MID_SCALE) + sine * amplitude * scale * f64::from(gain.as_num());
            value.round().clamp(0., 4095.) as u16
        };
        pack_dual_adc(adc(a, scales[0]), adc(b, scales[1]))
    })
}
