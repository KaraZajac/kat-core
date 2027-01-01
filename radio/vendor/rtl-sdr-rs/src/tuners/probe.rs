// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! Which tuner a dongle has.

#[cfg(feature = "gpl-tuners")]
use super::{e4k, fc0012, fc0013, fc2580};
use super::{i2c_read_reg, TunerBus, TunerInfo, R820T_TUNER_INFO, R828D_TUNER_INFO};
use log::info;

/// The tuners there is a driver for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TunerKind {
    R820T,
    R828D,
    #[cfg(feature = "gpl-tuners")]
    E4000,
    #[cfg(feature = "gpl-tuners")]
    Fc0012,
    #[cfg(feature = "gpl-tuners")]
    Fc0013,
    #[cfg(feature = "gpl-tuners")]
    Fc2580,
}

impl TunerKind {
    /// The Rafael Micro tuners hand the demodulator an intermediate frequency; the others are
    /// zero-IF tuners.
    pub fn is_r82xx(self) -> bool {
        matches!(self, TunerKind::R820T | TunerKind::R828D)
    }
}

/// Find the tuner on the dongle's I2C bus (the I2C repeater on). The R820T and R828D are tried
/// first, as upstream does. Then the tuners ported from librtlsdr, in librtlsdr's order: the
/// E4000 and the FC0013; then GPIO 4 is pulsed, which resets the tuner on the dongles that need
/// it, and the FC2580 (its id compared on 7 bits) and the FC0012 are tried; the FC0012's band
/// filter pin, GPIO 6, becomes an output.
pub fn probe_tuner(bus: &dyn TunerBus) -> Option<TunerKind> {
    let found = |tuner: &TunerInfo, mask: u8| {
        info!(
            "Probing for the {} at I2C address {:#04x}, register {:#04x}",
            tuner.name, tuner.i2c_addr, tuner.check_addr
        );
        match i2c_read_reg(bus, tuner.i2c_addr, tuner.check_addr) {
            Some(val) if val & mask == tuner.check_val => true,
            Some(val) => {
                info!("Another chip answers there: {:#04x}, not {:#04x}", val, tuner.check_val);
                false
            }
            None => {
                info!("No answer at I2C address {:#02x}", tuner.i2c_addr);
                false
            }
        }
    };
    if found(&R820T_TUNER_INFO, 0xff) {
        return Some(TunerKind::R820T);
    }
    if found(&R828D_TUNER_INFO, 0xff) {
        return Some(TunerKind::R828D);
    }
    #[cfg(feature = "gpl-tuners")]
    {
        if found(&e4k::E4000_TUNER_INFO, 0xff) {
            return Some(TunerKind::E4000);
        }
        if found(&fc0013::FC0013_TUNER_INFO, 0xff) {
            return Some(TunerKind::Fc0013);
        }
        // reset tuner before probing (librtlsdr does not look at the results)
        let _ = bus.set_gpio_output(4);
        let _ = bus.set_gpio_bit(4, true);
        let _ = bus.set_gpio_bit(4, false);
        if found(&fc2580::FC2580_TUNER_INFO, 0x7f) {
            return Some(TunerKind::Fc2580);
        }
        if found(&fc0012::FC0012_TUNER_INFO, 0xff) {
            let _ = bus.set_gpio_output(fc0012::BAND_FILTER_GPIO);
            return Some(TunerKind::Fc0012);
        }
    }
    None
}
