// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The tuner chips behind the RTL2832U: which one a dongle has ([probe_tuner]), and their drivers.

mod probe;
pub use probe::{probe_tuner, TunerKind};

// The R820T, R820T2 and R828D, driven over the crate's own USB access.
#[cfg(feature = "usb")]
pub mod r82xx;
// The drivers ported from librtlsdr (GPL-2.0-or-later, see each file): they need only a [TunerBus].
#[cfg(feature = "gpl-tuners")]
pub mod e4k;
#[cfg(feature = "gpl-tuners")]
pub mod fc0012;
#[cfg(feature = "gpl-tuners")]
pub mod fc0013;
#[cfg(feature = "gpl-tuners")]
pub mod fc2580;
// What puts them behind [Tuner].
#[cfg(all(feature = "gpl-tuners", feature = "usb"))]
mod ported;
#[cfg(all(test, feature = "gpl-tuners"))]
mod trace;
#[cfg(all(feature = "gpl-tuners", feature = "usb"))]
pub(crate) use ported::Ported;

#[cfg(feature = "usb")]
use crate::device::{Device, BLOCK_SYS, GPD, GPO, GPOE};
use crate::error::Result;
#[cfg(feature = "usb")]
use crate::TunerGain;

pub const R820T_TUNER_ID: &str = "r820t";
pub const R828D_TUNER_ID: &str = "r828d";
/// Ids of the tuners ported from librtlsdr ([TunerInfo::id]).
pub const E4000_TUNER_ID: &str = "e4000";
pub const FC0012_TUNER_ID: &str = "fc0012";
pub const FC0013_TUNER_ID: &str = "fc0013";
pub const FC2580_TUNER_ID: &str = "fc2580";

pub const R820T_TUNER_INFO: TunerInfo = TunerInfo {
    id: R820T_TUNER_ID,
    name: "Rafael Micro R820T",
    i2c_addr: 0x34,
    check_addr: 0x00,
    check_val: 0x69,
};

pub const R828D_TUNER_INFO: TunerInfo = TunerInfo {
    id: R828D_TUNER_ID,
    name: "Rafael Micro R828D",
    i2c_addr: 0x74,
    check_addr: 0x00,
    check_val: 0x69,
};

#[derive(Debug, Clone, Copy)]
pub struct TunerInfo {
    pub id: &'static str,
    pub name: &'static str,
    pub i2c_addr: u8,
    pub check_addr: u8,
    pub check_val: u8,
    // pub gains: Vec<i8>,
}

#[cfg(feature = "usb")]
pub trait Tuner: std::fmt::Debug {
    fn init(&mut self, handle: &Device) -> Result<()>;
    fn get_info(&self) -> Result<TunerInfo>;
    fn get_gains(&self) -> Result<Vec<i32>>;
    fn read_gain(&self, handle: &Device) -> Result<i32>;
    fn set_gain(&mut self, handle: &Device, gain: TunerGain) -> Result<()>;
    fn set_freq(&mut self, handle: &Device, freq: u32) -> Result<()>;
    fn set_bandwidth(&mut self, handle: &Device, bw: u32, rate: u32) -> Result<()>;
    fn get_if_freq(&self) -> Result<u32>;
    fn get_xtal_freq(&self) -> Result<u32>;
    fn set_xtal_freq(&mut self, freq: u32) -> Result<()>;
    fn exit(&mut self, handle: &Device) -> Result<()>;
}

/// A tuner driver ported from librtlsdr, at the level of librtlsdr's tuner interface
/// (`rtlsdr_tuner_iface_t`, `rtlsdr_get_tuner_gains`); `Ported` puts it behind [Tuner].
#[cfg(feature = "gpl-tuners")]
pub trait TunerOps: std::fmt::Debug + Send {
    fn info(&self) -> TunerInfo;
    /// The gain steps, in tenths of a dB.
    fn gains(&self) -> &'static [i32];
    /// The tuner's clock in Hz, corrected by the PPM correction.
    fn xtal(&self) -> u32;
    fn set_xtal(&mut self, xtal: u32);
    fn init(&mut self, bus: &dyn TunerBus) -> Result<()>;
    fn exit(&mut self, bus: &dyn TunerBus) -> Result<()>;
    fn set_freq(&mut self, bus: &dyn TunerBus, freq: u32) -> Result<()>;
    fn set_bw(&mut self, bus: &dyn TunerBus, bw: u32) -> Result<()>;
    /// Set a gain in tenths of a dB, as librtlsdr's `set_gain` (the E4000 takes only its steps).
    fn set_gain(&mut self, bus: &dyn TunerBus, gain: i32) -> Result<()>;
    fn set_gain_mode(&mut self, bus: &dyn TunerBus, manual: bool) -> Result<()>;
    /// Whether the tuner sets its gain itself when the mode is not manual. Where it does not, that mode
    /// changes nothing: the gain stays what `init` or the last `set_gain` made it.
    fn has_auto_gain(&self) -> bool {
        true
    }
}

/// What a tuner driver needs of the RTL2832U: its I2C bus (through the repeater, which the caller
/// turns on) and its GPIO pins. `Device` is the real one; the tests use a model of the tuner.
pub trait TunerBus {
    /// Write `data` to the I2C device at `addr` (8-bit address); the number of bytes written.
    fn write(&self, addr: u8, data: &[u8]) -> Result<usize>;
    /// Read `buf.len()` bytes from the I2C device at `addr`; the number of bytes read.
    fn read(&self, addr: u8, buf: &mut [u8]) -> Result<usize>;
    /// Drive GPIO pin `gpio` high or low (`rtlsdr_set_gpio_bit`).
    fn set_gpio_bit(&self, gpio: u8, on: bool) -> Result<()>;
    /// Make GPIO pin `gpio` an output (`rtlsdr_set_gpio_output`).
    fn set_gpio_output(&self, gpio: u8) -> Result<()>;
}

#[cfg(feature = "usb")]
impl TunerBus for Device {
    fn write(&self, addr: u8, data: &[u8]) -> Result<usize> {
        self.i2c_write(addr.into(), data)
    }

    fn read(&self, addr: u8, buf: &mut [u8]) -> Result<usize> {
        let len = buf.len() as u8;
        self.i2c_read(addr.into(), buf, len)
    }

    fn set_gpio_bit(&self, gpio: u8, on: bool) -> Result<()> {
        let bit = 1u16 << gpio;
        let r = self.read_reg(BLOCK_SYS, GPO, 1)?;
        self.write_reg(BLOCK_SYS, GPO, if on { r | bit } else { r & !bit }, 1)?;
        Ok(())
    }

    fn set_gpio_output(&self, gpio: u8) -> Result<()> {
        let bit = 1u16 << gpio;
        let r = self.read_reg(BLOCK_SYS, GPD, 1)?;
        self.write_reg(BLOCK_SYS, GPD, r & !bit, 1)?;
        let r = self.read_reg(BLOCK_SYS, GPOE, 1)?;
        self.write_reg(BLOCK_SYS, GPOE, r | bit, 1)?;
        Ok(())
    }
}

/// Read one register of the I2C device at `addr` (`rtlsdr_i2c_read_reg`); None when the device
/// does not answer.
pub(crate) fn i2c_read_reg(bus: &dyn TunerBus, addr: u8, reg: u8) -> Option<u8> {
    let mut data = [0u8];
    bus.write(addr, &[reg]).ok()?;
    bus.read(addr, &mut data).ok()?;
    Some(data[0])
}

#[cfg(feature = "usb")]
#[derive(Debug)]
pub struct NoTuner {}
#[cfg(feature = "usb")]
impl Tuner for NoTuner {
    fn init(&mut self, _handle: &Device) -> Result<()> {
        Ok(())
    }
    fn get_info(&self) -> Result<TunerInfo> {
        Ok(TunerInfo {
            id: "",
            name: "",
            i2c_addr: 0,
            check_addr: 0,
            check_val: 0,
        })
    }
    fn get_gains(&self) -> Result<Vec<i32>> {
        Ok(vec![])
    }
    fn read_gain(&self, _handle: &Device) -> Result<i32> {
        Ok(0)
    }
    fn set_gain(&mut self, _handle: &Device, _gain: TunerGain) -> Result<()> {
        Ok(())
    }
    fn set_freq(&mut self, _handle: &Device, _freq: u32) -> Result<()> {
        Ok(())
    }
    fn set_bandwidth(&mut self, _handle: &Device, _bw: u32, _rate: u32) -> Result<()> {
        Ok(())
    }
    fn get_xtal_freq(&self) -> Result<u32> {
        Ok(0)
    }
    fn set_xtal_freq(&mut self, _freq: u32) -> Result<()> {
        Ok(())
    }
    fn get_if_freq(&self) -> Result<u32> {
        Ok(0)
    }
    fn exit(&mut self, _handle: &Device) -> Result<()> {
        Ok(())
    }
}
