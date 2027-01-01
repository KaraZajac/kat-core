// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! # rtlsdr Library
//! Library for interfacing with an RTL-SDR device.
//!
//! With the feature `usb` (on by default) it opens and drives a dongle over libusb. Without it only
//! [tuners] is left: which tuner a dongle has, and the tuner drivers ported from librtlsdr, for a
//! program that reaches the dongle in a way of its own (KAT Mobile, over Android's USB host API).

pub mod error;
pub mod tuners;

#[cfg(feature = "usb")]
mod device;
#[cfg(feature = "usb")]
mod rtlsdr;
#[cfg(feature = "usb")]
mod usb;
#[cfg(feature = "usb")]
pub use usb::*;
