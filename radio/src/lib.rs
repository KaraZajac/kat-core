//! KAT's radios as a library: every HackRF, RTL-SDR and Flipper Zero on USB, and what SoapySDR drives,
//! heard through [kat-core](https://github.com/KaraZajac/kat-core)'s receive pipeline.
//!
//! - [`devices::discover`]: the radios plugged in. Finding one does not open it.
//! - [`RadioDevice`]: one of them, opened for each receive run. What it hears comes as [`RadioEvent`]s
//!   over a channel; [`rx::Tap`] gives the raw samples, for a spectrum.
//! - [`hopper`], [`recorder`], [`iq_file`]: frequency hopping, recording the raw samples, and a recording
//!   played through the same pipeline.
//!
//! A program that uses SoapySDR radios is its own helper process: it calls [`soapy_helper_main`] when its
//! first argument is [`SOAPY_HELPER_FLAG`] (see the module `soapy`).
//!
//! Transmitting needs the feature `transmit`: without it a program holds no code that could.

// Helpers that a program without `transmit` does not use.
#![cfg_attr(not(feature = "transmit"), allow(dead_code))]

/// Which radios are plugged in, and what tells two of a kind apart.
pub mod devices;
mod flipper;
#[cfg(feature = "hackrf")]
mod hackrf;
pub mod hopper;
pub mod iq_file;
pub mod recorder;
mod rtlsdr;
pub mod rx;
#[cfg(test)]
mod sim;
mod soapy;

use std::path::PathBuf;
use std::sync::atomic::AtomicU32;
use std::sync::mpsc::Sender;
use std::sync::Arc;

pub use kat_core::radio::flipper_console::{self, FlipperProbe, RadioChoice};
// The signal side of a radio is the core's: filters, the receive pipeline, presets and waveforms.
pub use kat_core::radio::{demodulator, dsp, pipeline, preset, tx, LevelDuration};

#[allow(unused_imports)] // some only for the tests
use kat_core::{capture, export, protocols};

pub use flipper::FlipperController;
#[cfg(feature = "hackrf")]
pub use hackrf::HackRfController;
pub use rtlsdr::{RtlDevice, RtlSdrController};
pub use soapy::{helper_main as soapy_helper_main, SoapyController, HELPER_FLAG as SOAPY_HELPER_FLAG};

use capture::Capture;
use devices::{FoundRadio, RadioKind};
use hopper::HopPlan;
use recorder::{RecordingStatus, RecordingSummary};
use rx::Tap;

/// What to do about a radio that is plugged in but may not be opened: Windows needs a WinUSB
/// driver for it (Zadig installs one), Linux the udev rules its package provides.
#[cfg(windows)]
pub(crate) const USB_ACCESS_HINT: &str = "install its WinUSB driver with Zadig";
#[cfg(not(windows))]
pub(crate) const USB_ACCESS_HINT: &str = "check its USB permissions / udev rules";

/// What a radio tells the program.
#[allow(clippy::large_enum_variant)] // one event per capture; boxing would touch every sender
pub enum RadioEvent {
    /// A signal was heard: one capture per path (AM, FM) it carries.
    SignalCaptured(Capture),
    /// Receiving ended on its own (the radio could not be opened, or was unplugged).
    Error(String),
    /// Something the user should know that is no error (a Flipper's radios, …).
    Notice(String),
}

/// One radio: a HackRF, an RTL-SDR (receive only), a Flipper Zero on USB (through its console, pulses
/// instead of IQ) or a radio SoapySDR drives (receive only, through the SoapySDR helper).
pub enum RadioDevice {
    #[cfg(feature = "hackrf")]
    HackRf(HackRfController),
    RtlSdr(RtlSdrController),
    Flipper(FlipperController),
    Soapy(SoapyController),
}

/// The same call on whichever radio it is.
macro_rules! each {
    ($device:expr, $r:ident => $call:expr) => {
        match $device {
            #[cfg(feature = "hackrf")]
            RadioDevice::HackRf($r) => $call,
            RadioDevice::RtlSdr($r) => $call,
            RadioDevice::Flipper($r) => $call,
            RadioDevice::Soapy($r) => $call,
        }
    };
}

impl RadioDevice {
    /// The radio [`devices::discover`] found; what it hears goes to `events`. Nothing is opened yet: an
    /// SDR is opened for each receive run and transmission, a Flipper's console on first use.
    /// `flipper_preset`: doctor-firmware's receive preset (None: the firmware's own AM);
    /// `report_unchecked`: a Flipper also reports PSA frames only a key search can check. None: a HackRF
    /// in a program built without them.
    pub fn new(found: &FoundRadio, events: Sender<RadioEvent>, flipper_preset: Option<&str>, report_unchecked: bool) -> Option<Self> {
        Some(match found.kind {
            #[cfg(feature = "hackrf")]
            RadioKind::HackRf => RadioDevice::HackRf(HackRfController::new(events, found.serial.clone())),
            #[cfg(not(feature = "hackrf"))]
            RadioKind::HackRf => return None,
            RadioKind::RtlSdr => RadioDevice::RtlSdr(RtlSdrController::new(events, RtlDevice::of(found))),
            RadioKind::Soapy => RadioDevice::Soapy(SoapyController::new(events, found.soapy_args.clone())),
            RadioKind::Flipper => {
                RadioDevice::Flipper(FlipperController::on_port(events, found.port.clone().unwrap_or_default(), flipper_preset, report_unchecked))
            }
        })
    }

    /// Display name for UI (e.g. "HackRF", "RTL-SDR (RX only)").
    pub fn display_name(&self) -> &'static str {
        match self {
            #[cfg(feature = "hackrf")]
            RadioDevice::HackRf(_) => "HackRF",
            RadioDevice::RtlSdr(_) => "RTL-SDR (RX only)",
            RadioDevice::Flipper(_) => "Flipper Zero",
            RadioDevice::Soapy(_) => "SoapySDR (RX only)",
        }
    }

    // ---- receiving

    pub fn start_receiving(&mut self, frequency: u32) -> anyhow::Result<()> {
        each!(self, r => r.start_receiving(frequency))
    }

    pub fn stop_receiving(&mut self) -> anyhow::Result<()> {
        each!(self, r => r.stop_receiving())
    }

    pub fn set_frequency(&mut self, frequency: u32) -> anyhow::Result<()> {
        each!(self, r => r.set_frequency(frequency))
    }

    /// Frequency being received right now (follows hops).
    pub fn rx_frequency(&self) -> u32 {
        each!(self, r => r.rx_frequency())
    }

    /// What it hears around the frequency it is tuned to, in Hz from it; None for a Flipper (its
    /// CC1101 hears the preset's bandwidth, not the detector's band).
    pub fn heard_range(&self) -> Option<(f64, f64)> {
        match self {
            RadioDevice::Flipper(_) => None,
            _ => Some(rx::heard_range(self.sample_rate())),
        }
    }

    /// Shared atomic for RSSI (UI reads so RX never blocks on channel). None if no radio, or one
    /// that gives no level (a Flipper streams demodulated pulses only).
    pub fn rssi_source(&self) -> Option<Arc<AtomicU32>> {
        match self {
            #[cfg(feature = "hackrf")]
            RadioDevice::HackRf(h) => Some(h.rssi_source()),
            RadioDevice::RtlSdr(r) => Some(r.rssi_source()),
            RadioDevice::Flipper(_) => None,
            RadioDevice::Soapy(s) => Some(s.rssi_source()),
        }
    }

    // ---- gains: a HackRF has an LNA, a VGA and an amplifier. An RTL-SDR and a SoapySDR radio have one
    // gain, the VGA setting: the LNA setting used to set it too, so whichever was set last won (at
    // startup the VGA default). A Flipper's gain is its preset's.

    pub fn set_lna_gain(&mut self, gain: u32) -> anyhow::Result<()> {
        match self {
            #[cfg(feature = "hackrf")]
            RadioDevice::HackRf(h) => h.set_lna_gain(gain),
            _ => {
                let _ = gain;
                Ok(())
            }
        }
    }

    pub fn set_vga_gain(&mut self, gain: u32) -> anyhow::Result<()> {
        match self {
            #[cfg(feature = "hackrf")]
            RadioDevice::HackRf(h) => h.set_vga_gain(gain),
            RadioDevice::RtlSdr(r) => r.set_gain(gain),
            RadioDevice::Flipper(_) => Ok(()),
            RadioDevice::Soapy(s) => s.set_gain(gain),
        }
    }

    pub fn set_amp_enable(&mut self, enabled: bool) -> anyhow::Result<()> {
        match self {
            #[cfg(feature = "hackrf")]
            RadioDevice::HackRf(h) => h.set_amp_enable(enabled),
            _ => {
                let _ = enabled;
                Ok(())
            }
        }
    }

    // ---- raw samples: a recording, a spectrum. A Flipper gives pulses only.

    pub fn supports_recording(&self) -> bool {
        !matches!(self, RadioDevice::Flipper(_))
    }

    pub fn iq_format(&self) -> dsp::IqFormat {
        each!(self, r => r.iq_format())
    }

    pub fn sample_rate(&self) -> u32 {
        each!(self, r => r.sample_rate())
    }

    /// Have every buffer of raw samples shown to `tap`.
    pub fn set_tap(&mut self, tap: Option<Tap>) {
        match self {
            #[cfg(feature = "hackrf")]
            RadioDevice::HackRf(h) => h.set_tap(tap),
            RadioDevice::RtlSdr(r) => r.set_tap(tap),
            RadioDevice::Flipper(_) => {}
            RadioDevice::Soapy(s) => s.set_tap(tap),
        }
    }

    pub fn start_recording(&mut self, path: PathBuf) -> anyhow::Result<()> {
        each!(self, r => r.start_recording(path))
    }

    pub fn stop_recording(&mut self) -> Option<RecordingSummary> {
        each!(self, r => r.stop_recording())
    }

    pub fn recording_status(&self) -> Option<RecordingStatus> {
        each!(self, r => r.recording_status())
    }

    /// A recording that ended because receiving stopped (reported once).
    pub fn take_ended_recording(&mut self) -> Option<RecordingSummary> {
        each!(self, r => r.take_ended_recording())
    }

    // ---- hopping: the SDRs retune between reads; a Flipper would restart `rx_raw` each time.

    pub fn supports_hopping(&self) -> bool {
        !matches!(self, RadioDevice::Flipper(_))
    }

    pub fn set_hopping(&mut self, plan: Option<HopPlan>) {
        each!(self, r => r.set_hopping(plan))
    }

    pub fn hop_state(&self) -> Option<(HopPlan, usize)> {
        each!(self, r => r.hop_state())
    }

    pub fn hop_pause(&mut self, dwells: u32) {
        each!(self, r => r.hop_pause(dwells))
    }

    // ---- transmitting

    pub fn supports_tx(&self) -> bool {
        each!(self, r => r.supports_tx())
    }

    #[cfg(feature = "transmit")]
    pub fn transmit(&mut self, signal: &[LevelDuration], frequency: u32, settings: &tx::TxSettings) -> anyhow::Result<()> {
        match self {
            #[cfg(feature = "hackrf")]
            RadioDevice::HackRf(h) => h.transmit(signal, frequency, settings),
            RadioDevice::Flipper(f) => f.transmit(signal, frequency, settings),
            RadioDevice::RtlSdr(_) | RadioDevice::Soapy(_) => {
                tracing::warn!("Transmit not available: {} only receives", self.display_name());
                Ok(())
            }
        }
    }

    /// [`RadioDevice::transmit`], watched: `watch` tells how far it is and ends it early. A HackRF also switches the carrier
    /// of a 2-FSK signal off in every low of `rest_us` µs or more. A radio that only receives is an error.
    #[cfg(feature = "transmit")]
    pub fn transmit_watched(&mut self, signal: &[LevelDuration], frequency: u32, settings: &tx::TxSettings, rest_us: Option<u32>, watch: &std::sync::Arc<tx::TxWatch>) -> anyhow::Result<()> {
        match self {
            #[cfg(feature = "hackrf")]
            RadioDevice::HackRf(h) => h.transmit_watched(signal, frequency, settings, rest_us, watch),
            RadioDevice::Flipper(f) => f.transmit_watched(signal, frequency, settings, watch),
            RadioDevice::RtlSdr(_) | RadioDevice::Soapy(_) => {
                let _ = rest_us;
                anyhow::bail!("This radio only receives")
            }
        }
    }
}
