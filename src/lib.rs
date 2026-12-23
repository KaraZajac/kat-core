//! KAT's core as a library: protocol decoders, the receive pipeline, file formats and the signal
//! analysis of [KAT](https://github.com/KaraZajac/KAT), the Keyfob Analysis Toolkit, without a user
//! interface and without radio drivers.
//!
//! - [`recording`]: open a recording (Flipper `.sub`, KAT's `.fob`, IQ) with its pulses, frames and presses on one
//!   time line. Start here.
//! - [`lines`]: where each bit of a decoded frame lies in time.
//! - [`spectrum`]: an IQ recording's spectrum over time.
//! - [`protocols`]: every decoder KAT has ([`protocols::ProtocolRegistry`]).
//! - [`analysis`]: pulse widths, clock and line coding of any signal, decoded or not.
//! - [`radio`]: the receive pipeline for IQ, and the CC1101 presets.
//! - [`export`], [`keystore`], [`capture`]: KAT's files and data types. [`save`]: one press of a recording as a file.

// Helpers that no program and no test uses at the moment.
#![allow(dead_code)]

pub mod analysis;
pub mod b64;
pub mod capture;
pub mod edit;
pub mod export;
#[cfg(feature = "gpu")]
pub mod gpu;
pub mod keystore;
pub mod lines;
pub mod parts;
pub mod protocols;
pub mod radio;
pub mod recording;
pub mod save;
pub mod spectrum;
pub mod storage;
#[cfg(any(test, feature = "testing"))]
pub mod testing;
pub mod vuln_db;

/// The library's version, for a program to show.
pub const VERSION: &str = env!("CARGO_PKG_VERSION");

/// "s" unless there is exactly one.
fn plural(n: usize) -> &'static str {
    if n == 1 {
        ""
    } else {
        "s"
    }
}
