//! BMW FZV decoder — a KAT-own BMW remote-central-locking format (German *Funkzentralverriegelung*),
//! **decode only**. Reverse-engineered from testers' captures (2026-11-25): two cars' fobs
//! (`40_*_bmw_fzv.sub`, `Bmw_x20_*.sub`), ~90 distinct frames over 5 buttons.
//!
//! It is not any of KAT's other BMW formats — not `bmw.rs` (Flipper-ARF's 62 µs 128-bit `0x599E`
//! frame), not `bmw_v2.rs`/`bmw_v3.rs` (FoxFW's AM Manchester fobs), not the CAS3 HITAG2 telegram.
//! It shares its **physical layer with Nissan V0** (`nissan_v0.rs`): AM, ~500 µs differential
//! Manchester. Before this decoder existed, some of these frames slipped through to Nissan V0 and
//! were mis-reported (that decoder's 12-bit lock coincidentally matched); this one claims them first
//! (registered ahead of Nissan V0) on a far stronger gate.
//!
//! **Air format** (AM, 315 / 433.92 MHz): each pulse is 1 or 2 half-bit samples of its level by its
//! length (320..=700 µs → 1, 800..=1230 → 2; te 500 / 1000, delta ~200). Any other duration, as the
//! 1950 µs LOW between copies, ends the burst. Stateless differential Manchester over the half-bit
//! stream (as Nissan V0): two differing samples make a bit (0,1 → 1; 1,0 → 0) and advance two, two
//! equal samples slip by one. A frame that ends with a 0 ends low, and the pause (2450 µs then)
//! holds its last half bit. (Until kat-core 1.5.1 that half was not counted: such a frame had 63 bits
//! and was dropped, and with it 75 of the 160 presses recorded. Every frame ever listed ended in 1.)
//!
//! **Frame** (64 bits, MSB first): `30 | e1 e2 e3 e4 e5 | id | check`.
//! - Byte 0 is the constant sync **0x30**.
//! - Byte 6 (`id`) is a **per-car cleartext byte** — `0x40` on the `40_*` car, `0x25` on the other —
//!   constant across every press and button of a car, so it identifies the fob/car.
//! - Bytes 1..5 are a **40-bit encrypted rolling code**: full-entropy, changing every press, with no
//!   cleartext counter. KAT is replay-only here.
//! - Byte 7 is a **check**: the sum of the seven bytes before it, plus 6. It holds in all 700 frames
//!   of the five recordings (180 different ones, both cars). (CRC-8 sweeps had found nothing, and byte
//!   7 was taken for a part of the rolling code.)
//!
//! **Release.** In the recording of one car's trunk button each of the 20 presses sends its code 4 to 6
//! times, and 0.1 to 0.6 s later once or twice more with every bit of the check turned over. That is
//! most likely sent when the button is let go: the time between them differs from press to press. (The
//! lock button of that car and the other car's buttons send no such frame.)
//!
//! **Gate.** A burst that is one frame from end to end, with its sync byte and a check that holds, is
//! reported at once: the release is often sent only once. Any other frame is reported only once the
//! decoder has seen the **same 64-bit frame twice**, a fob sending each about 4 times: one that fails
//! its check (then reported as failed), or one inside a longer burst. That is far stronger than
//! Nissan V0's single-shot 12-bit lock. Further copies of a reported frame are de-duplicated until
//! [`reset`].
//!
//! **DecodedSignal**: `data` = the 64-bit frame, `data_count_bit` = 64, `serial` = the `id` byte,
//! `button` / `counter` = None (encrypted; the release has button 0), `crc_valid` = the check in byte 7.
//! Decode-only.

use super::{DecodedSignal, ProtocolDecoder, ProtocolTiming};
use crate::radio::demodulator::LevelDuration;

use super::info::prelude::*;

/// Metadata (see `info.rs`).
pub(super) const INFO: ProtocolInfo = ProtocolInfo {
    name: NAME,
    decoder: NAME,
    aliases: &[],
    name_prefix: None,
    encoding: Coding::Manchester,
    rf: Rf::AM,
    encryption: "Rolling Code",
    make: "BMW",
    category: Category::Vehicle,
    buttons: Some(|_, code| (code == 0).then_some(super::RELEASE)),
    presets: &[&AM650],
};

const NAME: &str = "BMW FZV";
const DATA_BITS: usize = 64;
const HB_MAX: usize = 512;
/// Process when the buffer fills (a frame is ~130 half-bits; a long burst is noise).
const HB_CAP: usize = 300;
/// A burst shorter than this cannot hold a 64-bit frame (~128 half-bits).
const HB_MIN: usize = 120;
const BITS_MAX: usize = 300;
/// Byte 0, the sync `0x30` = `0011 0000`.
const SYNC: [u8; 8] = [0, 0, 1, 1, 0, 0, 0, 0];

pub struct BmwFzvDecoder {
    hb: [u8; HB_MAX],
    hb_len: usize,
    /// A frame seen once, awaiting a second copy to confirm it.
    pending: Option<u64>,
    /// The last frame reported, to drop its remaining copies.
    reported: Option<u64>,
}

impl BmwFzvDecoder {
    pub fn new() -> Self {
        Self { hb: [0; HB_MAX], hb_len: 0, pending: None, reported: None }
    }

    fn half_bits(&mut self, level: bool, n: usize) {
        for _ in 0..n {
            if self.hb_len < HB_MAX {
                self.hb[self.hb_len] = u8::from(level);
                self.hb_len += 1;
            }
        }
    }

    /// Differential-Manchester decode of the half-bit buffer, then find the `0x30` frame and apply
    /// the gate.
    fn process(&mut self) -> Option<DecodedSignal> {
        let n = self.hb_len;
        self.hb_len = 0;
        if n < HB_MIN {
            return None;
        }
        let mut bits = [0u8; BITS_MAX];
        let mut nbits = 0;
        let mut i = 0;
        while i + 1 < n && nbits < BITS_MAX {
            let (a, b) = (self.hb[i], self.hb[i + 1]);
            if a == b {
                i += 1;
                continue;
            }
            bits[nbits] = u8::from(a == 0 && b == 1);
            nbits += 1;
            i += 2;
        }
        let found = (0..)
            .take_while(|p| p + DATA_BITS <= nbits)
            .find(|&p| bits[p..p + 8] == SYNC)?;
        let data = bits[found..found + DATA_BITS].iter().fold(0u64, |a, &b| (a << 1) | u64::from(b));
        // A burst that is one frame from end to end, with a check that holds, needs no second copy.
        let whole = nbits <= DATA_BITS + 1 && check(data) != Check::Fails;
        self.confirm(data, whole)
    }

    /// Report a frame at once when it is `whole`, else on its second sighting; de-dup the copies of a
    /// reported frame.
    fn confirm(&mut self, data: u64, whole: bool) -> Option<DecodedSignal> {
        if self.reported == Some(data) {
            return None; // another copy of the frame already reported
        }
        if whole || self.pending == Some(data) {
            self.pending = None;
            self.reported = Some(data);
            return Some(signal(data));
        }
        self.pending = Some(data); // first sighting; wait for a confirming copy
        None
    }
}

/// What byte 7 says of a frame.
#[derive(Clone, Copy, PartialEq)]
enum Check {
    /// It is the sum of the seven bytes before it plus 6.
    Holds,
    /// It is that sum with every bit turned over: the button was let go.
    Release,
    Fails,
}

fn check(data: u64) -> Check {
    let b = data.to_be_bytes();
    let sum = b[..7].iter().fold(6u8, |sum, v| sum.wrapping_add(*v));
    match b[7] {
        v if v == sum => Check::Holds,
        v if v == !sum => Check::Release,
        _ => Check::Fails,
    }
}

/// A decode of the 64-bit frame: `serial` = the per-car `id` byte (byte 6); bytes 1..5 are encrypted.
fn signal(data: u64) -> DecodedSignal {
    DecodedSignal {
        serial: Some(((data >> 8) & 0xFF) as u32),
        button: (check(data) == Check::Release).then_some(0),
        counter: None,
        crc_valid: check(data) != Check::Fails,
        data,
        data_count_bit: DATA_BITS,
        encoder_capable: false,
        extra: None,
        protocol_display_name: None,
    }
}

impl Default for BmwFzvDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl ProtocolDecoder for BmwFzvDecoder {
    fn name(&self) -> &'static str {
        NAME
    }

    fn timing(&self) -> ProtocolTiming {
        ProtocolTiming { te_short: 500, te_long: 1000, te_delta: 200, min_count_bit: DATA_BITS }
    }

    fn supported_frequencies(&self) -> &[u32] {
        &[315_000_000, 433_920_000]
    }

    fn reset(&mut self) {
        self.hb_len = 0;
        self.pending = None;
        self.reported = None;
    }

    fn feed(&mut self, level: bool, duration: u32) -> Option<DecodedSignal> {
        let nh = match duration {
            320..=700 => 1,
            800..=1230 => 2,
            // The pause: the last half bit of a frame that ends with a 0 is low too, and is part of it.
            1231.. if !level => {
                self.half_bits(false, 1);
                return self.process();
            }
            _ => return self.process(),
        };
        self.half_bits(level, nh);
        if self.hb_len >= HB_CAP {
            return self.process();
        }
        None
    }

    fn supports_encoding(&self) -> bool {
        false
    }

    fn encode(&self, _decoded: &DecodedSignal, _button: u8) -> Option<Vec<LevelDuration>> {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protocols::dd_testutil::{bits_of, dump_sub, push, Pulse};

    const PRESET: &str = "FuriHalSubGhzPresetOok650Async";

    /// Differential Manchester at 500 µs half-bits: 1 = LOW,HIGH; 0 = HIGH,LOW; a short alternating
    /// lead-in, the 64-bit frame, then the ~2470 µs inter-copy gap.
    fn copy(frame: u64) -> Vec<Pulse> {
        let mut bits: Vec<u8> = (0..16).map(|i| (i % 2) as u8).collect();
        bits.extend(bits_of(frame, 64));
        let mut p: Vec<Pulse> = Vec::new();
        for b in bits {
            let b = b != 0;
            push(&mut p, !b, 500);
            push(&mut p, b, 500);
        }
        let end = !p.last().unwrap().0;
        p.push((end, 2470));
        p
    }

    fn burst(frame: u64, copies: usize) -> Vec<Pulse> {
        (0..copies).flat_map(|_| copy(frame)).collect()
    }

    fn run(p: &[Pulse]) -> Vec<DecodedSignal> {
        let mut d = BmwFzvDecoder::new();
        p.iter().filter_map(|&(l, us)| d.feed(l, us)).collect()
    }

    /// A real frame of the `40_*` car (byte 6 = 0x40).
    const REAL: u64 = 0x3034_1026_DDF2_40AF;

    #[test]
    fn reports_a_confirmed_frame_once_with_the_id_byte() {
        // Four copies (as the fob sends): reported exactly once, on the second copy.
        let r = run(&burst(REAL, 4));
        assert_eq!(r.len(), 1, "{r:?}");
        assert_eq!(r[0].data, REAL);
        assert_eq!(r[0].data_count_bit, 64);
        assert_eq!(r[0].serial, Some(0x40), "the per-car id byte");
        assert!(r[0].crc_valid);
        assert!(r[0].button.is_none() && r[0].counter.is_none());
        dump_sub("bmw_fzv_ok", 433_920_000, PRESET, &burst(REAL, 4));
    }

    /// A frame as a real fob sends it: 64 bits and nothing before them, then the pause, which holds the
    /// last half bit when that is low.
    fn real_copy(frame: u64) -> Vec<Pulse> {
        let mut p: Vec<Pulse> = Vec::new();
        for b in bits_of(frame, 64) {
            push(&mut p, b == 0, 500);
            push(&mut p, b != 0, 500);
        }
        push(&mut p, false, 1950);
        p
    }

    /// Every copy is read whether its last bit is a 1 or a 0, and one is enough when its check holds.
    #[test]
    fn a_whole_copy_is_read_whatever_its_last_bit() {
        for frame in [REAL, 0x303E_F656_089B_2588, 0x30DB_D08E_9496_25BE, 0x30B3_0FF9_44B0_250A] {
            assert_eq!(real_copy(frame).last(), Some(&(false, if frame & 1 == 1 { 1950 } else { 2450 })));
            let one = run(&real_copy(frame));
            assert_eq!((one.len(), one[0].data, one[0].crc_valid, one[0].button), (1, frame, true, None), "{frame:016X}");
            // The registry resets the decoder after each: every copy is a frame.
            let mut d = BmwFzvDecoder::new();
            let press: Vec<Pulse> = (0..4).flat_map(|_| real_copy(frame)).collect();
            let read = press.iter().filter_map(|&(l, us)| d.feed(l, us).inspect(|_| d.reset())).count();
            assert_eq!(read, 4, "{frame:016X}");
            // Damaged, it takes a second copy to be listed, as failed.
            let damaged = frame ^ 0x0100_0000;
            assert!(run(&real_copy(damaged)).is_empty());
            let twice: Vec<Pulse> = (0..2).flat_map(|_| real_copy(damaged)).collect();
            assert!(run(&twice).len() == 1 && !run(&twice)[0].crc_valid);
        }
    }

    /// The code of a trunk press, and the same with its check turned over when the button is let go.
    #[test]
    fn the_release() {
        let name = |d: &DecodedSignal| d.button.and_then(|b| crate::protocols::native_button_name(NAME, b));
        let (press, release) = (run(&real_copy(0x30B3_0FF9_44B0_250A)).remove(0), run(&real_copy(0x30B3_0FF9_44B0_25F5)).remove(0));
        assert_eq!((press.crc_valid, press.button, name(&press)), (true, None, None));
        assert_eq!((release.crc_valid, release.button, name(&release)), (true, Some(0), Some("Release")));
        assert_eq!(press.data >> 8, release.data >> 8);
    }

    /// The recordings: 40 presses of each of one car's three buttons, 20 of each of the other's two, every
    /// one read, and the releases of the trunk.
    #[test]
    fn the_recordings_are_read_to_the_last_press() {
        for (file, presses, releases) in [
            ("bmw_fzv_40_close_clean", 40, 0),
            ("bmw_fzv_40_open_clean", 40, 0),
            ("bmw_fzv_40_trunk_clean", 40, 0),
            ("bmw_x20_lock", 20, 0),
            ("bmw_x20_trunk", 20, 20),
        ] {
            let path = std::path::Path::new("IMPORTS/bmw/more").join(format!("{file}.sub"));
            if !path.is_file() {
                eprintln!("Skip: IMPORTS not found (run from crate root)");
                return;
            }
            let sub = crate::export::flipper::import_sub(&path).unwrap();
            let mut d = BmwFzvDecoder::new();
            let read: Vec<DecodedSignal> = sub.pairs.iter().filter_map(|p| d.feed(p.level, p.duration_us).inspect(|_| d.reset())).collect();
            assert!(read.iter().all(|d| d.crc_valid), "{file}");
            let mut codes: Vec<(u64, Option<u8>)> = read.iter().map(|d| (d.data >> 8, d.button)).collect();
            codes.dedup();
            let let_go = codes.iter().filter(|c| c.1.is_some()).count();
            assert_eq!((codes.len() - let_go, let_go), (presses, releases), "{file}");
            codes.dedup_by_key(|c| c.0);
            assert_eq!(codes.len(), presses, "{file}: a release has the code of its press");
        }
    }

    /// Real frames of both cars hold, also those whose check is sent turned over; one wrong bit
    /// anywhere behind the sync byte does not.
    #[test]
    fn the_check() {
        let turned = [0x30E9_8747_50AE_25EF, 0x3067_7293_CDB0_25BB, 0x30B9_C0DC_FBA9_25AB, 0x30FC_66CB_BE42_2577];
        let plain = [REAL, 0x3099_5657_3180_406D, 0x308F_BE4A_8312_2587, 0x3053_FD45_C617_25CD, 0x305A_55E1_4561_2591];
        for frame in turned.into_iter().chain(plain) {
            assert!(run(&burst(frame, 2))[0].crc_valid, "{frame:016X}");
            for bit in 0..56 {
                let damaged = run(&burst(frame ^ 1 << bit, 2));
                assert!(damaged.len() == 1 && !damaged[0].crc_valid, "{frame:016X}, bit {bit}: reported as failed");
            }
        }
    }

    #[test]
    fn a_single_unconfirmed_copy_is_not_reported() {
        // One copy only (e.g. noise that happens to carry a 0x30 frame) never confirms.
        assert!(run(&burst(REAL, 1)).is_empty());
    }

    #[test]
    fn a_wrong_sync_byte_is_rejected() {
        let bad = REAL & !(0xFFu64 << 56) | (0x31u64 << 56); // byte0 = 0x31, not 0x30
        assert!(run(&burst(bad, 4)).is_empty());
    }

    #[test]
    fn two_presses_each_report_once() {
        let second = 0x3099_5657_3180_406D; // another real 40_* frame
        let mut p = burst(REAL, 3);
        p.extend(burst(second, 3));
        let r = run(&p);
        assert_eq!(r.len(), 2, "{r:?}");
        assert_eq!((r[0].data, r[1].data), (REAL, second));
    }
}
