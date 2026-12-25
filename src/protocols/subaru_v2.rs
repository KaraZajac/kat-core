//! Subaru V2 protocol decoder (decode-only): Subaru keys on 433.92 MHz with on-off keying (an Australian
//! remote-head key) and on 314.35 MHz with 2-FSK (a 2016 BRZ key, North America). Not in ProtoPirate,
//! Flipper-ARF or doctor-firmware; FoxFW v2.1.1 reads the Australian remote as "Subaru Liberty GT", from
//! the plain Manchester bits (`docs/subaru_v2.md`). Distinct from both [super::subaru] (the 800/1600µs
//! PWM remote) and [super::subaru_v1] (the US 315 MHz 122µs plaintext-counter key). Worked out from a
//! tester's recordings of one key (three files, 22 presses); a second key, the BRZ's, has another ID.
//!
//! # Air format
//!
//! OOK or 2-FSK, **differential Manchester** with a 700µs half-bit (1400µs bit): a long preamble of
//! alternating 700µs pulses, then the frame repeats several times while the button is held. The
//! wire bit is recovered as a plain Manchester bit (`HL` = 1, `LH` = 0 in half-bit order) and then
//! differentially decoded (`data[i] = plain[i] XOR plain[i-1]`), which is where the key ID sits
//! still. Each repeat is **128 data bits = 16 bytes**, delimited by an in-band sync run of ≥8
//! differential zeros that recurs once per 128-bit period.
//!
//! # Frame (16 bytes b0..b15, differential domain, rotated so the sync run leads)
//!
//! * `b0`: header/sync byte (the run of zeros plus a fixed nibble; constant across keys).
//! * `b1..b9`: the **rolling payload** — eight bytes that change every press with no plaintext
//!   counter visible. This is an encrypted/hopping rolling code; KAT does not interpret it.
//! * `b9..b13`: the **32-bit key ID** (`serial`) — constant across every press of one key.
//! * `b13..b16`: a varying trailer (part of the rolling code or a MAC over it).
//!
//! KAT reports the ID, the raw 16-byte frame and the **button**, which is sent in clear: byte 3 of
//! the plain (pre-differential) frame is `0x81` Lock, `0x83` Unlock, `0x87` Trunk ([`plain_button`]
//! reads it from the Manchester bits, since the differential frame hides it). The **counter** stays
//! unread — it is inside the encrypted 64-bit rolling payload (bytes 4-8 and 13-15 of the plain
//! frame), which has no plaintext counter and a cipher-like press-to-press avalanche (~29 of 64
//! bits), so a recovered counter would need the key's cipher broken. **Decode-only**: no counter to
//! advance and no
//! encoder, so KAT identifies and replays these but does not synthesise new codes. `crc_valid` is
//! false (`NO_CHECKSUM`): emission is gated on the framing (preamble, the differential-Manchester
//! clean 128-bit period and the twin sync runs 128 bits apart), which is specific enough that the
//! Subaru PWM frames, Subaru V1 and every other decoder are unaffected.

use super::{DecodedSignal, ProtocolDecoder, ProtocolTiming};
use crate::radio::demodulator::LevelDuration;

use super::info::prelude::*;

/// Metadata (see `info.rs`).
pub(super) const INFO: ProtocolInfo = ProtocolInfo {
    name: "Subaru V2",
    decoder: "Subaru V2",
    aliases: &[],
    name_prefix: None,
    encoding: Coding::DifferentialManchester,
    // On-off keying at 433.92 MHz (the Australian key), 2-FSK at 314.35 MHz (the BRZ key): a file
    // recorded with an FSK preset is read too.
    rf: Rf::Both,
    encryption: "Rolling Code (encrypted)",
    make: "Subaru",
    category: Category::Vehicle,
    buttons: Some(native_buttons),
    presets: &[&AM650, &FM476],
};

/// Byte 3 of the plain frame is the button in clear (the owner's labelled 2016 BRZ presses): `0x81`
/// Lock, `0x83` Unlock, `0x87` Trunk. Panic is not recorded, and any other value is not a confirmed
/// button, so it is left unnamed.
fn native_buttons(_name: &str, code: u8) -> Option<&'static str> {
    match code {
        0x81 => Some("Lock"),
        0x83 => Some("Unlock"),
        0x87 => Some("Trunk"),
        _ => None,
    }
}

const HALF_US: u32 = 700;
/// A pulse is one half-bit up to this, two up to [DOUBLE_MAX]; outside is a burst boundary.
const HALF_MIN: u32 = 400;
const HALF_MAX: u32 = 1050;
const DOUBLE_MAX: u32 = 1750;
/// Frame length in differential data bits (16 bytes).
const FRAME_BITS: usize = 128;
const FRAME_BYTES: usize = FRAME_BITS / 8;
/// The in-band sync: a run of [SYNC_ZEROS]..=[SYNC_MAX] differential zeros that recurs once per
/// 128-bit period (`b0`'s zeros). The upper bound keeps the long preamble and the silence tail,
/// which are far longer, from being taken for the sync.
const SYNC_ZEROS: usize = 8;
const SYNC_MAX: usize = 24;
/// Byte offset of the 32-bit key ID within the frame (anchored at the sync run's end, so the sync's
/// 8-vs-9-zero length does not shift it).
const ID_OFFSET: usize = 8;
/// A burst must carry at least one full period plus a sync before it is worth decoding.
const MIN_HALVES: usize = 2 * (FRAME_BITS + SYNC_ZEROS);

/// Subaru V2 decoder (decode-only): accumulates half-bit levels for a burst and decodes it when a
/// boundary (gap or off-timing pulse) arrives.
pub struct SubaruV2Decoder {
    halves: Vec<bool>,
}

impl SubaruV2Decoder {
    pub fn new() -> Self {
        Self { halves: Vec::new() }
    }

    /// Plain Manchester bits of the half-bit buffer at `phase` (0 or 1): `HL` = 1, `LH` = 0; None
    /// on the first invalid pair (a clean burst has one valid phase).
    fn manchester(&self, phase: usize) -> Option<Vec<bool>> {
        let h = &self.halves;
        if h.len() < phase + 2 {
            return None;
        }
        let mut bits = Vec::with_capacity((h.len() - phase) / 2);
        let mut i = phase;
        while i + 1 < h.len() {
            match (h[i], h[i + 1]) {
                (true, false) => bits.push(true),
                (false, true) => bits.push(false),
                _ => break, // transition lost: the burst ends here
            }
            i += 2;
        }
        (bits.len() >= FRAME_BITS + SYNC_ZEROS).then_some(bits)
    }

    /// The differential of a plain Manchester bit vector: `d[i] = plain[i] XOR plain[i-1]`.
    fn differential(plain: &[bool]) -> Vec<bool> {
        (1..plain.len()).map(|i| plain[i] != plain[i - 1]).collect()
    }

    /// Maximal zero runs whose length is [SYNC_ZEROS]..=[SYNC_MAX] in `d`, as `(start, end)`.
    fn sync_runs(d: &[bool]) -> Vec<(usize, usize)> {
        let mut out = Vec::new();
        let mut i = 0;
        while i < d.len() {
            if !d[i] {
                let start = i;
                while i < d.len() && !d[i] {
                    i += 1;
                }
                if (SYNC_ZEROS..=SYNC_MAX).contains(&(i - start)) {
                    out.push((start, i));
                }
            } else {
                i += 1;
            }
        }
        out
    }

    /// The 16-byte frame of the burst, anchored at the **end** of a sync run that recurs exactly one
    /// period on (so the payload leads and the sync's 8-vs-9-zero length does not shift the fields).
    /// A silence tail or preamble is too long to be a sync and has no partner 128 bits away.
    fn frame_bytes(&self) -> Option<[u8; FRAME_BYTES]> {
        let plain = (0..2).find_map(|p| self.manchester(p))?;
        let d = Self::differential(&plain);
        let runs = Self::sync_runs(&d);
        let starts: std::collections::BTreeSet<usize> = runs.iter().map(|&(s, _)| s).collect();
        let &(_, end) = runs.iter().find(|&&(s, e)| e + FRAME_BITS <= d.len() && starts.contains(&(s + FRAME_BITS)))?;
        let mut bytes = [0u8; FRAME_BYTES];
        for (k, bit) in d[end..end + FRAME_BITS].iter().enumerate() {
            if *bit {
                bytes[k / 8] |= 1 << (7 - k % 8);
            }
        }
        Some(bytes)
    }

    /// The button, read from the **plain** frame: byte 3 is sent in clear (`0x81` Lock, `0x83`
    /// Unlock, `0x87` Trunk), though the counter beside it is encrypted. The differential frame the
    /// decoder reports hides it, so this reads the Manchester bits directly, anchored on the plain
    /// sync zeros (byte 0) that recur one period on. `None` unless a clean frame gives a confirmed
    /// button code, so a misread frame never reports a wrong button.
    fn plain_button(&self) -> Option<u8> {
        const BUTTONS: [u8; 3] = [0x81, 0x83, 0x87];
        let plain = (0..2).find_map(|p| self.manchester(p))?;
        let runs = Self::sync_runs(&plain);
        let starts: std::collections::BTreeSet<usize> = runs.iter().map(|&(s, _)| s).collect();
        // Vote over every repeat of the frame in the burst: a repeat whose sync merged with the
        // previous frame's trailing zeros reads a shifted byte 3 that is not a button, and is
        // skipped, so the repeats that aligned carry it. Only a confirmed code is ever returned.
        let mut votes = [0usize; 3];
        for &(s, _) in runs.iter().filter(|&&(s, _)| s + FRAME_BITS <= plain.len() && starts.contains(&(s + FRAME_BITS))) {
            let byte3 = (0..8).fold(0u8, |a, k| (a << 1) | u8::from(plain[s + 24 + k]));
            if let Some(i) = BUTTONS.iter().position(|&b| b == byte3) {
                votes[i] += 1;
            }
        }
        let (i, &n) = votes.iter().enumerate().max_by_key(|&(_, &n)| n)?;
        (n > 0).then_some(BUTTONS[i])
    }

    /// A decoded frame: the 32-bit key ID, the plaintext button, and the opaque 16-byte payload.
    fn frame(bytes: [u8; FRAME_BYTES], button: Option<u8>) -> DecodedSignal {
        let serial = u32::from_be_bytes([bytes[ID_OFFSET], bytes[ID_OFFSET + 1], bytes[ID_OFFSET + 2], bytes[ID_OFFSET + 3]]);
        let data = bytes[..8].iter().fold(0u64, |a, &b| (a << 8) | u64::from(b));
        let extra = bytes[8..].iter().fold(0u64, |a, &b| (a << 8) | u64::from(b));
        DecodedSignal {
            serial: Some(serial),
            button,        // plain byte 3, in clear
            counter: None, // inside the encrypted payload
            crc_valid: false,
            data,
            data_count_bit: FRAME_BITS,
            encoder_capable: false,
            extra: Some(extra),
            protocol_display_name: None,
        }
    }

    /// Every copy of the frame in the accumulated burst, to be compared: a copy begins at the end of each sync run that
    /// recurs one period on or back, as [`Self::frame_bytes`] reads the one it reports. Two more are read here than there.
    /// The first copy has the preamble before it, not a sync: it begins where that ends, one period before the copy after
    /// it. And the last one stops short, its last half-bit merged into the silence behind it: its last byte is the sync
    /// that a copy ends with, which is all zeros, so it is read without it.
    fn every_copy(&self) -> Vec<DecodedSignal> {
        if self.halves.len() < MIN_HALVES {
            return Vec::new();
        }
        let Some(plain) = (0..2).find_map(|p| self.manchester(p)) else { return Vec::new() };
        let d = Self::differential(&plain);
        let runs = Self::sync_runs(&d);
        let starts: std::collections::BTreeSet<usize> = runs.iter().map(|&(s, _)| s).collect();
        let recurs = |s: usize| starts.contains(&(s + FRAME_BITS)) || s.checked_sub(FRAME_BITS).is_some_and(|b| starts.contains(&b));
        let mut begins: Vec<usize> = runs.iter().filter(|&&(s, _)| recurs(s)).map(|&(_, e)| e).collect();
        if let Some(&first) = begins.first() {
            if first > FRAME_BITS && !d[first - FRAME_BITS - 1] && d[first - FRAME_BITS] {
                begins.insert(0, first - FRAME_BITS);
            }
        }
        let button = self.plain_button();
        let mut out = Vec::new();
        for at in begins {
            // (Without its sync byte at most.)
            let have = d.len().saturating_sub(at).min(FRAME_BITS);
            if have < FRAME_BITS - 8 {
                continue;
            }
            let mut bytes = [0u8; FRAME_BYTES];
            for (k, bit) in d[at..at + have].iter().enumerate() {
                if *bit {
                    bytes[k / 8] |= 1 << (7 - k % 8);
                }
            }
            out.push(Self::frame(bytes, button));
        }
        out
    }

    /// Take a pulse into the burst; false: it is no half-bit, and the burst ends with it.
    fn take(&mut self, level: bool, duration: u32) -> bool {
        if (HALF_MIN..HALF_MAX).contains(&duration) {
            self.halves.push(level);
        } else if (HALF_MAX..DOUBLE_MAX).contains(&duration) {
            self.halves.push(level);
            self.halves.push(level);
        } else {
            return false;
        }
        true
    }

    /// Decode the accumulated burst, clearing it.
    fn flush_burst(&mut self) -> Option<DecodedSignal> {
        let out = (self.halves.len() >= MIN_HALVES)
            .then(|| self.frame_bytes().map(|b| Self::frame(b, self.plain_button())))
            .flatten();
        self.halves.clear();
        out
    }
}

impl Default for SubaruV2Decoder {
    fn default() -> Self {
        Self::new()
    }
}

impl ProtocolDecoder for SubaruV2Decoder {
    fn name(&self) -> &'static str {
        "Subaru V2"
    }

    fn timing(&self) -> ProtocolTiming {
        ProtocolTiming { te_short: HALF_US, te_long: 2 * HALF_US, te_delta: 300, min_count_bit: FRAME_BITS }
    }

    fn supported_frequencies(&self) -> &[u32] {
        super::ANY_FREQUENCY
    }

    fn reset(&mut self) {
        self.halves.clear();
    }

    fn feed(&mut self, level: bool, duration: u32) -> Option<DecodedSignal> {
        // A gap or off-timing pulse ends the burst.
        if self.take(level, duration) { None } else { self.flush_burst() }
    }

    /// Each burst in the pulses is read as `feed` reads it, but every copy in it is given, not the first alone.
    fn copies(&self, pulses: &[LevelDuration]) -> Vec<DecodedSignal> {
        let mut d = Self::new();
        let mut out = Vec::new();
        for p in pulses {
            if !d.take(p.level, p.duration_us) {
                out.extend(d.every_copy());
                d.halves.clear();
            }
        }
        out.extend(d.every_copy());
        out
    }

    fn supports_encoding(&self) -> bool {
        false // encrypted rolling code: KAT reads and replays, but does not synthesise new codes
    }

    fn encode(&self, _decoded: &DecodedSignal, _button: u8) -> Option<Vec<LevelDuration>> {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Build a burst as the key sends it: a preamble of `pre` alternating 700µs pulses, then
    /// `copies` repeats of the 16-byte frame, each as differential-Manchester half-bits, ended by a
    /// gap. `bytes` is the differential-domain frame (a sync run of zeros must lead it).
    fn burst(bytes: &[u8; FRAME_BYTES], pre: usize, copies: usize) -> Vec<LevelDuration> {
        // differential frame bits -> plain Manchester bits (running XOR) -> half-bit levels.
        let dbits: Vec<bool> = (0..FRAME_BITS).map(|k| bytes[k / 8] >> (7 - k % 8) & 1 == 1).collect();
        let mut up = Vec::new();
        for _ in 0..pre {
            up.push(LevelDuration::new(true, HALF_US));
            up.push(LevelDuration::new(false, HALF_US));
        }
        let mut plain = true; // preamble ends HIGH; the first differential bit toggles from here
        for _ in 0..copies {
            for &db in &dbits {
                if db {
                    plain = !plain;
                }
                // Manchester: 1 -> HL, 0 -> LH (of the plain bit).
                up.push(LevelDuration::new(plain, HALF_US));
                up.push(LevelDuration::new(!plain, HALF_US));
            }
        }
        up.push(LevelDuration::new(false, 20_000)); // inter-press gap
        up
    }

    fn decode(up: &[LevelDuration]) -> Vec<DecodedSignal> {
        let mut d = SubaruV2Decoder::new();
        up.iter().filter_map(|p| d.feed(p.level, p.duration_us)).collect()
    }

    /// Build a burst from a **plain**-domain 16-byte frame (not differential): a preamble of `pre`
    /// alternating pulses, then `copies` repeats as Manchester half-bits (1 -> HL, 0 -> LH), a gap.
    /// `frame[0]` must be 0x00 (the sync) and `frame[15]`'s low bit 1, so the sync zero-run starts
    /// cleanly at byte 0.
    fn plain_burst(frame: &[u8; FRAME_BYTES], pre: usize, copies: usize) -> Vec<LevelDuration> {
        let bits: Vec<bool> = (0..FRAME_BITS).map(|k| frame[k / 8] >> (7 - k % 8) & 1 == 1).collect();
        let mut up = Vec::new();
        for _ in 0..pre {
            up.push(LevelDuration::new(true, HALF_US));
            up.push(LevelDuration::new(false, HALF_US));
        }
        for _ in 0..copies {
            for &bit in &bits {
                up.push(LevelDuration::new(bit, HALF_US));
                up.push(LevelDuration::new(!bit, HALF_US));
            }
        }
        up.push(LevelDuration::new(false, 20_000));
        up
    }

    /// A plain frame with byte 3 = `btn`: byte 0 sync, the "first-after-change" field in 1-2, the
    /// ID region's complement forms in 9-12, byte 15's low bit set.
    fn plain_frame(btn: u8) -> [u8; FRAME_BYTES] {
        [0x00, 0x7F, 0x7F, btn, 0x5A, 0xC3, 0x3C, 0xA5, 0x96, 0x90, 0xAA, 0x45, 0x51, 0xAB, 0xCD, 0x01]
    }

    /// Every copy of a burst is given, the frame that is reported among them; a copy that came in with a bit turned is
    /// another one. Also the first, which has the preamble before it, and the last, whose last half-bit a recording merges
    /// into the silence behind it.
    #[test]
    fn every_copy_of_a_burst_is_given() {
        let bytes = frame_bytes(0x0A4B_2C7D, PAY_B, [0x3A, 0x5C, 0x96]);
        let up = burst(&bytes, 60, 4);
        let reported = decode(&up);
        let copies = SubaruV2Decoder::new().copies(&up);
        assert_eq!(reported.len(), 1);
        assert_eq!(copies.len(), 4);
        assert!(copies.iter().all(|c| c.data == reported[0].data && c.extra == reported[0].extra && c.serial == reported[0].serial));
        // A bit of the third copy that came in turned: its two half-bits change places (one 700 µs pulse each).
        let mut damaged = up.clone();
        let at = 60 * 2 + 2 * (FRAME_BITS * 2) + 2 * 20;
        damaged.swap(at, at + 1);
        let copies = SubaruV2Decoder::new().copies(&damaged);
        let alike: Vec<bool> = copies.iter().map(|c| c.data == reported[0].data && c.extra == reported[0].extra).collect();
        assert_eq!(alike, [true, true, false, true]);
        // In a recording, a press has the copies the remote sent in its burst.
        let rec = |up: &[LevelDuration]| crate::recording::Recording::of_pulses("subaru", up, 314_350_000, Some(crate::capture::RfModulation::FM));
        let (whole, one_turned) = (rec(&up), rec(&damaged));
        assert_eq!((whole.presses.len(), whole.copies_alike(0)), (1, Some((4, 4))));
        assert_eq!((one_turned.presses.len(), one_turned.copies_alike(0)), (1, Some((3, 4))));
        // A burst whose beginning was not heard has no preamble: its first copy that was heard whole is the first read.
        let late = rec(&up[60 * 2 + FRAME_BITS..]);
        assert_eq!(late.copies_alike(0), Some((3, 3)));
        // Two bursts are read one after the other, and other decoders give none.
        let mut two = up.clone();
        two.extend(burst(&frame_bytes(0x0A4B_2C7D, PAY_A, [0x11, 0x22, 0x33]), 60, 3));
        assert_eq!(SubaruV2Decoder::new().copies(&two).len(), 7);
        assert!(super::super::ProtocolRegistry::new().get("CAME").is_some_and(|d| d.copies(&up).is_empty()));
    }

    /// The button is read from the plain frame (byte 3 in clear), and named by the metadata.
    #[test]
    fn the_button_is_read_from_the_plain_frame() {
        for (code, name) in [(0x81u8, "Lock"), (0x83, "Unlock"), (0x87, "Trunk")] {
            let got = decode(&plain_burst(&plain_frame(code), 40, 4));
            assert_eq!(got.len(), 1, "{name}: {got:?}");
            assert_eq!(got[0].button, Some(code), "{name}");
            assert_eq!(native_buttons("Subaru V2", code), Some(name));
        }
        // An unconfirmed byte-3 value (or Panic, not recorded) is not reported as a button.
        assert_eq!(decode(&plain_burst(&plain_frame(0x40), 40, 4))[0].button, None);
        assert_eq!(native_buttons("Subaru V2", 0x40), None);
    }

    /// A frame (differential domain, run-end anchored): 8 payload bytes b0..b8 (b0's MSB set so the
    /// preceding sync run is exactly 8 zeros), the 32-bit ID at b8..b12, a 3-byte trailer, and
    /// b15 = 0x00 (the next frame's sync run).
    fn frame_bytes(id: u32, payload: [u8; 8], trailer: [u8; 3]) -> [u8; FRAME_BYTES] {
        let i = id.to_be_bytes();
        [payload[0] | 0x80, payload[1], payload[2], payload[3], payload[4], payload[5], payload[6], payload[7],
         i[0], i[1], i[2], i[3], trailer[0], trailer[1], trailer[2], 0x00]
    }

    // High-entropy rolling payloads, as an encrypted code sends (no long zero runs that would form
    // a false sync — real captures behave this way).
    const PAY_A: [u8; 8] = [0x5A, 0xC3, 0x3C, 0xA5, 0x96, 0x69, 0xB4, 0x4B];
    const PAY_B: [u8; 8] = [0xD2, 0x71, 0x8E, 0x5B, 0x6D, 0xA6, 0x39, 0xC7];

    #[test]
    fn decodes_the_key_id_from_a_press() {
        let bytes = frame_bytes(0x1234_5678, PAY_A, [0xAB, 0xCD, 0xEF]);
        let got = decode(&burst(&bytes, 40, 5));
        assert_eq!(got.len(), 1, "one frame per burst: {got:?}");
        let d = &got[0];
        assert_eq!(d.serial, Some(0x1234_5678));
        assert_eq!((d.button, d.counter, d.crc_valid, d.encoder_capable), (None, None, false, false));
        assert_eq!(d.data_count_bit, FRAME_BITS);
    }

    #[test]
    fn the_id_is_stable_across_presses_but_the_payload_rolls() {
        let id = 0x0A4B_2C7D;
        let a = decode(&burst(&frame_bytes(id, PAY_A, [0x3A, 0x5C, 0x96]), 60, 5));
        let b = decode(&burst(&frame_bytes(id, PAY_B, [0xC5, 0x69, 0xA3]), 60, 5));
        assert_eq!(a[0].serial, b[0].serial, "same key -> same ID");
        assert_ne!(a[0].data, b[0].data, "rolling payload differs");
    }

    #[test]
    fn noise_and_short_bursts_do_not_decode() {
        // A short Manchester burst (no full frame) is ignored.
        let mut up = Vec::new();
        for i in 0..60 {
            up.push(LevelDuration::new(i % 2 == 0, HALF_US));
        }
        up.push(LevelDuration::new(false, 20_000));
        assert!(decode(&up).is_empty());
        // Irregular pulse widths never form half-bits.
        let noise: Vec<LevelDuration> = (0..400).map(|i| LevelDuration::new(i % 2 == 0, 90 + (i * 37 % 300) as u32)).collect();
        assert!(decode(&noise).is_empty());
    }

    /// A key that sends 2-FSK (the BRZ's, at 314.35 MHz) is read from a file recorded with an FSK
    /// preset as well as from one recorded with on-off keying: the registry's preset gate, which a
    /// Flipper `.sub` goes through, lets Subaru V2 see both.
    #[test]
    fn a_2fsk_recording_is_read_as_well_as_an_ook_one() {
        use crate::capture::RfModulation;
        let up = burst(&frame_bytes(0x0A4B_2C7D, PAY_B, [0x3A, 0x5C, 0x96]), 60, 2);
        for rf in [RfModulation::FM, RfModulation::AM] {
            let read = super::super::ProtocolRegistry::new().process_signal_stream_rf(&up, 314_350_000, Some(rf));
            let ours: Vec<_> = read.iter().filter(|(name, ..)| name == "Subaru V2").collect();
            assert_eq!(ours.len(), 1, "{rf:?}: {:?}", read.iter().map(|(n, ..)| n).collect::<Vec<_>>());
            assert_eq!(ours[0].1.serial, Some(0x0A4B_2C7D), "{rf:?}");
        }
    }

    /// The tester's recordings (`REFERENCES/testers/2026-11-27_subaru_au`, git-ignored): every
    /// recording decodes, and all presses of one key report the same ID. Masked: no captured ID,
    /// payload or counter is printed.
    #[test]
    #[ignore = "reads local tester recordings kept out of git"]
    fn tester_recordings() {
        use std::collections::BTreeSet;
        let dir = std::path::Path::new("REFERENCES/testers/2026-11-27_subaru_au");
        if !dir.is_dir() {
            eprintln!("Skip: tester recordings not present");
            return;
        }
        for name in ["subaru_gt_sti", "subaru_liberty_gt", "subaru_geetee"] {
            let path = dir.join(format!("{name}.sub"));
            let text = std::fs::read_to_string(&path).unwrap();
            let pairs: Vec<LevelDuration> = text
                .lines()
                .filter(|l| l.starts_with("RAW_Data:"))
                .flat_map(|l| l[9..].split_whitespace().map(|v| v.parse::<i64>().unwrap()).collect::<Vec<_>>())
                .map(|v| LevelDuration::new(v > 0, v.unsigned_abs() as u32))
                .collect();
            let mut d = SubaruV2Decoder::new();
            let ids: BTreeSet<Option<u32>> = pairs.iter().filter_map(|p| d.feed(p.level, p.duration_us)).map(|s| s.serial).collect();
            eprintln!("{name}: {} distinct ID(s) across its presses", ids.len());
            assert_eq!(ids.len(), 1, "{name}: every press of one key should carry the same ID");
        }
    }
}
