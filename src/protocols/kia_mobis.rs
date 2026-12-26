//! Kia Mobis: the smart keys Hyundai Mobis builds for Kia and Hyundai, 2017 to 2019 boards: a
//! 104-bit Manchester frame with the press counter and the button in the clear — **decode and
//! display only**.
//!
//! **KAT's own decoder**, worked out from three recordings sent in by the user on 2026-11-16
//! (`IMPORTS/kia-hyundai/more/`: a Kia Niro, a Kia K7 and a 2019-2022 Kia Sportage QL, all 433.92 MHz, Flipper
//! preset FM476, ten presses each), and from three presses of a 2019 Hyundai Ioniq's key (Europe; Lock,
//! Unlock and Trunk) that sdebby gave the FOB Research Library in 2026-12. No reference reads the signal;
//! the name is KAT's. (FoxFW's Ford V3 takes one clipped burst of two of the Kia files for a frame of its
//! own: both frames are 104 bits long.)
//!
//! **Air format**: 2-FSK, Manchester. A burst is 16 one bits, a 16-bit word, then 72 bits. Two words
//! are known, each with a speed of its own:
//!
//! | Word | Half bit | Burst | Seen in |
//! |---|---|---|---|
//! | `6AC2` | 194.8 µs (2567 bit/s) | 40.5 ms | the three Kia keys |
//! | `AEC2` | 202.7 µs (2467 bit/s) | 42.2 ms | the Hyundai Ioniq's key |
//!
//! A press sends the burst up to three times, 135 to 170 ms apart (seen on the Kia keys).
//!
//! **FCC filings**: the K7's remote is `TQ8-FOB-4F34` (Hyundai Mobis "Fob Smart Key", five
//! buttons: lock, unlock, panic, tailgate, remote start). Its test report shows what the recording
//! does: three bursts of 41.0 ms, 167.4 ms apart, 0.38 s a press; the lower tone 40.5 kHz under
//! 433.92 MHz, 98.4 kHz of bandwidth. The filings of `TQ8-FOB-4F17` to `-4F26` show the same rhythm
//! with bursts of 41.5 to 42.0 ms, between the two lengths above, and the tones 80 kHz apart: which word
//! those keys send, they do not tell. The FCC IDs of the Niro's and the Sportage's remotes are not
//! known, and the Ioniq's is a European key.
//!
//! **Frame (72 bits behind the word)**:
//!
//! | Bits | Field | Notes |
//! |---|---|---|
//! | 0..27 | Counter | up by one with every press on all four fobs. On the Kia keys it stood at 1 to 14, on the Ioniq's at `2348F3D` to `2348F3F`: how many of the upper bits belong to it is not known |
//! | 28..31 | Button | 1 Lock, 2 Unlock, 7 Trunk, as the Ioniq's captures are named. On the Kia keys 1 and 2 were seen (two of the recordings switch after five presses) |
//! | 32..63 | Code | changes with every press; a few of its first bits stay per fob. No fob ID in the clear |
//! | 64..71 | Check | the XOR of the eight bytes before it and `C2`, the last byte of either word: from there on all bytes come to 0. It holds in all 46 frames of the recordings (30 different ones) |
//!
//! **Gate** (the check is not part of it: a frame that fails it is reported as failed): at least
//! 6 one bits, one of the words, 72 bits without one
//! Manchester violation, and the burst ending with the frame: at most 8 half bits behind it (an FM
//! receiver's noise sets in as the carrier drops, and a few of its pulses pass for half bits).
//! Either polarity of the two tones is read.
//!
//! **Pulses that are off.** A pulse may be 60 µs off. Where that finds no frame, the burst is read once
//! more with 90 µs, nearly half of a half bit: the Ioniq's Trunk press has a pulse of 306 µs for 405,
//! where the receiver lost 0.1 ms. (90 µs alone would lose frames: noise behind a burst then passes for
//! half bits of it. The Niro's recording gives up press 1 to the second reading only, press 8 to the
//! first only.)
//!
//! **Fields**: `data` = frame bits 8..71, `extra` = frame bits 0..7, `data_count_bit` = 72,
//! `counter` = the counter's low 16 bits, `button` = the button nibble, no serial, `crc_valid` = the
//! check.

use super::burst::{self, BurstReader};
use super::info::prelude::*;
use super::{DecodedSignal, ProtocolDecoder, ProtocolTiming};
use crate::radio::demodulator::LevelDuration;

pub(super) const INFO: ProtocolInfo = ProtocolInfo {
    name: NAME,
    decoder: NAME,
    aliases: &[],
    name_prefix: None,
    encoding: Coding::Manchester,
    rf: Rf::FM,
    encryption: "Rolling code (cipher unknown), counter in the clear",
    make: "Kia/Hyundai",
    category: Category::Vehicle,
    buttons: Some(buttons),
    presets: &[&FM476],
};

const NAME: &str = "Kia Mobis";
const TE: u32 = 195;
const TOL: u32 = 60;
/// For a burst that gives no frame with [TOL].
const WIDE_TOL: u32 = 90;
/// The word in front of the frame: the Kia keys', the Hyundai Ioniq's.
const WORDS: [u64; 2] = [0x6AC2, 0xAEC2];
/// The byte that ends both words; the check takes it in.
const WORD_END: u8 = 0xC2;
const MIN_ONES: usize = 6;
const DATA_BITS: usize = 72;
/// Half bits a burst may go on behind the frame (receiver noise as the carrier drops).
const MAX_SPARE: usize = 8;

/// As the Ioniq's three captures are named. The generic names do not hold here: Trunk is 7.
fn buttons(_name: &str, code: u8) -> Option<&'static str> {
    Some(match code {
        0x1 => "Lock",
        0x2 => "Unlock",
        0x7 => "Trunk",
        _ => "Other",
    })
}

/// Kia Mobis decoder: reads a burst when it is over.
pub struct KiaMobisDecoder {
    reader: BurstReader,
    /// The same with [WIDE_TOL]: asked where `reader` finds no frame.
    wide: BurstReader,
}

impl KiaMobisDecoder {
    pub fn new() -> Self {
        Self { reader: BurstReader::new(TE, TOL, 512), wide: BurstReader::new(TE, WIDE_TOL, 512) }
    }

    /// The frame of the bursts the two readers have just ended.
    fn frame(&mut self, burst: Option<Vec<bool>>, wide: Option<Vec<bool>>) -> Option<DecodedSignal> {
        if let Some(frame) = burst.and_then(|halves| read(&halves)) {
            // The other reader may still be in this burst, and would give the frame again at its end.
            self.wide.reset();
            return Some(frame);
        }
        wide.and_then(|halves| read(&halves))
    }
}

impl Default for KiaMobisDecoder {
    fn default() -> Self {
        Self::new()
    }
}

/// Whether the word's last byte and the nine bytes of the frame come to 0 when XORed.
fn check_holds(frame: &[bool]) -> bool {
    frame.chunks(8).fold(WORD_END, |x, byte| x ^ burst::number(byte) as u8) == 0
}

fn signal(frame: &[bool]) -> DecodedSignal {
    let counter = burst::number(&frame[..28]);
    DecodedSignal {
        serial: None,
        button: Some(burst::number(&frame[28..32]) as u8),
        counter: Some(counter as u16),
        crc_valid: check_holds(frame),
        data: burst::number(&frame[8..]),
        data_count_bit: DATA_BITS,
        encoder_capable: false,
        extra: Some(burst::number(&frame[..8])),
        protocol_display_name: None,
    }
}

/// The frame of a finished burst, if it is one.
fn read(halves: &[bool]) -> Option<DecodedSignal> {
    let words = WORDS.map(|w| burst::pattern(w, 16));
    for phase in 0..2 {
        for inverted in [false, true] {
            let bits = burst::bits(halves, phase, inverted);
            let Some(last) = bits.len().checked_sub(16 + DATA_BITS) else { continue };
            for at in (0..=last).rev() {
                if burst::spare(halves.len(), phase, at + 16 + DATA_BITS) > MAX_SPARE {
                    break;
                }
                if words.iter().any(|w| burst::matches(&bits, at, w)) && burst::run_before(&bits, at, true) >= MIN_ONES {
                    if let Some(frame) = burst::take(&bits, at + 16, DATA_BITS) {
                        return Some(signal(&frame));
                    }
                }
            }
        }
    }
    None
}

impl ProtocolDecoder for KiaMobisDecoder {
    fn name(&self) -> &'static str {
        NAME
    }

    fn timing(&self) -> ProtocolTiming {
        ProtocolTiming { te_short: TE, te_long: 2 * TE, te_delta: TOL, min_count_bit: DATA_BITS }
    }

    fn supported_frequencies(&self) -> &[u32] {
        super::ANY_FREQUENCY
    }

    fn reset(&mut self) {
        self.reader.reset();
        self.wide.reset();
    }

    fn feed(&mut self, level: bool, duration: u32) -> Option<DecodedSignal> {
        let (burst, wide) = (self.reader.feed(level, duration), self.wide.feed(level, duration));
        self.frame(burst, wide)
    }

    fn flush(&mut self) -> Option<DecodedSignal> {
        let (burst, wide) = (self.reader.flush(), self.wide.flush());
        self.frame(burst, wide)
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
    use super::super::f_common::test_support::*;
    use super::*;

    /// 16 ones, the Kia keys' word and a frame: counter 0x21 >> 4 = 2, button 1, as the Niro's second press.
    fn bits_of(ones: usize, frame: [u8; 9]) -> Vec<bool> {
        behind(WORDS[0], ones, frame)
    }

    fn behind(word: u64, ones: usize, frame: [u8; 9]) -> Vec<bool> {
        let mut b = vec![true; ones];
        b.extend(burst::pattern(word, 16));
        for byte in frame {
            b.extend(burst::pattern(u64::from(byte), 8));
        }
        b
    }

    const NIRO: [u8; 9] = [0x00, 0x00, 0x00, 0x21, 0x35, 0xDA, 0x9B, 0x0A, 0x9D];

    #[test]
    fn decodes_a_synthetic_burst_at_either_polarity() {
        let wire = burst::wire(&bits_of(16, NIRO), TE, 100_000);
        let got = feed_all(&mut KiaMobisDecoder::new(), &wire);
        assert_eq!(got.len(), 1, "{got:?}");
        let d = &got[0];
        assert_eq!((d.counter, d.button, d.serial), (Some(2), Some(1), None));
        assert_eq!((d.data, d.extra, d.data_count_bit), (0x0000_2135_DA9B_0A9D, Some(0), 72));
        assert!(!d.encoder_capable && d.crc_valid);
        let flipped: Vec<LevelDuration> = wire.iter().map(|p| LevelDuration::new(!p.level, p.duration_us)).collect();
        let got = feed_all(&mut KiaMobisDecoder::new(), &flipped);
        assert_eq!(got.len(), 1);
        assert_eq!(got[0].data, 0x0000_2135_DA9B_0A9D);
        // a frame that ends with a 0 bit ends HIGH: the gap is its own pulse
        let mut even = NIRO;
        even[8] = 0x9C;
        let got = feed_all(&mut KiaMobisDecoder::new(), &burst::wire(&bits_of(16, even), TE, 100_000));
        assert_eq!(got[0].data & 0xFF, 0x9C);
    }

    /// A frame of each of the three fobs holds; with one wrong bit it is reported as failed.
    #[test]
    fn the_check() {
        let k7 = [0x00, 0x00, 0x00, 0x21, 0xAE, 0x94, 0x92, 0x88, 0xC3];
        let sportage = [0x00, 0x00, 0x00, 0xE2, 0x45, 0x61, 0x8F, 0xF1, 0x7A];
        let read = |frame| feed_all(&mut KiaMobisDecoder::new(), &burst::wire(&bits_of(16, frame), TE, 100_000));
        for frame in [NIRO, k7, sportage] {
            assert!(read(frame)[0].crc_valid, "{frame:02X?}");
            for bit in 0..72 {
                let mut damaged = frame;
                damaged[bit / 8] ^= 0x80 >> (bit % 8);
                let got = read(damaged);
                assert!(got.len() == 1 && !got[0].crc_valid, "{frame:02X?}, bit {bit}");
            }
        }
    }

    #[test]
    fn the_gate() {
        let dec = |bits: &[bool]| feed_all(&mut KiaMobisDecoder::new(), &burst::wire(bits, TE, 100_000)).len();
        assert_eq!(dec(&bits_of(6, NIRO)), 1, "six ones are enough");
        assert_eq!(dec(&bits_of(5, NIRO)), 0, "five are not");
        // a wrong word
        let mut b = bits_of(16, NIRO);
        b[16 + 15] = !b[16 + 15];
        assert_eq!(dec(&b), 0);
        // five bits too many, or one too few, behind the word
        let mut long = bits_of(16, NIRO);
        long.extend([true, false, true, true, false]);
        assert_eq!(dec(&long), 0);
        let mut short = bits_of(16, NIRO);
        short.pop();
        assert_eq!(dec(&short), 0);
        // one pulse out of tolerance splits the burst
        let mut wire = burst::wire(&bits_of(16, NIRO), TE, 100_000);
        let mid = wire.len() - 20;
        wire[mid].duration_us = 700;
        assert!(feed_all(&mut KiaMobisDecoder::new(), &wire).is_empty());
        assert!(KiaMobisDecoder::new().encode(&DecodedSignal::new(0, 72), 1).is_none());
    }

    /// The Ioniq's word and speed, with the frames of its three presses in the order they were made.
    #[test]
    fn a_hyundai_ioniqs_key() {
        let presses: [([u8; 9], u8, &str); 3] = [
            ([0x23, 0x48, 0xF3, 0xD7, 0x42, 0x39, 0xDE, 0xF3, 0xDB], 7, "Trunk"),
            ([0x23, 0x48, 0xF3, 0xE1, 0x4E, 0x74, 0x3F, 0x54, 0xEA], 1, "Lock"),
            ([0x23, 0x48, 0xF3, 0xF2, 0x42, 0xF0, 0xC8, 0xD3, 0x01], 2, "Unlock"),
        ];
        for (k, (frame, button, name)) in presses.into_iter().enumerate() {
            let got = feed_all(&mut KiaMobisDecoder::new(), &burst::wire(&behind(WORDS[1], 16, frame), 203, 100_000));
            assert_eq!(got.len(), 1, "{name}");
            let d = &got[0];
            assert_eq!((d.counter, d.button, d.extra, d.crc_valid), (Some(0x8F3D + k as u16), Some(button), Some(0x23), true), "{name}");
            assert_eq!(buttons(NAME, button), Some(name));
        }
    }

    /// The Ioniq's presses as they were received: Trunk with a pulse of 306 µs for two half bits, where the receiver lost
    /// 0.1 ms; Trunk and Unlock end with a LOW half that runs into the pause.
    #[test]
    fn a_hyundai_ioniqs_captures() {
        let trunk = [
            217, 410, 202, 203, 202, 204, 201, 204, 201, 204, 202, 202, 203, 203, 203, 203, 202, 204, 202, 203, 202, 203, 202, 204, 202, 204, 203, 202,
            202, 203, 203, 202, 202, 209, 196, 407, 403, 407, 403, 210, 197, 209, 197, 406, 404, 203, 202, 407, 201, 205, 201, 204, 201, 205, 404, 407,
            200, 205, 200, 205, 404, 407, 200, 205, 202, 204, 404, 203, 203, 407, 404, 407, 200, 205, 404, 407, 200, 205, 200, 205, 404, 204, 203, 202,
            203, 203, 202, 407, 200, 205, 404, 202, 203, 202, 203, 204, 202, 407, 404, 406, 404, 203, 203, 203, 202, 407, 404, 408, 200, 205, 200, 205,
            200, 205, 404, 406, 200, 205, 200, 205, 404, 202, 203, 203, 202, 407, 200, 205, 404, 202, 203, 203, 201, 407, 405, 203, 203, 202, 203, 203,
            203, 407, 404, 202, 203, 202, 204, 202, 203, 407, 200, 205, 404, 202, 203, 202, 203, 202, 202, 412, 306, 202, 203, 406, 404, 202, 203,
        ];
        let mut wire = vec![LevelDuration::new(false, 119_303)];
        wire.extend(trunk.iter().enumerate().map(|(i, &d)| LevelDuration::new(i % 2 == 0, d)));
        wire.push(LevelDuration::new(false, 80_904));
        let got = feed_all(&mut KiaMobisDecoder::new(), &wire);
        assert_eq!(got.len(), 1);
        assert_eq!((got[0].extra, got[0].data, got[0].button, got[0].crc_valid), (Some(0x23), 0x48F3_D742_39DE_F3DB, Some(7), true));
        // 300 µs is two half bits at the furthest; 290 µs is neither one nor two, and ends the burst.
        let short = wire.iter().position(|p| p.duration_us == 306).unwrap();
        for (duration, frames) in [(300, 1), (290, 0)] {
            wire[short].duration_us = duration;
            assert_eq!(feed_all(&mut KiaMobisDecoder::new(), &wire).len(), frames, "{duration} µs");
        }
    }

    /// The three recordings of Kia keys: counters go up by one per press, the K7 and the Sportage change
    /// button half way.
    #[test]
    fn imports_recordings() {
        let dir = std::path::Path::new("IMPORTS/kia-hyundai/more");
        if !dir.is_dir() {
            eprintln!("Skip: IMPORTS not found (run from crate root)");
            return;
        }
        for (file, frames, counters, buttons) in [
            ("kia_niro_late_model_433_92_fm.sub", 13, vec![1u16, 2, 3, 4, 5, 6, 7, 8, 9, 10], vec![1u8]),
            ("kia_k7_433_92_fm.sub", 12, vec![2, 3, 4, 5, 7, 9, 10], vec![1, 2]),
            ("2019_2022_kia_sportage_ql_433_92_fm.sub", 18, vec![5, 6, 7, 8, 9, 10, 11, 12, 13, 14], vec![1, 2]),
        ] {
            let (_, wire) = sub_pulses(&dir.join(file));
            let got = feed_resetting(&mut KiaMobisDecoder::new(), &wire);
            let mut c: Vec<u16> = got.iter().map(|d| d.counter.unwrap()).collect();
            c.dedup();
            let mut b: Vec<u8> = got.iter().map(|d| d.button.unwrap()).collect();
            b.dedup();
            eprintln!("MOBIS {file}: {} frames, counters {c:?}, buttons {b:?}", got.len());
            assert!(got.iter().all(|d| d.crc_valid), "{file}");
            assert_eq!((got.len(), c, b), (frames, counters, buttons), "{file}");
            assert!(got.iter().all(|d| d.extra == Some(0) && d.data >> 40 == u64::from(d.counter.unwrap()) << 4 | u64::from(d.button.unwrap())));
        }
    }
}
