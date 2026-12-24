//! Checksums: found in frames that nobody has described, told where they stand, and worked out again for a frame that
//! was changed.
//!
//! A frame that carries a checksum is no accident: change any of its bits and the checksum changes with them. [`find`]
//! turns that round. Of a few different frames of one remote it tries every place a checksum can stand in, every stretch
//! it can be over, and every polynomial, and keeps what holds in all of them. Two frames' difference has no part of the
//! unknown starting value in it, and all differences are multiples of the polynomial: it is their greatest common divisor
//! (the way CRC RevEng finds one).

use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;

/// The most bits of a frame that are looked at: its last ones.
const MOST: usize = 224;
/// The widths a checksum can have.
const WIDTHS: [usize; 9] = [8, 16, 4, 12, 24, 32, 5, 6, 7];
/// It is over this many bits at least.
const LEAST: usize = 8;
/// A checksum is found when chance would do the same less than once in 2 to the power of this.
const SURE: f64 = 12.0;
const LIKELY: f64 = 3.0;
/// What a usual checksum over the whole frame counts for when the frames say nothing against it, and nothing for it.
const USUAL: f64 = 5.0;
/// One that has a name is that much likelier than another polynomial with other constants.
const KNOWN_BY_NAME: f64 = 5.0;
/// The most frames that are looked at.
const FRAMES: usize = 64;
/// With fewer different ones than this too much fits by chance: of 3 frames, 16 and 32 bits are found that are no checksum.
const FEWEST: usize = 4;

/// How a checksum is worked out.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    /// The remainder of a division by a polynomial (without its highest bit). With polynomial 1 it is all words
    /// XORed.
    Crc { poly: u32, init: u32, xor_out: u32 },
    /// All words of `word` bits added up, and `add`. `minus`: that taken from 0.
    Sum { word: u8, add: u32, minus: bool },
}

/// A checksum of a frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct Check {
    /// Its first bit, and how many it has (at most 32).
    pub at: usize,
    pub bits: usize,
    /// The bits it is over: `from..to`, without its own where those lie among them.
    pub from: usize,
    pub to: usize,
    /// Bits among them that it is not over: some remotes leave their number out.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub without: Option<(usize, usize)>,
    pub kind: Kind,
    /// The bytes it is over are taken last bit first, and so is the checksum itself. (A remote that sends the lowest
    /// bit of a byte first.)
    pub reflect_in: bool,
    pub reflect_out: bool,
}

/// A checksum [`find`] found.
#[derive(Debug, Clone, PartialEq)]
pub struct Found {
    pub check: Check,
    /// Chance would do the same once in 2 to the power of this.
    pub evidence: f64,
    /// In how many of the frames it holds, and how many there are.
    pub holds: usize,
    pub of: usize,
    /// The first bits of what it is over never change here: the range can begin at any bit up to this one.
    pub from_most: usize,
    /// The frames have nothing more in common than this checksum: it is not a part of a wider one.
    pub whole: bool,
}

impl Found {
    pub fn is_sure(&self) -> bool {
        self.evidence >= SURE
    }
}

fn mask(bits: usize) -> u32 {
    if bits >= 32 { u32::MAX } else { (1 << bits) - 1 }
}

fn reversed(v: u32, bits: usize) -> u32 {
    if bits == 0 { 0 } else { v.reverse_bits() >> (32 - bits) }
}

fn number(bits: impl Iterator<Item = bool>) -> u32 {
    bits.fold(0, |v, b| v << 1 | u32::from(b))
}

impl Check {
    /// Whether it is over this bit.
    pub fn is_over(&self, i: usize) -> bool {
        (self.from..self.to).contains(&i) && !(self.at..self.at + self.bits).contains(&i) && !self.without.is_some_and(|(a, z)| (a..z).contains(&i))
    }

    /// The bits it is over, in the order they go into it.
    fn data<'a>(&self, frame: &'a [bool]) -> impl Iterator<Item = bool> + 'a {
        let of: Vec<usize> = (self.from..self.to.min(frame.len())).filter(|i| self.is_over(*i)).collect();
        let back = self.reflect_in;
        let n = of.len();
        (0..n).map(move |i| {
            // Within each byte the other way round; a last byte that is not full as well.
            let k = if back { let first = i / 8 * 8; first + (n - first).min(8) - 1 - i % 8 } else { i };
            frame[of[k]]
        })
    }

    /// Whether the frame has all the bits it needs.
    fn fits(&self, frame: &[bool]) -> bool {
        (1..=32).contains(&self.bits) && self.at + self.bits <= frame.len() && self.from < self.to && self.to <= frame.len()
    }

    /// What the checksum of `frame` has to be.
    pub fn of(&self, frame: &[bool]) -> Option<u32> {
        if !self.fits(frame) {
            return None;
        }
        let w = self.bits;
        let v = match self.kind {
            Kind::Crc { poly, init, xor_out } => {
                let top = 1u32 << (w - 1);
                let crc = self.data(frame).fold(init & mask(w), |crc, bit| {
                    let out = (crc & top != 0) != bit;
                    ((crc << 1) ^ if out { poly } else { 0 }) & mask(w)
                });
                crc ^ xor_out
            }
            Kind::Sum { word, add, minus } => {
                let bits: Vec<bool> = self.data(frame).collect();
                let sum = bits.chunks(usize::from(word.max(1))).fold(add, |s, c| s.wrapping_add(number(c.iter().copied())));
                if minus { sum.wrapping_neg() } else { sum }
            }
        } & mask(w);
        Some(if self.reflect_out { reversed(v, w) } else { v })
    }

    /// What stands in the frame where the checksum belongs.
    pub fn stands(&self, frame: &[bool]) -> Option<u32> {
        self.fits(frame).then(|| number(frame[self.at..self.at + self.bits].iter().copied()))
    }

    pub fn holds(&self, frame: &[bool]) -> bool {
        self.of(frame).is_some_and(|v| Some(v) == self.stands(frame))
    }

    /// Put the right checksum into the frame. Whether it was another.
    pub fn fix(&self, frame: &mut [bool]) -> bool {
        let Some(v) = self.of(frame) else { return false };
        let changed = Some(v) != self.stands(frame);
        for i in 0..self.bits {
            frame[self.at + i] = v >> (self.bits - 1 - i) & 1 == 1;
        }
        changed
    }

    /// The frame as far as this checksum is concerned: every bit that it is over, and its own, are known.
    pub fn readable(&self, bits: &[Option<bool>]) -> Option<Vec<bool>> {
        let needed = |i: usize| self.is_over(i) || (self.at..self.at + self.bits).contains(&i);
        let whole = self.at + self.bits <= bits.len() && self.to <= bits.len() && !bits.iter().enumerate().any(|(i, b)| b.is_none() && needed(i));
        whole.then(|| bits.iter().map(|b| b.unwrap_or(false)).collect())
    }

    /// It only says the same as other bits once more: whether inverted. None: it is a checksum.
    pub fn repeats(&self) -> Option<bool> {
        let own = (self.from..self.to).filter(|i| self.is_over(*i)).count();
        match self.kind {
            Kind::Crc { poly: 1, init, xor_out } if own == self.bits && self.reflect_in == self.reflect_out => match (init ^ xor_out) & mask(self.bits) {
                0 => Some(false),
                all if all == mask(self.bits) => Some(true),
                _ => None,
            },
            _ => None,
        }
    }

    /// What kind it is, in a few words.
    pub fn name(&self) -> String {
        if let Some(name) = self.known() {
            return name.to_string();
        }
        let words = |word: usize| match word {
            4 => "half bytes".to_string(),
            8 => "bytes".to_string(),
            n => format!("words of {n} bits"),
        };
        match self.kind {
            _ if self.repeats() == Some(false) => "Repeat".into(),
            _ if self.repeats() == Some(true) => "Inverted repeat".into(),
            Kind::Crc { poly: 1, .. } if self.bits == 1 => "Parity".into(),
            Kind::Crc { poly: 1, .. } => format!("XOR of the {}", words(self.bits)),
            Kind::Crc { .. } => format!("CRC-{}", self.bits),
            Kind::Sum { word, .. } => format!("Sum of the {}", words(usize::from(word))),
        }
    }

    /// Everything there is to know to work it out by hand.
    pub fn details(&self) -> String {
        let w = self.bits.div_ceil(4);
        let mut out = match self.kind {
            _ if self.repeats().is_some() => return String::new(),
            Kind::Crc { poly: 1, init, xor_out } => match (init ^ xor_out) & mask(self.bits) {
                0 => String::new(),
                c => format!("XORed with 0x{c:0w$X}"),
            },
            Kind::Crc { poly, init, xor_out } => format!("polynomial 0x{poly:0w$X}, init 0x{init:0w$X}, XOR out 0x{xor_out:0w$X}"),
            Kind::Sum { add, minus, .. } => {
                let plus = if add == 0 { String::new() } else { format!("plus 0x{add:0w$X}") };
                if minus { format!("{plus}{}taken from 0", if add == 0 { "" } else { ", " }) } else { plus }
            }
        };
        let order = match (self.reflect_in, self.reflect_out) {
            (false, false) => "",
            (true, true) => "last bit of each byte first",
            (true, false) => "the data's bytes last bit first",
            (false, true) => "the checksum last bit first",
        };
        if !order.is_empty() {
            out += if out.is_empty() { "" } else { ", " };
            out += order;
        }
        out
    }

    /// The name of a CRC that is used elsewhere, whichever bit of a byte the remote sends first.
    pub fn known(&self) -> Option<&'static str> {
        let Kind::Crc { poly, init, xor_out } = self.kind else { return None };
        if !(self.from..self.to).filter(|i| self.is_over(*i)).count().is_multiple_of(8) && (self.reflect_in || self.reflect_out) {
            return None;
        }
        let like = |back: bool| KNOWN.iter().find(|k| k.1 == self.bits && (k.2, k.3, k.6) == (poly, init, xor_out) && (self.reflect_in != back, self.reflect_out != back) == (k.4, k.5));
        like(false).or_else(|| like(true)).map(|k| k.0)
    }
}

/// Set several checksums right: one can be over another.
pub fn fix_all(checks: &[Check], frame: &mut [bool]) {
    for _ in 0..checks.len().min(4) {
        if !checks.iter().fold(false, |changed, c| c.fix(frame) | changed) {
            return;
        }
    }
}

/// The same in a frame with places that are no bits: a checksum that is over one of those stays as it is.
pub fn fix_bits(checks: &[Check], bits: &mut [Option<bool>]) {
    for _ in 0..checks.len().min(4) {
        let mut changed = false;
        for c in checks {
            let Some(mut frame) = c.readable(bits) else { continue };
            if c.fix(&mut frame) {
                changed = true;
                bits[c.at..c.at + c.bits].iter_mut().zip(&frame[c.at..]).for_each(|(b, v)| *b = Some(*v));
            }
        }
        if !changed {
            return;
        }
    }
}

type KnownCrc = (&'static str, usize, u32, u32, bool, bool, u32);

/// CRCs with a name (width, polynomial, init, bytes and checksum last bit first, XOR out), as in the catalogue of CRC
/// RevEng.
const KNOWN: [KnownCrc; 33] = [
    ("CRC-4/ITU", 4, 0x3, 0x0, true, true, 0x0),
    ("CRC-4/Interlaken", 4, 0x3, 0xF, false, false, 0xF),
    ("CRC-8/SMBus", 8, 0x07, 0x00, false, false, 0x00),
    ("CRC-8/ITU", 8, 0x07, 0x00, false, false, 0x55),
    ("CRC-8/ROHC", 8, 0x07, 0xFF, true, true, 0x00),
    ("CRC-8/Maxim", 8, 0x31, 0x00, true, true, 0x00),
    ("CRC-8/NRSC-5", 8, 0x31, 0xFF, false, false, 0x00),
    ("CRC-8/SAE J1850", 8, 0x1D, 0xFF, false, false, 0xFF),
    ("CRC-8/GSM-A", 8, 0x1D, 0x00, false, false, 0x00),
    ("CRC-8/EBU", 8, 0x1D, 0xFF, true, true, 0x00),
    ("CRC-8/I-CODE", 8, 0x1D, 0xFD, false, false, 0x00),
    ("CRC-8/AUTOSAR", 8, 0x2F, 0xFF, false, false, 0xFF),
    ("CRC-8/OpenSafety", 8, 0x2F, 0x00, false, false, 0x00),
    ("CRC-8/DVB-S2", 8, 0xD5, 0x00, false, false, 0x00),
    ("CRC-8/CDMA2000", 8, 0x9B, 0xFF, false, false, 0x00),
    ("CRC-8/LTE", 8, 0x9B, 0x00, false, false, 0x00),
    ("CRC-8/WCDMA", 8, 0x9B, 0x00, true, true, 0x00),
    ("CRC-8/DARC", 8, 0x39, 0x00, true, true, 0x00),
    ("CRC-8/Bluetooth", 8, 0xA7, 0x00, true, true, 0x00),
    ("CRC-16/XMODEM", 16, 0x1021, 0x0000, false, false, 0x0000),
    ("CRC-16/CCITT-FALSE", 16, 0x1021, 0xFFFF, false, false, 0x0000),
    ("CRC-16/AUG-CCITT", 16, 0x1021, 0x1D0F, false, false, 0x0000),
    ("CRC-16/GENIBUS", 16, 0x1021, 0xFFFF, false, false, 0xFFFF),
    ("CRC-16/Kermit", 16, 0x1021, 0x0000, true, true, 0x0000),
    ("CRC-16/X-25", 16, 0x1021, 0xFFFF, true, true, 0xFFFF),
    ("CRC-16/ARC", 16, 0x8005, 0x0000, true, true, 0x0000),
    ("CRC-16/Modbus", 16, 0x8005, 0xFFFF, true, true, 0x0000),
    ("CRC-16/USB", 16, 0x8005, 0xFFFF, true, true, 0xFFFF),
    ("CRC-16/Buypass", 16, 0x8005, 0x0000, false, false, 0x0000),
    ("CRC-16/DNP", 16, 0x3D65, 0x0000, true, true, 0xFFFF),
    ("CRC-32", 32, 0x04C1_1DB7, 0xFFFF_FFFF, true, true, 0xFFFF_FFFF),
    ("CRC-32/BZIP2", 32, 0x04C1_1DB7, 0xFFFF_FFFF, false, false, 0xFFFF_FFFF),
    ("CRC-32/MPEG-2", 32, 0x04C1_1DB7, 0xFFFF_FFFF, false, false, 0x0000_0000),
];

/// Up to 256 bits: a frame with its first bit highest, or a polynomial whose bit `i` stands for x to the power of `i`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, PartialOrd, Ord)]
struct Wide {
    high: u128,
    low: u128,
}

impl std::ops::BitXor for Wide {
    type Output = Wide;
    fn bitxor(self, o: Wide) -> Wide {
        Wide { high: self.high ^ o.high, low: self.low ^ o.low }
    }
}

impl std::ops::BitOr for Wide {
    type Output = Wide;
    fn bitor(self, o: Wide) -> Wide {
        Wide { high: self.high | o.high, low: self.low | o.low }
    }
}

impl std::ops::BitAnd for Wide {
    type Output = Wide;
    fn bitand(self, o: Wide) -> Wide {
        Wide { high: self.high & o.high, low: self.low & o.low }
    }
}

impl std::ops::Shl<usize> for Wide {
    type Output = Wide;
    fn shl(self, n: usize) -> Wide {
        match n {
            0 => self,
            1..128 => Wide { high: self.high << n | self.low >> (128 - n), low: self.low << n },
            128 => Wide { high: self.low, low: 0 },
            129..256 => Wide { high: self.low << (n - 128), low: 0 },
            _ => Wide::default(),
        }
    }
}

impl std::ops::Shr<usize> for Wide {
    type Output = Wide;
    fn shr(self, n: usize) -> Wide {
        match n {
            0 => self,
            1..128 => Wide { high: self.high >> n, low: self.low >> n | self.high << (128 - n) },
            128 => Wide { high: 0, low: self.high },
            129..256 => Wide { high: 0, low: self.high >> (n - 128) },
            _ => Wide::default(),
        }
    }
}

impl Wide {
    fn of(frame: &[bool]) -> Self {
        frame.iter().fold(Self::default(), |v, b| {
            let mut v = v << 1;
            v.low |= u128::from(*b);
            v
        })
    }

    fn is_zero(self) -> bool {
        self.high == 0 && self.low == 0
    }

    /// The place of its highest bit, and 1.
    fn length(self) -> usize {
        if self.high != 0 { 256 - self.high.leading_zeros() as usize } else { 128 - self.low.leading_zeros() as usize }
    }

    fn has(self, bit: usize) -> bool {
        (self >> bit).low & 1 == 1
    }

    fn ones(n: usize) -> Self {
        let all = Wide { high: u128::MAX, low: u128::MAX };
        if n == 0 { Self::default() } else { all >> (256 - n) }
    }

    /// The remainder of a division by `by`, as polynomials.
    fn rest(mut self, by: Wide) -> Wide {
        let n = by.length();
        while self.length() >= n && !self.is_zero() {
            self = self ^ (by << (self.length() - n));
        }
        self
    }

    fn divided(mut self, by: Wide) -> Option<Wide> {
        let n = by.length();
        let mut out = Wide::default();
        while self.length() >= n && !self.is_zero() {
            let k = self.length() - n;
            out = out | Wide { high: 0, low: 1 } << k;
            self = self ^ (by << k);
        }
        self.is_zero().then_some(out)
    }

    fn common(mut self, mut other: Wide) -> Wide {
        while !other.is_zero() {
            (self, other) = (other, self.rest(other));
        }
        self
    }

    /// Without the factors x.
    fn odd(self) -> Wide {
        let zeros = if self.low != 0 { self.low.trailing_zeros() as usize } else if self.high != 0 { 128 + self.high.trailing_zeros() as usize } else { 0 };
        self >> zeros
    }
}

/// Frames as they are searched: all of one length, each once.
struct Search {
    long: usize,
    frames: Vec<Wide>,
    /// What tells the frames apart: differences none of which is made of the others.
    apart: Vec<Wide>,
    /// The same with the bits of every byte turned round; the bytes begin at bit 0 to 7.
    turned: [Vec<Wide>; 8],
    /// The bits that are not the same in all frames.
    varies: Wide,
    /// For each bit of the frame the differences it is in: bits with the same always change together.
    columns: Vec<u64>,
    /// Far more bits change together than chance would have it: the frame hides what it holds, or says it several times.
    tangled: bool,
}

/// The bits of each byte of a frame of `long` bits turned round, the first byte beginning at bit `phase`.
fn turn(v: Wide, long: usize, phase: usize) -> Wide {
    let mut out = Wide::default();
    let bit = |i: usize| v.has(long - 1 - i);
    for i in 0..long {
        let to = if i < phase { i } else { let k = (i - phase) / 8 * 8 + phase; k + 7 - (i - k) };
        if to < long && bit(i) {
            out = out | Wide { high: 0, low: 1 } << (long - 1 - to);
        }
    }
    out
}

/// Vectors none of which is a sum of the others, that make up all of these.
fn basis(of: impl Iterator<Item = Wide>) -> Vec<Wide> {
    let mut out: Vec<Wide> = Vec::new();
    for mut v in of {
        for b in &out {
            if v.length() == b.length() || v.has(b.length() - 1) {
                v = v ^ *b;
            }
        }
        if !v.is_zero() {
            out.push(v);
            out.sort_by_key(|v| std::cmp::Reverse(v.length()));
        }
    }
    out
}

impl Search {
    fn new(frames: &[Vec<bool>], long: usize) -> Option<Self> {
        let distinct: BTreeSet<Wide> = frames.iter().filter(|f| f.len() == long).map(|f| Wide::of(f)).collect();
        let frames: Vec<Wide> = distinct.into_iter().collect();
        let first = *frames.first()?;
        let apart = basis(frames[1..].iter().map(|f| *f ^ first));
        let turned = std::array::from_fn(|phase| apart.iter().map(|v| turn(*v, long, phase)).collect());
        let varies = apart.iter().fold(Wide::default(), |a, v| a | *v);
        let columns: Vec<u64> = (0..long).map(|i| apart.iter().fold(0, |c, v| c << 1 | u64::from(v.has(long - 1 - i)))).collect();
        let moving: Vec<u64> = columns.iter().copied().filter(|c| *c != 0).collect();
        let paired = moving.iter().filter(|c| moving.iter().filter(|o| o == c).count() > 1).count() as f64;
        let n = moving.len() as f64;
        let chance = n * (1.0 - (1.0 - 0.5f64.powi(apart.len() as i32)).powf(n - 1.0));
        let tangled = apart.len() >= 4 && paired > chance + (n / 4.0).max(6.0);
        Some(Self { long, frames, apart, turned, varies, columns, tangled })
    }

    /// How much further on or back in the frame bits change just as the `w` bits at `at` do: that is one byte XORed over
    /// several, as remotes hide what they send, or a number that is there twice. A checksum of more than one of them does
    /// not.
    fn twins(&self, at: usize, w: usize) -> Vec<isize> {
        let own: Vec<usize> = (at..at + w).filter(|&i| self.columns[i] != 0).collect();
        let long = self.long as isize;
        let like = |d: &isize| *d != 0 && own.iter().all(|&i| usize::try_from(i as isize + d).ok().and_then(|j| self.columns.get(j)) == Some(&self.columns[i]));
        if own.is_empty() { Vec::new() } else { (1 - long..long).filter(like).collect() }
    }

    /// The `w` bits at `at` are there several times, each time XORed with something else: that is no number sent twice.
    fn is_masked(&self, at: usize, w: usize) -> bool {
        let twins = self.twins(at, w);
        let word = |at: isize| usize::try_from(at).ok().filter(|a| a + w <= self.long).map(|a| self.number(self.frames[0], a, w, false));
        let same = |d: &isize| word(at as isize).zip(word(at as isize + d)).is_none_or(|(a, b)| a == b || a == b ^ mask(w));
        twins.len() > 1 && !twins.iter().all(same)
    }

    /// The bits `from..to` of a frame, the first of them highest.
    fn cut(&self, v: Wide, from: usize, to: usize) -> Wide {
        v >> (self.long - to) & Wide::ones(to - from)
    }

    /// What a CRC is over, in one piece: `from..to` without `w` bits at `at`.
    fn over(&self, v: Wide, from: usize, to: usize, at: usize, w: usize) -> Wide {
        if at >= from && at < to {
            let behind = to - at - w;
            self.cut(v, from, at) << behind | self.cut(v, at + w, to)
        } else {
            self.cut(v, from, to)
        }
    }

    fn number(&self, v: Wide, at: usize, w: usize, back: bool) -> u32 {
        let n = self.cut(v, at, at + w).low as u32;
        if back { reversed(n, w) } else { n }
    }
}

/// A stretch a checksum of `w` bits at `at` can be over.
fn stretches(long: usize, at: usize, w: usize) -> impl Iterator<Item = (usize, usize)> {
    let least = LEAST.max(w);
    let before = (0..at.saturating_sub(least - 1)).map(move |from| (from, at));
    let behind = (at + w + least..=long).map(move |to| (at + w, to));
    // All round it, to the end of the frame.
    let around = (0..at).filter(move |_| at + w < long).map(move |from| (from, long));
    before.chain(behind).chain(around)
}

/// The polynomials of degree `w` that divide `common`.
fn polynomials(common: Wide, w: usize) -> Vec<u32> {
    let g = common.odd();
    let degree = g.length().saturating_sub(1);
    if g.is_zero() || degree < w || degree - w > 8 {
        return Vec::new();
    }
    let more = degree - w;
    // What is left over has a highest and a lowest bit; those between can be anything.
    let others: Vec<u128> = match more {
        0 => vec![1],
        n => (0..1u128 << (n - 1)).map(|k| 1 << n | k << 1 | 1).collect(),
    };
    let of = |other: u128| g.divided(Wide { high: 0, low: other }).map(|p| (p.low as u64 & u64::from(mask(w))) as u32);
    let mut out: Vec<u32> = others.into_iter().filter_map(of).collect();
    out.sort_unstable();
    out.dedup();
    out
}

/// The starting value that gives a CRC of `poly` over `n` bits the constant `c`, instead of XORing it at the end.
fn as_init(poly: u32, w: usize, n: usize, c: u32) -> u32 {
    // Back through the register: a step to the left undone.
    (0..n).fold(c, |r, _| if r & 1 == 1 { (r ^ poly) >> 1 | 1 << (w - 1) } else { r >> 1 })
}

/// How unusual a starting value and a final XOR are.
fn odd_constants(poly: u32, init: u32, xor_out: u32, w: usize) -> u32 {
    let all = mask(w);
    // The checksum is over a few bits more than the frame was read with, the end of a sync word say, and a usual value
    // stands before those.
    let fronted = || {
        let step = |r: u32, bit: u32| r << 1 & all ^ if r >> (w - 1) ^ bit == 1 { poly } else { 0 };
        (1..=4).any(|n| (0..1u32 << n).any(|v| [0, all].iter().any(|start| (0..n).rev().fold(*start, |r, i| step(r, v >> i & 1)) == init)))
    };
    match (init, xor_out) {
        (0, 0) => 0,
        (i, 0) if i == all => 1,
        (0, x) if x == all => 1,
        (i, x) if i == all && x == all => 1,
        (_, x) if w >= 16 && (x == 0 || x == all) && fronted() => 3,
        _ => 6,
    }
}

/// [`find`] in the first of these sets of frames, and in the next when nothing sure is in it. The frames of a set are equally
/// long.
///
/// Then in parts of the first set: a single frame that came in damaged, where nothing tells, and no checksum holds in all of
/// them. In one of two or three parts it is not, and what is found there has to hold in four of five of the whole set.
pub fn find_in(sets: &[Vec<Vec<bool>>]) -> Vec<Found> {
    let mut first = Vec::new();
    for frames in sets {
        let found = find(frames);
        if found.iter().any(Found::is_sure) {
            return found;
        }
        if first.is_empty() {
            first = found;
        }
    }
    let Some(all) = sets.first() else { return first };
    let distinct = all.iter().collect::<BTreeSet<_>>().len();
    let parts = (distinct / FEWEST).min(3);
    for k in (0..parts).filter(|_| parts > 1) {
        let some: Vec<Vec<bool>> = all.iter().skip(k).step_by(parts).cloned().collect();
        let mut found = find(&some);
        for f in &mut found {
            (f.of, f.holds) = (all.len(), all.iter().filter(|x| f.check.holds(x)).count());
        }
        found.retain(|f| f.is_sure() && f.holds * 5 >= f.of * 4);
        if !found.is_empty() {
            return found;
        }
    }
    first
}

/// The checksums in these frames, the surest first: frames of one remote that differ, as they were sent, whole and
/// without an error. Frames of other lengths than most are passed over.
pub fn find(frames: &[Vec<bool>]) -> Vec<Found> {
    let mut lengths: Vec<usize> = frames.iter().map(Vec::len).collect();
    lengths.sort_unstable();
    let Some(&long) = lengths.iter().max_by_key(|l| lengths.iter().filter(|k| k == l).count()) else { return Vec::new() };
    let cut = long.saturating_sub(MOST);
    let mut some: Vec<Vec<bool>> = frames.iter().filter(|f| f.len() == long).map(|f| f[cut..].to_vec()).collect();
    some.sort();
    some.dedup();
    let every = some.len().div_ceil(FRAMES);
    let some: Vec<Vec<bool>> = some.into_iter().step_by(every.max(1)).collect();
    let Some(search) = Search::new(&some, long - cut).filter(|s| s.frames.len() >= FEWEST) else { return Vec::new() };

    let mut hits: Vec<Found> = Vec::new();
    std::thread::scope(|scope| {
        let of = |w: usize| {
            let (search, some) = (&search, &some);
            move || {
                let mut out = crcs(search, some, w);
                out.extend(sums(search, some, w));
                // Only where nothing simpler does.
                if matches!(w, 8 | 16) && !out.iter().any(Found::is_sure) {
                    out.extend(with_a_gap(search, some, w));
                }
                out
            }
        };
        let running: Vec<_> = WIDTHS.iter().map(|&w| scope.spawn(of(w))).collect();
        for r in running {
            hits.extend(r.join().unwrap_or_default());
        }
    });
    // With bits behind it that are always 0 a checksum holds as well a little further on: what speaks for one of these
    // places speaks for all.
    let like = |a: &Check, b: &Check| (a.bits, a.kind, a.reflect_in, a.reflect_out, a.at + b.to) == (b.bits, b.kind, b.reflect_in, b.reflect_out, b.at + a.to) && a.at.abs_diff(b.at) <= 8;
    let evidence: Vec<f64> = hits.iter().map(|h| hits.iter().filter(|o| like(&h.check, &o.check)).map(|o| o.evidence).fold(h.evidence, f64::max)).collect();
    hits.iter_mut().zip(evidence).for_each(|(h, e)| h.evidence = e);
    // The surest first; where its own bits do change. Of two that say the same, the one behind what it is over, over the
    // most, with the usual constants.
    let order = |f: &Found| {
        let c = &f.check;
        let place = if c.to == c.at { 0 } else if c.from == c.at + c.bits { 1 } else { 2 };
        let constants = match c.kind {
            Kind::Crc { poly, init, xor_out } => odd_constants(poly, init, xor_out, c.bits),
            Kind::Sum { add, minus, .. } => if add == 0 { u32::from(minus) } else { 4 },
        };
        let still = (c.at..c.at + c.bits).filter(|&i| search.columns[i] == 0).count() as f64;
        // (Of words that are XORed any can have bits that never change.)
        let odd = if matches!(c.kind, Kind::Crc { poly, .. } if poly != 1) { 3.0 * still } else { 0.0 };
        (-((f.evidence.min(30.0) - odd) as i64), place + constants, still as usize, usize::from(c.reflect_in) + usize::from(c.reflect_out), std::cmp::Reverse((c.bits, c.at)))
    };
    if hits.iter().any(|h| h.whole && h.is_sure()) {
        hits.retain(|h| h.whole);
    }
    hits.sort_by_key(order);
    let mut out: Vec<Found> = Vec::new();
    for h in hits {
        let own = h.check.at..h.check.at + h.check.bits;
        let apart = |o: &Found| own.end <= o.check.at || own.start >= o.check.at + o.check.bits;
        // Turned round it holds as well: XORed words are all alike. The first of them is the checksum.
        let over = |a: &Check, b: &Check| a.from < b.at + b.bits && b.at < a.to;
        let mirrored = |o: &Found| over(&h.check, &o.check) && over(&o.check, &h.check) && matches!(h.check.kind, Kind::Crc { poly: 1, .. } | Kind::Sum { .. });
        if out.len() < 4 && out.iter().all(|o| apart(o) && !mirrored(o)) && !follows(&search, &h.check, &out, &some[0]) {
            out.push(h);
        }
    }
    // (Some frames can be damaged where that cannot be seen.)
    let holds = |f: &Found| frames.iter().filter(|x| x.len() == long && f.check.holds(&x[cut..])).count() * 10 >= frames.iter().filter(|x| x.len() == long).count() * 9;
    out.retain(holds);
    for f in &mut out {
        for place in [&mut f.check.at, &mut f.check.from, &mut f.check.to, &mut f.from_most] {
            *place += cut;
        }
        f.check.without = f.check.without.map(|(a, z)| (a + cut, z + cut));
        f.of = frames.len();
        f.holds = frames.iter().filter(|x| f.check.holds(x)).count();
    }
    out
}

/// Whether a checksum holds in every frame in which the others do, whatever the bits are that change: it says the same as
/// they do.
fn follows(s: &Search, check: &Check, others: &[Found], frame: &[bool]) -> bool {
    // Words that are XORed are the remainder of a division by x^n + 1, and so by each of its factors too.
    let factor = |o: &Found| match (o.check.kind, check.kind) {
        (Kind::Crc { poly: 1, .. }, Kind::Crc { poly, .. }) => {
            let x = |n: usize| Wide { high: 0, low: 1 } << n;
            (x(o.check.bits) | x(0)).rest(x(check.bits) | Wide { high: 0, low: u128::from(poly) }).is_zero() && check.from < o.check.at + o.check.bits && o.check.from < check.to
        }
        _ => false,
    };
    if others.iter().any(factor) {
        return true;
    }
    let others: Vec<Check> = others.iter().map(|o| o.check).collect();
    let mut seed = 0x9E37_79B9_7F4A_7C15u64;
    !others.is_empty()
        && (0..24).all(|_| {
            let mut other = frame.to_vec();
            for i in (0..s.long).filter(|i| s.columns[*i] != 0) {
                seed = seed.wrapping_mul(0x5851_F42D_4C95_7F2D).wrapping_add(0x1405_7B7E_F767_814F);
                other[i] ^= seed >> 63 == 1;
            }
            fix_all(&others, &mut other);
            check.holds(&other)
        })
}

/// So many places, stretches and orders are tried (as a power of 2).
fn tried(long: usize) -> f64 {
    (long as f64 * long as f64 * 4.0).log2()
}

/// CRCs behind what they are over that leave out a part which never changes: from the first bit that changes on, without so
/// many of the bits that are the same in all frames.
fn with_a_gap(s: &Search, frames: &[Vec<bool>], w: usize) -> Vec<Found> {
    let mut out: Vec<Found> = Vec::new();
    let moves = |i: usize| s.columns[i] != 0;
    let Some(from) = (0..s.long).find(|&i| moves(i)) else { return out };
    for at in (from + LEAST..=s.long.saturating_sub(w)).filter(|&at| (at..at + w).any(moves)) {
        let mut a = from;
        while a < at {
            if moves(a) {
                a += 1;
                continue;
            }
            let still = (a..at).take_while(|&i| !moves(i)).count();
            // (What is left out up to the checksum itself is the end of what it is over.)
            for gap in (8..=still).step_by(4).filter(|_| a + still < at) {
                let data = |v: Wide| s.cut(v, from, a) << (at - a - gap) | s.cut(v, a + gap, at);
                let common = s.apart.iter().fold(Wide::default(), |c, v| c.common(data(*v) << w | s.cut(*v, at, at + w)));
                let rank = basis(s.apart.iter().map(|v| data(*v))).len();
                let found = if rank < 2 || at - from - gap < w + w / 2 || common.odd().length() != w + 1 { Vec::new() } else { polynomials(common, w) };
                let evidence = w as f64 * rank as f64 - (w as f64 - 1.0) - tried(s.long) - 4.0;
                for poly in found {
                    let check = Check { at, bits: w, from, to: at, without: Some((a, a + gap)), kind: Kind::Crc { poly, init: 0, xor_out: 0 }, reflect_in: false, reflect_out: false };
                    out.extend(settle(s, frames, check, evidence));
                }
            }
            a += still;
        }
    }
    out
}

fn crcs(s: &Search, frames: &[Vec<bool>], w: usize) -> Vec<Found> {
    let mut out: Vec<Found> = Vec::new();
    let varies = |from: usize, to: usize| !s.cut(s.varies, from, to).is_zero();
    for at in 0..=s.long.saturating_sub(w) {
        if s.long < w + LEAST || !varies(at, at + w) {
            continue;
        }
        for (from, to) in stretches(s.long, at, w) {
            // Bits that never change are in no difference: beginning at one is the same as beginning behind it.
            let still = !s.varies.has(s.long - 1 - from);
            let inside = (from..to).contains(&at);
            if !(varies(from, if inside { at } else { to }) || inside && varies(at + w, to)) {
                continue;
            }
            let bytes = (to - from - if inside { w } else { 0 }).is_multiple_of(8) && !(inside && (!w.is_multiple_of(8) || !(at - from).is_multiple_of(8)));
            for (back_in, back_out) in [(false, false), (true, true), (true, false), (false, true)] {
                if back_in && !bytes || !back_in && still && from != at + w {
                    continue;
                }
                let of = if back_in { &s.turned[from % 8] } else { &s.apart };
                let line = |k: usize| s.over(of[k], from, to, at, w) << w | Wide { high: 0, low: u128::from(s.number(s.apart[k], at, w, back_out)) };
                let mut common = Wide::default();
                let mut alive = true;
                for k in 0..s.apart.len() {
                    common = common.common(line(k));
                    // A constant term is all they have in common.
                    if !common.is_zero() && common.odd().length() <= w {
                        alive = false;
                        break;
                    }
                }
                if !alive || common.is_zero() {
                    continue;
                }
                let rank = basis(of.iter().map(|v| s.over(*v, from, to, at, w))).len() as f64;
                // In so many frames bits that have nothing to do with each other are seen to: what they have in common
                // without a checksum can be all there is.
                let moving = (from..to).filter(|i| !(at..at + w).contains(i) && s.columns[*i] != 0).count() as f64;
                let common_ground = if s.frames.len() as f64 > moving + 4.0 { 4.0 * (moving - rank).max(0.0) } else { 0.0 };
                let whole = common.odd().length() == w + 1;
                // So few bits that each has a bit of its own: that is a way to write them, and no checksum.
                let few = basis(of.iter().map(|v| s.over(*v, from, to, at, w))).len() < 2 || to - from - if inside { w } else { 0 } < w + w / 2;
                if few && common.odd() != (Wide { high: 0, low: 1 } << w ^ Wide { high: 0, low: 1 }) {
                    continue;
                }
                let found = polynomials(common, w);
                // Each difference that fits says w bits; that many polynomials, places and orders were tried. What more
                // than one polynomial fits is said by none.
                let evidence = w as f64 * rank - (w as f64 - 1.0) - tried(s.long) - (found.len().max(1) as f64).log2() * 2.0 - common_ground;
                if evidence < LIKELY {
                    continue;
                }
                for poly in found {
                    if let Some(f) = settle(s, frames, Check { at, bits: w, from, to, without: None, kind: Kind::Crc { poly, init: 0, xor_out: 0 }, reflect_in: back_in, reflect_out: back_out }, evidence) {
                        out.push(Found { whole, ..f });
                    }
                }
            }
        }
    }
    out
}

/// The CRC with its constants, and the place it most likely begins: the bits before that never change say nothing of it.
fn settle(s: &Search, frames: &[Vec<bool>], check: Check, evidence: f64) -> Option<Found> {
    let Kind::Crc { poly, .. } = check.kind else { return None };
    let w = check.bits;
    let first = frames.first()?;
    // Back to the last bit that does change.
    let least = (0..check.from).rev().find(|&i| s.varies.has(s.long - 1 - i) && !(check.at..check.at + w).contains(&i)).map_or(0, |i| i + 1);
    let places: Vec<usize> = if check.from >= check.at + w {
        // Behind the checksum it begins where that ends, or, if nothing before it ever changes, there as well.
        let before = check.to == s.long && check.at > 0 && s.cut(s.varies, 0, check.at).is_zero();
        std::iter::once(check.from).chain((0..check.at).filter(|_| before)).collect()
    } else {
        (least..=check.from).collect()
    };
    let mut best: Option<(u32, Check)> = None;
    for from in places {
        let moved = Check { from, ..check };
        if moved.reflect_in && !check.from.abs_diff(from).is_multiple_of(8) {
            continue;
        }
        let Some(c) = moved.of(first).zip(moved.stands(first)).map(|(a, b)| a ^ b) else { continue };
        let c = if check.reflect_out { reversed(c, w) } else { c };
        let n = moved.data(first).count();
        for xor_out in [0, mask(w), c] {
            let init = as_init(poly, w, n, c ^ xor_out);
            // Whole bytes from the frame's first bit are the likeliest; then anything that begins with a byte.
            let begins = match from {
                0 => 0,
                _ if n.is_multiple_of(8) => 1,
                _ => 3,
            };
            let cost = odd_constants(poly, init, xor_out, w) + begins;
            if best.as_ref().is_none_or(|b| cost < b.0) {
                best = Some((cost, Check { kind: Kind::Crc { poly, init, xor_out }, ..moved }));
            }
        }
    }
    let (_, check) = best?;
    if !frames.iter().all(|f| check.holds(f)) {
        return None;
    }
    let from_most = check.from.max(first_change(s, check.from, check.to));
    // The bits that say anything of it. Where they are few it can be a way to write them as well: a word that is
    // another with some bits turned over, or one bit made of its neighbours.
    let own = (from_most..check.to).filter(|i| check.is_over(*i)).count();
    let plain = match check.kind {
        Kind::Crc { poly, init, xor_out } => odd_constants(poly, init, xor_out, w) < 2,
        Kind::Sum { .. } => true,
    };
    // XORed words with a constant of their own: rather two things that hold the same than a checksum, above all in front.
    let evidence = match (poly, plain, check.to == check.at) {
        (1, false, true) => evidence - 6.0,
        (1, false, false) => evidence - 16.0,
        _ => evidence,
    };
    let evidence = match own {
        n if n <= w && !plain => return None,
        n if n <= w && check.repeats().is_none() => evidence - 10.0,
        n if n < 2 * w && poly != 1 => evidence - 14.0,
        _ => evidence,
    };
    // Few remotes have checksums of these widths.
    let evidence = if matches!(w, 4 | 8 | 16 | 32) { evidence } else { evidence - 12.0 };
    let evidence = if check.known().is_some() { evidence + KNOWN_BY_NAME } else { evidence };
    // Where bits change together anyway, what holds with constants of its own says little.
    let evidence = if s.tangled && !(plain && w >= 8) { evidence - 24.0 } else { evidence };
    let evidence = match check.repeats() {
        Some(_) if s.is_masked(check.at, w) => return None,
        None if !s.twins(check.at, w).is_empty() => unproven(s, &check, plain)?,
        _ => evidence,
    };
    (evidence >= LIKELY).then_some(Found { from_most, check, evidence, holds: 0, of: 0, whole: true })
}

/// The bits of a checksum only follow others: that says nothing of what else it is over. A usual one, over the whole frame,
/// is worth a try.
fn unproven(s: &Search, check: &Check, plain: bool) -> Option<f64> {
    (plain && check.bits >= 8 && check.from == 0 && check.to == check.at && check.at + check.bits == s.long).then_some(USUAL)
}

/// The first bit from `from` on that is not the same in all frames.
fn first_change(s: &Search, from: usize, to: usize) -> usize {
    (from..to).find(|&i| s.varies.has(s.long - 1 - i)).unwrap_or(from)
}

fn sums(s: &Search, frames: &[Vec<bool>], w: usize) -> Vec<Found> {
    // Words as wide as the sum; bytes in a sum of 16 bits, half bytes in one of 8.
    let words: &[usize] = match w {
        4 => &[4],
        8 => &[8, 4],
        16 => &[8, 16],
        _ => return Vec::new(),
    };
    let mut out: Vec<Found> = Vec::new();
    let varies = |from: usize, to: usize| !s.cut(s.varies, from, to).is_zero();
    for at in 0..=s.long.saturating_sub(w) {
        if s.long < w + LEAST || !varies(at, at + w) {
            continue;
        }
        for (from, to) in stretches(s.long, at, w) {
            let inside = (from..to).contains(&at);
            let n = to - from - if inside { w } else { 0 };
            if n == 0 {
                continue;
            }
            for &word in words.iter().filter(|k| n.is_multiple_of(**k) && (!inside || (at - from).is_multiple_of(**k))) {
                for (reflect_in, reflect_out) in [(false, false), (true, true)] {
                    if reflect_in && !n.is_multiple_of(8) {
                        continue;
                    }
                    for minus in [false, true] {
                        let base = Check { at, bits: w, from, to, without: None, kind: Kind::Sum { word: word as u8, add: 0, minus }, reflect_in, reflect_out };
                        // What has to be added is the same in every frame.
                        let need = |f: &Vec<bool>| {
                            let turn = |v: u32| if reflect_out { reversed(v, w) } else { v };
                            let (is, should) = (turn(base.stands(f)?), turn(base.of(f)?));
                            Some(if minus { should.wrapping_sub(is) } else { is.wrapping_sub(should) } & mask(w))
                        };
                        let Some(add) = need(&frames[0]) else { continue };
                        if frames[1..].iter().any(|f| need(f) != Some(add)) {
                            continue;
                        }
                        // Different sums say something, each of them once.
                        let different: BTreeSet<Option<u32>> = frames.iter().map(|f| base.of(f)).collect();
                        let evidence = w as f64 * (different.len() as f64 - 1.0) - tried(s.long) - 2.0;
                        // Of one number that changes it is that number with something added, or a checksum: who knows.
                        let numbers: BTreeSet<usize> = (from..to).filter(|i| !(at..at + w).contains(i)).enumerate().filter(|(_, i)| s.columns[*i] != 0).map(|(k, _)| k / word).collect();
                        let evidence = if numbers.len() < 2 || !s.twins(at, w).is_empty() {
                            match unproven(s, &base, add == 0) {
                                Some(e) => e,
                                None => continue,
                            }
                        } else {
                            evidence
                        };
                        if evidence < LIKELY {
                            continue;
                        }
                        let kind = Kind::Sum { word: word as u8, add, minus };
                        out.push(Found { check: Check { kind, ..base }, evidence, holds: 0, of: 0, from_most: first_change(s, from, to), whole: true });
                    }
                }
            }
        }
    }
    // Words that never change can be in it or not: the longest stretch that needs nothing added, else the longest.
    out.sort_by_key(|f| {
        let Kind::Sum { add, minus, .. } = f.check.kind else { return (9, false, 0) };
        (u32::from(add != 0), minus, f.check.from)
    });
    let mut kept: Vec<Found> = Vec::new();
    for f in out {
        if kept.iter().all(|k| (k.check.at, k.check.to, k.from_most) != (f.check.at, f.check.to, f.from_most)) {
            kept.push(f);
        }
    }
    kept
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bits(v: u128, n: usize) -> Vec<bool> {
        (0..n).rev().map(|i| v >> i & 1 == 1).collect()
    }

    /// Numbers as good as random.
    fn random(seed: u64) -> impl FnMut() -> u64 {
        let mut x = seed;
        move || {
            x = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let z = (x ^ x >> 30).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            let z = (z ^ z >> 27).wrapping_mul(0x94D0_49BB_1331_11EB);
            z ^ z >> 31
        }
    }

    /// The catalogue's own test: every CRC over the nine letters "123456789".
    #[test]
    fn crcs_with_a_name_are_right() {
        let expected = [
            0x7, 0xB, 0xF4, 0xA1, 0xD0, 0xA1, 0xF7, 0x4B, 0x37, 0x97, 0x7E, 0xDF, 0x3E, 0xBC, 0xDA, 0xEA, 0x25, 0x15, 0x26, 0x31C3, 0x29B1, 0xE5CC, 0xD64E, 0x2189, 0x906E, 0xBB3D, 0x4B37, 0xB4C8, 0xFEE8, 0xEA82,
            0xCBF4_3926, 0xFC89_1918, 0x0376_E6E7,
        ];
        let text: Vec<bool> = b"123456789".iter().flat_map(|c| bits(u128::from(*c), 8)).collect();
        for ((name, w, poly, init, reflect_in, reflect_out, xor_out), want) in KNOWN.into_iter().zip(expected) {
            let mut frame = text.clone();
            frame.extend(vec![false; w]);
            // The frame is written highest bit first here, so a checksum taken last bit first is turned back.
            let c = Check { at: 72, bits: w, from: 0, to: 72, without: None, kind: Kind::Crc { poly, init, xor_out }, reflect_in, reflect_out };
            assert_eq!(c.of(&frame), Some(want), "{name}");
            assert_eq!(c.known(), Some(name));
            // Sent the other way round, lowest bit first, it is the same one.
            assert_eq!(Check { reflect_in: !reflect_in, reflect_out: !reflect_out, ..c }.known().map(|n| n.split('/').next()), Some(name.split('/').next()), "{name}");
            assert!(c.fix(&mut frame) && c.holds(&frame) && !c.fix(&mut frame));
        }
    }

    /// One frame in fifteen that came in damaged, where nothing tells, hides a checksum from [`find`] and not from [`find_in`].
    /// What is no checksum is none in a part of the frames either, and three frames are too few for any.
    #[test]
    fn a_damaged_frame_does_not_hide_the_checksum() {
        let mut next = random(7);
        let crc = Check { at: 48, bits: 8, from: 0, to: 48, without: None, kind: Kind::Crc { poly: 0x2F, init: 0, xor_out: 0 }, reflect_in: false, reflect_out: false };
        let mut frames: Vec<Vec<bool>> = (0..15).map(|_| bits(u128::from(next() >> 16) << 8, 56)).collect();
        frames.iter_mut().for_each(|f| assert!(crc.fix(f) || crc.holds(f)));
        assert!(find(&frames)[0].is_sure());
        frames[4][20] ^= true;
        assert!(!find(&frames).iter().any(Found::is_sure));
        let found = find_in(&[frames.clone()]);
        assert_eq!((found[0].check, found[0].holds, found[0].of), (crc, 14, 15));
        let noise: Vec<Vec<bool>> = (0..15).map(|_| bits(u128::from(next()), 56)).collect();
        assert!(!find_in(&[noise]).iter().any(Found::is_sure));
        assert!(find_in(&[frames[..3].to_vec()]).is_empty());
    }

    #[test]
    fn polynomials_divide_and_have_common_factors() {
        let p = |v: u128| Wide { high: 0, low: v };
        let times = |a: u128, b: u128| (0..64).filter(|i| b >> i & 1 == 1).fold(Wide::default(), |s, i| s ^ (p(a) << i));
        let (a, b, c) = (0x1_07, 0x9D5, 0x35B);
        assert_eq!(times(a, b).common(times(a, c)).divided(p(a)).map(|r| r.is_zero()), Some(false));
        assert_eq!(times(a, b).rest(p(a)), Wide::default());
        assert_eq!(times(a, b).divided(p(b)), Some(p(a)));
        assert_eq!((p(1) << 200).length(), 201);
        assert_eq!(((p(0xF0F) << 140) >> 133).low, 0xF0F << 7);
        assert_eq!(Wide::ones(130), Wide { high: 3, low: u128::MAX });
        assert_eq!(turn(Wide::of(&bits(0b1010_0000_1100_0001, 16)), 16, 0), Wide::of(&bits(0b0000_0101_1000_0011, 16)));
        assert_eq!(turn(Wide::of(&bits(0b11_1000_0000, 10)), 10, 2), Wide::of(&bits(0b11_0000_0001, 10)));
    }

    /// A remote's frames: a number, a button, a counter and something that changes without a pattern.
    fn frames(count: usize, seed: u64) -> Vec<Vec<bool>> {
        let mut next = random(seed);
        let id = next();
        (0..count as u64)
            .map(|i| {
                let mut f = bits(u128::from(id & 0xFFFF_FFFF), 32);
                f.extend(bits(1 << (next() % 4), 4));
                f.extend(bits(u128::from(0x3F0 + i), 12));
                f.extend(bits(u128::from(next() & 0xFFFF), 16));
                f
            })
            .collect()
    }

    /// Every width, at the end, at the beginning and in the middle, in each order of the bits.
    #[test]
    fn checksums_are_found_where_they_stand() {
        let crc = |poly: u32, init: u32, xor_out: u32| Kind::Crc { poly, init, xor_out };
        let cases = [
            ("CRC-8/SMBus", 8, crc(0x07, 0, 0), false, false),
            ("CRC-8/Maxim", 8, crc(0x31, 0, 0), true, true),
            ("CRC-8/SAE J1850", 8, crc(0x1D, 0xFF, 0xFF), false, false),
            ("CRC-8", 8, crc(0x7F, 0, 0), false, false),
            ("CRC-16/CCITT-FALSE", 16, crc(0x1021, 0xFFFF, 0), false, false),
            ("CRC-16/Modbus", 16, crc(0x8005, 0xFFFF, 0), true, true),
            ("CRC-4", 4, crc(0x9, 0, 0), false, false),
            ("XOR of the bytes", 8, crc(1, 0, 0), false, false),
            ("XOR of the half bytes", 4, crc(1, 0, 0), false, false),
            ("Sum of the bytes", 8, Kind::Sum { word: 8, add: 0, minus: false }, false, false),
            ("Sum of the bytes", 8, Kind::Sum { word: 8, add: 0x5A, minus: true }, true, true),
            ("Sum of the half bytes", 4, Kind::Sum { word: 4, add: 0, minus: false }, false, false),
            ("Sum of the half bytes", 8, Kind::Sum { word: 4, add: 0, minus: false }, false, false),
        ];
        for (name, w, kind, reflect_in, reflect_out) in cases {
            for at in [64, 0, 32] {
                let data = frames(14, 7 + at as u64);
                let made: Vec<Vec<bool>> = data
                    .iter()
                    .map(|f| {
                        let mut f = f.clone();
                        f.splice(at..at, vec![false; w]);
                        let (from, to) = match at {
                            64 => (0, 64),
                            0 => (w, 64 + w),
                            _ => (0, 64 + w),
                        };
                        Check { at, bits: w, from, to, without: None, kind, reflect_in, reflect_out }.fix(&mut f);
                        f
                    })
                    .collect();
                let found = find(&made);
                let best = found.first().unwrap_or_else(|| panic!("{name} at {at} is not found"));
                // Of words that are XORed any one is the XOR of the others, and so it is with words that add up to one
                // number: which of them is the checksum cannot be told, and the last one is taken.
                let at = if matches!(kind, Kind::Crc { poly: 1, .. } | Kind::Sum { minus: true, .. }) && at != 64 {
                    assert!(best.is_sure() && best.check.name() == name && best.holds == 14, "{name} at {at}: {found:?}");
                    continue;
                } else {
                    at
                };
                assert_eq!((best.check.at, best.check.bits, best.holds, best.of), (at, w, 14, 14), "{name} at {at}: {found:?}");
                assert!(best.is_sure() && best.check.name() == name, "{name} at {at}: {} {found:?}", best.check.name());
                // A frame that is changed where the frames differ gets the right one.
                for bit in [33 + if at < 33 { w } else { 0 }, 50 + if at < 50 { w } else { 0 }] {
                    let mut f = made[3].clone();
                    f[bit] = !f[bit];
                    assert!(best.check.fix(&mut f));
                    let mut want = data[3].clone();
                    let place = bit - if at < bit { w } else { 0 };
                    want[place] = !want[place];
                    want.splice(at..at, vec![false; w]);
                    let (from, to) = match at {
                        64 => (0, 64),
                        0 => (w, 64 + w),
                        _ => (0, 64 + w),
                    };
                    Check { at, bits: w, from, to, without: None, kind, reflect_in, reflect_out }.fix(&mut want);
                    assert_eq!(f, want, "{name} at {at}, bit {bit}");
                }
            }
        }
    }

    /// Where the number of the remote never changes, the usual starting values tell where the checksum begins.
    #[test]
    fn what_never_changes_is_in_it_when_the_constants_say_so() {
        let c = Check { at: 64, bits: 8, from: 0, to: 64, without: None, kind: Kind::Crc { poly: 0x31, init: 0xFF, xor_out: 0 }, reflect_in: false, reflect_out: false };
        let mut all = frames(12, 99);
        for f in &mut all {
            f.extend(vec![false; 8]);
            c.fix(f);
        }
        let found = find(&all);
        assert_eq!(found[0].check, c);
        assert!(found[0].from_most >= 32, "{found:?}");
        assert!(found[0].check.known() == Some("CRC-8/NRSC-5") && found[0].check.details().contains("0x31"));
    }

    /// Four zeros end the frame (Suzuki V0): the checksum is where its bits change, not where the frame ends.
    #[test]
    fn zeros_behind_a_checksum_do_not_move_it() {
        for kind in [Kind::Crc { poly: 0x7F, init: 0, xor_out: 0 }, Kind::Crc { poly: 1, init: 0, xor_out: 0 }] {
            let c = Check { at: 64, bits: 8, from: 0, to: 64, without: None, kind, reflect_in: false, reflect_out: false };
            for zeros in [1, 4, 7] {
                let made: Vec<Vec<bool>> = frames(14, 60 + zeros as u64).into_iter().map(|mut f| {
                    f.extend(vec![false; 8 + zeros]);
                    c.fix(&mut f);
                    f
                }).collect();
                let found = find(&made);
                assert!(found[0].is_sure() && (found[0].check.at, found[0].check.bits, found[0].check.kind) == (64, 8, kind), "{found:?}");
            }
        }
    }

    /// Ten presses of a Mazda V1 remote (mazda/mazda_key3_10x_trunk.sub), with the last bit of the sync before them: 1, 0 and
    /// 46 bits, a CRC-16 and a stop bit. By chance the first bit of the CRC is the same in all ten, so that it could as
    /// well end with the stop bit; the starting value says where it is.
    #[test]
    fn a_stop_bit_behind_a_checksum_does_not_move_it() {
        let made: Vec<Vec<bool>> = [
            0x130A_6F39_1991_D6D1, 0x130B_4F28_8AB3_7605, 0x130A_6EBD_1995_077B, 0x130B_0EA8_8EF7_91F3, 0x130A_6F39_1999_57D9,
            0x130B_CF20_823B_9BB5, 0x130A_6EBD_199D_8673, 0x130B_8EA0_867F_7C43, 0x130A_7729_39A1_3B63, 0x130A_5729_1983_0EEB,
        ].into_iter().map(|v: u64| bits(u128::from(v), 64)).collect();
        assert!([48, 64].iter().all(|n| made.iter().all(|f| f[n - 1])));
        let found = find(&made);
        assert!(found[0].is_sure() && (found[0].check.at, found[0].check.bits, found[0].check.to) == (47, 16, 47), "{found:?}");
        assert!(matches!(found[0].check.kind, Kind::Crc { poly: 0x1021, init: 0x1021, xor_out: 0 }), "{found:?}");
    }

    #[test]
    fn no_checksum_is_found_in_frames_without_one() {
        let mut wrong = 0;
        for seed in 0..60 {
            let mut next = random(1_000 + seed);
            // Encrypted, as those of a rolling code: nothing to be seen in them.
            let all: Vec<Vec<bool>> = (0..10).map(|_| bits(u128::from(next()) << 16 | u128::from(next() & 0xFFFF), 80)).collect();
            wrong += find(&all).iter().filter(|f| f.is_sure()).count();
        }
        assert!(wrong <= 1, "{wrong}");
        // Too few to tell, or none.
        assert!(find(&frames(2, 5)).is_empty() && find(&[]).is_empty() && find(&vec![vec![true; 40]; 9]).is_empty());
    }

    /// A counter, the number of the remote, a button, and a CRC over the first and the last of them: as Hondas have it.
    #[test]
    fn a_crc_that_leaves_out_the_number_of_the_remote() {
        let c = Check { at: 52, bits: 8, from: 0, to: 52, without: Some((16, 44)), kind: Kind::Crc { poly: 0x21, init: 0, xor_out: 0 }, reflect_in: false, reflect_out: false };
        for seed in 0..6 {
            let mut next = random(40 + seed);
            let id = next() & 0xFF_FFFF;
            let made: Vec<Vec<bool>> = (0..15u64).map(|i| {
                let mut f = bits(u128::from(((next() >> 60 << 12) + 0x3A7 + i) << 36 | id << 12 | 0x5 << 8 | (3 + next() % 2) << 4 | 0x3), 52);
                f.extend(vec![false; 8]);
                c.fix(&mut f);
                f
            }).collect();
            let found = find(&made);
            let best = found.first().expect("it is not found");
            assert!(best.is_sure() && best.check.holds(&made[0]) && matches!(best.check.kind, Kind::Crc { poly: 0x21, .. }) && best.check.without.is_some(), "{found:?}");
            // Whatever the button and the counter are.
            let mut f = made[3].clone();
            (f[9], f[45], f[46]) = (!f[9], !f[45], !f[46]);
            let mut want = f.clone();
            c.fix(&mut want);
            best.check.fix(&mut f);
            assert_eq!(f, want);
        }
    }

    /// One byte XORed over several hides them, and makes them change together. That is no checksum, however often it holds.
    #[test]
    fn a_mask_over_several_bytes_is_no_checksum() {
        for seed in 0..12 {
            let mut next = random(500 + seed);
            let id = next();
            let made: Vec<Vec<bool>> = (0..12u64).map(|i| {
                let mask = next() & 0xFF;
                let front = (0..5).fold(0u128, |v, k| v << 8 | u128::from((id >> (8 * k) & 0xFF) ^ mask));
                bits(0x55 << 72 | front << 32 | u128::from((0x31F0 + i) << 16 | next() & 0xFFFF), 80)
            }).collect();
            let sure: Vec<Found> = find(&made).into_iter().filter(Found::is_sure).collect();
            assert!(sure.is_empty(), "{sure:?}");
        }
    }

    /// With a button that changes and nothing else, a checksum over the whole frame only looks like a second button.
    #[test]
    fn a_checksum_that_only_follows_the_button_is_a_perhaps() {
        for (kind, name) in [(Kind::Crc { poly: 1, init: 0, xor_out: 0 }, "XOR of the bytes"), (Kind::Sum { word: 8, add: 0, minus: false }, "Sum of the bytes")] {
            let c = Check { at: 40, bits: 8, from: 0, to: 40, without: None, kind, reflect_in: false, reflect_out: false };
            let made: Vec<Vec<bool>> = [0x1u128, 0x2, 0x3, 0x4, 0x8, 0x9].into_iter().map(|button| {
                let mut f = bits(0x5A_3C91_0000 | button << 8 | 0x6E, 40);
                f.extend(vec![false; 8]);
                c.fix(&mut f);
                f
            }).collect();
            let found = find(&made);
            assert!(found.iter().all(|f| !f.is_sure()) && found.iter().any(|f| f.check.name() == name && f.check == c), "{found:?}");
        }
    }

    /// All bytes XORed give 0: that is a multiple of other polynomials too, and those say nothing new.
    #[test]
    fn what_follows_from_a_checksum_is_no_other_one() {
        let c = Check { at: 64, bits: 8, from: 0, to: 64, without: None, kind: Kind::Crc { poly: 1, init: 0, xor_out: 0 }, reflect_in: false, reflect_out: false };
        for seed in 0..10 {
            let made: Vec<Vec<bool>> = frames(10, seed).into_iter().map(|mut f| {
                f.extend(vec![false; 8]);
                c.fix(&mut f);
                f
            }).collect();
            let found = find(&made);
            assert!(found.len() == 1 && found[0].check.at == 64 && found[0].is_sure(), "{found:?}");
        }
    }

    #[test]
    fn a_number_that_is_sent_twice() {
        let made: Vec<Vec<bool>> = frames(12, 3).into_iter().map(|mut f| {
            let again: Vec<bool> = f[48..64].iter().map(|b| !b).collect();
            f.extend(again);
            f
        }).collect();
        let found = find(&made);
        assert!(found[0].check.name() == "Inverted repeat" && found[0].check.at == 64, "{found:?}");
        assert!(found[0].check.details().is_empty());
    }

    #[test]
    fn two_checksums_one_over_the_other() {
        let inner = Check { at: 64, bits: 8, from: 0, to: 64, without: None, kind: Kind::Sum { word: 8, add: 0, minus: false }, reflect_in: false, reflect_out: false };
        let outer = Check { at: 72, bits: 16, from: 0, to: 72, without: None, kind: Kind::Crc { poly: 0x1021, init: 0, xor_out: 0 }, reflect_in: false, reflect_out: false };
        let made: Vec<Vec<bool>> = frames(12, 21).into_iter().map(|mut f| {
            f.extend(vec![false; 24]);
            fix_all(&[outer, inner], &mut f);
            f
        }).collect();
        let found: Vec<Check> = find(&made).into_iter().map(|f| f.check).collect();
        assert!(found.contains(&inner) && found.contains(&outer), "{found:?}");
        let mut f = made[0].clone();
        f[40] = !f[40];
        fix_all(&[outer, inner], &mut f);
        assert!(inner.holds(&f) && outer.holds(&f));
        // A place that is no bit is in the way of the one that is over it, and of no other.
        let mut torn: Vec<Option<bool>> = made[0].iter().copied().map(Some).collect();
        torn[40] = torn[40].map(|b| !b);
        torn[70] = None;
        let before = torn.clone();
        fix_bits(&[outer, inner], &mut torn);
        assert_eq!(torn, before);
        torn[70] = Some(made[0][70]);
        torn.extend([None, Some(true)]);
        fix_bits(&[outer, inner], &mut torn);
        assert!(torn[..88].iter().copied().eq(f.iter().copied().map(Some)) && torn[88..] == [None, Some(true)]);
    }
}
