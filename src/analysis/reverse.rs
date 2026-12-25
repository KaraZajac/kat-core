//! From pulses to bits by hand: a clock, a line code and a place to begin, laid over many bursts at once. What
//! Analyze guesses for one capture ([`super::signal`]) can be set here, and seen to be right or wrong.
//!
//! And back: [`write`] makes the pulses of a burst with other bits in it.

use super::clock;
use super::compare::{self, Class, Counter, Field, Frame, Grouping};
use super::timing::LineCoding;
use crate::capture::{ModulationType, StoredLevelDuration};
use serde::{Deserialize, Serialize};

/// How bits are put into pulses.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Code {
    /// A bit is two halves that differ: high then low is 1.
    Manchester,
    /// The level changes between any two bits, and in the middle of a 1.
    Differential,
    /// A long pulse is 1.
    PulseWidth,
    /// A long gap after the pulse is 1.
    GapLength,
    /// One level for each bit: high is 1.
    Levels,
    /// Miller (delay modulation): the level changes in the middle of a 1, and between two 0s (Honda V6).
    Miller,
}

impl Code {
    pub const ALL: [Code; 6] = [Code::Manchester, Code::Differential, Code::PulseWidth, Code::GapLength, Code::Levels, Code::Miller];

    /// Its bits are cut by a clock. In the others a bit is a pulse, and long or short.
    pub fn is_clocked(self) -> bool {
        matches!(self, Code::Manchester | Code::Differential | Code::Levels | Code::Miller)
    }

    /// The code a protocol is known to use.
    pub fn of(coding: ModulationType) -> Option<Self> {
        match coding {
            ModulationType::Manchester => Some(Code::Manchester),
            ModulationType::DifferentialManchester => Some(Code::Differential),
            ModulationType::Pwm => Some(Code::PulseWidth),
            ModulationType::Nrz => Some(Code::Levels),
            ModulationType::Miller => Some(Code::Miller),
            ModulationType::Unknown => None,
        }
    }

    /// The code Analyze took the pulses for.
    pub fn guessed(coding: &LineCoding) -> Option<Self> {
        match coding {
            LineCoding::Manchester => Some(Code::Manchester),
            LineCoding::Pwm { .. } | LineCoding::PulseLength | LineCoding::PwmFixedGap => Some(Code::PulseWidth),
            LineCoding::Ppm => Some(Code::GapLength),
            LineCoding::Nrz => Some(Code::Levels),
            LineCoding::SingleWidth | LineCoding::Unknown => None,
        }
    }
}

/// How bursts are lined up under each other.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LineUp {
    /// By the bits they share: a wake-up can be longer in one than in the other, or its beginning be missed.
    Shared,
    /// By their first bit, or by their last.
    Starts,
    Ends,
}

/// In the codes without a clock: what stands beside the pulse (or the gap) that is long or short.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Beside {
    /// Something short with a long one and something long with a short one: every bit takes the same time. `before`: it
    /// is the gap in front of the pulse, not the one behind it.
    Opposite { before: bool },
    /// The same: a bit is a long pulse and a long gap, or two short ones.
    Alike { before: bool },
    /// Always about this long (µs).
    Fixed(f64),
}

/// How bursts are read.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Rules {
    pub code: Code,
    /// 0 and 1 the other way round.
    pub flip: bool,
    /// The time between two ticks of the clock (µs): half a bit for the Manchester codes, a bit for levels. For
    /// the others the border between short and long.
    pub clock_us: f64,
    /// What high pulses are too long by, and low ones too short (µs).
    pub skew_us: f64,
    /// What goes with the pulse, or the gap, that tells the bit: where it is anything else the bit makes no sense.
    pub beside: Beside,
    pub line_up: LineUp,
    /// The first column is so many bits after the one found for it.
    pub shift: i32,
}

impl Rules {
    /// A bit is a pulse and the gap before it, not the one behind it.
    fn in_front(&self) -> bool {
        self.code == Code::PulseWidth && matches!(self.beside, Beside::Opposite { before: true } | Beside::Alike { before: true })
    }
}

/// A bit of a burst: what it is, and `None` where the pulses make no sense by the rules.
pub type Bit = Option<bool>;

/// A burst to be read, and the press (or signal) it is a copy of.
#[derive(Debug, Clone)]
pub struct Burst {
    pub pulses: Vec<StoredLevelDuration>,
    pub press: usize,
}

/// A frame that KAT's decoder has read in a burst: its bits, and when each of them begins (µs from the burst's first pulse).
/// Some are known and not there: the first ones came in damaged, or the frame has a pause in it and goes on in the next.
#[derive(Debug, Clone, PartialEq)]
pub struct FrameAt {
    pub bits: Vec<(bool, Option<f64>)>,
    /// So many of them, from the first, are what the decoder read; those behind them were read from the pulses once more.
    pub sure: usize,
    /// Its check failed: some of its bits are wrong, and another copy of the press is to be believed.
    pub damaged: bool,
}

/// The bits of one burst, and the column its first one stands in.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Row {
    pub at: usize,
    /// How many bits the burst has before the first of these.
    pub first: usize,
    pub bits: Vec<Bit>,
    /// The pulse of the burst each bit begins in.
    pub pulses: Vec<usize>,
    /// The bits of the whole burst that make sense, with those before the first column and after the last.
    pub sound: usize,
    /// Its frame failed its check ([`FrameAt::damaged`]).
    pub damaged: bool,
    /// What each column is where a decoder has read the frame, also where the bit came in damaged, or the bits stand in the
    /// wrong columns behind one that was lost. Empty: no frame of this burst is known.
    pub told: Vec<Bit>,
}

impl Row {
    /// The bit in a column; None: the burst has none there.
    pub fn get(&self, column: usize) -> Option<Bit> {
        self.bits.get(column.checked_sub(self.at)?).copied()
    }

    /// The bit in a column as the decoder read it, or else as it is there.
    pub fn bit(&self, column: usize) -> Bit {
        self.told.get(column).copied().flatten().or_else(|| self.get(column)?)
    }

    /// The same of all the bits it has.
    pub fn known(&self) -> Vec<Bit> {
        (self.at..self.at + self.bits.len()).map(|c| self.bit(c)).collect()
    }
}

/// What stands before the first column.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Before {
    Nothing,
    /// A pause or a pulse this long (µs) that is no bit.
    Pause(f64),
    Pulse(f64),
    /// So many bits of one value.
    WakeUp(usize),
}

/// Bursts read by the same rules, bit under bit.
#[derive(Debug, Clone, PartialEq)]
pub struct Table {
    pub rows: Vec<Row>,
    pub columns: usize,
    pub before: Before,
}

/// A pulse is a whole number of ticks when it is this near to one.
const NEAR: f64 = 0.36;
/// Something of one length is within this share of it.
const ONE_LENGTH: f64 = 0.4;
/// The longest run of one level that is read (ticks); a longer one is a pause or a sync pulse.
const LEVELS_RUN: f64 = 40.0;
/// The most bits read from a burst.
const MOST_BITS: usize = 1_024;
/// What it is worth, in bits that are equal, when two bursts begin together, when they end together (a wake-up can be
/// longer or shorter, what follows it is not), and when they have a sync mark in the same place.
const BEGIN: i64 = 9;
const END: i64 = 12;
const MARK: i64 = 16;
/// The same bit this often at the beginning is a wake-up.
const WAKE_UP: usize = 10;
/// A bit of a burst and one of the frame in it are the same one when they begin so many clocks apart at most.
const NEAR_BIT: f64 = 0.4;
/// What is shown at most of what stands before a frame that a decoder has read: a sync word, and the end of the wake-up.
const BEFORE: usize = 48;

/// One tick of a burst: its level, and whether it can be half of a bit: the middle of a pause cannot.
type Tick = (bool, bool);

/// The burst cut into ticks. A tick of silence stands before it and after it: either can hold half a bit. With
/// each tick the pulse it is from.
fn ticks(burst: &[StoredLevelDuration], r: &Rules) -> (Vec<Tick>, Vec<usize>) {
    // (A Miller pulse is up to two bits long.)
    let most = match r.code {
        Code::Levels => LEVELS_RUN,
        Code::Miller => 4.0,
        _ => 2.0,
    };
    let mut out: Vec<Tick> = vec![(burst.first().is_some_and(|p| !p.level), true)];
    let mut from = vec![0];
    for (i, p) in burst.iter().enumerate() {
        let x = (f64::from(p.duration_us) - if p.level { r.skew_us } else { -r.skew_us }) / r.clock_us;
        let n = x.round().max(1.0);
        if n <= most {
            out.extend(std::iter::repeat_n((p.level, (x - n).abs() <= NEAR), n as usize));
        } else {
            // A pause or a sync pulse. Its ends can belong to the bits beside it.
            out.extend([(p.level, true), (p.level, false), (p.level, true)]);
        }
        from.resize(out.len(), i);
    }
    out.push((burst.last().is_some_and(|p| !p.level), true));
    from.push(burst.len().saturating_sub(1));
    (out, from)
}

/// Every bit of a burst by the rules, from its beginning to its end, and the pulse each begins in.
fn whole(burst: &[StoredLevelDuration], r: &Rules) -> Vec<(Bit, usize)> {
    if burst.is_empty() || r.clock_us <= 0.0 {
        return Vec::new();
    }
    let mut bits = if r.code.is_clocked() { clocked(burst, r) } else { by_pulse(burst, r) };
    bits.truncate(MOST_BITS);
    if r.flip {
        bits.iter_mut().for_each(|b| b.0 = b.0.map(|b| !b));
    }
    bits
}

/// A wake-up is one value from end to end, and in Manchester code it can be read as either: that depends on the half bit
/// the reading began with. Where the bursts have both, all get the value that most have; they were not lined up else.
fn one_wake_up(rows: &mut [Vec<(Bit, usize)>]) {
    // Its value, where it begins, behind a few damaged bits, and how long it is.
    let wake_up = |row: &Vec<(Bit, usize)>| {
        let from = |i: usize| row.get(i)?.0.map(|v| (v, i, row[i..].iter().take_while(|b| b.0 == Some(v)).count()));
        (0..8).filter_map(from).max_by_key(|w| w.2).filter(|w| w.2 >= 2 * WAKE_UP)
    };
    let all: Vec<Option<(bool, usize, usize)>> = rows.iter().map(wake_up).collect();
    let ones = all.iter().flatten().filter(|w| w.0).count();
    let most = ones * 2 > all.iter().flatten().count();
    for (row, w) in rows.iter_mut().zip(all) {
        if let Some((_, i, n)) = w.filter(|w| w.0 != most) {
            row[i..i + n].iter_mut().for_each(|b| b.0 = Some(most));
        }
    }
}

/// Every bit of a burst by the rules, with where it begins and ends (µs from the beginning of the burst). The half of a bit
/// that is only silence, before the burst or after it, counts too.
pub fn places(burst: &[StoredLevelDuration], r: &Rules) -> Vec<(Bit, f64, f64)> {
    if burst.is_empty() || r.clock_us <= 0.0 {
        return Vec::new();
    }
    let mut starts = vec![0.0];
    for p in burst {
        starts.push(starts[starts.len() - 1] + f64::from(p.duration_us));
    }
    let end = starts[burst.len()];
    let mut bits: Vec<(Bit, f64, f64)> = if r.code.is_clocked() {
        let (ticks, from) = ticks(burst, r);
        // Where each tick begins: those of a pulse share its time.
        let mut at = vec![-r.clock_us];
        let mut k = 1;
        while k < ticks.len() - 1 {
            let (pulse, first) = (from[k], k);
            while k < ticks.len() - 1 && from[k] == pulse {
                k += 1;
            }
            let share = (starts[pulse + 1] - starts[pulse]) / (k - first) as f64;
            at.extend((0..k - first).map(|i| starts[pulse] + i as f64 * share));
        }
        at.extend([end, end + r.clock_us]);
        let long = if r.code == Code::Levels { 1 } else { 2 };
        on_ticks(&ticks, r).into_iter().map(|(b, k)| (b, at[k], at[(k + long).min(at.len() - 1)])).collect()
    } else if r.in_front() {
        by_pulse(burst, r).into_iter().map(|(b, i)| (b, starts[i.saturating_sub(1)], starts[i + 1])).collect()
    } else {
        // A pulse and the gap behind it.
        by_pulse(burst, r).into_iter().map(|(b, i)| (b, starts[i], starts[(i + 2).min(burst.len())])).collect()
    };
    bits.truncate(MOST_BITS);
    if r.flip {
        bits.iter_mut().for_each(|b| b.0 = b.0.map(|b| !b));
    }
    bits
}

fn clocked(burst: &[StoredLevelDuration], r: &Rules) -> Vec<(Bit, usize)> {
    let (ticks, from) = ticks(burst, r);
    on_ticks(&ticks, r).into_iter().map(|(b, k)| (b, from[k])).collect()
}

/// The bits of a burst that is cut into ticks, each with the tick it begins at.
fn on_ticks(ticks: &[Tick], r: &Rules) -> Vec<(Bit, usize)> {
    // What the burst itself has ends with its last pulse.
    let last = ticks.len() - 1;
    if r.code == Code::Levels {
        return (1..last).map(|k| (ticks[k].1.then_some(ticks[k].0), k)).collect();
    }
    // The bit of the two halves at `k`, if they are one.
    let bit = |k: usize| -> Bit {
        let (a, b) = (ticks.get(k)?, ticks.get(k + 1)?);
        let sound = a.1 && b.1;
        match r.code {
            Code::Manchester => (sound && a.0 != b.0).then_some(a.0),
            Code::Miller => {
                let one = a.0 != b.0;
                // The level changes between two bits only where both are 0.
                let between = match k.checked_sub(2).and_then(|i| Some((ticks.get(i)?, ticks.get(i + 1)?))) {
                    Some((c, d)) if c.1 && d.1 => (d.0 != a.0) == (c.0 == d.0 && !one),
                    _ => true,
                };
                (sound && between).then_some(one)
            }
            _ => (sound && k.checked_sub(1).is_none_or(|i| ticks[i].0 != a.0)).then_some(a.0 != b.0),
        }
    };
    // Bits can begin at `k` or half a bit later. Which it is shows further on, where one of the two breaks off.
    let run = |k: usize| (0..200).take_while(|i| bit(k + 2 * i).is_some()).count();
    let phase = |k: usize| if run(k) > run(k + 1) { k } else { k + 1 };
    let mut bits = Vec::new();
    let mut k = phase(0);
    while k < last {
        let b = bit(k);
        bits.push((b, k));
        // Behind a sync mark the bits can stand half a bit further.
        let next = if b.is_some() { k + 2 } else { phase((k + 1..k + 4).find(|&i| bit(i).is_some()).unwrap_or(k + 3)) };
        // One bad pulse can spoil the two bits it is a part of; a mark, which has three ticks of one level, is one.
        let mark = |i: usize| ticks[i..].starts_with(&[(ticks[i].0, true), (ticks[i].0, false), (ticks[i].0, true)]);
        if next == k + 4 && next <= last && !(k.saturating_sub(2)..next).any(mark) {
            bits.push((None, k + 2));
        }
        k = next;
    }
    bits
}

fn by_pulse(burst: &[StoredLevelDuration], r: &Rules) -> Vec<(Bit, usize)> {
    // Of its own level: what the receiver added is taken off.
    let us = |i: usize| burst.get(i).map(|p| f64::from(p.duration_us) - if p.level { r.skew_us } else { -r.skew_us });
    let whole = |us: f64| (0.2 * r.clock_us..2.7 * r.clock_us).contains(&us);
    let one_length = |us: f64, usual: f64| (us - usual).abs() <= ONE_LENGTH * usual;
    let highs: Vec<usize> = (0..burst.len()).filter(|&i| burst[i].level).collect();
    let mut bits = Vec::new();
    for (k, &i) in highs.iter().enumerate() {
        let Some(pulse) = us(i) else { continue };
        // The gap after the last pulse is the pause behind the burst.
        let last = k + 1 == highs.len();
        let bit = match r.code {
            Code::PulseWidth => {
                let long = pulse > r.clock_us;
                let gap = match r.beside {
                    Beside::Opposite { before: true } | Beside::Alike { before: true } => i.checked_sub(1).and_then(us),
                    _ if last => None,
                    _ => us(i + 1),
                };
                let fits = gap.is_none_or(|g| match r.beside {
                    Beside::Opposite { .. } => whole(g) && (g > r.clock_us) != long,
                    Beside::Alike { .. } => whole(g) && (g > r.clock_us) == long,
                    Beside::Fixed(usual) => one_length(g, usual),
                });
                (whole(pulse) && fits).then_some(long)
            }
            _ if last => break,
            _ => {
                let fits = if let Beside::Fixed(usual) = r.beside { one_length(pulse, usual) } else { true };
                us(i + 1).filter(|g| whole(*g) && fits).map(|g| g > r.clock_us)
            }
        };
        bits.push((bit, i));
    }
    bits
}

/// What goes with the pulses (or gaps) of these bursts, as it does most often.
fn beside(bursts: &[Burst], r: Rules) -> Beside {
    let gaps = r.code == Code::PulseWidth;
    let mut others: Vec<f64> = bursts.iter().flat_map(|b| b.pulses.iter().take(b.pulses.len().max(1) - 1)).filter(|p| p.level != gaps).map(|p| f64::from(p.duration_us)).collect();
    others.sort_by(f64::total_cmp);
    let usual = Beside::Fixed(others.get(others.len() / 2).copied().unwrap_or(r.clock_us));
    if !gaps {
        return usual;
    }
    let ways = [false, true].map(|before| Beside::Opposite { before }).into_iter().chain([usual]).chain([false, true].map(|before| Beside::Alike { before }));
    let bad = |beside: Beside| bursts.iter().flat_map(|b| by_pulse(&b.pulses, &Rules { beside, ..r })).filter(|b| b.0.is_none()).count();
    ways.min_by_key(|w| bad(*w)).unwrap_or(usual)
}

/// Bits as machine words, to be compared many at once: which are 1, which make sense, and which make none.
struct Packed {
    ones: Vec<u64>,
    sound: Vec<u64>,
    marks: Vec<u64>,
}

impl Packed {
    fn of(bits: &[Bit]) -> Self {
        let none = || vec![0; bits.len() / 64 + 2];
        let mut p = Self { ones: none(), sound: none(), marks: none() };
        for (i, b) in bits.iter().enumerate() {
            match b {
                Some(b) => {
                    p.sound[i / 64] |= 1 << (i % 64);
                    p.ones[i / 64] |= u64::from(*b) << (i % 64);
                }
                None => p.marks[i / 64] |= 1 << (i % 64),
            }
        }
        p
    }

    /// 64 bits from bit `at` on; nothing before the first or after the last.
    fn at(words: &[u64], at: isize) -> u64 {
        let (word, bit) = (at.div_euclid(64), at.rem_euclid(64) as u32);
        let get = |i: isize| usize::try_from(i).ok().and_then(|i| words.get(i)).copied().unwrap_or(0);
        if bit == 0 { get(word) } else { get(word) >> bit | get(word + 1) << (64 - bit) }
    }

    /// The bits that are equal less those that are not, with `other`'s first bit at bit `shift` of these: bits that
    /// have nothing to do with each other come to about none. A place that is no bit in both, as a sync mark, counts
    /// for several.
    fn agreement(&self, other: &Packed, shift: isize) -> i64 {
        let mut sum = 0;
        for (i, (ones, sound)) in other.ones.iter().zip(&other.sound).enumerate() {
            let at = i as isize * 64 + shift;
            let both = sound & Self::at(&self.sound, at);
            let differ = (ones ^ Self::at(&self.ones, at)) & both;
            let marks = other.marks[i] & Self::at(&self.marks, at);
            sum += i64::from(both.count_ones()) - 2 * i64::from(differ.count_ones()) + MARK * i64::from(marks.count_ones());
        }
        sum
    }
}

/// How many columns after row `model` row `i` begins, by what they share.
fn place(rows: &[Vec<(Bit, usize)>], packed: &[Packed], i: usize, model: usize) -> isize {
    let long = |i: usize| rows[i].len() as isize;
    // Bursts mostly begin or end together: elsewhere it takes more to be believed. Of two places that are as good the
    // nearer.
    let ends = long(model) - long(i);
    let usual = |o: isize| if o == ends { END } else if o == 0 { BEGIN } else { 0 };
    (-long(i).min(400)..=long(model).min(400)).max_by_key(|&o| (packed[model].agreement(&packed[i], o) + usual(o), -o.abs())).unwrap_or(0)
}

/// How many bits of a burst stand before a frame, by when each of the frame's bits begins; fewer than none when its first
/// ones are not in the burst. Each says so for itself, and most are right: here and there the reading loses a bit, and in a
/// wake-up it can be half a bit off.
fn before(places: &[(Bit, f64, f64)], frame: &FrameAt, clock_us: f64) -> Option<isize> {
    let near = NEAR_BIT * clock_us;
    let mut votes: Vec<(isize, usize)> = Vec::new();
    let mut k = 0;
    let there = || frame.bits.iter().enumerate().filter_map(|(n, b)| Some((n, b.1?)));
    for (n, us) in there() {
        k += places[k..].iter().take_while(|b| b.1 < us - near).count();
        if places.get(k).is_none_or(|b| b.0.is_none() || b.1 > us + near) {
            continue;
        }
        let before = k as isize - n as isize;
        match votes.iter_mut().find(|v| v.0 == before) {
            Some(v) => v.1 += 1,
            None => votes.push((before, 1)),
        }
    }
    // (By the wrong rules hardly two of them say the same.)
    votes.into_iter().max_by_key(|v| v.1).filter(|v| v.1 * 4 >= there().count()).map(|v| v.0)
}

/// The column each row begins in when the frames in some of them are known (`begins`: the place in the row): their frames
/// begin in one column. The others are lined up with a known one, of the same press if there is one.
fn offsets_by(rows: &[Vec<(Bit, usize)>], presses: &[usize], begins: &[Option<isize>]) -> Vec<isize> {
    let packed: Vec<Packed> = rows.iter().map(|r| Packed::of(&r.iter().map(|b| b.0).collect::<Vec<_>>())).collect();
    let holes = |i: usize| rows[i].iter().filter(|b| b.0.is_none()).count();
    let model = |of: &dyn Fn(usize) -> bool| (0..rows.len()).filter(|&i| begins[i].is_some() && of(i)).min_by_key(|&i| (holes(i), i));
    let any = model(&|_| true);
    (0..rows.len())
        .map(|i| {
            if let Some(begins) = begins[i] {
                return -begins;
            }
            let Some(m) = model(&|k| presses[k] == presses[i]).or(any) else { return 0 };
            place(rows, &packed, i, m) - begins[m].unwrap_or(0)
        })
        .collect()
}

/// Where each row's first bit stands against the first bit of one of them. `presses`: what each is a copy of.
fn offsets(rows: &[Vec<(Bit, usize)>], presses: &[usize], line_up: LineUp) -> Vec<isize> {
    let long = |i: usize| rows[i].len() as isize;
    match line_up {
        LineUp::Starts => vec![0; rows.len()],
        LineUp::Ends => {
            let most = (0..rows.len()).map(long).max().unwrap_or(0);
            (0..rows.len()).map(|i| most - long(i)).collect()
        }
        LineUp::Shared => {
            let packed: Vec<Packed> = rows.iter().map(|r| Packed::of(&r.iter().map(|b| b.0).collect::<Vec<_>>())).collect();
            // Of some rows the one of usual length with the fewest places that make no sense.
            let model = |of: &[usize]| {
                let mut sizes: Vec<usize> = of.iter().map(|&i| rows[i].len()).collect();
                sizes.sort_unstable();
                let usual = sizes[sizes.len() / 2];
                let bad = |i: usize| rows[i].iter().filter(|b| b.0.is_none()).count() * 4 + rows[i].len().abs_diff(usual) + if rows[i].is_empty() { 1_000 } else { 0 };
                of.iter().copied().min_by_key(|&i| bad(i)).unwrap_or(0)
            };
            // The copies of a press are the same: each against the best of them, and those against each other.
            let mut copies: std::collections::BTreeMap<usize, Vec<usize>> = Default::default();
            for (i, p) in presses.iter().enumerate().take(rows.len()) {
                copies.entry(*p).or_default().push(i);
            }
            let models: Vec<usize> = copies.values().map(|c| model(c)).collect();
            let mut out = vec![0; rows.len()];
            if models.is_empty() {
                return out;
            }
            let first = model(&models);
            for (c, &m) in copies.values().zip(&models) {
                let press = if m == first { 0 } else { place(rows, &packed, m, first) };
                for &i in c {
                    out[i] = press + if i == m { 0 } else { place(rows, &packed, i, m) };
                }
            }
            out
        }
    }
}

/// Read bursts by the rules, and line them up.
pub fn read(bursts: &[Burst], r: &Rules) -> Table {
    read_by(bursts, r, &[])
}

/// [`read`], where a decoder has read frames in some of the bursts: those are lined up by their frames, and the others by
/// what they share with them.
pub fn read_by(bursts: &[Burst], r: &Rules, frames: &[Option<FrameAt>]) -> Table {
    let mut rows: Vec<Vec<(Bit, usize)>> = bursts.iter().map(|b| whole(&b.pulses, r)).collect();
    if r.code == Code::Manchester {
        one_wake_up(&mut rows);
    }
    let presses: Vec<usize> = bursts.iter().map(|b| b.press).collect();
    // The place in each row where its frame begins; before the row when it begins with bits that are not there. And when
    // the row's bits begin.
    let mut begins: Vec<Option<isize>> = vec![None; rows.len()];
    let mut when: Vec<Vec<f64>> = vec![Vec::new(); rows.len()];
    if r.line_up == LineUp::Shared {
        for (i, at) in frames.iter().enumerate().take(rows.len()).filter_map(|(i, f)| Some((i, f.as_ref()?))) {
            let places = places(&bursts[i].pulses, r);
            let Some(before) = before(&places, at, r.clock_us) else { continue };
            when[i] = places.iter().map(|b| b.1).collect();
            let lost = at.bits.iter().take_while(|b| b.1.is_none()).count();
            if lost > 0 {
                // What was read in the place of those bits is not the frame's.
                let there = (before + lost as isize).clamp(0, rows[i].len() as isize) as usize;
                rows[i][..there].iter_mut().for_each(|b| b.0 = None);
            }
            begins[i] = Some(before);
        }
    }
    let known: Vec<usize> = (0..rows.len()).filter(|&i| begins[i].is_some()).collect();
    let mut offsets = if known.is_empty() { offsets(&rows, &presses, r.line_up) } else { offsets_by(&rows, &presses, &begins) };
    let least = offsets.iter().zip(&rows).filter(|(_, r)| !r.is_empty()).map(|(o, _)| *o).min().unwrap_or(0);
    offsets.iter_mut().for_each(|o| *o = (*o - least).max(0));
    let columns = offsets.iter().zip(&rows).map(|(o, r)| *o as usize + r.len()).max().unwrap_or(0);
    let get = |row: usize, column: usize| column.checked_sub(offsets[row] as usize).and_then(|i| rows[row].get(i));

    // Bursts of one value from end to end, a wake-up without its frame, say nothing of where that begins.
    let speaks = |i: &usize| [true, false].iter().all(|v| rows[*i].iter().any(|b| b.0 == Some(*v)));
    let speaking: Vec<usize> = (0..rows.len()).filter(speaks).collect();
    let speaking = if speaking.is_empty() { (0..rows.len()).collect() } else { speaking };
    // Where frames are known they say how long the table is.
    let speaking = if known.is_empty() { speaking } else { known };
    let there = |c: usize| speaking.iter().filter_map(|&i| get(i, c)).count();
    let most = |c: usize, what: &dyn Fn(&Bit) -> bool| {
        let n = speaking.iter().filter_map(|&i| get(i, c)).filter(|b| what(&b.0)).count();
        n * 5 > there(c) * 3 && there(c) * 3 >= speaking.len()
    };
    // Not before half of the bursts have begun, and not on when nearly all have ended.
    let begun = (0..columns).find(|&c| there(c) * 2 >= speaking.len()).unwrap_or(0);
    // Where the frames are known, not long before them: a wake-up can be several times as long as they are.
    let frame = speaking.iter().find_map(|&i| usize::try_from(offsets[i] + begins[i]?).ok());
    let begun = frame.map_or(begun, |c| begun.max(c.saturating_sub(BEFORE)));
    let columns = (0..columns).rev().find(|&c| there(c) * 5 >= speaking.len()).map_or(0, |c| c + 1);
    // Nor from where on nothing makes sense in most: the wake-up of the next frame, sent right behind this one.
    let none = |c: usize| most(c, &|b| b.is_none());
    let columns = ((begun + columns) / 2..columns.saturating_sub(2)).find(|&c| (c..c + 3).all(none)).unwrap_or(columns);
    let value = |c: usize| [true, false].into_iter().find(|v| most(c, &|b| *b == Some(*v)));
    // So many bits of one value from a column on.
    let run = |from: usize| value(from).map_or(0, |v| (from..columns).take_while(|&c| value(c) == Some(v)).count());
    // The data is the longest stretch between two marks that make no sense; what is only a wake-up does not count.
    let mut mark = None;
    let (mut from, mut longest) = (begun, 0);
    for c in begun..=columns {
        if c < columns && !none(c) {
            continue;
        }
        let same = if c > from { run(from) } else { 0 };
        let long = c - from.min(c) - if same >= WAKE_UP { same.min(c - from) } else { 0 };
        // (Or the one that the frame begins in, where that is known.)
        let long = if frame.is_some_and(|f| (from..c).contains(&f)) { usize::MAX } else { long };
        if long > longest {
            (mark, longest) = (from.checked_sub(1).filter(|m| from > begun && none(*m)), long);
        }
        from = c + 1;
    }
    let mut first = mark.map_or(begun, |c| c + 1);
    let mut before = match mark {
        None => Before::Nothing,
        Some(c) => {
            // How long the pulse there is, in the middle of the bursts that have it.
            let mut us: Vec<(f64, bool)> = (0..rows.len())
                .filter_map(|i| {
                    let b = get(i, c).filter(|b| b.0.is_none())?;
                    let p = bursts[i].pulses.iter().skip(b.1).take(2).max_by_key(|p| p.duration_us)?;
                    Some((f64::from(p.duration_us), p.level))
                })
                .collect();
            us.sort_by(|a, b| a.0.total_cmp(&b.0));
            us.get(us.len() / 2).map_or(Before::Nothing, |&(us, level)| if level { Before::Pulse(us) } else { Before::Pause(us) })
        }
    };
    // The first bits of a burst are often damaged: the wake-up can begin a little later.
    let mut same = (0..4).map(|k| k + if first + k < columns { run(first + k) } else { 0 }).max().unwrap_or(0);
    // A column or two on which the bursts do not agree, a mark in some of them, does not end it.
    while same >= WAKE_UP {
        let next = first + same;
        let Some(k) = (1..3).find(|k| next + k < columns && (next..next + k).all(|c| value(c).is_none()) && value(next + k) == value(next - 1)) else { break };
        same += k + run(next + k);
    }
    if same >= WAKE_UP && columns - first - same >= WAKE_UP {
        // The first bits of a frame can be like the wake-up: where it is known to begin, it begins.
        let to = frame.map_or(first + same, |f| f.clamp(first, first + same));
        if to - first >= WAKE_UP {
            let long = (0..to).rev().take_while(|&c| value(c) == value(to - 1)).count();
            (first, before) = (to, Before::WakeUp(long.max(to - first)));
        }
    }
    let first = (first as i64 + i64::from(r.shift)).clamp(0, columns as i64) as usize;
    let cut = rows.iter().zip(&offsets).map(|(row, o)| {
        let o = *o as usize;
        let shown = first.saturating_sub(o).min(row.len())..columns.saturating_sub(o).min(row.len());
        let (bits, pulses) = row.get(shown.clone()).unwrap_or(&[]).iter().copied().unzip();
        Row { at: o.saturating_sub(first), first: shown.start, bits, pulses, sound: row.iter().filter(|b| b.0.is_some()).count(), ..Row::default() }
    });
    let mut cut: Vec<Row> = cut.collect();
    for (i, row) in cut.iter_mut().enumerate() {
        let (Some(frame), Some(begins)) = (frames.get(i).and_then(Option::as_ref), begins[i]) else { continue };
        row.damaged = frame.damaged;
        // The bit of the frame that belongs in a column, with its number.
        let from = offsets[i] + begins - first as isize;
        let of = |c: usize| usize::try_from(c as isize - from).ok().and_then(|n| Some((n, *frame.bits.get(n)?)));
        // In the table they can be the other way round. (Behind a bit that was lost the others are in the wrong place.)
        let (n, same) = (0..columns - first).filter_map(|c| Some(row.get(c)?? == of(c)?.1.0)).fold((0, 0), |(n, s), same| (n + 1, s + usize::from(same)));
        let turned = same * 2 < n;
        if n == 0 || same.max(n - same) * 4 < n * 3 {
            continue;
        }
        // Behind the decoder's word the row's own bit is better, if it stands where that bit of the frame is.
        let stands = |c: usize, us: f64| {
            let own = usize::try_from((c + first) as isize - offsets[i]).ok().and_then(|k| when[i].get(k));
            own.is_some_and(|own| (own - us).abs() <= NEAR_BIT * r.clock_us)
        };
        let told = |c: usize| {
            let (n, (bit, us)) = of(c)?;
            let own = row.get(c).flatten().filter(|_| n >= frame.sure && us.is_some_and(|us| stands(c, us)));
            Some(own.unwrap_or(bit != turned))
        };
        let told: Vec<Bit> = (0..columns - first).map(told).collect();
        row.told = told;
    }
    let rows = cut;
    Table { columns: rows.iter().filter(|r| !r.bits.is_empty()).map(|r| r.at + r.bits.len()).max().unwrap_or(0), rows, before }
}

/// What the columns of a [`Table`] do from one press to the next.
#[derive(Debug, Clone)]
pub struct Columns {
    /// Each press with its cleanest copy's row, in the order of the rows.
    pub presses: Vec<(usize, usize)>,
    /// In how many presses each column is not what it is in most of them.
    pub odd: Vec<usize>,
    /// Neighbouring columns that do the same, from the first to the last. Empty with fewer than two different presses.
    pub fields: Vec<Field>,
    /// The counters the fields are numbered by ([`Class::Counter`]).
    pub counters: Vec<Counter>,
}

/// Each press with its cleanest copy's row, in the order of the rows.
fn cleanest(table: &Table, presses: &[usize]) -> Vec<(usize, usize)> {
    let mut best: Vec<(usize, usize)> = Vec::new();
    // What it has no bit for, or, where a decoder has read the frame, another one than that.
    let holes = |row: usize| {
        let r = &table.rows[row];
        let own = |c: &usize| r.get(*c).flatten().is_some_and(|b| r.told.get(*c).copied().flatten().is_none_or(|told| told == b));
        (r.damaged, table.columns - (0..table.columns).filter(own).count())
    };
    for (row, &press) in presses.iter().enumerate().take(table.rows.len()) {
        match best.iter_mut().find(|b| b.0 == press) {
            Some(b) if holes(row) < holes(b.1) => b.1 = row,
            Some(_) => {}
            None => best.push((press, row)),
        }
    }
    best
}

/// A press, its row, and that row's bits from the first column on.
pub type Whole = (usize, usize, Vec<bool>);

/// The frames that can be compared with each other: of each press the cleanest copy, from the first column to where
/// most of them end. With each the press and the row. `presses`: the press each row is a copy of.
pub fn frames(table: &Table, presses: &[usize]) -> Vec<Whole> {
    frame_sets(table, presses).swap_remove(0)
}

/// [`frames`], and, where that is another place, the same to where nearly all presses reach: a bit less, of more of them.
pub fn frame_sets(table: &Table, presses: &[usize]) -> Vec<Vec<Whole>> {
    let best = cleanest(table, presses);
    // Bits that came in damaged are known all the same where a decoder read them.
    let bit = |row: usize, c: usize| table.rows[row].bit(c);
    let ends = |row: usize| {
        let n = (0..table.columns).take_while(|&c| bit(row, c).is_some()).count();
        let own = (0..n).filter(|&c| table.rows[row].get(c).flatten().is_some()).count();
        if own * 4 >= n * 3 { n } else { 0 }
    };
    let mut reach: Vec<usize> = best.iter().map(|b| ends(b.1)).filter(|n| *n >= 8).collect();
    reach.sort_unstable();
    // Those that came in damaged end anywhere, and the others all at one bit: that is where the frame ends. If hardly two
    // end together, as many bits of as many presses as there are.
    let ending = |n: usize| reach.iter().filter(|r| **r == n).count();
    let end = reach.iter().copied().max_by_key(|&n| (ending(n), n)).filter(|&n| ending(n) > 1 && ending(n) * 5 >= reach.len());
    let most = || (0..reach.len()).max_by_key(|&i| (reach.len() - 1 - i) * reach[i]).map_or(0, |i| reach[i]);
    let end = end.unwrap_or_else(most);
    let nearly = reach.get(reach.len() / 5).copied().unwrap_or(0);
    let to = |bits: usize| -> Vec<Whole> {
        let whole = best.iter().filter(|b| bits > 0 && ends(b.1) >= bits);
        whole.map(|&(press, row)| (press, row, (0..bits).filter_map(|c| bit(row, c)).collect())).collect()
    };
    let mut sets = vec![to(end)];
    if nearly != end {
        sets.push(to(nearly));
    }
    sets
}

/// Look at what each column does. `presses`: the press each row is a copy of. `button`: what was pressed, where that
/// is known.
pub fn columns(table: &Table, presses: &[usize], button: impl Fn(usize) -> Option<String>) -> Columns {
    let best = cleanest(table, presses);
    let odd = (0..table.columns)
        .map(|c| {
            let (mut ones, mut zeros) = (0, 0);
            for b in best.iter().filter_map(|(_, row)| table.rows[*row].get(c).flatten()) {
                if b { ones += 1 } else { zeros += 1 }
            }
            ones.min(zeros)
        })
        .collect();
    let whole = frames(table, presses).into_iter().map(|(press, _, bits)| Frame { name: press.to_string(), group: button(press), bits });
    let compared = compare::compare(whole.collect(), String::new(), Grouping::Button, Vec::new());
    let fields = if compared.distinct < 2 { Vec::new() } else { joined(compared.fields(), compared.distinct) };
    Columns { presses: best, odd, fields, counters: compared.counters }
}

/// Fields that chance has cut in pieces, whole again: of columns with no pattern some are the same in every one of a
/// few presses.
fn joined(fields: Vec<Field>, distinct: usize) -> Vec<Field> {
    let chance = |f: &Field| f.len * (distinct - 1);
    let mut out: Vec<Field> = Vec::new();
    for (i, f) in fields.iter().enumerate() {
        let between = i > 0 && fields.get(i + 1).is_some_and(|n| n.class == Class::Varies) && out.last().is_some_and(|l| l.class == Class::Varies);
        let class = match f.class {
            Class::Fixed if between && chance(f) < 6 => Class::Varies,
            Class::Rare | Class::EveryTime if between => Class::Varies,
            other => other,
        };
        match out.last_mut() {
            Some(last) if last.class == class => last.len += f.len,
            _ => out.push(Field { class, ..*f }),
        }
    }
    out
}

/// A frame that is sent again without a pause has this many bits at least.
const AGAIN: usize = 36;

/// Where in a burst the same frame begins once more, without a pause before it: the pulses to cut it at.
pub fn repeats(burst: &[StoredLevelDuration], r: &Rules) -> Vec<usize> {
    let bits = whole(burst, r);
    let n = bits.len();
    if n < 2 * AGAIN {
        return Vec::new();
    }
    // A wake-up is the same at any distance, and can be longer than the frames behind it.
    let wake_up = bits.iter().skip(1).take_while(|b| b.0 == bits[1].0).count() + 1;
    let begin = if wake_up > 2 * AGAIN { wake_up - AGAIN } else { 0 };
    if n - begin < 2 * AGAIN {
        return Vec::new();
    }
    // The longest stretch that is the same so many bits further on; a bit that is damaged now and then breaks none.
    let stretch = |lag: usize| -> (usize, usize) {
        let (mut best, mut from, mut score) = ((0, 0), begin, 0i32);
        for i in begin..n - lag {
            if score <= 0 {
                (from, score) = (i, 0);
            }
            score += if bits[i].0 == bits[i + lag].0 { 1 } else { -12 };
            if score > 0 && score as usize > best.1 {
                best = (from, i + 1 - from);
            }
        }
        best
    };
    let mut found: Option<(usize, usize, usize)> = None;
    for lag in AGAIN..=n - begin - AGAIN {
        let (from, long) = stretch(lag);
        // Nearly the whole frame, not a part of it that is like another part.
        if long < AGAIN.max(lag * 4 / 5) || found.is_some_and(|f| f.2 >= long) {
            continue;
        }
        // A tone is the same at any distance, and so is a short pattern that goes on and on: neither is a frame.
        let some = &bits[from..from + lag.min(n - from)];
        let ones = some.iter().filter(|b| b.0 == Some(true)).count();
        let plain = ones * 8 < some.len() || ones * 8 > some.len() * 7 || (1..=8).any(|k| some.iter().zip(&some[k..]).filter(|(a, b)| a.0 == b.0).count() * 100 > (some.len() - k) * 92);
        if !plain {
            found = Some((from, lag, long));
        }
    }
    let Some((from, lag, long)) = found else { return Vec::new() };
    // The pulse the copy that begins with bit `i` begins with. One that both the bit before and this one are in stays with
    // the frame that ends; if it is a gap, neither needs it.
    let cut = |i: usize| {
        let (a, b, q) = (bits[i - 1].0, bits[i].0, bits[i].1);
        let shared = match r.code {
            Code::Manchester => a.is_some() && b.is_some() && a != b,
            Code::Levels => a.is_some() && a == b,
            _ => false,
        };
        q + usize::from(shared && burst[q].level)
    };
    // The last copy ends with the burst, and so tells where the others end; else each begins with its mark, or where
    // the stretch begins that is the same.
    let end = from + lag + long;
    let mut starts: Vec<usize> = if n - end <= 2 {
        (1..).map(|k| n.checked_sub(k * lag)).take_while(Option::is_some).flatten().filter(|&i| i >= from + lag / 2 && i >= AGAIN).collect()
    } else {
        let mark = |i: usize| (i.saturating_sub(8)..(i + 8).min(n)).find(|&k| bits[k].0.is_none()).unwrap_or(i);
        (1..).map(|k| from + k * lag).take_while(|i| *i < end && n - i >= AGAIN).map(mark).filter(|&i| i >= AGAIN).collect()
    };
    starts.sort_unstable();
    let mut out: Vec<usize> = starts.into_iter().map(cut).collect();
    out.dedup();
    out
}

/// How long the pulses of a signal are meant to be (µs).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Lengths {
    /// In the codes without a clock: the pulse of a 0 and of a 1, and the gap that goes with it (0 and 1 as they are
    /// sent, before [`Rules::flip`]).
    pub pulse: [f64; 2],
    pub gap: [f64; 2],
    /// They are whole numbers of ticks of a clock: how long one is, and what the receiver made on pulses too long by.
    pub clock: Option<(f64, f64)>,
}

/// How near to a length a pulse is to be meant as that.
const MEANT: f64 = 0.22;
/// Up to so many ticks a pulse's length says how many it is.
const COUNTED: f64 = 8.4;

impl Lengths {
    pub fn of(bursts: &[Burst], r: &Rules) -> Self {
        if r.code.is_clocked() {
            let (t, two) = (r.clock_us, 2.0 * r.clock_us);
            return Self { pulse: [t, two], gap: [t, two], clock: Some((t, r.skew_us)) };
        }
        let some = sample(bursts);
        let front = r.in_front();
        // What stands for each bit, in the middle of all that do.
        let mut seen: [[Vec<f64>; 2]; 2] = Default::default();
        for b in &some {
            for (bit, i) in by_pulse(&b.pulses, r) {
                let gap = if front { i.checked_sub(1) } else { Some(i + 1) }.and_then(|g| b.pulses.get(g));
                if let Some(bit) = bit {
                    seen[0][usize::from(bit)].push(f64::from(b.pulses[i].duration_us));
                    seen[1][usize::from(bit)].extend(gap.map(|g| f64::from(g.duration_us)));
                }
            }
        }
        let middle = |of: &mut Vec<f64>| {
            of.sort_by(f64::total_cmp);
            of.get(of.len() / 2).copied()
        };
        let [mut pulse, mut gap] = seen.map(|two| two.map(|mut of| middle(&mut of)));
        // Of a bit that never comes: the border is as far from one length as from the other, and what is always the same
        // is so for it too.
        let border = |us: f64| r.clock_us * r.clock_us / us;
        for (own, other) in [(0, 1), (1, 0)] {
            let of_gap = r.code == Code::GapLength || !matches!(r.beside, Beside::Fixed(_));
            pulse[own] = pulse[own].or(pulse[other].map(|us| if r.code == Code::PulseWidth { border(us) } else { us }));
            gap[own] = gap[own].or(gap[other].map(|us| if of_gap { border(us) } else { us }));
        }
        let or = |of: [Option<f64>; 2]| [of[0].unwrap_or(r.clock_us * 0.7), of[1].unwrap_or(r.clock_us * 1.4)];
        let measured = Self { pulse: or(pulse), gap: or(gap), clock: None };
        // Most remotes count them all with one clock: then what the receiver did to them can be taken out again.
        let guess = measured.pulse.into_iter().chain(measured.gap).fold(f64::MAX, f64::min);
        let longest = some.iter().max_by_key(|b| b.pulses.len());
        let laid = longest.and_then(|b| clock::lay(&b.pulses, guess, 0.0)).filter(|c| c.fits >= 0.85 && c.jitter <= 0.14);
        let Some(c) = laid else { return measured.evened(r) };
        let whole = |us: f64, level: bool| {
            let x = (us - if level { c.skew_us } else { -c.skew_us }) / c.tick_us;
            ((x - x.round()).abs() < 0.2 && (1.0..=COUNTED).contains(&x.round())).then(|| x.round() * c.tick_us)
        };
        match [whole(measured.pulse[0], true), whole(measured.pulse[1], true), whole(measured.gap[0], false), whole(measured.gap[1], false)] {
            [Some(a), Some(b), Some(d), Some(e)] => Self { pulse: [a, b], gap: [d, e], clock: Some((c.tick_us, c.skew_us)) },
            _ => measured.evened(r),
        }
    }

    /// Where a pulse and a gap are of the same two lengths, what makes all pulses longer than the gaps, or shorter, is the
    /// receiver.
    fn evened(self, r: &Rules) -> Self {
        let twin = match (r.code, r.beside) {
            (Code::PulseWidth, Beside::Opposite { .. }) => [1, 0],
            (Code::PulseWidth, Beside::Alike { .. }) => [0, 1],
            _ => return self,
        };
        let apart = |b: usize| self.pulse[b] - self.gap[twin[b]];
        let (skew, short) = ((apart(0) + apart(1)) / 4.0, self.pulse[0].min(self.gap[0]).min(self.gap[1]));
        if (apart(0) - apart(1)).abs() > 0.12 * short || skew.abs() > 0.3 * short {
            return self;
        }
        let same = |b: usize| (self.pulse[b] + self.gap[twin[b]]) / 2.0;
        Self { pulse: [same(0), same(1)], gap: [same(twin[0]), same(twin[1])], clock: None }
    }

    /// How long a pulse was meant to be.
    fn meant(&self, p: &StoredLevelDuration) -> f64 {
        let us = f64::from(p.duration_us);
        if let Some((tick, skew)) = self.clock {
            // What was added to it is taken off. A long pause, or a mark between two whole numbers, is what it is.
            let fair = (us - if p.level { skew } else { -skew }).max(1.0);
            let x = fair / tick;
            return if (0.5..=COUNTED).contains(&x) && (x - x.round()).abs() < 0.3 { x.round() * tick } else { fair };
        }
        let near = if p.level { &self.pulse } else { &self.gap }.iter().copied().min_by(|a, b| (a - us).abs().total_cmp(&(b - us).abs()));
        near.filter(|m| (m - us).abs() <= MEANT * m).unwrap_or(us)
    }
}

/// Pulses put together: neighbours of one level are one pulse, and a burst begins and ends with one that is on.
#[derive(Default)]
struct Wire {
    out: Vec<(bool, f64)>,
}

impl Wire {
    fn push(&mut self, level: bool, us: f64) {
        match self.out.last_mut() {
            Some(last) if last.0 == level => last.1 += us,
            _ => self.out.push((level, us)),
        }
    }

    fn level(&self) -> bool {
        self.out.last().is_some_and(|p| p.0)
    }

    fn done(self) -> Vec<StoredLevelDuration> {
        let on = |p: &(bool, f64)| p.0;
        let (Some(a), Some(z)) = (self.out.iter().position(on), self.out.iter().rposition(on)) else { return Vec::new() };
        // To whole µs without adding up what is cut off.
        let (mut at, mut told) = (0.0, 0u64);
        self.out[a..=z]
            .iter()
            .map(|(level, us)| {
                at += us;
                let end = at.round() as u64;
                let duration_us = u32::try_from(end - told).unwrap_or(u32::MAX).max(1);
                told = end.max(told + 1);
                StoredLevelDuration { level: *level, duration_us }
            })
            .collect()
    }
}

/// The pulses of `burst` with `bits` in the place of those of its `row`, which was read by `r`. What stands before them
/// and after them stays, a bit that is None as well, and every pulse gets the length it was meant to have. There can be
/// more bits than before, or fewer. The first `skip` pulses of the burst are left out: noise.
pub fn write(burst: &[StoredLevelDuration], r: &Rules, row: &Row, bits: &[Bit], lengths: &Lengths, skip: usize) -> Vec<StoredLevelDuration> {
    if burst.is_empty() || r.clock_us <= 0.0 {
        return Vec::new();
    }
    let raw = |b: bool| b != r.flip;
    let mut out = Wire::default();
    if r.code.is_clocked() {
        let (ticks, from) = ticks(burst, r);
        let places = on_ticks(&ticks, r);
        // How many ticks each pulse was cut into, not counting the silence on either side of the burst.
        // And the first of them.
        let (mut cut, mut head) = (vec![0usize; burst.len()], vec![0usize; burst.len()]);
        for k in (1..ticks.len() - 1).rev() {
            (cut[from[k]], head[from[k]]) = (cut[from[k]] + 1, k);
        }
        // What the receiver did to this burst: less, or more, than it did to the others.
        let mut off = [(0.0, 0.0); 2];
        for p in burst.iter().skip(skip.max(row.pulses.first().copied().unwrap_or(0))) {
            let n = (f64::from(p.duration_us) - if p.level { r.skew_us } else { -r.skew_us }) / r.clock_us;
            if n < 2.5 && n.round() >= 1.0 {
                let o = &mut off[usize::from(p.level)];
                *o = (o.0 + f64::from(p.duration_us) - n.round() * r.clock_us, o.1 + 1.0);
            }
        }
        let skew = if off[0].1 > 7.0 && off[1].1 > 7.0 { (off[1].0 / off[1].1 - off[0].0 / off[0].1) / 2.0 } else { r.skew_us };
        let us = |k: usize| {
            if k == 0 || k + 1 == ticks.len() {
                return r.clock_us;
            }
            let (p, n) = (&burst[from[k]], cut[from[k]] as f64);
            let fair = (f64::from(p.duration_us) - if p.level { skew } else { -skew }).max(1.0);
            if (fair / r.clock_us - n).abs() <= 0.3 {
                return r.clock_us;
            }
            // A pause keeps its length: its ends are a tick each. So does a mark that is no whole number of them.
            if fair > (n + 0.4) * r.clock_us && n == 3.0 && r.code != Code::Levels {
                if k == head[from[k]] + 1 { fair - 2.0 * r.clock_us } else { r.clock_us }
            } else {
                fair / n
            }
        };
        let size = if r.code == Code::Levels { 1 } else { 2 };
        let begins = |i: usize| places.get(i).map_or(ticks.len(), |p| p.1);
        // (In a differential code everything behind a bit that was changed is the other way round, up to a pause. So it is in
        // Miller code, whose levels say nothing either.)
        let turns = matches!(r.code, Code::Differential | Code::Miller);
        let pause = |k: usize| !ticks[k].0 && cut[from[k]] == 3 && f64::from(burst[from[k]].duration_us) > 2.5 * r.clock_us;
        let copy = |out: &mut Wire, range: std::ops::Range<usize>| {
            let mut turned = turns && range.start > 0 && !out.out.is_empty() && out.level() != ticks[range.start - 1].0;
            for k in range.filter(|&k| k == 0 && skip == 0 || k > 0 && from[k] >= skip) {
                turned &= !pause(k);
                out.push(ticks[k].0 != turned, us(k));
            }
        };
        let after = |i: usize| match places.get(i) {
            Some((Some(_), k)) => (k + size).min(ticks.len()),
            Some(_) => begins(i + 1),
            None => ticks.len(),
        };
        copy(&mut out, 0..begins(row.first));
        for (i, b) in bits.iter().enumerate() {
            match b {
                // What was not changed is as it was: its halves can be parts of a mark. (In Miller code a bit says whether the
                // level changes in front of the next one: every bit is written again.)
                Some(b) if r.code != Code::Miller && row.bits.get(i) == Some(&Some(*b)) => copy(&mut out, begins(row.first + i)..(begins(row.first + i) + size).min(ticks.len())),
                Some(b) => {
                    let (b, before) = (raw(*b), out.level());
                    let halves = match r.code {
                        Code::Manchester => [b, !b],
                        Code::Differential => [!before, before == b],
                        // A change in the middle of a 1, and in front of a 0 behind a 0.
                        Code::Miller => {
                            let first = before != (!b && i > 0 && bits[i - 1].map(raw) == Some(false));
                            [first, first != b]
                        }
                        _ => [b, b],
                    };
                    halves[..size].iter().for_each(|h| out.push(*h, r.clock_us));
                }
                None if i < row.bits.len() => copy(&mut out, begins(row.first + i)..begins(row.first + i + 1)),
                None => {}
            }
        }
        let end = if row.bits.is_empty() { begins(row.first) } else { after(row.first + row.bits.len() - 1) };
        copy(&mut out, end..ticks.len());
        return out.done();
    }
    // A bit is a pulse and the gap behind it, or the one before it.
    let front = r.in_front();
    let starts = |i: usize| row.pulses.get(i).map(|p| p - usize::from(front && *p > 0));
    let copy = |out: &mut Wire, range: std::ops::Range<usize>| range.filter(|i| *i >= skip).filter_map(|i| burst.get(i)).for_each(|p| out.push(p.level, lengths.meant(p)));
    let first = starts(0).unwrap_or(burst.len());
    // The last bit ends with its gap: where that is a pause it stays.
    let last = row.pulses.last().map_or(burst.len(), |p| p + 1 + usize::from(!front));
    let pause = (!front).then(|| burst.get(last.wrapping_sub(1))).flatten().filter(|p| !p.level && f64::from(p.duration_us) > 2.7 * lengths.gap[0].max(lengths.gap[1]));
    copy(&mut out, 0..first);
    for (i, b) in bits.iter().enumerate() {
        // What was not changed is as it was: the last pulse can be longer than any other, to end the frame.
        let same = row.bits.get(i) == Some(b) && (i + 1 < row.bits.len() || bits.len() == row.bits.len());
        let Some(b) = b.filter(|_| !same) else {
            if let Some(from) = starts(i) {
                copy(&mut out, from..starts(i + 1).unwrap_or(last));
            }
            continue;
        };
        let b = usize::from(raw(b));
        let (pulse, gap) = (lengths.pulse[b], lengths.gap[b]);
        if front {
            out.push(false, gap);
            out.push(true, pulse);
        } else {
            out.push(true, pulse);
            out.push(false, if i + 1 == bits.len() { pause.map_or(gap, |p| lengths.meant(p)) } else { gap });
        }
    }
    copy(&mut out, last..burst.len());
    out.done()
}

/// How well rules suit bursts.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fit {
    /// The bits, and those of them that make no sense.
    pub bits: usize,
    pub bad: usize,
    /// The share of the bursts' pulses that bits which do make sense are made of.
    pub covered: f64,
    /// The share of the bits that are the same in the copies of a press; those of the first copy count as such.
    pub alike: f64,
}

impl Fit {
    fn errors(&self) -> f64 {
        self.bad as f64 / self.bits.max(1) as f64
    }

    fn value(&self) -> f64 {
        self.covered * (0.35 + 0.65 * self.alike) - 2.0 * self.errors()
    }

    /// Nothing speaks against the rules.
    pub fn is_good(&self) -> bool {
        self.holds(0.03)
    }

    fn holds(&self, errors: f64) -> bool {
        self.bits >= 8 && self.errors() <= errors && self.covered >= 0.45 && self.alike >= 0.7
    }

    /// Whether to look no further. Most signals that are not in a Manchester code break it at every fifth bit; the
    /// other codes nearly anything fits.
    fn settles(&self, code: Code) -> bool {
        self.holds(if matches!(code, Code::Manchester | Code::Differential | Code::Miller) { 0.08 } else { 0.03 })
    }
}

/// How well `table`, read from `bursts` by `r`, holds together.
pub fn judge(bursts: &[Burst], r: &Rules, table: &Table) -> Fit {
    let (mut worth, mut there, mut same, mut both) = (0.0, 0.0, 0.0, 0.0);
    let rows = &table.rows;
    for (i, row) in rows.iter().enumerate() {
        let (good, ones) = (row.bits.iter().flatten().count(), row.bits.iter().flatten().filter(|b| **b).count());
        // One value from end to end says nothing.
        worth += row.sound as f64 * if ones == 0 || ones == good { 0.4 } else { 1.0 };
        let b = &bursts[i].pulses;
        there += if r.code.is_clocked() {
            let size = if r.code == Code::Levels { 1.0 } else { 2.0 };
            b.iter().map(|p| f64::from(p.duration_us) / r.clock_us / size).filter(|n| *n < 8.0).sum::<f64>()
        } else {
            b.iter().filter(|p| p.level).count() as f64
        };
        let Some(other) = (0..i).rev().find(|&j| bursts[j].press == bursts[i].press).map(|j| &rows[j]) else {
            // Nothing speaks against the only copy of a press: one press with two bursts of different kinds does not say
            // much where all others have one.
            (both, same) = (both + row.bits.len() as f64, same + row.bits.len() as f64);
            continue;
        };
        for c in 0..table.columns {
            if let (Some(a), Some(b)) = (row.get(c), other.get(c)) {
                both += 1.0;
                same += f64::from(u8::from(a.is_some() && a == b));
            }
        }
    }
    let bits: usize = rows.iter().map(|r| r.bits.len()).sum();
    let bad = rows.iter().flat_map(|r| &r.bits).filter(|b| b.is_none()).count();
    // A tone of pulses of one length is explained too.
    let tone: usize = if r.code.is_clocked() { 0 } else { bursts.iter().map(|b| tone(&b.pulses)).sum() };
    Fit { bits, bad, covered: ((worth + tone as f64) / there.max(1.0)).min(1.0), alike: if both > 0.0 { same / both } else { 1.0 } }
}

/// How many of these pulses, from the first on, are of one length, as their gaps are.
fn run<'a>(pulses: impl Iterator<Item = &'a StoredLevelDuration>) -> usize {
    let mut first: [Option<u32>; 2] = [None; 2];
    pulses
        .take_while(|p| {
            let usual = *first[usize::from(p.level)].get_or_insert(p.duration_us);
            p.duration_us.abs_diff(usual) * 4 <= usual
        })
        .count()
}

/// The pulses at the beginning and at the end of a burst that are of one length, as their gaps are.
fn tone(burst: &[StoredLevelDuration]) -> usize {
    [run(burst.iter()), run(burst.iter().rev())].into_iter().map(|n| n.div_ceil(2)).filter(|n| *n >= 5).sum()
}

/// A burst without most of the wake-up before it, which can have many times the pulses of what follows: so many that are
/// all of about one length, one in ten aside.
fn body(burst: &[StoredLevelDuration]) -> &[StoredLevelDuration] {
    let usual = [false, true].map(|level| {
        let mut us: Vec<u32> = burst.iter().take(33).filter(|p| p.level == level).map(|p| p.duration_us).collect();
        us.sort_unstable();
        us.get(us.len() / 2).copied().unwrap_or(0)
    });
    let (mut long, mut odd) = (0, 0);
    for (i, p) in burst.iter().enumerate() {
        let usual = usual[usize::from(p.level)];
        if p.duration_us.abs_diff(usual) * 5 > usual * 2 {
            odd += 1;
            if odd * 10 > i + 10 {
                break;
            }
        } else {
            long = i;
        }
    }
    &burst[if long >= 40 { long - 24 } else { 0 }..]
}

/// The border between short and long among lengths of one kind.
pub(crate) fn border(mut us: Vec<f64>) -> Option<f64> {
    us.sort_by(f64::total_cmp);
    if us.len() < 4 {
        return None;
    }
    // The odd ones at the ends say nothing.
    let us = &us[us.len() / 50..us.len() - us.len() / 50];
    // The widest step in proportion between two neighbours, with enough on either side of it.
    let few = (us.len() / 12).max(1);
    let (i, step) = (few..us.len() - few).map(|i| (i, us[i] / us[i - 1])).max_by(|a, b| a.1.total_cmp(&b.1))?;
    let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len() as f64;
    (step >= 1.15).then(|| (mean(&us[..i]) * mean(&us[i..])).sqrt())
}

/// A sample of the bursts: enough to find rules by, and quick with hundreds of presses.
fn sample(bursts: &[Burst]) -> Vec<Burst> {
    // Whole presses, so that their copies can be compared.
    let mut presses: Vec<usize> = bursts.iter().map(|b| b.press).collect();
    presses.dedup();
    let every = presses.len().div_ceil(16).max(1);
    let kept: Vec<usize> = presses.into_iter().step_by(every).collect();
    let mut seen = std::collections::HashMap::new();
    bursts
        .iter()
        .filter(|b| kept.contains(&b.press))
        .filter(|b| {
            let n = seen.entry(b.press).or_insert(0);
            *n += 1;
            *n <= 4
        })
        .cloned()
        .collect()
}

/// The rules for one code that suit the bursts best. `clock`: the time between ticks and the skew (µs), where one
/// is known. None: the bursts have nothing this code could mean.
pub fn fit(bursts: &[Burst], code: Code, clock: Option<(f64, f64)>) -> Option<Rules> {
    best_of(&sample(bursts), code, clock).map(|(r, _)| r)
}

fn best_of(bursts: &[Burst], code: Code, clock: Option<(f64, f64)>) -> Option<(Rules, Fit)> {
    let base = Rules { code, flip: false, clock_us: 0.0, skew_us: 0.0, beside: Beside::Fixed(0.0), line_up: LineUp::Shared, shift: 0 };
    let mut starts: Vec<Rules> = Vec::new();
    if code.is_clocked() {
        let (tick, skew) = clock.filter(|c| c.0 > 0.0)?;
        // An unlucky guess of the clock is off by two. Of clocks that fit the slowest is the clock: a faster one
        // always fits as well.
        for k in [2.0, 1.0, 0.5] {
            let clock_us = tick * k;
            // The skew of one burst is not that of all: the one that leaves the fewest bits without sense.
            let near = [skew, 0.0].into_iter().filter(|s| s.abs() < 0.4 * clock_us).chain([-0.3, -0.2, -0.1, 0.1, 0.2, 0.3].map(|s| s * clock_us));
            let bad = |skew_us: f64| bursts.iter().flat_map(|b| whole(&b.pulses, &Rules { clock_us, skew_us, ..base })).filter(|b| b.0.is_none()).count();
            let skew_us = near.min_by_key(|s| bad(*s)).unwrap_or(0.0);
            starts.push(Rules { clock_us, skew_us, ..base });
        }
    } else {
        let of = |level: bool| -> Vec<f64> {
            bursts.iter().map(|b| body(&b.pulses)).flat_map(|b| b.iter().take(b.len().max(1) - 1)).filter(|p| p.level == level).map(|p| f64::from(p.duration_us)).collect()
        };
        let border_us = border(of(code == Code::PulseWidth))?;
        let r = Rules { clock_us: border_us, ..base };
        starts.push(Rules { beside: beside(bursts, r), ..r });
    }
    let mut best: Option<(Rules, Fit)> = None;
    for r in starts {
        let f = judge(bursts, &r, &read(bursts, &r));
        if f.settles(code) {
            return Some((r, f));
        }
        if best.as_ref().is_none_or(|(_, b)| f.value() > b.value() + 0.02) {
            best = Some((r, f));
        }
    }
    best
}

/// The rules that suit the bursts best, of any code. `hint`: the code they are probably in.
pub fn guess(bursts: &[Burst], hint: Option<Code>, clock: Option<(f64, f64)>) -> Option<Rules> {
    let some = sample(bursts);
    // The codes that say the most of a signal first: any signal is levels of some length, whatever the hint.
    let order = hint.into_iter().filter(|c| *c != Code::Levels).chain([Code::Manchester, Code::PulseWidth, Code::GapLength, Code::Levels]);
    let mut best: Option<(Rules, Fit)> = None;
    for code in order {
        let Some((r, f)) = best_of(&some, code, clock) else { continue };
        if f.settles(code) {
            return Some(r);
        }
        if best.as_ref().is_none_or(|(_, b)| f.value() > b.value()) {
            best = Some((r, f));
        }
    }
    best.map(|(r, _)| r)
}

/// [`guess`] for a signal a decoder reads: `word` are bits it has, and the rules are the ones by which those are read, 0 and 1
/// as the decoder has them. Any Manchester signal can be read as differential Manchester too, and only one of the two is what
/// was sent: a checksum of the one is not whole in the other. None: no rules give these bits.
pub fn guess_as(bursts: &[Burst], hint: Option<Code>, clock: Option<(f64, f64)>, word: &[bool]) -> Option<Rules> {
    // (As few as these can be there by chance. Of a long word a part is enough: a decoder can leave bits out, and its first
    // ones can stand before the first column.)
    let long = word.len().min(40);
    let parts: Vec<&[bool]> = word.windows(long.max(1)).step_by(8).filter(|w| w.iter().any(|b| *b != w[0])).collect();
    if long < 20 || parts.is_empty() {
        return None;
    }
    let as_it_is = |rules: Rules| -> Option<Rules> {
        let table = read(bursts, &rules);
        let is = |w: &[Bit], word: &[bool], over: bool| w.iter().zip(word).all(|(a, b)| *a == Some(*b != over));
        let has = |over: bool| table.rows.iter().take(12).any(|r| r.bits.windows(long).any(|w| parts.iter().any(|word| is(w, word, over))));
        if has(false) { Some(rules) } else if has(true) { Some(Rules { flip: !rules.flip, ..rules }) } else { None }
    };
    let some = sample(bursts);
    // (What suits the bursts best need not be the code they are in.)
    guess(bursts, hint, clock).and_then(as_it_is).or_else(|| Code::ALL.into_iter().find_map(|code| as_it_is(best_of(&some, code, clock)?.0)))
}

/// The clock near `rules`' that leaves the fewest bits without sense: the middle of the best ones.
pub fn find_clock(bursts: &[Burst], rules: &Rules) -> f64 {
    let some = sample(bursts);
    let bad = |us: f64| some.iter().map(|b| whole(&b.pulses, &Rules { clock_us: us, ..*rules }).iter().filter(|b| b.0.is_none()).count()).sum::<usize>();
    let tries: Vec<(f64, usize)> = (-60..=60).map(|i| rules.clock_us * (1.0 + f64::from(i) * 0.005)).map(|us| (us, bad(us))).collect();
    let least = tries.iter().map(|t| t.1).min().unwrap_or(0);
    let best: Vec<f64> = tries.iter().filter(|t| t.1 == least).map(|t| t.0).collect();
    best.get(best.len() / 2).copied().unwrap_or(rules.clock_us)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bits(n: u64, count: usize) -> Vec<bool> {
        (0..count).rev().map(|i| n >> i & 1 == 1).collect()
    }

    /// Levels of one tick each as pulses, on ones `skew` too long; a pause (µs) can stand between them.
    fn wire(parts: &[(&[bool], u32)], tick: u32, skew: i32) -> Vec<StoredLevelDuration> {
        let mut out: Vec<StoredLevelDuration> = Vec::new();
        for (halves, pause) in parts {
            for (level, us) in halves.iter().map(|h| (*h, tick)).chain((*pause > 0).then_some((false, *pause))) {
                match out.last_mut() {
                    Some(p) if p.level == level => p.duration_us += us,
                    _ => out.push(StoredLevelDuration { level, duration_us: us }),
                }
            }
        }
        // A burst begins and ends with a pulse.
        out.drain(..out.iter().position(|p| p.level).unwrap_or(0));
        if out.last().is_some_and(|p| !p.level) {
            out.pop();
        }
        for p in &mut out {
            p.duration_us = (p.duration_us as i32 + if p.level { skew } else { -skew }) as u32;
        }
        out
    }

    fn halves(bits: &[bool]) -> Vec<bool> {
        bits.iter().flat_map(|b| [*b, !*b]).collect()
    }

    /// Manchester is differential Manchester as well: the decoder's bits say which of the two it is, and which way round.
    #[test]
    fn the_decoders_bits_say_which_code_it_is() {
        let burst = |data: u64| Burst { pulses: wire(&[(&halves(&[bits(0xFF00, 16), bits(data, 48)].concat()), 0)], 400, 30), press: data as usize & 0xFF };
        let all: Vec<Burst> = DATA.iter().map(|d| burst(*d)).collect();
        for hint in [Some(Code::Differential), Some(Code::Manchester), None] {
            let r = guess_as(&all, hint, Some((400.0, 30.0)), &bits(DATA[1], 48)).unwrap();
            assert_eq!(r.code, Code::Manchester, "{hint:?}");
            let row = &read(&all, &r).rows[1];
            assert!(values(&row.bits).windows(48).any(|w| w == bits(DATA[1], 48)), "{hint:?}");
            // What differs from one bit to the next is differential Manchester's.
            let steps: Vec<bool> = bits(DATA[1], 48).windows(2).map(|w| w[0] != w[1]).collect();
            assert_eq!(guess_as(&all, hint, Some((400.0, 30.0)), &steps).map(|r| r.code), Some(Code::Differential), "{hint:?}");
        }
        assert!(guess_as(&all, None, Some((400.0, 30.0)), &bits(0x1234_5678, 32)).is_none(), "nobody sent that");
        assert!(guess_as(&all, None, Some((400.0, 30.0)), &bits(DATA[1], 48)[..12]).is_none(), "too few to tell");
    }

    fn values(row: &[Bit]) -> Vec<bool> {
        assert!(row.iter().all(Option::is_some), "{row:?}");
        row.iter().flatten().copied().collect()
    }

    const DATA: [u64; 3] = [0x5A3C_9F01_77E2, 0x5A3C_9F02_1B40, 0x5A3C_9F03_C5D9];

    /// Every burst written again as it is, and with other, more and fewer bits, is read as it was written.
    fn written_is_read(all: &[Burst], r: &Rules) {
        let (table, lengths) = (read(all, r), Lengths::of(all, r));
        for (b, row) in all.iter().zip(&table.rows) {
            // Every bit is where its pulse is, and begins where the one before it ends.
            let (bits, at) = (whole(&b.pulses, r), places(&b.pulses, r));
            assert_eq!(bits.iter().map(|b| b.0).collect::<Vec<_>>(), at.iter().map(|b| b.0).collect::<Vec<_>>());
            let mut start = 0.0;
            for (i, p) in b.pulses.iter().enumerate() {
                let end = start + f64::from(p.duration_us);
                let within = (start - r.clock_us * if r.in_front() { 2.7 } else { 1.0 }) - 0.5..end;
                assert!(bits.iter().zip(&at).filter(|(b, _)| b.1 == i).all(|(_, a)| within.contains(&a.1) && a.2 > a.1), "{r:?}");
                start = end;
            }
            let sound: Vec<_> = at.windows(2).filter(|w| w[0].0.is_some() && w[1].0.is_some()).collect();
            assert!(sound.len() > 30 && sound.iter().all(|w| (w[0].2 - w[1].1).abs() < 0.01), "{r:?}");
            let mut other = row.bits.clone();
            other[3] = other[3].map(|b| !b);
            other[20] = other[20].map(|b| !b);
            let mut more = row.bits.clone();
            more.extend([Some(true), Some(false), Some(false)]);
            for bits in [row.bits.clone(), other, more, row.bits[..40].to_vec()] {
                let pulses = write(&b.pulses, r, row, &bits, &lengths, 0);
                assert!(pulses[0].level && pulses[pulses.len() - 1].level && pulses.windows(2).all(|w| w[0].level != w[1].level));
                let again: Vec<Bit> = whole(&pulses, r).into_iter().map(|b| b.0).collect();
                assert_eq!(&again[row.first..(row.first + bits.len()).min(again.len())], &bits[..bits.len().min(again.len() - row.first)], "{r:?}");
            }
            // As it is, it differs from what was received by what the receiver did to it.
            let same = write(&b.pulses, r, row, &row.bits, &lengths, 0);
            assert_eq!(same.len(), b.pulses.len());
            assert!(same.iter().zip(&b.pulses).all(|(a, b)| a.duration_us.abs_diff(b.duration_us) <= 70), "{r:?}");
        }
    }

    /// Miller: the level changes in the middle of a 1, and between two 0s; half a bit a tick.
    fn miller_halves(bits: &[bool]) -> Vec<bool> {
        let (mut level, mut out) = (true, Vec::new());
        for (i, &b) in bits.iter().enumerate() {
            if i > 0 && !b && !bits[i - 1] {
                level = !level;
            }
            out.push(level);
            if b {
                level = !level;
            }
            out.push(level);
        }
        out
    }

    /// Miller code behind a wake-up of 0s: read as Miller where the protocol says so, the decoder's bits found in it, and
    /// written again as it is or with other bits, read as it was written. Unhinted, nothing takes it for Miller code.
    #[test]
    fn miller_after_a_wake_up() {
        for skew in [0, 45, -60] {
            let mut all = Vec::new();
            for (press, data) in DATA.iter().enumerate() {
                for _ in 0..2 {
                    let sent = [vec![false; 12], vec![true, false, true], bits(*data, 48)].concat();
                    all.push(Burst { pulses: wire(&[(&miller_halves(&sent), 0)], 400, skew), press });
                }
            }
            let hint = Code::of(ModulationType::Miller);
            let r = guess_as(&all, hint, Some((400.0, f64::from(skew))), &bits(DATA[1], 48)).unwrap();
            assert_eq!((r.code, r.flip), (Code::Miller, false), "{r:?}");
            let table = read(&all, &r);
            for (b, row) in all.iter().zip(&table.rows) {
                let got: Vec<bool> = row.bits.iter().map(|b| b.unwrap_or(false)).collect();
                assert!(got.windows(51).any(|w| w[..3] == [true, false, true] && w[3..] == bits(DATA[b.press], 48)), "{skew}: {:?}", row.bits);
            }
            assert!(judge(&all, &r, &table).is_good(), "{skew}");
            written_is_read(&all, &r);
            assert_ne!(guess(&all, None, Some((400.0, f64::from(skew)))).map(|r| r.code), Some(Code::Miller));
        }
    }

    /// Honda V6's frame as its encoder sends it reads on the bench as its decoder has it, both copies of its block.
    #[test]
    fn a_honda_v6_frame_on_the_bench() {
        let block = 0x9E37_79B9_7F4A_7C15u64;
        let registry = crate::protocols::ProtocolRegistry::new();
        let sent = registry.get("Honda V6").unwrap().encode(&crate::protocols::DecodedSignal::new(block, 64), 0).unwrap();
        let pulses: Vec<StoredLevelDuration> = sent.iter().skip_while(|p| !p.level).map(|p| StoredLevelDuration { level: p.level, duration_us: p.duration_us }).collect();
        let all = [Burst { pulses, press: 0 }];
        let r = guess_as(&all, Code::of(ModulationType::Miller), Some((400.0, 0.0)), &bits(block, 64)).unwrap();
        assert_eq!(r.code, Code::Miller);
        // The row is what follows the last sync: `0 0 0 1 0 1` and the block. The first copy stands in front of it.
        let row: Vec<bool> = read(&all, &r).rows[0].bits.iter().map(|b| b.unwrap_or(false)).collect();
        assert_eq!(row[..70], [bits(0b000101, 6), bits(block, 64)].concat()[..]);
        let every: Vec<bool> = whole(&all[0].pulses, &r).iter().map(|b| b.0.unwrap_or(false)).collect();
        assert_eq!(every.windows(64).filter(|w| *w == bits(block, 64)).count(), 2, "both copies of the block");
    }

    #[test]
    fn manchester_after_a_wake_up_and_a_pause() {
        for skew in [0, 45, -60] {
            let mut all = Vec::new();
            for (press, data) in DATA.iter().enumerate() {
                for _ in 0..3 {
                    let pulses = wire(&[(&halves(&[true; 12]), 3_400), (&halves(&bits(*data, 48)), 0)], 250, skew);
                    all.push(Burst { pulses, press });
                }
            }
            let r = guess(&all, None, Some((251.0, f64::from(skew)))).unwrap();
            assert_eq!(r.code, Code::Manchester, "{r:?}");
            let table = read(&all, &r);
            assert!(table.columns == 48 && matches!(table.before, Before::Pause(us) if (us - 3_650.0).abs() < 350.0), "{:?}", table.before);
            for (b, row) in all.iter().zip(&table.rows) {
                assert_eq!((row.at, values(&row.bits)), (0, bits(DATA[b.press], 48)), "{r:?}");
                // The first bit begins behind the pause, the last in the last pulses.
                assert!(row.pulses.len() == 48 && (23..=26).contains(&row.pulses[0]) && row.pulses[47] + 2 >= b.pulses.len(), "{:?}", row.pulses);
            }
            assert!(judge(&all, &r, &table).is_good());
            written_is_read(&all, &r);
            written_is_read(&all, &Rules { flip: true, ..r });
            assert_eq!(values(&read(&all, &Rules { flip: true, ..r }).rows[0].bits), bits(!DATA[0], 48));
            assert_eq!(values(&read(&all, &Rules { shift: 5, ..r }).rows[0].bits), bits(DATA[0], 43));
            // Another code is no way to read it: what stands beside the pulses is no help.
            for code in [Code::PulseWidth, Code::GapLength] {
                let other = fit(&all, code, None).unwrap();
                assert!(!judge(&all, &other, &read(&all, &other)).is_good(), "{other:?}");
            }
            // A clock that is wrong shows: the pulses fit it no more.
            let wrong = Rules { clock_us: 340.0, ..r };
            assert!(!judge(&all, &wrong, &read(&all, &wrong)).is_good());
            let found = find_clock(&all, &Rules { clock_us: 262.0, ..r });
            assert!((found - 250.0).abs() < 12.0, "{found}");
        }
    }

    #[test]
    fn long_and_short_pulses_and_gaps() {
        let make = |code: Code| -> Vec<Burst> {
            let burst = |data: u64| {
                let mut out = Vec::new();
                for b in bits(data, 40) {
                    let (high, low) = match (code, b) {
                        (Code::PulseWidth, true) => (820, 300),
                        (Code::PulseWidth, false) => (290, 830),
                        (_, true) => (500, 1_950),
                        (_, false) => (500, 980),
                    };
                    out.extend([StoredLevelDuration { level: true, duration_us: high }, StoredLevelDuration { level: false, duration_us: low }]);
                }
                if code == Code::GapLength {
                    out.push(StoredLevelDuration { level: true, duration_us: 500 });
                } else {
                    out.pop();
                }
                out
            };
            DATA.iter().enumerate().flat_map(|(press, d)| (0..2).map(move |_| (press, *d))).map(|(press, d)| Burst { pulses: burst(d), press }).collect()
        };
        for code in [Code::PulseWidth, Code::GapLength] {
            let all = make(code);
            let r = guess(&all, None, None).unwrap();
            assert_eq!((r.code, r.beside), (code, if code == Code::PulseWidth { Beside::Opposite { before: false } } else { Beside::Fixed(500.0) }), "{r:?}");
            let table = read(&all, &r);
            assert_eq!((table.columns, table.before), (40, Before::Nothing));
            for (b, row) in all.iter().zip(&table.rows) {
                assert_eq!(values(&row.bits), bits(DATA[b.press], 40), "{r:?}");
            }
            written_is_read(&all, &r);
        }
    }

    /// A mark that is no whole number of ticks, in the middle of the frame, stays as it is, and so do the bits beside it.
    #[test]
    fn marks_stay_when_bits_are_changed() {
        let mut all = Vec::new();
        for (press, data) in DATA.iter().enumerate() {
            let mut pulses = wire(&[(&halves(&bits(0x5A_C3F0, 24)), 0)], 500, 12);
            for (level, duration_us) in [(false, 500), (true, 750), (false, 750), (true, 750), (false, 500)] {
                pulses.push(StoredLevelDuration { level, duration_us });
            }
            pulses.dedup_by(|b, a| a.level == b.level && { a.duration_us += b.duration_us; true });
            pulses.extend(wire(&[(&halves(&bits(*data | 1 << 47, 48)), 0)], 500, 12));
            // It begins and ends with a long carrier.
            pulses.insert(0, StoredLevelDuration { level: false, duration_us: 512 });
            pulses.insert(0, StoredLevelDuration { level: true, duration_us: 9_012 });
            pulses.extend([(false, 988), (true, 7_012)].map(|(level, duration_us)| StoredLevelDuration { level, duration_us }));
            all.push(Burst { pulses, press });
        }
        let r = guess(&all, None, Some((500.0, 12.0))).unwrap();
        let (table, lengths) = (read(&all, &r), Lengths::of(&all, &r));
        assert_eq!(r.code, Code::Manchester);
        for (b, row) in all.iter().zip(&table.rows) {
            let mark = |p: &[StoredLevelDuration]| p.iter().filter(|p| (700..=800).contains(&p.duration_us)).count();
            let mut other = row.bits.clone();
            let last = other.len() - 7;
            other[last] = other[last].map(|b| !b);
            let made = write(&b.pulses, &r, row, &other, &lengths, 0);
            assert_eq!((mark(&b.pulses), mark(&made)), (3, 3), "{made:?}");
            assert!(made[0].duration_us.abs_diff(9_000) < 7 && made[made.len() - 1].duration_us.abs_diff(7_000) < 7, "{made:?}");
            assert_eq!(b.pulses.iter().map(|p| p.duration_us).sum::<u32>().abs_diff(made.iter().map(|p| p.duration_us).sum()) / 100, 0);
        }
    }

    /// A frame that is sent three times in one go, with a mark or a short wake-up before each.
    #[test]
    fn a_burst_is_cut_where_the_frame_begins_again() {
        let mut next = 0x1234_5678_9ABC_DEF1u64;
        for mark in [true, false] {
            for skew in [0, 40, -40] {
                next = next.wrapping_mul(0x5851_F42D_4C95_7F2D).wrapping_add(1);
                let frame = bits(next >> 8 | 1 << 47, 48);
                let mut on: Vec<bool> = halves(&[true; 40]);
                for _ in 0..3 {
                    on.extend(if mark { vec![false, false, false, true, true, true] } else { halves(&[true; 9]) });
                    on.extend(halves(&frame));
                }
                let burst = wire(&[(&on, 0)], 250, skew);
                let r = Rules { code: Code::Manchester, flip: false, clock_us: 250.0, skew_us: f64::from(skew), beside: Beside::Fixed(0.0), line_up: LineUp::Shared, shift: 0 };
                let cuts = repeats(&burst, &r);
                assert_eq!(cuts.len(), 2, "{mark} {skew}");
                let ends: Vec<usize> = std::iter::once(0).chain(cuts).chain([burst.len()]).collect();
                let rows: Vec<Burst> = ends.windows(2).map(|w| Burst { pulses: burst[w[0]..w[1]].to_vec(), press: 0 }).collect();
                for b in &rows {
                    let own: Vec<Bit> = whole(&b.pulses, &r).into_iter().map(|b| b.0).collect();
                    let want: Vec<Bit> = frame[..47].iter().map(|b| Some(*b)).collect();
                    assert!(own.windows(47).any(|w| w == want), "{mark} {skew}: {own:?}");
                }
            }
        }
        // A tone, one frame, or two that are not the same are left alone.
        let r = Rules { code: Code::Manchester, flip: false, clock_us: 250.0, skew_us: 0.0, beside: Beside::Fixed(0.0), line_up: LineUp::Shared, shift: 0 };
        for on in [halves(&[true; 300]), halves(&bits(DATA[0], 48)), halves(&[bits(DATA[0], 48), bits(DATA[1] ^ 0x3333_0F0F_5A5A, 48)].concat())] {
            assert!(repeats(&wire(&[(&on, 0)], 250, 0), &r).is_empty());
        }
    }

    /// Bits as pairs of a pulse and a gap that are alike, short or long.
    fn pairs(on: impl Iterator<Item = bool>) -> Vec<StoredLevelDuration> {
        // No receiver tells every pulse the same.
        on.enumerate().flat_map(|(i, long)| [true, false].map(|level| StoredLevelDuration { level, duration_us: if long { 500 } else { 250 } + (i as u32 * 37 % 61) })).collect()
    }

    /// 320 short pairs wake the receiver up, and only 56 bits follow (Honda V0). Some presses are over before those.
    #[test]
    fn a_short_frame_behind_a_long_wake_up() {
        let mut all = Vec::new();
        for (press, data) in DATA.iter().enumerate() {
            all.push(Burst { pulses: pairs(std::iter::repeat_n(false, 320).chain([true; 4]).chain(bits(*data, 48))), press });
        }
        for press in 3..8 {
            all.push(Burst { pulses: pairs(std::iter::repeat_n(false, 320)), press });
        }
        let r = guess(&all, Some(Code::PulseWidth), Some((250.0, 0.0))).unwrap();
        assert_eq!((r.code, matches!(r.beside, Beside::Alike { .. })), (Code::PulseWidth, true), "{r:?}");
        let table = read(&all, &r);
        assert_eq!((table.columns, table.before), (52, Before::WakeUp(320)), "{r:?}");
        let presses: Vec<usize> = all.iter().map(|b| b.press).collect();
        let found = frames(&table, &presses);
        assert_eq!(found.len(), 3);
        for (press, _, f) in &found {
            assert_eq!(f[..], [vec![true; 4], bits(DATA[*press], 48)].concat());
        }
    }

    /// The frame twice, with a mark and a short wake-up between, behind a wake-up many times as long (Suzuki V0).
    #[test]
    fn a_frame_again_behind_a_long_wake_up() {
        for data in DATA {
            let mut burst = pairs(std::iter::repeat_n(false, 320).chain(bits(data | 0xF << 44, 48)));
            burst.extend([(false, 2_000), (true, 2_000)].map(|(level, duration_us)| StoredLevelDuration { level, duration_us }));
            burst.dedup_by(|b, a| a.level == b.level && { a.duration_us += b.duration_us; true });
            burst.push(StoredLevelDuration { level: false, duration_us: 250 });
            burst.extend(pairs(std::iter::repeat_n(false, 15).chain(bits(data | 0xF << 44, 48))));
            let r = Rules { code: Code::PulseWidth, flip: false, clock_us: 360.0, skew_us: 0.0, beside: Beside::Alike { before: false }, line_up: LineUp::Shared, shift: 0 };
            let cuts = repeats(&burst, &r);
            assert_eq!(cuts.len(), 1, "{cuts:?}");
            let all: Vec<Burst> = [&burst[..cuts[0]], &burst[cuts[0]..]].map(|b| Burst { pulses: b.to_vec(), press: 0 }).into();
            let table = read(&all, &r);
            assert!(table.rows.iter().all(|row| row.at == 0 && values(&row.bits[..47]) == bits(data | 0xF << 44, 48)[..47]), "{table:?}");
        }
    }

    /// One burst holds two frames, where the others have one each: the columns are those of the one frame.
    #[test]
    fn a_burst_with_two_frames_among_others() {
        let one = |data: u64| -> Vec<StoredLevelDuration> {
            let us = |level: bool, duration_us: u32| StoredLevelDuration { level, duration_us };
            let mut out: Vec<StoredLevelDuration> = (0..8).flat_map(|_| [us(true, 400), us(false, 400)]).collect();
            out.extend([us(true, 1_200), us(false, 800)]);
            out.extend(bits(data, 48).into_iter().flat_map(|b| if b { [us(true, 800), us(false, 400)] } else { [us(true, 400), us(false, 800)] }));
            out
        };
        let mut all: Vec<Burst> = (0..9).map(|i| Burst { pulses: one(DATA[i / 3]), press: i / 3 }).collect();
        all[4].pulses = [one(DATA[1]), one(DATA[1])].concat();
        let r = guess(&all, Some(Code::PulseWidth), None).unwrap();
        let table = read(&all, &r);
        assert_eq!(table.columns, 48, "{table:?}");
        for (b, row) in all.iter().zip(&table.rows) {
            assert_eq!(values(&row.bits), bits(DATA[b.press], 48));
        }
    }

    /// The bits a differential code puts on the wire depend on the level before them.
    #[test]
    fn a_differential_code_is_written_as_it_is_read() {
        let mut all = Vec::new();
        for (press, data) in DATA.iter().enumerate() {
            let mut level = false;
            let mut on: Vec<bool> = Vec::new();
            for b in std::iter::repeat_n(true, 14).chain(bits(*data, 48)) {
                level = !level;
                on.push(level);
                level = level != b;
                on.push(level);
            }
            all.push(Burst { pulses: wire(&[(&on, 0)], 300, 25), press });
        }
        let r = fit(&all, Code::Differential, Some((300.0, 25.0))).unwrap();
        let table = read(&all, &r);
        assert!(table.rows.iter().all(|r| r.at == 0 && r.first >= 10), "{table:?}");
        written_is_read(&all, &r);
    }

    #[test]
    fn one_level_for_each_bit() {
        let all: Vec<Burst> = DATA.iter().enumerate().map(|(press, d)| Burst { pulses: wire(&[(&bits(*d | 1 << 47 | 1, 48), 0)], 100, 8), press }).collect();
        let r = fit(&all, Code::Levels, Some((100.0, 8.0))).unwrap();
        for (b, row) in all.iter().zip(read(&all, &r).rows) {
            assert_eq!(values(&row.bits), bits(DATA[b.press] | 1 << 47 | 1, 48), "{r:?}");
        }
        written_is_read(&all, &r);
    }

    /// A pulse that a receiver made far too long spoils both bits it is a part of. They are two unknown bits, not one:
    /// everything behind them stays in its column.
    #[test]
    fn a_bad_pulse_moves_nothing_behind_it() {
        let bits: Vec<bool> = (0..64).map(|i| 0x9C5E_31A7_4D26_B8F1u64 >> (63 - i) & 1 == 1).collect();
        let rules = Rules { code: Code::Manchester, flip: false, clock_us: 100.0, skew_us: 0.0, beside: Beside::Fixed(0.0), line_up: LineUp::Starts, shift: 0 };
        let clean = wire(&[(&halves(&bits), 0)], 100, 0);
        let mut seen = 0;
        for i in (4..clean.len() - 4).filter(|&i| clean[i].duration_us == 200) {
            let mut bad = clean.clone();
            bad[i].duration_us = 240;
            let read: Vec<Bit> = whole(&bad, &rules).into_iter().map(|b| b.0).collect();
            assert_eq!(read.len(), bits.len(), "pulse {i}");
            let wrong: Vec<usize> = (0..bits.len()).filter(|&k| read[k] != Some(bits[k])).collect();
            assert!(wrong.iter().all(|&k| read[k].is_none()) && wrong.len() == 2 && wrong[1] == wrong[0] + 1, "pulse {i}: {wrong:?}");
            seen += 1;
        }
        assert!(seen > 15);
    }

    /// Each bit of a frame says where the frame is, and most are right, whatever the reading lost at its beginning.
    #[test]
    fn most_bits_say_where_the_frame_is() {
        let place = |from: f64| (Some(true), from, from + 200.0);
        // Three bits before the frame, which begins at 600; its second bit was lost.
        let read: Vec<(Bit, f64, f64)> = [0.0, 200.0, 400.0, 600.0].into_iter().chain((0..20).map(|n| 1000.0 + 200.0 * f64::from(n))).map(place).collect();
        let frame = |late: f64| FrameAt { bits: (0..22).map(|n| (true, Some(600.0 + late + 200.0 * f64::from(n)))).collect(), sure: 22, damaged: false };
        assert_eq!(before(&read, &frame(0.0), 100.0), Some(2));
        // With two bits that are known and not there, the frame begins two bits earlier.
        let mut longer = frame(0.0);
        longer.bits.splice(0..0, [(true, None), (false, None)]);
        assert_eq!(before(&read, &longer, 100.0), Some(0));
        // Half a bit off everywhere, or far too few of them: nothing is known.
        assert_eq!(before(&read, &frame(100.0), 100.0), None);
        assert_eq!(before(&read[..2], &frame(0.0), 100.0), None);
        assert_eq!(before(&[], &frame(0.0), 100.0), None);
    }

    /// Bursts whose frames a decoder has read are lined up by them, whatever stands before the frames; the first bits of one
    /// came in damaged, and one of two copies failed its check. A copy that was not read is lined up with the one that was.
    #[test]
    fn bursts_are_lined_up_by_the_frames_that_were_read() {
        let code = |n: u64| 0x9C5E << 32 | (n.wrapping_mul(0x9E37_79B9_7F4A_7C15) >> 32);
        let burst = |before: &str, data: u64, from: usize, press: usize| {
            let bits: Vec<bool> = before.chars().map(|c| c == '1').chain((from..48).map(|i| data >> (47 - i) & 1 == 1)).collect();
            Burst { pulses: wire(&[(&halves(&bits), 0)], 250, 0), press }
        };
        let at = |before: &str, data: u64, missing: usize, damaged: bool| {
            let us = |n: usize| (n >= missing).then(|| (before.len() + n - missing) as f64 * 500.0);
            Some(FrameAt { bits: (0..48).map(|n| (data >> (47 - n) & 1 == 1, us(n))).collect(), sure: 48, damaged })
        };
        let bursts = [
            burst("101101", code(1), 0, 0),
            burst("10", code(1) ^ 1 << 20, 0, 0),
            burst("1110010111010", code(2), 0, 1),
            burst("1001", code(3), 7, 2),
            burst("1011", code(3), 0, 2),
        ];
        let frames = [at("101101", code(1), 0, false), at("10", code(1) ^ 1 << 20, 0, true), at("1110010111010", code(2), 0, false), at("1001", code(3), 7, false), None];
        let rules = Rules { code: Code::Manchester, flip: false, clock_us: 250.0, skew_us: 0.0, beside: Beside::Fixed(0.0), line_up: LineUp::Shared, shift: 0 };
        let table = read_by(&bursts, &rules, &frames);
        // The column of the frames' first bit, and what each row has from there on.
        let first = |row: usize, n: u64| {
            let r = &table.rows[row];
            let want: Vec<Bit> = (0..48).rev().map(|i| Some(code(n) >> i & 1 == 1)).collect();
            (0..r.bits.len()).find(|&k| r.bits[k..].starts_with(&want[8..])).map(|k| r.at + k - 8)
        };
        let column = first(0, 1).unwrap();
        assert_eq!([first(2, 2), first(3, 3), first(4, 3)], [Some(column); 3], "{table:?}");
        // What was read in the place of the lost bits is not the frame's, and the damaged copy does not stand for its press.
        assert!((0..column + 7).all(|c| table.rows[3].get(c).flatten().is_none()));
        // But the decoder knows them.
        assert!((0..48).all(|n| table.rows[3].bit(column + n) == Some(code(3) >> (47 - n) & 1 == 1)) && table.rows[4].told.is_empty());
        assert!(table.rows[1].damaged && !table.rows[0].damaged);
        let best: Vec<(usize, usize)> = columns(&table, &[0, 0, 1, 2, 2], |_| None).presses;
        assert_eq!(best, [(0, 0), (1, 2), (2, 4)]);
    }

    /// A long wake-up reads as ones or as zeros, by the half bit the reading began with: the data behind it stands in the
    /// same columns all the same. What is no wake-up stays as it was read.
    #[test]
    fn a_wake_up_is_one_whichever_half_it_was_read_from() {
        let data = |n: u64| (0..60).map(move |i| Some(if (20..44).contains(&i) { 0x5A_3C71u32 >> (i - 20) & 1 == 1 } else { (n.wrapping_mul(0x9E37_79B9_7F4A_7C15) >> i) & 1 == 1 }));
        let row = |wake: bool, long: usize, n: u64| -> Vec<(Bit, usize)> {
            let mark = wake.then_some(None);
            let bits: Vec<Bit> = std::iter::repeat_n(Some(wake), long).chain(mark).chain([Some(!wake && n > 99)]).chain(data(n)).collect();
            bits.into_iter().enumerate().map(|(i, b)| (b, i)).collect()
        };
        let mut rows = vec![row(false, 41, 1), row(true, 40, 2), row(false, 41, 3), row(false, 43, 4), row(true, 39, 5)];
        let before = rows.clone();
        one_wake_up(&mut rows);
        assert_eq!([&rows[0], &rows[2], &rows[3]], [&before[0], &before[2], &before[3]]);
        for (i, long) in [(1, 40), (4, 39)] {
            assert!(rows[i][..long].iter().all(|b| b.0 == Some(false)) && rows[i][long..] == before[i][long..], "row {i}");
        }
        let o = offsets(&rows, &[0, 1, 2, 3, 4], LineUp::Shared);
        let ends: Vec<isize> = o.iter().zip(&rows).map(|(o, r)| o + r.len() as isize).collect();
        assert!(ends.iter().all(|e| *e == ends[0]), "{ends:?}");
        // Short runs are data.
        let mut short = vec![row(false, 15, 1), row(true, 15, 2)];
        let as_read = short.clone();
        one_wake_up(&mut short);
        assert_eq!(short, as_read);
    }

    /// Wake-ups of different lengths, and a burst whose beginning was missed: the data still stands in line.
    #[test]
    fn bursts_are_lined_up_by_what_they_share() {
        let mut all: Vec<Burst> = Vec::new();
        for (press, data) in DATA.iter().enumerate() {
            for wake in [40, 52, 33] {
                let on: Vec<bool> = halves(&vec![false; wake]).into_iter().chain(halves(&bits(*data | 1 << 47, 48))).collect();
                all.push(Burst { pulses: wire(&[(&on, 0)], 250, 20), press });
            }
        }
        // From somewhere in its data on.
        let cut = all[4].pulses[121..].to_vec();
        all.push(Burst { pulses: cut, press: 1 });
        let r = guess(&all, None, Some((250.0, 20.0))).unwrap();
        let table = read(&all, &r);
        assert!(r.code == Code::Manchester && matches!(table.before, Before::WakeUp(n) if n >= 30), "{r:?} {:?}", table.before);
        assert_eq!(table.columns, 48);
        for (b, row) in all.iter().zip(&table.rows) {
            let sent = bits(DATA[b.press] | 1 << 47, 48);
            assert_eq!(values(&row.bits), sent[row.at..], "{row:?}");
        }
        assert!(table.rows[..9].iter().all(|r| r.at == 0) && table.rows[9].at > 0);
        // By their starts they are not in line.
        let starts = read(&all, &Rules { line_up: LineUp::Starts, ..r });
        assert!(judge(&all, &r, &starts).alike < 0.9 && judge(&all, &r, &table).alike == 1.0);
        let ends = read(&all, &Rules { line_up: LineUp::Ends, ..r });
        assert_eq!(judge(&all, &r, &ends).alike, 1.0);
        assert_eq!(read(&[], &r).columns, 0);
        assert_eq!(read(&all, &Rules { clock_us: 0.0, ..r }).columns, 0);
    }

    #[test]
    fn what_the_columns_do() {
        // A number of 16 bits, the button in 4, a count in 12, and 16 bits that depend on it all.
        let sent = |button: u64, count: u64| {
            let front = 0x9C5E << 16 | button << 12 | count;
            let mix = (front.wrapping_mul(0x9E37_79B9_7F4A_7C15) >> 40) & 0xFFFF;
            bits(1 << 48 | front << 16 | mix, 49)
        };
        let pressed = [1, 1, 2, 2, 4, 4, 8, 8, 1, 2, 4, 8, 1, 2];
        let mut all = Vec::new();
        for (press, button) in pressed.iter().enumerate() {
            for copy in 0..3 {
                let mut pulses = wire(&[(&halves(&sent(*button, 0x3FA + press as u64)), 0)], 250, 0);
                // One copy of each press is damaged.
                if copy == 1 {
                    pulses[30].duration_us = 1_400;
                }
                all.push(Burst { pulses, press });
            }
        }
        let r = guess(&all, None, Some((250.0, 0.0))).unwrap();
        let table = read(&all, &r);
        let presses: Vec<usize> = all.iter().map(|b| b.press).collect();
        let c = columns(&table, &presses, |p| Some(pressed[p].to_string()));
        assert_eq!((c.presses.len(), table.columns), (14, 49));
        assert!(c.presses.iter().all(|(_, row)| table.rows[*row].bits.iter().all(Option::is_some)), "the damaged copies are passed over");
        let class = |bit: usize| c.fields.iter().find(|f| (f.start..f.start + f.len).contains(&bit)).map(|f| f.class);
        assert_eq!(class(5), Some(Class::Fixed));
        assert!(matches!(class(18), Some(Class::Group { .. })), "{:?}", c.fields);
        assert!(matches!(class(32), Some(Class::Counter(0))), "{:?}", c.fields);
        assert_eq!(class(40), Some(Class::Varies));
        assert_eq!((c.odd[5], c.odd[32]), (0, 7));
        // One press says nothing of what changes.
        assert!(columns(&read(&all[..3], &r), &[0, 0, 0], |_| None).fields.is_empty());
        assert!(columns(&read(&[], &r), &[], |_| None).presses.is_empty());
    }

    /// `KAT_OPEN=<file or folder>`: how often the rules found for a remote give the bits its decoder reads.
    #[test]
    #[ignore = "reads what KAT_OPEN holds"]
    fn as_the_decoders_read() {
        use crate::parts;
        use std::collections::BTreeMap;
        let Some(root) = std::env::var_os("KAT_OPEN").map(std::path::PathBuf::from) else { return };
        let mut files = vec![root];
        let mut all: BTreeMap<String, [usize; 4]> = BTreeMap::new();
        let mut good = [[0usize; 2]; 2];
        while let Some(f) = files.pop() {
            if f.is_dir() {
                files.extend(std::fs::read_dir(&f).unwrap().flatten().map(|e| e.path()));
                continue;
            }
            let Ok(rec) = crate::recording::open(&f) else { continue };
            for (protocol, _, presses) in rec.remotes() {
                let mut bursts = Vec::new();
                let mut frames = Vec::new();
                for &p in presses.iter().take(20) {
                    for &f in rec.presses[p].frames.iter().take(4).filter(|&&f| !rec.frames[f].pulses.is_empty()) {
                        bursts.push(Burst { pulses: parts::stored(&rec, rec.frames[f].pulses.clone()), press: p });
                        frames.push(f);
                    }
                }
                let Some(&first) = frames.first() else { continue };
                let Some(decoder) = crate::recording::registry().get(&protocol) else { continue };
                let te = f64::from(decoder.timing().te_short);
                let lay = |te: f64| crate::analysis::clock::lay(&bursts[0].pulses, te, 0.0).map(|c| (c.tick_us, c.skew_us));
                let coding = crate::protocols::protocol_info(&protocol).map(|i| i.encoding);
                let e = all.entry(format!("{protocol} ({})", coding.map(|c| c.to_string()).unwrap_or_default())).or_default();
                let unknown = parts::unknown(&rec, rec.frames[first].pulses.clone());
                let own = unknown.te().map(|t| (t.te_us, t.skew_us));
                for (k, r) in [guess(&bursts, coding.and_then(Code::of), lay(te).or(own)), guess(&bursts, Code::guessed(&unknown.timing.coding), own)].into_iter().enumerate() {
                    for (b, &f) in bursts.iter().zip(&frames) {
                        let Some(line) = rec.line(f).filter(|l| l.matched) else { continue };
                        let want: Vec<bool> = line.frame().iter().take(40).map(|s| s.bit).collect();
                        let got: Vec<Bit> = r.map(|r| whole(&b.pulses, &r).iter().map(|b| b.0).collect()).unwrap_or_default();
                        let has = |flip: bool| got.windows(want.len()).any(|w| w.iter().zip(&want).all(|(a, b)| *a == Some(*b != flip)));
                        if std::env::var_os("KAT_MISS").is_some() && e[k * 2] == e[k * 2 + 1] && !(has(false) || has(true)) {
                            let text = |b: &[Bit]| b.iter().map(|b| match b { Some(true) => '1', Some(false) => '0', None => '.' }).collect::<String>();
                            let us: Vec<i64> = b.pulses.iter().take(26).map(|p| i64::from(p.duration_us) * if p.level { 1 } else { -1 }).collect();
                            println!("MISS {protocol} {k} in {}: {r:?}\n  want {}\n  got  {}\n  {us:?}", rec.name, want.iter().map(|b| if *b { '1' } else { '0' }).collect::<String>(), text(&got));
                        }
                        e[k * 2] += 1;
                        e[k * 2 + 1] += usize::from(want.len() >= 8 && (has(false) || has(true)));
                    }
                    // Lined up and cut, the copies of a press are the same.
                    if let Some(f) = r.map(|r| judge(&bursts, &r, &read(&bursts, &r))) {
                        good[k][0] += 1;
                        good[k][1] += usize::from(f.is_good());
                    }
                    if std::env::var_os("KAT_SHOW").is_some() {
                        println!("{} {protocol} {k}: {r:?} {:?}", rec.name, r.map(|r| (read(&bursts, &r).before, judge(&bursts, &r, &read(&bursts, &r)))));
                    }
                }
            }
        }
        println!("GOOD {}|{}|{}|{}", good[0][0], good[0][1], good[1][0], good[1][1]);
        for (name, [n, a, m, b]) in &all {
            println!("RULES {name}|{n}|{a}|{m}|{b}");
        }
    }
}
