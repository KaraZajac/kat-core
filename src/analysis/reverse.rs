//! From pulses to bits by hand: a clock, a line code and a place to begin, laid over many bursts at once. What
//! Analyze guesses for one capture ([`super::signal`]) can be set here, and seen to be right or wrong.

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
}

impl Code {
    pub const ALL: [Code; 5] = [Code::Manchester, Code::Differential, Code::PulseWidth, Code::GapLength, Code::Levels];

    /// Its bits are cut by a clock. In the others a bit is a pulse, and long or short.
    pub fn is_clocked(self) -> bool {
        matches!(self, Code::Manchester | Code::Differential | Code::Levels)
    }

    /// The code a protocol is known to use.
    pub fn of(coding: ModulationType) -> Option<Self> {
        match coding {
            ModulationType::Manchester => Some(Code::Manchester),
            ModulationType::DifferentialManchester => Some(Code::Differential),
            ModulationType::Pwm => Some(Code::PulseWidth),
            ModulationType::Nrz => Some(Code::Levels),
            ModulationType::Miller | ModulationType::Unknown => None,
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

/// A bit of a burst: what it is, and `None` where the pulses make no sense by the rules.
pub type Bit = Option<bool>;

/// A burst to be read, and the press (or signal) it is a copy of.
#[derive(Debug, Clone)]
pub struct Burst {
    pub pulses: Vec<StoredLevelDuration>,
    pub press: usize,
}

/// The bits of one burst, and the column its first one stands in.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Row {
    pub at: usize,
    pub bits: Vec<Bit>,
    /// The pulse of the burst each bit begins in.
    pub pulses: Vec<usize>,
    /// The bits of the whole burst that make sense, with those before the first column and after the last.
    pub sound: usize,
}

impl Row {
    /// The bit in a column; None: the burst has none there.
    pub fn get(&self, column: usize) -> Option<Bit> {
        self.bits.get(column.checked_sub(self.at)?).copied()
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

/// One tick of a burst: its level, and whether it can be half of a bit: the middle of a pause cannot.
type Tick = (bool, bool);

/// The burst cut into ticks. A tick of silence stands before it and after it: either can hold half a bit. With
/// each tick the pulse it is from.
fn ticks(burst: &[StoredLevelDuration], r: &Rules) -> (Vec<Tick>, Vec<usize>) {
    let most = if r.code == Code::Levels { LEVELS_RUN } else { 2.0 };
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

fn clocked(burst: &[StoredLevelDuration], r: &Rules) -> Vec<(Bit, usize)> {
    let (ticks, from) = ticks(burst, r);
    // What the burst itself has ends with its last pulse.
    let last = ticks.len() - 1;
    if r.code == Code::Levels {
        return (1..last).map(|k| (ticks[k].1.then_some(ticks[k].0), from[k])).collect();
    }
    // The bit of the two halves at `k`, if they are one.
    let bit = |k: usize| -> Bit {
        let (a, b) = (ticks.get(k)?, ticks.get(k + 1)?);
        let sound = a.1 && b.1;
        match r.code {
            Code::Manchester => (sound && a.0 != b.0).then_some(a.0),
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
        bits.push((b, from[k]));
        // Behind a sync mark the bits can stand half a bit further.
        k = if b.is_some() { k + 2 } else { phase((k + 1..k + 4).find(|&i| bit(i).is_some()).unwrap_or(k + 3)) };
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
            let place = |i: usize, model: usize| {
                // Bursts mostly begin or end together: elsewhere it takes more to be believed. Of two places that are
                // as good the nearer.
                let ends = long(model) - long(i);
                let usual = |o: isize| if o == ends { END } else if o == 0 { BEGIN } else { 0 };
                (-long(i).min(400)..=long(model).min(400)).max_by_key(|&o| (packed[model].agreement(&packed[i], o) + usual(o), -o.abs())).unwrap_or(0)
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
                let press = if m == first { 0 } else { place(m, first) };
                for &i in c {
                    out[i] = press + if i == m { 0 } else { place(i, m) };
                }
            }
            out
        }
    }
}

/// Read bursts by the rules, and line them up.
pub fn read(bursts: &[Burst], r: &Rules) -> Table {
    let rows: Vec<Vec<(Bit, usize)>> = bursts.iter().map(|b| whole(&b.pulses, r)).collect();
    let presses: Vec<usize> = bursts.iter().map(|b| b.press).collect();
    let mut offsets = offsets(&rows, &presses, r.line_up);
    let least = offsets.iter().zip(&rows).filter(|(_, r)| !r.is_empty()).map(|(o, _)| *o).min().unwrap_or(0);
    offsets.iter_mut().for_each(|o| *o = (*o - least).max(0));
    let columns = offsets.iter().zip(&rows).map(|(o, r)| *o as usize + r.len()).max().unwrap_or(0);
    let get = |row: usize, column: usize| column.checked_sub(offsets[row] as usize).and_then(|i| rows[row].get(i));

    let there = |c: usize| (0..rows.len()).filter_map(|i| get(i, c)).count();
    let most = |c: usize, what: &dyn Fn(&Bit) -> bool| {
        let n = (0..rows.len()).filter_map(|i| get(i, c)).filter(|b| what(&b.0)).count();
        n * 5 > there(c) * 3 && there(c) * 3 >= rows.len()
    };
    // Not before half of the bursts have begun, and not on when nearly all have ended.
    let begun = (0..columns).find(|&c| there(c) * 2 >= rows.len()).unwrap_or(0);
    let columns = (0..columns).rev().find(|&c| there(c) * 5 >= rows.len()).map_or(0, |c| c + 1);
    // Nor from where on nothing makes sense in most: the wake-up of the next frame, sent right behind this one.
    let none = |c: usize| most(c, &|b| b.is_none());
    let columns = (columns / 2..columns.saturating_sub(2)).find(|&c| (c..c + 3).all(none)).unwrap_or(columns);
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
    let same = run(first);
    if same >= WAKE_UP && columns - first - same >= WAKE_UP {
        (first, before) = (first + same, Before::WakeUp(same));
    }
    let first = (first as i64 + i64::from(r.shift)).clamp(0, columns as i64) as usize;
    let cut = rows.iter().zip(&offsets).map(|(row, o)| {
        let o = *o as usize;
        let shown = first.saturating_sub(o).min(row.len())..columns.saturating_sub(o).min(row.len());
        let (bits, pulses) = row.get(shown).unwrap_or(&[]).iter().copied().unzip();
        Row { at: o.saturating_sub(first), bits, pulses, sound: row.iter().filter(|b| b.0.is_some()).count() }
    });
    let rows: Vec<Row> = cut.collect();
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

/// Look at what each column does. `presses`: the press each row is a copy of. `button`: what was pressed, where that
/// is known.
pub fn columns(table: &Table, presses: &[usize], button: impl Fn(usize) -> Option<String>) -> Columns {
    let mut best: Vec<(usize, usize)> = Vec::new();
    let holes = |row: usize| {
        let r = &table.rows[row];
        table.columns - r.bits.iter().flatten().count()
    };
    for (row, &press) in presses.iter().enumerate().take(table.rows.len()) {
        match best.iter_mut().find(|b| b.0 == press) {
            Some(b) if holes(row) < holes(b.1) => b.1 = row,
            Some(_) => {}
            None => best.push((press, row)),
        }
    }
    let odd = (0..table.columns)
        .map(|c| {
            let (mut ones, mut zeros) = (0, 0);
            for b in best.iter().filter_map(|(_, row)| table.rows[*row].get(c).flatten()) {
                if b { ones += 1 } else { zeros += 1 }
            }
            ones.min(zeros)
        })
        .collect();
    // Only presses that are whole can be compared: up to where nearly all of them reach.
    let ends = |row: usize| table.rows[row].bits.iter().take_while(|b| b.is_some()).count() * usize::from(table.rows[row].at == 0);
    let mut reach: Vec<usize> = best.iter().map(|b| ends(b.1)).filter(|n| *n >= 8).collect();
    reach.sort_unstable();
    let bits = reach.get(reach.len() / 5).copied().unwrap_or(0);
    let whole = best.iter().filter(|b| bits > 0 && ends(b.1) >= bits).map(|(press, row)| Frame {
        name: press.to_string(),
        group: button(*press),
        bits: table.rows[*row].bits.iter().take(bits).flatten().copied().collect(),
    });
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

/// How well rules suit bursts.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fit {
    /// The bits, and those of them that make no sense.
    pub bits: usize,
    pub bad: usize,
    /// The share of the bursts' pulses that bits which do make sense are made of.
    pub covered: f64,
    /// The share of the bits that are the same in the copies of a press; 1 when there is one copy of each.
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
        self.holds(if matches!(code, Code::Manchester | Code::Differential) { 0.08 } else { 0.03 })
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
        let Some(other) = (0..i).rev().find(|&j| bursts[j].press == bursts[i].press).map(|j| &rows[j]) else { continue };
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

/// The pulses at the beginning and at the end of a burst that are of one length, as their gaps are.
fn tone(burst: &[StoredLevelDuration]) -> usize {
    let run = |pulses: &mut dyn Iterator<Item = &StoredLevelDuration>| {
        let mut first: [Option<u32>; 2] = [None; 2];
        let same = pulses.take_while(|p| {
            let usual = *first[usize::from(p.level)].get_or_insert(p.duration_us);
            p.duration_us.abs_diff(usual) * 4 <= usual
        });
        same.filter(|p| p.level).count()
    };
    let (front, back) = (run(&mut burst.iter()), run(&mut burst.iter().rev()));
    [front, back].into_iter().filter(|n| *n >= 5).sum()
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
    let every = presses.len().div_ceil(16);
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
            bursts.iter().flat_map(|b| b.pulses.iter().take(b.pulses.len().max(1) - 1)).filter(|p| p.level == level).map(|p| f64::from(p.duration_us)).collect()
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

    fn values(row: &[Bit]) -> Vec<bool> {
        assert!(row.iter().all(Option::is_some), "{row:?}");
        row.iter().flatten().copied().collect()
    }

    const DATA: [u64; 3] = [0x5A3C_9F01_77E2, 0x5A3C_9F02_1B40, 0x5A3C_9F03_C5D9];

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
        }
    }

    #[test]
    fn one_level_for_each_bit() {
        let all: Vec<Burst> = DATA.iter().enumerate().map(|(press, d)| Burst { pulses: wire(&[(&bits(*d | 1 << 47 | 1, 48), 0)], 100, 8), press }).collect();
        let r = fit(&all, Code::Levels, Some((100.0, 8.0))).unwrap();
        for (b, row) in all.iter().zip(read(&all, &r).rows) {
            assert_eq!(values(&row.bits), bits(DATA[b.press] | 1 << 47 | 1, 48), "{r:?}");
        }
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
