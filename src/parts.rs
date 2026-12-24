//! What a recording holds: the presses decoders read, and the signals none of them does.

use crate::analysis::clock::{self, Clock};
use crate::analysis::reverse::{self, Rules};
use crate::analysis::signal::{self, KnownTiming, Row, RowKind, SignalReport, Source};
use crate::analysis::timing::LineCoding;
use crate::capture::{ModulationType, RfModulation, StoredLevelDuration};
use crate::lines::{Line, Symbol};
use crate::protocols::{self, ProtocolTiming};
use crate::radio::LevelDuration;
use crate::recording::{registry, Recording};
use std::collections::HashMap;
use std::ops::Range;
use std::sync::OnceLock;

/// Signals closer together than this (µs) belong together, as the copies of a press do.
const TOGETHER_US: u64 = 700_000;
/// A signal nothing reads has at least this many pulses, and this many bits where they can be told.
const MIN_PULSES: usize = 24;
const MIN_BITS: usize = 16;
/// The share of its pulses that are within this much of a data width, or of a whole number of ticks.
const KEPT: f64 = 0.8;
const TIGHT: f64 = 0.15;
/// A pause (µs) between two pieces of a [`stretch`].
const BETWEEN_US: u32 = 8_000;
/// Pulses looked at together to tell a signal from noise, how much longer one pulse of a kind can be than
/// another, and a pause (µs) that ends a stretch.
const WINDOW: usize = 32;
const ALIKE: f64 = 1.25;
const PAUSE_US: u32 = 1_500;
/// A mark before a frame is shorter than this (µs); a longer pulse is what a receiver makes of silence.
const MARK_US: u32 = 20_000;
/// Of what is before a press this much (µs) can be a part of it.
const LEAD_US: u64 = 1_200_000;
/// A tone this long (µs) before a press is its wake-up.
const WAKES_US: u64 = 40_000;
/// How often what is left over is searched once more, for another kind of signal.
const SEARCHES: usize = 8;

/// One copy of a signal: its pulses in [`Recording::pulses`], and the frame a decoder read in them.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Copy {
    pub pulses: Range<usize>,
    pub frame: Option<usize>,
}

/// A press of a button, or a signal no decoder reads.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Part {
    /// The press it is, among [`Recording::presses`]. None: nothing reads it.
    pub press: Option<usize>,
    pub start_us: u64,
    pub end_us: u64,
    /// In the order they were sent; never empty.
    pub copies: Vec<Copy>,
}

/// The pulses as the analysis takes them.
pub fn stored(rec: &Recording, at: Range<usize>) -> Vec<StoredLevelDuration> {
    rec.pulses[at].iter().map(|p| StoredLevelDuration { level: p.level, duration_us: p.duration_us }).collect()
}

/// Everything in `rec` worth a look by itself, in the order it was sent.
pub fn parts(rec: &Recording) -> Vec<Part> {
    let at = |us: u64| rec.pulse_at(us).unwrap_or(rec.pulses.len());
    let mut out: Vec<Part> = Vec::new();
    // Where decoders read something.
    let mut taken: Vec<Range<usize>> = Vec::new();
    for (i, press) in rec.presses.iter().enumerate() {
        let mut copies: Vec<Copy> = press.frames.iter().map(|&f| Copy { pulses: rec.frames[f].pulses.clone(), frame: Some(f) }).collect();
        // Copies the decoder did not report, or could not read.
        for b in &rec.bursts {
            if b.end_us > press.start_us && b.start_us < press.end_us {
                let pulses = at(b.start_us)..at(b.end_us.saturating_sub(1)).saturating_add(1).min(rec.pulses.len());
                if pulses.len() >= MIN_PULSES && copies.iter().all(|c| c.pulses.end <= pulses.start || c.pulses.start >= pulses.end) {
                    copies.push(Copy { pulses, frame: None });
                }
            }
        }
        copies.retain(|c| !c.pulses.is_empty());
        copies.sort_by_key(|c| c.pulses.start);
        let (Some(first), Some(last)) = (copies.first(), copies.last()) else { continue };
        taken.push(first.pulses.start..last.pulses.end);
        out.push(Part { press: Some(i), start_us: press.start_us, end_us: press.end_us, copies });
    }
    taken.sort_by_key(|r| r.start);
    let mut from = 0;
    let mut left: Vec<Range<usize>> = Vec::new();
    for t in taken {
        if t.start > from {
            left.push(from..t.start);
        }
        from = from.max(t.end);
    }
    left.push(from.min(rec.pulses.len())..rec.pulses.len());
    let mut found = Vec::new();
    for region in left {
        search(rec, region, &mut found);
    }
    // And the bursts that keep the clock of a remote heard here, however damaged.
    let clocks: Vec<Vec<u32>> = out.iter().map(|p| clocks_of(rec, p)).collect();
    for b in rec.bursts.iter().filter(|b| b.frame.is_none() && b.path.is_none()) {
        let pulses = at(b.start_us)..at(b.end_us.saturating_sub(1)).saturating_add(1).min(rec.pulses.len());
        let free = |r: &Range<usize>| r.end <= pulses.start || r.start >= pulses.end;
        let near = out.iter().zip(&clocks).min_by_key(|(p, _)| b.start_us.saturating_sub(p.end_us).max(p.start_us.saturating_sub(b.end_us)));
        let clock = near.and_then(|(_, c)| c.first().copied());
        let new = found.iter().all(|(r, _)| free(r)) && out.iter().all(|p| p.copies.iter().all(|c| free(&c.pulses)));
        // Without the noise that can stand before it and after it.
        let kept = regular(&rec.pulses[pulses.clone()]);
        let (Some(te), Some(first), Some(last)) = (clock.filter(|_| new), kept.first(), kept.last()) else { continue };
        if kept.iter().map(|r| r.len()).sum::<usize>() * 2 > last.end - first.start {
            found.push((pulses.start + first.start..pulses.start + last.end, f64::from(te)));
        }
    }
    found.sort_by_key(|(pulses, _)| pulses.start);
    // The wake-up before a press and the copies a decoder passed over belong to the press: they are near it,
    // on its clock. From the ones next to it outwards, so that a row of them is taken whole.
    loop {
        let near = |(pulses, clock): &(Range<usize>, f64)| {
            let (a, b) = (rec.starts[pulses.start], rec.starts[pulses.end]);
            let gap = |p: &Part| a.saturating_sub(p.end_us).max(p.start_us.saturating_sub(b));
            // (A tone right before it is one whatever its clock: a remote can wake its receiver with other pulses.)
            let tone = || even(&stored(rec, pulses.clone()));
            let fits = |i: usize| clocks[i].iter().any(|te| same_clock(*clock, f64::from(*te))) || out[i].start_us >= b && gap(&out[i]) < WAKES_US && tone();
            (0..out.len()).filter(|&i| gap(&out[i]) < TOGETHER_US && fits(i)).min_by_key(|&i| gap(&out[i]))
        };
        let Some((k, i)) = found.iter().enumerate().find_map(|(k, f)| near(f).map(|i| (k, i))) else { break };
        let (pulses, _) = found.remove(k);
        let p = &mut out[i];
        (p.start_us, p.end_us) = (p.start_us.min(rec.starts[pulses.start]), p.end_us.max(rec.starts[pulses.end]));
        p.copies.push(Copy { pulses, frame: None });
    }
    for p in &mut out {
        p.copies.sort_by_key(|c| c.pulses.start);
    }
    let read = out.len();
    for (pulses, _) in found {
        let (start_us, end_us) = (rec.starts[pulses.start], rec.starts[pulses.end]);
        match out[read..].last_mut() {
            Some(p) if start_us.saturating_sub(p.end_us) < TOGETHER_US => {
                p.end_us = end_us;
                p.copies.push(Copy { pulses, frame: None });
            }
            _ => out.push(Part { press: None, start_us, end_us, copies: vec![Copy { pulses, frame: None }] }),
        }
    }
    out.sort_by_key(|p| p.start_us);
    out
}

/// The short pulses (µs) the protocol of a press is sent with.
fn clocks_of(rec: &Recording, part: &Part) -> Vec<u32> {
    let decoder = part.copies.iter().find_map(|c| c.frame).and_then(|f| registry().get(&rec.frames[f].protocol));
    decoder.map(|d| std::iter::once(d.timing()).chain(d.timing_variants()).map(|t| t.te_short).collect()).unwrap_or_default()
}

/// Everything of `part` that was sent, copy by copy: with the wake-up before each, which a decoder does not count to its
/// frame, and without the noise a decoder took along. A copy ends where the next begins at the latest.
pub fn sent(rec: &Recording, part: &Part) -> Vec<Range<usize>> {
    let clocks: Vec<u32> = clocks_of(rec, part);
    // Not into the part before it.
    let mut floor = part.copies.first().map_or(0, |c| rec.pulse_at(rec.starts[c.pulses.start].saturating_sub(LEAD_US)).unwrap_or(0));
    let mut out = Vec::new();
    for (i, c) in part.copies.iter().enumerate() {
        if c.pulses.end > floor {
            let from = begins(rec, floor, c.pulses.start.max(floor)..c.pulses.end, &clocks);
            let limit = part.copies.get(i + 1).map_or(rec.pulses.len(), |n| n.pulses.start);
            floor = ends(rec, from..c.pulses.end).min(limit.max(c.pulses.end));
            out.push(from..floor);
        }
    }
    out
}

/// The lengths that pulses (1) and gaps (0) often have in a stretch of a recording.
fn common(rec: &Recording, at: Range<usize>) -> [Vec<u32>; 2] {
    let mut common: [Vec<u32>; 2] = Default::default();
    for (level, of) in common.iter_mut().enumerate() {
        let mut us: Vec<u32> = rec.pulses[at.clone()].iter().filter(|p| usize::from(p.level) == level).map(|p| p.duration_us).collect();
        us.sort_unstable();
        let least = (us.len() / 16).max(2);
        let mut i = 0;
        while i < us.len() {
            // Those that are as long as this one, or a little longer.
            let n = us[i..].partition_point(|v| *v <= us[i] + us[i] / 4);
            if n >= least {
                of.push(us[i + n / 2]);
            }
            i += n.max(1);
        }
    }
    common
}

/// Two lengths are about the same.
fn near(a: u32, b: u32) -> bool {
    a.abs_diff(b) * 5 <= a.max(b)
}

/// The end of these pulses without the noise an FM receiver makes behind a signal: pulses of any length, some of them
/// shorter than any the signal has.
fn without_noise(rec: &Recording, at: Range<usize>) -> usize {
    const TAIL: usize = 24;
    if at.len() < 3 * TAIL {
        return at.end;
    }
    let tail = at.end - TAIL;
    let lengths = common(rec, at.start.max(tail.saturating_sub(160))..tail);
    let Some(least) = lengths.iter().flatten().min().map(|us| us * 3 / 5) else { return at.end };
    let us = |i: usize| rec.pulses[i].duration_us;
    let odd = |i: &usize| !lengths[usize::from(rec.pulses[*i].level)].iter().any(|c| near(us(*i), *c));
    let noise = |k: &usize| {
        let rest = *k..at.end;
        odd(k) && rest.len() >= 3 && rest.clone().filter(odd).count() * 10 >= rest.len() * 7 && rest.filter(|i| us(*i) < least).count() >= 2
    };
    let end = (tail..at.end).find(noise).unwrap_or(at.end);
    // It ends with a pulse.
    if end < at.end && !rec.pulses[end - 1].level { end - 1 } else { end }
}

/// Where `copy` ends: a gap that is as long as those of the bits was ended by a pulse, which no decoder needs.
fn ends(rec: &Recording, copy: Range<usize>) -> usize {
    let quiet = without_noise(rec, copy.clone());
    if quiet < copy.end {
        return quiet;
    }
    let gaps = rec.pulses[copy.clone()].iter().filter(|p| !p.level && p.duration_us < PAUSE_US * 4).map(|p| p.duration_us);
    let mut gaps: Vec<u32> = gaps.collect();
    gaps.sort_unstable();
    let long = gaps.get(gaps.len() * 9 / 10).copied().unwrap_or(0);
    let last = &rec.pulses[copy.end - 1];
    let open = !last.level && last.duration_us * 4 <= long * 5;
    let pulse = rec.pulses.get(copy.end).filter(|p| open && p.level && p.duration_us <= long.max(1_000) * 2);
    copy.end + usize::from(pulse.is_some())
}

/// Where the signal begins that `copy` is of: before that, perhaps, but not before `floor`. Noise is pulses of any
/// length. A wake-up has the lengths of what follows it, or is a tone.
fn begins(rec: &Recording, floor: usize, copy: Range<usize>, clocks: &[u32]) -> usize {
    // The lengths that are common in the last part of the copy, and the protocol's own.
    let sure = copy.end - (copy.len() / 2).max(copy.len().min(16));
    let mut common = common(rec, sure..copy.end);
    common.iter_mut().for_each(|of| of.extend(clocks));
    let (mut from, mut score, mut best) = (sure, 0i32, 0i32);
    let mut last: [u32; 2] = [0; 2];
    for i in (floor..sure).rev() {
        let (level, us) = (rec.pulses[i].level, rec.pulses[i].duration_us);
        let l = usize::from(level);
        if !level && u64::from(us) >= WAKES_US {
            break;
        }
        let known = near(us, last[l]) || common[l].iter().any(|c| near(us, *c));
        score += if known { 1 } else { -2 };
        last[l] = us;
        if score > best && level {
            (best, from) = (score, i);
        }
        if score < best - 12 {
            break;
        }
    }
    // What a decoder took for the frame's beginning is a mark of its own: a few pulses unlike the others.
    let mark = |at: Range<usize>| rec.pulses[at].iter().all(|p| p.duration_us < MARK_US);
    if from > copy.start && from - copy.start <= 4 && mark(copy.start..from) {
        return copy.start;
    }
    // So is a long pulse with a long gap, right before it.
    let most = common.iter().flatten().copied().max().unwrap_or(0);
    let header = from >= floor + 2 && rec.pulses[from - 2].level && mark(from - 2..from) && rec.pulses[from - 2..from].iter().all(|p| p.duration_us * 4 > most * 5);
    if header { from - 2 } else { from }
}

/// The clocks are one, or one is twice the other: a wake-up can be sent at half the speed.
fn same_clock(a: f64, b: f64) -> bool {
    [0.5, 1.0, 2.0].iter().any(|k| (a / b / k - 1.0).abs() < 0.15)
}

/// The rules by which the bursts of one kind of signal are read (`of`: its parts, as [`kinds`] has them): the ones that give the
/// decoder's bits, 0 and 1 as it has them, or for a signal nothing reads those that suit it best. `clock`: the time between
/// ticks and the skew (µs), where one is known.
pub fn rules(rec: &Recording, parts: &[Part], of: &[usize], bursts: &[reverse::Burst], clock: Option<(f64, f64)>) -> Option<Rules> {
    let frames = || of.iter().filter_map(|&i| parts.get(i)).flat_map(|p| &p.copies).filter_map(|c| c.frame);
    let hint = match frames().next() {
        Some(f) => protocols::protocol_info(&rec.frames[f].protocol).and_then(|i| reverse::Code::of(i.encoding)),
        None => of.first().and_then(|&i| reverse::Code::guessed(&measure(rec, parts.get(i)?).report.timing.coding)),
    };
    // A copy that was received badly has no such rules: another one does.
    let read = frames().take(12).filter_map(|f| rec.line(f)).filter(|l| l.matched).take(3).find_map(|l| {
        let word: Vec<bool> = l.frame().iter().map(|s| s.bit).collect();
        reverse::guess_as(bursts, hint, clock, &word)
    });
    read.or_else(|| reverse::guess(bursts, hint, clock))
}

/// The parts by kind: the presses of each remote, and the unread signals that are sent alike. The kinds are in the
/// order they are first heard, and so are the parts of each.
pub fn kinds(rec: &Recording, parts: &[Part]) -> Vec<Vec<usize>> {
    #[derive(PartialEq)]
    enum Kind<'a> {
        Remote(&'a str, Option<u32>),
        /// The usual short and long pulses, on and off (µs), of the copy with the most pulses.
        Unread([Option<f64>; 4]),
    }
    let kind = |p: &Part| match p.press.and_then(|n| rec.press_frame(n)) {
        Some(f) => Kind::Remote(f.protocol.as_str(), f.signal.serial),
        None => {
            let report = p.copies.iter().max_by_key(|c| c.pulses.len()).map(|c| unknown(rec, c.pulses.clone()));
            let (on, off) = report.map_or((None, None), |r| (r.high, r.low));
            Kind::Unread([on.map(|w| w.short), on.and_then(|w| w.long), off.map(|w| w.short), off.and_then(|w| w.long)])
        }
    };
    let mut out: Vec<(Kind, Vec<usize>)> = Vec::new();
    for (i, p) in parts.iter().enumerate() {
        let own = kind(p);
        let same = |k: &Kind| match (k, &own) {
            (Kind::Unread(a), Kind::Unread(b)) => a.iter().zip(b).all(|pair| match pair {
                (Some(a), Some(b)) => (a - b).abs() <= 0.1 * a.max(*b),
                (a, b) => a.is_none() && b.is_none(),
            }),
            (k, own) => k == own,
        };
        match out.iter_mut().find(|(k, _)| same(k)) {
            Some((_, of)) => of.push(i),
            None => out.push((own, vec![i])),
        }
    }
    out.into_iter().map(|(_, of)| of).collect()
}

/// A burst cut out of a part: the part's place, and its pulses in [`Recording::pulses`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Slice {
    pub part: usize,
    pub pulses: Range<usize>,
}

/// A piece with fewer pulses is no burst.
const MIN_SLICE: usize = 8;

/// The pause that tells the bursts of these parts apart (µs): longer than any inside a copy, shorter than any between
/// two of them, where there is such a one.
pub fn usual_pause(rec: &Recording, parts: &[Part], of: &[usize]) -> u32 {
    let copies = || of.iter().filter_map(|&i| parts.get(i)).flat_map(|p| p.copies.windows(2));
    // The pause at the end of a copy is the one before the next.
    let inner = of.iter().filter_map(|&i| parts.get(i)).flat_map(|p| &p.copies).flat_map(|c| &rec.pulses[c.pulses.start..c.pulses.end.max(c.pulses.start + 1) - 1]);
    let inner = inner.filter(|p| !p.level).map(|p| p.duration_us).max().unwrap_or(1_000).max(500);
    // With noise between two copies there is no pause to measure.
    let silent = |a: &Copy, b: &Copy| b.pulses.start <= a.pulses.end + 1;
    let between = copies().filter(|w| silent(&w[0], &w[1])).map(|w| silence(rec, &w[0].pulses, &w[1].pulses)).min();
    let us = match between {
        Some(outer) if outer > inner => (f64::from(inner) * f64::from(outer)).sqrt(),
        _ => (f64::from(inner) * 1.5).max(5_000.0),
    };
    // To a tenth of a millisecond.
    ((us / 100.0).round() * 100.0).clamp(500.0, 200_000.0) as u32
}

/// How long it is quiet from the last pulse of `a` to the first of `b`, which follows it.
fn silence(rec: &Recording, a: &Range<usize>, b: &Range<usize>) -> u32 {
    let last = (a.start..a.end).rev().find(|&i| rec.pulses[i].level).map_or(rec.starts[a.end], |i| rec.starts[i + 1]);
    let first = (b.start..b.end).find(|&i| rec.pulses[i].level).map_or(rec.starts[b.start], |i| rec.starts[i]);
    u32::try_from(first.saturating_sub(last)).unwrap_or(u32::MAX)
}

/// Cut parts into bursts: a pause of `pause_us` or more ends one. Copies with a shorter pause between them are one
/// burst; tones of one length are left out.
pub fn slices(rec: &Recording, parts: &[Part], of: &[usize], pause_us: u32) -> Vec<Slice> {
    let usual = usual_pause(rec, parts, of);
    let mut out = Vec::new();
    for &part in of {
        let Some(p) = parts.get(part) else { continue };
        let mut runs: Vec<Range<usize>> = Vec::new();
        for c in &p.copies {
            match runs.last_mut() {
                Some(last) if c.pulses.start <= last.end + 1 && silence(rec, last, &c.pulses) < pause_us => last.end = last.end.max(c.pulses.end),
                _ => runs.push(c.pulses.clone()),
            }
        }
        for run in runs {
            // At the pauses, and where the decoder began with the next frame when there is no pause before it, or a receiver's
            // noise fills it. (A clean one that would usually be cut at is not, when a longer one is asked for.)
            let mut cuts: Vec<usize> = run.clone().filter(|&i| !rec.pulses[i].level && rec.pulses[i].duration_us >= pause_us).collect();
            let begins = |f: usize| {
                // The gap before its first pulse; a frame's place can begin with that gap.
                let start = rec.frames[f].pulses.start;
                let gap = start.checked_sub(usize::from(rec.pulses[start].level)).filter(|i| run.contains(i))?;
                (rec.pulses[gap].duration_us < usual).then_some(gap)
            };
            cuts.extend(p.copies.iter().filter_map(|c| c.frame).filter_map(begins));
            cuts.sort_unstable();
            cuts.dedup();
            let mut from = run.start;
            for to in cuts.into_iter().chain([run.end]) {
                // From its first pulse to its last.
                let first = (from..to).find(|&i| rec.pulses[i].level);
                let last = (from..to).rev().find(|&i| rec.pulses[i].level);
                if let (Some(a), Some(z)) = (first, last) {
                    let end = without_noise(rec, a..z + 1);
                    // A long wake-up can hide the frame behind it, but not from a decoder.
                    let frame = || p.copies.iter().filter_map(|c| c.frame).any(|f| (a.saturating_sub(1)..=end).contains(&(rec.frames[f].pulses.end - 1)));
                    if end - a >= MIN_SLICE && (!even(&stored(rec, a..end)) || frame()) {
                        out.push(Slice { part, pulses: a..end });
                    }
                }
                from = to + 1;
            }
        }
    }
    // Far shorter than every piece of the frames a decoder read here, another piece is no copy of them: it is a wake-up,
    // or the signal of another sender. Where there are many of those, the bits would be lined up by them.
    let read = |s: &Slice| {
        let mut frames = parts[s.part].copies.iter().filter_map(|c| c.frame).map(|f| &rec.frames[f].pulses);
        frames.any(|f| f.start < s.pulses.end && f.end > s.pulses.start)
    };
    let own: Vec<bool> = out.iter().map(read).collect();
    let least = out.iter().zip(&own).filter(|(_, own)| **own).map(|(s, _)| s.pulses.len()).min().unwrap_or(0) / 3;
    let other: Vec<bool> = out.iter().zip(&own).map(|(s, own)| !own && s.pulses.len() < least).collect();
    let many = |of: &[bool]| of.iter().filter(|o| **o).count();
    if many(&other) * 2 >= many(&own) {
        let mut other = other.into_iter();
        out.retain(|_| other.next() == Some(false));
    }
    out
}

/// Where the frames that a decoder read begin in these slices ([`reverse::read_by`]). `lines`: the bits of the frames that
/// were looked at, kept for the next time; finding them takes a while.
pub fn frames_at(rec: &Recording, parts: &[Part], slices: &[Slice], lines: &mut HashMap<usize, Option<Line>>) -> Vec<Option<reverse::FrameAt>> {
    let mut at = |s: &Slice, f: usize| -> Option<reverse::FrameAt> {
        let line = lines.entry(f).or_insert_with(|| rec.line(f).filter(|l| l.matched)).as_ref()?;
        let (from, to) = (rec.starts[s.pulses.start], rec.starts[s.pulses.end]);
        let signal = &rec.frames[f].signal;
        let long = signal.data_count_bit.min(64);
        let lost = (0..line.missing).map(|k| (signal.data >> (long - 1 - k) & 1 == 1, None));
        // A frame with a pause in it can have begun in the slice before.
        let there = |b: &Symbol| (b.start_us + b.end_us >= 2 * from && b.start_us < to).then_some(b.start_us as f64 - from as f64);
        let bits: Vec<(bool, Option<f64>)> = lost.chain(line.frame().iter().map(|b| (b.bit, there(b)))).collect();
        let sure = bits.iter().take(long).enumerate().take_while(|(k, b)| (signal.data >> (long - 1 - k) & 1 == 1) == b.0).count();
        let damaged = rec.frames[f].check == Some(false);
        bits.iter().any(|b| b.1.is_some()).then_some(reverse::FrameAt { bits, sure, damaged })
    };
    let of = |s: &Slice| {
        let own = parts[s.part].copies.iter().filter_map(|c| c.frame);
        let mut own = own.filter(|&f| rec.frames[f].pulses.start < s.pulses.end && rec.frames[f].pulses.end > s.pulses.start);
        own.find_map(|f| at(s, f))
    };
    let mut out: Vec<Option<reverse::FrameAt>> = slices.iter().map(of).collect();
    // First bits that none of the frames has are not lost: they are sent in another way (the sync byte of Mazda V1).
    if out.iter().flatten().count() > 1 {
        let never = out.iter().flatten().map(|at| at.bits.iter().take_while(|b| b.1.is_none()).count()).min().unwrap_or(0);
        for at in out.iter_mut().flatten() {
            at.bits.drain(..never);
            at.sure = at.sure.saturating_sub(never);
        }
    }
    out
}

/// The bursts cut once more, where a frame begins again without a pause before it. The same, if there is none.
pub fn cut_repeats(rec: &Recording, slices: Vec<Slice>, rules: &Rules) -> Vec<Slice> {
    let cuts: Vec<Vec<usize>> = slices.iter().map(|s| reverse::repeats(&stored(rec, s.pulses.clone()), rules)).collect();
    // In a few of many it is chance.
    if cuts.iter().filter(|c| !c.is_empty()).count() * 4 < slices.len() {
        return slices;
    }
    let mut out = Vec::new();
    for (s, cuts) in slices.into_iter().zip(cuts) {
        let mut from = s.pulses.start;
        for to in cuts.into_iter().map(|c| s.pulses.start + c).chain([s.pulses.end]) {
            let on = |i: &usize| rec.pulses[*i].level;
            if let (Some(a), Some(z)) = ((from..to).find(on), (from..to).rev().find(on)) {
                out.push(Slice { part: s.part, pulses: a..z + 1 });
            }
            from = to;
        }
    }
    out
}

/// How one copy of a signal reads.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reading {
    /// A decoder read it; whether the frame's check holds (None: the protocol has none).
    Frame(Option<bool>),
    /// Nothing reads it as a frame, but it has this many bits. `like`: the first copy with as many bits, and how
    /// many of them are different.
    Bits { bits: usize, like: Option<(usize, usize)> },
    /// Pulses of one length: a wake-up, or one bit over and over.
    Even,
    Unread,
}

/// One copy of a [`Part`], measured.
#[derive(Debug, Clone)]
pub struct MeasuredCopy {
    pub reading: Reading,
    pub clock: Option<Clock>,
}

/// What the pulses of a [`Part`] say.
#[derive(Debug, Clone)]
pub struct Measured {
    /// The report KAT's Analyze gives of all copies together.
    pub report: SignalReport,
    /// In the order of [`Part::copies`].
    pub copies: Vec<MeasuredCopy>,
    /// One clock for all copies.
    pub clock: Option<Clock>,
    /// The line coding's name; bits in a frame, and bits sent in a second.
    pub coding: String,
    pub bits: Option<usize>,
    pub speed: Option<f64>,
    /// Protocols whose pulses are about as long, the nearest first; the one that reads it before all.
    pub similar: Vec<KnownTiming>,
}

/// Most protocols listed as similar.
const SIMILAR: usize = 8;

/// Every protocol's timing.
fn known() -> &'static [KnownTiming] {
    static KNOWN: OnceLock<Vec<KnownTiming>> = OnceLock::new();
    KNOWN.get_or_init(|| signal::known_timings(registry()))
}

/// What lies between two times (µs), whatever it is: pieces between long pauses.
pub fn stretch(rec: &Recording, from_us: u64, to_us: u64) -> Option<Part> {
    let first = rec.starts.partition_point(|&s| s < from_us);
    let last = rec.starts.partition_point(|&s| s <= to_us).saturating_sub(1).min(rec.pulses.len());
    let mut copies: Vec<Copy> = Vec::new();
    let mut open = None;
    for i in first..last.max(first) {
        let pause = !rec.pulses[i].level && rec.pulses[i].duration_us >= BETWEEN_US;
        match (pause, open) {
            (false, None) => open = Some(i),
            (true, Some(start)) => {
                copies.push(Copy { pulses: start..i, frame: None });
                open = None;
            }
            _ => {}
        }
    }
    copies.extend(open.map(|start| Copy { pulses: start..last, frame: None }));
    copies.retain(|c| c.pulses.len() >= 2);
    let (a, z) = (copies.first()?.pulses.start, copies.last()?.pulses.end);
    Some(Part { press: None, start_us: rec.starts[a], end_us: rec.starts[z], copies })
}

/// Measure `part`.
pub fn measure(rec: &Recording, part: &Part) -> Measured {
    let known = known();
    // All copies in a row, the pauses between them as long as they were.
    let mut pulses: Vec<StoredLevelDuration> = Vec::new();
    // Where in them the first copy that was read ends.
    let mut read_to = None;
    let mut end = part.copies.first().map_or(0, |c| c.pulses.start);
    let origin = rec.starts[end];
    for c in &part.copies {
        let from = c.pulses.start.max(end);
        if from > end {
            let pause = rec.starts[from] - rec.starts[end];
            pulses.push(StoredLevelDuration { level: false, duration_us: u32::try_from(pause).unwrap_or(u32::MAX) });
        }
        end = end.max(c.pulses.end);
        pulses.extend(stored(rec, from.min(end)..end));
        read_to = read_to.or(c.frame.map(|_| pulses.len()));
    }
    let frame = part.copies.iter().find_map(|c| c.frame).map(|f| &rec.frames[f]);
    let source = source(rec, part);
    let mut report = signal::analyze(&pulses, source, None, &[], None, known);
    let mut guess = report.te().filter(|_| report.is_regular()).map(|te| (te.te_us, te.skew_us));
    let mut similar = std::mem::take(&mut report.similar);
    if let Some(f) = frame {
        // What reads it says what its clock is; of several, the one most pulses keep.
        let timings: Vec<ProtocolTiming> =
            registry().get(&f.protocol).map(|d| std::iter::once(d.timing()).chain(d.timing_variants()).collect()).unwrap_or_default();
        let own = &stored(rec, f.pulses.clone());
        // Miller code has pulses of one, one and a half and two bits.
        let miller = protocols::protocol_info(&f.protocol).is_some_and(|i| i.encoding == ModulationType::Miller);
        let tick = |t: &ProtocolTiming| f64::from(t.te_short) / if miller { 2.0 } else { 1.0 };
        let score = |t: &ProtocolTiming| clock::lay(own, tick(t), 0.0).map_or(-1.0, |c| c.score());
        if let Some(best) = timings.iter().max_by(|a, b| score(a).total_cmp(&score(b))) {
            guess = Some((tick(best), 0.0));
            similar = signal::similar(known, f64::from(best.te_short), Some(f64::from(best.te_long)), known.len());
            let place = similar.iter().position(|k| registry().get(k.name).is_some_and(|d| registry().get(&f.protocol).is_some_and(|own| own.name() == d.name())));
            if let Some(i) = place {
                let own = similar.remove(i);
                similar.insert(0, own);
            }
        }
        report = signal::analyze(&pulses, report.source, Some(&f.protocol), &timings, read_to, &[]);
    }
    similar.dedup_by(|a, b| a.name == b.name);
    similar.truncate(SIMILAR);

    let lay = |p: &[StoredLevelDuration]| guess.and_then(|(te, skew)| clock::lay(p, te, skew));
    let rows = rows_of(&report);
    let mut copies: Vec<MeasuredCopy> = Vec::new();
    // The bits of the copies nothing read, to say which are alike.
    let mut bits: Vec<(usize, Vec<bool>)> = Vec::new();
    for (i, c) in part.copies.iter().enumerate() {
        let (a, z) = (rec.starts[c.pulses.start] - origin, rec.starts[c.pulses.end] - origin);
        let row = rows.iter().filter(|(from, to, _)| *from < z && *to > a).max_by_key(|(from, to, _)| to - from);
        let own = stored(rec, c.pulses.clone());
        let reading = match (c.frame, row.map(|r| &r.2.kind)) {
            (Some(f), _) => Reading::Frame(rec.frames[f].check),
            _ if even(&own) => Reading::Even,
            (None, Some(RowKind::Data { bits: b, .. })) => {
                let data = b.data();
                let same = data.iter().filter(|b| **b == data[0]).count();
                let like = bits.iter().find(|(_, other)| other.len() == data.len());
                let like = like.map(|(k, other)| (*k, other.iter().zip(data).filter(|(a, b)| a != b).count()));
                bits.push((i, data.to_vec()));
                if same * 20 >= data.len() * 19 { Reading::Even } else { Reading::Bits { bits: data.len(), like } }
            }
            _ => Reading::Unread,
        };
        copies.push(MeasuredCopy { reading, clock: lay(&own) });
    }
    let line = part.copies.iter().find_map(|c| c.frame).and_then(|f| rec.line(f));
    let sent = line.as_ref().map(|l| l.frame()).and_then(|f| Some((f.len(), f.last()?.end_us - f.first()?.start_us)));
    let read = rows.iter().filter_map(|(a, z, r)| if let RowKind::Data { bits, .. } = &r.kind { Some((bits.data().len(), z - a, bits.bits.len())) } else { None });
    let read = read.max_by_key(|r| r.0);
    let clock = lay(&pulses);
    // Where a bit takes the same time whatever it is, the clock says it better than a count.
    let guessed = match (&report.timing.coding, &clock) {
        (LineCoding::Pwm { period_us }, _) => Some(1e6 / period_us),
        (LineCoding::Manchester, Some(c)) => Some(1e6 / (2.0 * c.tick_us)),
        (LineCoding::Nrz, Some(c)) => Some(1e6 / c.tick_us),
        _ => read.filter(|r| r.1 > 0).map(|(_, us, all)| all as f64 * 1e6 / us as f64),
    };
    Measured {
        coding: match frame.and_then(|f| protocols::protocol_info(&f.protocol)) {
            Some(info) => info.encoding.to_string(),
            None => report.timing.coding.label().to_string(),
        },
        bits: frame.map(|f| f.signal.data_count_bit).or(read.map(|r| r.0)),
        speed: match sent {
            Some((n, us)) if us > 0 => Some(n as f64 * 1e6 / us as f64),
            _ => guessed.filter(|_| frame.is_none() && read.is_some()),
        },
        clock,
        copies,
        report,
        similar,
    }
}

/// Nearly all pulses of a level are one length.
fn even(pulses: &[StoredLevelDuration]) -> bool {
    let odd = |level: bool| {
        let mut us: Vec<u32> = pulses.iter().filter(|p| p.level == level).map(|p| p.duration_us).collect();
        us.sort_unstable();
        let usual = us.get(us.len() / 2).copied().unwrap_or(0);
        us.iter().filter(|d| d.abs_diff(usual) > usual / 3).count()
    };
    (odd(true) + odd(false)) * 16 <= pulses.len()
}

/// The rows of a report with when they begin and end, from its first pulse (µs).
fn rows_of(report: &SignalReport) -> Vec<(u64, u64, &Row)> {
    let mut at = vec![0u64];
    for p in &report.pulses {
        at.push(at[at.len() - 1] + u64::from(p.duration_us));
    }
    report.rows.iter().map(|r| (at[r.start], at[r.start + r.len], r)).collect()
}

/// What the recording knows of how a part was sent.
fn source(rec: &Recording, part: &Part) -> Source {
    let burst = rec.bursts.iter().find(|b| b.end_us > part.start_us && b.start_us < part.end_us && b.path.is_some());
    let path = burst.and_then(|b| b.path).or(rec.modulation);
    Source {
        frequency: burst.and_then(|b| b.carrier_hz).unwrap_or(rec.frequency),
        path: path.filter(|m| matches!(m, RfModulation::AM | RfModulation::FM)),
        preset: rec.preset.clone(),
        preset_deviation_hz: burst.and_then(|b| b.deviation_hz).map(f64::from),
        ..Source::default()
    }
}

/// What the pulses `at` are, when nothing is known of them.
pub fn unknown(rec: &Recording, at: Range<usize>) -> SignalReport {
    let source = Source { frequency: rec.frequency, path: rec.modulation.filter(|m| *m != RfModulation::Both), ..Source::default() };
    signal::analyze(&stored(rec, at), source, None, &[], None, &[])
}

/// The stretches of `pulses` that are not noise: windows whose pulses keep to a few lengths, joined. Fewer pulses
/// than a window has are looked at together.
pub(crate) fn regular(pulses: &[LevelDuration]) -> Vec<Range<usize>> {
    let mut out: Vec<Range<usize>> = Vec::new();
    let mut long = Vec::with_capacity(WINDOW);
    let mut start = 0;
    let size = if pulses.len() >= MIN_PULSES { WINDOW.min(pulses.len()) } else { WINDOW };
    while start + size <= pulses.len() {
        let window = &pulses[start..start + size];
        let keeps = [true, false].into_iter().all(|level| {
            long.clear();
            long.extend(window.iter().filter(|p| p.level == level).map(|p| p.duration_us));
            long.sort_unstable();
            let all = long.len();
            // The three lengths most of them have, each taken out before the next is looked for.
            let mut covered = 0;
            for _ in 0..3 {
                let run = |i: usize| long[i..].partition_point(|&d| f64::from(d) <= f64::from(long[i]) * ALIKE);
                let Some((i, n)) = (0..long.len()).map(|i| (i, run(i))).max_by_key(|r| r.1) else { break };
                covered += n;
                long.drain(i..i + n);
            }
            covered * 8 >= all * 7
        });
        if keeps {
            match out.last_mut() {
                Some(last) if last.end >= start => last.end = start + size,
                _ => out.push(start..start + size),
            }
        }
        start += WINDOW / 4;
    }
    out
}

/// Signals with a regular clock in the pulses `at`, and that clock (µs).
fn search(rec: &Recording, at: Range<usize>, found: &mut Vec<(Range<usize>, f64)>) {
    for r in regular(&rec.pulses[at.clone()]) {
        // The windows end anywhere: with what is before and after them up to a pause.
        let pause = |i: &usize| !rec.pulses[*i].level && rec.pulses[*i].duration_us > PAUSE_US;
        let from = (at.start.max((at.start + r.start).saturating_sub(WINDOW))..at.start + r.start).rev().find(pause).map_or(at.start + r.start, |i| i + 1);
        let to = (at.start + r.end..at.end.min(at.start + r.end + WINDOW)).find(pause).unwrap_or(at.start + r.end);
        rows_in(rec, from..to, SEARCHES, found);
    }
}

fn rows_in(rec: &Recording, at: Range<usize>, searches: usize, found: &mut Vec<(Range<usize>, f64)>) {
    if at.len() < MIN_PULSES || searches == 0 {
        return;
    }
    let report = unknown(rec, at.clone());
    let Some(te) = report.te().filter(|_| report.is_regular()) else { return };
    // Noise is of any length: a signal's pulses keep to a few.
    let kept = |p: &StoredLevelDuration| {
        let us = f64::from(p.duration_us);
        let near = |w: f64| (us - w).abs() <= TIGHT * w;
        let ticks = te.multiple(p.level, us);
        let width = if p.level { report.high } else { report.low }.is_some_and(|w| near(w.short) || w.long.is_some_and(near));
        width || (0.8..16.2).contains(&ticks) && (ticks - ticks.round()).abs() <= TIGHT
    };
    // The report's pulses are these with neighbours of one level joined, which the recording's are.
    let mut rows: Vec<Range<usize>> = Vec::new();
    // What is too short to be a signal belongs to the one it leads up to: a wake-up, a sync mark.
    let mut lead: Option<usize> = None;
    for r in &report.rows {
        let row = &report.pulses[r.start..r.start + r.len];
        let keeps = row.iter().filter(|p| kept(p)).count() as f64 >= KEPT * row.len() as f64;
        let enough = match &r.kind {
            RowKind::Data { bits, .. } => bits.data().len() >= MIN_BITS && r.len >= MIN_PULSES,
            RowKind::Pulses | RowKind::Preamble { .. } => r.len >= MIN_PULSES,
            RowKind::Long { .. } => false,
        };
        let near = r.then_us.is_some_and(|us| us < u64::from(BETWEEN_US));
        if keeps && enough {
            rows.push(at.start + lead.unwrap_or(r.start)..at.start + r.start + r.len);
            lead = None;
        } else if near && (keeps || matches!(r.kind, RowKind::Long { .. })) {
            lead = lead.or(Some(r.start));
        } else {
            lead = None;
        }
    }
    if rows.is_empty() {
        return;
    }
    let mut from = at.start;
    for r in rows.iter().cloned().chain(std::iter::once(at.end..at.end)) {
        rows_in(rec, from..r.start, searches - 1, found);
        from = r.end;
    }
    found.extend(rows.into_iter().map(|r| (r, te.te_us)));
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    /// A recording of these pulses (µs, off below 0).
    fn recorded(name: &str, raw: &[i64]) -> Recording {
        let dir = std::env::temp_dir().join(format!("kat-core-parts-{name}-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("made.sub");
        let words: Vec<String> = raw.iter().map(i64::to_string).collect();
        let lines: Vec<String> = words.chunks(400).map(|c| format!("RAW_Data: {}", c.join(" "))).collect();
        std::fs::write(&path, format!("Filetype: Flipper SubGhz RAW File\nVersion: 1\nFrequency: 433920000\nPreset: FuriHalSubGhzPresetOok650Async\nProtocol: RAW\n{}\n", lines.join("\n"))).unwrap();
        let rec = crate::recording::open(&path).unwrap();
        std::fs::remove_dir_all(&dir).unwrap();
        rec
    }

    /// Receiver noise lasting about `ms`.
    fn noise(ms: i64, seed: &mut u32) -> Vec<i64> {
        let (mut out, mut left) = (Vec::new(), ms * 1_000);
        while left > 0 {
            for sign in [1, -1] {
                *seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                let us = 60 + i64::from(*seed >> 8) % 900;
                out.push(sign * us);
                left -= us;
            }
        }
        out
    }

    #[test]
    fn a_signal_nothing_reads_is_found_in_the_noise() {
        // A made-up remote: 37 bits of a wide or a narrow pulse in 1.1 ms, three times over, one bit unlike in the
        // last; and a CAME-like one between two presses of it.
        let bits = |n: u64| (0..37).rev().flat_map(move |i| if n >> i & 1 == 1 { [850, -250] } else { [310, -790] }).collect::<Vec<i64>>();
        let press = |last: u64| [bits(0x1_2D5A_93C7), vec![-9_000], bits(0x1_2D5A_93C7), vec![-9_000], bits(last), vec![-9_000]].concat();
        let came: Vec<i64> = (0..4).flat_map(|_| {
            let mut f = vec![320];
            f.extend((0..12).rev().flat_map(|i| if 0x5A3 >> i & 1 == 1 { [-640, 320] } else { [-320, 640] }));
            f.push(-11_520);
            f
        }).collect();
        let mut seed = 11;
        let mut raw = noise(900, &mut seed);
        for part in [press(0x1_2D5A_93C6), came, press(0x1_2D5A_93C7)] {
            raw.extend(part);
            raw.extend(noise(1_200, &mut seed));
        }
        let rec = recorded("noise", &raw);
        let all = parts(&rec);
        let what: Vec<(bool, usize)> = all.iter().map(|p| (p.press.is_some(), p.copies.len())).collect();
        assert_eq!(what, [(false, 3), (true, 4), (false, 3)], "{all:?}");
        let m = measure(&rec, &all[0]);
        assert_eq!((m.coding.as_str(), m.bits), ("PWM", Some(37)));
        let readings: Vec<Reading> = m.copies.iter().map(|c| c.reading).collect();
        let like = |different| Reading::Bits { bits: 37, like: Some((0, different)) };
        assert_eq!(readings, [Reading::Bits { bits: 37, like: None }, like(0), like(1)]);
        assert!((m.speed.unwrap() - 1e6 / 1_100.0).abs() < 15.0, "{:?}", m.speed);
        // The two unread ones are of one kind.
        assert_eq!(kinds(&rec, &all), [vec![0, 2], vec![1]]);
        // The one that is read.
        let m = measure(&rec, &all[1]);
        assert!(m.copies.iter().filter(|c| matches!(c.reading, Reading::Frame(_))).count() >= 2 && m.similar[0].name == "CAME");
        assert!((m.clock.unwrap().tick_us - 320.0).abs() < 0.5);
        // Any stretch of it, by its times.
        let p = &all[0];
        let s = stretch(&rec, p.start_us, p.end_us).unwrap();
        assert_eq!((s.start_us, s.end_us, s.copies.len()), (p.start_us, p.end_us, 3));
        assert_eq!(measure(&rec, &s).bits, Some(37));
        assert_eq!((stretch(&rec, 0, rec.length_us()).unwrap().copies.len() > 3, stretch(&rec, 5, 5)), (true, None));
    }

    /// What was sent of a press is more than what its decoder counts to the frame: the wake-up before it, and the pulse
    /// that ends its last gap. Noise is not.
    #[test]
    fn a_press_is_everything_that_was_sent() {
        let mut raw: Vec<i64> = vec![130, -210, 90, -1_300, 460, -120, 230, -75_000];
        // 20 pairs, a pause, then 48 bits in pulses of 400 and 800, with a gap behind each, ended by a pulse.
        raw.extend([400, -400].repeat(20));
        *raw.last_mut().unwrap() = -4_000;
        raw.extend((0..48).flat_map(|i| if 0x9C3A_51F0_E2D7u64 >> i & 1 == 1 { [800, -400] } else { [400, -800] }));
        raw.extend([400, -60_000, 70, -190, 1_250, -330, 60, -2_100]);
        let mut rec = Recording::for_tests(&raw);
        let copy = 48..48 + 96;
        assert!(rec.pulses[copy.start].level && !rec.pulses[copy.end - 1].level);
        let part = Part { press: None, start_us: rec.starts[copy.start], end_us: rec.starts[copy.end], copies: vec![Copy { pulses: copy.clone(), frame: None }] };
        assert_eq!(sent(&rec, &part), vec![8..copy.end + 1]);
        // Noise a decoder took along.
        let part = Part { copies: vec![Copy { pulses: 0..copy.end, frame: None }], ..part };
        assert_eq!(sent(&rec, &part), vec![8..copy.end + 1]);
        // The long header of a frame without a wake-up.
        rec = Recording::for_tests(&[&raw[..8], &[1_500, -1_500], &raw[48..]].concat());
        let part = Part { copies: vec![Copy { pulses: 8..10 + 96, frame: None }], ..part };
        assert_eq!(sent(&rec, &part), vec![8..10 + 97]);
    }

    /// Behind the last bit a receiver hears its own noise for a moment, before it is quiet.
    #[test]
    fn noise_behind_a_signal_is_cut_off() {
        let bits: Vec<i64> = (0..64).flat_map(|i| if 0x9C3A_51F0_E2D7_3B64u64 >> i & 1 == 1 { [500, -500] } else { [250, -250] }).collect();
        let noise = [331, -158, 53, -108, 51, -346, 105, -90_000];
        let rec = Recording::for_tests(&[&bits[..], &noise].concat());
        let copy = Copy { pulses: 0..bits.len() + 7, frame: None };
        let part = Part { press: None, start_us: 0, end_us: rec.starts[copy.pulses.end], copies: vec![copy] };
        assert_eq!(sent(&rec, &part), vec![0..bits.len() - 1]);
        assert_eq!(slices(&rec, std::slice::from_ref(&part), &[0], 5_000), vec![Slice { part: 0, pulses: 0..bits.len() - 1 }]);
        // Without it, or with one short pulse in the last bits, it is as it was.
        for end in [vec![-90_000], vec![-250, 90, -250, 250, -90_000]] {
            let mut raw = bits.clone();
            raw.pop();
            raw.extend(&end);
            let rec = Recording::for_tests(&raw);
            let copy = Copy { pulses: 0..raw.len() - 1, frame: None };
            assert_eq!(slices(&rec, &[Part { copies: vec![copy], ..part.clone() }], &[0], 5_000), vec![Slice { part: 0, pulses: 0..raw.len() - 1 }]);
        }
    }

    /// Where a frame's place begins with the pause before it, the copy before keeps its last pulse.
    #[test]
    fn a_copy_is_cut_at_the_pause() {
        let Some(rec) = library("renault/more/unlock_20_longpress.sub") else { return };
        let all = parts(&rec);
        let of = kinds(&rec, &all).into_iter().find(|of| all[of[0]].press.is_some()).unwrap();
        let slices = slices(&rec, &all, &of, usual_pause(&rec, &all, &of));
        let read = |s: &Slice| rec.frames.iter().any(|f| f.pulses.start < s.pulses.end && f.pulses.end > s.pulses.start);
        let behind: Vec<u32> = slices.iter().filter(|s| read(s)).filter_map(|s| rec.pulses.get(s.pulses.end)).map(|p| p.duration_us).collect();
        assert!(behind.len() > 40 && behind.iter().filter(|us| **us > 1000).count() * 10 >= behind.len() * 9, "{behind:?}");
    }

    /// The first bits of some of this Fiat key's frames were lost in the receiver. The sync byte of a Mazda is in none of its
    /// frames, because it is not sent as bits: nothing was lost there.
    #[test]
    fn only_what_other_frames_have_is_lost() {
        for (file, lost) in [("fiat/more/fiatv1_100_trunk.sub", true), ("mazda/more/mazda_key5_10x_trunk.sub", false)] {
            let Some(rec) = library(file) else { return };
            let all = parts(&rec);
            let of = kinds(&rec, &all).into_iter().find(|of| all[of[0]].press.is_some()).unwrap();
            let slices = slices(&rec, &all, &of, usual_pause(&rec, &all, &of));
            let at = frames_at(&rec, &all, &slices, &mut HashMap::new());
            assert!(at.iter().flatten().count() > 5, "{file}");
            assert_eq!(at.iter().flatten().any(|at| at.bits[0].1.is_none()), lost, "{file}");
        }
    }

    /// The bits of a remote's presses stand in the columns its decoder gives them, whatever else is on the air: beside
    /// more short bursts than frames (the first two), with a receiver's noise in the pauses between the copies, and with
    /// frames whose first bits came in damaged.
    #[test]
    fn the_bits_are_lined_up_by_the_frames_that_were_read() {
        for (file, columns, whole) in [
            ("bmw/more/bmw_x20_lock.sub", 64, 20),
            ("vag/more/2008_2015_audi_a4_bcm2_trunk.sub", 96, 19),
            ("bmw/more/mini_k2_20unlock.sub", 82, 39),
            // (From the frame's first bit, although some of the first are lost here.)
            ("fiat/more/fiatv1_100_trunk.sub", 104, 80),
            ("fiat/more/2022_fiat_panda_close.sub", 104, 17),
        ] {
            let Some(rec) = library(file) else { return };
            let all = parts(&rec);
            let of = kinds(&rec, &all).into_iter().find(|of| all[of[0]].press.is_some()).unwrap();
            let slices = slices(&rec, &all, &of, usual_pause(&rec, &all, &of));
            let bursts = |slices: &[Slice]| -> Vec<reverse::Burst> {
                slices.iter().map(|s| reverse::Burst { pulses: stored(&rec, s.pulses.clone()), press: s.part }).collect()
            };
            let clock = measure(&rec, &all[of[0]]).clock.map(|c| (c.tick_us, c.skew_us));
            let rules = rules(&rec, &all, &of, &bursts(&slices), clock).unwrap();
            let slices = cut_repeats(&rec, slices, &rules);
            let at = frames_at(&rec, &all, &slices, &mut HashMap::new());
            let table = reverse::read_by(&bursts(&slices), &rules, &at);
            let presses: Vec<usize> = slices.iter().map(|s| s.part).collect();
            let frames = reverse::frames(&table, &presses);
            assert_eq!(table.columns, columns, "{file}");
            assert!(frames.len() >= whole, "{file}: {} frames", frames.len());
            // The remote's number is where it is in every frame that was read whole.
            let kept: Vec<_> = table.rows.iter().zip(&at).filter(|(_, at)| at.as_ref().is_some_and(|at| !at.damaged)).collect();
            let same = |c: usize| {
                let ones = kept.iter().filter(|(r, _)| r.get(c).flatten() == Some(true)).count();
                let zeros = kept.iter().filter(|(r, _)| r.get(c).flatten() == Some(false)).count();
                ones.min(zeros) * 20 <= ones + zeros
            };
            assert!((0..columns).filter(|&c| same(c)).count() >= 12, "{file}");
        }
    }

    #[test]
    fn bursts_are_cut_at_pauses() {
        let Some(rec) = library("ford/2016_ford_escape_rs2_l2_u2_t2_p2.sub") else { return };
        let all = parts(&rec);
        let of: Vec<usize> = (0..10).collect();
        // 3.4 ms of silence are inside each burst, some 52 ms between two.
        let pause = usual_pause(&rec, &all, &of);
        assert!((5_000..40_000).contains(&pause), "{pause}");
        let whole = slices(&rec, &all, &of, pause);
        assert_eq!(whole.len(), 40);
        assert!((0..10).all(|i| whole.iter().filter(|s| s.part == i).count() == 4));
        // At a shorter pause each is two: the wake-up of 10 bits, and the data. Damaged copies have lost the first.
        assert!((70..=80).contains(&slices(&rec, &all, &of, 2_000).len()));
        assert_eq!(kinds(&rec, &all), std::slice::from_ref(&of));
        // At a longer one the copies of a press run together, but for the damaged ones.
        assert!((10..=14).contains(&slices(&rec, &all, &of, 200_000).len()));
    }

    fn library(file: &str) -> Option<Recording> {
        let imports = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("IMPORTS");
        let path = imports.join(file);
        // Without the library there is nothing to test; with it, the name is wrong.
        assert!(path.exists() || !imports.join("vag").exists(), "{file} is not in the library");
        path.exists().then(|| crate::recording::open(&path).unwrap())
    }

    #[test]
    fn a_ford_remotes_clock_and_what_the_receiver_did_to_it() {
        let Some(rec) = library("ford/2016_ford_escape_rs2_l2_u2_t2_p2.sub") else { return };
        let all = parts(&rec);
        assert!(all.len() == 10 && all.iter().enumerate().all(|(i, p)| p.press == Some(i) && p.copies.len() == 4));
        for (i, p) in all.iter().enumerate() {
            let m = measure(&rec, p);
            let clock = m.clock.as_ref().unwrap();
            assert!((250.0..250.9).contains(&clock.tick_us) && clock.fits > 0.95, "{i}: {clock:?}");
            // The first press came through with every on pulse some 40 µs too long.
            assert!(if i == 0 { (35.0..50.0).contains(&clock.skew_us) } else { clock.skew_us.abs() < 12.0 }, "{i}: {}", clock.skew_us);
            assert_eq!((m.coding.as_str(), m.similar[0].name), ("Manchester", "Ford V0"));
            assert!((1_980.0..2_010.0).contains(&m.speed.unwrap()));
            // The copies that were not read are damaged, and still on the clock.
            let read = m.copies.iter().filter(|c| c.reading == Reading::Frame(Some(true))).count();
            assert!(read >= if i == 9 { 1 } else { 2 } && m.copies.iter().all(|c| c.clock.as_ref().is_some_and(|c| (c.tick_us - 250.4).abs() < 1.5)), "{i}: {read}");
        }
    }

    /// The tone that wakes the car before a press is part of the press.
    #[test]
    fn a_wake_up_belongs_to_its_press() {
        let Some(rec) = library("vag/more/audi_a3_p8_20tl.sub") else { return };
        let all = parts(&rec);
        let woken = all.iter().filter(|p| p.press.is_some()).filter(|p| measure(&rec, p).copies[0].reading == Reading::Even).count();
        // In front of the others it is part of the first frame.
        assert!(woken >= 12, "{woken} of {}", rec.presses.len());
        assert!(all.iter().filter(|p| p.press.is_none()).count() <= 2);
    }

    /// `KAT_OPEN=<file or folder>`: what no decoder reads in it.
    #[test]
    #[ignore = "prints what KAT_OPEN holds"]
    fn what_nothing_reads() {
        let Some(root) = std::env::var_os("KAT_OPEN").map(PathBuf::from) else { return };
        let mut files = vec![root];
        while let Some(f) = files.pop() {
            if f.is_dir() {
                files.extend(std::fs::read_dir(&f).unwrap().flatten().map(|e| e.path()));
                continue;
            }
            let Ok(rec) = crate::recording::open(&f) else { continue };
            let began = std::time::Instant::now();
            let all = parts(&rec);
            let took = began.elapsed();
            println!("FILE {}: {} pulses, {} presses, {} unread, {:.0?}", rec.name, rec.pulses.len(), rec.presses.len(), all.iter().filter(|p| p.press.is_none()).count(), took);
                for p in all.iter().filter(|p| p.press.is_none()).chain(all.iter().filter(|p| p.press.is_some()).take(3)) {
                let m = measure(&rec, p);
                let name = p.copies.iter().find_map(|c| c.frame).map_or("UNREAD", |f| &rec.frames[f].protocol);
                let te = p.copies.iter().find_map(|c| c.frame).and_then(|f| registry().get(&rec.frames[f].protocol)).map_or(0, |d| d.timing().te_short);
                println!(
                    "  {name} | {:.2} s, {:.0} ms | {} copies {:?} | {} {:?} bits {:.0?}/s | clock {:.1?} of {te}, skew {:.0?}, fits {:.2?} | {:?} | {:?}",
                    p.start_us as f64 / 1e6, (p.end_us - p.start_us) as f64 / 1e3, p.copies.len(), p.copies.iter().map(|c| c.pulses.len()).take(5).collect::<Vec<_>>(),
                    m.coding, m.bits, m.speed, m.clock.as_ref().map(|c| c.tick_us), m.clock.as_ref().map(|c| c.skew_us), m.clock.as_ref().map(|c| c.fits),
                    m.copies.iter().map(|c| c.reading).take(5).collect::<Vec<_>>(), m.similar.iter().map(|k| k.name).take(4).collect::<Vec<_>>()
                );
            }
        }
    }

    #[test]
    #[ignore = "prints a report"]
    fn print_report() {
        let Some(root) = std::env::var_os("KAT_OPEN").map(PathBuf::from) else { return };
        let rec = crate::recording::open(&root).unwrap();
        let all = parts(&rec);
        for l in measure(&rec, &all[0]).report.render(100) {
            println!("| {}", l.iter().map(|s| s.text.as_str()).collect::<String>());
        }
    }
}
