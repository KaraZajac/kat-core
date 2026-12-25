//! Where each bit of a decoded frame lies in time.
//!
//! A decoder reports a frame's bits, not where they were in the signal. [`read`] reads the frame's
//! pulses once more by the protocol's line coding, keeping the times, and looks for the decoder's own
//! bits in what it read. When it finds them, the bits it returns are the decoder's, bit for bit;
//! when it does not (a protocol whose reported data is descrambled, say), they are the bits as sent.

use crate::analysis::reverse::border;
use crate::capture::ModulationType as Coding;
use crate::protocols::{DecodedSignal, ProtocolTiming};
use crate::radio::LevelDuration;

/// One bit and the time it took.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Symbol {
    pub start_us: u64,
    pub end_us: u64,
    pub bit: bool,
}

/// The bits read from a frame's pulses.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Line {
    /// Every bit in the run that holds the frame, the preamble's included.
    pub symbols: Vec<Symbol>,
    /// The frame's first bit in `symbols`, and how many bits it has.
    pub first: usize,
    pub count: usize,
    /// How many bits of the decoder's frame are not there: its first ones, which came in damaged. The decoder knew them
    /// all the same (Fiat V1's are the same in every frame), and the rest are the frame's last.
    pub missing: usize,
    /// The frame's bits are the ones the decoder reported. Otherwise they are the bits as sent: high
    /// then low is 1 for Manchester, a long pulse is 1 for PWM.
    pub matched: bool,
}

/// Up to eight of a frame's bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Byte {
    pub start_us: u64,
    pub end_us: u64,
    pub value: u8,
    /// 8, or fewer for the last one, and for the first one of a frame whose first bits are [`Line::missing`].
    pub bits: usize,
}

impl Line {
    /// The frame's own bits.
    pub fn frame(&self) -> &[Symbol] {
        let end = (self.first + self.count).min(self.symbols.len());
        &self.symbols[self.first.min(end)..end]
    }

    /// The frame's bits in eights, the first bit sent highest. A short byte, the last one or one whose first bits are
    /// missing, is not padded.
    pub fn bytes(&self) -> Vec<Byte> {
        let frame = self.frame();
        let (first, rest) = frame.split_at(((8 - self.missing % 8) % 8).min(frame.len()));
        std::iter::once(first)
            .filter(|c| !c.is_empty())
            .chain(rest.chunks(8))
            .map(|c| Byte {
                start_us: c[0].start_us,
                end_us: c[c.len() - 1].end_us,
                value: c.iter().fold(0, |v, s| (v << 1) | u8::from(s.bit)),
                bits: c.len(),
            })
            .collect()
    }
}

/// A run shorter than this is not worth showing.
const MIN_RUN: usize = 8;
/// Fewer bits than this can stand anywhere by chance: they do not place a frame. In another line coding than the
/// protocol's it takes more.
const MIN_NEEDLE: usize = 10;
const SURE_NEEDLE: usize = 24;

/// Read the frame that `signal` was decoded from out of `pulses` (which begin at `start_us`). None:
/// nothing in them reads as a run of bits, or the line coding has no reader here.
pub fn read(
    pulses: &[LevelDuration],
    start_us: u64,
    coding: Coding,
    timing: &ProtocolTiming,
    signal: &DecodedSignal,
) -> Option<Line> {
    let runs = match coding {
        Coding::Manchester => manchester(pulses, start_us, timing, false),
        Coding::DifferentialManchester => manchester(pulses, start_us, timing, true),
        Coding::Pwm => pwm(pulses, start_us, timing),
        Coding::Miller => miller(pulses, start_us, timing),
        _ => Vec::new(),
    };
    let needles = needles(signal);
    let placed = |line: Line| Line { missing: missing(&line, signal), ..line };
    if let Some(line) = find(&runs, &needles, 0) {
        return Some(placed(line));
    }
    // Some decoders read their pulses in a way of their own. Where so many bits are found, they are the frame's.
    let others: [&dyn Fn() -> Vec<Vec<Symbol>>; 5] = [
        &|| manchester(pulses, start_us, timing, false),
        &|| manchester(pulses, start_us, timing, true),
        &|| pwm(pulses, start_us, timing),
        &|| widths(pulses, start_us, true),
        &|| widths(pulses, start_us, false),
    ];
    if let Some(line) = others.iter().find_map(|read| find(&read(), &needles, SURE_NEEDLE)) {
        return Some(placed(line));
    }
    if let Some(line) = find_end(&runs, signal) {
        return Some(line);
    }
    // Behind a preamble of one bit value, if there is one. That can be a run of its own and longer than the data: the
    // run with the most bits after it is the frame.
    // (Its first bits can be cut wrongly.)
    let same = |run: &[Symbol], from: usize| run.get(from).map_or(0, |f| run[from..].iter().take_while(|s| s.bit == f.bit).count());
    let lead = |run: &[Symbol]| (0..3).filter(|&k| same(run, k) >= MIN_RUN).map(|k| k + same(run, k)).max().unwrap_or(0);
    let run = runs.into_iter().rev().filter(|r| r.len() >= MIN_RUN).max_by_key(|r| (r.len() - lead(r), r.len()))?;
    let first = Some(lead(&run)).filter(|n| run.len() - n >= MIN_RUN).unwrap_or(0);
    let count = run.len() - first;
    Some(Line { symbols: run, first, count, missing: 0, matched: false })
}

/// The end of a frame whose first bits came in damaged: as much of the decoder's word as is there, with fewer bits before
/// it than are missing, and the rest of the frame up to the end of the run.
fn find_end(runs: &[Vec<Symbol>], signal: &DecodedSignal) -> Option<Line> {
    let n = signal.data_count_bit;
    let word: Vec<bool> = (0..n.min(64)).rev().map(|i| signal.data >> i & 1 == 1).collect();
    let end = |missing: usize, run: &Vec<Symbol>, inverted: bool| {
        let needle = &word[missing..];
        let first = rfind(run, needle, inverted).filter(|first| *first < missing && needle.iter().any(|b| *b != needle[0]))?;
        let there = run.len() - first;
        (there.abs_diff(n - missing) <= 1).then(|| {
            let symbols = run.iter().map(|s| Symbol { bit: s.bit != inverted, ..*s }).collect();
            Line { symbols, first, count: there.min(n - missing), missing, matched: true }
        })
    };
    (1..=word.len().saturating_sub(SURE_NEEDLE)).find_map(|missing| {
        runs.iter().rev().find_map(|run| [false, true].into_iter().find_map(|inverted| end(missing, run, inverted)))
    })
}

/// How many of the decoder's first bits are not in the line, when what is there is the end of its frame.
fn missing(line: &Line, signal: &DecodedSignal) -> usize {
    let (long, there) = (signal.data_count_bit.min(64), line.frame());
    let missing = signal.data_count_bit.saturating_sub(there.len());
    let own = (missing..long).map(|k| signal.data >> (long - 1 - k) & 1 == 1);
    if missing + SURE_NEEDLE <= long && own.zip(there).all(|(bit, s)| bit == s.bit) { missing } else { 0 }
}

/// The frame, where one of `needles` with at least `least` bits is in one of the runs. The frame ends the pulses, so the
/// last place that holds its bits is it.
fn find(runs: &[Vec<Symbol>], needles: &[(Vec<bool>, usize)], least: usize) -> Option<Line> {
    for run in runs.iter().rev() {
        for (needle, count) in needles.iter().filter(|n| n.0.len() >= least) {
            for inverted in [false, true] {
                let Some(first) = rfind(run, needle, inverted) else { continue };
                let symbols: Vec<Symbol> = run.iter().map(|s| Symbol { bit: s.bit != inverted, ..*s }).collect();
                let count = (*count).min(symbols.len() - first);
                return Some(Line { symbols, first, count, missing: 0, matched: true });
            }
        }
    }
    None
}

/// The bit patterns that would show where the frame is, with the frame's length: the decode's data
/// (its first 64 bits when it is longer), as it stands, without leading zero bytes, reversed, and as some decoders
/// have it.
fn needles(signal: &DecodedSignal) -> Vec<(Vec<bool>, usize)> {
    let n = signal.data_count_bit;
    let bits = |v: u64, n: usize| (0..n).rev().map(|i| (v >> i) & 1 == 1).collect::<Vec<bool>>();
    let mut out = Vec::new();
    let short = n.min(64);
    out.push((bits(signal.data, short), n));
    let used = 64 - (signal.data.leading_zeros() as usize / 8) * 8;
    if n > 64 && used < 64 {
        out.push((bits(signal.data, used), n));
    }
    let mut back = bits(signal.data, short);
    back.reverse();
    out.push((back, n));
    // Bits that stand at the top of the word, and the last of them can be lost in the pause (Mazda V2).
    if n > MIN_NEEDLE && n < 64 && signal.data & ((1 << (64 - n)) - 1) == 0 {
        out.push((bits(signal.data >> (64 - n), n), n));
        out.push((bits(signal.data >> (65 - n), n - 1), n - 1));
    }
    // A decoder's sync word can be made of pulses that are no bits (Mazda V1).
    if n > 64 {
        out.push((bits(signal.data, 56), n - 8));
    }
    // A pattern of one value fits any preamble.
    out.retain(|(b, _)| b.len() >= MIN_NEEDLE && b.iter().any(|x| *x != b[0]));
    out
}

fn rfind(run: &[Symbol], needle: &[bool], inverted: bool) -> Option<usize> {
    let last = run.len().checked_sub(needle.len())?;
    (0..=last).rev().find(|&at| needle.iter().zip(&run[at..]).all(|(n, s)| *n == (s.bit != inverted)))
}

/// Manchester and differential Manchester, every run of whole bits in both phases.
fn manchester(pulses: &[LevelDuration], start_us: u64, timing: &ProtocolTiming, differential: bool) -> Vec<Vec<Symbol>> {
    let te = f64::from(timing.te_short);
    // A receiver that stretches the carrier shortens the pauses as much. Such a signal is on as long
    // as it is off, so half the mean difference is what to take out again.
    let near: Vec<&LevelDuration> = pulses.iter().filter(|p| f64::from(p.duration_us) < 2.9 * te).collect();
    let sum = |level: bool| near.iter().filter(|p| p.level == level).map(|p| f64::from(p.duration_us)).sum::<f64>();
    let skew = if near.len() < 16 { 0.0 } else { ((sum(true) - sum(false)) / near.len() as f64).clamp(-0.45 * te, 0.45 * te) };
    let units = |p: &LevelDuration| {
        let fair = f64::from(p.duration_us) + if p.level { -skew } else { skew };
        if fair < 0.4 * te || fair > 2.6 * te { 0 } else if fair < 1.5 * te { 1 } else { 2 }
    };
    let mut out = Vec::new();
    // Half bits of the run being collected: level, start, end.
    let mut halves: Vec<(bool, u64, u64)> = Vec::new();
    let mut t = start_us;
    for p in pulses {
        let d = u64::from(p.duration_us);
        match units(p) {
            0 => {
                // The pulse that ends a run can hold one more half bit of its own level, and so can
                // the one before the next run.
                if !halves.is_empty() {
                    halves.push((p.level, t, t + d.min(te as u64)));
                    split(&halves, differential, &mut out);
                    halves.clear();
                }
                if d as f64 > 0.4 * te {
                    halves.push((p.level, t + d - d.min(te as u64), t + d));
                }
            }
            1 => halves.push((p.level, t, t + d)),
            _ => halves.extend([(p.level, t, t + d / 2), (p.level, t + d / 2, t + d)]),
        }
        t += d;
    }
    split(&halves, differential, &mut out);
    out
}

/// The runs of whole bits in `halves`, from an even and from an odd half on.
fn split(halves: &[(bool, u64, u64)], differential: bool, out: &mut Vec<Vec<Symbol>>) {
    for phase in 0..2usize {
        let mut run: Vec<Symbol> = Vec::new();
        let mut before: Option<bool> = phase.checked_sub(1).and_then(|i| halves.get(i)).map(|h| h.0);
        for pair in halves.get(phase..).unwrap_or(&[]).chunks_exact(2) {
            let ((a, start, _), (b, _, end)) = (pair[0], pair[1]);
            let bit = if differential {
                // a transition between all bits, and a 1 has one in its middle too
                (before != Some(a)).then_some(a != b)
            } else {
                (a != b).then_some(a)
            };
            before = Some(b);
            match bit {
                Some(bit) => run.push(Symbol { start_us: start, end_us: end, bit }),
                None if run.len() >= MIN_RUN => out.push(std::mem::take(&mut run)),
                None => run.clear(),
            }
        }
        if run.len() >= MIN_RUN {
            out.push(run);
        }
    }
}

/// Miller (delay modulation), a bit cell of `te_short`: a 1 has a transition in the middle of its cell, a 0 none, and two 0s
/// in a row have one between them. Only the transitions count, not the levels: the time between two is one, one and a half or
/// two cells, and half a cell where a 1 leads up to a sync on the cell boundary. Every run of whole cells, in both phases.
fn miller(pulses: &[LevelDuration], start_us: u64, timing: &ProtocolTiming) -> Vec<Vec<Symbol>> {
    let half = f64::from(timing.te_short) / 2.0;
    if half < 1.0 {
        return Vec::new();
    }
    // Each pulse as half cells, 0 where it is none of 1..=4.
    let halves = |p: &LevelDuration| {
        let n = (f64::from(p.duration_us) / half).round();
        if (1.0..=4.0).contains(&n) && (f64::from(p.duration_us) - n * half).abs() <= 0.43 * half { n as usize } else { 0 }
    };
    let mut out = Vec::new();
    // The runs of pulses that are all half cells, each with the times its transitions lie at.
    let mut at = start_us;
    let mut runs: Vec<Vec<(usize, u64)>> = vec![Vec::new()];
    for p in pulses {
        let n = halves(p);
        let run = runs.last_mut().expect("one run at least");
        if n == 0 {
            if !run.is_empty() {
                runs.push(Vec::new());
            }
        } else {
            // A transition at the run's first pulse's start, and one at each end.
            if run.is_empty() {
                run.push((0, at));
            }
            let last = run.last().map_or(0, |r| r.0);
            run.push((last + n, at + u64::from(p.duration_us)));
        }
        at += u64::from(p.duration_us);
    }
    for run in runs.iter().filter(|r| r.len() > MIN_RUN) {
        for phase in 0..2 {
            // The cell boundaries are on the half cells of this parity; a transition on the others is a 1.
            let mid = |h: usize| (h + phase) % 2 == 1;
            let time = |h: usize| {
                // Between the two transitions around it, in proportion.
                let k = run.partition_point(|r| r.0 <= h).clamp(1, run.len() - 1);
                let ((h0, t0), (h1, t1)) = (run[k - 1], run[k]);
                t0 + ((t1 - t0) as f64 * (h - h0) as f64 / (h1 - h0) as f64) as u64
            };
            let first_cell = (run[0].0 + phase).div_ceil(2) * 2 - phase;
            let end = run[run.len() - 1].0;
            let mut cells: Vec<Symbol> = Vec::new();
            let mut flush = |cells: &mut Vec<Symbol>| {
                if cells.len() >= MIN_RUN {
                    out.push(std::mem::take(cells));
                }
                cells.clear();
            };
            let mut j = 0;
            let mut cell = first_cell;
            while cell + 2 <= end {
                while j < run.len() && run[j].0 < cell {
                    j += 1;
                }
                let on_mid = run[j..].iter().take_while(|r| r.0 <= cell + 1).any(|r| r.0 == cell + 1 && mid(r.0));
                let bit = on_mid;
                // On the boundary in front of this cell: only between two 0s.
                let on_edge = run[j..].first().is_some_and(|r| r.0 == cell) && cell > first_cell;
                let broken = on_edge && (bit || cells.last().is_some_and(|s| s.bit))
                    || !on_edge && cell > first_cell && !bit && cells.last().is_some_and(|s| !s.bit);
                if broken {
                    flush(&mut cells);
                }
                cells.push(Symbol { start_us: time(cell), end_us: time(cell + 2), bit });
                cell += 2;
            }
            flush(&mut cells);
        }
    }
    out
}

/// PWM: a bit is a pulse and the pause beside it. In most remotes one is long and the other short, and
/// the longer tells the bit; in some (the first Kia and Honda ones) both are short or both are long.
fn pwm(pulses: &[LevelDuration], start_us: u64, timing: &ProtocolTiming) -> Vec<Vec<Symbol>> {
    let (short, long) = (f64::from(timing.te_short), f64::from(timing.te_long));
    let (mid, top) = ((short + long) / 2.0, 1.6 * long);
    let period = (short + long) as u64;
    let mut out = Vec::new();
    for (alike, high_first) in [(false, true), (false, false), (true, true), (true, false)] {
        let mut run: Vec<Symbol> = Vec::new();
        let (mut t, mut i) = (start_us, 0);
        while i < pulses.len() {
            let a = &pulses[i];
            let da = f64::from(a.duration_us);
            let b = pulses.get(i + 1);
            let db = b.map_or(f64::INFINITY, |b| f64::from(b.duration_us));
            let whole = a.level == high_first && da > 0.4 * short && da < top;
            // the pause behind the last pulse runs into the gap
            let ends = db >= top;
            let (a_long, b_long) = (da > mid, db > mid);
            let bit = (ends || (a_long == b_long) == alike).then_some(a_long);
            match bit.filter(|_| whole) {
                Some(bit) => {
                    let whole_us = u64::from(a.duration_us) + b.map_or(0, |b| u64::from(b.duration_us));
                    run.push(Symbol { start_us: t, end_us: t + if ends { period } else { whole_us }, bit: bit == (high_first || alike) });
                    t += whole_us;
                    i += 2;
                    if !ends {
                        continue;
                    }
                }
                None => {
                    t += u64::from(a.duration_us);
                    i += 1;
                }
            }
            if run.len() >= MIN_RUN {
                out.push(std::mem::take(&mut run));
            }
            run.clear();
        }
        if run.len() >= MIN_RUN {
            out.push(run);
        }
    }
    out
}

/// Pulse width coding in which only the carrier pulses tell the bit (`carrier`), or only the pauses behind them, and what
/// stands beside them is always about as long.
fn widths(pulses: &[LevelDuration], start_us: u64, carrier: bool) -> Vec<Vec<Symbol>> {
    let of = |level: bool| -> Vec<f64> { pulses.iter().filter(|p| p.level == level).map(|p| f64::from(p.duration_us)).collect() };
    let mut beside = of(!carrier);
    beside.sort_by(f64::total_cmp);
    let (Some(border), Some(usual)) = (border(of(carrier)), beside.get(beside.len() / 2)) else { return Vec::new() };
    let mut out = Vec::new();
    let mut run: Vec<Symbol> = Vec::new();
    let mut at = start_us;
    for (i, p) in pulses.iter().enumerate() {
        let (from, us) = (at, u64::from(p.duration_us));
        at += us;
        if !p.level {
            continue;
        }
        let pause = pulses.get(i + 1).map_or(u64::MAX, |g| u64::from(g.duration_us));
        let (told, other) = if carrier { (us, pause) } else { (pause, us) };
        let (told, other) = (told as f64, other as f64);
        // The pause behind the last pulse runs into the gap.
        let ends = other > 1.6 * usual;
        if told > 2.7 * border || told < 0.2 * border || (ends && !carrier) {
            out.extend(Some(std::mem::take(&mut run)).filter(|r| r.len() >= MIN_RUN));
            continue;
        }
        let end_us = from + us + if ends { *usual as u64 } else { pause };
        run.push(Symbol { start_us: from, end_us, bit: told > border });
        if ends {
            out.extend(Some(std::mem::take(&mut run)).filter(|r| r.len() >= MIN_RUN));
        }
    }
    out.extend(Some(run).filter(|r| r.len() >= MIN_RUN));
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    const TIMING: ProtocolTiming = ProtocolTiming { te_short: 250, te_long: 500, te_delta: 100, min_count_bit: 16 };

    fn signal(data: u64, bits: usize) -> DecodedSignal {
        DecodedSignal::new(data, bits)
    }

    /// Pulses of `halves`, one `te` each, neighbours of one level merged, with `skew` µs added to
    /// every carrier pulse and taken from every pause.
    fn wire(halves: &[bool], te: u32, skew: i32) -> Vec<LevelDuration> {
        let mut out: Vec<LevelDuration> = Vec::new();
        for &h in halves {
            match out.last_mut() {
                Some(p) if p.level == h => p.duration_us += te,
                _ => out.push(LevelDuration::new(h, te)),
            }
        }
        for p in &mut out {
            p.duration_us = (p.duration_us as i32 + if p.level { skew } else { -skew }) as u32;
        }
        out
    }

    fn manchester_halves(data: u64, bits: usize) -> Vec<bool> {
        (0..bits).rev().flat_map(|i| { let b = (data >> i) & 1 == 1; [b, !b] }).collect()
    }

    /// The decoder's bits are found behind a preamble, in either polarity, whatever the receiver
    /// did to the pulse widths, and each bit has its place in time.
    #[test]
    fn manchester_bits_are_the_decoders() {
        let data = 0xA5C3_0F17_9B2D_6E81u64;
        for (sent, skew) in [(data, 0), (!data, 0), (data, 60), (!data, -60)] {
            let mut pulses = wire(&[true, false].repeat(20), 250, skew);
            pulses.push(LevelDuration::new(false, 3_400));
            pulses.extend(wire(&manchester_halves(sent, 64), 250, skew));
            pulses.push(LevelDuration::new(false, 50_000));
            let mut on_air: Vec<LevelDuration> = Vec::new();
            for p in pulses {
                match on_air.last_mut() {
                    Some(l) if l.level == p.level => l.duration_us += p.duration_us,
                    _ => on_air.push(p),
                }
            }
            let line = read(&on_air, 1_000, Coding::Manchester, &TIMING, &signal(data, 64)).unwrap();
            assert!(line.matched, "skew {skew}");
            assert_eq!(line.count, 64);
            let bytes: Vec<u8> = line.bytes().iter().map(|b| b.value).collect();
            assert_eq!(bytes, data.to_be_bytes());
            let f = line.frame();
            assert!(f.windows(2).all(|w| w[0].end_us == w[1].start_us), "bits follow one another");
            let length = f[63].end_us - f[0].start_us;
            assert!(length.abs_diff(32_000) < 400, "{length}");
        }
    }

    #[test]
    fn differential_manchester_bits() {
        let data = 0x9D3A_55F0_1C27_8E4Bu64;
        let (mut level, mut halves) = (false, Vec::new());
        for i in (0..64).rev() {
            level = !level;
            halves.push(level);
            if (data >> i) & 1 == 1 {
                level = !level;
            }
            halves.push(level);
        }
        let mut pulses = vec![LevelDuration::new(false, 9_000)];
        pulses.extend(wire(&halves, 250, 0));
        let line = read(&pulses, 0, Coding::DifferentialManchester, &TIMING, &signal(data, 64)).unwrap();
        assert!(line.matched);
        assert_eq!(line.bytes().iter().fold(0u64, |v, b| (v << 8) | u64::from(b.value)), data);
    }

    /// A frame whose first bits came in damaged, and which its decoder read all the same: the bytes are cut where the
    /// whole frame's are, and how many bits are missing is said. In one that is only shorter than the decoder's word
    /// nothing is.
    #[test]
    fn a_frame_without_its_first_bits() {
        let data = 0x0001_06FF_1C2E_25C5u64;
        let halves: Vec<bool> = (0..64).rev().flat_map(|i| [data >> i & 1 == 1, data >> i & 1 == 0]).collect();
        for cut in [0, 3, 8, 13] {
            let mut pulses = vec![LevelDuration::new(false, 9_000)];
            pulses.extend(wire(&halves[2 * cut..], 250, 0));
            let line = read(&pulses, 0, Coding::Manchester, &TIMING, &signal(data, 64)).unwrap();
            // (The first half of the first bit there is part of the silence when it is low.)
            assert!(line.matched && line.missing.abs_diff(cut) <= 1 && line.missing + line.frame().len() == 64, "{cut}: {}", line.missing);
            let bytes = line.bytes();
            assert!(bytes[1..].iter().all(|b| b.bits == 8) && bytes[0].bits == 8 - line.missing % 8, "{cut}");
            let last = |n: usize| bytes[bytes.len() - n..].iter().fold(0u64, |v, b| v << 8 | u64::from(b.value));
            assert_eq!(last(6), data & 0xFFFF_FFFF_FFFF, "{cut}");
        }
        // Behind the 64 bits of its word a decoder counts 16 that are not in the pulses it was given.
        let mut pulses = vec![LevelDuration::new(false, 9_000)];
        pulses.extend(wire(&halves, 250, 0));
        assert_eq!(read(&pulses, 0, Coding::Manchester, &TIMING, &signal(data, 80)).unwrap().missing, 0);
    }

    #[test]
    fn pwm_bits_with_the_last_pause_lost_in_the_gap() {
        let timing = ProtocolTiming { te_short: 400, te_long: 800, te_delta: 100, min_count_bit: 24 };
        let data = 0x5A_C317u64;
        let mut pulses = Vec::new();
        for i in (0..24).rev() {
            let one = (data >> i) & 1 == 1;
            pulses.push(LevelDuration::new(true, if one { 800 } else { 400 }));
            pulses.push(LevelDuration::new(false, if one { 400 } else { 800 }));
        }
        pulses.last_mut().unwrap().duration_us += 12_000;
        let line = read(&pulses, 0, Coding::Pwm, &timing, &signal(data, 24)).unwrap();
        assert!(line.matched);
        assert_eq!(line.bytes().iter().map(|b| b.value).collect::<Vec<_>>(), [0x5A, 0xC3, 0x17]);
        assert_eq!(line.frame()[23].end_us, 24 * 1_200);
    }

    #[test]
    fn pwm_with_pulse_and_pause_alike() {
        let data = 0x9C3Au64;
        let mut pulses = Vec::new();
        for i in (0..16).rev() {
            let us = if (data >> i) & 1 == 1 { 500 } else { 250 };
            pulses.extend([LevelDuration::new(true, us), LevelDuration::new(false, us)]);
        }
        pulses.last_mut().unwrap().duration_us += 9_000;
        let line = read(&pulses, 0, Coding::Pwm, &TIMING, &signal(data, 16)).unwrap();
        assert!(line.matched);
        assert_eq!(line.bytes().iter().map(|b| b.value).collect::<Vec<_>>(), [0x9C, 0x3A]);
    }

    /// Only the pulse, or only the pause behind it, tells the bit; what stands beside it is always long.
    #[test]
    fn one_of_the_two_tells_the_bit() {
        let timing = ProtocolTiming { te_short: 300, te_long: 3_400, te_delta: 150, min_count_bit: 64 };
        let data = 0x2D37_6746_E42A_3386u64;
        for carrier in [true, false] {
            let mut pulses: Vec<LevelDuration> = [LevelDuration::new(true, 300), LevelDuration::new(false, 3_700)].repeat(24);
            pulses.extend([LevelDuration::new(true, 300), LevelDuration::new(false, 15_900)]);
            for i in (0..64).rev() {
                let one = data >> i & 1 == 1;
                let (on, off) = if carrier { (if one { 600 } else { 300 }, 3_700) } else { (300, if one { 3_400 } else { 1_700 }) };
                pulses.extend([LevelDuration::new(true, on), LevelDuration::new(false, off)]);
            }
            pulses.push(LevelDuration::new(true, 300));
            pulses.push(LevelDuration::new(false, 15_900));
            let line = read(&pulses, 0, Coding::Pwm, &timing, &signal(data, 64)).unwrap();
            assert!(line.matched && line.frame().windows(2).all(|w| w[0].end_us == w[1].start_us));
            assert_eq!(line.bytes().iter().fold(0u64, |v, b| (v << 8) | u64::from(b.value)), data);
            assert_eq!(line.frame()[0].start_us, 24 * 4_000 + 16_200);
        }
    }

    /// A frame whose bits are not in the signal still gives the bits as sent, and says so.
    #[test]
    fn bits_as_sent_when_the_decoder_reports_others() {
        let mut halves = manchester_halves(0xFFFF, 16);
        halves.extend(manchester_halves(0x2C91_A7E5, 32));
        let line = read(&wire(&halves, 250, 0), 0, Coding::Manchester, &TIMING, &signal(0x1234_5678_9ABC, 48)).unwrap();
        assert!(!line.matched);
        assert_eq!(line.frame().len() + line.first, line.symbols.len());
        assert!(read(&[], 0, Coding::Manchester, &TIMING, &signal(1, 64)).is_none());
    }

    /// Miller: Honda V6's frame as its encoder sends it, in either polarity and with uneven widths, holds the decoder's 64
    /// bits, one cell of 800 µs each; the run is the second block, the one the decoder reports on.
    #[test]
    fn miller_bits_are_the_decoders() {
        let honda = crate::protocols::ProtocolRegistry::new().get("Honda V6").map(|d| (d.timing(), d.encode(&signal(0xC3A5_0F96_17E8_2B4D, 64), 0)));
        let Some((timing, Some(pulses))) = honda else { panic!("Honda V6 sends its block") };
        for (flip, wobble) in [(false, 0i32), (true, 0), (false, 120), (true, -120)] {
            let on_air: Vec<LevelDuration> = pulses
                .iter()
                .enumerate()
                .map(|(i, p)| LevelDuration::new(p.level != flip, (p.duration_us as i32 + if i % 3 == 0 { wobble } else { -wobble / 2 }).max(1) as u32))
                .collect();
            let line = read(&on_air, 0, Coding::Miller, &timing, &signal(0xC3A5_0F96_17E8_2B4D, 64)).unwrap();
            assert!(line.matched, "flip {flip} wobble {wobble}");
            assert_eq!(line.bytes().iter().map(|b| b.value).collect::<Vec<_>>(), 0xC3A5_0F96_17E8_2B4Du64.to_be_bytes());
            let f = line.frame();
            assert!(f.windows(2).all(|w| w[0].end_us == w[1].start_us), "the cells follow one another");
            assert!(f.iter().all(|s| (s.end_us - s.start_us).abs_diff(800) < 200), "{f:?}");
            // The `1 0 1` start is in front of it, and zeros before that.
            let before: Vec<bool> = line.symbols[..line.first].iter().rev().take(5).map(|s| s.bit).collect();
            assert_eq!(before, [true, false, true, false, false]);
        }
        // The two 0s of `0 0` with no transition between them, or a transition between `1` and `0`, end a run.
        let cells = |w: &[u32]| miller(&w.iter().enumerate().map(|(i, &d)| LevelDuration::new(i % 2 == 0, d)).collect::<Vec<_>>(), 0, &timing);
        let zeros = [800u32; 12];
        assert_eq!(cells(&zeros).iter().map(Vec::len).max(), Some(12), "a transition between every two 0s");
        assert!(cells(&[800, 800, 800, 800, 800, 2400, 800, 800, 800, 800, 800]).iter().all(|r| r.len() < MIN_RUN + 2));
    }

    /// A wake-up that is longer than the frame, with a pause between them, is not taken for it.
    #[test]
    fn the_frame_is_not_the_wake_up() {
        let mut pulses = wire(&manchester_halves(u64::MAX, 60), 250, 0);
        pulses.last_mut().unwrap().duration_us += 3_000;
        pulses.extend(wire(&manchester_halves(0x91A7_E52C, 32), 250, 0));
        let line = read(&pulses, 0, Coding::Manchester, &TIMING, &signal(0x1234_5678_9ABC, 48)).unwrap();
        assert!(!line.matched);
        assert_eq!(line.bytes().iter().map(|b| b.value).collect::<Vec<_>>(), [0x91, 0xA7, 0xE5, 0x2C]);
        // With nothing but a wake-up, that is what there is.
        let line = read(&wire(&manchester_halves(u64::MAX, 60), 250, 0), 0, Coding::Manchester, &TIMING, &signal(1, 48)).unwrap();
        assert_eq!(line.frame().len(), 60);
    }
}
