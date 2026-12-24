//! A press with other bits in it: read by the rules of [`crate::analysis::reverse`], changed by hand, and written back
//! into pulses, to be sent or saved.
//!
//! A press is more than one frame: a wake-up, the frame several times over, pauses. All of that stays. Each copy of the
//! frame gets what was changed in one of them, and its checksums are put right.

use crate::analysis::check::{fix_bits, Check};
use crate::analysis::reverse::{self, Bit, Burst, Lengths, Row, Rules, Table};
use crate::capture::{RfModulation, StoredLevelDuration};
use crate::parts::{sent, stored, Part, Slice};
use crate::protocols::protocol_info;
use crate::radio::preset::{choose_tx_preset, TxModulation};
use crate::radio::LevelDuration;
use crate::recording::Recording;

/// Pieces of a copy with fewer pulses are dirt.
const LEAST: usize = 4;

/// The bits a press is to have.
#[derive(Debug, Clone, Copy)]
pub struct Change<'a> {
    /// The row of the table they were made from, by its place.
    pub row: usize,
    /// They stand in the place of that row's. None: as it was recorded.
    pub bits: &'a [Bit],
    /// Put right in every copy.
    pub checks: &'a [Check],
}

/// A press, or a signal nothing reads, and how it was read.
#[derive(Debug, Clone, Copy)]
pub struct Read<'a> {
    pub rec: &'a Recording,
    pub parts: &'a [Part],
    /// The bursts [`crate::parts::slices`] cut the parts into, and the rows they were read into.
    pub slices: &'a [Slice],
    pub table: &'a Table,
    pub rules: &'a Rules,
    pub lengths: Lengths,
}

/// Pulses and pauses, put together.
#[derive(Default)]
struct Press {
    out: Vec<LevelDuration>,
}

impl Press {
    fn push(&mut self, level: bool, us: u32) {
        match self.out.last_mut() {
            Some(last) if last.level == level => last.duration_us = last.duration_us.saturating_add(us),
            _ => self.out.push(LevelDuration::new(level, us)),
        }
    }

    fn pulses(&mut self, pulses: &[StoredLevelDuration]) {
        pulses.iter().for_each(|p| self.push(p.level, p.duration_us));
    }

    /// Until `us` have passed since the press began, if they have not yet.
    fn quiet_until(&mut self, us: u64) {
        let long: u64 = self.out.iter().map(|p| u64::from(p.duration_us)).sum();
        if us > long && long > 0 {
            self.push(false, u32::try_from(us - long).unwrap_or(u32::MAX));
        }
    }

    fn quiet(&mut self, us: u64) {
        if us > 0 && !self.out.is_empty() {
            self.push(false, u32::try_from(us).unwrap_or(u32::MAX));
        }
    }
}

/// The pulses from the first that is on to the last that is.
fn trimmed(rec: &Recording, at: std::ops::Range<usize>) -> std::ops::Range<usize> {
    let on = |i: &usize| rec.pulses[*i].level;
    match (at.clone().find(on), at.clone().rev().find(on)) {
        (Some(a), Some(z)) => a..z + 1,
        _ => at.start..at.start,
    }
}

/// A press as it was recorded, from its first pulse to its last. Between its copies it is quiet, whatever the receiver
/// heard there.
pub fn recorded(rec: &Recording, part: &Part) -> Vec<LevelDuration> {
    let mut out = Press::default();
    let copies: Vec<_> = sent(rec, part).into_iter().map(|c| trimmed(rec, c)).filter(|c| !c.is_empty()).collect();
    let Some(first) = copies.first() else { return Vec::new() };
    let begin = rec.starts[first.start];
    for c in copies {
        out.quiet_until(rec.starts[c.start] - begin);
        out.pulses(&stored(rec, c));
    }
    out.out
}

/// What becomes of one copy of the frame.
enum Fate {
    /// It gets these bits: its own, but for those that were changed.
    Changed(Vec<Bit>),
    /// The same of a copy that was sent the other way round, as some remotes send every other one.
    Turned(Vec<Bit>),
    /// It was received badly: the copy that was changed takes its place, the other way round if this one was.
    Replaced(bool),
    /// It is another frame, and stays what it is.
    Other,
}

fn fate(own: &Row, model: &Row, change: &Change) -> Fate {
    // The bits both of them have, as a decoder read them, if one did: behind a bit that was lost a burst's own stand in the
    // wrong columns.
    let columns = 0..frame_end(model);
    let both = columns.clone().filter_map(|c| Some((own.bit(c)?, model.bit(c)?)));
    let (n, same) = both.fold((0, 0), |(n, s), (a, b)| (n + 1, s + usize::from(a == b)));
    let astray = |c: usize| own.get(c).flatten().is_some_and(|b| own.told.get(c).copied().flatten().is_some_and(|told| told != b));
    let whole = own.at == model.at && own.bits.len() == model.bits.len() && own.bits.iter().zip(&model.bits).all(|(a, b)| a.is_some() == b.is_some()) && !columns.clone().any(astray);
    // (Frames that take turns begin alike: a few bits in common say nothing.)
    let known = columns.filter(|&c| model.bit(c).is_some()).count();
    // The copies of a press can count themselves: what was not changed stays each copy's own.
    let bits = |turned: bool| change.bits.iter().enumerate().map(|(i, b)| if model.bits.get(i) == Some(b) { own.bits[i] } else { b.map(|b| b != turned) }).collect();
    match (whole, n * 2 > known && same * 100 >= n * 85) {
        (true, true) => Fate::Changed(bits(false)),
        (false, true) => Fate::Replaced(false),
        (_, false) if n * 2 > known && same * 100 <= n * 15 => if whole { Fate::Turned(bits(true)) } else { Fate::Replaced(true) },
        _ => Fate::Other,
    }
}

/// The column behind a frame's last bit: what follows is its pause, or the wake-up of the next.
fn frame_end(model: &Row) -> usize {
    model.told.iter().rposition(Option::is_some).map_or(model.at + model.bits.len(), |c| c + 1)
}

fn put_right(mut bits: Vec<Bit>, checks: &[Check]) -> Vec<Bit> {
    fix_bits(checks, &mut bits);
    bits
}

/// The press that row `change.row` is a copy of, with the bits of `change`. Every pulse is as long as it was meant to be.
pub fn press(read: &Read, change: &Change) -> Vec<LevelDuration> {
    let (Some(of), Some(model)) = (read.slices.get(change.row), read.table.rows.get(change.row)) else { return Vec::new() };
    let Some(part) = read.parts.get(of.part) else { return Vec::new() };
    let rec = read.rec;
    // Copies that follow each other without a pause are one piece: a burst can begin a little before the copy it holds.
    let mut copies: Vec<std::ops::Range<usize>> = Vec::new();
    for c in sent(rec, part) {
        match copies.last_mut() {
            Some(last) if c.start <= last.end => last.end = c.end.max(last.end),
            _ => copies.push(c),
        }
    }
    // A burst without the noise before the signal: how many of its pulses are noise.
    let copy_of = |s: &Slice| copies.iter().find(|c| c.start < s.pulses.end && c.end > s.pulses.start);
    let noise = |s: &Slice| copy_of(s).map_or(0, |c| c.start.saturating_sub(s.pulses.start));
    // And with the pulse that ends its last gap, which the burst was cut before.
    let whole = |s: &Slice| {
        let end = copy_of(s).map_or(0, |c| c.end);
        s.pulses.start..if end == s.pulses.end + 2 && rec.pulses[end - 1].level { end } else { s.pulses.end }
    };
    let write = |at: std::ops::Range<usize>, row: &Row, bits: &[Bit], skip: usize| reverse::write(&stored(rec, at), read.rules, row, bits, &read.lengths, skip);
    let changed = put_right(change.bits.to_vec(), change.checks);
    // What follows the frame, a mark or the pause, is no bit, and need not be the same behind each copy.
    let long = frame_end(model).saturating_sub(model.at).min(model.bits.len());
    let tail = model.bits[..long].iter().skip(long * 3 / 4).position(Option::is_none).map_or(long, |i| long * 3 / 4 + i);
    let round = |bits: &[Bit], turned: bool| -> Vec<Bit> { bits.iter().map(|b| b.map(|b| b != turned)).collect() };
    let repaired = |own: &Row, turned: bool| -> Vec<Bit> {
        let changed = round(&changed, turned);
        let edited = |i: usize| change.bits.get(i) != model.bits.get(i);
        let at = |i: usize| if i < tail || edited(i) { changed.get(i).copied() } else { own.bits.get(i).copied() };
        (0..changed.len().max(own.bits.len())).map_while(at).collect()
    };
    let mut out = Press::default();
    // Where the piece before this one ended in the recording.
    let mut before: Option<u64> = None;
    let mut put = |out: &mut Press, at: std::ops::Range<usize>, pulses: Vec<StoredLevelDuration>| {
        if let Some(end) = before {
            out.quiet(rec.starts[at.start].saturating_sub(end));
        }
        out.pulses(&pulses);
        before = Some(rec.starts[at.end]);
    };
    // A wake-up of its own, or what else is no frame.
    let other = |range: std::ops::Range<usize>| Some(trimmed(rec, range)).filter(|r| !r.is_empty());
    let plain = Row::default();
    // One burst can hold several copies: up to where all is written, and which bursts are.
    let (mut done, mut written) = (0, 0);
    for copy in &copies {
        let mut from = copy.start.max(done);
        let bursts = read.slices.iter().enumerate().skip(written).filter(|(_, s)| s.part == of.part && s.pulses.start < copy.end && s.pulses.end > copy.start);
        for (i, s) in bursts {
            written = i + 1;
            let skip = noise(s);
            let start = s.pulses.start + skip;
            if let Some(range) = other(from..start.max(from)) {
                put(&mut out, range.clone(), write(range, &plain, &[], 0));
            }
            let own = &read.table.rows[i];
            let pulses = match fate(own, model, change) {
                Fate::Changed(bits) => write(whole(s), own, &put_right(bits, change.checks), skip),
                Fate::Turned(bits) => write(whole(s), own, &round(&put_right(round(&bits, true), change.checks), true), skip),
                // Its own beginning is there: what stands before the frame is its own too.
                Fate::Replaced(turned) if own.at == model.at && own.bits.len() >= LEAST * 2 => write(whole(s), own, &repaired(own, turned), skip),
                Fate::Replaced(turned) => write(whole(of), model, &round(&changed, turned), noise(of)),
                Fate::Other => write(whole(s), own, &own.bits, skip),
            };
            put(&mut out, start..whole(s).end, pulses);
            from = whole(s).end;
        }
        if let Some(range) = other(from..copy.end.max(from)) {
            put(&mut out, range.clone(), write(range, &plain, &[], 0));
        }
        done = from.max(copy.end);
    }
    out.out
}

/// How a press was sent: on which frequency (Hz), and OOK or 2-FSK. As it was measured, as its file says, or else as its
/// protocol is sent.
pub fn keying(rec: &Recording, part: &Part) -> (u32, TxModulation) {
    let of: Vec<_> = rec.bursts.iter().filter(|b| b.start_us < part.end_us && b.end_us > part.start_us).collect();
    let middle = |mut v: Vec<f64>| {
        v.sort_by(f64::total_cmp);
        v.get(v.len() / 2).copied()
    };
    // The bursts that were read say it best.
    let read: Vec<_> = of.iter().filter(|b| b.frame.is_some()).copied().collect();
    let of = if read.is_empty() { of } else { read };
    let carrier = middle(of.iter().filter_map(|b| b.carrier_hz).map(f64::from).collect());
    let frequency = carrier.map_or(rec.frequency, |hz| (hz / 1e3).round() as u32 * 1_000);
    let fm = of.iter().filter(|b| b.path == Some(RfModulation::FM)).count();
    let am = of.iter().filter(|b| b.path == Some(RfModulation::AM)).count();
    let path = if fm + am == 0 { rec.modulation } else if fm > am { Some(RfModulation::FM) } else { Some(RfModulation::AM) };
    if path == Some(RfModulation::FM) {
        if let Some(hz) = middle(of.iter().filter_map(|b| b.deviation_hz).map(f64::from).collect()) {
            return (frequency, TxModulation::Fsk { deviation_hz: hz });
        }
    }
    let protocol = part.copies.iter().find_map(|c| c.frame).and_then(|f| protocol_info(&rec.frames[f].protocol));
    (frequency, choose_tx_preset(rec.rf_preset.as_ref(), path, protocol.map(|i| i.presets)).1)
}

/// The bursts of a press that was put together, cut at every pause of `pause_us` or more, and when each begins (µs).
fn bursts(pulses: &[LevelDuration], pause_us: u32) -> Vec<(u64, Burst)> {
    let (mut out, mut now): (Vec<(u64, Burst)>, u64) = (Vec::new(), 0);
    let mut open = false;
    for p in pulses {
        let pause = !p.level && p.duration_us >= pause_us;
        // A burst begins with a pulse, as it is cut from a recording.
        if p.level && !open {
            out.push((now, Burst { pulses: Vec::new(), press: 0 }));
            open = true;
        }
        if pause {
            open = false;
        } else if let Some((_, b)) = out.last_mut().filter(|_| open) {
            b.pulses.push(StoredLevelDuration { level: p.level, duration_us: p.duration_us });
        }
        now += u64::from(p.duration_us);
    }
    for (_, b) in &mut out {
        b.pulses.truncate(b.pulses.iter().rposition(|p| p.level).map_or(0, |z| z + 1));
    }
    out.retain(|(_, b)| b.pulses.len() >= LEAST * 2);
    out
}

/// Read a press that was put together again: the bits of its copies, as [`reverse::read`] lines them up.
pub fn read_again(pulses: &[LevelDuration], pause_us: u32, rules: &Rules) -> Table {
    let bursts: Vec<Burst> = bursts(pulses, pause_us).into_iter().map(|b| b.1).collect();
    reverse::read(&bursts, rules)
}

/// Where the bits of a frame are in a press that was put together: when each begins and ends (µs), in the first copy that
/// has them all. Empty: none has.
pub fn places(pulses: &[LevelDuration], pause_us: u32, rules: &Rules, bits: &[Bit]) -> Vec<(f64, f64)> {
    if bits.is_empty() {
        return Vec::new();
    }
    bursts(pulses, pause_us)
        .iter()
        .find_map(|(start, burst)| {
            let all = reverse::places(&burst.pulses, rules);
            let at = all.windows(bits.len()).position(|w| w.iter().zip(bits).all(|(a, b)| a.0 == *b))?;
            Some(all[at..at + bits.len()].iter().map(|b| (*start as f64 + b.1, *start as f64 + b.2)).collect())
        })
        .unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::check::Kind;
    use crate::parts;
    use crate::recording;

    /// Three presses of a made-up remote: a wake-up of its own, then the frame three times: 40 bits and their XOR.
    fn made() -> Recording {
        let mut raw: Vec<i64> = vec![-50_000];
        for press in 0..6u64 {
            raw.extend([400, -400].repeat(20));
            *raw.last_mut().unwrap() = -9_000;
            let data = 0x9A_5C00_0000u64 | (press * 0x2B1D % 0x1_0000) << 8 | press;
            let xor = (0..5).fold(0, |x, i| x ^ data >> (8 * i) & 0xFF);
            for _ in 0..3 {
                for i in (0..48).rev() {
                    raw.extend(if (data << 8 | xor) >> i & 1 == 1 { [800, -400] } else { [400, -800] });
                }
                raw.push(400);
                raw.push(-9_000);
            }
            raw.push(-800_000);
        }
        let dir = std::env::temp_dir().join(format!("kat-edit-{}-{:?}", std::process::id(), std::thread::current().id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("made.sub");
        let words: Vec<String> = raw.iter().map(i64::to_string).collect();
        std::fs::write(&path, format!("Filetype: Flipper SubGhz RAW File\nVersion: 1\nFrequency: 433920000\nPreset: FuriHalSubGhzPresetOok650Async\nProtocol: RAW\nRAW_Data: {}\n", words.join(" "))).unwrap();
        let rec = recording::open(&path).unwrap();
        std::fs::remove_dir_all(&dir).unwrap();
        rec
    }

    #[test]
    fn a_press_is_put_together_with_other_bits() {
        let rec = made();
        let all = parts::parts(&rec);
        let of: Vec<usize> = (0..all.len()).collect();
        let pause = parts::usual_pause(&rec, &all, &of);
        let slices = parts::slices(&rec, &all, &of, pause);
        let bursts: Vec<Burst> = slices.iter().map(|s| Burst { pulses: stored(&rec, s.pulses.clone()), press: s.part }).collect();
        let rules = reverse::guess(&bursts, None, None).unwrap();
        let table = reverse::read(&bursts, &rules);
        assert_eq!((all.len(), slices.len()), (6, 18), "the wake-up is no burst of its own");
        let read = Read { rec: &rec, parts: &all, slices: &slices, table: &table, rules: &rules, lengths: Lengths::of(&bursts, &rules) };
        let check = Check { at: 40, bits: 8, from: 0, to: 40, without: None, kind: Kind::Crc { poly: 1, init: 0, xor_out: 0 }, reflect_in: false, reflect_out: false };
        let model = 7;
        let mut bits = table.rows[model].bits.clone();
        assert_eq!(keying(&rec, &all[0]), (433_920_000, TxModulation::Ook));
        // As it is: the press as it was recorded, to the microsecond.
        let same = press(&read, &Change { row: model, bits: &bits, checks: &[check] });
        let long = |p: &[LevelDuration]| p.iter().map(|p| u64::from(p.duration_us)).sum::<u64>();
        let was = recorded(&rec, &all[slices[model].part]);
        assert_eq!((same.len(), long(&same)), (was.len(), long(&was)));
        assert!(same.iter().zip(&was).all(|(a, b)| (a.level, a.duration_us) == (b.level, b.duration_us)));
        // With other bits: in every copy, and with the checksum they need.
        bits[17] = bits[17].map(|b| !b);
        bits[30] = bits[30].map(|b| !b);
        for checks in [&[][..], &[check]] {
            let made = press(&read, &Change { row: model, bits: &bits, checks });
            assert_eq!(long(&made), long(&was), "every bit takes the same time");
            let again = read_again(&made, pause, &rules);
            let frames: Vec<Vec<bool>> = again.rows.iter().filter(|r| r.bits.len() >= 48).map(|r| r.bits.iter().take(48).copied().flatten().collect()).collect();
            assert_eq!(frames.len(), 3);
            for f in &frames {
                assert!(f[..40].iter().zip(&bits).all(|(a, b)| Some(*a) == *b) && check.holds(f) != checks.is_empty());
            }
            // And where they are: one after the other, each 1.2 ms long, from the first pulse behind the wake-up.
            let whole: Vec<Bit> = frames[0].iter().copied().map(Some).collect();
            let at = places(&made, pause, &rules, &whole);
            assert_eq!(at.len(), 48);
            assert!(at.windows(2).all(|w| (w[0].1 - w[1].0).abs() < 0.5) && at.iter().take(47).all(|(a, z)| (z - a - 1_200.0).abs() < 2.0), "{at:?}");
            assert!((at[0].0 - 24_600.0).abs() < 60.0, "{:?}", at[0]);
            let other: Vec<Bit> = whole.iter().map(|b| b.map(|b| !b)).collect();
            assert!(places(&made, pause, &rules, &other).is_empty());
        }
    }

    /// What becomes of a copy: inverted as some remotes send every other one, with a hole in it, with its bits in the wrong
    /// columns behind one that was lost, and another frame altogether.
    #[test]
    fn copies_are_known_for_what_they_are() {
        let code: Vec<Bit> = (0..48).map(|i| Some(0x9C5E_31A7_4D26u64 >> (47 - i) & 1 == 1)).collect();
        let row = |bits: Vec<Bit>| Row { pulses: (0..bits.len()).collect(), bits, ..Row::default() };
        let round = |bits: &[Bit]| -> Vec<Bit> { bits.iter().map(|b| b.map(|b| !b)).collect() };
        let model = row(code.clone());
        let mut bits = code.clone();
        bits[20] = bits[20].map(|b| !b);
        let of = |own: &Row| fate(own, &model, &Change { row: 0, bits: &bits, checks: &[] });
        assert!(matches!(of(&model), Fate::Changed(b) if b == bits));
        assert!(matches!(of(&row(round(&code))), Fate::Turned(b) if b == round(&bits)));
        let mut hole = code.clone();
        hole[5] = None;
        assert!(matches!(of(&row(hole.clone())), Fate::Replaced(false)) && matches!(of(&row(round(&hole))), Fate::Replaced(true)));
        // Two bits lost at the 12th: the decoder knows better.
        let mut late = code.clone();
        late.drain(12..14);
        late.extend([Some(true), Some(false)]);
        assert!(matches!(of(&row(late.clone())), Fate::Other));
        assert!(matches!(of(&Row { told: code.clone(), ..row(late) }), Fate::Replaced(false)));
        let other: Vec<Bit> = (0..48).map(|i| Some(0x5A13_0F77_C8E2u64 >> (47 - i) & 1 == 1)).collect();
        assert!(matches!(of(&row(other)), Fate::Other));
    }

    /// Every copy of a press gets the change, and the signal stays as long as it was: where one burst holds several of the
    /// copies, where the copy that was changed goes on behind its frame, and where one stands behind a long
    /// wake-up. No decoder reads the old code in it any more.
    #[test]
    fn every_copy_gets_the_change() {
        for file in ["vag/more/2018_audi_q3_unlock_x10.sub", "vag/more/a220ul.sub", "kia-hyundai/more/kia_v7_korea_h6_dxl.sub", "fiat/more/2022_fiat_panda_close.sub"] {
            let path = std::path::Path::new("IMPORTS").join(file);
            if !path.exists() {
                assert!(!std::path::Path::new("IMPORTS/vag").exists(), "{file} is not in the library");
                return;
            }
            let rec = recording::open(&path).unwrap();
            let all = parts::parts(&rec);
            let of = parts::kinds(&rec, &all).into_iter().find(|of| all[of[0]].press.is_some()).unwrap();
            let bursts = |s: &[Slice]| -> Vec<Burst> { s.iter().map(|s| Burst { pulses: stored(&rec, s.pulses.clone()), press: s.part }).collect() };
            let slices = parts::slices(&rec, &all, &of, parts::usual_pause(&rec, &all, &of));
            let clock = parts::measure(&rec, &all[of[0]]).clock.map(|c| (c.tick_us, c.skew_us));
            let rules = parts::rules(&rec, &all, &of, &bursts(&slices), clock).unwrap();
            let slices = parts::cut_repeats(&rec, slices, &rules);
            let at = parts::frames_at(&rec, &all, &slices, &mut Default::default());
            let table = reverse::read_by(&bursts(&slices), &rules, &at);
            let read = Read { rec: &rec, parts: &all, slices: &slices, table: &table, rules: &rules, lengths: Lengths::of(&bursts(&slices), &rules) };
            let presses: Vec<usize> = slices.iter().map(|s| s.part).collect();
            for &(part, row) in reverse::columns(&table, &presses, |_| None).presses.iter().take(3) {
                let mut bits = table.rows[row].known();
                bits[40] = bits[40].map(|b| !b);
                let made = press(&read, &Change { row, bits: &bits, checks: &[] });
                let long = |p: &[LevelDuration]| p.iter().map(|p| u64::from(p.duration_us)).sum::<u64>();
                let was = recorded(&rec, &all[part]);
                assert!(long(&made).abs_diff(long(&was)) * 50 < long(&was), "{file}: {} ms of {}", long(&made) / 1000, long(&was) / 1000);
                let code = |f: &recording::Frame| (f.protocol.clone(), f.signal.data, f.signal.extra);
                let old: Vec<_> = all[part].copies.iter().filter_map(|c| c.frame).map(|f| code(&rec.frames[f])).collect();
                let mut air = vec![LevelDuration::new(false, 900_000)];
                air.extend(made);
                air.push(LevelDuration::new(false, 900_000));
                let now = Recording::of_pulses("made", &air, rec.frequency, rec.modulation);
                assert!(!old.is_empty() && !now.frames.iter().any(|f| old.contains(&code(f))), "{file}: press {part}");
            }
        }
    }
}
