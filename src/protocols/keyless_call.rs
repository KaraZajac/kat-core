//! The call a keyless car sends to find its key: "BMW Keyless Call" and "Ford Keyless Call". Read
//! only. KAT's own decoder, worked out from four Flipper recordings, two of a 2019 BMW 7 Series and two
//! of a 2018 Ford Raptor.
//!
//! # What it is, and what it is not
//!
//! When a door handle is touched or the start button is pressed, a car with keyless entry calls its
//! key on 125 kHz, which reaches a metre or two. The key answers by radio, on its own frequency. This
//! is the car's side: no key sends this frame, and neither a HackRF nor an RTL-SDR nor the radio of a
//! Flipper Zero receives 125 kHz.
//!
//! The recordings hold it because some device had picked the call up and passed it on by 2-FSK radio
//! near 869.5 MHz (125 kHz on is the upper tone). That a device sent it and not the cars shows in what
//! is the same with both: the frequency, a carrier that stays on after the call, and a break of 32 ms
//! after one second. Passing a car's call on is what a keyless relay does to reach a key that is out of
//! the car's range. So a frame of this protocol tells which car called, and that its call was relayed.
//!
//! KAT has no encoder for it, and no answer to it. What it says of a signal otherwise (a remote, its
//! button, its next code) does not hold for a call: [is_car_call] tells the programs.
//!
//! # Air format
//!
//! 125 kHz switched on and off, Manchester, a step (half a bit) of 16 periods = 128 µs, 3.9 kbit/s:
//!
//! | Part | Steps | |
//! |------|-------|-|
//! | Run-in | 10, Ford 13 | on and off in turn; where the short gaps are lost, one tone with the mark's, 1.3 to 2 ms |
//! | Mark | 6 | `111000`, which no Manchester bits give. BMW: `111000 101010 111000`. Ford: one `111000` |
//! | Sync | 10 | `1011001100` |
//! | Bits | 2 each | a 1, then the bytes, 10 (BMW) or 7 (Ford): `10` is 1, `01` is 0 |
//! | End | | 3.4 to 3.7 ms off, then steady tones of 3 to 10 ms, likely for the key to measure how near it is |
//!
//! The BMW sends each call twice, 204 ms apart. The Ford sends two versions of its call in turn, each
//! about 90 to 130 ms behind the other.
//!
//! | Bytes | BMW | Ford |
//! |-------|-----|------|
//! | 1–4 | the same in all nine calls: the car's ID, as far as one car can tell | the same in all fourteen sends |
//! | 5 | the same in all nine calls | another one in each version |
//! | 6 to the end | new in every call: the challenge | part of the version, nothing new from press to press |
//!
//! Which level is a 1 is a convention: a car's own memory may hold the ID inverted. No checksum was
//! found in the BMW's three complete calls (no CRC of 4 or 8 bits, no sum, no XOR).
//!
//! # Lost gaps
//!
//! The gaps arrive shorter than they were sent, and the tones longer by as much: by 15 to 60 µs in
//! three of the nine BMW calls, by 60 to 80 µs in the Ford's, and by 95 to 160 µs in the other six BMW
//! calls, where the gaps of one step are gone. After a short tone a gap is shortened the most, so its
//! length misleads, but the rising edges keep their places, and they are enough: a 0 has one in its
//! middle, a 1 behind a 1 has one at its start, and there are no others. So [read] takes the bits from
//! the rising edges:
//!
//! - After a rise at a bit's start there are only ones up to the next 0.
//! - After a 0 come zeros and then ones. Where gaps in between were lost, the place of the change is
//!   not known, and neither are the bits it could lie in.
//! - The last bit shows in its own edge, or in the step on which the last tone ends.
//!
//! A frame without a checksum must not be guessed. A call is reported with its numbers only if every
//! edge its bits want was seen, in one of its sends, and no edge besides ([Reading::whole]). So it is in
//! three calls of the BMW: what one send lost, the other has. Any other is listed as
//! "BMW Keyless Call [incomplete]", without numbers: the recording has the call, but not all of it.
//!
//! So a first send with lost gaps waits for the second, and the two are one frame. A first send that is
//! whole is reported at once, and the second one after it, as the copies of any remote are.
//!
//! **The Ford's form is not proven.** None of its calls came whole, so it was tested on made-up calls
//! only. Its first four bytes fit Manchester in every recording. The last three do not in some (a tone
//! ends one step later, or a gap stands one step off), so they may be coded in another way. All it reads
//! from those recordings is "Ford Keyless Call [incomplete]".
//!
//! # DecodedSignal
//!
//! `serial` = bytes 1–4, `data` = the first 64 bits, `extra` = the BMW's last 16, `data_count_bit` = 80
//! or 56. No `button` or `counter`. An incomplete call has none of them, and no bits. `crc_valid` is
//! false (no checksum), `encoder_capable` is false.

use super::info::prelude::*;
use super::{DecodedSignal, ProtocolDecoder, ProtocolTiming};
use crate::radio::demodulator::LevelDuration;

const BMW: &str = "BMW Keyless Call";
const FORD: &str = "Ford Keyless Call";
/// The names of a call that lost some of its bits (a " [variant]" of the two above, see `info.rs`).
const BMW_INCOMPLETE: &str = "BMW Keyless Call [incomplete]";
const FORD_INCOMPLETE: &str = "Ford Keyless Call [incomplete]";

/// Metadata (see `info.rs`).
pub(super) const INFO: ProtocolInfo = ProtocolInfo {
    name: BMW,
    decoder: BMW,
    aliases: &[],
    name_prefix: None,
    encoding: Coding::Manchester,
    rf: Rf::FM,
    encryption: "The car's ID and a challenge",
    make: "BMW",
    category: Category::Vehicle,
    buttons: None,
    presets: &[&FM476],
};

/// The Ford's form has a decoder entry of its own ([KeylessCallDecoder::ford]).
pub(super) const FORD_INFO: ProtocolInfo =
    ProtocolInfo { name: FORD, decoder: FORD, encryption: "The car's ID, no challenge", make: "Ford", ..INFO };

/// One step, half a bit: 16 periods of 125 kHz (127.9 µs in the recordings).
const STEP: f64 = 128.0;
/// An off time this long ends a call: the pause behind it has 3.4 ms, and inside it no gap has 0.5 ms.
/// (Tones have no limit: with its short gaps lost a call has tones of 4 ms, and its run-in can be longer.)
const PAUSE_US: u32 = 2_000;
/// More pulses than a call has (200 steps).
const MAX_PULSES: usize = 400;
/// How far an edge may be from its step, in steps.
const OFF_STEP: f64 = 0.42;
/// The sync takes the steps 0 to 9 behind the mark; the bits begin here.
const SYNC_STEPS: f64 = 10.0;
/// How long the second send is waited for: it ends 204 ms behind the first.
const SECOND_US: u64 = 300_000;
/// Bits that two sends must both show, and show alike, to be taken for the same call.
const ALIKE: usize = 24;

/// A form of the call: how many marks it opens with, and its bytes.
struct Form {
    name: &'static str,
    incomplete: &'static str,
    marks: usize,
    bytes: usize,
    /// Each call is sent twice with the same bytes.
    twice: bool,
}

impl Form {
    /// The 1 that closes the sync, and the bytes.
    const fn bits(&self) -> usize {
        1 + 8 * self.bytes
    }
}

static FORMS: [Form; 2] = [
    Form { name: BMW, incomplete: BMW_INCOMPLETE, marks: 2, bytes: 10, twice: true },
    Form { name: FORD, incomplete: FORD_INCOMPLETE, marks: 1, bytes: 7, twice: false },
];

/// A rising edge: where it is (µs), how long the gap in front of it was, and the tone in front of that.
#[derive(Clone, Copy)]
struct Rise {
    at: f64,
    gap: f64,
    tone: f64,
}

/// What the pulses of one send tell.
struct Reading {
    form: &'static Form,
    /// None: the gaps that would tell this bit were lost.
    bits: Vec<Option<bool>>,
    /// The steps with a rising edge, from the first bit on, two to a bit.
    seen: Vec<bool>,
    /// The gaps and the end are as long as Manchester bits would make them.
    fits: bool,
}

impl Reading {
    /// The bits, if they are all known and the edges seen are theirs: one in the middle of each 0, one
    /// between two ones, and no other. Only the last may be missing, as the end of the last tone tells
    /// that bit too.
    fn whole(&self) -> Option<Vec<bool>> {
        let bits: Vec<bool> = self.bits.iter().copied().collect::<Option<_>>()?;
        let wanted = |step: usize| if step % 2 == 1 { !bits[step / 2] } else { bits[step / 2 - 1] && bits[step / 2] };
        let last = self.seen.len() - 1;
        let theirs = (1..last).all(|step| self.seen[step] == wanted(step)) && (wanted(last) || !self.seen[last]);
        (self.fits && theirs).then_some(bits)
    }

    /// The call as it is reported: with its numbers, or without any if it is not whole.
    fn signal(&self) -> DecodedSignal {
        let Some(bits) = self.whole() else {
            return DecodedSignal {
                protocol_display_name: Some(self.form.incomplete.to_string()),
                ..DecodedSignal::new(0, 0)
            };
        };
        let number = |bits: &[bool]| bits.iter().fold(0u64, |n, &b| n << 1 | u64::from(b));
        let bits = &bits[1..];
        let (data, rest) = bits.split_at(bits.len().min(64));
        DecodedSignal {
            serial: Some(number(&bits[..32]) as u32),
            extra: (!rest.is_empty()).then(|| number(rest)),
            ..DecodedSignal::new(number(data), bits.len())
        }
    }

    /// Whether `first` shows the same call: no bit that both know differs.
    fn is_sent_as(&self, first: &Reading) -> bool {
        let both = || first.bits.iter().zip(&self.bits).filter_map(|(a, b)| a.zip(*b));
        both().count() >= ALIKE && both().all(|(a, b)| a == b)
    }

    /// Adds what `first`, the first send of this call, knew.
    fn fill_in(&mut self, first: &Reading) {
        for (bit, known) in self.bits.iter_mut().zip(&first.bits) {
            *bit = bit.or(*known);
        }
        for (edge, known) in self.seen.iter_mut().zip(&first.seen) {
            *edge |= known;
        }
    }
}

/// The bits of a send while they are found.
struct Bits {
    bits: Vec<Option<bool>>,
    fits: bool,
}

impl Bits {
    /// The bits `range` are all `value`.
    fn set(&mut self, range: std::ops::Range<usize>, value: bool) {
        for j in range {
            if self.bits.len() <= j {
                self.bits.resize(j + 1, None);
            }
            self.fits &= self.bits[j].is_none_or(|b| b == value);
            self.bits[j] = Some(value);
        }
    }
}

/// The call in `pulses`, whose last is the call's last tone.
fn read(pulses: &[(bool, u32)]) -> Option<Reading> {
    if !pulses.last()?.0 {
        return None;
    }
    let (mut at, mut tone) = (0.0, 0.0);
    let mut rises = Vec::new();
    for &(level, duration) in pulses {
        let us = f64::from(duration);
        at += us;
        if level {
            tone = us;
        } else {
            rises.push(Rise { at, gap: us, tone });
        }
    }
    // From the first mark on: where gaps are lost, a double gap in the bytes of a BMW's call can pass for the
    // mark of a Ford's.
    (0..rises.len()).find_map(|mark| read_behind(&rises, mark, at))
}

/// The call whose last mark ends with the gap `rises[mark]`, and whose last tone ends at `end`.
fn read_behind(rises: &[Rise], mark: usize, end: f64) -> Option<Reading> {
    let (before, behind) = (&rises[..mark], &rises[mark + 1..]);
    let mark = rises[mark];
    if !(1.5 * STEP..=3.5 * STEP).contains(&mark.gap) {
        return None;
    }
    // The sync's two double gaps, which end on its steps 6 and 10, show how long a double gap is here
    // and where the steps lie. (An edge behind the long gap of the mark comes a little late.)
    let steps = |r: &Rise| (r.at - mark.at) / STEP;
    let on = |step: f64| behind.iter().take(6).rposition(|r| (steps(r) - step).abs() <= 0.45);
    let (six, ten) = (on(6.0)?, on(SYNC_STEPS)?);
    // Of the sync's other gaps only the single one on step 2 can show.
    if (0..ten).any(|k| k != six && (steps(&behind[k]) - 2.0).abs() > 0.45) {
        return None;
    }
    let double = (behind[six].gap + behind[ten].gap) / 2.0;
    let stretch = 2.0 * STEP - double;
    // Three steps on, three steps off. (By the gaps alone a double gap in front of single ones would pass
    // for a mark, where others are lost, and the rest of a BMW's call for a Ford's.)
    let is_mark = |r: &Rise| r.gap >= double + 0.5 * STEP && r.tone >= 2.5 * STEP + stretch;
    if !(0.45 * STEP..=2.4 * STEP).contains(&double) || !is_mark(&mark) {
        return None;
    }
    let mut origin = ((behind[six].at - 6.0 * STEP) + (behind[ten].at - SYNC_STEPS * STEP)) / 2.0 + SYNC_STEPS * STEP;

    // Steps count from the first bit: even ones are a bit's first half, odd ones its second.
    let mut found = Bits { bits: vec![Some(true)], fits: true };
    let mut seen = Vec::new();
    let (mut last, mut at_start) = (0usize, true);
    for r in &behind[ten + 1..] {
        let place = (r.at - origin) / STEP;
        let step = place.round();
        if (place - step).abs() > OFF_STEP || r.gap > double + 0.6 * STEP || step < last as f64 + 2.0 {
            return None;
        }
        origin += 0.25 * (place - step) * STEP; // follow the clock
        let step = step as usize;
        seen.push(step);
        let bit = step / 2;
        // the first bit that the edges so far leave open
        let open = last / 2 + usize::from(!at_start);
        if step % 2 == 1 {
            // a 0, by the rise in its middle
            if at_start {
                // behind ones: the last one's second half and this one's first make a double gap
                found.fits &= r.gap >= double - 0.95 * STEP;
                found.set(open..bit, true);
            } else if r.gap > double - 0.5 * STEP {
                // a double gap: a 1 before this 0. What is before that 1 stays open.
                found.fits &= bit > open;
                found.set(bit.max(open + 1) - 1..bit, true);
            }
            // (A single gap: another 0 before this one. If more bits are open, gaps between were lost, and
            // only the length of this one speaks against a 1 among them: they stay open.)
            found.set(bit..bit + 1, false);
        } else {
            // a 1 behind a 1, by the rise between them: a single gap
            found.fits &= r.gap <= double - 0.25 * STEP || r.gap <= 1.25 * STEP;
            if at_start {
                found.set(open..bit, true);
            }
            found.fits &= bit > open || at_start;
            found.set(bit - 1..bit + 1, true);
        }
        (last, at_start) = (step, step % 2 == 0);
    }

    // The last tone ends with the first half of a 1, whose second half is part of the pause, or with the
    // second half of a 0.
    let place = (end - stretch - origin) / STEP;
    let marks = 1 + usize::from(before.iter().any(|r| is_mark(r) && ((mark.at - r.at) / STEP - 12.0).abs() <= 0.45));
    let form = FORMS.iter().find(|f| f.marks == marks && (place + 1.0 - 2.0 * f.bits() as f64).abs() < 1.6)?;
    let count = form.bits();
    if last + 1 > 2 * count {
        return None;
    }
    let ends = |with: f64| (place - (2.0 * count as f64 - 1.0 + with)).abs();
    let open = last / 2 + usize::from(!at_start);
    if open + usize::from(at_start) == count {
        // the last bit has an edge of its own
        found.fits &= ends(if at_start { 0.0 } else { 1.0 }) < 0.75;
    } else if ends(0.0) < 0.3 {
        if at_start {
            found.set(open..count, true);
        } else {
            found.set(count - 1..count, true);
        }
    } else if ends(1.0) < 0.3 {
        found.fits &= !at_start;
        found.set(open..count, false); // no double gap since the last 0: zeros all along
    }
    found.bits.resize(count, None);
    Some(Reading { form, bits: found.bits, seen: (0..2 * count).map(|step| seen.contains(&step)).collect(), fits: found.fits })
}

/// The first send of a call that is sent twice.
struct First {
    send: Reading,
    /// How long ago it ended (µs).
    ago: u64,
    /// It was whole, and is reported. Else it waits for the second.
    reported: bool,
}

/// Reads the calls of one of the two cars. See the module comment.
pub struct KeylessCallDecoder {
    form: &'static Form,
    /// The pulses since the last pause.
    pulses: Vec<(bool, u32)>,
    /// It outlives [Self::reset], which follows every frame: the second send can be a frame of its own.
    first: Option<First>,
}

impl KeylessCallDecoder {
    pub fn bmw() -> Self {
        Self { form: &FORMS[0], pulses: Vec::new(), first: None }
    }

    pub fn ford() -> Self {
        Self { form: &FORMS[1], ..Self::bmw() }
    }

    /// The call of this decoder's car that the pulses so far are.
    fn read(&mut self) -> Option<Reading> {
        read(&std::mem::take(&mut self.pulses)).filter(|send| send.form.name == self.form.name)
    }

    /// A send that ended `ago` µs ago: what is to be reported now.
    fn sent(&mut self, mut send: Reading, ago: u64) -> Option<DecodedSignal> {
        if !send.form.twice {
            return Some(send.signal());
        }
        // So soon after a first send it is the second one of the same call: a car's calls are seconds apart.
        if let Some(First { send: first, .. }) = self.first.take_if(|f| f.ago <= SECOND_US) {
            if first.fits && send.fits && send.is_sent_as(&first) {
                send.fill_in(&first);
            }
            return Some(send.signal());
        }
        let reported = send.whole().is_some();
        let signal = reported.then(|| send.signal());
        self.first = Some(First { send, ago, reported });
        signal
    }

    /// The first send, if it waits for a second that has not come within `wait` µs.
    fn waited(&mut self, wait: u64) -> Option<DecodedSignal> {
        self.first.take_if(|f| f.ago > wait).filter(|f| !f.reported).map(|f| f.send.signal())
    }
}

/// Whether what is listed as `protocol` is sent by a car, and not by its key or any other remote: the call of a
/// car with keyless entry, whole or incomplete.
pub fn is_car_call(protocol: &str) -> bool {
    super::info::lookup(protocol).is_some_and(|i| FORMS.iter().any(|f| f.name == i.name))
}

/// The BMW call's 80 bits as hex digits: `data` and the 16 bits in `extra`.
pub(super) fn frame_hex(data: u64, extra: u64) -> (String, usize) {
    (format!("{data:016X}{extra:04X}"), 80)
}

impl ProtocolDecoder for KeylessCallDecoder {
    fn name(&self) -> &'static str {
        self.form.name
    }

    fn timing(&self) -> ProtocolTiming {
        ProtocolTiming { te_short: STEP as u32, te_long: 2 * STEP as u32, te_delta: 54, min_count_bit: 8 * self.form.bytes }
    }

    /// Where the recordings were made; the car itself calls on 125 kHz.
    fn supported_frequencies(&self) -> &[u32] {
        &[869_500_000]
    }

    fn reset(&mut self) {
        self.pulses.clear();
    }

    fn feed(&mut self, level: bool, duration_us: u32) -> Option<DecodedSignal> {
        let us = u64::from(duration_us);
        if let Some(first) = &mut self.first {
            first.ago += us;
        }
        if !level && duration_us >= PAUSE_US {
            return match self.read() {
                Some(send) => self.sent(send, us).or_else(|| self.waited(SECOND_US)),
                None => self.waited(SECOND_US),
            };
        }
        if self.pulses.len() >= MAX_PULSES {
            self.pulses.drain(..MAX_PULSES / 2);
        }
        match self.pulses.last_mut() {
            Some(last) if last.0 == level => last.1 = last.1.saturating_add(duration_us),
            _ => self.pulses.push((level, duration_us)),
        }
        None
    }

    /// The input ended with a call, or in the pause behind it, or while one waits for its second send.
    fn flush(&mut self) -> Option<DecodedSignal> {
        self.pulses.pop_if(|last| !last.0);
        let last = self.read().and_then(|send| self.sent(send, 1));
        last.or_else(|| self.waited(0))
    }

    fn supports_encoding(&self) -> bool {
        false
    }

    /// The car's call is not KAT's to send.
    fn encode(&self, _decoded: &DecodedSignal, _button: u8) -> Option<Vec<LevelDuration>> {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Numbers for made-up calls and disturbances (xorshift).
    struct Dice(u64);

    impl Dice {
        fn next(&mut self) -> u64 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            self.0
        }

        /// From `low` up to, not including, `high`.
        fn from(&mut self, low: i64, high: i64) -> i64 {
            low + (self.next() % (high - low) as u64) as i64
        }

        fn bytes(&mut self, n: usize) -> Vec<u8> {
            (0..n).map(|_| self.next() as u8).collect()
        }
    }

    fn form(name: &str) -> &'static Form {
        FORMS.iter().find(|f| f.name == name).unwrap()
    }

    /// The steps of a call from its run-in on.
    fn steps(form: &Form, bytes: &[u8]) -> Vec<bool> {
        assert_eq!(bytes.len(), form.bytes);
        let text = if form.marks == 2 { "10101010101110001010101110001011001100" } else { "10101010101110001011001100" };
        let bits = std::iter::once(true).chain(bytes.iter().flat_map(|b| (0..8).rev().map(move |i| b >> i & 1 == 1)));
        text.chars().map(|c| c == '1').chain(bits.flat_map(|b| [b, !b])).collect()
    }

    /// Steps as a receiver shows them: each tone goes on for `late(steps of the tone)` µs, a gap of which
    /// less than 50 µs is left is not seen, and behind the last tone come the pause and another tone.
    fn heard(steps: &[bool], mut late: impl FnMut(usize) -> i64) -> Vec<LevelDuration> {
        let mut levels: Vec<(bool, usize)> = Vec::new();
        for &s in steps {
            match levels.last_mut() {
                Some(last) if last.0 == s => last.1 += 1,
                _ => levels.push((s, 1)),
            }
        }
        if !levels.last().unwrap().0 {
            levels.pop(); // it is part of the pause
        }
        let mut out: Vec<(bool, i64)> = vec![(false, 20_000)];
        let mut owed = 0; // what the tone took of the gap behind it
        for &(level, n) in &levels {
            let length = 128 * n as i64;
            if level {
                owed = late(n);
                match out.last_mut() {
                    Some(last) if last.0 => last.1 += length + owed,
                    _ => out.push((true, length + owed)),
                }
            } else if length - owed < 50 {
                out.last_mut().unwrap().1 += length - owed;
            } else {
                out.push((false, length - owed));
            }
        }
        out.extend([(false, 3_500 - owed), (true, 3_000)]);
        out.into_iter().map(|(level, us)| LevelDuration::new(level, us as u32)).collect()
    }

    /// What the decoder of `name`'s car reads. The other car's reads nothing of it.
    fn decode(name: &str, pulses: &[LevelDuration]) -> Vec<DecodedSignal> {
        let (own, other) = match name {
            BMW => (KeylessCallDecoder::bmw(), KeylessCallDecoder::ford()),
            _ => (KeylessCallDecoder::ford(), KeylessCallDecoder::bmw()),
        };
        assert!(all(other, pulses).is_empty(), "the other car's");
        all(own, pulses)
    }

    fn all(mut d: KeylessCallDecoder, pulses: &[LevelDuration]) -> Vec<DecodedSignal> {
        let mut out = Vec::new();
        for p in pulses {
            if let Some(s) = d.feed(p.level, p.duration_us) {
                d.reset(); // as the registry does behind a frame
                out.push(s);
            }
        }
        out.extend(d.flush());
        out
    }

    /// The bytes a decode stands for; None: incomplete.
    fn bytes_of(d: &DecodedSignal) -> Option<Vec<u8>> {
        assert!(!d.crc_valid && !d.encoder_capable && d.button.is_none() && d.counter.is_none(), "{d:?}");
        let Some(serial) = d.serial else {
            assert_eq!((d.data, d.data_count_bit, d.extra), (0, 0, None), "an incomplete call shows no number");
            assert!(d.protocol_display_name.as_deref().is_some_and(|n| n.ends_with("[incomplete]")), "{d:?}");
            return None;
        };
        let n = d.data_count_bit / 8;
        let mut bytes = d.data.to_be_bytes()[8 - n.min(8)..].to_vec();
        if let Some(extra) = d.extra {
            bytes.extend((extra as u16).to_be_bytes());
        }
        assert_eq!(bytes.len(), n);
        assert_eq!(serial.to_be_bytes(), bytes[..4]);
        Some(bytes)
    }

    #[test]
    fn reads_a_call_of_each_car() {
        let bmw = [0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE, 0xF0, 0x0F, 0xED]; // made up, as all in these tests
        for late in [0, 20, 60] {
            let got = decode(BMW, &heard(&steps(form(BMW), &bmw), |_| late));
            assert_eq!(got.len(), 1, "{got:?}");
            let d = &got[0];
            assert_eq!((d.serial, d.data, d.extra, d.data_count_bit), (Some(0x1234_5678), 0x1234_5678_9ABC_DEF0, Some(0x0FED), 80));
            assert_eq!(d.protocol_display_name, None);
            assert_eq!(frame_hex(d.data, d.extra.unwrap()), ("123456789ABCDEF00FED".to_string(), 80));

            let got = decode(FORD, &heard(&steps(form(FORD), &bmw[..7]), |_| late));
            assert_eq!(got.len(), 1, "{got:?}");
            let d = &got[0];
            assert_eq!((d.serial, d.data, d.extra, d.data_count_bit), (Some(0x1234_5678), 0x0012_3456_789A_BCDE, None, 56));
            assert_eq!(d.protocol_display_name, None);
        }
    }

    /// Both last bits, and bytes of all ones and all zeros, which have no double gap or tone.
    #[test]
    fn reads_every_ending() {
        for f in &FORMS {
            for fill in [0x00, 0xFF, 0x55, 0xAA] {
                for end in 0..=255u8 {
                    let mut bytes = vec![fill; f.bytes];
                    bytes[f.bytes - 1] = end;
                    let got = decode(f.name, &heard(&steps(f, &bytes), |_| 40));
                    assert_eq!(got.iter().map(bytes_of).collect::<Vec<_>>(), [Some(bytes)], "{}", f.name);
                }
            }
        }
    }

    /// However long the tones ring on, no call is ever read wrong: it is read, it is incomplete, or it
    /// is not there. With the stretch of the good recordings it is always read.
    #[test]
    fn lost_gaps_are_not_guessed() {
        let mut dice = Dice(0x9E37_79B9_7F4A_7C15);
        let mut tally = std::collections::BTreeMap::new();
        for round in 0..30_000 {
            let f = &FORMS[round % 2];
            let bytes = dice.bytes(f.bytes);
            let base = dice.from(0, 170);
            let after_short = dice.from(0, 50); // a short tone rings on longer
            let pulses = heard(&steps(f, &bytes), |n| {
                (base + if n == 1 { after_short } else { 0 } + dice.from(-13, 14)).clamp(0, 185)
            });
            let got = decode(f.name, &pulses);
            assert!(got.len() <= 1);
            let result = got.first().map(bytes_of);
            if let Some(Some(read)) = &result {
                assert_eq!(read, &bytes, "{} read wrong at {base} + {after_short} µs", f.name);
            }
            let lost = base + after_short + 13 > 128 - 50;
            let kind = match result {
                Some(Some(_)) => "read",
                Some(None) => "incomplete",
                None => "nothing",
            };
            *tally.entry((lost, kind)).or_insert(0) += 1;
        }
        eprintln!("{tally:?}");
        let n = |lost, kind| tally.get(&(lost, kind)).copied().unwrap_or(0);
        assert_eq!(n(false, "incomplete") + n(false, "nothing"), 0, "every gap was there: {tally:?}");
        assert!(n(false, "read") > 1_000, "{tally:?}");
        assert!(n(true, "incomplete") > 20 * n(true, "nothing"), "a call is seen for what it is: {tally:?}");
    }

    /// However many gaps are lost, a call is seen for a call, and for that of its own car ([decode] asks the
    /// other car's decoder too).
    #[test]
    fn a_call_is_its_own_cars() {
        let mut dice = Dice(0x3C79_AC49_2BA7_B653);
        for round in 0..30_000 {
            let f = &FORMS[round % 2];
            let bytes = dice.bytes(f.bytes);
            let lost = [4, 10, 25][round % 3];
            let pulses = heard(&steps(f, &bytes), |_| if dice.from(0, 100) < lost { 100 } else { 40 });
            let got = decode(f.name, &pulses);
            assert_eq!(got.len(), 1, "{} {bytes:02X?}", f.name);
            assert!(bytes_of(&got[0]).is_none_or(|b| b == bytes));
        }
    }

    /// Two sends, 150 ms from the end of the first to the start of the second.
    fn both(first: Vec<LevelDuration>, mut second: Vec<LevelDuration>) -> Vec<LevelDuration> {
        second[0].duration_us = 150_000;
        first.into_iter().chain(second).collect()
    }

    /// Single gaps lost here and there, as the sends of one call lose them: what one send lost the other
    /// has, and the two are one frame. Never a wrong bit.
    #[test]
    fn the_second_send_fills_in_the_first() {
        let mut dice = Dice(0xD1B5_4A32_D192_ED03);
        let (mut alone, mut together) = (0, 0);
        for _ in 0..4_000 {
            let bytes = dice.bytes(10);
            let call = steps(form(BMW), &bytes);
            let mut send = || heard(&call, |_| if dice.from(0, 100) < 4 { 100 } else { 40 });
            let (first, second) = (send(), send());
            let first_is_whole = decode(BMW, &first).iter().any(|d| bytes_of(d).is_some());
            let got: Vec<Option<Vec<u8>>> = decode(BMW, &both(first, second)).iter().map(bytes_of).collect();
            assert!(got.iter().flatten().all(|b| *b == bytes));
            assert_eq!(got.len(), if first_is_whole { 2 } else { 1 }, "a first send with lost gaps is no frame of its own");
            alone += usize::from(first_is_whole);
            together += usize::from(got.iter().flatten().count() > 0);
        }
        assert!(together > alone + 400, "of 4000 calls {alone} are whole in the first send and {together} in both");
    }

    /// Two different calls stay apart, however close they follow each other.
    #[test]
    fn another_call_fills_in_nothing() {
        let mut dice = Dice(0xA076_1D64_78BD_642F);
        for _ in 0..4_000 {
            let (one, mut two) = (dice.bytes(10), dice.bytes(10));
            two[..5].copy_from_slice(&one[..5]); // the same car
            let mut send = |bytes: &[u8]| heard(&steps(form(BMW), bytes), |_| if dice.from(0, 100) < 10 { 100 } else { 40 });
            let (first, second) = (send(&one), send(&two));
            for read in decode(BMW, &both(first, second)).iter().filter_map(bytes_of) {
                assert!(read == one || read == two);
            }
        }
    }

    /// A first send with lost gaps whose second does not come is listed once the time for it is over, or
    /// when the input ends.
    #[test]
    fn a_call_sent_once_is_listed_too() {
        let bytes = [0x5A, 0xC3, 0x19, 0xE0, 0x4B, 0x86, 0x2D, 0xF1, 0x70, 0x9E];
        let mut pulses = heard(&steps(form(BMW), &bytes), |_| 110);
        assert_eq!(decode(BMW, &pulses).len(), 1, "at the end of the input");
        for _ in 0..60 {
            pulses.extend([(false, 9_000), (true, 60)].map(|(level, us)| LevelDuration::new(level, us)));
        }
        let mut d = KeylessCallDecoder::bmw();
        let mut us = 0;
        let end = pulses.iter().position(|p| p.duration_us > 3_300 && p.duration_us < 4_000).unwrap();
        for (k, p) in pulses.iter().enumerate() {
            us += if k >= end { p.duration_us } else { 0 };
            if let Some(got) = d.feed(p.level, p.duration_us) {
                assert!((300_000..320_000).contains(&us), "{us} µs behind it");
                assert_eq!(bytes_of(&got), None);
                assert!(d.flush().is_none(), "and only once");
                return;
            }
        }
        panic!("not listed");
    }

    /// The pulses a call is listed with give the same call again: a `.fob` of it opens as it was saved.
    /// (A second send behind a whole first one is its copy, and may have its numbers from it.)
    #[test]
    fn its_own_pulses_read_the_same() {
        let mut dice = Dice(0x5891_92A9_7E5D_1F2B);
        let mut reg = super::super::ProtocolRegistry::new();
        let mut whole = 0;
        for _ in 0..150 {
            let bytes = dice.bytes(10);
            let mut send = || heard(&steps(form(BMW), &bytes), |_| if dice.from(0, 100) < 4 { 100 } else { 40 });
            let pulses = both(send(), send());
            let fm = Some(crate::capture::RfModulation::FM);
            let listed = reg.process_signal_stream_rf(&pulses, 869_485_000, fm);
            let (name, d, own) = &listed[0];
            let (again, same) = reg.process_signal_rf(own, 869_485_000, fm).expect("its pulses read");
            assert_eq!((&again, same.data, same.extra), (name, d.data, d.extra));
            whole += usize::from(d.serial.is_some());
        }
        assert!(whole > 75, "{whole}");
    }

    /// A half bit turned in any place of a clean call: an edge is then missing, or stands where no bits
    /// would put it, or the gap before it is too short for its place. The call is listed without its
    /// numbers, or not at all.
    #[test]
    fn steps_that_are_no_bits_are_not_read() {
        let mut dice = Dice(0xE703_7ED1_A0B4_28DB);
        let mut incomplete = 0;
        for round in 0..12_000 {
            let f = &FORMS[round % 2];
            let bytes = dice.bytes(f.bytes);
            let mut call = steps(f, &bytes);
            let first = call.len() - 16 * f.bytes;
            let at = dice.from(first as i64, call.len() as i64 - 2) as usize;
            call[at] = !call[at];
            for d in decode(f.name, &heard(&call, |_| 30)) {
                assert_eq!(bytes_of(&d), None, "half bit {} of {} turned in {bytes:02X?}", at - first, call.len() - first);
                incomplete += 1;
            }
        }
        assert!(incomplete > 6_000, "{incomplete} of 12000 are seen for a call");
    }

    /// Noise as a Flipper's FM preset gives it, dense and sparse, and Manchester of the same speed
    /// without the marks: nothing.
    #[test]
    fn noise_is_no_call() {
        let mut dice = Dice(0x8EBC_6AF0_9C88_C6E3);
        let mut decoders = [KeylessCallDecoder::bmw(), KeylessCallDecoder::ford()];
        for k in 0..2_000_000u32 {
            let level = k % 2 == 0;
            let us = match (k / 50_000 % 4, level) {
                (0, _) => dice.from(50, 500),
                (1, true) => dice.from(50, 110),
                (1, false) => dice.from(50, 8_000),
                (2, _) => 128 * dice.from(1, 3) + dice.from(-20, 21),
                _ => 128 * dice.from(1, 4) + dice.from(-20, 21),
            };
            let us = if k % 300 == 299 { 3_500 } else { us };
            for d in &mut decoders {
                assert!(d.feed(level, us as u32).is_none(), "pulse {k}");
            }
        }
    }

    /// Through the registry, as a recording of either car comes in, and with the tones the other way round.
    #[test]
    fn the_registry_lists_it_under_its_car() {
        use crate::capture::RfModulation::FM;
        let mut reg = super::super::ProtocolRegistry::new();
        for (f, late, listed) in [(BMW, 40, BMW), (FORD, 40, FORD), (BMW, 110, BMW_INCOMPLETE), (FORD, 110, FORD_INCOMPLETE)] {
            let bytes = [0x5A, 0xC3, 0x19, 0xE0, 0x4B, 0x86, 0x2D, 0xF1, 0x70, 0x9E];
            let pulses = heard(&steps(form(f), &bytes[..form(f).bytes]), |_| late);
            for turned in [false, true] {
                let pulses: Vec<LevelDuration> = pulses.iter().map(|p| LevelDuration::new(p.level != turned, p.duration_us)).collect();
                let got = reg.process_signal_stream_rf(&pulses, 869_485_000, Some(FM));
                assert_eq!(got.iter().map(|g| g.0.as_str()).collect::<Vec<_>>(), [listed], "turned: {turned}");
                let info = super::super::protocol_info(listed).unwrap();
                assert_eq!((info.name, info.make), (f, if f == BMW { "BMW" } else { "Ford" }));
                assert_eq!(reg.get(listed).unwrap().name(), f);
                assert_eq!(reg.get(listed).unwrap().timing().min_count_bit, 8 * form(f).bytes);
                assert!(is_car_call(listed));
            }
        }
    }

    #[test]
    fn only_these_are_sent_by_a_car() {
        let calls: Vec<&str> = super::super::info::ALL.iter().map(|i| i.name).filter(|n| is_car_call(n)).collect();
        assert_eq!(calls, [BMW, FORD]);
        assert!(!is_car_call("No such protocol"));
    }

    /// The recordings themselves, which hold two real cars' IDs and are not public: run it with
    /// `KAT_CALLS=<their folder>`. Nothing of them is printed.
    #[test]
    #[ignore = "reads recordings that are not public"]
    fn the_recordings() {
        use std::collections::{BTreeMap, BTreeSet};
        let Some(dir) = std::env::var_os("KAT_CALLS").map(std::path::PathBuf::from) else {
            eprintln!("Skip: KAT_CALLS does not name their folder");
            return;
        };
        let mut cars = BTreeSet::new();
        let mut calls = BTreeSet::new();
        let mut listed: BTreeMap<(&str, &str), usize> = BTreeMap::new();
        for file in ["bmw_7_2019_123", "bmw_7_2019_1234", "ford_raptor_2018_333", "ford_raptor_2018_369"] {
            let text = std::fs::read_to_string(dir.join(format!("{file}.sub"))).unwrap();
            let pulses: Vec<LevelDuration> = text
                .lines()
                .filter_map(|l| l.strip_prefix("RAW_Data:"))
                .flat_map(|l| l.split_whitespace().map(|v| v.parse::<i64>().unwrap()).collect::<Vec<_>>())
                .map(|v| LevelDuration::new(v > 0, v.unsigned_abs() as u32))
                .collect();
            for d in decode(if file.starts_with("bmw") { BMW } else { FORD }, &pulses) {
                let whole = bytes_of(&d).is_some();
                if whole {
                    cars.insert(d.serial);
                    calls.insert((d.data, d.extra));
                }
                *listed.entry((file, if whole { "read" } else { "incomplete" })).or_default() += 1;
            }
        }
        eprintln!("{listed:?}");
        assert_eq!((cars.len(), calls.len()), (1, 3), "one BMW, and three of its nine calls are whole");
        let bmw: usize = listed.iter().filter(|(k, _)| k.0.starts_with("bmw")).map(|(_, n)| n).sum();
        let ford: usize = listed.iter().filter(|(k, _)| k.0.starts_with("ford")).map(|(_, n)| n).sum();
        assert_eq!((bmw, ford), (9, 13), "the nine calls, and 13 of the Ford's 14 sends (one has no end)");
    }
}
