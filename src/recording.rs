//! A recording opened for looking at: its pulses on one time line, the frames KAT's decoders read in
//! them, and the button presses those frames belong to.
//!
//! A Flipper `.sub` is that time line already, and so is KAT's `.fob`. An IQ recording is put on it by the
//! receive pipeline: each burst's pulses where the burst was, silence between them. Nothing here opens a
//! radio.

use std::collections::BTreeSet;
use std::io::Read;
use std::ops::Range;
use std::path::{Path, PathBuf};
use std::sync::{Once, OnceLock};

use crate::capture::{Capture, RfModulation, StoredLevelDuration};
use crate::export::flipper::{parse_sub_content, SubContent};
use crate::export::fob::{self, FobMetadata};
use crate::lines::{self, Line};
use crate::parts;
use crate::protocols::{self, DecodedSignal, ProtocolRegistry, ProtocolTiming};
use crate::radio::dsp::IqFormat;
use crate::radio::preset::RfPreset;
use crate::radio::iq_file::{parse_name_hints, sidecar_hints, IqFileSpec, MAX_FILE_RATE, MIN_FILE_RATE};
use crate::radio::pipeline::{Burst as RxBurst, RxPipeline};
use crate::radio::LevelDuration;
use chrono::{DateTime, Utc};
use num_complex::Complex;
use serde::{Deserialize, Serialize};

/// A pause this long (µs) ends a burst.
const BURST_GAP_US: u32 = 8_000;
/// Frames of one button press follow each other within this time (µs).
const PRESS_GAP_US: u64 = 700_000;
/// A copy that came in damaged is this near to the ones beside it (µs).
const COPY_GAP_US: u64 = 100_000;
/// The longest pause inside a frame, between its preamble or sync and its data (µs).
const INNER_GAP_US: u32 = 5_000;
/// A pause longer than this (µs) at either end of a received burst is the silence around it.
const AROUND_US: u32 = 2_000;
/// The step (µs) an IQ recording's level is followed in, how far over its quiet a signal stands (as a
/// power ratio), and the shortest one listed (µs).
const LEVEL_STEP_US: f64 = 500.0;
const LOUD: f32 = 10.0;
const SHORTEST_US: u64 = 4_000;
/// The largest IQ file opened (bytes): 10 minutes at 2 MS/s.
const MAX_IQ_BYTES: u64 = 2_500_000_000;

/// What kind of file the recording came from.
#[derive(Debug, Clone, PartialEq)]
pub enum Kind {
    /// Pulses recorded by a Flipper (`.sub` RAW).
    Pulses,
    /// One saved frame without its pulses (a `.sub` key file, or a `.fob` that was saved without them).
    Key,
    /// Raw radio samples.
    Iq(IqInfo),
}

/// An IQ file's format and place in the band.
#[derive(Debug, Clone, PartialEq)]
pub struct IqInfo {
    pub format: IqFormat,
    pub centre_hz: u32,
    pub sample_rate: u32,
    pub samples: u64,
    /// Whether the file (in its name or the text file beside it) or the user says the centre and the
    /// rate; otherwise they are assumed.
    pub centre_stated: bool,
    pub rate_stated: bool,
}

/// What an IQ file was recorded with, said by the user where the file does not or is wrong.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct IqSettings {
    pub centre_hz: u32,
    pub sample_rate: u32,
}

impl IqSettings {
    /// The sample rates an IQ file can have.
    pub const RATES: std::ops::RangeInclusive<u32> = MIN_FILE_RATE..=MAX_FILE_RATE;
}

/// One frame a decoder read.
#[derive(Debug, Clone)]
pub struct Frame {
    /// The protocol's name as KAT shows it.
    pub protocol: String,
    pub signal: DecodedSignal,
    /// The button's name, where one is known.
    pub button: Option<&'static str>,
    /// Whether the frame's check holds; None: the protocol has none, or this frame came without it.
    pub check: Option<bool>,
    /// Its pulses in [`Recording::pulses`] (empty for a key file).
    pub pulses: Range<usize>,
    pub start_us: u64,
    pub end_us: u64,
}

impl Frame {
    /// The remote's number in hex, if the protocol sends one.
    pub fn remote(&self) -> Option<String> {
        self.signal.serial.map(|s| format!("{s:X}"))
    }

    pub fn counter(&self) -> Option<String> {
        self.signal.counter.map(|c| format!("{c:04X}"))
    }

    /// The button's name, or its code when nobody names it.
    pub fn button_label(&self) -> String {
        match (self.button, self.signal.button) {
            (Some(name), _) => name.to_string(),
            (None, Some(code)) => format!("Button 0x{code:X}"),
            (None, None) => self.protocol.clone(),
        }
    }

    /// Whether this is what the remote sends when its button is let go.
    pub fn is_release(&self) -> bool {
        self.button == Some(protocols::RELEASE)
    }

    /// Whether both are the same code of the same remote.
    fn same_code(&self, next: &Frame) -> bool {
        let rolling = match (self.signal.counter, next.signal.counter) {
            (Some(a), Some(b)) => a == b,
            _ => self.signal.data == next.signal.data && self.signal.extra == next.signal.extra,
        };
        self.protocol == next.protocol
            && self.signal.serial == next.signal.serial
            && self.signal.button == next.signal.button
            && rolling
    }
}

/// One press of a button: the copies of its frame that were read.
#[derive(Debug, Clone, PartialEq)]
pub struct Press {
    /// Their places in [`Recording::frames`], in the order they were sent; never empty.
    pub frames: Vec<usize>,
    pub start_us: u64,
    pub end_us: u64,
}

/// A stretch of signal between two pauses.
#[derive(Debug, Clone, PartialEq)]
pub struct Burst {
    pub start_us: u64,
    pub end_us: u64,
    /// The frame a decoder read in it, or the one it repeats (some decoders report a frame only once
    /// its repeat confirms it). None: nothing read it.
    pub frame: Option<usize>,
    /// Level over the noise in dB, where the carrier was and the FSK deviation in Hz (IQ only).
    pub snr_db: Option<f32>,
    pub carrier_hz: Option<u32>,
    pub deviation_hz: Option<f32>,
    /// The path of the receiver its pulses were taken from (IQ only).
    pub path: Option<RfModulation>,
}

/// The pulses of a burst on one path, and where the signal in them begins on the time line, after the silence
/// they start with (µs; None: it is not known).
#[derive(Clone, Copy)]
struct OnePath<'a> {
    pulses: &'a [LevelDuration],
    signal_us: Option<u64>,
}

/// One burst as a receiver heard it: its pulses on the AM and the FM path, and what was measured.
struct Heard<'a> {
    start_us: u64,
    /// How long the signal is; None: as long as its pulses.
    duration_us: Option<u64>,
    /// What the receiver was tuned to.
    frequency: u32,
    am: Option<OnePath<'a>>,
    fm: Option<OnePath<'a>>,
    snr_db: Option<f32>,
    offset_hz: Option<f32>,
    deviation_hz: Option<f32>,
}

/// The remotes of a recording: protocol, number, and which presses are theirs.
pub type Remote = (String, Option<String>, Vec<usize>);

/// An opened recording.
#[derive(Debug, Clone)]
pub struct Recording {
    pub path: PathBuf,
    /// The file's name without its folder.
    pub name: String,
    pub kind: Kind,
    pub frequency: u32,
    /// The Flipper preset it was recorded with ("AM650", "FM476", …), and all there is of it.
    pub preset: Option<String>,
    pub rf_preset: Option<RfPreset>,
    pub modulation: Option<RfModulation>,
    pub pulses: Vec<LevelDuration>,
    /// Where each pulse starts (µs), and, as the last entry, where the recording ends.
    pub starts: Vec<u64>,
    pub frames: Vec<Frame>,
    pub presses: Vec<Press>,
    pub bursts: Vec<Burst>,
    /// What there is to say about the file: what was wrong with it, when it could still be read.
    pub note: Option<String>,
    /// What a `.fob` says of the car, and when it was recorded.
    pub about: Option<FobMetadata>,
    pub recorded: Option<DateTime<Utc>>,
}

fn load_keys() {
    static KEYS: Once = Once::new();
    KEYS.call_once(protocols::keys::load_keystore_from_embedded);
}

/// The decoders, asked for their timing only; one set serves every recording.
pub(crate) fn registry() -> &'static ProtocolRegistry {
    static REGISTRY: OnceLock<ProtocolRegistry> = OnceLock::new();
    REGISTRY.get_or_init(|| {
        load_keys();
        ProtocolRegistry::new()
    })
}

/// The files [`open`] reads, by what their names end in.
pub const EXTENSIONS: [&str; 10] = ["sub", "fob", "cs8", "cu8", "cf32", "C8", "C16", "c8", "c16", "cs16"];

/// Whether [`open`] reads files with this name.
pub fn can_open(path: &Path) -> bool {
    ["sub", "fob"].iter().any(|e| crate::export::has_extension(path, e)) || IqFormat::from_path(path).is_some()
}

/// Whether the file is one to open, without reading it.
pub fn check(path: &Path) -> Result<(), String> {
    if !can_open(path) {
        return Err("Only Flipper .sub files, KAT's .fob files and IQ recordings (.cs8, .cu8, .cf32, .C8, .C16) can be opened".to_string());
    }
    let bytes = std::fs::metadata(path).map_err(unreadable)?.len();
    if bytes > MAX_IQ_BYTES {
        return Err(format!("It is {:.1} GB; recordings up to 2.5 GB can be opened", bytes as f64 / 1e9));
    }
    Ok(())
}

/// Open a recording. The error is a sentence for the person who opened it.
pub fn open(path: &Path) -> Result<Recording, String> {
    open_as(path, None)
}

/// [`open`], an IQ file with these settings whatever the file says.
pub fn open_as(path: &Path, set: Option<IqSettings>) -> Result<Recording, String> {
    check(path)?;
    load_keys();
    let name = path.file_name().map_or_else(|| path.display().to_string(), |n| n.to_string_lossy().into_owned());
    let recording = if IqFormat::from_path(path).is_some() {
        open_iq(path, name, set)
    } else if crate::export::has_extension(path, "fob") {
        open_fob(path, name)
    } else {
        open_sub(path, name)
    }?;
    if recording.kind != Kind::Key && recording.length_us() == 0 {
        return Err("It is empty".to_string());
    }
    Ok(recording.finish())
}

fn open_sub(path: &Path, name: String) -> Result<Recording, String> {
    let bytes = std::fs::read(path).map_err(unreadable)?;
    let text = String::from_utf8_lossy(&bytes);
    let mut reg = ProtocolRegistry::new();
    match parse_sub_content(&text).map_err(|e| format!("{e:#}"))? {
        SubContent::Raw(sub) => {
            let mut r = Recording::empty(path, name, Kind::Pulses, sub.frequency);
            r.modulation = sub.preset.as_ref().and_then(|p| p.rf());
            r.preset = sub.preset.as_ref().map(|p| p.label());
            r.rf_preset = sub.preset.clone();
            r.note = sub.damage.as_ref().map(|d| d.to_string().replacen("damaged", "Damaged", 1));
            for p in &sub.pairs {
                r.push(LevelDuration::new(p.level, p.duration_us));
            }
            for (protocol, signal, at) in reg.process_signal_stream_rf_located(&r.pulses, sub.frequency, r.modulation) {
                r.add_frame(protocol, signal, at);
            }
            r.bursts = r.find_bursts();
            Ok(r)
        }
        SubContent::Key(key) => {
            let Some((protocol, signal)) = reg.decode_key(&key) else { return Err(reg.key_refusal(&key)) };
            let mut r = Recording::empty(path, name, Kind::Key, key.frequency);
            r.add_frame(protocol, signal, 0..0);
            Ok(r)
        }
    }
}

/// KAT's own file: one press with what was read in it. The pulses are read again, so that a file of an older KAT says what
/// the decoders know today.
fn open_fob(path: &Path, name: String) -> Result<Recording, String> {
    let bytes = std::fs::read(path).map_err(unreadable)?;
    let text = String::from_utf8_lossy(&bytes);
    let c = fob::parse_fob(&text, 0).map_err(|e| format!("It is not a .fob file: {e:#}"))?;
    let kind = if c.raw_pairs.is_empty() { Kind::Key } else { Kind::Pulses };
    let mut r = Recording::empty(path, name, kind, c.frequency);
    r.modulation = c.received_rf.or(c.rf_preset.as_ref().and_then(|p| p.rf()));
    r.preset = c.rf_preset.as_ref().map(|p| p.label());
    r.rf_preset = c.rf_preset.clone();
    r.about = fob::metadata_of(&text);
    r.recorded = Some(c.timestamp);
    for p in &c.raw_pairs {
        r.push(LevelDuration::new(p.level, p.duration_us));
    }
    if r.pulses.is_empty() {
        let Some(protocol) = c.protocol.clone() else { return Err("There is no signal in it".to_string()) };
        r.add_frame(protocol, c.decoded_signal(), 0..0);
        return Ok(r);
    }
    let mut reg = ProtocolRegistry::new();
    // What KAT received itself was split into an AM and an FM path, and any protocol can be on either; a Flipper's preset
    // says which it was.
    let found = match c.received_rf {
        Some(path) => reg.process_signal_stream_path_located(&r.pulses, c.frequency, Some(path)),
        None => reg.process_signal_stream_rf_located(&r.pulses, c.frequency, r.modulation),
    };
    for (protocol, signal, at) in found {
        r.add_frame(protocol, signal, at);
    }
    r.bursts = r.find_bursts();
    if let (true, Some(protocol)) = (r.frames.is_empty(), &c.protocol) {
        let number = c.serial.map_or(String::new(), |s| format!(" {s:X}"));
        r.note = Some(format!("The file says this is {protocol}{number}, but no decoder reads that in its pulses"));
    }
    // KAT keeps the last frame it has sent for a remote with its first recording.
    let first = r.frames.iter().find(|f| f.signal.serial.is_some() && f.signal.serial == c.serial && f.signal.data_count_bit == c.data_count_bit);
    if let (Some(f), Some(counter)) = (first, c.counter) {
        if r.frames.iter().all(|f| f.signal.data != c.data) && f.signal.counter.is_some_and(|own| own != counter) {
            r.note = Some(format!("KAT has sent later codes of this remote: its counter is at {counter:04X}"));
        }
    }
    Ok(r)
}

fn open_iq(path: &Path, name: String, set: Option<IqSettings>) -> Result<Recording, String> {
    let spec = IqFileSpec::resolve(path.to_path_buf(), set.map(|s| s.centre_hz), set.map(|s| s.sample_rate), 433_920_000)?;
    let (named, beside) = (parse_name_hints(&name), sidecar_hints(path));
    let mut file = std::fs::File::open(path).map_err(unreadable)?;
    let bytes = file.metadata().map(|m| m.len()).unwrap_or(0);
    let samples = bytes / spec.format.bytes_per_sample() as u64;
    let info = IqInfo {
        format: spec.format,
        centre_hz: spec.centre_hz,
        sample_rate: spec.sample_rate,
        samples,
        centre_stated: set.is_some() || named.centre.or(beside.centre).is_some(),
        rate_stated: set.is_some() || named.rate.or(beside.rate).is_some(),
    };
    let mut r = Recording::empty(path, name, Kind::Iq(info), spec.target_hz);
    let mut reg = ProtocolRegistry::new();
    let offset = f64::from(spec.target_hz) - f64::from(spec.centre_hz);
    let mut pipeline = RxPipeline::new(spec.sample_rate, offset, spec.target_hz).keep_iq(false);
    let rate = f64::from(spec.sample_rate);
    let mut buf = vec![0u8; 1 << 20];
    let mut level = Level::new((rate * LEVEL_STEP_US / 1e6).max(1.0) as usize);
    let mut iq = Vec::new();
    loop {
        let n = read_full(&mut file, &mut buf).map_err(unreadable)?;
        iq.clear();
        spec.format.convert(&buf[..n], &mut iq);
        level.add(&iq);
        for burst in pipeline.process(&buf[..n], spec.format) {
            r.add_burst(&mut reg, &Heard::from_rx(&burst, rate));
        }
        if n < buf.len() {
            break;
        }
    }
    for burst in pipeline.flush() {
        r.add_burst(&mut reg, &Heard::from_rx(&burst, rate));
    }
    r.silence_until((samples as f64 / rate * 1e6) as u64);
    // The receiver leaves out what is not like a remote, or stands in the shadow of a stronger signal.
    for (start_us, end_us) in level.loud(rate) {
        if !r.bursts.iter().any(|b| b.start_us < end_us && b.end_us > start_us) {
            r.bursts.push(Burst { start_us, end_us, frame: None, snr_db: None, carrier_hz: None, deviation_hz: None, path: None });
        }
    }
    r.bursts.sort_by_key(|b| b.start_us);
    Ok(r)
}

/// The power of an IQ recording in steps of time.
struct Level {
    step: usize,
    sum: f32,
    n: usize,
    power: Vec<f32>,
}

impl Level {
    fn new(step: usize) -> Self {
        Self { step, sum: 0.0, n: 0, power: Vec::new() }
    }

    fn add(&mut self, iq: &[Complex<f32>]) {
        for x in iq {
            self.sum += x.norm_sqr();
            self.n += 1;
            if self.n == self.step {
                self.power.push(self.sum / self.step as f32);
                (self.sum, self.n) = (0.0, 0);
            }
        }
    }

    /// Where the recording is well over its quiet parts: start and end in µs.
    fn loud(&self, rate: f64) -> Vec<(u64, u64)> {
        let mut sorted = self.power.clone();
        if sorted.is_empty() {
            return Vec::new();
        }
        let k = sorted.len() / 5;
        // A squelched recording is silent in between; half a step of the receiver is quiet enough.
        let quiet = sorted.select_nth_unstable_by(k, f32::total_cmp).1.max(0.25);
        let us = |i: usize| (i as f64 * self.step as f64 / rate * 1e6) as u64;
        let mut out: Vec<(u64, u64)> = Vec::new();
        for (i, _) in self.power.iter().enumerate().filter(|(_, p)| **p > quiet * LOUD) {
            match out.last_mut() {
                Some(last) if us(i) <= last.1 + u64::from(BURST_GAP_US) => last.1 = us(i + 1),
                _ => out.push((us(i), us(i + 1))),
            }
        }
        out.retain(|(a, b)| b - a >= SHORTEST_US);
        out
    }
}

/// Why a file was not read, for the person who opened it.
pub fn unreadable(e: std::io::Error) -> String {
    match e.kind() {
        std::io::ErrorKind::NotFound => "It could not be read: there is no such file".to_string(),
        std::io::ErrorKind::PermissionDenied => "It could not be read: you do not have permission".to_string(),
        std::io::ErrorKind::IsADirectory => "It is a folder".to_string(),
        _ => format!("It could not be read: {e}"),
    }
}

impl<'a> Heard<'a> {
    fn from_rx(b: &'a RxBurst, rate: f64) -> Self {
        let start_us = (b.start_sample as f64 / rate * 1e6) as u64;
        let path = |pulses: &'a Option<Vec<LevelDuration>>, lead_us: u32| {
            pulses.as_deref().map(|pulses| OnePath { pulses, signal_us: Some(start_us + u64::from(lead_us)) })
        };
        Self {
            start_us,
            duration_us: Some(b.duration_us),
            frequency: b.frequency,
            am: path(&b.am, b.am_lead_us),
            fm: path(&b.fm, b.fm_lead_us),
            snr_db: Some(b.snr_db),
            offset_hz: Some(b.offset_hz),
            deviation_hz: b.deviation_hz,
        }
    }
}

/// A recording that grows while a radio listens: the captures a receiver sends ([`Capture::on_air`] says
/// when each was sent), put on one time line as the bursts of an IQ file are.
pub struct LiveRecording {
    rec: Recording,
    registry: ProtocolRegistry,
    /// The AM capture of a burst that also has an FM one, which comes next.
    waiting: Option<Capture>,
}

impl LiveRecording {
    pub fn new(name: &str, frequency: u32) -> Self {
        load_keys();
        let rec = Recording::empty(Path::new(""), name.to_string(), Kind::Pulses, frequency);
        Self { rec, registry: ProtocolRegistry::new(), waiting: None }
    }

    pub fn recording(&self) -> &Recording {
        &self.rec
    }

    /// The recording as it stands when the time line has reached `us`.
    pub fn until(&self, us: u64) -> Recording {
        let mut r = self.rec.clone();
        r.silence_until(us);
        r
    }

    /// A capture arrived; its receive session starts at `base_us` on the time line. `only`: read this path
    /// alone (None: both). The burst it completes, by its place in [`Recording::bursts`]: none while the
    /// other path of the same burst is still to come.
    pub fn hear(&mut self, capture: Capture, base_us: u64, only: Option<RfModulation>) -> Option<usize> {
        let same = |a: &Capture, b: &Capture| matches!((a.on_air, b.on_air), (Some(x), Some(y)) if (x.session, x.start_us) == (y.session, y.start_us));
        let am = match self.waiting.take() {
            Some(am) if same(&am, &capture) => Some(am),
            Some(alone) => {
                self.add(Some(&alone), None, base_us, only);
                None
            }
            None => None,
        };
        if am.is_none() && capture.received_rf == Some(RfModulation::AM) && capture.measured.is_some_and(|m| m.both_paths) {
            self.waiting = Some(capture);
            return None;
        }
        match (am, capture.received_rf) {
            (Some(am), _) => self.add(Some(&am), Some(&capture), base_us, only),
            (None, Some(RfModulation::FM)) => self.add(None, Some(&capture), base_us, only),
            (None, _) => self.add(Some(&capture), None, base_us, only),
        }
        Some(self.rec.bursts.len() - 1)
    }

    fn add(&mut self, am: Option<&Capture>, fm: Option<&Capture>, base_us: u64, only: Option<RfModulation>) {
        let Some(either) = fm.or(am) else { return };
        let pulses = |c: Option<&Capture>, path: RfModulation| {
            c.filter(|_| only.is_none_or(|o| o == path))
                .map(|c| c.raw_pairs.iter().map(|p| LevelDuration::new(p.level, p.duration_us)).collect::<Vec<_>>())
        };
        let signal_us = |c: Option<&Capture>| c.and_then(|c| c.on_air).map(|o| base_us + o.signal_us);
        let (am_us, fm_us) = (signal_us(am), signal_us(fm));
        let (am, fm) = (pulses(am, RfModulation::AM), pulses(fm, RfModulation::FM));
        let measured = either.measured;
        let heard = Heard {
            // Without a clock, right after what came before.
            start_us: either.on_air.map_or(self.rec.length_us(), |o| base_us + o.start_us),
            duration_us: measured.map(|m| m.burst_us),
            frequency: either.frequency,
            am: am.as_deref().map(|pulses| OnePath { pulses, signal_us: am_us }),
            fm: fm.as_deref().map(|pulses| OnePath { pulses, signal_us: fm_us }),
            snr_db: measured.map(|m| m.snr_db),
            offset_hz: measured.map(|m| m.offset_hz),
            deviation_hz: measured.and_then(|m| m.deviation_hz),
        };
        self.rec.frequency = either.frequency;
        for i in self.rec.add_burst(&mut self.registry, &heard) {
            self.rec.group(i);
        }
    }
}

/// Fill `buf` as far as the file goes, so that a sample is never split between two calls.
fn read_full(file: &mut std::fs::File, buf: &mut [u8]) -> std::io::Result<usize> {
    let mut n = 0;
    while n < buf.len() {
        match file.read(&mut buf[n..]) {
            Ok(0) => break,
            Ok(k) => n += k,
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => {}
            Err(e) => return Err(e),
        }
    }
    Ok(n)
}

impl Recording {
    /// Pulses (µs, a gap below 0) as a recording that nothing was read in.
    #[cfg(test)]
    pub(crate) fn for_tests(pulses: &[i64]) -> Self {
        let mut r = Self::empty(Path::new("test.sub"), "test.sub".into(), Kind::Pulses, 433_920_000);
        pulses.iter().for_each(|us| r.push(LevelDuration::new(*us > 0, us.unsigned_abs() as u32)));
        r
    }

    /// Pulses that are in no file, read by the decoders as a recording is.
    pub fn of_pulses(name: &str, pulses: &[LevelDuration], frequency: u32, modulation: Option<RfModulation>) -> Self {
        load_keys();
        let mut r = Self::empty(Path::new(""), name.to_string(), Kind::Pulses, frequency);
        r.modulation = modulation;
        for p in pulses {
            r.push(LevelDuration::new(p.level, p.duration_us));
        }
        for (protocol, signal, at) in ProtocolRegistry::new().process_signal_stream_rf_located(&r.pulses, frequency, modulation) {
            r.add_frame(protocol, signal, at);
        }
        r.bursts = r.find_bursts();
        r.finish()
    }

    fn empty(path: &Path, name: String, kind: Kind, frequency: u32) -> Self {
        Self {
            path: path.to_path_buf(),
            name,
            kind,
            frequency,
            preset: None,
            rf_preset: None,
            modulation: None,
            pulses: Vec::new(),
            starts: vec![0],
            frames: Vec::new(),
            presses: Vec::new(),
            bursts: Vec::new(),
            note: None,
            about: None,
            recorded: None,
        }
    }

    /// The recording's length (µs).
    pub fn length_us(&self) -> u64 {
        self.starts.last().copied().unwrap_or(0)
    }

    /// The pulse on the air at `us` (None in a recording without pulses).
    pub fn pulse_at(&self, us: u64) -> Option<usize> {
        let last = self.pulses.len().checked_sub(1)?;
        Some(self.starts.partition_point(|&s| s <= us).saturating_sub(1).min(last))
    }

    /// The press on the air at `us`, or the one nearest to it.
    pub fn press_near(&self, us: u64) -> Option<usize> {
        let away = |p: &Press| p.start_us.saturating_sub(us).max(us.saturating_sub(p.end_us));
        (0..self.presses.len()).min_by_key(|&i| away(&self.presses[i]))
    }

    /// The place in [`Recording::frames`] of the copy that stands for press `i`: the first one whose check
    /// holds, else the first that has none, and one that failed only when they all did.
    pub fn press_copy(&self, i: usize) -> Option<usize> {
        self.presses.get(i)?.frames.iter().copied().min_by_key(|&f| match self.frames[f].check {
            Some(true) => 0,
            None => 1,
            Some(false) => 2,
        })
    }

    /// How many copies of press `i` read as its frame does, of how many were read. Where a frame has no checksum, that is
    /// what says that a press came in whole: copies that read alike. A decoder that reports a burst once, though the remote
    /// sent several copies in it, gives them ([`protocols::ProtocolDecoder::copies`]); otherwise each frame of the press is a copy.
    pub fn copies_alike(&self, i: usize) -> Option<(usize, usize)> {
        let press = self.presses.get(i)?;
        let f = self.press_frame(i)?;
        let decoder = registry().get(&f.protocol);
        let alike = |s: &DecodedSignal| (s.serial, s.data, s.extra) == (f.signal.serial, f.signal.data, f.signal.extra);
        let (mut same, mut of) = (0, 0);
        for &n in &press.frames {
            let frame = &self.frames[n];
            let copies = decoder.map_or_else(Vec::new, |d| d.copies(&self.pulses[frame.pulses.clone()]));
            if copies.is_empty() {
                (same, of) = (same + usize::from(alike(&frame.signal)), of + 1);
            } else {
                (same, of) = (same + copies.iter().filter(|c| alike(c)).count(), of + copies.len());
            }
        }
        Some((same, of))
    }

    /// The frame of press `i`: that of its [`Recording::press_copy`].
    pub fn press_frame(&self, i: usize) -> Option<&Frame> {
        self.frames.get(self.press_copy(i)?)
    }

    /// The remotes heard, in the order they were first heard.
    pub fn remotes(&self) -> Vec<Remote> {
        let mut out: Vec<Remote> = Vec::new();
        for i in 0..self.presses.len() {
            let Some(f) = self.press_frame(i) else { continue };
            let number = f.remote();
            match out.iter_mut().find(|(p, n, _)| *p == f.protocol && *n == number) {
                Some(entry) => entry.2.push(i),
                None => out.push((f.protocol.clone(), number, vec![i])),
            }
        }
        out
    }

    /// Write the pulses as a Flipper RAW file. One file has one preset: of the remotes of both kinds, on-off
    /// keyed and 2-FSK, it is the one for the kind most frames were. A recording opened from a `.sub` or a `.fob`
    /// keeps the preset it had: nothing else in it says which kind it is.
    pub fn save_sub(&self, path: &Path) -> Result<(), String> {
        let read = || self.bursts.iter().filter(|b| b.frame.is_some());
        let of: Vec<&Burst> = if read().next().is_some() { read().collect() } else { self.bursts.iter().collect() };
        let told = of.iter().any(|b| b.path.is_some());
        let fm = if told {
            of.iter().filter(|b| b.path == Some(RfModulation::FM)).count() * 2 > of.len()
        } else {
            self.modulation == Some(RfModulation::FM)
        };
        // On the carrier it was sent on, to the kHz, as [`Capture::heard_frequency`] has it.
        let mut carriers: Vec<u32> = of.iter().filter_map(|b| b.carrier_hz).collect();
        carriers.sort_unstable();
        let frequency = carriers.get(carriers.len() / 2).map_or(self.frequency, |hz| (hz + 500) / 1_000 * 1_000);
        // A longer silence is written in pieces: one value of the file is read as a second at most.
        let most = crate::export::flipper::RAW_DURATION_MAX as u32;
        let mut pairs = Vec::with_capacity(self.pulses.len());
        for p in &self.pulses {
            let mut left = p.duration_us;
            while left > 0 {
                let piece = left.min(most);
                pairs.push(StoredLevelDuration { level: p.level, duration_us: piece });
                left -= piece;
            }
        }
        let mut capture = Capture::from_pairs_with_rf(0, frequency, pairs, Some(if fm { RfModulation::FM } else { RfModulation::AM }));
        capture.rf_preset = self.rf_preset.clone().filter(|_| !told);
        crate::export::flipper::export_flipper_sub(&capture, path).map_err(|e| format!("It could not be written: {e:#}"))
    }

    /// Where the bits of frame `i` are ([`lines::read`]).
    pub fn line(&self, i: usize) -> Option<Line> {
        let f = self.frames.get(i)?;
        let coding = protocols::protocol_info(&f.protocol)?.encoding;
        let decoder = registry().get(&f.protocol)?;
        // A decoder can be done with the last pulse, and the pause behind it still holds half a bit.
        let last = f.pulses.end.checked_sub(1).and_then(|i| self.pulses.get(i));
        let end = f.pulses.end + usize::from(last.is_some_and(|p| p.level) && f.pulses.end < self.pulses.len());
        let pulses = self.pulses.get(f.pulses.start..end).filter(|p| !p.is_empty())?;
        let start = self.starts[f.pulses.start];
        // The protocol's own timing first, then the others it is sent with.
        let mut best: Option<Line> = None;
        for timing in std::iter::once(decoder.timing()).chain(decoder.timing_variants()) {
            let Some(line) = lines::read(pulses, start, coding, &timing, &f.signal) else { continue };
            if line.matched {
                return Some(line);
            }
            if best.as_ref().is_none_or(|b| line.symbols.len() > b.symbols.len()) {
                best = Some(line);
            }
        }
        best
    }

    /// Add a pulse, joined to the one before when it has the same level.
    fn push(&mut self, p: LevelDuration) {
        if p.duration_us == 0 {
            return;
        }
        let end = self.length_us() + u64::from(p.duration_us);
        match self.pulses.last_mut() {
            Some(last) if last.level == p.level => {
                last.duration_us = last.duration_us.saturating_add(p.duration_us);
                if let Some(e) = self.starts.last_mut() {
                    *e = end;
                }
            }
            _ => {
                self.pulses.push(p);
                self.starts.push(end);
            }
        }
    }

    fn silence_until(&mut self, us: u64) {
        let left = us.saturating_sub(self.length_us());
        self.push(LevelDuration::new(false, u32::try_from(left).unwrap_or(u32::MAX)));
    }

    /// Add a frame read in the pulses `at`; its place in [`Recording::frames`].
    fn add_frame(&mut self, protocol: String, signal: DecodedSignal, at: Range<usize>) -> usize {
        let end = at.end.min(self.pulses.len());
        let mut at = at.start.min(end)..end;
        let mut end_us = self.starts[end];
        if let Some(d) = registry().get(&protocol) {
            let timing = d.timing();
            // Miller code has pulses of one, one and a half and two bits: its clock is half a bit.
            let miller = protocols::protocol_info(&protocol).is_some_and(|i| i.encoding == crate::capture::ModulationType::Miller);
            let clock = |t: ProtocolTiming| if miller { ProtocolTiming { te_short: t.te_short / 2, ..t } } else { t };
            let timings: Vec<ProtocolTiming> = std::iter::once(timing).chain(d.timing_variants()).map(clock).collect();
            at = frame_place(&self.pulses, at, &timings, signal.data_count_bit);
            at.end = burst_end(&self.pulses, &at, &timings);
            end_us = self.starts[at.end];
            // The pause that ends a frame can hold its last half bit; the rest of it is silence.
            if let Some(p) = self.pulses[at.clone()].last().filter(|p| !p.level) {
                end_us = self.starts[at.end - 1] + u64::from(p.duration_us.min(timing.te_long));
            }
        }
        let frame = Frame {
            button: protocols::frame_button_name(&protocol, &signal),
            check: protocols::check_of(&protocol, &signal),
            start_us: self.starts[at.start],
            end_us,
            pulses: at,
            protocol,
            signal,
        };
        // In the order they were sent.
        let place = self.frames.partition_point(|f| f.end_us <= end_us);
        self.frames.insert(place, frame);
        // The ones after it have moved up.
        let moved = self.bursts.iter_mut().filter_map(|b| b.frame.as_mut()).chain(self.presses.iter_mut().flat_map(|p| &mut p.frames));
        for n in moved.filter(|n| **n >= place) {
            *n += 1;
        }
        place
    }

    /// Put a received burst on the time line, and the frames read in it (their places are returned).
    fn add_burst(&mut self, reg: &mut ProtocolRegistry, b: &Heard) -> Vec<usize> {
        let mut best: Option<(RfModulation, OnePath, Vec<protocols::LocatedDecode>)> = None;
        // FM first: a 2-FSK burst's AM path is its receiver's ripple.
        for (path, read) in [(RfModulation::FM, b.fm), (RfModulation::AM, b.am)] {
            let Some(read) = read else { continue };
            let found = reg.process_signal_stream_path_located(read.pulses, b.frequency, Some(path));
            if best.as_ref().is_none_or(|(_, _, f)| f.is_empty() && !found.is_empty()) {
                best = Some((path, read, found));
            }
        }
        // The silence around the burst comes with it; its place on the time line is known already.
        let around = |p: &LevelDuration| !p.level && p.duration_us > AROUND_US;
        let signal_us = best.as_ref().and_then(|(_, read, _)| read.signal_us);
        let start = signal_us.unwrap_or(b.start_us);
        let long = best.as_ref().map_or(0, |(_, read, _)| {
            let all: u64 = read.pulses.iter().map(|p| u64::from(p.duration_us)).sum();
            let ends = [read.pulses.first(), read.pulses.last()];
            all - ends.into_iter().flatten().filter(|p| !p.level).map(|p| u64::from(p.duration_us)).sum::<u64>().min(all)
        });
        self.bursts.push(Burst {
            start_us: start,
            end_us: start + b.duration_us.unwrap_or(long),
            frame: None,
            snr_db: b.snr_db,
            carrier_hz: b.offset_hz.map(|o| (f64::from(b.frequency) + f64::from(o)).round() as u32),
            deviation_hz: b.deviation_hz,
            path: best.as_ref().map(|b| b.0),
        });
        let burst = self.bursts.len() - 1;
        let Some((path, OnePath { pulses, .. }, found)) = best else { return Vec::new() };
        self.modulation.get_or_insert(path);
        self.silence_until(start);
        let lead = usize::from(pulses.first().is_some_and(|p| around(p) || signal_us.is_some() && !p.level));
        let tail = pulses.len().saturating_sub(1).max(lead);
        // Neighbours of one level become one pulse here; `place` says where each one went.
        let mut place = Vec::with_capacity(pulses.len() + 1);
        for (i, p) in pulses.iter().enumerate() {
            let before = self.pulses.len();
            self.push(match i {
                _ if i < lead => LevelDuration::new(false, 0),
                _ if i >= tail && around(p) => LevelDuration::new(false, AROUND_US),
                _ => *p,
            });
            place.push(if self.pulses.len() > before { before } else { before.saturating_sub(1) });
        }
        place.push(self.pulses.len());
        let mut added: Vec<usize> = Vec::new();
        for (protocol, signal, at) in found {
            let (a, z) = (place[at.start.min(place.len() - 1)], place[at.end.min(place.len() - 1)]);
            let n = self.add_frame(protocol, signal, a..z.max(a + 1));
            for earlier in added.iter_mut().filter(|e| **e >= n) {
                *earlier += 1;
            }
            added.push(n);
        }
        self.bursts[burst].frame = added.iter().min().copied();
        added
    }

    /// Count frame `i` to the press it belongs to, or to a new one.
    fn group(&mut self, i: usize) {
        let f = &self.frames[i];
        let since = |p: &Press| f.start_us.saturating_sub(p.end_us);
        // The last copy of a press, and the last one whose check holds.
        let last = |p: &Press| p.frames.last().map(|&n| &self.frames[n]);
        let whole = |p: &Press| p.frames.iter().rev().map(|&n| &self.frames[n]).find(|c| c.check == Some(true));
        // The copies of a press are the same code.
        let same = |p: &Press| since(p) < PRESS_GAP_US && [last(p), whole(p)].into_iter().flatten().any(|c| c.same_code(f));
        // A copy that came in damaged reads as another code, or as another remote: its check fails, or was cut off. It
        // belongs to the copies it stands beside. Two codes that hold are two presses, and where nothing has a check
        // there is no telling.
        let beside = |p: &Press| {
            let (last, whole) = (last(p), whole(p));
            since(p) < COPY_GAP_US
                && last.is_some_and(|c| c.protocol == f.protocol)
                && !(f.check == Some(true) && whole.is_some())
                && [Some(f), last, whole].into_iter().flatten().any(|c| c.check.is_some())
        };
        // Another remote, or a copy read wrong, can stand between two copies.
        let recent = || (0..self.presses.len()).rev().take(8);
        let press = recent().find(|&k| same(&self.presses[k])).or_else(|| recent().find(|&k| beside(&self.presses[k])));
        let (start_us, end_us) = (f.start_us, f.end_us);
        match press.map(|k| &mut self.presses[k]) {
            Some(p) => {
                p.frames.push(i);
                p.end_us = p.end_us.max(end_us);
            }
            None => self.presses.push(Press { frames: vec![i], start_us, end_us }),
        }
    }

    /// The bursts of a pulse recording: those with a frame, and those without one that keep the
    /// clock of a remote heard here (so that receiver noise is not listed).
    fn find_bursts(&self) -> Vec<Burst> {
        let clocks: BTreeSet<u32> =
            self.frames.iter().filter_map(|f| registry().get(&f.protocol)).map(|d| d.timing().te_short).collect();
        let burst = |start_us, end_us, frame| Burst { start_us, end_us, frame, snr_db: None, carrier_hz: None, deviation_hz: None, path: None };
        let mut out = Vec::new();
        let mut i = 0;
        while i < self.pulses.len() {
            if is_gap(&self.pulses[i]) {
                i += 1;
                continue;
            }
            let start = i;
            while i < self.pulses.len() && !is_gap(&self.pulses[i]) {
                i += 1;
            }
            let (a, z) = (self.starts[start], self.starts[i]);
            let mut inside = self.frames.iter().enumerate().filter(|(_, f)| f.start_us < z && f.end_us > a);
            if let Some((n, first)) = inside.next() {
                let last = inside.next_back().map_or(first, |(_, f)| f);
                out.push(burst(first.start_us.max(a), last.end_us.clamp(a + 1, z.max(a + 1)), Some(n)));
            } else if let Some(at) = clocks.iter().find_map(|&te| self.on_the_clock(start..i, te)) {
                out.push(burst(self.starts[at.start], self.starts[at.end], self.repeated(at)));
            }
        }
        out
    }

    /// The part of the pulses `at` that keeps a clock of `te`, without the noise before and after it.
    fn on_the_clock(&self, at: Range<usize>, te: u32) -> Option<Range<usize>> {
        let kept = parts::regular(&self.pulses[at.clone()]);
        let (mut from, mut to) = (at.start + kept.first()?.start, at.start + kept.last()?.end);
        // The windows end anywhere: on to the last pulse that belongs.
        while from > at.start && on_clock(&self.pulses[from - 1], te) {
            from -= 1;
        }
        while to < at.end && on_clock(&self.pulses[to], te) {
            to += 1;
        }
        keeps_clock(&self.pulses[from..to], te).then_some(from..to)
    }

    /// The frame read just before or after these pulses whose bits they carry.
    fn repeated(&self, at: Range<usize>) -> Option<usize> {
        let (from, to) = (self.starts[at.start], self.starts[at.end]);
        // With the pause behind them, which can hold the last half bit.
        let pulses = &self.pulses[at.start..(at.end + 1).min(self.pulses.len())];
        self.frames.iter().position(|f| {
            if f.start_us >= to + PRESS_GAP_US || f.end_us + PRESS_GAP_US <= from {
                return false;
            }
            let (Some(info), Some(decoder)) = (protocols::protocol_info(&f.protocol), registry().get(&f.protocol)) else { return false };
            let whole = |l: Line| l.matched && l.frame().len() >= f.signal.data_count_bit.min(64);
            lines::read(pulses, from, info.encoding, &decoder.timing(), &f.signal).is_some_and(whole)
        })
    }

    /// Group the frames into presses.
    fn finish(mut self) -> Self {
        for i in 0..self.frames.len() {
            self.group(i);
        }
        // A copy no decoder reported belongs to the press it repeats.
        for b in &self.bursts {
            let Some(n) = b.frame else { continue };
            let f = &self.frames[n];
            if b.end_us > f.start_us && b.start_us < f.end_us {
                continue;
            }
            if let Some(p) = self.presses.iter_mut().find(|p| p.frames.contains(&n)) {
                p.start_us = p.start_us.min(b.start_us);
                p.end_us = p.end_us.max(b.end_us);
            }
        }
        self.presses.sort_by_key(|p| p.start_us);
        self
    }
}

fn is_gap(p: &LevelDuration) -> bool {
    !p.level && p.duration_us >= BURST_GAP_US
}

/// Whether most of `pulses` are one to four times `te` long.
fn keeps_clock(pulses: &[LevelDuration], te: u32) -> bool {
    let fits = pulses.iter().filter(|p| on_clock(p, te)).count();
    fits * 10 >= pulses.len() * 8
}

/// The pulse is near one to four times `te`.
fn on_clock(p: &LevelDuration, te: u32) -> bool {
    let n = (p.duration_us + te / 2) / te.max(1);
    (1..=4).contains(&n) && p.duration_us.abs_diff(n * te) * 100 <= te * 45
}

/// Where the frame of `bits` bits is that a decoder reported at the end of the pulses `at`: by its clock ([`frame_start`]),
/// at the timing that reaches the furthest back. Some frames cannot be told from the noise that way, and come out far
/// shorter than their bits take: those of a decoder that reports from inside the next copy, of one whose timing is a
/// multiple of the clock, and those with long pauses in them. They begin behind the last pause that is longer than
/// what is in them.
fn frame_place(pulses: &[LevelDuration], at: Range<usize>, timings: &[ProtocolTiming], bits: usize) -> Range<usize> {
    let pause = |i: usize| if pulses[i].level { 0 } else { pulses[i].duration_us };
    // How long pulses are, without the pause that ends them.
    let long = |r: &Range<usize>| {
        let all: u64 = pulses[r.clone()].iter().map(|p| u64::from(p.duration_us)).sum();
        all - r.clone().last().map_or(0, |i| u64::from(pause(i)))
    };
    // (A bit takes at least one short pulse, and mostly two of them.)
    let te = timings.iter().map(|t| t.te_short).min().unwrap_or(0);
    let least = bits as u64 * u64::from(te);
    let by_clock = |at: Range<usize>| timings.iter().map(|t| frame_start(pulses, at.clone(), t)).min().unwrap_or(at.start)..at.end;
    let clocked = by_clock(at.clone());
    if long(&clocked) * 2 >= least {
        return clocked;
    }
    // The pause before the next copy, of which the decoder took a few pulses: longer than any before it.
    let next = (at.start..at.end).rev().take(8).find(|&i| pause(i) > INNER_GAP_US);
    let next = next.filter(|&i| (at.start..i).rev().take(bits).all(|k| pause(k) * 3 < pause(i) * 2));
    let to = next.map_or(at.end, |i| i + 1);
    let short = by_clock(at.start..to);
    if long(&short) * 2 >= least {
        return short;
    }
    // What ends the frame is no pause in it.
    let end = to - usize::from(to > at.start && !pulses[to - 1].level);
    let tiny = |k: &usize| pulses[*k].duration_us < te * 35 / 100;
    let (mut from, mut time, mut longest) = (end, 0, 0);
    while from > at.start {
        let i = from - 1;
        // Three pulses too short for this signal among a few are a receiver's noise.
        let few = i..(i + 8).min(end);
        if tiny(&i) && few.clone().filter(tiny).count() > 2 {
            from = few.rev().find(tiny).map_or(from, |k| k + 1);
            break;
        }
        if time >= least && pause(i) > longest + longest / 2 {
            break;
        }
        longest = longest.max(pause(i));
        time += u64::from(pulses[i].duration_us);
        from -= 1;
    }
    from..to
}

/// Where the burst ends that a frame is in: some decoders are done a few bits before that. A few pulses on the clock and
/// then a pause are its end; without a pause the next frame follows, and the frame ends where the decoder said.
fn burst_end(pulses: &[LevelDuration], at: &Range<usize>, timings: &[ProtocolTiming]) -> usize {
    const MOST: usize = 16;
    let to = |te: u32| {
        let pause = |i: usize| !pulses[i].level && pulses[i].duration_us > 4 * te + te / 2;
        if at.is_empty() || pause(at.end - 1) {
            return None;
        }
        let rest = at.end..pulses.len().min(at.end + MOST + 1);
        let end = rest.clone().find(|&i| pause(i) || !on_clock(&pulses[i], te))?;
        (pause(end)).then_some(end)
    };
    timings.iter().find_map(|t| to(t.te_short)).unwrap_or(at.end)
}

/// Where the frame that ends `at` begins. A decoder's range reaches back to the frame before it, over
/// silence and noise; the frame is the pulses in front of its end that keep the protocol's clock, over
/// a pause inside it (between a sync and the data) but not over the one before it.
fn frame_start(pulses: &[LevelDuration], at: Range<usize>, timing: &ProtocolTiming) -> usize {
    let te = timing.te_short;
    // Pulses off the clock among the last few: one or two are bad reception, more are the noise in
    // front of the frame.
    let mut strays: Vec<usize> = Vec::new();
    for i in at.clone().rev() {
        let p = &pulses[i];
        if p.duration_us > 4 * te + te / 2 {
            // The pause behind the frame's last pulse is the end of it, not its start.
            if !p.level && p.duration_us > INNER_GAP_US && at.end - i > 3 {
                return i + 1;
            }
        } else if !on_clock(p, te) {
            strays.retain(|&s| s < i + 8);
            strays.push(i);
            if strays.len() > 2 {
                return strays[0] + 1;
            }
        }
    }
    at.start
}

#[cfg(test)]
mod tests {
    use super::*;

    fn library(file: &str) -> Option<Recording> {
        let path = Path::new("IMPORTS").join(file);
        if !path.exists() {
            // Without the library there is nothing to test; with it, the name is wrong.
            assert!(!Path::new("IMPORTS/vag").exists(), "{file} is not in the library");
            eprintln!("Skip: {} not found", path.display());
            return None;
        }
        Some(open(&path).unwrap())
    }

    /// Honda V6 (Miller) and HondaV2&V3 (Manchester at V3's 250 µs) have their bits laid on the pulses: Honda V6's are the
    /// decoder's, the other's as sent (its reported data is made of fields that are not neighbours on the air).
    #[test]
    fn honda_v6_and_v2_v3_frames_have_their_bits() {
        let Some(v6) = library("honda/more/honda_313_lock_long_20.sub") else { return };
        let presses: Vec<usize> = (0..v6.presses.len()).filter_map(|n| v6.press_copy(n)).collect();
        // 20 held presses, two blocks each: no two blocks are alike, so each is a press.
        assert_eq!(presses.len(), 40);
        for &i in &presses {
            let line = v6.line(i).expect("a line");
            let data = v6.frames[i].signal.data;
            assert!(line.matched && line.count == 64 && line.missing == 0, "press {i}");
            assert_eq!(line.frame().iter().fold(0u64, |v, s| v << 1 | u64::from(s.bit)), data);
        }
        let Some(v3) = library("honda/more/honda_v2_v3_ferrari_10_10.sub") else { return };
        let presses: Vec<usize> = (0..v3.presses.len()).filter_map(|n| v3.press_copy(n)).collect();
        assert_eq!(presses.len(), 20);
        assert!(presses.iter().all(|&i| v3.line(i).is_some_and(|l| !l.matched && l.count >= 100)));
    }

    /// Ten presses of five buttons, two each, as the file's name says; every frame's bits are found in
    /// the pulses, and the frames start at their preamble, not in the noise before it.
    #[test]
    fn a_ford_escape_recording() {
        let Some(r) = library("ford/2016_ford_escape_rs2_l2_u2_t2_p2.sub") else { return };
        assert_eq!((r.frequency, r.preset.as_deref()), (314_980_000, Some("AM270")));
        assert_eq!(r.starts.len(), r.pulses.len() + 1);
        assert!(r.pulses.windows(2).all(|w| w[0].level != w[1].level));
        let presses: Vec<(String, String)> =
            (0..r.presses.len()).map(|i| r.press_frame(i).unwrap()).map(|f| (f.button_label(), f.counter().unwrap())).collect();
        let want = ["Remote start", "Lock", "Unlock", "Trunk", "Panic"].iter().flat_map(|b| [b, b]);
        let want: Vec<(String, String)> = want.enumerate().map(|(i, b)| (b.to_string(), format!("{:04X}", 0xB07D + i))).collect();
        assert_eq!(presses, want);
        assert_eq!(r.remotes().len(), 1);
        assert_eq!(r.remotes()[0].1.as_deref(), Some("FCA7C7BF"));
        for (i, f) in r.frames.iter().enumerate() {
            assert_eq!(f.check, Some(true));
            let length = f.end_us - f.start_us;
            assert!((40_000..110_000).contains(&length), "frame {i}: {length} µs");
            let line = r.line(i).unwrap_or_else(|| panic!("frame {i}: no bits"));
            assert!(line.matched, "frame {i}");
            let data = line.bytes().iter().take(8).fold(0u64, |v, b| (v << 8) | u64::from(b.value));
            assert_eq!(data, f.signal.data, "frame {i}");
        }
        assert!(r.bursts.iter().filter(|b| b.frame.is_some()).count() >= 30);
        assert!(r.bursts.iter().any(|b| b.frame.is_none()), "damaged copies are listed as not read");
        assert_eq!(r.press_near(0), Some(0));
        assert_eq!(r.press_near(r.length_us()), Some(9));
    }

    /// Frames stand where they were sent, for as long as their bits take: also those at a protocol's other timing, of a
    /// decoder whose timing is twice the clock, with long pauses in them, and reported from inside the next copy.
    #[test]
    fn frames_are_as_long_as_their_bits() {
        for (file, protocol, ms) in [
            // (Two copies stand 1.2 ms apart there, and mostly one of them was read.)
            ("fiat/more/2022_fiat_panda_close.sub", "Fiat V1", 15..80),
            ("honda/honda_v1_ferrari_10_10.sub", "Honda V6", 200..300),
            ("gates/more/megacode_raw.sub", "MegaCode", 100..160),
            // (A wake-up of some 60 ms and more stands in front of these.)
            ("fiat/2010_fiat_bravo_s_croce_433_88_am650.sub", "Fiat V0", 80..140),
        ] {
            let Some(r) = library(file) else { return };
            let long: Vec<u64> = r.frames.iter().filter(|f| f.protocol.starts_with(protocol)).map(|f| (f.end_us - f.start_us) / 1000).collect();
            assert!(!long.is_empty() && long.iter().all(|l| ms.contains(l)), "{file}: {long:?} ms");
        }
    }

    /// The last half bit of a frame is in the pause behind it. Its last bit is found there, also when the decoder was done
    /// with the last pulse.
    #[test]
    fn the_last_bit_is_found_in_the_pause() {
        for (file, protocol, bits) in [
            ("vag/more/audi_a3_p8_20tl.sub", "VAG", 80),
            ("mazda/more/20x_long_lock_b.sub", "Mazda V2", 63),
            ("gm/2016_holden_barina_au.sub", "Chevrolet V0", 96),
            ("mazda/more/mazda_key5_10x_trunk.sub", "Mazda V1", 71),
        ] {
            let Some(r) = library(file) else { return };
            let of = |i: &usize| r.frames[*i].protocol.split(" [").next() == Some(protocol);
            let lines: Vec<(usize, usize)> = (0..r.frames.len()).filter(of).filter_map(|i| r.line(i)).map(|l| (l.count, l.missing)).collect();
            // (One copy among them can be damaged.)
            let whole = lines.iter().filter(|(there, missing)| there + missing == bits).count();
            assert!(lines.len() > 5 && whole * 20 >= lines.len() * 19, "{file}: {lines:?}");
        }
    }

    /// A press is shown by a copy that came in whole, wherever it stands among the damaged ones.
    #[test]
    fn a_press_is_shown_by_a_copy_whose_check_holds() {
        let shown = |checks: &[Option<bool>]| {
            let mut r = Recording::for_tests(&[-50_000, 400]);
            let frame = |check| Frame {
                protocol: "BMW/Mini V3".into(),
                signal: DecodedSignal::new(0, 64),
                button: None,
                check,
                pulses: 0..0,
                start_us: 0,
                end_us: 0,
            };
            r.frames = checks.iter().copied().map(frame).collect();
            r.presses = vec![Press { frames: (0..checks.len()).collect(), start_us: 0, end_us: 0 }];
            assert_eq!(r.press_frame(0).map(|f| f.check), r.press_copy(0).map(|i| checks[i]));
            r.press_copy(0)
        };
        let (holds, none, fails) = (Some(true), None, Some(false));
        assert_eq!(shown(&[holds, holds]), Some(0));
        assert_eq!(shown(&[fails, none, holds, holds]), Some(2));
        assert_eq!(shown(&[fails, none, none]), Some(1));
        assert_eq!(shown(&[fails, fails]), Some(0));
        assert_eq!(Recording::for_tests(&[-50_000, 400]).press_copy(0), None);
    }

    /// A copy that came in damaged is counted to the press it stands in, whatever it reads as: it is no press and no
    /// remote of its own.
    #[test]
    fn a_damaged_copy_is_no_press_of_its_own() {
        // Frames of 40 ms: the remote, its counter, whether the check holds, and the time (ms).
        let pressed = |frames: &[(u32, u16, Option<bool>, u64)]| {
            let mut r = Recording::for_tests(&[-50_000, 400]);
            for (i, &(remote, counter, check, ms)) in frames.iter().enumerate() {
                let mut signal = DecodedSignal::new(u64::from(remote) << 16 | u64::from(counter), 64);
                (signal.serial, signal.counter) = (Some(remote), Some(counter));
                let (start_us, end_us) = (ms * 1000, ms * 1000 + 40_000);
                r.frames.push(Frame { protocol: "BMW/Mini V3".into(), signal, button: None, check, pulses: 0..0, start_us, end_us });
                r.group(i);
            }
            let shown: Vec<(usize, u16)> = (0..r.presses.len()).map(|i| (r.presses[i].frames.len(), r.press_frame(i).unwrap().signal.counter.unwrap())).collect();
            (shown, r.remotes().len())
        };
        let (holds, fails) = (Some(true), Some(false));
        // Between two whole copies, before the first, behind the last; also several.
        assert_eq!(pressed(&[(1, 7, holds, 0), (9, 5, fails, 50), (1, 7, holds, 100)]), (vec![(3, 7)], 1));
        assert_eq!(pressed(&[(9, 5, fails, 0), (8, 4, fails, 50), (1, 7, holds, 100), (1, 7, holds, 150)]), (vec![(4, 7)], 1));
        assert_eq!(pressed(&[(1, 7, holds, 0), (1, 5, fails, 50), (1, 4, fails, 100)]), (vec![(3, 7)], 1));
        // One that was cut off before its check is damaged too.
        assert_eq!(pressed(&[(1, 7, holds, 0), (9, 5, None, 50), (1, 7, holds, 100)]), (vec![(3, 7)], 1));
        assert_eq!(pressed(&[(9, 5, None, 0), (8, 4, fails, 50), (1, 7, holds, 100)]), (vec![(3, 7)], 1));
        // The next press follows at once, with a damaged copy between them.
        assert_eq!(pressed(&[(1, 7, holds, 0), (9, 5, fails, 50), (1, 8, holds, 100), (1, 8, holds, 150)]), (vec![(2, 7), (2, 8)], 1));
        // Further away it is a signal that failed, and stays one; so do those of a protocol without a check.
        assert_eq!(pressed(&[(1, 7, holds, 0), (9, 5, fails, 200)]), (vec![(1, 7), (1, 5)], 2));
        assert_eq!(pressed(&[(9, 5, fails, 0), (9, 5, fails, 300), (9, 5, fails, 600)]), (vec![(3, 5)], 1));
        assert_eq!(pressed(&[(1, 7, None, 0), (9, 5, None, 50), (1, 7, None, 100)]), (vec![(2, 7), (1, 5)], 2));
    }

    fn sub_file(name: &str, raw: &[i64]) -> Recording {
        let words: Vec<String> = raw.iter().map(i64::to_string).collect();
        let path = std::env::temp_dir().join(format!("kat-core-{name}-{}.sub", std::process::id()));
        let head = "Filetype: Flipper SubGhz RAW File\nVersion: 1\nFrequency: 433920000\nPreset: FuriHalSubGhzPresetOok650Async\nProtocol: RAW";
        std::fs::write(&path, format!("{head}\nRAW_Data: {}\n", words.join(" "))).unwrap();
        let r = open(&path).unwrap();
        std::fs::remove_file(&path).unwrap();
        r
    }

    /// Four copies of a CAME frame, 23.36 ms apart, then nothing for 0.9 s; twice.
    #[test]
    fn a_press_is_every_copy_sent_and_not_the_silence_after_it() {
        let mut raw = vec![-50_000];
        for _ in 0..2 {
            for _ in 0..4 {
                raw.push(320);
                for i in (0..12).rev() {
                    raw.extend(if (0x5A3 >> i) & 1 == 1 { [-640, 320] } else { [-320, 640] });
                }
                raw.push(-11_520);
            }
            raw.push(-900_000);
        }
        let r = sub_file("copies", &raw);
        assert_eq!(r.presses.len(), 2);
        assert_eq!((r.bursts.len(), r.bursts.iter().filter(|b| b.frame.is_some()).count()), (8, 8));
        for (p, start) in r.presses.iter().zip([50_000, 1_043_440]) {
            let end = start + 3 * 23_360 + 11_840;
            assert!(p.start_us.abs_diff(start) < 1_000 && p.end_us.abs_diff(end) < 1_000, "{p:?} for {start} to {end}");
        }
        // Each frame is a copy, and they read alike. (CAME's decoder reports a frame once the next copy repeats it.)
        assert_eq!((r.copies_alike(0), r.copies_alike(1), r.copies_alike(2)), (Some((2, 2)), Some((2, 2)), None));
    }

    /// A copy read wrong between two good ones does not split the press.
    #[test]
    fn another_frame_between_two_copies_leaves_one_press() {
        let mut r = Recording::empty(Path::new("x.sub"), "x.sub".into(), Kind::Pulses, 433_920_000);
        let frame = |serial: u32, start_us: u64| {
            let mut signal = DecodedSignal::new(u64::from(serial), 32);
            (signal.serial, signal.counter) = (Some(serial), Some(7));
            Frame { protocol: "Ford V3".into(), signal, button: None, check: None, pulses: 0..0, start_us, end_us: start_us + 90_000 }
        };
        r.frames = vec![frame(1, 0), frame(2, 200_000), frame(1, 400_000), frame(1, 2_000_000)];
        let r = r.finish();
        let presses: Vec<(Vec<usize>, u64, u64)> = r.presses.iter().map(|p| (p.frames.clone(), p.start_us, p.end_us)).collect();
        assert_eq!(presses, [(vec![0, 2], 0, 490_000), (vec![1], 200_000, 290_000), (vec![3], 2_000_000, 2_090_000)]);
        assert_eq!(r.remotes().iter().map(|x| x.2.clone()).collect::<Vec<_>>(), [vec![0, 2], vec![1]]);
    }

    /// A file saved again reads as it did: a 2-FSK recording was written as an on-off keyed one, which no FM decoder takes.
    #[test]
    fn a_file_is_saved_with_its_own_preset() {
        let dir = std::env::temp_dir().join(format!("kat-core-resave-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        for (file, preset) in [("kia-hyundai/kia_v5_x20.sub", "2FSK"), ("ford/2008_focus_lock.sub", "Ook")] {
            let Some(opened) = library(file) else { return };
            let read = |r: &Recording| r.frames.iter().map(|f| (f.protocol.clone(), f.signal.data)).collect::<Vec<_>>();
            assert!(!opened.frames.is_empty(), "{file}");
            let again = dir.join("again.sub");
            opened.save_sub(&again).unwrap();
            let text = std::fs::read_to_string(&again).unwrap();
            assert!(text.lines().any(|l| l.starts_with("Preset:") && l.contains(preset)), "{file}");
            assert_eq!(read(&open(&again).unwrap()), read(&opened), "{file}");
        }
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// What a folder of recordings opens to, one line each: `KAT_OPEN=<file or folder> cargo test -p
    /// kat-core --release open_them -- --ignored --nocapture`.
    #[test]
    #[ignore = "prints what KAT_OPEN holds"]
    fn open_them() {
        let Some(root) = std::env::var_os("KAT_OPEN").map(PathBuf::from) else { return };
        let mut files = vec![root];
        let mut all: std::collections::BTreeMap<String, (usize, usize, usize)> = Default::default();
        while let Some(f) = files.pop() {
            if f.is_dir() {
                files.extend(std::fs::read_dir(&f).unwrap().flatten().map(|e| e.path()));
                continue;
            }
            if !can_open(&f) {
                continue;
            }
            let r = match open(&f) {
                Ok(r) => r,
                Err(e) => {
                    println!("{}: {e}", f.display());
                    continue;
                }
            };
            let (mut placed, mut some) = (0, 0);
            for (i, x) in r.frames.iter().enumerate() {
                let line = r.line(i);
                placed += usize::from(line.as_ref().is_some_and(|l| l.matched));
                some += usize::from(line.is_some());
                let e = all.entry(x.protocol.clone()).or_default();
                e.0 += 1;
                e.1 += usize::from(line.as_ref().is_some_and(|l| l.matched));
                e.2 += usize::from(line.is_some());
            }
            let long = r.frames.iter().map(|f| f.end_us - f.start_us).max().unwrap_or(0);
            println!(
                "{}: {:.2} s, {} presses, {} frames ({placed} placed, {some} with bits, longest {:.1} ms), bursts {} read {} not",
                r.name, r.length_us() as f64 / 1e6, r.presses.len(), r.frames.len(), long as f64 / 1e3,
                r.bursts.iter().filter(|b| b.frame.is_some()).count(), r.bursts.iter().filter(|b| b.frame.is_none()).count()
            );
        }
        for (protocol, (n, placed, some)) in all {
            println!("PROTOCOL {protocol}: {n} frames, {placed} placed, {some} with bits");
        }
    }

    #[test]
    fn a_key_file_and_files_that_do_not_open() {
        if let Some(r) = library("kia-hyundai/hyu_v0_n1.sub") {
            assert_eq!((r.kind.clone(), r.presses.len(), r.pulses.len()), (Kind::Key, 1, 0));
            assert_eq!((r.length_us(), r.pulse_at(5), r.line(0)), (0, None, None));
        }
        let empty = std::env::temp_dir().join(format!("kat-core-empty-{}_433920000Hz_250000sps.cs8", std::process::id()));
        std::fs::write(&empty, "").unwrap();
        assert_eq!(open(&empty).unwrap_err(), "It is empty");
        std::fs::remove_file(&empty).unwrap();
        assert!(open(Path::new("nothing.txt")).unwrap_err().contains(".sub"));
        assert!(open(Path::new("nothing.sub")).unwrap_err().contains("could not be read"));
        assert!(can_open(Path::new("a/b.SUB")) && can_open(Path::new("x.cs8")) && !can_open(Path::new("x.png")));
    }

    /// An IQ recording: bursts where they were sent, their frames on the same time line.
    #[test]
    fn a_synthetic_iq_recording() {
        // A CAME-like OOK frame twice, 60 ms apart, on a carrier at the centre.
        let dir = std::env::temp_dir().join(format!("kat-core-recording-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("ook_433920000Hz_250000sps.cs8");
        let mut wave: Vec<(bool, u32)> = vec![(false, 200_000)];
        for _ in 0..2 {
            wave.push((true, 320));
            for i in (0..12).rev() {
                let one = (0x5A3 >> i) & 1 == 1;
                wave.extend([(false, if one { 640 } else { 320 }), (true, if one { 320 } else { 640 })]);
            }
            wave.push((false, 60_000));
        }
        wave.push((false, 200_000));
        let mut seed = 1u32;
        let mut noise = || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 30) as i32 - 1
        };
        let mut bytes = Vec::new();
        for (on, us) in &wave {
            for _ in 0..us / 4 {
                bytes.push((if *on { 90 } else { 0 } + noise()) as i8 as u8);
                bytes.push(noise() as i8 as u8);
            }
        }
        std::fs::write(&path, &bytes).unwrap();
        let r = open(&path).unwrap();
        std::fs::remove_dir_all(&dir).unwrap();
        let total: u64 = wave.iter().map(|w| u64::from(w.1)).sum();
        assert!(matches!(&r.kind, Kind::Iq(i) if i.sample_rate == 250_000 && i.samples == bytes.len() as u64 / 2));
        assert!(r.length_us().abs_diff(total) < 100, "{} for {total}", r.length_us());
        // Every pulse is where it was sent, and the burst begins with the first.
        let mut at = 0;
        let mut sent = Vec::new();
        for (on, us) in &wave {
            sent.extend(on.then_some(at));
            at += u64::from(*us);
        }
        let heard: Vec<u64> = (0..r.pulses.len()).filter(|&i| r.pulses[i].level).map(|i| r.starts[i]).collect();
        assert_eq!(heard.len(), sent.len());
        assert!(heard.iter().zip(&sent).all(|(a, b)| a.abs_diff(*b) < 40), "{heard:?} for {sent:?}");
        assert_eq!(r.bursts[0].start_us, heard[0]);
        assert!(r.starts.windows(2).all(|w| w[0] < w[1]));
        assert!(matches!(&r.kind, Kind::Iq(i) if i.centre_stated && i.rate_stated));
    }

    /// A file that says nothing about itself is read as 433.92 MHz at 2 MS/s, and says so; the user's
    /// settings go before that.
    #[test]
    fn an_iq_recording_that_does_not_say_its_rate() {
        // The process number stands in the folder's name: in the file's it would read as a rate.
        let dir = std::env::temp_dir().join(format!("kat-core-plain-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("plain.cs8");
        std::fs::write(&path, vec![1u8; 1_000_000]).unwrap();
        let info = |r: Recording| if let Kind::Iq(i) = &r.kind { (i.centre_hz, i.sample_rate, i.centre_stated, i.rate_stated, r.length_us()) } else { panic!() };
        assert_eq!(info(open(&path).unwrap()), (433_920_000, 2_000_000, false, false, 250_000));
        let set = IqSettings { centre_hz: 315_000_000, sample_rate: 250_000 };
        assert_eq!(info(open_as(&path, Some(set)).unwrap()), (315_000_000, 250_000, true, true, 2_000_000));
        assert!(open_as(&path, Some(IqSettings { sample_rate: 1_000, ..set })).is_err());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// Captures as a receiver sends them: the AM one of a burst waits for the FM one, a new receive
    /// session starts where it is put, and a stray remote between two copies leaves one press.
    #[test]
    fn a_recording_that_grows() {
        use crate::capture::{OnAir, RfMeasurement};
        let Some(r) = library("ford/2016_ford_escape_rs2_l2_u2_t2_p2.sub") else { return };
        // The pulses of the first frame of press `i`, as one burst.
        let burst = |i: usize| {
            let f = r.press_frame(i).unwrap();
            let pairs = r.pulses[f.pulses.clone()].iter().map(|p| StoredLevelDuration { level: p.level, duration_us: p.duration_us });
            pairs.collect::<Vec<_>>()
        };
        let capture = |i: usize, path: RfModulation, start_us: u64, session: u64, both: bool| {
            let pairs = burst(i);
            let long: u64 = pairs.iter().map(|p| u64::from(p.duration_us)).sum();
            let mut c = Capture::from_pairs_with_rf(0, 315_000_000, pairs, Some(path));
            c.on_air = Some(OnAir { session, start_us, end_us: start_us + long, signal_us: start_us });
            c.measured = Some(RfMeasurement { offset_hz: -20_000.0, snr_db: 30.0, deviation_hz: None, burst_us: long, both_paths: both });
            c
        };
        let mut live = LiveRecording::new("Live", 315_000_000);
        assert_eq!(live.hear(capture(0, RfModulation::AM, 100_000, 1, true), 0, None), None, "the FM one is still to come");
        assert_eq!(live.hear(capture(0, RfModulation::FM, 100_000, 1, true), 0, None), Some(0));
        assert_eq!(live.hear(capture(0, RfModulation::AM, 300_000, 1, false), 0, None), Some(1));
        assert_eq!(live.hear(capture(2, RfModulation::AM, 2_000_000, 1, false), 0, None), Some(2));
        // The radio was stopped and started again: its clock is at 0, the time line goes on from 5 s.
        assert_eq!(live.hear(capture(3, RfModulation::AM, 50_000, 2, false), 5_000_000, None), Some(3));
        // Heard, but not on the path asked for.
        assert_eq!(live.hear(capture(4, RfModulation::AM, 900_000, 2, false), 5_000_000, Some(RfModulation::FM)), Some(4));
        let got = live.until(9_000_000);
        assert!(live.recording().length_us() < 7_000_000);
        assert_eq!(got.length_us(), 9_000_000);
        let presses: Vec<(String, u64)> = (0..got.presses.len()).map(|i| (got.press_frame(i).unwrap().counter().unwrap(), got.presses[i].start_us / 100_000)).collect();
        assert_eq!(presses, [("B07D".to_string(), 1), ("B07F".to_string(), 20), ("B080".to_string(), 50)]);
        assert_eq!(got.presses[0].frames, [0, 1]);
        assert_eq!(got.bursts.iter().map(|b| b.frame).collect::<Vec<_>>(), [Some(0), Some(1), Some(2), Some(3), None]);
        assert!(got.bursts.iter().all(|b| b.carrier_hz == Some(314_980_000)));
        assert!((0..got.frames.len()).all(|i| got.line(i).is_some_and(|l| l.matched)));
        // Written and opened again: the same presses, at the same places.
        let path = std::env::temp_dir().join(format!("kat-core-live-{}.sub", std::process::id()));
        got.save_sub(&path).unwrap();
        let again = open(&path).unwrap();
        std::fs::remove_file(&path).unwrap();
        assert_eq!((again.frequency, again.length_us()), (314_980_000, 9_000_000), "on the carrier that was heard");
        let starts = |r: &Recording| r.presses.iter().map(|p| p.start_us / 1_000).collect::<Vec<_>>();
        assert_eq!(starts(&again)[..2], starts(&got)[..2]);
    }
}
