//! One press of a recording as a file of its own: KAT's `.fob`, or a Flipper's `.sub` with the pulses or with the frame that
//! was read.

use crate::capture::{BurstIq, Capture, CaptureStatus, RfMeasurement, StoredLevelDuration};
use crate::edit;
use crate::export::{flipper, fob};
use crate::parts::Part;
use crate::protocols::ProtocolRegistry;
use crate::radio::LevelDuration;
use crate::recording::{registry, Frame, Kind, Recording};
use std::io::{Read, Seek, SeekFrom};
use std::path::Path;
use std::sync::Arc;

pub use crate::export::fob::FobMetadata as About;

/// The raw samples of a press are kept in a `.fob` when they are no more than this (bytes): two seconds of a HackRF.
const MOST_IQ: u64 = 8_000_000;
/// So much (µs) of what was before the press and after it is kept with them.
const AROUND_US: u64 = 5_000;

/// Silence before a press in its file, and after it (µs): many decoders know a frame's end by the pause behind it.
const BEFORE_US: u32 = 100_000;
const AFTER_US: u32 = 400_000;
/// No more than this (µs) of what is before a press and after it is taken along when it cannot be read alone.
const WIDEST_US: u64 = 1_500_000;

/// What a press is saved as.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Format {
    /// Everything: the pulses, what was read in them, and the car.
    Fob,
    /// The pulses as they were recorded, for a Flipper.
    Pulses,
    /// The frame that was read, as a Flipper saves a key.
    Key,
}

impl Format {
    pub fn extension(self) -> &'static str {
        match self {
            Format::Fob => "fob",
            Format::Pulses | Format::Key => "sub",
        }
    }
}

/// A press, or a signal nothing reads, as KAT keeps one: its pulses and what was read in them. `part`: where it is; a
/// saved key has none. `press`: its place among the presses.
pub fn capture(rec: &Recording, part: Option<&Part>, press: Option<usize>) -> Capture {
    let frame = press.and_then(|i| rec.press_frame(i));
    let mut pairs = part.map_or(Vec::new(), |p| with_silence(edit::recorded(rec, p)));
    if let (Some(p), Some(f)) = (part, frame) {
        // A decoder can need more than the press itself, or the receiver's noise in it: then as it is in the recording.
        if !reads(rec, &pairs, f) {
            let more = with_silence(around(rec, p));
            if reads(rec, &more, f) {
                pairs = more;
            }
        }
    }
    let burst = part.and_then(|p| rec.bursts.iter().find(|b| b.path.is_some() && b.start_us < p.end_us && b.end_us > p.start_us));
    let mut c = Capture::from_pairs_with_rf(0, rec.frequency, pairs, burst.and_then(|b| b.path));
    c.rf_preset = rec.rf_preset.clone();
    if let Some(at) = rec.recorded {
        c.timestamp = at;
    }
    if let (Some(b), Some(p)) = (burst, part) {
        let offset = b.carrier_hz.map(|hz| (f64::from(hz) - f64::from(rec.frequency)) as f32);
        c.measured = offset.and_then(|offset_hz| RfMeasurement { offset_hz, snr_db: b.snr_db.unwrap_or(0.0), deviation_hz: b.deviation_hz, burst_us: p.end_us - p.start_us, both_paths: false }.checked());
    }
    if let Some(f) = frame {
        let s = &f.signal;
        c.protocol = Some(f.protocol.clone());
        (c.serial, c.button, c.counter, c.crc_valid) = (s.serial, s.button, s.counter, s.crc_valid);
        (c.data, c.data_count_bit, c.data_extra) = (s.data, s.data_count_bit, s.extra);
        c.status = if s.encoder_capable { CaptureStatus::EncoderCapable } else { CaptureStatus::Decoded };
    }
    if let Some(a) = &rec.about {
        about(&mut c, a);
    }
    c
}

fn with_silence(pulses: Vec<LevelDuration>) -> Vec<StoredLevelDuration> {
    let quiet = |duration_us: u32| StoredLevelDuration { level: false, duration_us };
    let mut out: Vec<StoredLevelDuration> = pulses.into_iter().map(|p| StoredLevelDuration { level: p.level, duration_us: p.duration_us }).collect();
    if !out.is_empty() {
        out.insert(0, quiet(BEFORE_US));
        out.push(quiet(AFTER_US));
    }
    out
}

/// Whether the decoders read frame `f` in these pulses.
fn reads(rec: &Recording, pairs: &[StoredLevelDuration], f: &Frame) -> bool {
    let pulses: Vec<LevelDuration> = pairs.iter().map(|p| LevelDuration::new(p.level, p.duration_us)).collect();
    let found = ProtocolRegistry::new().process_signal_stream_rf_located(&pulses, rec.frequency, rec.modulation);
    found.iter().any(|(name, s, _)| *name == f.protocol && (s.data, s.extra) == (f.signal.data, f.signal.extra))
}

/// All there is in the recording between the press before `part` and the one after it.
fn around(rec: &Recording, part: &Part) -> Vec<LevelDuration> {
    let others = || rec.presses.iter().enumerate().filter(|(i, _)| part.press != Some(*i)).map(|(_, p)| p);
    let from = others().map(|p| p.end_us).filter(|us| *us <= part.start_us).max().unwrap_or(0).max(part.start_us.saturating_sub(WIDEST_US));
    let to = others().map(|p| p.start_us).filter(|us| *us >= part.end_us).min().unwrap_or(u64::MAX).min(part.end_us + WIDEST_US);
    let at = |us: u64| rec.pulse_at(us).unwrap_or(0);
    let cut = &rec.pulses[at(from)..(at(to) + 1).min(rec.pulses.len())];
    let on = |p: &LevelDuration| p.level;
    match (cut.iter().position(on), cut.iter().rposition(on)) {
        (Some(a), Some(z)) => cut[a..=z].to_vec(),
        _ => Vec::new(),
    }
}

/// Put what is known of the car on it.
pub fn about(c: &mut Capture, a: &About) {
    let own = |s: &str| Some(s.trim().to_string()).filter(|s| !s.is_empty());
    c.year = a.year.map(|y| y.to_string());
    (c.make, c.model, c.region, c.command) = (own(&a.make), own(&a.model), own(&a.region), own(&a.command));
}

/// The raw samples of `part`, from the IQ recording it is in.
pub fn samples(rec: &Recording, part: &Part) -> Option<Arc<BurstIq>> {
    let Kind::Iq(info) = &rec.kind else { return None };
    let size = info.format.bytes_per_sample() as u64;
    let at = |us: u64| (us as f64 / 1e6 * f64::from(info.sample_rate)) as u64;
    let (from, to) = (at(part.start_us.saturating_sub(AROUND_US)), at(part.end_us + AROUND_US).min(info.samples));
    let bytes = to.checked_sub(from)? * size;
    if bytes == 0 || bytes > MOST_IQ {
        return None;
    }
    let mut file = std::fs::File::open(&rec.path).ok()?;
    file.seek(SeekFrom::Start(from * size)).ok()?;
    let mut samples = vec![0; bytes as usize];
    file.read_exact(&mut samples).ok()?;
    Some(Arc::new(BurstIq { format: info.format.extension().into(), sample_rate: info.sample_rate, center_frequency: info.centre_hz, samples }))
}

/// Why it cannot be saved like this, for the person who wants to. None: it can.
pub fn problem(c: &Capture, format: Format) -> Option<String> {
    match format {
        Format::Fob if c.raw_pairs.is_empty() && c.protocol.is_none() => Some("There is nothing in it to save.".into()),
        Format::Fob => None,
        Format::Pulses => c.raw_pairs.is_empty().then(|| "It is a saved key: there are no pulses.".into()),
        Format::Key => match &c.protocol {
            None => Some("No decoder reads it.".into()),
            Some(_) if flipper::capture_flipper_key(c, registry()).is_some() => None,
            Some(name) => Some(format!("No Flipper firmware has a key file for {name}.")),
        },
    }
}

/// Write it to `path`. The error is a sentence for the person who saves it.
pub fn save(c: &Capture, format: Format, about: &About, path: &Path) -> Result<(), String> {
    if let Some(why) = problem(c, format) {
        return Err(why);
    }
    match format {
        Format::Fob => fob::export_fob(c, path, true, Some(about)),
        Format::Pulses => flipper::export_flipper_sub(c, path),
        Format::Key => flipper::export_flipper_key(c, registry(), path),
    }
    .map_err(|e| format!("It could not be written: {e:#}"))
}

/// A name for the file: the car as far as it is known, the button, and `end`, which tells files of one car apart.
pub fn name(about: &About, end: &str) -> String {
    let year = about.year.map(|y| y.to_string()).unwrap_or_default();
    let words: Vec<String> = [&year, &about.make, &about.model, &about.region, &about.command, end]
        .iter()
        .map(|w| w.trim().replace(char::is_whitespace, "_").chars().filter(|c| c.is_alphanumeric() || "-_.()+".contains(*c)).collect::<String>())
        .filter(|w: &String| !w.is_empty())
        .collect();
    words.join("_")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::parts::parts;
    use crate::recording::open;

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

    fn scratch(name: &str) -> std::path::PathBuf {
        let dir = std::env::temp_dir().join(format!("kat-core-save-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    /// The third press of a recording, saved in every way and opened again, is the same press.
    #[test]
    fn a_press_is_the_same_when_it_is_opened_again() {
        let dir = scratch("press");
        for file in ["ford/2016_ford_escape_rs2_l2_u2_t2_p2.sub", "mazda/mazda_key3_10x_trunk.sub"] {
            let Some(rec) = library(file) else { return };
            let all = parts(&rec);
            let part = all.iter().find(|p| p.press == Some(2)).unwrap();
            let c = capture(&rec, Some(part), part.press);
            let f = rec.press_frame(2).unwrap();
            let car = About { year: Some(2016), make: "Ford".into(), model: "Escape SE".into(), region: "NA".into(), command: "Unlock".into(), notes: "the second key".into() };
            for format in [Format::Fob, Format::Pulses, Format::Key] {
                let path = dir.join(format!("{}.{}", name(&car, &format!("{format:?}")), format.extension()));
                if let Some(why) = problem(&c, format) {
                    assert!(format == Format::Key && f.protocol == "Mazda V1" && why.contains("Mazda V1"), "{why}");
                    assert_eq!(save(&c, format, &car, &path), Err(why));
                    continue;
                }
                save(&c, format, &car, &path).unwrap();
                let back = open(&path).unwrap();
                let g = back.press_frame(0).unwrap();
                assert_eq!((&g.protocol, &g.signal, g.button), (&f.protocol, &f.signal, f.button), "{format:?}");
                assert_eq!((back.presses.len(), back.frequency), (1, rec.frequency), "{format:?}");
                assert_eq!(back.kind, if format == Format::Key { Kind::Key } else { Kind::Pulses });
                if format != Format::Key {
                    assert_eq!(back.presses[0].frames.len(), rec.presses[2].frames.len(), "every copy of it");
                    assert_eq!(back.rf_preset, rec.rf_preset);
                }
                if format == Format::Fob {
                    assert_eq!((back.about.as_ref(), back.recorded, back.note.as_ref()), (Some(&car), Some(c.timestamp), None));
                    // A press that KAT has gone on from: the file says how far.
                    if let Some(counter) = c.counter {
                        let later = Capture { counter: Some(counter.wrapping_add(3)), data: c.data ^ 0x30, ..c.clone() };
                        save(&later, format, &car, &path).unwrap();
                        assert!(open(&path).unwrap().note.is_some_and(|n| n.ends_with(&format!("{:04X}", counter.wrapping_add(3)))));
                    }
                    // Saved once more, the car goes along.
                    let again = capture(&back, parts(&back).first(), Some(0));
                    assert_eq!((again.year.as_deref(), again.model.as_deref()), (Some("2016"), Some("Escape SE")));
                } else {
                    assert_eq!((back.about, back.recorded), (None, None));
                }
            }
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Without pulses, with pulses no decoder reads, and without anything.
    #[test]
    fn fob_files_of_other_kinds() {
        let dir = scratch("kinds");
        let mut signal = crate::protocols::DecodedSignal::new(0x1234_5678, 32);
        (signal.serial, signal.button) = (Some(0x1234), Some(1));
        let mut c = Capture::from_pairs(0, 315_000_000, Vec::new());
        assert!(problem(&c, Format::Fob).is_some() && problem(&c, Format::Pulses).is_some() && problem(&c, Format::Key).is_some());
        c.protocol = Some("Ford V0".into());
        (c.serial, c.button, c.data, c.data_count_bit) = (signal.serial, signal.button, signal.data, 32);
        let path = dir.join("key.fob");
        save(&c, Format::Fob, &About::default(), &path).unwrap();
        let r = open(&path).unwrap();
        assert_eq!((r.kind.clone(), r.frames.len(), r.frames[0].signal.data, r.frames[0].remote()), (Kind::Key, 1, 0x1234_5678, Some("1234".into())));
        // The protocol's make, where nobody named the car.
        assert_eq!(r.about.unwrap().make, "Ford");
        c.raw_pairs = [(true, 700), (false, 300)].iter().cycle().take(60).map(|&(level, duration_us)| StoredLevelDuration { level, duration_us }).collect();
        save(&c, Format::Fob, &About::default(), &path).unwrap();
        let r = open(&path).unwrap();
        assert!(r.frames.is_empty() && r.kind == Kind::Pulses && r.note.as_deref().is_some_and(|n| n.contains("Ford V0 1234")), "{:?}", r.note);
        std::fs::write(&path, "{}").unwrap();
        assert!(open(&path).unwrap_err().starts_with("It is not a .fob file"));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn names_of_files() {
        let car = About { year: Some(2019), make: "Land Rover".into(), model: "Range/Rover".into(), command: " Lock ".into(), ..About::default() };
        assert_eq!(name(&car, "1A2B"), "2019_Land_Rover_RangeRover_Lock_1A2B");
        assert_eq!(name(&About::default(), "1A2B"), "1A2B");
    }
}
