//! Receive-side glue shared by the HackRF callback, the RTL-SDR thread and IQ files.
//!
//! - [`burst_captures`]: a pipeline [`Burst`] → one `Capture` per demodulated path (AM / FM), with
//!   its on-air time in the receive session ([`new_session`]).
//! - [`LiveShared`]: what the app (through a controller) shares with a running receiver: home and
//!   current frequency, RSSI, the IQ recorder, the hop plan and hop requests, gain-change notices.
//! - [`LiveRx`]: per-receiver processing (pipeline + hopper): feeds buffers, emits captures, asks the
//!   device thread for retunes, and is told when a retune took effect.
//!
//! Offset tuning: live receivers put the LO [`tuning_offset`] (fs/8, 250 kHz at 2 MS/s) below the
//! target, so the DC spike / LO leakage of HackRF and RTL-SDR is 250 kHz from it (the pipeline's
//! detector leaves the LO bins out and searches the rest of the band); captures always carry the
//! target frequency, bursts the carrier's measured offset from it.

use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::mpsc::Sender;
use std::sync::{Arc, Mutex};

use crate::RadioEvent;
use crate::capture::{Capture, OnAir, RfMeasurement, RfModulation, StoredLevelDuration};

use super::demodulator::LevelDuration;
use super::dsp::IqFormat;
use super::hopper::{HopPlan, Hopper};
use super::pipeline::{Burst, RxPipeline};
use super::recorder::{Recorder, RecordingStatus, RecordingSummary};

/// Where the target sits above the LO for live RX (fs/8: well inside the HackRF's 1.75 MHz baseband
/// filter, 250 kHz from the DC spike at 2 MS/s; fobs are found from −1.15 to +0.65 MHz around it).
pub fn tuning_offset(sample_rate: u32) -> f64 {
    sample_rate as f64 / 8.0
}

/// LO (centre) frequency for a target with offset tuning.
pub fn lo_for(target: u32, sample_rate: u32) -> u32 {
    (target as f64 - tuning_offset(sample_rate)).round().max(0.0) as u32
}

/// What a live receiver at `sample_rate` hears around its target, in Hz from it (low, high): the
/// detector's band with the target fs/8 above the LO, −1.14 to +0.64 MHz at 2 MS/s. So `:freq 433`
/// (433.000 MHz) does not hear a fob on 433.92 MHz.
pub fn heard_range(sample_rate: u32) -> (f64, f64) {
    RxPipeline::new(sample_rate, tuning_offset(sample_rate), 0).search_range_hz()
}

fn stored(pairs: &[LevelDuration]) -> Vec<StoredLevelDuration> {
    pairs.iter().map(|p| StoredLevelDuration { level: p.level, duration_us: p.duration_us }).collect()
}

/// A new receive session (one RX run, one IQ file): captures' on-air times compare within one.
pub fn new_session() -> u64 {
    static NEXT: AtomicU64 = AtomicU64::new(1);
    NEXT.fetch_add(1, Ordering::Relaxed)
}

/// One capture per path the burst carries (AM first), tagged with the burst's frequency and its
/// on-air time in `session`, whose samples come at `sample_rate`.
pub fn burst_captures(b: &Burst, session: u64, sample_rate: f64) -> Vec<Capture> {
    let start_us = (b.start_sample as f64 * 1e6 / sample_rate) as u64;
    // What the pipeline measured of the burst, for the "Analyze" report of each of its captures.
    let measured = RfMeasurement {
        offset_hz: b.offset_hz,
        snr_db: b.snr_db,
        deviation_hz: b.deviation_hz,
        burst_us: b.duration_us,
        both_paths: b.am.is_some() && b.fm.is_some(),
    }
    .checked();
    let mut out = Vec::new();
    for (pairs, rf, lead_us) in [(&b.am, RfModulation::AM, b.am_lead_us), (&b.fm, RfModulation::FM, b.fm_lead_us)] {
        if let Some(p) = pairs {
            let mut capture = Capture::from_pairs_with_rf(0, b.frequency, stored(p), Some(rf));
            let length: u64 = p.iter().map(|x| u64::from(x.duration_us)).sum();
            capture.on_air = Some(OnAir { session, start_us, end_us: start_us + length, signal_us: start_us + u64::from(lead_us) });
            capture.measured = measured;
            // The burst's raw IQ, so the exact signal is kept with the capture (saved in the .fob).
            capture.iq = b.iq.clone();
            out.push(capture);
        }
    }
    out
}

/// Raw samples on their way into a receiver's processing, for a program that draws their spectrum
/// ([`LiveShared::set_tap`]).
pub struct Samples<'a> {
    pub bytes: &'a [u8],
    pub format: IqFormat,
    pub sample_rate: u32,
    /// The middle of the band they hold (where the radio is tuned), and the frequency asked for.
    pub centre_hz: u32,
    pub target_hz: u32,
    /// The receive session ([`new_session`]) and the place of the first sample in it: the clock of the
    /// captures' on-air times.
    pub session: u64,
    pub at: u64,
}

/// Called with every buffer, in the processing thread: it has to be quick (the samples of about 60 ms
/// come at once), but nothing is lost while it works.
pub type Tap = Box<dyn FnMut(&Samples) + Send>;

/// State shared between a controller (app thread) and its receive thread(s).
pub struct LiveShared {
    pub receiving: Arc<AtomicBool>,
    pub rssi: Arc<AtomicU32>,
    /// Frequency set by the user (`:freq`); hopping returns here when switched off.
    pub home: AtomicU32,
    /// Frequency being received right now (follows hops).
    pub target: AtomicU32,
    /// Position of `target` in the hop list (UI).
    pub hop_index: AtomicU32,
    pub recorder: Mutex<Option<Recorder>>,
    /// Summary of a recording that ended because RX stopped (picked up by the app).
    pub ended_recording: Mutex<Option<RecordingSummary>>,
    pub hop_plan: Mutex<Option<HopPlan>>,
    /// Bumped whenever `hop_plan` changes.
    pub hop_generation: AtomicU32,
    /// Receive processing → device thread: retune to this target (0 = none).
    pub hop_request: AtomicU32,
    /// Device thread → processing: the last retune failed.
    pub hop_failed: AtomicBool,
    /// App → processing: hold the current hop frequency for this many dwells (after a decode).
    pub hop_pause_dwells: AtomicU32,
    /// App/controller → processing: gains changed, re-learn the noise floor.
    pub floor_reset: AtomicBool,
    tap: Mutex<Option<Tap>>,
}

impl LiveShared {
    pub fn new(receiving: Arc<AtomicBool>, rssi: Arc<AtomicU32>, frequency: u32) -> Self {
        Self {
            receiving,
            rssi,
            home: AtomicU32::new(frequency),
            target: AtomicU32::new(frequency),
            hop_index: AtomicU32::new(0),
            recorder: Mutex::new(None),
            ended_recording: Mutex::new(None),
            hop_plan: Mutex::new(None),
            hop_generation: AtomicU32::new(0),
            hop_request: AtomicU32::new(0),
            hop_failed: AtomicBool::new(false),
            hop_pause_dwells: AtomicU32::new(0),
            floor_reset: AtomicBool::new(false),
            tap: Mutex::new(None),
        }
    }

    /// Have every buffer of samples shown to `tap` (None: no longer).
    pub fn set_tap(&self, tap: Option<Tap>) {
        *self.tap.lock().unwrap_or_else(|e| e.into_inner()) = tap;
    }

    /// Install or clear the hop plan (takes effect in the receive thread).
    pub fn set_hop_plan(&self, plan: Option<HopPlan>) {
        // GUI gain sliders resend the tuning. Keep elapsed dwell and decode pause
        // when the frequencies and dwell are unchanged.
        let mut current = self.hop_plan.lock().unwrap_or_else(|e| e.into_inner());
        if *current == plan {
            return;
        }
        *current = plan;
        self.hop_generation.fetch_add(1, Ordering::SeqCst);
    }

    pub fn hop_plan(&self) -> Option<HopPlan> {
        self.hop_plan.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }

    /// A receive run starts: forget what the last one still asked for. Its processing went on for a
    /// moment after the radio stopped, and a hop it asked for then retuned the next run (and the
    /// first 0.2 s of a recording started with it) to that frequency.
    pub fn begin_run(&self) {
        self.hop_request.store(0, Ordering::SeqCst);
        self.hop_failed.store(false, Ordering::SeqCst);
    }

    /// Frequency a receiver should start on: the first hop frequency when hopping, else home.
    pub fn start_frequency(&self) -> u32 {
        match self.hop_plan.lock().unwrap_or_else(|e| e.into_inner()).as_ref() {
            Some(p) if !p.frequencies.is_empty() => p.frequencies[0],
            _ => self.home.load(Ordering::SeqCst),
        }
    }

    /// Start recording to `path` (fails if one is already running). The file is created before
    /// the lock is taken, so the receive thread never waits on the file system.
    pub fn start_recording(&self, path: std::path::PathBuf) -> anyhow::Result<()> {
        if self.recorder.lock().unwrap_or_else(|e| e.into_inner()).is_some() {
            anyhow::bail!("already recording");
        }
        let new = Recorder::start(path)?;
        let mut rec = self.recorder.lock().unwrap_or_else(|e| e.into_inner());
        if rec.is_some() {
            anyhow::bail!("already recording");
        }
        *rec = Some(new);
        Ok(())
    }

    pub fn stop_recording(&self) -> Option<RecordingSummary> {
        let rec = self.recorder.lock().unwrap_or_else(|e| e.into_inner()).take();
        rec.map(Recorder::stop)
    }

    /// Stop a recording because RX stopped; the app picks the summary up later.
    pub fn end_recording_with_rx(&self) {
        if let Some(sum) = self.stop_recording() {
            *self.ended_recording.lock().unwrap_or_else(|e| e.into_inner()) = Some(sum);
        }
    }

    pub fn recording_status(&self) -> Option<RecordingStatus> {
        self.recorder.lock().unwrap_or_else(|e| e.into_inner()).as_ref().map(Recorder::status)
    }

    /// Hand the raw buffer to the recorder, if one is running. Never waits on the disk: the lock
    /// is only ever held for a status read or an install/remove, and `push` doesn't block.
    pub fn record(&self, bytes: &[u8]) {
        let rec = self.recorder.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(r) = rec.as_ref() {
            r.push(bytes);
        }
    }
}

/// Samples per hop-decision step (~16 ms at 2 MS/s).
const STEP_SAMPLES: usize = 32_768;

/// Per-receiver processing: pipeline + hopper.
pub struct LiveRx {
    pub pipeline: RxPipeline,
    /// Where the target lies in the samples, from their middle.
    offset_hz: f64,
    hopper: Option<Hopper>,
    hop_gen: u32,
    /// A retune back to the home frequency was requested and hasn't taken effect yet.
    homing: bool,
    format: IqFormat,
    sample_rate: u32,
    events: Sender<RadioEvent>,
    /// This receive run ([new_session]).
    session: u64,
    /// Samples processed so far, as the pipeline counts them: without the ones dropped after a
    /// retune, of which this many are still to come.
    heard: u64,
    blank: u64,
}

impl LiveRx {
    /// Processing for a device delivering `format` at `sample_rate`, tuned (with offset) to `target`.
    pub fn new(sample_rate: u32, format: IqFormat, target: u32, events: Sender<RadioEvent>) -> Self {
        Self::at_offset(sample_rate, tuning_offset(sample_rate), format, target, events)
    }

    /// The same for samples with `target` at `offset_hz` from their middle: a recording that is played.
    /// With 0 nothing is taken for the spike a receiver has there.
    pub fn at_offset(sample_rate: u32, offset_hz: f64, format: IqFormat, target: u32, events: Sender<RadioEvent>) -> Self {
        Self {
            pipeline: RxPipeline::new(sample_rate, offset_hz, target),
            offset_hz,
            hopper: None,
            hop_gen: u32::MAX,
            homing: false,
            format,
            sample_rate,
            events,
            session: new_session(),
            heard: 0,
            blank: 0,
        }
    }

    /// Show the samples of `bytes` that count to the tap.
    fn show(&mut self, bytes: &[u8], shared: &LiveShared) {
        let bps = self.format.bytes_per_sample();
        let n = (bytes.len() / bps) as u64;
        let skip = self.blank.min(n);
        self.blank -= skip;
        let target = self.pipeline.frequency();
        if let Some(tap) = shared.tap.lock().unwrap_or_else(|e| e.into_inner()).as_mut() {
            if skip < n {
                tap(&Samples {
                    bytes: &bytes[skip as usize * bps..n as usize * bps],
                    format: self.format,
                    sample_rate: self.sample_rate,
                    centre_hz: (f64::from(target) - self.offset_hz).round().max(0.0) as u32,
                    target_hz: target,
                    session: self.session,
                    at: self.heard,
                });
            }
        }
        self.heard += n - skip;
    }

    fn emit(&self, bursts: Vec<Burst>) {
        for b in bursts {
            tracing::debug!(
                "burst at {} Hz: {:.1} ms, SNR {:.1} dB, offset {:.1} kHz, dev {:?}, AM {} FM {}",
                b.frequency,
                b.duration_us as f64 / 1e3,
                b.snr_db,
                b.offset_hz / 1e3,
                b.deviation_hz,
                b.am.as_ref().map_or(0, |p| p.len()),
                b.fm.as_ref().map_or(0, |p| p.len())
            );
            for cap in burst_captures(&b, self.session, f64::from(self.sample_rate)) {
                let _ = self.events.send(RadioEvent::SignalCaptured(cap));
            }
        }
    }

    /// Pick up hop-plan changes, pause requests, failed retunes and gain changes.
    fn sync_control(&mut self, shared: &LiveShared) {
        let gen = shared.hop_generation.load(Ordering::SeqCst);
        if gen != self.hop_gen {
            self.hop_gen = gen;
            let current = self.pipeline.frequency();
            match shared.hop_plan() {
                Some(plan) if plan.frequencies.len() > 1 => {
                    let fs = self.sample_rate as f64;
                    match plan.frequencies.iter().position(|&f| f == current) {
                        Some(i) => {
                            shared.hop_index.store(i as u32, Ordering::SeqCst);
                            self.hopper = Some(Hopper::new(plan, fs, i));
                        }
                        None => {
                            // Not on the list: go to its first frequency now.
                            let mut h = Hopper::new(plan.clone(), fs, plan.frequencies.len() - 1);
                            if let Some(next) = h.advance(u64::MAX / 4, false) {
                                shared.hop_request.store(next, Ordering::SeqCst);
                            }
                            self.hopper = Some(h);
                        }
                    }
                }
                _ => self.hopper = None,
            }
        }
        if shared.hop_failed.swap(false, Ordering::SeqCst) {
            if let Some(h) = self.hopper.as_mut() {
                h.cancel();
            }
            self.homing = false;
        }
        // Not hopping: make sure we end up on the home frequency (also when hopping was switched
        // off while a hop retune was still on its way).
        if self.hopper.is_none() && !self.homing {
            let home = shared.home.load(Ordering::SeqCst);
            if home != self.pipeline.frequency() {
                shared.hop_request.store(home, Ordering::SeqCst);
                self.homing = true;
            }
        }
        let pause = shared.hop_pause_dwells.swap(0, Ordering::SeqCst);
        if pause > 0 {
            if let Some(h) = self.hopper.as_mut() {
                h.pause_dwells(pause as u64);
            }
        }
        if shared.floor_reset.swap(false, Ordering::SeqCst) {
            self.pipeline.reset_floor();
        }
    }

    /// Process a buffer received on the current frequency.
    pub fn process(&mut self, bytes: &[u8], shared: &LiveShared) {
        self.sync_control(shared);
        self.show(bytes, shared);
        let bps = self.format.bytes_per_sample();
        for chunk in bytes.chunks(STEP_SAMPLES * bps) {
            let bursts = self.pipeline.process(chunk, self.format);
            self.emit(bursts);
            if let Some(h) = self.hopper.as_mut() {
                if let Some(next) = h.advance((chunk.len() / bps) as u64, self.pipeline.busy()) {
                    shared.hop_request.store(next, Ordering::SeqCst);
                }
            }
        }
        shared.rssi.store(self.pipeline.take_rssi().to_bits(), Ordering::Relaxed);
    }

    /// The device now delivers `target` (after a retune): drop `blank` settling samples.
    pub fn retuned(&mut self, target: u32, blank: u64, shared: &LiveShared) {
        let bursts = self.pipeline.retune(target, self.offset_hz, blank);
        self.blank = blank;
        self.emit(bursts);
        self.homing = false;
        if let Some(h) = self.hopper.as_mut() {
            h.hopped(target);
            if let Some(i) = h.plan().frequencies.iter().position(|&f| f == target) {
                shared.hop_index.store(i as u32, Ordering::SeqCst);
            }
        }
        shared.target.store(target, Ordering::SeqCst);
    }

    /// Close any open burst (receiver stopping).
    pub fn finish(&mut self) {
        let bursts = self.pipeline.flush();
        self.emit(bursts);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offset_tuning_numbers() {
        assert_eq!(tuning_offset(2_000_000), 250_000.0);
        assert_eq!(lo_for(433_920_000, 2_000_000), 433_670_000);
        assert_eq!(lo_for(433_920_000, 2_048_000), 433_664_000);
        // What docs/radio.md gives as "1.15 MHz below to 0.65 MHz above the target".
        assert_eq!(heard_range(2_000_000), (-1_140_625.0, 640_625.0));
    }

    /// `n` bytes of near-silence (tiny noise), cs8.
    fn quiet(n: usize) -> Vec<u8> {
        let mut x = 0x2545_F491_4F6C_DD1Du64;
        (0..n)
            .map(|_| {
                x ^= x << 13;
                x ^= x >> 7;
                x ^= x << 17;
                ((x >> 61) as i8 - 4) as u8
            })
            .collect()
    }

    /// Hop plan → retune requests → `retuned` → bursts tagged with the frequency they were heard on.
    #[test]
    fn hopping_requests_retunes_and_tags_bursts() {
        let (tx, rx) = std::sync::mpsc::channel();
        let shared = LiveShared::new(Arc::new(AtomicBool::new(true)), Arc::new(AtomicU32::new(0)), 433_920_000);
        let mut live = LiveRx::new(2_000_000, IqFormat::Cs8, 433_920_000, tx);
        shared.set_hop_plan(Some(HopPlan::new(vec![433_920_000, 868_350_000], 50)));
        // 60 ms of near-silence → one hop request to 868.35 after the 50 ms dwell.
        let quiet = quiet(240_000);
        live.process(&quiet, &shared);
        assert_eq!(shared.hop_request.swap(0, Ordering::SeqCst), 868_350_000);
        live.retuned(868_350_000, 2_000, &shared);
        assert_eq!(shared.target.load(Ordering::SeqCst), 868_350_000);
        assert_eq!(shared.hop_index.load(Ordering::SeqCst), 1);
        // Switching hopping off asks to go home, once.
        shared.set_hop_plan(None);
        live.process(&quiet[..1000], &shared);
        assert_eq!(shared.hop_request.swap(0, Ordering::SeqCst), 433_920_000);
        live.process(&quiet[..1000], &shared);
        assert_eq!(shared.hop_request.load(Ordering::SeqCst), 0, "no repeated request while it is on its way");
        // A hop retune that lands after hopping was switched off still ends at home.
        live.retuned(868_350_000, 0, &shared);
        live.process(&quiet[..1000], &shared);
        assert_eq!(shared.hop_request.swap(0, Ordering::SeqCst), 433_920_000);
        live.retuned(433_920_000, 0, &shared);
        live.process(&quiet[..1000], &shared);
        assert_eq!(shared.hop_request.load(Ordering::SeqCst), 0);
        assert!(rx.try_recv().is_err(), "no captures from silence");
    }

    #[test]
    fn resending_the_plan_preserves_dwell_and_pause() {
        let (tx, _rx) = std::sync::mpsc::channel();
        let (a, b) = (315_000_000, 433_920_000);
        let shared = LiveShared::new(Arc::new(AtomicBool::new(true)), Arc::new(AtomicU32::new(0)), a);
        let mut live = LiveRx::new(2_000_000, IqFormat::Cs8, a, tx);
        let plan = HopPlan::new(vec![a, b], 100);
        let buf = quiet(200_000); // 50 ms of CS8
        // A slider sends the same plan more often than the dwell expires.
        for expected in [0, b] {
            shared.set_hop_plan(Some(plan.clone()));
            live.process(&buf, &shared);
            assert_eq!(shared.hop_request.swap(0, Ordering::SeqCst), expected);
        }
        live.retuned(b, 0, &shared);
        shared.hop_pause_dwells.store(2, Ordering::SeqCst);
        for expected in [0, 0, 0, a] {
            shared.set_hop_plan(Some(plan.clone()));
            live.process(&buf, &shared);
            assert_eq!(shared.hop_request.swap(0, Ordering::SeqCst), expected);
        }
    }

    /// A retune asked for under the previous hop plan that lands after a new one was installed (a
    /// `:hop` while hopping) leaves the hopper where the radio is, and hopping goes on. The hopper
    /// used to count that retune as its own next hop, then ask for the frequency the radio was
    /// already on: the RTL-SDR and SoapySDR readers report a retune only when the frequency tag
    /// changes, so it waited for it forever and hopping stopped.
    #[test]
    fn a_retune_asked_for_under_the_previous_plan_does_not_stop_hopping() {
        let (tx, _rx) = std::sync::mpsc::channel();
        let shared = LiveShared::new(Arc::new(AtomicBool::new(true)), Arc::new(AtomicU32::new(0)), 315_000_000);
        let mut live = LiveRx::new(2_000_000, IqFormat::Cs8, 315_000_000, tx);
        let plan = HopPlan::new(vec![315_000_000, 433_920_000], 50);
        shared.set_hop_plan(Some(plan.clone()));
        let quiet = quiet(240_000); // 60 ms: one dwell
        live.process(&quiet, &shared);
        let asked = shared.hop_request.swap(0, Ordering::SeqCst);
        assert_eq!(asked, 433_920_000);
        // Change the dwell before the radio has retuned. The next buffer is still from 315 MHz.
        shared.set_hop_plan(Some(HopPlan::new(plan.frequencies, 55)));
        live.process(&quiet[..1000], &shared);
        // The radio then retunes to 433.92 MHz. From here on, the RTL-SDR reader's loop.
        let (mut tag, mut current) = (asked, 315_000_000);
        let mut visits = Vec::new();
        for _ in 0..12 {
            if tag != current {
                live.retuned(tag, 0, &shared);
                current = tag;
                visits.push(current);
            }
            live.process(&quiet, &shared);
            let req = shared.hop_request.swap(0, Ordering::SeqCst);
            if req != 0 {
                tag = req;
            }
        }
        assert!(visits.len() >= 10, "hopping stopped: {visits:?}");
        assert!(visits.windows(2).all(|w| w[0] != w[1]), "{visits:?}");
    }

    /// The tap gets every sample that counts, once and in order, on the clock of the captures' on-air
    /// times: without the ones dropped after a retune, and with the frequency they were heard on.
    #[test]
    fn the_tap_sees_each_sample_on_the_captures_clock() {
        let (tx, _rx) = std::sync::mpsc::channel();
        let shared = LiveShared::new(Arc::new(AtomicBool::new(true)), Arc::new(AtomicU32::new(0)), 433_920_000);
        let seen = Arc::new(Mutex::new(Vec::new()));
        let to = seen.clone();
        shared.set_tap(Some(Box::new(move |s| {
            let first = s.bytes.chunks_exact(2).next().map(|b| b[0]);
            to.lock().unwrap().push((s.at, s.bytes.len() / 2, s.centre_hz, s.target_hz, first));
        })));
        let mut live = LiveRx::new(2_000_000, IqFormat::Cs8, 433_920_000, tx);
        let block = |v: u8| vec![v; 2 * 5_000];
        live.process(&block(1), &shared);
        live.process(&block(2), &shared);
        live.retuned(315_000_000, 7_000, &shared);
        shared.home.store(315_000_000, Ordering::SeqCst);
        live.process(&block(3), &shared); // dropped whole
        live.process(&block(4), &shared); // its first 2000 samples dropped
        live.process(&block(5), &shared);
        shared.set_tap(None);
        live.process(&block(6), &shared);
        let (a, b) = (433_670_000, 314_750_000);
        assert_eq!(
            *seen.lock().unwrap(),
            [
                (0, 5_000, a, 433_920_000, Some(1)),
                (5_000, 5_000, a, 433_920_000, Some(2)),
                (10_000, 3_000, b, 315_000_000, Some(4)),
                (13_000, 5_000, b, 315_000_000, Some(5)),
            ]
        );
    }

    /// What a radio hears grows into the recording the same samples open to as a file.
    #[test]
    fn a_live_recording_is_what_the_file_opens_to() {
        use kat_core::recording::{open, LiveRecording};
        let sub = std::path::Path::new("../IMPORTS/ford/2016_ford_escape_rs2_l2_u2_t2_p2.sub");
        if !sub.exists() {
            eprintln!("Skip: {} not found", sub.display());
            return;
        }
        // The first two presses, a carrier 40 kHz above the target, with a little noise.
        let presses = open(sub).unwrap();
        let end = presses.presses[1].end_us + 150_000;
        let (rate, target) = (2_000_000u32, 433_920_000u32);
        let mut seed = 7u32;
        let mut noise = || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 30) as f32 - 1.5
        };
        let table: Vec<(f32, f32)> = (0..200).map(|i| (i as f32 / 200.0 * std::f32::consts::TAU).sin_cos()).collect();
        let mut bytes = Vec::new();
        // The target is 250 kHz above the middle of the band, the carrier 290 kHz: 29 turns in 200 samples.
        for i in 0..(end * 2) as usize {
            let on = presses.pulses[presses.pulse_at(i as u64 / 2).unwrap()].level;
            let (sin, cos) = table[(i * 29) % 200];
            let a = if on { 60.0 } else { 0.0 };
            bytes.push((a * cos + noise()).round() as i8 as u8);
            bytes.push((a * sin + noise()).round() as i8 as u8);
        }
        let dir = std::env::temp_dir().join(format!("kat-radio-live-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("kat_433670000Hz_2000000sps_rx433920000Hz.cs8");
        std::fs::write(&path, &bytes).unwrap();
        let file = open(&path).unwrap();
        std::fs::remove_dir_all(&dir).unwrap();

        let (tx, rx) = std::sync::mpsc::channel();
        let shared = LiveShared::new(Arc::new(AtomicBool::new(true)), Arc::new(AtomicU32::new(0)), target);
        let mut radio = LiveRx::new(rate, IqFormat::Cs8, target, tx);
        let mut live = LiveRecording::new("Live", target);
        for block in bytes.chunks(262_144) {
            radio.process(block, &shared);
        }
        radio.finish();
        for event in rx.try_iter() {
            if let RadioEvent::SignalCaptured(c) = event {
                live.hear(c, 0, None);
            }
        }
        let live = live.recording();
        let frames = |r: &kat_core::recording::Recording| {
            r.frames.iter().map(|f| (f.protocol.clone(), f.signal.data, f.start_us, f.end_us)).collect::<Vec<_>>()
        };
        assert!(file.frames.len() >= 6 && file.presses.len() == 2, "{} frames", file.frames.len());
        assert_eq!(frames(live), frames(&file));
        assert_eq!(live.presses, file.presses);
        assert_eq!(live.bursts.iter().map(|b| (b.start_us, b.frame)).collect::<Vec<_>>(), file.bursts.iter().map(|b| (b.start_us, b.frame)).collect::<Vec<_>>());
        assert!(live.bursts.iter().all(|b| b.carrier_hz.unwrap().abs_diff(target + 40_000) < 2_000));
    }

    #[test]
    fn live_shared_recovers_from_poisoned_locks() {
        let shared = Arc::new(LiveShared::new(Arc::new(AtomicBool::new(false)), Arc::new(AtomicU32::new(0)), 433_920_000));
        let s = shared.clone();
        let _ = std::thread::spawn(move || {
            let _g1 = s.hop_plan.lock().unwrap();
            let _g2 = s.recorder.lock().unwrap();
            let _g3 = s.ended_recording.lock().unwrap();
            panic!("poison LiveShared mutexes");
        })
        .join();
        assert!(shared.hop_plan.is_poisoned());
        assert_eq!(shared.start_frequency(), 433_920_000);
        shared.set_hop_plan(Some(HopPlan::new(vec![315_000_000, 433_920_000], 50)));
        assert_eq!(shared.start_frequency(), 315_000_000);
        assert!(shared.hop_plan().is_some());
        assert!(shared.recording_status().is_none());
        shared.record(&[0u8; 8]);
        assert!(shared.stop_recording().is_none());
        shared.end_recording_with_rx();
    }
}
