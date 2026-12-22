//! Spectra: an IQ recording's over time ([`spectrogram`]), a radio's as its samples come
//! ([`LiveSpectrum`]), and a burst's carrier up close ([`trace`]).

use std::io::{Read, Seek, SeekFrom};
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};

use crate::capture::{BurstIq, RfModulation};
use crate::radio::dsp::{lowpass_taps, BatchFft, FirDecimator, IqFormat, Nco, C32, FFT_LANES};
use crate::recording::{unreadable, IqInfo};

/// Full scale in the core's samples, which are in units of an 8-bit receiver's steps.
const FULL_SCALE: f64 = 128.0;

/// Power over time and frequency, in dB relative to a full-scale carrier.
#[derive(Debug, Clone, PartialEq)]
pub struct Spectrogram {
    pub columns: usize,
    pub bins: usize,
    /// `columns` runs of `bins` values, the lowest frequency first.
    pub db: Vec<f32>,
    /// The whole band's level in each column.
    pub level_db: Vec<f32>,
}

impl Spectrogram {
    /// The value below which `share` of the picture lies.
    pub fn quantile(&self, share: f32) -> f32 {
        let mut v = self.db.clone();
        if v.is_empty() {
            return 0.0;
        }
        let k = ((v.len() - 1) as f32 * share.clamp(0.0, 1.0)) as usize;
        *v.select_nth_unstable_by(k, f32::total_cmp).1
    }
}

/// Take the constant part out of `x`: the spike a receiver has in the middle of its band.
fn level_off(x: &mut [C32]) {
    let (re, im) = x.iter().fold((0f64, 0f64), |(re, im), c| (re + f64::from(c.re), im + f64::from(c.im)));
    let n = x.len().max(1) as f64;
    let mean = C32::new((re / n) as f32, (im / n) as f32);
    x.iter_mut().for_each(|c| *c -= mean);
}

/// The spectrum of the whole file in at most `columns` steps of time and `bins` of frequency (a power
/// of two), without the receiver's own spike in the middle if there is a `spike`: a recording for a
/// frequency beside its centre has one, and nothing else there. None when `stop` was set.
pub fn spectrogram(path: &Path, info: &IqInfo, columns: usize, bins: usize, spike: bool, stop: &AtomicBool) -> Result<Option<Spectrogram>, String> {
    let mut file = std::fs::File::open(path).map_err(unreadable)?;
    let size = info.format.bytes_per_sample();
    let columns = columns.min((info.samples / bins as u64).max(1) as usize).max(1);
    let mut fft = BatchFft::new(bins);
    // A full-scale carrier in the middle of a bin is 0 dB, and so is full-scale power in the band.
    let lanes = FFT_LANES as f64;
    let carrier = (f64::from(fft.coherent_gain()) * FULL_SCALE).powi(2) * lanes;
    let band = f64::from(fft.noise_gain()) * FULL_SCALE.powi(2) * lanes * bins as f64;
    let mut out = Spectrogram { columns, bins, db: Vec::with_capacity(columns * bins), level_db: Vec::with_capacity(columns) };
    let mut raw = vec![0u8; bins * size];
    let mut samples = Vec::with_capacity(bins * FFT_LANES);
    let mut part = Vec::with_capacity(bins);
    let last = info.samples.saturating_sub(bins as u64);
    for c in 0..columns as u64 {
        if stop.load(Ordering::Relaxed) {
            return Ok(None);
        }
        let from = info.samples * c / columns as u64;
        let to = info.samples * (c + 1) / columns as u64;
        samples.clear();
        let mut starts = [0usize; FFT_LANES];
        for (l, start) in starts.iter_mut().enumerate() {
            let at = (from + (to - from) * l as u64 / FFT_LANES as u64).min(last);
            file.seek(SeekFrom::Start(at * size as u64)).map_err(unreadable)?;
            let mut n = 0;
            while n < raw.len() {
                match file.read(&mut raw[n..]).map_err(unreadable)? {
                    0 => break,
                    k => n += k,
                }
            }
            *start = samples.len();
            part.clear();
            info.format.convert(&raw[..n - n % size], &mut part);
            if spike {
                level_off(&mut part);
            }
            // a file shorter than one transform
            part.resize(bins, Default::default());
            samples.extend_from_slice(&part);
        }
        let mut power = vec![0f32; bins];
        fft.accumulate_power(&samples, starts, &mut power);
        let sum: f64 = power.iter().map(|&p| f64::from(p)).sum();
        out.level_db.push((10.0 * (sum / band).max(1e-14).log10()) as f32);
        out.db.extend((0..bins).map(|k| (10.0 * (f64::from(power[(k + bins / 2) % bins]) / carrier).max(1e-14).log10()) as f32));
    }
    Ok(Some(out))
}

/// What [`LiveSpectrum`] makes of one stretch of samples.
#[derive(Debug, Clone, PartialEq)]
pub struct Row {
    /// The place of its first sample, as counted by whoever gives the samples.
    pub at: u64,
    /// Power by frequency, the lowest first, in dB relative to a full-scale carrier.
    pub db: Vec<f32>,
    /// The whole band's level in dB, and the share of samples at the end of the scale: a signal too
    /// strong for the receiver is cut off there.
    pub level_db: f32,
    pub clipped: f32,
}

/// The spectrum of samples as they come: a [`Row`] for every `step` of them, nothing left out.
pub struct LiveSpectrum {
    fft: BatchFft,
    bins: usize,
    /// Samples a row is made of: a whole number of batches of transforms.
    step: usize,
    samples: Vec<C32>,
    /// The place of `samples[0]`.
    at: u64,
    carrier: f64,
    /// The samples have the receiver's spike in the middle of the band.
    spike: bool,
}

impl LiveSpectrum {
    /// `bins`: a power of two. About `per_second` rows a second at `rate` samples a second. `spike`: as for
    /// [`spectrogram`].
    pub fn new(rate: u32, bins: usize, per_second: f64, spike: bool) -> Self {
        let fft = BatchFft::new(bins);
        let batch = bins * FFT_LANES;
        let step = ((f64::from(rate) / per_second / batch as f64).round() as usize).max(1) * batch;
        let carrier = (f64::from(fft.coherent_gain()) * FULL_SCALE).powi(2);
        Self { fft, bins, step, samples: Vec::new(), at: 0, carrier, spike }
    }

    /// Samples in a row.
    pub fn step(&self) -> usize {
        self.step
    }

    /// Take `bytes`, whose first sample is number `at`; the rows they complete.
    pub fn push(&mut self, bytes: &[u8], format: IqFormat, at: u64) -> Vec<Row> {
        // Samples are missing (the radio was stopped, or retuned): a new start.
        if at != self.at + self.samples.len() as u64 {
            self.samples.clear();
            self.at = at;
        }
        format.convert(bytes, &mut self.samples);
        let mut out = Vec::new();
        let mut from = 0;
        while self.samples.len() - from >= self.step {
            out.push(self.row(from));
            from += self.step;
        }
        self.samples.drain(..from);
        self.at += from as u64;
        out
    }

    fn row(&mut self, from: usize) -> Row {
        let x = &mut self.samples[from..from + self.step];
        // The largest value of 8 bits is one step below full scale.
        let edge = (FULL_SCALE - 1.0) as f32;
        let clipped = x.iter().filter(|c| c.re.abs() >= edge || c.im.abs() >= edge).count();
        if self.spike {
            level_off(x);
        }
        let x = &*x;
        let mut power = vec![0f32; self.bins];
        let batch = self.bins * FFT_LANES;
        for b in x.chunks_exact(batch) {
            self.fft.accumulate_power(b, std::array::from_fn(|l| l * self.bins), &mut power);
        }
        let frames = (self.step / self.bins) as f64;
        let bins = self.bins;
        let db = |k: usize| (10.0 * (f64::from(power[(k + bins / 2) % bins]) / (self.carrier * frames)).max(1e-14).log10()) as f32;
        let sum: f64 = x.iter().map(|c| f64::from(c.norm_sqr())).sum();
        Row {
            at: self.at + from as u64,
            db: (0..bins).map(db).collect(),
            level_db: (10.0 * (sum / x.len() as f64 / FULL_SCALE.powi(2)).max(1e-14).log10()) as f32,
            clipped: clipped as f32 / x.len() as f32,
        }
    }
}

/// A burst's carrier over time: how far its frequency is from where it was looked for (2-FSK, in Hz), or
/// how strong it is (OOK, 0 to 1).
#[derive(Debug, Clone, PartialEq)]
pub struct Trace {
    /// The time between two values (µs); the first is where the burst's raw samples begin.
    pub step_us: f64,
    pub values: Vec<f32>,
}

/// Each value as the mean of the `n` around it.
fn smooth(v: &[f32], n: usize) -> Vec<f32> {
    let mut sum = vec![0f64];
    for x in v {
        sum.push(sum[sum.len() - 1] + f64::from(*x));
    }
    let mean = |i: usize| {
        let (a, b) = (i.saturating_sub(n / 2), (i + n / 2 + 1).min(v.len()));
        ((sum[b] - sum[a]) / (b - a) as f64) as f32
    };
    (0..v.len()).map(mean).collect()
}

/// Follow a carrier near `carrier_hz` through a burst's raw samples, hearing `width_hz` around it: its
/// level for AM, its frequency for everything else. What is quicker than `smooth_us` is evened out, such as
/// the ripple of a signal that was too strong; a third of the shortest pulse keeps every pulse.
pub fn trace(iq: &BurstIq, carrier_hz: f64, width_hz: f64, modulation: RfModulation, smooth_us: f64) -> Option<Trace> {
    let format = IqFormat::from_extension(&iq.format)?;
    let fs = f64::from(iq.sample_rate);
    let mut x = Vec::new();
    format.convert(&iq.samples, &mut x);
    Nco::new(carrier_hz - f64::from(iq.center_frequency), fs).mix(&mut x);
    // Down to four values per width: enough to follow every change it lets through.
    let decim = ((fs / (width_hz * 4.0)) as usize).max(1);
    let out_rate = fs / decim as f64;
    let pass = (width_hz / 2.0).min(0.3 * out_rate);
    let taps = lowpass_taps(fs, pass, (out_rate - pass).min(0.5 * fs).max(pass * 1.3), 50.0);
    let delay = taps.len() / 2 / decim;
    let mut y = Vec::new();
    FirDecimator::new(taps, decim).process(&x, &mut y);
    // The filter's delay taken out: time 0 is the first sample.
    let y = y.get(delay..).filter(|y| y.len() > 4)?;
    // Twice half as long: no corners.
    let even = |v: Vec<f32>| {
        let n = (smooth_us * out_rate / 2e6) as usize;
        if n < 2 { v } else { smooth(&smooth(&v, n), n) }
    };
    let values = match modulation {
        RfModulation::AM => {
            let level = even(y.iter().map(|c| c.norm()).collect());
            let top = level.iter().copied().fold(0f32, f32::max).max(1e-6);
            level.iter().map(|v| v / top).collect()
        }
        _ => {
            let per_cycle = out_rate / std::f64::consts::TAU;
            let raw: Vec<f32> = y.windows(2).map(|w| (f64::from((w[1] * w[0].conj()).arg()) * per_cycle) as f32).collect();
            even(raw.windows(3).map(|w| (w[0] + w[1] + w[2]) / 3.0).collect())
        }
    };
    Some(Trace { step_us: 1e6 / out_rate, values })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::radio::dsp::IqFormat;

    /// A carrier a quarter of the band above the centre, in the second half of the file only.
    #[test]
    fn a_carrier_stands_where_and_when_it_was_sent() {
        let dir = std::env::temp_dir().join(format!("kat-core-spectrum-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("tone_433920000Hz_250000sps.cs8");
        let n = 64_000u64;
        let bytes: Vec<u8> = (0..n)
            .flat_map(|i| {
                let on = if i >= n / 2 { 100.0 } else { 0.0 };
                let a = std::f64::consts::TAU * 0.25 * (i % 4) as f64;
                [(on * a.cos()).round() as i8 as u8, (on * a.sin()).round() as i8 as u8]
            })
            .collect();
        std::fs::write(&path, bytes).unwrap();
        let info = IqInfo { format: IqFormat::from_path(&path).unwrap(), centre_hz: 433_920_000, sample_rate: 250_000, samples: n, centre_stated: true, rate_stated: true };
        let s = spectrogram(&path, &info, 10, 256, false, &AtomicBool::new(false)).unwrap().unwrap();
        let stopped = spectrogram(&path, &info, 10, 256, false, &AtomicBool::new(true)).unwrap();
        std::fs::remove_dir_all(&dir).unwrap();
        assert_eq!((s.columns, s.bins, s.db.len(), s.level_db.len()), (10, 256, 2_560, 10));
        let column = |c: usize| &s.db[c * 256..(c + 1) * 256];
        let peak = (0..256).max_by(|&a, &b| column(8)[a].total_cmp(&column(8)[b])).unwrap();
        assert_eq!(peak, 192);
        // 100 of 128
        assert!((column(8)[192] + 2.1).abs() < 0.3, "{}", column(8)[192]);
        assert!((s.level_db[8] + 2.1).abs() < 0.3, "{}", s.level_db[8]);
        assert!(column(1)[192] < -100.0);
        assert!(s.quantile(1.0) > s.quantile(0.5));
        assert_eq!(stopped, None);
    }

    /// `n` cs8 samples at `rate`: `level` of full scale at `hz(t)` (None: only noise).
    fn cs8(n: usize, rate: f64, level: f64, hz: impl Fn(f64) -> Option<f64>) -> Vec<u8> {
        let (mut phase, mut seed) = (0f64, 1u32);
        let mut noise = move || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            f64::from(seed >> 8) / 16_777_216.0 - 0.5
        };
        (0..n)
            .flat_map(|i| {
                let at = hz(i as f64 / rate);
                phase += at.unwrap_or(0.0) / rate * std::f64::consts::TAU;
                let a = if at.is_some() { level * 128.0 } else { 0.0 };
                [(a * phase.cos() + noise()).round() as i8 as u8, (a * phase.sin() + noise()).round() as i8 as u8]
            })
            .collect()
    }

    #[test]
    fn rows_of_a_live_spectrum() {
        // 1 MS/s: a carrier at +125 kHz, half of full scale, from 100 to 150 ms.
        let rate = 1_000_000u32;
        let bytes = cs8(300_000, f64::from(rate), 0.5, |t| (0.1..0.15).contains(&t).then_some(125_000.0));
        let mut live = LiveSpectrum::new(rate, 1024, 60.0, false);
        assert_eq!(live.step(), 16_384);
        let (mut rows, mut at) = (Vec::new(), 1_000u64);
        // In blocks of any size, as USB transfers come.
        for block in bytes.chunks(2 * 7_001) {
            rows.extend(live.push(block, IqFormat::Cs8, at));
            at += block.len() as u64 / 2;
        }
        assert_eq!(rows.len(), 300_000 / 16_384);
        assert!(rows.iter().enumerate().all(|(i, r)| r.at == 1_000 + i as u64 * 16_384 && r.db.len() == 1024 && r.clipped == 0.0));
        let row = |t: f64| &rows[(t * 1e6 / 16_384.0) as usize];
        let peak = |r: &Row| (0..1024).max_by(|&a, &b| r.db[a].total_cmp(&r.db[b])).unwrap();
        let on = row(0.125);
        // Bin 512 is the middle of the band; one is 977 Hz. Half of full scale is -6 dB.
        assert_eq!(peak(on), 512 + 128);
        assert!((on.db[640] + 6.0).abs() < 0.3 && (on.level_db + 6.0).abs() < 0.3, "{} {}", on.db[640], on.level_db);
        assert!(row(0.05).level_db < -40.0 && row(0.05).db[640] < -60.0);
        // A gap in the samples starts a new row.
        let next = live.push(&bytes[..2 * 20_000], IqFormat::Cs8, 900_000);
        assert_eq!(next.iter().map(|r| r.at).collect::<Vec<_>>(), [900_000]);
    }

    /// What a zero-IF receiver adds of its own in the middle of the band.
    #[test]
    fn the_receivers_spike_is_left_out() {
        let mut bytes = cs8(40_000, 1e6, 0.1, |_| Some(125_000.0));
        bytes.iter_mut().step_by(2).for_each(|re| *re = (*re as i8 + 20) as u8);
        let row = |spike| LiveSpectrum::new(1_000_000, 1024, 60.0, spike).push(&bytes, IqFormat::Cs8, 0).remove(0);
        let (with, without) = (row(false), row(true));
        assert!(with.db[512] > -17.0 && without.db[512] < -50.0, "{} {}", with.db[512], without.db[512]);
        assert!((with.db[640] - without.db[640]).abs() < 0.1 && (without.level_db + 20.0).abs() < 0.5, "{}", without.level_db);
    }

    #[test]
    fn a_signal_beyond_the_scale_is_counted() {
        let bytes = cs8(40_000, 1e6, 0.999, |_| Some(10_000.0));
        let r = &LiveSpectrum::new(1_000_000, 1024, 60.0, false).push(&bytes, IqFormat::Cs8, 0)[0];
        assert!(r.clipped > 0.01 && r.level_db.abs() < 0.2, "{} {}", r.clipped, r.level_db);
    }

    #[test]
    fn a_carrier_followed_through_a_burst() {
        // Two tones, 20 kHz either side of 100 kHz above the centre, changing every 500 µs.
        let rate = 2_000_000u32;
        let tone = |t: f64| if ((t * 2_000.0) as u32).is_multiple_of(2) { 20_000.0 } else { -20_000.0 };
        let burst = |samples| BurstIq { format: "cs8".into(), sample_rate: rate, center_frequency: 433_000_000, samples };
        let iq = burst(cs8(40_000, f64::from(rate), 0.7, |t| Some(100_000.0 + tone(t))));
        let t = trace(&iq, 433_100_000.0, 100_000.0, RfModulation::FM, 0.0).unwrap();
        assert!((t.values.len() as f64 * t.step_us - 20_000.0).abs() < 200.0);
        for (i, v) in t.values.iter().enumerate() {
            let us = i as f64 * t.step_us;
            // Not within 50 µs of a change, nor at the ends.
            if (us + 50.0) % 500.0 > 100.0 && (200.0..19_500.0).contains(&us) {
                assert!((f64::from(*v) - tone(us / 1e6)).abs() < 2_500.0, "{us} µs: {v}");
            }
        }
        // Far too strong: what is over the scale is cut off, which puts a ripple on each tone.
        let over = burst(cs8(40_000, f64::from(rate), 9.0, |t| Some(100_000.0 + tone(t))));
        let off = |smooth_us: f64| {
            let t = trace(&over, 433_100_000.0, 700_000.0, RfModulation::FM, smooth_us).unwrap();
            let steady = |us: f64| (us + 100.0) % 500.0 > 200.0 && (300.0..19_300.0).contains(&us);
            let far = t.values.iter().enumerate().map(|(i, v)| (i as f64 * t.step_us, *v)).filter(|(us, _)| steady(*us));
            far.map(|(us, v)| (f64::from(v) - tone(us / 1e6)).abs()).fold(0.0, f64::max)
        };
        assert!(off(0.0) > 30_000.0 && off(160.0) < 2_500.0, "{} {}", off(0.0), off(160.0));
        // On for 1 ms, off for 1 ms.
        let iq = burst(cs8(40_000, f64::from(rate), 0.7, |t| (((t * 1_000.0) as u32).is_multiple_of(2)).then_some(100_000.0)));
        let t = trace(&iq, 433_100_000.0, 100_000.0, RfModulation::AM, 200.0).unwrap();
        let at = |us: f64| t.values[(us / t.step_us) as usize];
        assert!(at(500.0) > 0.9 && at(1_500.0) < 0.1 && at(2_500.0) > 0.9 && at(3_500.0) < 0.1);
        assert_eq!(trace(&burst(vec![0; 8]), 433_100_000.0, 100_000.0, RfModulation::AM, 0.0), None);
    }
}
