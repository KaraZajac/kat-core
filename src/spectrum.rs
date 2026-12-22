//! An IQ recording's spectrum over time, for a waterfall or a spectrogram lane.

use std::io::{Read, Seek, SeekFrom};
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};

use crate::radio::dsp::{BatchFft, FFT_LANES};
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

/// The spectrum of the whole file in at most `columns` steps of time and `bins` of frequency (a power
/// of two). None when `stop` was set.
pub fn spectrogram(path: &Path, info: &IqInfo, columns: usize, bins: usize, stop: &AtomicBool) -> Result<Option<Spectrogram>, String> {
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
        let s = spectrogram(&path, &info, 10, 256, &AtomicBool::new(false)).unwrap().unwrap();
        let stopped = spectrogram(&path, &info, 10, 256, &AtomicBool::new(true)).unwrap();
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
}
