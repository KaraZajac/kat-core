//! A clock laid through the pulses of a signal: how fast it runs, how far each change of level is from its
//! tick, and by how much the receiver made one level longer than the other.

use crate::capture::StoredLevelDuration;

/// A pulse is a whole number of ticks when it is this near to one (in ticks), up to this many of them; up to so
/// many more where nothing else is on the clock, as with short pulses far apart. (Any pause is near to some
/// number of ticks, so a long one says nothing.)
const NEAR: f64 = 0.35;
const MOST: f64 = 8.0;
const FAR: f64 = 16.0;
/// The most skew, in ticks.
const MOST_SKEW: f64 = 0.35;
/// Changes in a row that a clock can be laid through.
const FEW: usize = 6;

/// One change of level.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Edge {
    /// Where it is, from the first pulse (µs), and how much later than its tick.
    pub at_us: f64,
    pub off_us: f64,
    /// The level it changes to.
    pub on: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Clock {
    /// The time between two ticks (µs).
    pub tick_us: f64,
    /// What on pulses are too long by, and off pulses too short (µs; below 0: the other way round).
    pub skew_us: f64,
    /// Every change that belongs to a run of pulses on the clock.
    pub edges: Vec<Edge>,
    /// The share of the pulses that are on it, and how far those are from a whole number of ticks (the root
    /// mean square, in ticks: 0.2 is what random lengths have).
    pub fits: f64,
    pub jitter: f64,
    /// The mean pulse of one tick, by level (µs).
    pub short_on_us: Option<f64>,
    pub short_off_us: Option<f64>,
}

impl Clock {
    /// To choose between clocks by: how well it suits the pulses, one that needs no skew before one that does.
    pub fn score(&self) -> f64 {
        self.fits - 2.0 * self.jitter - 0.3 * self.skew_us.abs() / self.tick_us
    }

    /// How late the changes to a level are, in the mean (µs).
    pub fn late_us(&self, on: bool) -> Option<f64> {
        mean(self.edges.iter().filter(|e| e.on == on).map(|e| e.off_us))
    }
}

fn mean(values: impl Iterator<Item = f64>) -> Option<f64> {
    let (sum, n) = values.fold((0.0, 0usize), |(s, n), v| (s + v, n + 1));
    (n > 0).then(|| sum / n as f64)
}

fn sign(on: bool) -> f64 {
    if on { 1.0 } else { -1.0 }
}

/// How many ticks a pulse lasts, if it is a whole number of them.
fn ticks(p: &StoredLevelDuration, tick: f64, skew: f64, most: f64) -> Option<f64> {
    let x = (f64::from(p.duration_us) - sign(p.level) * skew) / tick;
    let n = x.round();
    ((1.0..=most).contains(&n) && (x - n).abs() <= NEAR).then_some(n)
}

/// Lay a clock of about `guess_us` through `pulses`, of which on ones are about `skew_us` too long. None: too
/// few of them are on it.
pub fn lay(pulses: &[StoredLevelDuration], guess_us: f64, skew_us: f64) -> Option<Clock> {
    if guess_us <= 0.0 {
        return None;
    }
    lay_up_to(MOST, pulses, guess_us, skew_us).or_else(|| lay_up_to(FAR, pulses, guess_us, skew_us))
}

fn lay_up_to(most: f64, pulses: &[StoredLevelDuration], guess_us: f64, skew_us: f64) -> Option<Clock> {
    let ticks = |p: &StoredLevelDuration, tick: f64, skew: f64| ticks(p, tick, skew, most);
    let (mut tick, mut skew) = (guess_us, skew_us);
    // The tick and the skew that suit the pulses' lengths best (least squares), from the guess.
    for _ in 0..4 {
        let (mut nn, mut ns, mut ss, mut nd, mut sd) = (0.0, 0.0, 0.0, 0.0, 0.0);
        for p in pulses {
            let Some(n) = ticks(p, tick, skew) else { continue };
            let (s, d) = (sign(p.level), f64::from(p.duration_us));
            (nn, ns, ss, nd, sd) = (nn + n * n, ns + n * s, ss + 1.0, nd + n * d, sd + s * d);
        }
        let det = nn * ss - ns * ns;
        if det <= 1e-9 {
            break;
        }
        let (t, s) = ((nd * ss - ns * sd) / det, (nn * sd - ns * nd) / det);
        // It must stay the clock that was asked about; and with a skew of half a tick anything fits.
        if !(0.7..1.4).contains(&(t / guess_us)) || s.abs() > MOST_SKEW * t {
            break;
        }
        (tick, skew) = (t, s);
    }

    // The runs of pulses on the clock: each change with its time and its tick, counted from the run's start.
    let mut runs: Vec<Vec<(f64, f64, bool)>> = Vec::new();
    let (mut at, mut on_clock) = (0.0, 0usize);
    let mut open = false;
    for p in pulses {
        let end = at + f64::from(p.duration_us);
        match ticks(p, tick, skew) {
            Some(n) => {
                on_clock += 1;
                if !open {
                    runs.push(vec![(at, 0.0, p.level)]);
                }
                let run = runs.last_mut()?;
                let tick_at = run.last()?.1 + n;
                run.push((end, tick_at, !p.level));
                open = true;
            }
            None => open = false,
        }
        at = end;
    }
    runs.retain(|r| r.len() >= FEW);

    // Over a run the ticks add up, so its length says the clock far better than a pulse does. Changes to either
    // level are counted by themselves: the skew puts them on different sides of the tick.
    let group = |run: &[(f64, f64, bool)], on: bool| {
        let of = || run.iter().filter(move |e| e.2 == on);
        Some((mean(of().map(|e| e.0))?, mean(of().map(|e| e.1))?))
    };
    let (mut tt, mut tn) = (0.0, 0.0);
    for run in &runs {
        for on in [true, false] {
            let Some((t0, n0)) = group(run, on) else { continue };
            for e in run.iter().filter(|e| e.2 == on) {
                (tt, tn) = (tt + (e.0 - t0) * (e.1 - n0), tn + (e.1 - n0).powi(2));
            }
        }
    }
    if tn <= 0.0 {
        return None;
    }
    let tick_us = tt / tn;
    let mut edges = Vec::new();
    for run in &runs {
        let offset = |on: bool| group(run, on).map(|(t, n)| t - n * tick_us);
        let (Some(rise), Some(fall)) = (offset(true), offset(false)) else { continue };
        let zero = (rise + fall) / 2.0;
        edges.extend(run.iter().map(|&(t, n, on)| Edge { at_us: t, off_us: t - zero - n * tick_us, on }));
    }
    let late = |on: bool| mean(edges.iter().filter(|e| e.on == on).map(|e| e.off_us)).unwrap_or(0.0);
    let skew_us = late(false) - late(true);
    let short = |on: bool| mean(pulses.iter().filter(|p| p.level == on && ticks(p, tick, skew) == Some(1.0)).map(|p| f64::from(p.duration_us)));
    let off = pulses.iter().filter_map(|p| {
        let n = ticks(p, tick, skew)?;
        Some(((f64::from(p.duration_us) - sign(p.level) * skew) / tick - n).powi(2))
    });
    let jitter = mean(off).unwrap_or(0.0).sqrt();
    Some(Clock { tick_us, skew_us, fits: on_clock as f64 / pulses.len() as f64, jitter, short_on_us: short(true), short_off_us: short(false), edges })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `bits` in Manchester on a clock of `tick` µs, each change late by up to `jitter` and on pulses `skew`
    /// too long, with a pause of 3.4 ms after the first 16.
    fn sent(bits: usize, tick: f64, skew: f64, jitter: f64) -> Vec<StoredLevelDuration> {
        let mut seed = 7u32;
        let mut noise = move || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            f64::from(seed >> 8) / 16_777_216.0
        };
        let (mut t, mut changes) = (0.0, Vec::<(f64, bool)>::new());
        for i in 0..bits {
            let one = (i * i / 3 + i) % 2 == 0;
            for half in [one, !one] {
                if changes.last().is_none_or(|c| c.1 != half) {
                    changes.push((t, half));
                }
                t += tick;
            }
            if i == 15 {
                if changes.last().is_some_and(|c| c.1) {
                    changes.push((t, false));
                }
                t += 3_400.0;
            }
        }
        changes.push((t, !changes.last().unwrap().1));
        let at: Vec<f64> = changes.iter().map(|(t, on)| t + noise() * jitter + if *on { 0.0 } else { skew }).collect();
        changes.windows(2).zip(at.windows(2)).map(|(c, t)| StoredLevelDuration { level: c[0].1, duration_us: (t[1] - t[0]).round() as u32 }).collect()
    }

    #[test]
    fn the_clock_and_the_skew_come_back() {
        for (tick, skew) in [(250.4, 0.0), (250.4, 38.0), (497.0, -60.0), (65.0, 9.0)] {
            let jitter = tick * 0.08;
            let c = lay(&sent(96, tick, skew, jitter), tick * 1.04, 0.0).unwrap();
            assert!((c.tick_us - tick).abs() < tick * 0.001, "{} for {tick}", c.tick_us);
            assert!((c.skew_us - skew).abs() < 4.0, "{} for {skew}", c.skew_us);
            assert!(c.fits > 0.97 && c.edges.len() > 100, "{} {}", c.fits, c.edges.len());
            // Changes to on are early by half of it, changes to off late by the other half.
            assert!((c.late_us(false).unwrap() - skew / 2.0).abs() < 3.0 && (c.late_us(true).unwrap() + skew / 2.0).abs() < 3.0);
            assert!(c.edges.iter().all(|e| (e.off_us - if e.on { -skew } else { skew } / 2.0).abs() < jitter + 2.0));
            assert!((c.short_on_us.unwrap() - tick - skew).abs() < 4.0 && (c.short_off_us.unwrap() - tick + skew).abs() < 4.0);
        }
    }

    #[test]
    fn noise_has_no_clock() {
        let mut seed = 5u32;
        let noise: Vec<StoredLevelDuration> = (0..400)
            .map(|i| {
                seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                StoredLevelDuration { level: i % 2 == 0, duration_us: 40 + (seed >> 8) % 3_000 }
            })
            .collect();
        assert!(lay(&noise, 250.0, 0.0).is_none_or(|c| c.jitter > 0.18 && c.score() < 0.4));
        assert_eq!(lay(&noise[..3], 250.0, 0.0), None);
        assert_eq!(lay(&noise, 0.0, 0.0), None);
    }
}
