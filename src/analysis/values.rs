//! Where in a remote's frames the numbers stand that a decoder reports: its own number, the button, the counter. Found by
//! comparing: the bits that say in every press what the decoder says of it.

/// Bits that say a number.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Place {
    pub first: usize,
    pub bits: usize,
    /// They are the other way round, or the last one is the highest.
    pub inverted: bool,
    pub reversed: bool,
}

/// Chance would find a place that says as much once in 2 to the power of this.
const SURE: f64 = 9.0;
/// The most presses that say something new of it.
const PRESSES: usize = 16;

impl Place {
    /// The number that stands there.
    pub fn read(&self, frame: &[bool]) -> Option<u32> {
        let bits = frame.get(self.first..self.first + self.bits)?;
        let bit = |i: usize| bits[if self.reversed { self.bits - 1 - i } else { i }] != self.inverted;
        Some((0..self.bits).fold(0, |v, i| v << 1 | u32::from(bit(i))))
    }
}

/// The places that say `values`, the number of each of `frames`, in all of them. They do not overlap; the surest is the
/// first. Nothing is found where chance could do the same.
pub fn find(frames: &[Vec<bool>], values: &[u32]) -> Vec<Place> {
    // Each frame once.
    let mut all: Vec<(&Vec<bool>, u32)> = frames.iter().zip(values.iter().copied()).collect();
    let Some(long) = all.first().map(|f| f.0.len()) else { return Vec::new() };
    all.retain(|f| f.0.len() == long);
    all.sort();
    all.dedup();
    all.truncate(PRESSES);
    let need = all.iter().map(|f| 32 - f.1.leading_zeros() as usize).max().unwrap_or(0).max(1);
    // Zeros in front belong to it where they make it whole half bytes.
    let mut widths: Vec<usize> = (1..=8).map(|n| n * 4).filter(|w| *w >= need && *w < need + 4).chain([need]).collect();
    widths.dedup();
    let mut found: Vec<(f64, Place)> = Vec::new();
    for w in widths.into_iter().filter(|w| *w <= long) {
        let tried = ((long - w + 1) as f64 * 4.0).log2();
        for (inverted, reversed) in [(false, false), (true, false), (false, true), (true, true)] {
            for first in 0..=long - w {
                let place = Place { first, bits: w, inverted, reversed };
                if !all.iter().all(|(f, v)| place.read(f) == Some(*v)) {
                    continue;
                }
                // A bit that is the same in all of them says one bit; one that changes, as many as there are presses.
                let says = |c: usize| if all.iter().any(|(f, _)| f[c] != all[0].0[c]) { all.len() as f64 } else { 1.0 };
                let evidence = (first..first + w).map(says).sum::<f64>() - tried;
                if evidence >= SURE {
                    found.push((evidence, place));
                }
            }
        }
    }
    // Written the usual way first, among those that are as sure.
    found.sort_by(|(a, p), (b, q)| b.min(40.0).total_cmp(&a.min(40.0)).then((p.inverted, p.reversed, p.first).cmp(&(q.inverted, q.reversed, q.first))));
    let mut out: Vec<Place> = Vec::new();
    for (_, p) in found {
        if out.iter().all(|o| p.first + p.bits <= o.first || o.first + o.bits <= p.first) {
            out.push(p);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bits(v: u128, n: usize) -> Vec<bool> {
        (0..n).rev().map(|i| v >> i & 1 == 1).collect()
    }

    /// Frames of a number, a button, a counter, and something that changes without a pattern.
    fn frames(count: u32, id: u32) -> (Vec<Vec<bool>>, Vec<(u32, u32, u32)>) {
        let mut x = 0x9E37_79B9_7F4A_7C15u64;
        (0..count)
            .map(|i| {
                x = x.wrapping_mul(0x5851_F42D_4C95_7F2D).wrapping_add(0x1405_7B7E_F767_814F);
                let (button, counter) = ([1, 2, 4][(i % 3) as usize], 0x2F9 + i);
                let v = 0xAAu128 << 72 | u128::from(id) << 44 | u128::from(button) << 40 | u128::from(counter) << 24 | u128::from(x >> 40);
                (bits(v, 80), (id, button, counter))
            })
            .unzip()
    }

    #[test]
    fn numbers_are_found_where_they_stand() {
        let (f, v) = frames(9, 0x9BC_4E51);
        let place = |first, bits| Place { first, bits, inverted: false, reversed: false };
        assert_eq!(find(&f, &v.iter().map(|v| v.0).collect::<Vec<_>>()), [place(8, 28)]);
        assert_eq!(find(&f, &v.iter().map(|v| v.1).collect::<Vec<_>>()), [place(36, 4)]);
        // Of the counter's zeros in front as many as make half bytes.
        let counters: Vec<u32> = v.iter().map(|v| v.2).collect();
        assert_eq!(find(&f, &counters), [place(44, 12)]);
        assert_eq!(place(44, 12).read(&f[2]), Some(0x2FB));
        // Turned over and turned round.
        for (inverted, reversed) in [(true, false), (false, true), (true, true)] {
            let other: Vec<Vec<bool>> = f.iter().map(|f| {
                let mut f = f.clone();
                if reversed { f[44..56].reverse() }
                if inverted { f[44..56].iter_mut().for_each(|b| *b = !*b) }
                f
            }).collect();
            assert_eq!(find(&other, &counters), [Place { inverted, reversed, ..place(44, 12) }]);
        }
        // A number that is there twice is found twice.
        let twice: Vec<Vec<bool>> = f.iter().map(|f| f.iter().copied().chain(f[44..56].iter().map(|b| !b)).collect()).collect();
        assert_eq!(find(&twice, &counters), [place(44, 12), Place { inverted: true, ..place(80, 12) }]);
    }

    /// One press tells where a long number is, and not where a button is; a number that is not in the frame is not found.
    #[test]
    fn what_chance_can_do_is_not_found() {
        let (f, v) = frames(1, 0x9BC_4E51);
        assert_eq!(find(&f, &[v[0].0]).len(), 1);
        assert!(find(&f, &[v[0].1]).is_empty() && find(&f, &[v[0].2]).is_empty() && find(&[], &[]).is_empty());
        let (f, _) = frames(12, 0x9BC_4E51);
        let mut wrong = 0;
        for seed in 0..200u32 {
            let values: Vec<u32> = (0..12).map(|i| (seed.wrapping_mul(0x9E37_79B9) ^ i) & 0xFFF).collect();
            wrong += find(&f, &values).len();
        }
        assert_eq!(wrong, 0);
    }
}
