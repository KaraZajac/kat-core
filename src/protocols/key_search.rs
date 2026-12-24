//! What a long key search runs on, for its progress line, and how it finds out which engine is the
//! faster one here: the HiTag2 Hell search ([`super::hitag2_hell::BruteForceControl`]) and the KeeLoq
//! magic-serial one ([`super::keeloq_bf::Control`]). The GPU is used with the cargo feature `gpu`;
//! the CPU is always there to take over.

use std::time::Duration;

/// The CPU (no GPU, a range too small for it, or a build without one).
pub const ENGINE_CPU: u8 = 0;
/// The GPU is coming up (adapter, kernel compile, first dispatch).
pub const ENGINE_GPU_STARTING: u8 = 1;
/// The GPU.
pub const ENGINE_GPU: u8 = 2;
/// The CPU, after the GPU stopped answering (it is set aside until KAT exits): the CPU goes on from
/// where the GPU got to.
pub const ENGINE_CPU_GPU_STALLED: u8 = 3;
/// The CPU, after the GPU failed partway (a device error, or a hit the CPU did not confirm): the
/// CPU goes on from where the GPU got to (from the start after an unconfirmed hit).
pub const ENGINE_CPU_GPU_FAILED: u8 = 4;
/// The CPU, timed on the first candidates before the GPU goes on from there ([`Timing`]).
pub const ENGINE_CPU_TIMED: u8 = 5;
/// The CPU, the faster of the two here: the GPU, timed after it, left it the rest ([`Timing`]).
pub const ENGINE_CPU_FASTER: u8 = 6;

/// How a search finds out which engine is the faster one on this machine. The GPU is not always: a
/// Snapdragon 8 Gen 3's needs three times as long as its CPU for a HiTag2 key (KAT-Mobile #15), a
/// laptop's Intel UHD 630 twice as long as its CPU for a HiTag2 key and 2.5 times for a KeeLoq one.
/// So the CPU takes the first candidates, and the GPU goes on from there and gives the rest back
/// when it is seen to be clearly the slower one ([`cpu_is_faster`]). Both search while they are
/// timed, so no candidate is tried twice and a wrong first choice costs seconds.
#[derive(Clone, Copy, Debug)]
pub struct Timing {
    /// How long each engine is timed.
    pub each: Duration,
    /// How long the GPU's dispatches may take to grow to their size before its time starts anyway.
    pub settle: Duration,
}

/// How many times faster than the GPU the CPU has to be to take the search from it. Not just
/// faster: its first seconds are its best (a phone or laptop slows down as it gets warm), and a
/// search on the GPU leaves the CPU to everything else.
const CPU_LEAD: f64 = 1.25;

/// Whether the CPU should do the rest of a search, from the candidates a second each has tried.
pub fn cpu_is_faster(cpu: f64, gpu: f64) -> bool {
    cpu > gpu * CPU_LEAD
}

/// The candidates a second each engine tried when a search timed it ([`Timing`]), for its progress
/// line and bug reports.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Rates {
    pub cpu: Option<f64>,
    pub gpu: Option<f64>,
}

/// What a GPU's sweep is timed against: the CPU's rate, and how to time it.
#[derive(Clone, Copy, Debug)]
pub struct Rival {
    pub rate: f64,
    pub timing: Timing,
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The choice on what was measured, and on two engines about as fast as each other: those stay
    /// on the GPU.
    #[test]
    fn the_faster_engine_is_chosen() {
        let measured = [
            ("HiTag2, Snapdragon 8 Gen 3 and its Adreno 750 (KAT-Mobile #15)", 171.0, 50.0, true),
            ("HiTag2, an i9 and its Intel UHD 630", 220.0, 108.0, true),
            ("HiTag2, the i9 and a Radeon (Navi 14)", 220.0, 1589.0, false),
            ("KeeLoq, the i9 and its Intel UHD 630", 488e6, 196e6, true),
            ("KeeLoq, the i9 and the Radeon", 488e6, 2193e6, false),
            ("as fast", 100.0, 100.0, false),
            ("a little faster", 120.0, 100.0, false),
            ("clearly faster", 130.0, 100.0, true),
            ("a CPU that got through nothing in its time", 0.0, 0.1, false),
        ];
        for (what, cpu, gpu, faster) in measured {
            assert_eq!(cpu_is_faster(cpu, gpu), faster, "{what}");
        }
    }
}
