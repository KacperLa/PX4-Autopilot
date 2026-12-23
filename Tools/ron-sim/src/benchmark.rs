//! A finite HIL run with independent transport and scheduled-start deadlines.
use anyhow::{Result, ensure};
use std::time::Duration;

const DEADLINE: Duration = Duration::from_millis(4);
const EPISODES: usize = 6;
const CYCLE_SAMPLES: usize = 4 * 2000 + 2 * 1102;

pub struct Benchmark {
    cycles: usize,
    samples: Vec<u64>,
    scheduled_misses: usize,
    transport_misses: usize,
}

impl Benchmark {
    pub fn new(cycles: usize) -> Result<Self> {
        ensure!(
            (1..=1000).contains(&cycles),
            "expected 1..=1000 six-scenario cycles"
        );
        Ok(Self {
            cycles,
            samples: Vec::with_capacity(cycles * CYCLE_SAMPLES),
            scheduled_misses: 0,
            transport_misses: 0,
        })
    }

    pub fn record(&mut self, rtt: Duration, from_due: Duration) {
        self.samples
            .push(rtt.as_nanos().min(u64::MAX as u128) as u64);
        self.transport_misses += usize::from(rtt > DEADLINE);
        self.scheduled_misses += usize::from(from_due > DEADLINE);
    }

    pub fn complete(&self, episodes: usize) -> bool {
        episodes == self.cycles * EPISODES
    }

    pub fn finish(mut self) -> Result<()> {
        let n = self.samples.len();
        ensure!(
            n == self.cycles * CYCLE_SAMPLES,
            "unexpected sample count {n}"
        );
        self.samples.sort_unstable();
        // Nearest rank, with no rounding before checking the limits.
        let p50 = self.samples[n.div_ceil(2) - 1];
        let p999 = self.samples[(999 * n).div_ceil(1000) - 1];
        let worst = self.samples[n - 1];
        println!(
            "HIL samples={n} p50_ns={p50} p999_ns={p999} worst_ns={worst} transport_misses={} scheduled_misses={}",
            self.transport_misses, self.scheduled_misses
        );
        ensure!(
            p50 < 2_000_000
                && p999 < 3_000_000
                && self.transport_misses == 0
                && self.scheduled_misses == 0,
            "HIL timing budget exceeded"
        );
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn deadlines_are_independent() {
        let mut b = Benchmark::new(1).unwrap();
        b.record(DEADLINE, DEADLINE + Duration::from_nanos(1));
        assert_eq!((b.transport_misses, b.scheduled_misses), (0, 1));
        b.record(
            DEADLINE + Duration::from_nanos(1),
            DEADLINE + Duration::from_nanos(1),
        );
        assert_eq!((b.transport_misses, b.scheduled_misses), (1, 2));
        assert!(b.finish().is_err());
    }
    #[test]
    fn validates_counts_and_tail() {
        assert!(Benchmark::new(0).is_err());
        assert!(Benchmark::new(1001).is_err());
        for (late, pass) in [(10, true), (11, false)] {
            let mut b = Benchmark::new(1).unwrap();
            assert!(!b.complete(5));
            assert!(b.complete(6));
            b.samples.resize(CYCLE_SAMPLES, 1_500_000);
            b.samples[..late].fill(3_000_000);
            assert_eq!(b.finish().is_ok(), pass);
        }
    }
    #[test]
    fn rejects_late_start_even_with_fast_replies() {
        let mut b = Benchmark::new(1).unwrap();
        b.samples.resize(CYCLE_SAMPLES, 1_000_000);
        b.scheduled_misses = 1;
        assert!(b.finish().is_err());
    }
}
