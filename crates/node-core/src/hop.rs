//! Channel-hop scheduler.
//!
//! Remote ID Wi-Fi beacons are usually on channel 6, but ASTM F3411 allows any 2.4 GHz
//! channel, so the default plan cycles 1 -> 6 -> 11 with a longer dwell on 6. Time is
//! passed in as milliseconds so the scheduler is deterministic and host-testable; the
//! firmware feeds it `embassy_time::Instant::now().as_millis()`.

use heapless::Vec;

/// Max number of entries in a hop plan.
pub const MAX_HOPS: usize = 14;

/// One slot of a hop plan: a channel and how long to stay on it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hop {
    pub channel: u8,
    pub dwell_ms: u32,
}

/// Errors building a [`HopConfig`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HopConfigError {
    Empty,
    TooMany,
    /// 2.4 GHz channels are 1..=14.
    InvalidChannel(u8),
    ZeroDwell,
}

/// A validated hop plan.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct HopConfig {
    hops: Vec<Hop, MAX_HOPS>,
}

impl HopConfig {
    /// Default plan: channel 1 for 100 ms, channel 6 for 300 ms, channel 11 for 100 ms.
    pub fn default_rid() -> Self {
        Self::new(&[
            Hop {
                channel: 1,
                dwell_ms: 100,
            },
            Hop {
                channel: 6,
                dwell_ms: 300,
            },
            Hop {
                channel: 11,
                dwell_ms: 100,
            },
        ])
        .expect("static plan is valid")
    }

    /// Same dwell on every channel.
    pub fn uniform(channels: &[u8], dwell_ms: u32) -> Result<Self, HopConfigError> {
        let mut hops: Vec<Hop, MAX_HOPS> = Vec::new();
        for &channel in channels {
            hops.push(Hop { channel, dwell_ms })
                .map_err(|_| HopConfigError::TooMany)?;
        }
        Self::new(&hops)
    }

    pub fn new(hops: &[Hop]) -> Result<Self, HopConfigError> {
        if hops.is_empty() {
            return Err(HopConfigError::Empty);
        }
        let mut v = Vec::new();
        for h in hops {
            if !(1..=14).contains(&h.channel) {
                return Err(HopConfigError::InvalidChannel(h.channel));
            }
            if h.dwell_ms == 0 {
                return Err(HopConfigError::ZeroDwell);
            }
            v.push(*h).map_err(|_| HopConfigError::TooMany)?;
        }
        Ok(Self { hops: v })
    }

    pub fn hops(&self) -> &[Hop] {
        &self.hops
    }

    /// Length of one full cycle in ms.
    pub fn cycle_ms(&self) -> u64 {
        self.hops.iter().map(|h| u64::from(h.dwell_ms)).sum()
    }
}

/// Deterministic hop scheduler driven by a millisecond clock.
#[derive(Clone, Debug)]
pub struct HopScheduler {
    cfg: HopConfig,
    idx: usize,
    deadline_ms: u64,
}

impl HopScheduler {
    /// Start on the first hop at `now_ms`.
    pub fn new(cfg: HopConfig, now_ms: u64) -> Self {
        let deadline_ms = now_ms + u64::from(cfg.hops[0].dwell_ms);
        Self {
            cfg,
            idx: 0,
            deadline_ms,
        }
    }

    pub fn config(&self) -> &HopConfig {
        &self.cfg
    }

    /// Channel the radio should be on now.
    pub fn current(&self) -> u8 {
        self.cfg.hops[self.idx].channel
    }

    /// When the next switch is due.
    pub fn deadline_ms(&self) -> u64 {
        self.deadline_ms
    }

    /// Advance the schedule to `now_ms`. Returns `Some(channel)` if the radio must be
    /// retuned (the channel changed). If the caller was late by more than one slot, the skipped slots are
    /// skipped (no burst of retunes) and the new slot's dwell starts at the missed
    /// deadline so the cycle does not drift.
    pub fn poll(&mut self, now_ms: u64) -> Option<u8> {
        if now_ms < self.deadline_ms {
            return None;
        }
        let prev_ch = self.current();
        // Bound the catch-up loop to one cycle; beyond that, resynchronise to `now_ms`.
        if now_ms - self.deadline_ms >= self.cfg.cycle_ms() {
            self.idx = (self.idx + 1) % self.cfg.hops.len();
            self.deadline_ms = now_ms + u64::from(self.cfg.hops[self.idx].dwell_ms);
        } else {
            while now_ms >= self.deadline_ms {
                self.idx = (self.idx + 1) % self.cfg.hops.len();
                self.deadline_ms += u64::from(self.cfg.hops[self.idx].dwell_ms);
            }
        }
        let ch = self.current();
        // Consecutive slots on the same channel need no retune.
        (ch != prev_ch).then_some(ch)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_plan_cycles_1_6_11() {
        let mut s = HopScheduler::new(HopConfig::default_rid(), 0);
        assert_eq!(s.current(), 1);
        assert_eq!(s.poll(99), None);
        assert_eq!(s.poll(100), Some(6));
        assert_eq!(s.poll(399), None);
        assert_eq!(s.poll(400), Some(11));
        assert_eq!(s.poll(500), Some(1));
        assert_eq!(s.deadline_ms(), 600);
    }

    #[test]
    fn time_share_matches_dwell() {
        let mut s = HopScheduler::new(HopConfig::default_rid(), 0);
        let mut on = [0u32; 15];
        for t in 0..10_000u64 {
            s.poll(t);
            on[s.current() as usize] += 1;
        }
        assert_eq!(on[1], 2000);
        assert_eq!(on[6], 6000);
        assert_eq!(on[11], 2000);
    }

    #[test]
    fn late_poll_skips_without_drift() {
        let mut s = HopScheduler::new(HopConfig::uniform(&[1, 6, 11], 100).unwrap(), 0);
        // 250 ms late: slots 6 (100..200) and 11 (200..300) -> we are in 11.
        assert_eq!(s.poll(250), Some(11));
        assert_eq!(s.deadline_ms(), 300);
        // Way late (more than a cycle): resync to now.
        assert_eq!(s.poll(10_000), Some(1));
        assert_eq!(s.deadline_ms(), 10_100);
    }

    #[test]
    fn single_channel_never_retunes() {
        let mut s = HopScheduler::new(HopConfig::uniform(&[6], 50).unwrap(), 0);
        for t in 0..1000 {
            assert_eq!(s.poll(t), None);
            assert_eq!(s.current(), 6);
        }
    }

    #[test]
    fn config_validation() {
        assert_eq!(HopConfig::new(&[]), Err(HopConfigError::Empty));
        assert_eq!(
            HopConfig::uniform(&[0], 10),
            Err(HopConfigError::InvalidChannel(0))
        );
        assert_eq!(
            HopConfig::uniform(&[15], 10),
            Err(HopConfigError::InvalidChannel(15))
        );
        assert_eq!(HopConfig::uniform(&[1], 0), Err(HopConfigError::ZeroDwell));
        assert_eq!(
            HopConfig::uniform(&[1; 15], 10),
            Err(HopConfigError::TooMany)
        );
    }
}
