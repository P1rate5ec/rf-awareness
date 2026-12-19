//! Simulated one-way link: rate limit, drop-tail queue, delay, jitter, seeded loss.

use std::collections::VecDeque;

use serde::{Deserialize, Serialize};

use crate::rng::SplitMix64;

/// Simulated time in integer microseconds since the start of the run.
pub type Micros = i64;

/// Seconds to integer microseconds (rounded, never negative).
#[must_use]
pub fn s_to_us(t_s: f64) -> Micros {
    if t_s.is_finite() && t_s > 0.0 {
        (t_s * 1e6).round() as Micros
    } else {
        0
    }
}

/// Integer microseconds to seconds.
#[must_use]
pub fn us_to_s(t_us: Micros) -> f64 {
    t_us as f64 / 1e6
}

/// Properties of a one-way link at one instant.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LinkParams {
    /// One-way propagation delay, s.
    pub delay_s: f64,
    /// Extra random delay per frame, uniform in `[0, jitter_s)`, s.
    pub jitter_s: f64,
    /// Probability that a frame is lost, independent per frame, 0 to 1.
    pub loss_prob: f64,
    /// Bit error rate. A frame of `n` bytes is also lost with probability
    /// `1 - (1 - ber)^(8 n)` (independent bit errors, any error loses the frame).
    pub bit_error_rate: f64,
    /// Serialisation rate, bit/s. `0` means no rate limit.
    pub rate_bps: f64,
    /// Drop-tail queue capacity in bytes, counting the frame in service. A frame that
    /// arrives at an empty queue is always accepted.
    pub queue_bytes: u64,
    /// Largest frame (IP packet) the link carries, bytes. Larger frames are dropped.
    pub mtu: usize,
    /// `false` drops every frame (outage, no contact).
    pub up: bool,
    /// `false` (default) delivers frames in the order sent even with jitter or a delay
    /// that shrinks over time. `true` lets a later frame overtake an earlier one.
    #[serde(default)]
    pub allow_reorder: bool,
}

impl Default for LinkParams {
    fn default() -> Self {
        Self {
            delay_s: 0.001,
            jitter_s: 0.0,
            loss_prob: 0.0,
            bit_error_rate: 0.0,
            rate_bps: 10e6,
            queue_bytes: 256_000,
            mtu: 1500,
            up: true,
            allow_reorder: false,
        }
    }
}

impl LinkParams {
    /// Probability that a frame of `len_bytes` is lost, from `loss_prob` and
    /// `bit_error_rate` together.
    #[must_use]
    pub fn frame_loss_prob(&self, len_bytes: usize) -> f64 {
        let p = self.loss_prob.clamp(0.0, 1.0);
        let ber = self.bit_error_rate.clamp(0.0, 1.0);
        let ok_bits = (1.0 - ber).powf(8.0 * len_bytes as f64);
        1.0 - (1.0 - p) * ok_bits
    }
}

/// One step of a link schedule: `params` apply from `t_s` until the next step.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LinkStep {
    /// Start of validity, s of simulated time.
    pub t_s: f64,
    /// Link properties from `t_s` on.
    pub params: LinkParams,
}

/// How a link changes over simulated time.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LinkProfile {
    /// Same properties for the whole run.
    Constant(LinkParams),
    /// Piecewise-constant schedule. Steps must be sorted by `t_s`; before the first step
    /// the first step's values apply. An empty schedule is a link that is always down.
    Steps(Vec<LinkStep>),
}

impl LinkProfile {
    /// Link properties at simulated time `t_s`.
    #[must_use]
    pub fn params_at(&self, t_s: f64) -> LinkParams {
        match self {
            Self::Constant(p) => *p,
            Self::Steps(steps) => {
                let mut cur = match steps.first() {
                    Some(s) => s.params,
                    None => {
                        return LinkParams {
                            up: false,
                            ..LinkParams::default()
                        };
                    }
                };
                for s in steps {
                    if s.t_s <= t_s {
                        cur = s.params;
                    } else {
                        break;
                    }
                }
                cur
            }
        }
    }
}

/// Why the link dropped a frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DropReason {
    /// Random loss (`loss_prob` or bit errors).
    Loss,
    /// Drop-tail queue was full.
    QueueFull,
    /// Link was down when the frame was offered or when it would have left the queue.
    LinkDown,
    /// Frame larger than the link MTU.
    Mtu,
}

/// What the link did with an offered frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkVerdict {
    /// The frame arrives at the far end at `arrive_us`.
    Deliver {
        /// Arrival time at the far end.
        arrive_us: Micros,
    },
    /// The frame is dropped at `at_us`.
    Drop {
        /// Time of the drop.
        at_us: Micros,
        /// Cause.
        reason: DropReason,
    },
}

/// Frame counters of one link direction.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct LinkStats {
    /// Frames handed to the link.
    pub offered: u64,
    /// Frames that reach the far end.
    pub delivered: u64,
    /// Frames lost to random loss or bit errors.
    pub dropped_loss: u64,
    /// Frames dropped by the full queue.
    pub dropped_queue: u64,
    /// Frames dropped because the link was down.
    pub dropped_down: u64,
    /// Frames larger than the MTU.
    pub dropped_mtu: u64,
    /// Largest queue depth seen, bytes.
    pub max_queue_bytes: u64,
}

/// One direction of a simulated link.
///
/// A frame is offered at the current simulated time. The link decides at once whether
/// and when it arrives, as a pure function of the offer time, the link properties (a
/// function of time supplied by the caller) and its own seeded random stream. Model:
/// a single FIFO server of rate `rate_bps` in front of a pipe of delay `delay_s`.
#[derive(Debug, Clone)]
pub struct SimLink {
    rng: SplitMix64,
    /// (departure time, length) of frames still in the queue or in service.
    queue: VecDeque<(Micros, u64)>,
    queued_bytes: u64,
    busy_until: Micros,
    last_arrival: Micros,
    stats: LinkStats,
}

impl SimLink {
    /// New idle link with its own random stream.
    #[must_use]
    pub fn new(seed: u64) -> Self {
        Self {
            rng: SplitMix64::new(seed),
            queue: VecDeque::new(),
            queued_bytes: 0,
            busy_until: 0,
            last_arrival: 0,
            stats: LinkStats::default(),
        }
    }

    fn drain(&mut self, now: Micros) {
        while let Some(&(depart, len)) = self.queue.front() {
            if depart <= now {
                self.queued_bytes = self.queued_bytes.saturating_sub(len);
                self.queue.pop_front();
            } else {
                break;
            }
        }
    }

    /// Bytes queued or in service at `now`.
    pub fn queue_depth_bytes(&mut self, now: Micros) -> u64 {
        self.drain(now);
        self.queued_bytes
    }

    /// Counters so far.
    #[must_use]
    pub fn stats(&self) -> LinkStats {
        self.stats
    }

    /// Offer a frame of `len` bytes at time `now`. `params_at` gives the link properties
    /// at a simulated time in seconds; it is sampled at `now` (MTU, queue, rate) and at
    /// the frame's departure from the queue (up, loss, delay, jitter).
    pub fn offer(
        &mut self,
        now: Micros,
        len: usize,
        params_at: &dyn Fn(f64) -> LinkParams,
    ) -> LinkVerdict {
        self.stats.offered += 1;
        // Always draw both numbers so the random stream does not depend on the outcome.
        let u_loss = self.rng.next_f64();
        let u_jitter = self.rng.next_f64();
        let p = params_at(us_to_s(now));
        let drop = |stats: &mut LinkStats, at_us: Micros, reason: DropReason| {
            match reason {
                DropReason::Loss => stats.dropped_loss += 1,
                DropReason::QueueFull => stats.dropped_queue += 1,
                DropReason::LinkDown => stats.dropped_down += 1,
                DropReason::Mtu => stats.dropped_mtu += 1,
            }
            LinkVerdict::Drop { at_us, reason }
        };
        if !p.up {
            return drop(&mut self.stats, now, DropReason::LinkDown);
        }
        if len > p.mtu {
            return drop(&mut self.stats, now, DropReason::Mtu);
        }
        self.drain(now);
        let len64 = len as u64;
        if self.queued_bytes > 0 && self.queued_bytes + len64 > p.queue_bytes {
            return drop(&mut self.stats, now, DropReason::QueueFull);
        }
        let start = now.max(self.busy_until);
        let tx_us = if p.rate_bps > 0.0 && p.rate_bps.is_finite() {
            ((len64 * 8) as f64 * 1e6 / p.rate_bps).ceil() as Micros
        } else {
            0
        };
        let depart = start + tx_us;
        self.busy_until = depart;
        if depart > now {
            self.queue.push_back((depart, len64));
            self.queued_bytes += len64;
            self.stats.max_queue_bytes = self.stats.max_queue_bytes.max(self.queued_bytes);
        }
        let q = if depart > now {
            params_at(us_to_s(depart))
        } else {
            p
        };
        if !q.up {
            return drop(&mut self.stats, depart, DropReason::LinkDown);
        }
        if u_loss < q.frame_loss_prob(len) {
            return drop(&mut self.stats, depart, DropReason::Loss);
        }
        let jitter = s_to_us(u_jitter * q.jitter_s.max(0.0));
        let mut arrive = depart + s_to_us(q.delay_s) + jitter;
        if !q.allow_reorder {
            arrive = arrive.max(self.last_arrival);
        }
        self.last_arrival = self.last_arrival.max(arrive);
        self.stats.delivered += 1;
        LinkVerdict::Deliver { arrive_us: arrive }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn constant(p: LinkParams) -> impl Fn(f64) -> LinkParams {
        move |_| p
    }

    #[test]
    fn serialisation_and_delay_are_exact() {
        // 1500 bytes at 1 Mbit/s is 12 ms; plus 250 ms propagation.
        let p = LinkParams {
            delay_s: 0.25,
            rate_bps: 1e6,
            ..LinkParams::default()
        };
        let mut l = SimLink::new(1);
        let f = constant(p);
        assert_eq!(
            l.offer(0, 1500, &f),
            LinkVerdict::Deliver { arrive_us: 262_000 }
        );
        // Second frame queues behind the first.
        assert_eq!(
            l.offer(0, 1500, &f),
            LinkVerdict::Deliver { arrive_us: 274_000 }
        );
        assert_eq!(l.queue_depth_bytes(0), 3000);
        assert_eq!(l.queue_depth_bytes(12_000), 1500);
        assert_eq!(l.queue_depth_bytes(24_000), 0);
    }

    #[test]
    fn drop_tail_queue() {
        let p = LinkParams {
            rate_bps: 1e6,
            queue_bytes: 3000,
            ..LinkParams::default()
        };
        let mut l = SimLink::new(1);
        let f = constant(p);
        assert!(matches!(l.offer(0, 1500, &f), LinkVerdict::Deliver { .. }));
        assert!(matches!(l.offer(0, 1500, &f), LinkVerdict::Deliver { .. }));
        assert_eq!(
            l.offer(0, 1500, &f),
            LinkVerdict::Drop {
                at_us: 0,
                reason: DropReason::QueueFull
            }
        );
        assert_eq!(l.stats().dropped_queue, 1);
    }

    #[test]
    fn loss_rate_matches_probability() {
        let p = LinkParams {
            loss_prob: 0.1,
            rate_bps: 0.0,
            ..LinkParams::default()
        };
        let mut l = SimLink::new(42);
        let f = constant(p);
        let n = 20_000;
        for i in 0..n {
            l.offer(i, 100, &f);
        }
        let rate = l.stats().dropped_loss as f64 / n as f64;
        // Binomial standard deviation is 0.0021; allow 4 sigma.
        assert!((rate - 0.1).abs() < 0.0085, "loss rate {rate}");
    }

    #[test]
    fn bit_error_rate_to_frame_loss() {
        // 1e-5 BER on 1250 bytes (10^4 bits): 1 - (1 - 1e-5)^10000 = 0.095163 (= 1 - e^-0.1
        // to 5 digits).
        let p = LinkParams {
            bit_error_rate: 1e-5,
            ..LinkParams::default()
        };
        assert!((p.frame_loss_prob(1250) - 0.095_163).abs() < 1e-5);
    }

    #[test]
    fn schedule_outage_and_order() {
        let up = LinkParams {
            rate_bps: 0.0,
            delay_s: 1.0,
            ..LinkParams::default()
        };
        let down = LinkParams { up: false, ..up };
        let fast = LinkParams { delay_s: 0.1, ..up };
        let prof = LinkProfile::Steps(vec![
            LinkStep {
                t_s: 0.0,
                params: up,
            },
            LinkStep {
                t_s: 10.0,
                params: down,
            },
            LinkStep {
                t_s: 20.0,
                params: fast,
            },
        ]);
        let f = |t: f64| prof.params_at(t);
        let mut l = SimLink::new(3);
        assert_eq!(
            l.offer(s_to_us(19.95), 100, &f),
            LinkVerdict::Drop {
                at_us: 19_950_000,
                reason: DropReason::LinkDown
            }
        );
        assert_eq!(
            l.offer(s_to_us(9.5), 100, &f),
            LinkVerdict::Deliver {
                arrive_us: 10_500_000
            }
        );
        let mut l2 = SimLink::new(3);
        // Delay shrinks from 1 s to 0.1 s: without reordering the later frame may not
        // overtake the earlier one.
        let two = |t: f64| if t < 5.0 { up } else { fast };
        assert_eq!(
            l2.offer(4_900_000, 100, &two),
            LinkVerdict::Deliver {
                arrive_us: 5_900_000
            }
        );
        assert_eq!(
            l2.offer(5_000_000, 100, &two),
            LinkVerdict::Deliver {
                arrive_us: 5_900_000
            }
        );
    }
}
