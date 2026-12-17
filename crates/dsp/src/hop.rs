//! Hop-pattern estimation over a sliding window of bursts.
//!
//! Bursts are grouped into a "family" around a reference burst (similar bandwidth and
//! duration, as in "bursts with matching bandwidth/duration recurring across
//! channels"). Over that family the estimator reports distinct channels, dwell time,
//! hop rate, burst rate, duty cycle and inter-burst interval statistics, and decides
//! hopping yes/no: at least `min_channels` distinct centre frequencies and at least
//! `min_change_frac` of consecutive bursts changing channel.
//!
//! TODO(phase1): several fixed emitters with similar bursts on different channels can
//! look like one hopper; add sequence regularity / timing-gap checks.

use std::collections::VecDeque;

use crate::burst::Burst;

/// The parts of a burst the estimator needs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BurstSummary {
    pub start_ns: u64,
    pub end_ns: u64,
    pub center_hz: f64,
    pub bandwidth_hz: f64,
}

impl From<&Burst> for BurstSummary {
    fn from(b: &Burst) -> Self {
        Self {
            start_ns: b.start_ns,
            end_ns: b.end_ns,
            center_hz: b.center_hz,
            bandwidth_hz: b.bandwidth_hz,
        }
    }
}

impl BurstSummary {
    fn duration_ns(&self) -> u64 {
        self.end_ns.saturating_sub(self.start_ns)
    }
}

/// Hop estimator configuration.
#[derive(Clone, Debug, PartialEq)]
pub struct HopConfig {
    /// Look-back window.
    pub window_ns: u64,
    /// Minimum channel separation (Hz); the effective tolerance is
    /// `max(channel_tol_hz, 0.5 * median bandwidth)`.
    pub channel_tol_hz: f64,
    /// Distinct channels needed to call it hopping.
    pub min_channels: usize,
    /// Fraction of consecutive bursts that must change channel.
    pub min_change_frac: f32,
    /// Bursts needed before hopping can be declared.
    pub min_bursts: usize,
    /// Family membership: bandwidth within this ratio of the reference.
    pub bw_ratio: f64,
    /// Family membership: duration within this ratio of the reference.
    pub dur_ratio: f64,
    /// Hard cap on remembered bursts.
    pub max_bursts: usize,
}

impl Default for HopConfig {
    fn default() -> Self {
        Self {
            window_ns: 1_000_000_000,
            channel_tol_hz: 10_000.0,
            min_channels: 3,
            min_change_frac: 0.5,
            min_bursts: 4,
            bw_ratio: 2.0,
            dur_ratio: 3.0,
            max_bursts: 4096,
        }
    }
}

/// Statistics over a burst family.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct HopStats {
    /// Bursts in the family within the window (including the reference).
    pub n_bursts: usize,
    /// Time from first start to last end (s).
    pub span_s: f64,
    /// Bursts per second ((n-1) / first-to-last start time; 0 if n < 2).
    pub burst_rate_hz: f64,
    /// Sum of durations / span.
    pub duty_cycle: f64,
    /// Mean and coefficient of variation of start-to-start intervals (s).
    pub ibi_mean_s: f64,
    pub ibi_cv: f64,
    /// Distinct centre frequencies.
    pub distinct_channels: usize,
    /// Channel changes per second.
    pub hop_rate_hz: f64,
    /// Fraction of consecutive bursts that changed channel.
    pub change_frac: f64,
    /// Max - min centre frequency (Hz).
    pub freq_span_hz: f64,
    /// Median burst duration (s).
    pub dwell_s: f64,
    pub hopping: bool,
}

/// Estimate statistics over a set of bursts (assumed one family). Order-independent.
pub fn estimate(bursts: &[BurstSummary], cfg: &HopConfig) -> HopStats {
    let mut v: Vec<BurstSummary> = bursts.to_vec();
    v.sort_by_key(|b| b.start_ns);
    let n = v.len();
    if n == 0 {
        return HopStats::default();
    }
    let mut durs: Vec<f64> = v.iter().map(|b| b.duration_ns() as f64 * 1e-9).collect();
    durs.sort_by(f64::total_cmp);
    let dwell_s = durs[n / 2];
    let mut bws: Vec<f64> = v.iter().map(|b| b.bandwidth_hz).collect();
    bws.sort_by(f64::total_cmp);
    let tol = cfg.channel_tol_hz.max(0.5 * bws[n / 2]);

    // Channel clustering: sort centres, split where the gap exceeds `tol`.
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&a, &b| v[a].center_hz.total_cmp(&v[b].center_hz));
    let mut chan = vec![0usize; n];
    let mut c = 0;
    for w in 1..n {
        if v[order[w]].center_hz - v[order[w - 1]].center_hz > tol {
            c += 1;
        }
        chan[order[w]] = c;
    }
    let distinct = c + 1;
    let freq_span_hz = v[order[n - 1]].center_hz - v[order[0]].center_hz;

    let first = v[0].start_ns;
    let last_start = v[n - 1].start_ns;
    let last_end = v.iter().map(|b| b.end_ns).max().unwrap_or(first);
    let span_s = last_end.saturating_sub(first) as f64 * 1e-9;
    let start_span_s = last_start.saturating_sub(first) as f64 * 1e-9;
    let changes = chan.windows(2).filter(|w| w[0] != w[1]).count();
    let change_frac = if n > 1 {
        changes as f64 / (n - 1) as f64
    } else {
        0.0
    };
    let ibis: Vec<f64> = v
        .windows(2)
        .map(|w| (w[1].start_ns - w[0].start_ns) as f64 * 1e-9)
        .collect();
    let (ibi_mean_s, ibi_cv) = if ibis.is_empty() {
        (0.0, 0.0)
    } else {
        let m = ibis.iter().sum::<f64>() / ibis.len() as f64;
        let var = ibis.iter().map(|x| (x - m) * (x - m)).sum::<f64>() / ibis.len() as f64;
        (m, if m > 0.0 { var.sqrt() / m } else { 0.0 })
    };
    let total_dur: f64 = durs.iter().sum();
    HopStats {
        n_bursts: n,
        span_s,
        burst_rate_hz: if start_span_s > 0.0 {
            (n - 1) as f64 / start_span_s
        } else {
            0.0
        },
        duty_cycle: if span_s > 0.0 {
            (total_dur / span_s).min(1.0)
        } else {
            1.0
        },
        ibi_mean_s,
        ibi_cv,
        distinct_channels: distinct,
        hop_rate_hz: if start_span_s > 0.0 {
            changes as f64 / start_span_s
        } else {
            0.0
        },
        change_frac,
        freq_span_hz,
        dwell_s,
        hopping: n >= cfg.min_bursts
            && distinct >= cfg.min_channels
            && change_frac >= cfg.min_change_frac as f64,
    }
}

/// Sliding-window hop estimator.
#[derive(Clone, Debug, Default)]
pub struct HopEstimator {
    pub cfg: HopConfig,
    recent: VecDeque<BurstSummary>,
}

impl HopEstimator {
    pub fn new(cfg: HopConfig) -> Self {
        Self {
            cfg,
            recent: VecDeque::new(),
        }
    }

    /// Bursts currently remembered.
    pub fn len(&self) -> usize {
        self.recent.len()
    }
    pub fn is_empty(&self) -> bool {
        self.recent.is_empty()
    }
    pub fn clear(&mut self) {
        self.recent.clear();
    }

    /// Remembers a burst and drops those older than the window (relative to it).
    pub fn push(&mut self, b: BurstSummary) {
        let cutoff = b.end_ns.saturating_sub(self.cfg.window_ns);
        self.recent.push_back(b);
        while self.recent.front().is_some_and(|f| f.end_ns < cutoff)
            || self.recent.len() > self.cfg.max_bursts
        {
            self.recent.pop_front();
        }
    }

    /// Statistics of the family of `reference` among remembered bursts in its window.
    pub fn stats_for(&self, reference: &BurstSummary) -> HopStats {
        let cutoff = reference.end_ns.saturating_sub(self.cfg.window_ns);
        let rd = reference.duration_ns().max(1) as f64;
        let rb = reference.bandwidth_hz.max(1.0);
        let within = |x: f64, r: f64, ratio: f64| x <= r * ratio && x * ratio >= r;
        let fam: Vec<BurstSummary> = self
            .recent
            .iter()
            .filter(|b| b.end_ns >= cutoff && b.start_ns <= reference.end_ns)
            .filter(|b| {
                within(b.bandwidth_hz.max(1.0), rb, self.cfg.bw_ratio)
                    && within(b.duration_ns().max(1) as f64, rd, self.cfg.dur_ratio)
            })
            .copied()
            .collect();
        estimate(&fam, &self.cfg)
    }

    /// Pushes a burst and returns its family statistics.
    pub fn observe(&mut self, b: &Burst) -> HopStats {
        let s = BurstSummary::from(b);
        self.push(s);
        self.stats_for(&s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn b(start_ms: u64, dur_ms: u64, f: f64, bw: f64) -> BurstSummary {
        BurstSummary {
            start_ns: start_ms * 1_000_000,
            end_ns: (start_ms + dur_ms) * 1_000_000,
            center_hz: f,
            bandwidth_hz: bw,
        }
    }

    #[test]
    fn hopping_sequence() {
        let chans = [915.1e6, 915.5e6, 914.7e6, 915.9e6, 914.3e6];
        let v: Vec<_> = (0..20)
            .map(|i| b(i * 5, 4, chans[(i as usize * 3) % 5], 100e3))
            .collect();
        let s = estimate(&v, &HopConfig::default());
        assert!(s.hopping);
        assert_eq!(s.distinct_channels, 5);
        assert!((s.burst_rate_hz - 200.0).abs() < 1.0);
        assert!((s.hop_rate_hz - 200.0).abs() < 1.0);
        assert!((s.dwell_s - 0.004).abs() < 1e-9);
        assert!(s.ibi_cv < 1e-9);
        assert!((s.duty_cycle - 0.8).abs() < 0.02);
    }

    #[test]
    fn fixed_channel_is_not_hopping() {
        let v: Vec<_> = (0..20)
            .map(|i| b(i * 7, 2, 2437e6 + (i % 2) as f64 * 1e3, 1e6))
            .collect();
        let s = estimate(&v, &HopConfig::default());
        assert!(!s.hopping);
        assert_eq!(s.distinct_channels, 1);
        assert_eq!(s.hop_rate_hz, 0.0);
    }

    #[test]
    fn estimator_window_and_family() {
        let mut h = HopEstimator::new(HopConfig {
            window_ns: 100_000_000,
            ..Default::default()
        });
        for i in 0..50 {
            h.push(b(i * 10, 3, 915e6 + (i % 4) as f64 * 300e3, 100e3));
        }
        // Unrelated wideband long burst does not join the family.
        let wide = b(495, 50, 915e6, 10e6);
        h.push(wide);
        assert!(h.len() < 20);
        let s = h.stats_for(&b(490, 3, 915.3e6, 100e3));
        assert!(s.hopping);
        assert!(s.n_bursts <= 11);
        let sw = h.stats_for(&wide);
        assert_eq!(sw.n_bursts, 1);
        assert!(!sw.hopping);
        assert_eq!(estimate(&[], &HopConfig::default()), HopStats::default());
    }
}
