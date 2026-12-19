//! Noise-floor tracking and noise-floor-rise detection (receive-only interference
//! indication; plan 4.2 "Interference / jamming-like detection").
//!
//! - [`NoiseFloorTracker`]: per-bin robust floor = a percentile (default median) of
//!   the last `history` spectrum snapshots (rejects intermittent signals), plus a
//!   long-term baseline = slow EMA of that floor. The pipeline feeds it snapshots that
//!   are themselves a bias-corrected low percentile of short frames.
//! - [`FloorRiseDetector`]: per-band level = percentile across the band's bins of each
//!   PSD (a median ignores signals occupying less than half the band), smoothed with a
//!   short EMA and compared with a slow, rise-frozen baseline. It emits an onset
//!   [`FloorRise`] when the level stays more than `threshold_db` above baseline for
//!   `min_duration_ms`, and an end edge when it falls back.

use rfn_types::{Band, FloorRise};

use crate::band::band_range;
use crate::db_to_cdb;
use crate::spectrum::Psd;

/// Configuration of the per-bin tracker.
#[derive(Clone, Debug, PartialEq)]
pub struct NoiseFloorConfig {
    /// Snapshots kept per bin (window length = history x update interval).
    pub history: usize,
    /// Percentile (0..1) of the history taken as the floor (0.5 = running median).
    pub percentile: f32,
    /// EMA coefficient per update for the long-term baseline.
    pub baseline_alpha: f32,
}

impl Default for NoiseFloorConfig {
    fn default() -> Self {
        // 120 snapshots at the pipeline's default 250 ms interval = 30 s window. The
        // pipeline's snapshots are already low percentiles (bias-corrected), so the
        // history takes their median: "running median of the lowest percentile".
        Self {
            history: 120,
            percentile: 0.5,
            baseline_alpha: 0.01,
        }
    }
}

/// Per-bin noise-floor tracker over dB spectra.
#[derive(Clone, Debug)]
pub struct NoiseFloorTracker {
    cfg: NoiseFloorConfig,
    n: usize,
    hist: Vec<f32>,
    head: usize,
    filled: usize,
    floor: Vec<f32>,
    baseline: Vec<f32>,
    col: Vec<f32>,
}

impl NoiseFloorTracker {
    pub fn new(n_bins: usize, cfg: NoiseFloorConfig) -> Self {
        let h = cfg.history.max(1);
        Self {
            n: n_bins,
            hist: vec![0.0; h * n_bins],
            head: 0,
            filled: 0,
            floor: vec![f32::NAN; n_bins],
            baseline: vec![f32::NAN; n_bins],
            col: Vec::with_capacity(h),
            cfg: NoiseFloorConfig { history: h, ..cfg },
        }
    }

    pub fn n_bins(&self) -> usize {
        self.n
    }
    /// True once at least one snapshot has been taken.
    pub fn is_ready(&self) -> bool {
        self.filled > 0
    }
    /// Number of snapshots currently in the window.
    pub fn snapshots(&self) -> usize {
        self.filled
    }
    /// Current robust per-bin floor (dB). NaN before the first update.
    pub fn floor_db(&self) -> &[f32] {
        &self.floor
    }
    /// Long-term per-bin baseline (dB). NaN before the first update.
    pub fn baseline_db(&self) -> &[f32] {
        &self.baseline
    }

    /// Adds a snapshot (dB per bin) and recomputes floor and baseline.
    pub fn update(&mut self, db: &[f32]) {
        self.update_masked(db, None);
    }

    /// Like [`update`](Self::update) but bins with `exclude[k] == true` (e.g. bins
    /// occupied by a detected signal) contribute their current floor instead of `db`,
    /// so long signals do not drag the floor up.
    pub fn update_masked(&mut self, db: &[f32], exclude: Option<&[bool]>) {
        assert_eq!(db.len(), self.n, "snapshot length must match bins");
        let h = self.cfg.history;
        let row = self.head * self.n;
        for k in 0..self.n {
            let ex = exclude.is_some_and(|m| m[k]) && self.floor[k].is_finite();
            self.hist[row + k] = if ex { self.floor[k] } else { db[k] };
        }
        self.head = (self.head + 1) % h;
        self.filled = (self.filled + 1).min(h);

        let idx = ((self.filled - 1) as f32 * self.cfg.percentile.clamp(0.0, 1.0)).round() as usize;
        let a = self.cfg.baseline_alpha;
        for k in 0..self.n {
            self.col.clear();
            self.col
                .extend((0..self.filled).map(|r| self.hist[r * self.n + k]));
            let (_, v, _) = self.col.select_nth_unstable_by(idx, f32::total_cmp);
            let f = *v;
            self.floor[k] = f;
            let b = &mut self.baseline[k];
            *b = if b.is_finite() { *b + a * (f - *b) } else { f };
        }
    }

    /// Percentile `pct` (0..1) of the current floor across `bins` (a band level).
    pub fn band_floor_db(&self, bins: core::ops::Range<usize>, pct: f32) -> Option<f32> {
        percentile(
            &self.floor[bins.start.min(self.n)..bins.end.min(self.n)],
            pct,
        )
    }

    pub fn reset(&mut self) {
        self.head = 0;
        self.filled = 0;
        self.floor.iter_mut().for_each(|v| *v = f32::NAN);
        self.baseline.iter_mut().for_each(|v| *v = f32::NAN);
    }
}

/// Percentile (0..1, nearest rank) of finite values in `x`. `None` if there are none.
pub fn percentile(x: &[f32], pct: f32) -> Option<f32> {
    let mut v: Vec<f32> = x.iter().copied().filter(|v| v.is_finite()).collect();
    if v.is_empty() {
        return None;
    }
    let idx = ((v.len() - 1) as f32 * pct.clamp(0.0, 1.0)).round() as usize;
    let (_, p, _) = v.select_nth_unstable_by(idx, f32::total_cmp);
    Some(*p)
}

/// Configuration of a [`FloorRiseDetector`] for one band.
#[derive(Clone, Debug, PartialEq)]
pub struct FloorRiseConfig {
    pub band: Band,
    /// Absolute band edges in Hz (only the part inside the tuned span is used).
    pub lo_hz: f64,
    pub hi_hz: f64,
    /// Rise above baseline (dB) that starts a candidate rise ("X dB").
    pub threshold_db: f32,
    /// A rise ends when the level falls below baseline + `release_db` (hysteresis).
    pub release_db: f32,
    /// Rise must persist this long before an onset is emitted ("T ms").
    pub min_duration_ms: u32,
    /// Percentile across the band's bins used as band level. 0.5 means more than half
    /// the band must rise ("Y %" = 50 %).
    pub band_percentile: f32,
    /// Time constant of the short-term level EMA.
    pub short_tau_ms: f32,
    /// Time constant of the long-term baseline EMA.
    pub baseline_tau_s: f32,
    /// Time spent learning the baseline before any detection.
    pub warmup_ms: u32,
    /// Minimum number of band bins inside the span to evaluate at all.
    pub min_bins: usize,
}

impl FloorRiseConfig {
    /// Defaults for an explicit frequency range.
    pub fn new(band: Band, lo_hz: f64, hi_hz: f64) -> Self {
        Self {
            band,
            lo_hz,
            hi_hz,
            threshold_db: 6.0,
            release_db: 3.0,
            min_duration_ms: 1_000,
            band_percentile: 0.5,
            short_tau_ms: 100.0,
            baseline_tau_s: 60.0,
            warmup_ms: 2_000,
            min_bins: 8,
        }
    }

    /// Defaults for a named band (edges from [`crate::band::BAND_EDGES`]). GNSS L1 uses
    /// a lower threshold (3 dB) because any sustained rise there matters.
    pub fn for_band(band: Band) -> Option<Self> {
        let (lo, hi) = band_range(band)?;
        let mut c = Self::new(band, lo, hi);
        if band == Band::GnssL1 {
            c.threshold_db = 3.0;
            c.release_db = 1.5;
        }
        Some(c)
    }
}

/// Edge reported by the detector.
#[derive(Clone, Debug, PartialEq)]
pub enum FloorRiseEdge {
    /// Rise has persisted for `min_duration_ms`; `duration_ms` = time since it began.
    Onset(FloorRise),
    /// Rise ended; `duration_ms` = total duration, `current_cdb` = peak level.
    Ended(FloorRise),
}

impl FloorRiseEdge {
    pub fn floor_rise(&self) -> &FloorRise {
        match self {
            FloorRiseEdge::Onset(f) | FloorRiseEdge::Ended(f) => f,
        }
    }
}

/// Band noise-floor-rise detector. Feed it every PSD of the tuned span.
#[derive(Clone, Debug)]
pub struct FloorRiseDetector {
    cfg: FloorRiseConfig,
    tuning: Option<(u64, u64)>,
    short: Option<f32>,
    baseline: Option<f32>,
    warm_n: u32,
    first_t: Option<u64>,
    last_t: Option<u64>,
    rise_start: Option<u64>,
    rise_peak: f32,
    active: bool,
}

impl FloorRiseDetector {
    pub fn new(cfg: FloorRiseConfig) -> Self {
        Self {
            cfg,
            tuning: None,
            short: None,
            baseline: None,
            warm_n: 0,
            first_t: None,
            last_t: None,
            rise_start: None,
            rise_peak: f32::MIN,
            active: false,
        }
    }

    pub fn config(&self) -> &FloorRiseConfig {
        &self.cfg
    }
    /// Long-term band baseline (dBFS), once learning has started.
    pub fn baseline_db(&self) -> Option<f32> {
        self.baseline
    }
    /// Smoothed current band level (dBFS).
    pub fn level_db(&self) -> Option<f32> {
        self.short
    }
    /// True while an emitted rise is in progress.
    pub fn is_active(&self) -> bool {
        self.active
    }

    pub fn reset(&mut self) {
        *self = Self::new(self.cfg.clone());
    }

    fn rise(&self, current: f32, duration_ns: u64) -> FloorRise {
        FloorRise {
            band: self.cfg.band,
            baseline_cdb: db_to_cdb(self.baseline.unwrap_or(f32::NAN)),
            current_cdb: db_to_cdb(current),
            duration_ms: (duration_ns / 1_000_000).min(u32::MAX as u64) as u32,
        }
    }

    /// Processes one PSD. Returns an edge when a rise starts (after `min_duration_ms`)
    /// or ends.
    pub fn update(&mut self, psd: &Psd) -> Option<FloorRiseEdge> {
        // TODO(phase1): per-tuning baselines so a sweep scheduler can share detectors.
        let tuning = (psd.center_hz, psd.sample_rate.to_bits());
        if self.tuning.is_some_and(|t| t != tuning) {
            self.reset();
        }
        self.tuning = Some(tuning);

        let range = psd.axis().bin_range(self.cfg.lo_hz, self.cfg.hi_hz);
        if range.len() < self.cfg.min_bins {
            return None;
        }
        let level = percentile(&psd.db[range], self.cfg.band_percentile)?;
        let t = psd.t0_ns + psd.duration_ns / 2;
        let dt_s = self
            .last_t
            .map_or(0.0, |l| t.saturating_sub(l) as f32 * 1e-9);
        self.last_t = Some(t);
        let first = *self.first_t.get_or_insert(t);

        let a_short = 1.0 - (-dt_s / (self.cfg.short_tau_ms * 1e-3)).exp();
        let short = match self.short {
            Some(s) => s + a_short * (level - s),
            None => level,
        };
        self.short = Some(short);

        if t.saturating_sub(first) < self.cfg.warmup_ms as u64 * 1_000_000 {
            self.warm_n += 1;
            let b = self.baseline.unwrap_or(level);
            self.baseline = Some(b + (level - b) / self.warm_n as f32);
            return None;
        }
        let baseline = self.baseline.unwrap_or(short);
        let delta = short - baseline;

        match self.rise_start {
            None => {
                if delta > self.cfg.threshold_db {
                    self.rise_start = Some(t);
                    self.rise_peak = short;
                } else {
                    // Baseline only learns while no rise is in progress.
                    let a = 1.0 - (-dt_s / self.cfg.baseline_tau_s).exp();
                    self.baseline = Some(baseline + a * (short - baseline));
                }
                None
            }
            Some(start) => {
                self.rise_peak = self.rise_peak.max(short);
                let dur = t.saturating_sub(start);
                if delta < self.cfg.release_db {
                    let was_active = self.active;
                    self.rise_start = None;
                    self.active = false;
                    was_active.then(|| FloorRiseEdge::Ended(self.rise(self.rise_peak, dur)))
                } else if !self.active && dur >= self.cfg.min_duration_ms as u64 * 1_000_000 {
                    self.active = true;
                    Some(FloorRiseEdge::Onset(self.rise(short, dur)))
                } else {
                    None
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn psd(t_ms: u64, db: Vec<f32>) -> Psd {
        Psd {
            center_hz: 915_000_000,
            sample_rate: 2.4e6,
            t0_ns: t_ms * 1_000_000,
            duration_ns: 10_000_000,
            n_avg: 8,
            db,
        }
    }

    #[test]
    fn tracker_ignores_intermittent_signal() {
        let mut tr = NoiseFloorTracker::new(
            4,
            NoiseFloorConfig {
                history: 10,
                percentile: 0.2,
                baseline_alpha: 0.5,
            },
        );
        for i in 0..10 {
            let sig = if i % 3 == 0 { -40.0 } else { -90.0 };
            tr.update(&[-90.0, sig, -91.0, -89.0]);
        }
        assert_eq!(tr.floor_db()[1], -90.0);
        assert_eq!(tr.snapshots(), 10);
        assert!(tr.baseline_db().iter().all(|b| (*b + 90.0).abs() < 1.5));
        assert_eq!(tr.band_floor_db(0..4, 0.5), Some(-90.0));
    }

    #[test]
    fn tracker_masking_keeps_floor() {
        let mut tr = NoiseFloorTracker::new(
            2,
            NoiseFloorConfig {
                history: 4,
                percentile: 0.5,
                baseline_alpha: 0.1,
            },
        );
        tr.update(&[-90.0, -90.0]);
        for _ in 0..8 {
            tr.update_masked(&[-90.0, -30.0], Some(&[false, true]));
        }
        assert_eq!(tr.floor_db()[1], -90.0);
        for _ in 0..8 {
            tr.update(&[-90.0, -30.0]);
        }
        assert_eq!(tr.floor_db()[1], -30.0);
        tr.reset();
        assert!(!tr.is_ready());
    }

    #[test]
    fn percentile_basics() {
        assert_eq!(percentile(&[], 0.5), None);
        assert_eq!(percentile(&[3.0, 1.0, 2.0], 0.5), Some(2.0));
        assert_eq!(percentile(&[3.0, f32::NAN, 1.0], 0.0), Some(1.0));
    }

    fn run(
        det: &mut FloorRiseDetector,
        from_ms: u64,
        to_ms: u64,
        level: f32,
    ) -> Vec<FloorRiseEdge> {
        let mut out = Vec::new();
        let mut t = from_ms;
        while t < to_ms {
            if let Some(e) = det.update(&psd(t, vec![level; 256])) {
                out.push(e);
            }
            t += 10;
        }
        out
    }

    #[test]
    fn rise_triggers_after_min_duration_and_ends() {
        let cfg = FloorRiseConfig::for_band(Band::Ism900).unwrap();
        let mut det = FloorRiseDetector::new(cfg);
        assert!(run(&mut det, 0, 5_000, -90.0).is_empty());
        // Short rise (500 ms < 1 s): nothing.
        assert!(run(&mut det, 5_000, 5_500, -80.0).is_empty());
        assert!(run(&mut det, 5_500, 8_000, -90.0).is_empty());
        let ev = run(&mut det, 8_000, 10_000, -80.0);
        assert_eq!(ev.len(), 1);
        match &ev[0] {
            FloorRiseEdge::Onset(f) => {
                assert_eq!(f.band, Band::Ism900);
                assert!((f.baseline_cdb + 900).abs() <= 5, "{f:?}");
                assert!(f.current_cdb > -830);
                assert!(f.duration_ms >= 1_000 && f.duration_ms < 1_200);
            }
            e => panic!("unexpected {e:?}"),
        }
        assert!(det.is_active());
        let ev = run(&mut det, 10_000, 11_000, -90.0);
        assert!(matches!(&ev[..], [FloorRiseEdge::Ended(f)] if f.duration_ms >= 1_900));
        // Baseline was frozen during the rise.
        assert!((det.baseline_db().unwrap() + 90.0).abs() < 0.5);
    }

    #[test]
    fn band_outside_span_is_ignored() {
        let cfg = FloorRiseConfig::for_band(Band::GnssL1).unwrap();
        assert_eq!(cfg.threshold_db, 3.0);
        let mut det = FloorRiseDetector::new(cfg);
        assert!(run(&mut det, 0, 10_000, -50.0).is_empty());
        assert!(det.baseline_db().is_none());
    }
}
