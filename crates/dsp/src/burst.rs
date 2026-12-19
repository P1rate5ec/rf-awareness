//! Burst segmentation: splits channel energy into bursts in time.
//!
//! Input is a stream of short-time power spectra (a few averaged FFT frames each) and
//! a per-bin noise floor. Per bin, energy above the floor is gated with hysteresis
//! (`on_db` to switch on, stays on while above `off_db`); active bins are grouped into
//! clusters per frame, and clusters are linked across frames by frequency overlap.
//! A burst ends when its cluster is missing for more than `hang_frames` frames, and is
//! reported if it lasted at least `min_frames` frames. Long signals are cut into
//! `max_duration_ns` segments so continuous emitters are still reported.
//!
//! Output per burst: start/end time, centre frequency (excess-power centroid),
//! occupied bandwidth (99 % of excess power), peak in-band power, in-band SNR, the mean
//! power profile across its bins and the kurtosis of its per-frame power. No samples.

use crate::cfar::clusters;
use crate::spectrum::FreqAxis;
use crate::{db_to_lin, lin_to_db};

/// Burst segmenter configuration.
#[derive(Clone, Debug, PartialEq)]
pub struct BurstConfig {
    /// A bin switches on when it exceeds the floor by this much (dB).
    pub on_db: f32,
    /// An on bin stays on while it exceeds the floor by this much (dB).
    pub off_db: f32,
    /// Minimum cluster width in bins (rejects single-bin noise spikes).
    pub min_bins: usize,
    /// Active bins separated by up to this many inactive bins form one cluster.
    pub merge_gap_bins: usize,
    /// Minimum number of frames for a burst to be reported (minimum duration).
    pub min_frames: u32,
    /// Frames a burst may be missing before it is closed.
    pub hang_frames: u32,
    /// Bursts longer than this are emitted in segments (`truncated` / `continued`).
    pub max_duration_ns: u64,
    /// Fraction of excess power defining occupied bandwidth.
    pub obw_fraction: f32,
    /// Bursts whose measured in-band SNR is below this are dropped (rejects short
    /// noise blips that crossed `on_db` in a frame or two).
    pub min_snr_db: f32,
}

impl Default for BurstConfig {
    fn default() -> Self {
        Self {
            on_db: 6.0,
            off_db: 3.0,
            min_bins: 2,
            merge_gap_bins: 2,
            min_frames: 2,
            hang_frames: 1,
            max_duration_ns: 1_000_000_000,
            obw_fraction: 0.99,
            min_snr_db: 6.0,
        }
    }
}

/// One detected burst (metadata only).
#[derive(Clone, Debug, PartialEq)]
pub struct Burst {
    pub start_ns: u64,
    pub end_ns: u64,
    /// Excess-power centroid (absolute Hz).
    pub center_hz: f64,
    /// Occupied band edges (absolute Hz, outer bin edges).
    pub lo_hz: f64,
    pub hi_hz: f64,
    /// Occupied bandwidth (Hz).
    pub bandwidth_hz: f64,
    /// Peak per-frame in-band power (dBFS, integrated over the burst's bins).
    pub peak_dbfs: f32,
    /// In-band SNR estimate over the occupied bandwidth (dB).
    pub snr_db: f32,
    /// Number of frames the burst was seen in.
    pub frames: u32,
    /// Shifted-bin range of `profile_db` / `floor_db` (inclusive).
    pub lo_bin: usize,
    pub hi_bin: usize,
    pub bin_hz: f64,
    /// Mean power per bin over the burst (dBFS per bin), `lo_bin..=hi_bin`.
    pub profile_db: Vec<f32>,
    /// Mean noise floor per bin, same range.
    pub floor_db: Vec<f32>,
    /// Excess kurtosis of per-frame in-band power (0 if undefined).
    pub temporal_kurtosis: f32,
    /// Cut at `max_duration_ns`; the emission continues in a later segment.
    pub truncated: bool,
    /// Continues a previously truncated segment.
    pub continued: bool,
}

impl Burst {
    pub fn duration_ns(&self) -> u64 {
        self.end_ns.saturating_sub(self.start_ns)
    }
    pub fn duration_s(&self) -> f64 {
        self.duration_ns() as f64 * 1e-9
    }
}

#[derive(Clone, Debug)]
struct Open {
    start_ns: u64,
    end_ns: u64,
    frames: u32,
    misses: u32,
    cur: (usize, usize),
    acc_p: Vec<f32>,
    acc_f: Vec<f32>,
    on_cnt: Vec<u32>,
    frame_power: Vec<f32>,
    continued: bool,
    matched: Option<(usize, usize)>,
    frame_sum: f32,
}

impl Open {
    fn new(n: usize, start_ns: u64, continued: bool) -> Self {
        Self {
            start_ns,
            end_ns: start_ns,
            frames: 0,
            misses: 0,
            cur: (0, 0),
            acc_p: vec![0.0; n],
            acc_f: vec![0.0; n],
            on_cnt: vec![0; n],
            frame_power: Vec::new(),
            continued,
            matched: None,
            frame_sum: 0.0,
        }
    }
}

/// Streaming burst segmenter for one tuning.
#[derive(Clone, Debug)]
pub struct BurstSegmenter {
    cfg: BurstConfig,
    axis: FreqAxis,
    enbw: f32,
    floor_db: Vec<f32>,
    floor_lin: Vec<f32>,
    on_ratio: f32,
    off_ratio: f32,
    prev_on: Vec<bool>,
    on_now: Vec<bool>,
    open: Vec<Open>,
}

impl BurstSegmenter {
    /// `axis` describes the frames; `enbw_bins` is the window's equivalent noise
    /// bandwidth (to integrate per-bin powers into true in-band power).
    pub fn new(axis: FreqAxis, enbw_bins: f32, cfg: BurstConfig) -> Self {
        let n = axis.n;
        Self {
            on_ratio: db_to_lin(cfg.on_db),
            off_ratio: db_to_lin(cfg.off_db),
            cfg,
            axis,
            enbw: enbw_bins,
            floor_db: vec![f32::NAN; n],
            floor_lin: vec![f32::INFINITY; n],
            prev_on: vec![false; n],
            on_now: vec![false; n],
            open: Vec::new(),
        }
    }

    pub fn config(&self) -> &BurstConfig {
        &self.cfg
    }
    pub fn has_floor(&self) -> bool {
        self.floor_db.iter().any(|f| f.is_finite())
    }
    /// Bins that were active in the last frame.
    pub fn active_mask(&self) -> &[bool] {
        &self.prev_on
    }
    /// Number of bursts currently open.
    pub fn open_count(&self) -> usize {
        self.open.len()
    }

    /// Sets the noise floor (dB per bin). NaN bins never switch on.
    pub fn set_floor(&mut self, floor_db: &[f32]) {
        assert_eq!(floor_db.len(), self.axis.n);
        self.floor_db.copy_from_slice(floor_db);
        for (l, &d) in self.floor_lin.iter_mut().zip(floor_db) {
            *l = if d.is_finite() {
                db_to_lin(d)
            } else {
                f32::INFINITY
            };
        }
    }

    /// Processes one frame of linear power (normalised, fft-shifted) starting at
    /// `t_ns` and spanning `span_ns`. Returns bursts that ended.
    pub fn push(&mut self, t_ns: u64, span_ns: u64, lin: &[f32]) -> Vec<Burst> {
        let n = self.axis.n;
        assert_eq!(lin.len(), n);
        let mut done = Vec::new();

        for (((on, &p), &f), &was_on) in self
            .on_now
            .iter_mut()
            .zip(lin)
            .zip(&self.floor_lin)
            .zip(&self.prev_on)
        {
            let thr = if was_on {
                self.off_ratio
            } else {
                self.on_ratio
            };
            *on = p > f * thr;
        }
        let cl: Vec<(usize, usize)> = clusters(&self.on_now, self.cfg.merge_gap_bins)
            .into_iter()
            .filter(|(lo, hi)| hi - lo + 1 >= self.cfg.min_bins)
            .collect();
        self.prev_on.iter_mut().for_each(|v| *v = false);
        for &(lo, hi) in &cl {
            for k in lo..=hi {
                self.prev_on[k] = self.on_now[k];
            }
        }

        // Associate clusters with open bursts by frequency overlap (with margin).
        let g = self.cfg.merge_gap_bins + 1;
        for o in &mut self.open {
            o.matched = None;
        }
        for &(lo, hi) in &cl {
            let hit = self
                .open
                .iter()
                .position(|o| lo <= o.cur.1 + g && hi + g >= o.cur.0);
            let idx = match hit {
                Some(i) => i,
                None => {
                    self.open.push(Open::new(n, t_ns, false));
                    self.open.len() - 1
                }
            };
            let o = &mut self.open[idx];
            o.matched = Some(match o.matched {
                Some((a, b)) => (a.min(lo), b.max(hi)),
                None => (lo, hi),
            });
            let mut s = 0.0;
            for &p in &lin[lo..=hi] {
                s += p;
            }
            o.frame_sum += s;
        }

        let mut i = 0;
        while i < self.open.len() {
            let o = &mut self.open[i];
            if let Some(ext) = o.matched {
                o.cur = ext;
                o.frames += 1;
                o.misses = 0;
                o.end_ns = t_ns + span_ns;
                for ((ap, af), (&p, &f)) in o
                    .acc_p
                    .iter_mut()
                    .zip(o.acc_f.iter_mut())
                    .zip(lin.iter().zip(&self.floor_lin))
                {
                    *ap += p;
                    *af += f;
                }
                for k in ext.0..=ext.1 {
                    o.on_cnt[k] += self.on_now[k] as u32;
                }
                o.frame_power.push(o.frame_sum / self.enbw);
                o.frame_sum = 0.0;
                if o.end_ns.saturating_sub(o.start_ns) >= self.cfg.max_duration_ns {
                    let cur = o.cur;
                    let mut b = self.close(i);
                    if let Some(b) = b.as_mut() {
                        b.truncated = true;
                    }
                    done.extend(b);
                    let mut fresh = Open::new(n, t_ns + span_ns, true);
                    fresh.cur = cur;
                    self.open.insert(i, fresh);
                }
                i += 1;
            } else {
                o.misses += 1;
                o.frame_sum = 0.0;
                if o.misses > self.cfg.hang_frames {
                    done.extend(self.close(i));
                } else {
                    i += 1;
                }
            }
        }
        done
    }

    /// Closes every open burst (end of stream or retune).
    pub fn flush(&mut self) -> Vec<Burst> {
        let mut out = Vec::new();
        while !self.open.is_empty() {
            out.extend(self.close(0));
        }
        self.prev_on.iter_mut().for_each(|v| *v = false);
        out
    }

    fn close(&mut self, i: usize) -> Option<Burst> {
        let o = self.open.remove(i);
        if o.frames < self.cfg.min_frames.max(1) {
            return None;
        }
        let fr = o.frames as f32;
        // Occupied extent: bins on in at least half the frames; else the most-on bin.
        let half = o.frames.div_ceil(2);
        let occ: Vec<usize> = (0..self.axis.n).filter(|&k| o.on_cnt[k] >= half).collect();
        let (lo, hi) = match (occ.first(), occ.last()) {
            (Some(&a), Some(&b)) => (a, b),
            _ => {
                let k = (0..self.axis.n).max_by_key(|&k| o.on_cnt[k]).unwrap_or(0);
                (k, k)
            }
        };
        let mean_p: Vec<f32> = o.acc_p[lo..=hi].iter().map(|p| p / fr).collect();
        let mean_f: Vec<f32> = o.acc_f[lo..=hi].iter().map(|f| f / fr).collect();
        let ex: Vec<f64> = mean_p
            .iter()
            .zip(&mean_f)
            .map(|(p, f)| (p - f).max(0.0) as f64)
            .collect();
        let total: f64 = ex.iter().sum();
        let (mut ob_lo, mut ob_hi) = (0usize, ex.len() - 1);
        let mut centroid = (lo + hi) as f64 / 2.0;
        if total > 0.0 {
            let tail = (1.0 - self.cfg.obw_fraction as f64).max(0.0) / 2.0 * total;
            let mut c = 0.0;
            ob_lo = ex
                .iter()
                .position(|e| {
                    c += e;
                    c > tail
                })
                .unwrap_or(0);
            c = 0.0;
            ob_hi = ex.len()
                - 1
                - ex.iter()
                    .rev()
                    .position(|e| {
                        c += e;
                        c > tail
                    })
                    .unwrap_or(0);
            centroid = lo as f64
                + ex.iter()
                    .enumerate()
                    .map(|(j, e)| j as f64 * e)
                    .sum::<f64>()
                    / total;
        }
        let sig: f64 = ex[ob_lo..=ob_hi].iter().sum();
        let noise: f64 = mean_f[ob_lo..=ob_hi].iter().map(|&f| f as f64).sum();
        let snr_db = if noise > 0.0 && noise.is_finite() {
            lin_to_db((sig / noise) as f32)
        } else {
            f32::NAN
        };
        if snr_db.is_nan() || snr_db < self.cfg.min_snr_db {
            return None;
        }
        let peak = o.frame_power.iter().cloned().fold(0.0f32, f32::max);
        let bin_hz = self.axis.bin_hz();
        let (olo, ohi) = (lo + ob_lo, lo + ob_hi);
        Some(Burst {
            start_ns: o.start_ns,
            end_ns: o.end_ns,
            center_hz: self.axis.freq_hz(centroid),
            lo_hz: self.axis.freq_hz(olo as f64 - 0.5),
            hi_hz: self.axis.freq_hz(ohi as f64 + 0.5),
            bandwidth_hz: (ohi - olo + 1) as f64 * bin_hz,
            peak_dbfs: lin_to_db(peak),
            snr_db,
            frames: o.frames,
            lo_bin: lo,
            hi_bin: hi,
            bin_hz,
            profile_db: mean_p.iter().map(|&p| lin_to_db(p)).collect(),
            floor_db: mean_f.iter().map(|&f| lin_to_db(f)).collect(),
            temporal_kurtosis: excess_kurtosis(&o.frame_power),
            truncated: false,
            continued: o.continued,
        })
    }
}

/// Excess kurtosis of a sample; 0 when undefined (fewer than 4 values or ~zero
/// variance).
pub fn excess_kurtosis(x: &[f32]) -> f32 {
    if x.len() < 4 {
        return 0.0;
    }
    let n = x.len() as f64;
    let mean = x.iter().map(|&v| v as f64).sum::<f64>() / n;
    let (mut m2, mut m4) = (0.0, 0.0);
    for &v in x {
        let d = v as f64 - mean;
        m2 += d * d;
        m4 += d * d * d * d;
    }
    m2 /= n;
    m4 /= n;
    if m2 <= 1e-12 * mean * mean || m2 == 0.0 {
        return 0.0;
    }
    (m4 / (m2 * m2) - 3.0) as f32
}

#[cfg(test)]
mod tests {
    use super::*;

    fn seg() -> BurstSegmenter {
        let axis = FreqAxis::new(915_000_000, 1.0e6, 64);
        let mut s = BurstSegmenter::new(
            axis,
            1.5,
            BurstConfig {
                max_duration_ns: 50_000,
                ..Default::default()
            },
        );
        s.set_floor(&[-100.0; 64]);
        s
    }

    fn frame(on: &[(usize, f32)]) -> Vec<f32> {
        let mut v = vec![db_to_lin(-100.0); 64];
        for &(k, db) in on {
            v[k] = db_to_lin(db);
        }
        v
    }

    #[test]
    fn segments_a_simple_burst() {
        let mut s = seg();
        let sig = frame(&[(40, -80.0), (41, -80.0), (42, -80.0)]);
        let quiet = frame(&[]);
        let mut out = Vec::new();
        out.extend(s.push(0, 1_000, &quiet));
        for i in 1..6 {
            out.extend(s.push(i * 1_000, 1_000, &sig));
        }
        for i in 6..9 {
            out.extend(s.push(i * 1_000, 1_000, &quiet));
        }
        assert_eq!(out.len(), 1);
        let b = &out[0];
        assert_eq!((b.start_ns, b.end_ns, b.frames), (1_000, 6_000, 5));
        let ax = FreqAxis::new(915_000_000, 1.0e6, 64);
        assert!((b.center_hz - ax.freq_hz(41.0)).abs() < 1.0);
        assert!((b.bandwidth_hz - 3.0 * ax.bin_hz()).abs() < 1.0);
        assert!((b.snr_db - 20.0).abs() < 0.1);
        assert_eq!(b.profile_db.len(), 3);
        assert!(!b.truncated && !b.continued);
    }

    #[test]
    fn rejects_short_and_narrow() {
        let mut s = seg();
        let one_frame = frame(&[(10, -70.0), (11, -70.0)]);
        let one_bin = frame(&[(30, -70.0)]);
        let mut out = s.push(0, 1_000, &one_frame);
        for i in 1..5 {
            out.extend(s.push(i * 1_000, 1_000, &one_bin));
        }
        out.extend(s.flush());
        assert!(out.is_empty(), "{out:?}");
    }

    #[test]
    fn hysteresis_keeps_burst_through_a_dip() {
        let mut s = seg();
        let strong = frame(&[(20, -90.0), (21, -90.0)]);
        let dip = frame(&[(20, -95.5), (21, -95.5)]); // 4.5 dB: below on, above off
        let mut out = Vec::new();
        for (i, f) in [&strong, &dip, &dip, &strong].iter().enumerate() {
            out.extend(s.push(i as u64 * 1_000, 1_000, f));
        }
        out.extend(s.flush());
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].frames, 4);
    }

    #[test]
    fn long_signal_is_segmented() {
        let mut s = seg();
        let sig = frame(&[(5, -80.0), (6, -80.0)]);
        let mut out = Vec::new();
        for i in 0..200 {
            out.extend(s.push(i * 1_000, 1_000, &sig));
        }
        out.extend(s.flush());
        assert!(out.len() >= 3);
        assert!(out[0].truncated && !out[0].continued);
        assert!(out[1].continued);
    }

    #[test]
    fn kurtosis_values() {
        assert_eq!(excess_kurtosis(&[1.0; 10]), 0.0);
        assert_eq!(excess_kurtosis(&[1.0, 2.0]), 0.0);
        let k = excess_kurtosis(&[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 10.0]);
        assert!(k > 1.0);
    }
}
