//! Cell-averaging CFAR detector over frequency bins of a PSD.
//!
//! For each bin the local noise is the mean (in linear power) of `train` cells on each
//! side, skipping `guard` cells next to the cell under test; near the span edges only
//! the available side is used. If a tracked noise floor is supplied, the noise
//! reference is `min(local, floor)` so that wide signals, whose training cells are
//! themselves signal, are still detected. Detected bins are clustered into
//! [`SpectralPeak`]s.

use crate::spectrum::Psd;
use crate::{db_to_lin, lin_to_db};

/// CA-CFAR configuration.
#[derive(Clone, Debug, PartialEq)]
pub struct CfarConfig {
    /// Guard cells on each side of the cell under test.
    pub guard: usize,
    /// Training cells on each side.
    pub train: usize,
    /// Detection threshold above the noise reference, in dB.
    pub threshold_db: f32,
    /// Detected bins separated by at most this many undetected bins are merged.
    pub merge_gap: usize,
    /// Clusters narrower than this (bins) are dropped.
    pub min_bins: usize,
    /// Bins around DC (centre) to ignore, each side (RTL-SDR DC spike). 0 = none.
    pub dc_notch: usize,
}

impl Default for CfarConfig {
    fn default() -> Self {
        // 10-12 dB over floor in the plan is for single-look spectra; Welch-averaged
        // PSDs have much lower variance, so 8 dB already gives a very low Pfa.
        Self {
            guard: 3,
            train: 16,
            threshold_db: 8.0,
            merge_gap: 1,
            min_bins: 1,
            dc_notch: 0,
        }
    }
}

/// Single-look CA-CFAR threshold (dB) for a target false-alarm probability with
/// `n` total training cells (exponential noise): `alpha = n (pfa^(-1/n) - 1)`. Averaged
/// (Welch) spectra need less; treat this as an upper bound.
pub fn ca_cfar_threshold_db(pfa: f64, n: usize) -> f32 {
    let n = n.max(1) as f64;
    let alpha = n * (pfa.powf(-1.0 / n) - 1.0);
    (10.0 * alpha.log10()) as f32
}

/// A cluster of detected bins.
#[derive(Clone, Debug, PartialEq)]
pub struct SpectralPeak {
    /// Inclusive shifted-bin range.
    pub lo_bin: usize,
    pub hi_bin: usize,
    pub peak_bin: usize,
    /// Power in the peak bin (dBFS).
    pub peak_db: f32,
    /// Noise reference at the peak bin (dBFS per bin).
    pub noise_db: f32,
    /// `peak_db - noise_db`.
    pub snr_db: f32,
    /// Excess-power-weighted centroid frequency (absolute Hz).
    pub center_hz: f64,
    /// Cluster width in Hz.
    pub bandwidth_hz: f64,
}

/// Reusable CA-CFAR detector (keeps scratch buffers).
#[derive(Clone, Debug, Default)]
pub struct CaCfar {
    pub cfg: CfarConfig,
    lin: Vec<f64>,
    prefix: Vec<f64>,
    noise_db: Vec<f32>,
    mask: Vec<bool>,
}

impl CaCfar {
    pub fn new(cfg: CfarConfig) -> Self {
        Self {
            cfg,
            ..Default::default()
        }
    }

    /// Noise reference (dB) per bin from the last call.
    pub fn noise_db(&self) -> &[f32] {
        &self.noise_db
    }
    /// Detection mask from the last call.
    pub fn mask(&self) -> &[bool] {
        &self.mask
    }

    /// Computes the noise reference and detection mask for a dB spectrum.
    pub fn run(&mut self, db: &[f32], floor_db: Option<&[f32]>) -> &[bool] {
        let n = db.len();
        let c = &self.cfg;
        self.lin.clear();
        self.lin.extend(db.iter().map(|&d| db_to_lin(d) as f64));
        self.prefix.clear();
        self.prefix.push(0.0);
        let mut acc = 0.0;
        for &v in &self.lin {
            acc += v;
            self.prefix.push(acc);
        }
        let sum = |a: usize, b: usize| self.prefix[b] - self.prefix[a]; // [a, b)
        self.noise_db.clear();
        self.mask.clear();
        let dc = n / 2;
        for i in 0..n {
            let mut s = 0.0;
            let mut cnt = 0usize;
            // Left window [i-g-t, i-g)
            if i > c.guard {
                let b = i - c.guard;
                let a = b.saturating_sub(c.train);
                s += sum(a, b);
                cnt += b - a;
            }
            // Right window (i+g, i+g+t]
            let a = i + c.guard + 1;
            if a < n {
                let b = (a + c.train).min(n);
                s += sum(a, b);
                cnt += b - a;
            }
            let mut noise = if cnt > 0 {
                lin_to_db((s / cnt as f64) as f32)
            } else {
                f32::INFINITY
            };
            if let Some(fv) = floor_db.map(|f| f[i]).filter(|v| v.is_finite()) {
                noise = noise.min(fv);
            }
            self.noise_db.push(noise);
            let notched = c.dc_notch > 0 && i + c.dc_notch > dc && i < dc + c.dc_notch;
            self.mask.push(!notched && db[i] > noise + c.threshold_db);
        }
        &self.mask
    }

    /// Runs CFAR on a PSD and returns clustered peaks.
    pub fn detect(&mut self, psd: &Psd, floor_db: Option<&[f32]>) -> Vec<SpectralPeak> {
        self.run(&psd.db, floor_db);
        let axis = psd.axis();
        let bin_hz = axis.bin_hz();
        let mut out = Vec::new();
        for (lo, hi) in clusters(&self.mask, self.cfg.merge_gap) {
            if hi - lo + 1 < self.cfg.min_bins {
                continue;
            }
            let mut wsum = 0.0f64;
            let mut fsum = 0.0f64;
            let mut peak_bin = lo;
            for k in lo..=hi {
                let ex = (db_to_lin(psd.db[k]) - db_to_lin(self.noise_db[k])).max(0.0) as f64;
                wsum += ex;
                fsum += ex * k as f64;
                if psd.db[k] > psd.db[peak_bin] {
                    peak_bin = k;
                }
            }
            let centroid = if wsum > 0.0 {
                fsum / wsum
            } else {
                peak_bin as f64
            };
            out.push(SpectralPeak {
                lo_bin: lo,
                hi_bin: hi,
                peak_bin,
                peak_db: psd.db[peak_bin],
                noise_db: self.noise_db[peak_bin],
                snr_db: psd.db[peak_bin] - self.noise_db[peak_bin],
                center_hz: axis.freq_hz(centroid),
                bandwidth_hz: (hi - lo + 1) as f64 * bin_hz,
            });
        }
        out
    }
}

/// Inclusive `(lo, hi)` runs of `true`, merging runs separated by `<= gap` falses.
pub fn clusters(mask: &[bool], gap: usize) -> Vec<(usize, usize)> {
    let mut out: Vec<(usize, usize)> = Vec::new();
    for (i, &m) in mask.iter().enumerate() {
        if !m {
            continue;
        }
        match out.last_mut() {
            Some((_, hi)) if i - *hi - 1 <= gap => *hi = i,
            _ => out.push((i, i)),
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn psd(db: Vec<f32>) -> Psd {
        Psd {
            center_hz: 1_000_000,
            sample_rate: 1e6,
            t0_ns: 0,
            duration_ns: 0,
            n_avg: 1,
            db,
        }
    }

    #[test]
    fn clusters_merge_gaps() {
        let m = [false, true, true, false, true, false, false, false, true];
        assert_eq!(clusters(&m, 1), vec![(1, 4), (8, 8)]);
        assert_eq!(clusters(&m, 0), vec![(1, 2), (4, 4), (8, 8)]);
        assert!(clusters(&[false; 4], 3).is_empty());
    }

    #[test]
    fn detects_peak_and_wide_signal_with_floor() {
        let mut db = vec![-100.0f32; 256];
        db[40] = -70.0;
        for v in &mut db[100..200] {
            *v = -80.0;
        }
        let mut cfar = CaCfar::new(CfarConfig::default());
        let p = cfar.detect(&psd(db.clone()), None);
        // Without a floor the middle of the wide signal is masked by its own training
        // cells: only the narrow peak and the wide signal's edges are found.
        assert_eq!(p[0].peak_bin, 40);
        assert!(p.iter().all(|x| x.hi_bin - x.lo_bin < 100));
        let floor = vec![-100.0f32; 256];
        let p = cfar.detect(&psd(db), Some(&floor));
        assert_eq!(p.len(), 2);
        assert_eq!((p[1].lo_bin, p[1].hi_bin), (100, 199));
        assert!((p[1].bandwidth_hz - 100.0 * 1e6 / 256.0).abs() < 1.0);
        assert!((p[0].snr_db - 30.0).abs() < 0.1);
    }

    #[test]
    fn dc_notch() {
        let mut db = vec![-100.0f32; 64];
        db[32] = -50.0;
        let mut cfar = CaCfar::new(CfarConfig {
            dc_notch: 1,
            ..Default::default()
        });
        assert!(cfar.detect(&psd(db), None).is_empty());
    }

    #[test]
    fn threshold_formula() {
        // n = 32, pfa = 1e-6: alpha ~ 17.2 -> ~12.4 dB.
        let t = ca_cfar_threshold_db(1e-6, 32);
        assert!((t - 12.36).abs() < 0.1, "{t}");
    }
}
