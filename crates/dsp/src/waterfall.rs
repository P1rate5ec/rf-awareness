//! Decimated waterfall rows for the `psd` stream (dashboard display).
//!
//! Time decimation averages `rows_per_output` PSDs (in linear power); frequency
//! decimation reduces the bins to `out_bins` columns by max-hold (keeps narrow signals
//! visible) or mean.

use crate::spectrum::Psd;
use crate::{db_to_lin, lin_to_db};

/// How bins are combined into a column.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum BinReduce {
    #[default]
    Max,
    Mean,
}

#[derive(Clone, Debug, PartialEq)]
pub struct WaterfallConfig {
    pub rows_per_output: usize,
    pub out_bins: usize,
    pub reduce: BinReduce,
}

impl Default for WaterfallConfig {
    fn default() -> Self {
        Self {
            rows_per_output: 4,
            out_bins: 256,
            reduce: BinReduce::Max,
        }
    }
}

/// One waterfall row.
#[derive(Clone, Debug, PartialEq)]
pub struct WaterfallRow {
    pub t0_ns: u64,
    pub duration_ns: u64,
    pub center_hz: u64,
    pub span_hz: f64,
    /// dBFS per column (fft-shifted, low to high frequency).
    pub db: Vec<f32>,
}

impl WaterfallRow {
    /// Quantises to bytes: `lo_db` -> 0, `hi_db` -> 255 (compact wire/display form).
    pub fn to_u8(&self, lo_db: f32, hi_db: f32) -> Vec<u8> {
        let scale = 255.0 / (hi_db - lo_db).max(1e-6);
        self.db
            .iter()
            .map(|&d| ((d - lo_db) * scale).round().clamp(0.0, 255.0) as u8)
            .collect()
    }
}

/// Streaming decimator.
#[derive(Clone, Debug)]
pub struct WaterfallDecimator {
    cfg: WaterfallConfig,
    acc: Vec<f32>,
    count: usize,
    t0: u64,
    tuning: Option<(u64, u64)>,
}

impl WaterfallDecimator {
    pub fn new(cfg: WaterfallConfig) -> Self {
        Self {
            cfg,
            acc: Vec::new(),
            count: 0,
            t0: 0,
            tuning: None,
        }
    }

    pub fn push(&mut self, psd: &Psd) -> Option<WaterfallRow> {
        let tuning = (psd.center_hz, psd.sample_rate.to_bits());
        if self.tuning != Some(tuning) || self.acc.len() != psd.db.len() {
            self.tuning = Some(tuning);
            self.acc = vec![0.0; psd.db.len()];
            self.count = 0;
        }
        if self.count == 0 {
            self.t0 = psd.t0_ns;
        }
        for (a, &d) in self.acc.iter_mut().zip(&psd.db) {
            *a += db_to_lin(d);
        }
        self.count += 1;
        if self.count < self.cfg.rows_per_output.max(1) {
            return None;
        }
        let n = self.acc.len();
        let out_bins = self.cfg.out_bins.clamp(1, n);
        let inv = 1.0 / self.count as f32;
        let mut db = Vec::with_capacity(out_bins);
        for c in 0..out_bins {
            let a = c * n / out_bins;
            let b = ((c + 1) * n / out_bins).max(a + 1);
            let cell = &self.acc[a..b];
            let v = match self.cfg.reduce {
                BinReduce::Max => cell.iter().cloned().fold(0.0, f32::max),
                BinReduce::Mean => cell.iter().sum::<f32>() / cell.len() as f32,
            };
            db.push(lin_to_db(v * inv));
        }
        let row = WaterfallRow {
            t0_ns: self.t0,
            duration_ns: (psd.t0_ns + psd.duration_ns).saturating_sub(self.t0),
            center_hz: psd.center_hz,
            span_hz: psd.sample_rate,
            db,
        };
        self.acc.iter_mut().for_each(|a| *a = 0.0);
        self.count = 0;
        Some(row)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decimates_time_and_bins() {
        let mut w = WaterfallDecimator::new(WaterfallConfig {
            rows_per_output: 2,
            out_bins: 4,
            reduce: BinReduce::Max,
        });
        let mut db = vec![-100.0f32; 16];
        db[5] = -40.0;
        let p = |t| Psd {
            center_hz: 1,
            sample_rate: 1e6,
            t0_ns: t,
            duration_ns: 10,
            n_avg: 1,
            db: db.clone(),
        };
        assert!(w.push(&p(0)).is_none());
        let r = w.push(&p(10)).unwrap();
        assert_eq!(r.db.len(), 4);
        assert!((r.db[1] + 40.0).abs() < 1e-3);
        assert!((r.db[0] + 100.0).abs() < 1e-3);
        assert_eq!((r.t0_ns, r.duration_ns), (0, 20));
        assert_eq!(r.to_u8(-100.0, -40.0), vec![0, 255, 0, 0]);
    }
}
