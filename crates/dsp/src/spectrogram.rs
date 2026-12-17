//! Recent spectrogram history and per-burst spectrogram patches (input for the
//! classifier's spectrogram tiles). Power values only, never IQ (R1/R7).

use std::collections::VecDeque;

use crate::burst::Burst;
use crate::spectrum::FreqAxis;

/// A time x frequency patch of dB power values, row-major (`rows` time steps of
/// `cols` bins).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Spectrogram {
    pub t0_ns: u64,
    /// Time step between rows.
    pub dt_ns: u64,
    /// Absolute frequency of column 0 (Hz).
    pub f0_hz: f64,
    /// Bin spacing (Hz).
    pub df_hz: f64,
    pub rows: usize,
    pub cols: usize,
    /// dBFS per bin, `rows * cols`.
    pub db: Vec<f32>,
    /// Noise floor per column (dBFS per bin), length `cols`.
    pub floor_db: Vec<f32>,
}

impl Spectrogram {
    pub fn get(&self, r: usize, c: usize) -> f32 {
        self.db[r * self.cols + c]
    }
    pub fn is_empty(&self) -> bool {
        self.rows == 0 || self.cols == 0
    }
}

/// Ring buffer of the most recent short-time spectra (dB).
#[derive(Clone, Debug)]
pub struct SpectrogramHistory {
    axis: FreqAxis,
    capacity: usize,
    rows: VecDeque<(u64, Vec<f32>)>,
    pool: Vec<Vec<f32>>,
}

impl SpectrogramHistory {
    pub fn new(axis: FreqAxis, capacity: usize) -> Self {
        Self {
            axis,
            capacity: capacity.max(1),
            rows: VecDeque::new(),
            pool: Vec::new(),
        }
    }

    pub fn len(&self) -> usize {
        self.rows.len()
    }
    pub fn is_empty(&self) -> bool {
        self.rows.is_empty()
    }
    pub fn clear(&mut self) {
        while let Some((_, v)) = self.rows.pop_front() {
            self.pool.push(v);
        }
    }

    /// Appends a row given as linear power (converted to dB here).
    pub fn push_lin(&mut self, t_ns: u64, lin: &[f32]) {
        let mut v = if self.rows.len() >= self.capacity {
            self.rows.pop_front().map(|(_, v)| v).unwrap_or_default()
        } else {
            self.pool.pop().unwrap_or_default()
        };
        v.clear();
        v.extend(lin.iter().map(|&p| crate::lin_to_db(p)));
        self.rows.push_back((t_ns, v));
    }

    /// Extracts rows with start time in `[t_start, t_end)` and bins `lo..=hi`.
    pub fn extract(
        &self,
        t_start: u64,
        t_end: u64,
        lo: usize,
        hi: usize,
        floor_db: &[f32],
    ) -> Spectrogram {
        let hi = hi.min(self.axis.n.saturating_sub(1));
        let lo = lo.min(hi);
        let cols = hi - lo + 1;
        let sel: Vec<&(u64, Vec<f32>)> = self
            .rows
            .iter()
            .filter(|(t, _)| *t >= t_start && *t < t_end)
            .collect();
        let mut db = Vec::with_capacity(sel.len() * cols);
        for (_, r) in &sel {
            db.extend_from_slice(&r[lo..=hi]);
        }
        let dt_ns = if sel.len() >= 2 {
            (sel[1].0 - sel[0].0).max(1)
        } else {
            0
        };
        Spectrogram {
            t0_ns: sel.first().map_or(t_start, |r| r.0),
            dt_ns,
            f0_hz: self.axis.freq_hz(lo as f64),
            df_hz: self.axis.bin_hz(),
            rows: sel.len(),
            cols,
            db,
            floor_db: floor_db
                .get(lo..=hi)
                .map_or_else(|| vec![f32::NAN; cols], |f| f.to_vec()),
        }
    }

    /// Patch around a burst, padded by half its duration and half its width (at least
    /// 2 rows / 4 bins) on each side.
    pub fn patch_for(&self, b: &Burst, frame_ns: u64, floor_db: &[f32]) -> Spectrogram {
        let pad_t = (b.duration_ns() / 2).max(2 * frame_ns);
        let w = b.hi_bin - b.lo_bin + 1;
        let pad_f = (w / 2).max(4);
        self.extract(
            b.start_ns.saturating_sub(pad_t),
            b.end_ns + pad_t,
            b.lo_bin.saturating_sub(pad_f),
            b.hi_bin + pad_f,
            floor_db,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ring_and_extract() {
        let ax = FreqAxis::new(1_000_000, 1e6, 16);
        let mut h = SpectrogramHistory::new(ax, 4);
        for i in 0..6u64 {
            h.push_lin(i * 100, &[10f32.powi(-(i as i32)); 16]);
        }
        assert_eq!(h.len(), 4);
        let floor = vec![-50.0; 16];
        let s = h.extract(0, 1000, 2, 5, &floor);
        assert_eq!((s.rows, s.cols, s.t0_ns, s.dt_ns), (4, 4, 200, 100));
        assert!((s.get(0, 0) + 20.0).abs() < 1e-4);
        assert_eq!(s.floor_db, vec![-50.0; 4]);
        let e = h.extract(10_000, 20_000, 0, 100, &floor);
        assert!(e.is_empty());
        assert_eq!(e.cols, 16);
    }
}
