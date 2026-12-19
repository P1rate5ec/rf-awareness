//! Normalised 64 x 64 spectrogram tiles for a future ONNX classifier.
//!
//! Layout: row-major `[time][frequency]`, row 0 = earliest, column 0 = lowest
//! frequency. Value = power above the per-column noise floor, `(dB - floor) / 40 dB`,
//! clamped to `0..=1` (so 0 = at or below floor, 1 = 40 dB or more above it). The
//! source patch is box-averaged when larger than 64 and nearest-neighbour stretched
//! when smaller. Power only, never IQ (R1/R7).

use dsp::Spectrogram;

/// Tile side length.
pub const TILE: usize = 64;
/// dB range mapped onto `0..=1`.
pub const TILE_DYNAMIC_RANGE_DB: f32 = 40.0;

/// A `TILE x TILE` tile, row-major (time x frequency), values in `0..=1`.
#[derive(Clone, Debug, PartialEq)]
pub struct Tile(pub Box<[f32; TILE * TILE]>);

impl Default for Tile {
    fn default() -> Self {
        Tile(Box::new([0.0; TILE * TILE]))
    }
}

impl Tile {
    pub fn get(&self, row: usize, col: usize) -> f32 {
        self.0[row * TILE + col]
    }
    /// Flat slice in model input order (NCHW with N = C = 1).
    pub fn as_slice(&self) -> &[f32] {
        &self.0[..]
    }
}

/// Source index range for output cell `i` of `TILE` over `len` source cells.
fn span(i: usize, len: usize) -> (usize, usize) {
    let lo = i * len / TILE;
    let hi = ((i + 1) * len / TILE).max(lo + 1).min(len);
    (lo.min(len - 1), hi)
}

/// Converts a spectrogram patch to a normalised tile. An empty patch gives zeros.
pub fn tile_from_spectrogram(s: &Spectrogram) -> Tile {
    let mut t = Tile::default();
    if s.is_empty() || s.db.len() < s.rows * s.cols {
        return t;
    }
    // Columns without a finite floor fall back to the patch's 20th percentile.
    let fallback = {
        let mut v: Vec<f32> = s.db.iter().copied().filter(|x| x.is_finite()).collect();
        if v.is_empty() {
            return t;
        }
        let k = (v.len() - 1) / 5;
        let (_, p, _) = v.select_nth_unstable_by(k, f32::total_cmp);
        *p
    };
    let floor: Vec<f32> = (0..s.cols)
        .map(|c| {
            s.floor_db
                .get(c)
                .copied()
                .filter(|f| f.is_finite())
                .unwrap_or(fallback)
        })
        .collect();
    for r in 0..TILE {
        let (r0, r1) = span(r, s.rows);
        for c in 0..TILE {
            let (c0, c1) = span(c, s.cols);
            let mut sum = 0.0f32;
            let mut n = 0u32;
            for sr in r0..r1 {
                let row = &s.db[sr * s.cols + c0..sr * s.cols + c1];
                for (&v, &f) in row.iter().zip(&floor[c0..c1]) {
                    if v.is_finite() {
                        sum += ((v - f) / TILE_DYNAMIC_RANGE_DB).clamp(0.0, 1.0);
                        n += 1;
                    }
                }
            }
            t.0[r * TILE + c] = if n > 0 { sum / n as f32 } else { 0.0 };
        }
    }
    t
}

#[cfg(test)]
mod tests {
    use super::*;

    fn patch(rows: usize, cols: usize, f: impl Fn(usize, usize) -> f32) -> Spectrogram {
        Spectrogram {
            t0_ns: 0,
            dt_ns: 1,
            f0_hz: 0.0,
            df_hz: 1.0,
            rows,
            cols,
            db: (0..rows * cols).map(|i| f(i / cols, i % cols)).collect(),
            floor_db: vec![-100.0; cols],
        }
    }

    #[test]
    fn normalisation_and_resampling() {
        // Bigger than 64: 128 x 256, signal 20 dB over floor in the left half.
        let s = patch(128, 256, |_, c| if c < 128 { -80.0 } else { -100.0 });
        let t = tile_from_spectrogram(&s);
        assert!((t.get(10, 5) - 0.5).abs() < 1e-6);
        assert_eq!(t.get(10, 40), 0.0);
        // Smaller than 64: 4 x 8 stretched, 60 dB over floor clamps to 1.
        let s = patch(4, 8, |r, _| if r == 0 { -40.0 } else { -100.0 });
        let t = tile_from_spectrogram(&s);
        assert_eq!(t.get(0, 63), 1.0);
        assert_eq!(t.get(16, 0), 0.0);
        assert!(t.as_slice().iter().all(|v| (0.0..=1.0).contains(v)));
    }

    #[test]
    fn empty_and_nan_floor() {
        assert_eq!(
            tile_from_spectrogram(&Spectrogram::default()),
            Tile::default()
        );
        let mut s = patch(10, 10, |r, c| if r == c { -50.0 } else { -90.0 });
        s.floor_db = vec![f32::NAN; 10];
        let t = tile_from_spectrogram(&s);
        assert!(t.get(0, 0) > 0.9);
        assert_eq!(t.get(0, 63), 0.0);
    }
}
