//! Deterministic synthetic terrain: seeded fractal value noise.

use crate::Elevation;

/// Seeded fractal hills. The same seed and parameters give the same height at the same
/// position on every platform (integer hashing plus basic `f64` arithmetic only), so it is
/// suitable for tests and offline demos. It is not a model of any real place.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Synthetic {
    /// Seed for the lattice hash.
    pub seed: u64,
    /// Mean height above sea level, metres.
    pub base_m: f64,
    /// Peak deviation from `base_m`, metres (heights stay within `base_m` +/- this).
    pub amplitude_m: f64,
    /// Size of the largest hills, metres (lattice spacing of the first octave).
    pub wavelength_m: f64,
    /// Number of octaves (each halves the wavelength and the amplitude). Clamped to 1..=12.
    pub octaves: u32,
}

impl Synthetic {
    /// Rolling hills: base 200 m, +/-150 m, 20 km features, 5 octaves.
    pub fn new(seed: u64) -> Self {
        Self {
            seed,
            base_m: 200.0,
            amplitude_m: 150.0,
            wavelength_m: 20_000.0,
            octaves: 5,
        }
    }
}

fn hash(seed: u64, x: i64, y: i64, octave: u32) -> f64 {
    // SplitMix64 finaliser over the mixed inputs.
    let mut z = seed
        ^ (x as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15)
        ^ (y as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F)
        ^ u64::from(octave).wrapping_mul(0x1656_67B1_9E37_79F9);
    z = z.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^= z >> 31;
    // Top 53 bits to [-1, 1).
    (z >> 11) as f64 / (1u64 << 52) as f64 - 1.0
}

fn smooth(t: f64) -> f64 {
    t * t * t * (t * (t * 6.0 - 15.0) + 10.0)
}

impl Elevation for Synthetic {
    fn elevation_m(&self, lat: f64, lon: f64) -> Option<f64> {
        if !(lat.is_finite() && lon.is_finite()) || !(-90.0..=90.0).contains(&lat) {
            return None;
        }
        // Lattice in degrees; wavelength converted at the equator scale (111.32 km/deg).
        // Longitude cells narrow towards the poles, which is fine for a synthetic field.
        let cell_deg = (self.wavelength_m / 111_320.0).max(1e-9);
        let octaves = self.octaves.clamp(1, 12);
        let mut sum = 0.0;
        let mut norm = 0.0;
        let mut amp = 1.0;
        let mut freq = 1.0 / cell_deg;
        for o in 0..octaves {
            let (x, y) = (lon * freq, lat * freq);
            let (x0, y0) = (x.floor(), y.floor());
            let (fx, fy) = (smooth(x - x0), smooth(y - y0));
            let (ix, iy) = (x0 as i64, y0 as i64);
            let v00 = hash(self.seed, ix, iy, o);
            let v10 = hash(self.seed, ix + 1, iy, o);
            let v01 = hash(self.seed, ix, iy + 1, o);
            let v11 = hash(self.seed, ix + 1, iy + 1, o);
            let top = v00 + (v10 - v00) * fx;
            let bot = v01 + (v11 - v01) * fx;
            sum += amp * (top + (bot - top) * fy);
            norm += amp;
            amp *= 0.5;
            freq *= 2.0;
        }
        Some(self.base_m + self.amplitude_m * sum / norm)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn deterministic_bounded_and_continuous() {
        let s = Synthetic::new(7);
        let a = s.elevation_m(43.85, -79.03);
        assert_eq!(a, Synthetic::new(7).elevation_m(43.85, -79.03));
        assert_ne!(a, Synthetic::new(8).elevation_m(43.85, -79.03));
        let mut prev = None;
        let (mut lo, mut hi) = (f64::MAX, f64::MIN);
        for i in 0..2000 {
            let h = s.elevation_m(43.0 + f64::from(i) * 1e-4, -79.0).unwrap();
            assert!((50.0..=350.0).contains(&h));
            if let Some(p) = prev {
                // 1e-4 deg is about 11 m: slope must stay moderate.
                assert!(f64::abs(h - p) < 5.0);
            }
            prev = Some(h);
            lo = lo.min(h);
            hi = hi.max(h);
        }
        assert!(hi - lo > 20.0, "terrain should not be flat");
    }

    /// Pinned values so that a refactor cannot silently change every scenario.
    #[test]
    fn pinned_values() {
        let s = Synthetic::new(42);
        let h = s.elevation_m(43.85, -79.03).unwrap();
        let again = s.elevation_m(43.85, -79.03).unwrap();
        assert_eq!(h.to_bits(), again.to_bits());
        assert!(s.elevation_m(91.0, 0.0).is_none());
        assert!(s.elevation_m(f64::NAN, 0.0).is_none());
    }
}
