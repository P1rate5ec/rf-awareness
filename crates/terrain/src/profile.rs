//! Terrain profile between two points.

use crate::{Elevation, geo};

/// Terrain heights sampled along the great circle from `start` to `end`.
///
/// `distance_m[i]` is the ground distance from `start` to sample `i` (first is 0, last is
/// the total path length) and `elevation_m[i]` the terrain height above mean sea level
/// there. Both vectors have the same length. Samples made by [`profile()`] are equally
/// spaced, but consumers must not assume it: read `distance_m`.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Profile {
    /// `(lat, lon)` of the first sample, degrees.
    pub start: (f64, f64),
    /// `(lat, lon)` of the last sample, degrees.
    pub end: (f64, f64),
    /// Ground distance from `start` to each sample, metres, non-decreasing.
    pub distance_m: Vec<f64>,
    /// Terrain height above mean sea level at each sample, metres.
    pub elevation_m: Vec<f64>,
    /// How many samples had no data and were filled by interpolation.
    pub nodata_count: usize,
}

impl Profile {
    /// Equally spaced profile from a list of heights over a total distance. `start`/`end`
    /// are set on the equator so that their geodesic distance equals `total_distance_m`.
    /// Useful for tests and for callers that already have heights.
    pub fn from_heights(total_distance_m: f64, heights_m: &[f64]) -> Self {
        let n = heights_m.len();
        let step = if n > 1 {
            total_distance_m / (n - 1) as f64
        } else {
            0.0
        };
        Self {
            start: (0.0, 0.0),
            end: (0.0, (total_distance_m / geo::WGS84_A_M).to_degrees()),
            distance_m: (0..n).map(|i| step * i as f64).collect(),
            elevation_m: heights_m.to_vec(),
            nodata_count: 0,
        }
    }

    /// Number of samples.
    pub fn len(&self) -> usize {
        self.distance_m.len().min(self.elevation_m.len())
    }

    /// True when there are no samples.
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Total ground distance, metres (0 for an empty profile).
    pub fn total_distance_m(&self) -> f64 {
        self.distance_m.last().copied().unwrap_or(0.0)
    }

    /// Mean spacing between samples, metres.
    pub fn step_m(&self) -> f64 {
        match self.len() {
            0 | 1 => 0.0,
            n => self.total_distance_m() / (n - 1) as f64,
        }
    }

    /// Terrain height at an arbitrary distance along the path, by linear interpolation
    /// (clamped to the end samples). `None` for an empty profile.
    pub fn elevation_at(&self, d_m: f64) -> Option<f64> {
        let n = self.len();
        if n == 0 {
            return None;
        }
        if d_m <= self.distance_m[0] {
            return Some(self.elevation_m[0]);
        }
        if d_m >= self.distance_m[n - 1] {
            return Some(self.elevation_m[n - 1]);
        }
        let hi = self.distance_m[..n]
            .partition_point(|&d| d <= d_m)
            .min(n - 1);
        let lo = hi - 1;
        let span = self.distance_m[hi] - self.distance_m[lo];
        let t = if span > 0.0 {
            (d_m - self.distance_m[lo]) / span
        } else {
            0.0
        };
        Some(self.elevation_m[lo] + (self.elevation_m[hi] - self.elevation_m[lo]) * t)
    }
}

/// Samples `n` equally spaced terrain heights from `a` to `b` (both `(lat, lon)` in
/// degrees), end points included. `n` is raised to 2 if smaller.
///
/// Sample positions lie on the spherical great circle; the distance axis is scaled so the
/// total equals the WGS-84 geodesic distance ([`geo::distance_m`]). Samples where the
/// source has no data are filled by linear interpolation between the nearest valid
/// neighbours (nearest value at the ends; 0 m if the whole path has no data) and counted
/// in [`Profile::nodata_count`].
pub fn profile(elev: &dyn Elevation, a: (f64, f64), b: (f64, f64), n: usize) -> Profile {
    let n = n.max(2);
    let total = geo::distance_m(a, b);
    let mut distance_m = Vec::with_capacity(n);
    let mut raw: Vec<Option<f64>> = Vec::with_capacity(n);
    for i in 0..n {
        let t = i as f64 / (n - 1) as f64;
        let p = match i {
            0 => a,
            i if i == n - 1 => b,
            _ => geo::intermediate_point(a, b, t),
        };
        distance_m.push(total * t);
        raw.push(elev.elevation_m(p.0, p.1).filter(|h| h.is_finite()));
    }
    let nodata_count = raw.iter().filter(|h| h.is_none()).count();
    let elevation_m = fill_gaps(&raw, &distance_m);
    Profile {
        start: a,
        end: b,
        distance_m,
        elevation_m,
        nodata_count,
    }
}

fn fill_gaps(raw: &[Option<f64>], dist: &[f64]) -> Vec<f64> {
    let mut out = vec![0.0; raw.len()];
    let mut prev: Option<usize> = None;
    let mut i = 0;
    while i < raw.len() {
        if let Some(h) = raw[i] {
            out[i] = h;
            prev = Some(i);
            i += 1;
            continue;
        }
        // Gap from i to the next valid sample (exclusive).
        let next = (i..raw.len()).find(|&j| raw[j].is_some());
        let end = next.unwrap_or(raw.len());
        for j in i..end {
            out[j] = match (prev, next) {
                (Some(p), Some(q)) => {
                    let (hp, hq) = (out[p], raw[q].unwrap_or(out[p]));
                    let span = dist[q] - dist[p];
                    let t = if span > 0.0 {
                        (dist[j] - dist[p]) / span
                    } else {
                        0.5
                    };
                    hp + (hq - hp) * t
                }
                (Some(p), None) => out[p],
                (None, Some(q)) => raw[q].unwrap_or(0.0),
                (None, None) => 0.0,
            };
        }
        i = end;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Flat;

    struct Holes;
    impl Elevation for Holes {
        fn elevation_m(&self, _lat: f64, lon: f64) -> Option<f64> {
            // Data only at lon <= 0.02 and lon >= 0.08, a ramp in between is expected.
            if lon <= 0.0201 {
                Some(100.0)
            } else if lon >= 0.0799 {
                Some(400.0)
            } else {
                None
            }
        }
    }

    #[test]
    fn flat_profile_has_right_axis() {
        let p = profile(&Flat::new(12.0), (0.0, 0.0), (0.0, 1.0), 101);
        assert_eq!(p.len(), 101);
        assert_eq!(p.distance_m[0], 0.0);
        let want = geo::WGS84_A_M * 1f64.to_radians();
        assert!((p.total_distance_m() - want).abs() < 1e-3);
        assert!((p.step_m() - want / 100.0).abs() < 1e-5);
        assert!(p.elevation_m.iter().all(|&h| h == 12.0));
        assert_eq!(p.nodata_count, 0);
    }

    #[test]
    fn gaps_are_interpolated() {
        let p = profile(&Holes, (0.0, 0.0), (0.0, 0.1), 11);
        assert_eq!(p.nodata_count, 5);
        assert!((p.elevation_m[2] - 100.0).abs() < 1e-9);
        assert!((p.elevation_m[8] - 400.0).abs() < 1e-9);
        assert!((p.elevation_m[5] - 250.0).abs() < 1e-6);
        assert!(p.elevation_m.windows(2).all(|w| w[1] >= w[0]));
    }

    #[test]
    fn edge_gaps_and_all_missing() {
        let d = [0.0, 1.0, 2.0, 3.0];
        assert_eq!(fill_gaps(&[None, Some(5.0), None, None], &d), vec![5.0; 4]);
        assert_eq!(fill_gaps(&[None; 4], &d), vec![0.0; 4]);
    }

    #[test]
    fn elevation_at_interpolates() {
        let p = Profile::from_heights(1000.0, &[0.0, 10.0, 30.0]);
        assert_eq!(p.elevation_at(250.0), Some(5.0));
        assert_eq!(p.elevation_at(750.0), Some(20.0));
        assert_eq!(p.elevation_at(-5.0), Some(0.0));
        assert_eq!(p.elevation_at(5000.0), Some(30.0));
        assert!((geo::distance_m(p.start, p.end) - 1000.0).abs() < 1e-6);
    }

    #[test]
    fn serde_round_trip() {
        let p = Profile::from_heights(1000.0, &[0.0, 10.0, 30.0]);
        let s = serde_json::to_string(&p).unwrap();
        assert_eq!(serde_json::from_str::<Profile>(&s).unwrap(), p);
    }
}
