//! Constant-velocity Kalman filter in local ENU.
//!
//! The three axes are filtered independently (each a 2-state `[position, velocity]`
//! filter with white-acceleration process noise). With a diagonal measurement covariance
//! and per-axis process noise this is exactly equivalent to the full 6-state filter, and
//! much easier to read and audit.

use crate::geo::Enu;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq)]
struct Axis {
    x: f64,
    v: f64,
    /// Covariance `[[pxx, pxv], [pxv, pvv]]`.
    p: [[f64; 2]; 2],
}

impl Axis {
    fn new(x: f64, pos_var: f64, vel_var: f64) -> Self {
        Self {
            x,
            v: 0.0,
            p: [[pos_var, 0.0], [0.0, vel_var]],
        }
    }

    /// Predict forward `dt` seconds; `q` is the acceleration noise spectral density (m^2/s^3).
    fn predict(&mut self, dt: f64, q: f64) {
        if dt <= 0.0 {
            return;
        }
        self.x += self.v * dt;
        let [[a, b], [_, d]] = self.p;
        // P = F P F^T + Q with F = [[1, dt], [0, 1]].
        let a2 = a + 2.0 * dt * b + dt * dt * d;
        let b2 = b + dt * d;
        let d2 = d;
        let (dt2, dt3) = (dt * dt, dt * dt * dt);
        self.p = [
            [a2 + q * dt3 / 3.0, b2 + q * dt2 / 2.0],
            [b2 + q * dt2 / 2.0, d2 + q * dt],
        ];
    }

    /// Scalar measurement update; `idx` 0 = position, 1 = velocity.
    fn update(&mut self, idx: usize, z: f64, r: f64) {
        let s = self.p[idx][idx] + r;
        if s <= 0.0 || !z.is_finite() {
            return;
        }
        let k = [self.p[0][idx] / s, self.p[1][idx] / s];
        let innov = z - if idx == 0 { self.x } else { self.v };
        self.x += k[0] * innov;
        self.v += k[1] * innov;
        let row = [self.p[idx][0], self.p[idx][1]];
        for (i, ki) in k.iter().enumerate() {
            for (j, rj) in row.iter().enumerate() {
                self.p[i][j] -= ki * rj;
            }
        }
        // Keep symmetric against rounding drift.
        let off = 0.5 * (self.p[0][1] + self.p[1][0]);
        self.p[0][1] = off;
        self.p[1][0] = off;
    }
}

/// Tuning for [`CvKalman`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct KalmanConfig {
    /// White-acceleration spectral density, m^2/s^3 (small multirotor: ~1-4).
    pub accel_noise: f64,
    /// Remote ID horizontal position standard deviation, metres.
    pub pos_std_m: f64,
    /// Remote ID vertical position standard deviation, metres.
    pub alt_std_m: f64,
    /// Remote ID speed standard deviation, m/s.
    pub vel_std_mps: f64,
}

impl Default for KalmanConfig {
    fn default() -> Self {
        Self {
            accel_noise: 2.0,
            pos_std_m: 5.0,
            alt_std_m: 10.0,
            vel_std_mps: 1.0,
        }
    }
}

/// Snapshot of filter state, exported on tracks.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct KfState {
    pub pos: Enu,
    pub vel: Enu,
    /// 1-sigma horizontal position uncertainty, metres.
    pub pos_std_m: f64,
    /// Whether altitude has ever been measured (otherwise `pos.u` is meaningless).
    pub vertical_observed: bool,
}

/// Constant-velocity Kalman filter over E, N, U.
#[derive(Clone, Debug)]
pub struct CvKalman {
    axes: [Axis; 3],
    cfg: KalmanConfig,
    vertical_observed: bool,
}

impl CvKalman {
    /// Initialise at `pos`; `has_alt` says whether `pos.u` is a real measurement.
    pub fn new(cfg: KalmanConfig, pos: Enu, has_alt: bool) -> Self {
        let pv = cfg.pos_std_m * cfg.pos_std_m;
        let av = if has_alt {
            cfg.alt_std_m * cfg.alt_std_m
        } else {
            1e6
        };
        let vv = 20.0 * 20.0; // unknown initial velocity, ~20 m/s 1-sigma
        Self {
            axes: [
                Axis::new(pos.e, pv, vv),
                Axis::new(pos.n, pv, vv),
                Axis::new(pos.u, av, vv),
            ],
            cfg,
            vertical_observed: has_alt,
        }
    }

    pub fn predict(&mut self, dt: f64) {
        for a in &mut self.axes {
            a.predict(dt, self.cfg.accel_noise);
        }
    }

    /// Position measurement. `has_alt = false` updates E/N only.
    pub fn update_position(&mut self, z: Enu, has_alt: bool) {
        let r = self.cfg.pos_std_m * self.cfg.pos_std_m;
        self.axes[0].update(0, z.e, r);
        self.axes[1].update(0, z.n, r);
        if has_alt {
            if !self.vertical_observed {
                // First altitude fix: re-seed the vertical axis instead of blending with junk.
                self.axes[2] = Axis::new(z.u, self.cfg.alt_std_m * self.cfg.alt_std_m, 25.0);
                self.vertical_observed = true;
            } else {
                self.axes[2].update(0, z.u, self.cfg.alt_std_m * self.cfg.alt_std_m);
            }
        }
    }

    /// Horizontal velocity measurement (east, north), m/s.
    pub fn update_velocity_en(&mut self, ve: f64, vn: f64) {
        let r = self.cfg.vel_std_mps * self.cfg.vel_std_mps;
        self.axes[0].update(1, ve, r);
        self.axes[1].update(1, vn, r);
    }

    /// Vertical velocity measurement (up positive), m/s.
    pub fn update_velocity_u(&mut self, vu: f64) {
        let r = self.cfg.vel_std_mps * self.cfg.vel_std_mps;
        self.axes[2].update(1, vu, r);
    }

    pub fn state(&self) -> KfState {
        let [e, n, u] = &self.axes;
        KfState {
            pos: Enu::new(e.x, n.x, u.x),
            vel: Enu::new(e.v, n.v, u.v),
            pos_std_m: (e.p[0][0] + n.p[0][0]).max(0.0).sqrt(),
            vertical_observed: self.vertical_observed,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stationary_target_converges() {
        let mut kf = CvKalman::new(KalmanConfig::default(), Enu::new(10.0, 20.0, 0.0), false);
        for _ in 0..50 {
            kf.predict(1.0);
            kf.update_position(Enu::new(10.0, 20.0, 0.0), false);
        }
        let s = kf.state();
        assert!((s.pos.e - 10.0).abs() < 0.01 && (s.pos.n - 20.0).abs() < 0.01);
        assert!(s.vel.e.abs() < 0.01);
        assert!(s.pos_std_m < 7.0, "{s:?}");
    }

    #[test]
    fn learns_velocity_from_positions_alone() {
        let mut kf = CvKalman::new(KalmanConfig::default(), Enu::default(), false);
        for k in 1..=60 {
            kf.predict(1.0);
            kf.update_position(Enu::new(8.0 * f64::from(k), 0.0, 0.0), false);
        }
        assert!((kf.state().vel.e - 8.0).abs() < 0.2, "{:?}", kf.state());
    }
}
