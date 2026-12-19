//! Constant wind plus seeded turbulence (first-order Gauss-Markov process per axis).

use crate::VehicleError;
use crate::math::exp;
use crate::rng::SplitMix64;
use serde::{Deserialize, Serialize};

/// Wind acting on a vehicle.
///
/// The mean wind is the velocity of the air mass, i.e. the direction the wind blows
/// **towards** (a wind "from the west" has a positive east component). Turbulence is a
/// horizontal first-order Gauss-Markov (Ornstein-Uhlenbeck) process on each axis with
/// standard deviation `turbulence_sigma_mps` and correlation time `turbulence_tau_s`,
/// drawn from a generator seeded with `seed`. This is a plain coloured-noise gust, not
/// the Dryden or von Karman spectrum.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct WindConfig {
    /// East component of the mean air-mass velocity, m/s.
    pub east_mps: f64,
    /// North component of the mean air-mass velocity, m/s.
    pub north_mps: f64,
    /// Standard deviation of each horizontal turbulence component, m/s. 0 disables it.
    pub turbulence_sigma_mps: f64,
    /// Correlation time of the turbulence, s.
    pub turbulence_tau_s: f64,
    /// Seed for the turbulence generator.
    pub seed: u64,
}

impl Default for WindConfig {
    fn default() -> Self {
        Self {
            east_mps: 0.0,
            north_mps: 0.0,
            turbulence_sigma_mps: 0.0,
            turbulence_tau_s: 3.0,
            seed: 0,
        }
    }
}

#[derive(Debug, Clone)]
pub(crate) struct Wind {
    cfg: WindConfig,
    rng: SplitMix64,
    turb: [f64; 2],
    decay: f64,
    kick: f64,
}

impl Wind {
    pub(crate) fn new(cfg: WindConfig, dt: f64) -> Result<Self, VehicleError> {
        let ok = cfg.east_mps.is_finite()
            && cfg.north_mps.is_finite()
            && cfg.turbulence_sigma_mps.is_finite()
            && cfg.turbulence_sigma_mps >= 0.0
            && cfg.turbulence_tau_s.is_finite()
            && cfg.turbulence_tau_s > 0.0;
        if !ok {
            return Err(VehicleError::InvalidConfig(
                "wind: components must be finite, sigma >= 0, tau > 0".into(),
            ));
        }
        // Exact discretisation of the OU process, so the statistics do not depend on dt.
        let decay = exp(-dt / cfg.turbulence_tau_s);
        let kick = cfg.turbulence_sigma_mps * (1.0 - decay * decay).sqrt();
        Ok(Self {
            cfg,
            rng: SplitMix64::new(cfg.seed),
            turb: [0.0, 0.0],
            decay,
            kick,
        })
    }

    /// Advance the turbulence by one step.
    pub(crate) fn step(&mut self) {
        if self.cfg.turbulence_sigma_mps > 0.0 {
            for t in &mut self.turb {
                *t = *t * self.decay + self.kick * self.rng.gaussian();
            }
        }
    }

    pub(crate) fn mean(&self) -> [f64; 2] {
        [self.cfg.east_mps, self.cfg.north_mps]
    }

    pub(crate) fn turbulence(&self) -> [f64; 2] {
        self.turb
    }

    /// Total horizontal air-mass velocity, east and north, m/s.
    pub(crate) fn total(&self) -> [f64; 2] {
        [
            self.cfg.east_mps + self.turb[0],
            self.cfg.north_mps + self.turb[1],
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn turbulence_has_configured_spread_and_is_seeded() {
        let cfg = WindConfig {
            turbulence_sigma_mps: 1.5,
            turbulence_tau_s: 2.0,
            seed: 42,
            ..Default::default()
        };
        let mut a = Wind::new(cfg, 0.02).unwrap();
        let mut b = Wind::new(cfg, 0.02).unwrap();
        let n = 500_000;
        let mut s2 = 0.0;
        for _ in 0..n {
            a.step();
            b.step();
            assert_eq!(a.turbulence(), b.turbulence());
            s2 += a.turbulence()[0] * a.turbulence()[0];
        }
        let sigma = (s2 / n as f64).sqrt();
        assert!((sigma - 1.5).abs() < 0.1, "sigma {sigma}");
        let mut c = Wind::new(WindConfig { seed: 43, ..cfg }, 0.02).unwrap();
        c.step();
        let mut d = Wind::new(cfg, 0.02).unwrap();
        d.step();
        assert_ne!(c.turbulence(), d.turbulence());
    }
}
