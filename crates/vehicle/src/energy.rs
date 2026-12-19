//! Battery integration and the caller-supplied power model hook.

use crate::{BatteryState, VehicleError};
use serde::{Deserialize, Serialize};

/// Electrical power drawn from the battery as a function of flight condition.
///
/// The caller supplies this (for example from the `drone-build` crate). Any
/// `Fn(airspeed_mps, climb_rate_mps) -> watts` closure that is `Send` works.
pub trait PowerModel: Send {
    /// Power in watts at the given airspeed (m/s, horizontal, relative to the air) and
    /// climb rate (m/s, up positive).
    fn power_w(&self, airspeed_mps: f64, climb_rate_mps: f64) -> f64;
}

impl<F> PowerModel for F
where
    F: Fn(f64, f64) -> f64 + Send,
{
    fn power_w(&self, airspeed_mps: f64, climb_rate_mps: f64) -> f64 {
        self(airspeed_mps, climb_rate_mps)
    }
}

/// A placeholder power curve: `hover_w + drag_w_per_mps3 * v^3 + climb_w_per_mps * max(climb, 0)`.
///
/// It has the right shape for a rough estimate (constant hover power, parasitic power
/// growing with the cube of airspeed, extra power to climb) but it is not fitted to any
/// airframe. Prefer a curve from measured data or from `drone-build`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SimplePower {
    /// Power in hover, W.
    pub hover_w: f64,
    /// Parasitic power coefficient, W per (m/s)^3.
    pub drag_w_per_mps3: f64,
    /// Extra power per m/s of climb, W per (m/s).
    pub climb_w_per_mps: f64,
}

impl PowerModel for SimplePower {
    fn power_w(&self, airspeed_mps: f64, climb_rate_mps: f64) -> f64 {
        self.hover_w
            + self.drag_w_per_mps3 * airspeed_mps * airspeed_mps * airspeed_mps
            + self.climb_w_per_mps * climb_rate_mps.max(0.0)
    }
}

/// Battery parameters for the built-in energy integration.
///
/// The model is an energy bucket: remaining energy falls by `power * dt`, voltage is a
/// straight line from `voltage_full_v` at 100 % to `voltage_empty_v` at 0 %, and current
/// is `power / voltage`. No internal resistance, no temperature or rate effects.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BatteryConfig {
    /// Usable energy when full, Wh.
    pub capacity_wh: f64,
    /// Voltage at 100 %, V.
    pub voltage_full_v: f64,
    /// Voltage at 0 %, V.
    pub voltage_empty_v: f64,
    /// State of charge at the start, percent.
    pub initial_remaining_pct: f64,
    /// Fixed temperature to report, degrees Celsius. Not modelled.
    #[serde(default)]
    pub temperature_c: Option<f64>,
}

#[derive(Debug, Clone)]
pub(crate) struct Battery {
    cfg: BatteryConfig,
    remaining_wh: f64,
    used_wh: f64,
    last_power_w: f64,
}

impl Battery {
    pub(crate) fn new(cfg: BatteryConfig) -> Result<Self, VehicleError> {
        let ok = cfg.capacity_wh.is_finite()
            && cfg.capacity_wh > 0.0
            && cfg.voltage_empty_v.is_finite()
            && cfg.voltage_empty_v > 0.0
            && cfg.voltage_full_v.is_finite()
            && cfg.voltage_full_v >= cfg.voltage_empty_v
            && (0.0..=100.0).contains(&cfg.initial_remaining_pct)
            && cfg.temperature_c.is_none_or(f64::is_finite);
        if !ok {
            return Err(VehicleError::InvalidConfig(
                "battery: capacity > 0, 0 < v_empty <= v_full, 0 <= initial pct <= 100".into(),
            ));
        }
        Ok(Self {
            cfg,
            remaining_wh: cfg.capacity_wh * cfg.initial_remaining_pct / 100.0,
            used_wh: 0.0,
            last_power_w: 0.0,
        })
    }

    /// Draw `power_w` for `dt` seconds. Negative or non-finite power is treated as zero
    /// (no regeneration). An empty battery stays at zero; the vehicle is not stopped.
    pub(crate) fn step(&mut self, power_w: f64, dt: f64) {
        let p = if power_w.is_finite() && power_w > 0.0 {
            power_w
        } else {
            0.0
        };
        let e = (p * dt / 3600.0).min(self.remaining_wh);
        self.remaining_wh -= e;
        self.used_wh += e;
        self.last_power_w = p;
    }

    pub(crate) fn used_wh(&self) -> f64 {
        self.used_wh
    }

    pub(crate) fn state(&self) -> BatteryState {
        let soc = self.remaining_wh / self.cfg.capacity_wh;
        let v =
            self.cfg.voltage_empty_v + (self.cfg.voltage_full_v - self.cfg.voltage_empty_v) * soc;
        BatteryState {
            voltage_v: Some(v),
            current_a: Some(self.last_power_w / v),
            remaining_pct: Some(100.0 * soc),
            temperature_c: self.cfg.temperature_c,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn constant_power_drains_capacity_in_the_expected_time() {
        // 100 Wh at 200 W lasts exactly half an hour.
        let cfg = BatteryConfig {
            capacity_wh: 100.0,
            voltage_full_v: 16.8,
            voltage_empty_v: 13.2,
            initial_remaining_pct: 100.0,
            temperature_c: Some(20.0),
        };
        let mut b = Battery::new(cfg).unwrap();
        for _ in 0..900 {
            b.step(200.0, 1.0);
        }
        let s = b.state();
        assert!((s.remaining_pct.unwrap() - 50.0).abs() < 1e-9);
        assert!((s.voltage_v.unwrap() - 15.0).abs() < 1e-9);
        assert!((s.current_a.unwrap() - 200.0 / 15.0).abs() < 1e-9);
        for _ in 0..1000 {
            b.step(200.0, 1.0);
        }
        assert_eq!(b.state().remaining_pct.unwrap(), 0.0);
        assert!((b.used_wh() - 100.0).abs() < 1e-9);
        b.step(f64::NAN, 1.0);
        b.step(-50.0, 1.0);
        assert!(b.state().voltage_v.unwrap().is_finite());
    }
}
