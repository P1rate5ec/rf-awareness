//! Fixed-step clock: maps absolute time to a whole number of steps, so results do not
//! depend on how often the caller advances.

use crate::VehicleError;

#[derive(Debug, Clone)]
pub(crate) struct StepClock {
    dt: f64,
    steps: u64,
    last_t: f64,
}

impl StepClock {
    pub(crate) fn new(dt: f64) -> Result<Self, VehicleError> {
        if !(dt.is_finite() && (1e-4..=1.0).contains(&dt)) {
            return Err(VehicleError::InvalidConfig(
                "dt_s must be within 0.0001..=1".into(),
            ));
        }
        Ok(Self {
            dt,
            steps: 0,
            last_t: 0.0,
        })
    }

    pub(crate) fn dt(&self) -> f64 {
        self.dt
    }

    /// Time of the current state.
    pub(crate) fn time(&self) -> f64 {
        self.steps as f64 * self.dt
    }

    /// Number of steps to run to reach `t_s`.
    pub(crate) fn steps_until(&mut self, t_s: f64) -> Result<u64, VehicleError> {
        if !t_s.is_finite() || t_s < 0.0 || t_s + 1e-9 < self.last_t {
            return Err(VehicleError::InvalidTime {
                t_s,
                last_t_s: self.last_t,
            });
        }
        self.last_t = self.last_t.max(t_s);
        let target = (t_s / self.dt + 1e-6).floor() as u64;
        Ok(target.saturating_sub(self.steps))
    }

    pub(crate) fn tick(&mut self) {
        self.steps += 1;
    }
}
