//! Propagation seam: the path-loss model the simulator uses, behind a trait object.
//!
//! The default is the site's log-distance model ([`LogDistance`]). The integrator can
//! swap in a terrain-aware model with [`crate::Simulator::set_path_model`]; positions
//! are local east/north/up metres relative to the site origin
//! ([`crate::Simulator::origin`] gives the WGS-84 origin to convert back).

use crate::radio;

/// Local east, north, up position (m) relative to the site origin.
pub type Enu = [f64; 3];

/// Straight-line distance between two local positions (m).
pub fn distance_m(a: Enu, b: Enu) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

/// Median path loss between two points. Shadowing is added by the simulator, not here.
///
/// Implementations must be pure (same inputs, same answer) so runs stay deterministic.
pub trait PathModel: Send + Sync {
    /// Short stable name, for logs and reports.
    fn name(&self) -> &str;
    /// Median path loss in dB (positive) at `f_hz` between `tx` and `rx`.
    fn path_loss_db(&self, f_hz: f64, tx: Enu, rx: Enu) -> f64;
}

/// Log-distance path loss: free-space loss at 1 m plus `10 n log10(d)`.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LogDistance {
    /// Path-loss exponent n (2 = free space).
    pub exponent: f64,
}

impl PathModel for LogDistance {
    fn name(&self) -> &str {
        "log-distance"
    }
    fn path_loss_db(&self, f_hz: f64, tx: Enu, rx: Enu) -> f64 {
        radio::path_loss_db(f_hz, distance_m(tx, rx), self.exponent)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn log_distance_with_n2_is_free_space() {
        // Friis free-space loss at 2.4 GHz over 1 km: 20 log10(4 pi d f / c) = 100.05 dB.
        let m = LogDistance { exponent: 2.0 };
        let pl = m.path_loss_db(2.4e9, [0.0; 3], [1000.0, 0.0, 0.0]);
        assert!((pl - 100.05).abs() < 0.05, "{pl}");
    }
}
