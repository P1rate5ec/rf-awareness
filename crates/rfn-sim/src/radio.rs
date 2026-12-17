//! Link-budget model: log-distance path loss, thermal noise, detection probability.

/// Free-space path loss at the 1 m reference distance for frequency `f_hz` (dB).
pub fn fspl_1m_db(f_hz: f64) -> f64 {
    20.0 * f_hz.log10() - 147.55
}

/// Log-distance path loss (dB), without shadowing. Distances under 1 m clamp to 1 m.
pub fn path_loss_db(f_hz: f64, dist_m: f64, exponent: f64) -> f64 {
    fspl_1m_db(f_hz) + 10.0 * exponent * dist_m.max(1.0).log10()
}

/// Thermal noise floor (dBm) in bandwidth `bw_hz` with receiver noise figure `nf_db`.
pub fn noise_floor_dbm(bw_hz: f64, nf_db: f64) -> f64 {
    -174.0 + 10.0 * bw_hz.max(1.0).log10() + nf_db
}

/// Margin below which detection is impossible (keeps out-of-range nodes silent).
pub const HARD_CUTOFF_DB: f64 = -8.0;
/// Slope of the logistic detection curve (dB).
pub const PD_SLOPE_DB: f64 = 1.5;

/// Detection probability for a link margin (dB above the 50% point).
///
/// Logistic curve: 50% at 0 dB, ~98% at +6 dB, exactly 0 below [`HARD_CUTOFF_DB`].
pub fn detection_probability(margin_db: f64) -> f64 {
    if margin_db < HARD_CUTOFF_DB {
        return 0.0;
    }
    1.0 / (1.0 + (-margin_db / PD_SLOPE_DB).exp())
}

/// SNR (dB) required for a 50% detection by the SDR energy detector.
pub const SDR_SNR_50_DB: f64 = 6.0;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fspl_matches_textbook() {
        // FSPL at 1 m, 2.4 GHz is ~40.05 dB.
        assert!((fspl_1m_db(2.4e9) - 40.05).abs() < 0.05);
    }

    #[test]
    fn path_loss_monotonic_in_distance_and_exponent() {
        let mut last = 0.0;
        for d in [1.0, 10.0, 100.0, 1000.0, 10_000.0] {
            let pl = path_loss_db(915e6, d, 2.4);
            assert!(pl > last);
            last = pl;
        }
        assert!(path_loss_db(915e6, 500.0, 3.0) > path_loss_db(915e6, 500.0, 2.0));
        // 10x distance adds 10*n dB.
        let diff = path_loss_db(915e6, 1000.0, 2.4) - path_loss_db(915e6, 100.0, 2.4);
        assert!((diff - 24.0).abs() < 1e-9);
    }

    #[test]
    fn noise_floor_1mhz() {
        assert!((noise_floor_dbm(1e6, 6.0) - (-108.0)).abs() < 1e-9);
    }

    #[test]
    fn pd_shape() {
        assert_eq!(detection_probability(-8.1), 0.0);
        assert!((detection_probability(0.0) - 0.5).abs() < 1e-12);
        assert!(detection_probability(6.0) > 0.97);
        let mut last = 0.0;
        for m in -8..20 {
            let p = detection_probability(m as f64);
            assert!(p >= last && p <= 1.0);
            last = p;
        }
    }
}
