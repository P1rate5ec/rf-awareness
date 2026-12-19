//! Health scores, smoothing and the state machine. All formulas are in `MODELS.md`.

use crate::config::{EpisodeConfig, GnssScoreConfig, LinkScoreConfig};
use rfn_types::{GnssFix, LinkState};

fn unit(x: f64, lo: f64, hi: f64) -> f64 {
    if !x.is_finite() || hi == lo {
        return 0.0;
    }
    ((x - lo) / (hi - lo)).clamp(0.0, 1.0)
}

/// Raw (unsmoothed) link score, 0 to 100.
///
/// `100 * (w_lq * LQ/100 + w_snr * margin + w_del * delivery) / (w_lq + w_snr + w_del)`
/// where `margin` ramps from 0 at `snr_floor_db` to 1 at `snr_full_db` and `delivery`
/// is `1 - lost/expected` (falls back to LQ when no packets were expected). A failsafe
/// sample scores 0.
pub fn link_raw_score(
    cfg: &LinkScoreConfig,
    lq_pct: f64,
    snr_db: f64,
    delivery: Option<f64>,
    failsafe: bool,
) -> f64 {
    if failsafe {
        return 0.0;
    }
    let lq = unit(lq_pct, 0.0, 100.0);
    let margin = unit(snr_db, cfg.snr_floor_db, cfg.snr_full_db);
    let del = delivery.map_or(lq, |d| unit(d, 0.0, 1.0));
    let wsum = cfg.weight_lq + cfg.weight_snr + cfg.weight_delivery;
    if wsum <= 0.0 {
        return 0.0;
    }
    (100.0 * (cfg.weight_lq * lq + cfg.weight_snr * margin + cfg.weight_delivery * del) / wsum)
        .clamp(0.0, 100.0)
}

/// Inputs of the GNSS score, in engineering units.
#[derive(Clone, Copy, Debug)]
pub struct GnssInputs {
    pub fix: GnssFix,
    pub sats_used: f64,
    pub hdop: f64,
    pub cn0_dbhz: f64,
    /// Receiver interference indicator 0..=255.
    pub jamming_indicator: f64,
    /// Receiver noise indicator divided by the lowest value seen on this vehicle.
    pub noise_ratio: f64,
}

/// Raw (unsmoothed) GNSS score, 0 to 100. No fix scores 0. The indicator term is the
/// worse of the interference-indicator term and the noise-ratio term.
pub fn gnss_raw_score(cfg: &GnssScoreConfig, x: &GnssInputs) -> f64 {
    let fix = match x.fix {
        GnssFix::None => return 0.0,
        GnssFix::Fix2d => 0.5,
        GnssFix::Fix3d => 1.0,
    };
    let sats = unit(x.sats_used, cfg.sats_min, cfg.sats_full);
    let cn0 = unit(x.cn0_dbhz, cfg.cn0_min_dbhz, cfg.cn0_full_dbhz);
    let hdop = 1.0 - unit(x.hdop, cfg.hdop_good, cfg.hdop_bad);
    let jam = 1.0 - unit(x.jamming_indicator, cfg.jam_ok, cfg.jam_bad);
    let noise = 1.0 - unit(x.noise_ratio, 1.0, cfg.noise_ratio_bad);
    let ind = jam.min(noise);
    let wsum =
        cfg.weight_fix + cfg.weight_sats + cfg.weight_cn0 + cfg.weight_hdop + cfg.weight_indicators;
    if wsum <= 0.0 {
        return 0.0;
    }
    (100.0
        * (cfg.weight_fix * fix
            + cfg.weight_sats * sats
            + cfg.weight_cn0 * cn0
            + cfg.weight_hdop * hdop
            + cfg.weight_indicators * ind)
        / wsum)
        .clamp(0.0, 100.0)
}

/// Time-aware exponential smoothing: `s += (1 - exp(-dt/tau)) * (raw - s)`.
pub fn smooth(prev: Option<f64>, raw: f64, dt_s: f64, tau_s: f64) -> f64 {
    let Some(prev) = prev else {
        return raw.clamp(0.0, 100.0);
    };
    let alpha = if tau_s <= 0.0 {
        1.0
    } else {
        1.0 - (-(dt_s.max(0.0)) / tau_s).exp()
    };
    (prev + alpha * (raw - prev)).clamp(0.0, 100.0)
}

fn classify(cfg: &EpisodeConfig, score: f64) -> LinkState {
    if score < cfg.lost_below {
        LinkState::Lost
    } else if score < cfg.critical_below {
        LinkState::Critical
    } else if score < cfg.degraded_below {
        LinkState::Degraded
    } else {
        LinkState::Good
    }
}

/// State machine with hysteresis. A state worsens as soon as the smoothed score
/// crosses a threshold and improves only once the score clears the threshold by
/// `hysteresis`. `forced_lost` (failsafe or stale data) forces Lost.
pub fn next_state(cfg: &EpisodeConfig, cur: LinkState, score: f64, forced_lost: bool) -> LinkState {
    if forced_lost {
        return LinkState::Lost;
    }
    let now = classify(cfg, score);
    if now >= cur {
        return now;
    }
    let cautious = classify(cfg, score - cfg.hysteresis.max(0.0));
    if cautious < cur { cautious } else { cur }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn link_score_worked_examples() {
        let c = LinkScoreConfig::default();
        // Perfect link.
        assert!((link_raw_score(&c, 100.0, 20.0, Some(1.0), false) - 100.0).abs() < 1e-9);
        // LQ 70 %, SNR 6 dB (half margin), 30 % loss:
        // 100 * (0.5*0.7 + 0.3*0.5 + 0.2*0.7) = 64.
        assert!((link_raw_score(&c, 70.0, 6.0, Some(0.7), false) - 64.0).abs() < 1e-9);
        assert_eq!(link_raw_score(&c, 100.0, 20.0, Some(1.0), true), 0.0);
    }

    #[test]
    fn gnss_score_worked_examples() {
        let c = GnssScoreConfig::default();
        let good = GnssInputs {
            fix: GnssFix::Fix3d,
            sats_used: 14.0,
            hdop: 0.8,
            cn0_dbhz: 42.0,
            jamming_indicator: 10.0,
            noise_ratio: 1.0,
        };
        assert!((gnss_raw_score(&c, &good) - 100.0).abs() < 1e-9);
        // 7 sats (0.5), C/N0 32.5 (0.5), HDOP 3 (0.5), indicator 120 (0.5), 3D fix:
        // 100 * (0.25 + 0.10 + 0.125 + 0.075 + 0.075) = 62.5.
        let mid = GnssInputs {
            sats_used: 7.0,
            hdop: 3.0,
            cn0_dbhz: 32.5,
            jamming_indicator: 120.0,
            ..good
        };
        assert!((gnss_raw_score(&c, &mid) - 62.5).abs() < 1e-9);
        let none = GnssInputs {
            fix: GnssFix::None,
            ..good
        };
        assert_eq!(gnss_raw_score(&c, &none), 0.0);
    }

    #[test]
    fn smoothing_step_response() {
        // After one time constant a step is 1 - 1/e = 63.2 % complete.
        let s = smooth(Some(100.0), 0.0, 3.0, 3.0);
        assert!((s - 100.0 * (-1.0f64).exp()).abs() < 1e-9);
    }

    #[test]
    fn hysteresis_band() {
        let c = EpisodeConfig::default();
        assert_eq!(
            next_state(&c, LinkState::Good, 69.9, false),
            LinkState::Degraded
        );
        assert_eq!(
            next_state(&c, LinkState::Degraded, 72.0, false),
            LinkState::Degraded
        );
        assert_eq!(
            next_state(&c, LinkState::Degraded, 75.0, false),
            LinkState::Good
        );
        assert_eq!(
            next_state(&c, LinkState::Lost, 44.0, false),
            LinkState::Critical
        );
        assert_eq!(
            next_state(&c, LinkState::Lost, 80.0, false),
            LinkState::Good
        );
        assert_eq!(next_state(&c, LinkState::Good, 99.0, true), LinkState::Lost);
    }
}
