//! Configuration with documented defaults. Every number here is a tunable heuristic,
//! not a standard; `MODELS.md` says where each default comes from.

use crate::geo::LatLon;
use rfn_types::LinkKind;
use serde::{Deserialize, Serialize};

/// Link score weights and scaling. Weights are normalised by their sum.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct LinkScoreConfig {
    pub weight_lq: f64,
    pub weight_snr: f64,
    pub weight_delivery: f64,
    /// SNR (dB) at or below which the SNR-margin term is 0.
    pub snr_floor_db: f64,
    /// SNR (dB) at or above which the SNR-margin term is 1.
    pub snr_full_db: f64,
}

impl Default for LinkScoreConfig {
    fn default() -> Self {
        Self {
            weight_lq: 0.5,
            weight_snr: 0.3,
            weight_delivery: 0.2,
            snr_floor_db: 0.0,
            snr_full_db: 12.0,
        }
    }
}

/// GNSS score weights and scaling. Weights are normalised by their sum.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct GnssScoreConfig {
    pub weight_fix: f64,
    pub weight_sats: f64,
    pub weight_cn0: f64,
    pub weight_hdop: f64,
    pub weight_indicators: f64,
    /// Satellites used: term is 0 at `sats_min`, 1 at `sats_full`.
    pub sats_min: f64,
    pub sats_full: f64,
    /// Mean C/N0 (dB-Hz): term is 0 at `cn0_min_dbhz`, 1 at `cn0_full_dbhz`.
    pub cn0_min_dbhz: f64,
    pub cn0_full_dbhz: f64,
    /// HDOP: term is 1 at `hdop_good`, 0 at `hdop_bad`.
    pub hdop_good: f64,
    pub hdop_bad: f64,
    /// Receiver interference indicator (0..=255): term is 1 at `jam_ok`, 0 at `jam_bad`.
    pub jam_ok: f64,
    pub jam_bad: f64,
    /// Receiver noise indicator relative to the lowest value seen on this vehicle:
    /// term is 1 at ratio 1.0 and 0 at this ratio.
    pub noise_ratio_bad: f64,
}

impl Default for GnssScoreConfig {
    fn default() -> Self {
        Self {
            weight_fix: 0.25,
            weight_sats: 0.20,
            weight_cn0: 0.25,
            weight_hdop: 0.15,
            weight_indicators: 0.15,
            sats_min: 4.0,
            sats_full: 10.0,
            cn0_min_dbhz: 25.0,
            cn0_full_dbhz: 40.0,
            hdop_good: 1.0,
            hdop_bad: 5.0,
            jam_ok: 40.0,
            jam_bad: 200.0,
            noise_ratio_bad: 2.0,
        }
    }
}

/// Smoothing, state thresholds and episode rules.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct EpisodeConfig {
    /// Time constant (s) of the exponential smoothing of the raw score.
    pub smoothing_tau_s: f64,
    /// Smoothed score below this is Degraded.
    pub degraded_below: f64,
    /// Smoothed score below this is Critical.
    pub critical_below: f64,
    /// Smoothed score below this is Lost.
    pub lost_below: f64,
    /// A state only improves once the score clears its threshold by this margin.
    pub hysteresis: f64,
    /// No sample for this long (s) means Lost (applied by `Engine::tick`).
    pub stale_timeout_s: f64,
    /// Episodes shorter than this (s) are dropped.
    pub min_episode_s: f64,
    /// An episode closes after this long (s) back in Good; shorter gaps are merged.
    pub merge_gap_s: f64,
}

impl Default for EpisodeConfig {
    fn default() -> Self {
        Self {
            smoothing_tau_s: 3.0,
            degraded_below: 70.0,
            critical_below: 40.0,
            lost_below: 10.0,
            hysteresis: 5.0,
            stale_timeout_s: 5.0,
            min_episode_s: 3.0,
            merge_gap_s: 5.0,
        }
    }
}

/// Likely-cause attribution settings.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct AttributionConfig {
    /// Nodes within this ground distance (m) of the episode's mean position count as
    /// "near the vehicle". Nodes count regardless when the vehicle position is unknown.
    pub node_radius_m: f64,
    /// Baseline window before an episode: from `pre_window_s` to `pre_guard_s` before
    /// its start (the guard skips the smoothing lag).
    pub pre_window_s: f64,
    pub pre_guard_s: f64,
    /// How far back (s) the quiet-floor and strongest-signal references look.
    pub reference_window_s: f64,
    /// Context events this far (s) outside the episode still count.
    pub context_pad_s: f64,
    /// Softmax temperature over the evidence scores.
    pub temperature: f64,
    /// Fixed evidence score of the "not determined" class.
    pub unknown_score: f64,
    /// Best-class probability below this reports `Unknown`.
    pub min_confidence: f64,
    /// Confidence never exceeds this (R14).
    pub max_confidence: f64,
    /// Confidence cap when no node data was available (logs only).
    pub max_confidence_logs_only: f64,
    /// Implied-noise-floor rise (dB) that counts as interference evidence.
    pub noise_rise_db: f64,
    /// Detections at most this wide (Hz) are "narrow".
    pub narrow_bw_hz: f64,
    /// Wi-Fi frames per second on an overlapping channel that count as busy.
    pub wifi_busy_fps: f64,
    /// Links assumed to hop in frequency (partial LQ loss rule).
    pub hopping_links: Vec<LinkKind>,
    /// Minimum simulated/log time (s) between live re-attributions of an open episode.
    pub live_period_s: f64,
}

impl Default for AttributionConfig {
    fn default() -> Self {
        Self {
            node_radius_m: 5_000.0,
            pre_window_s: 20.0,
            pre_guard_s: 5.0,
            reference_window_s: 600.0,
            context_pad_s: 5.0,
            temperature: 1.25,
            unknown_score: 1.0,
            min_confidence: 0.40,
            max_confidence: 0.95,
            max_confidence_logs_only: 0.75,
            noise_rise_db: 3.0,
            narrow_bw_hz: 2.0e6,
            wifi_busy_fps: 150.0,
            hopping_links: vec![LinkKind::Control, LinkKind::Telemetry],
            live_period_s: 1.0,
        }
    }
}

/// Engine configuration.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Config {
    pub link: LinkScoreConfig,
    pub gnss: GnssScoreConfig,
    pub episode: EpisodeConfig,
    pub attribution: AttributionConfig,
    /// Ground station position, for the distance trend. When absent, the first logged
    /// position of each vehicle is used (assumes take-off beside the ground station).
    pub ground_station: Option<LatLon>,
}
