//! TOML rule configuration.
//!
//! ```toml
//! [quiet_hours]            # optional: only alerts >= min_severity during these hours
//! start = "22:00"
//! end = "06:00"
//! utc_offset_minutes = -300
//! min_severity = "high"
//!
//! [[rule]]
//! id = "nc-drone"
//! kind = "drone_without_remote_id"
//! severity = "high"
//! cooldown_s = 120
//! sinks = ["log", "ptt-north"]
//! min_duration_s = 5
//! bands = ["Ism2400", "Ism900"]   # empty / absent = all bands
//!
//! [[rule]]
//! id = "north-gate"
//! kind = "drone_in_zone"
//! zone = "north gate"
//! polygon = [[43.851, -79.021], [43.852, -79.021], [43.852, -79.019], [43.851, -79.019]]
//!
//! [[rule]]
//! id = "gnss"
//! kind = "floor_rise"
//! bands = ["GnssL1"]
//! min_delta_db = 10
//! min_duration_ms = 5000
//!
//! [[rule]]
//! id = "offline"
//! kind = "node_offline"
//! timeout_s = 120
//! ```

use rfn_types::Band;
use serde::{Deserialize, Serialize};
use std::collections::HashSet;

/// Alert severity, ordered.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Severity {
    Info,
    Low,
    Medium,
    High,
    Critical,
}

/// Whole alert configuration file.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AlertConfig {
    #[serde(default)]
    pub quiet_hours: Option<QuietHours>,
    #[serde(default, rename = "rule")]
    pub rules: Vec<RuleConfig>,
}

/// During quiet hours only alerts at or above `min_severity` are raised.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct QuietHours {
    /// Local time "HH:MM".
    pub start: String,
    /// Local time "HH:MM" (exclusive). May be earlier than `start` (wraps midnight).
    pub end: String,
    /// Site local time offset from UTC, minutes. TODO(phase1): IANA time zones / DST.
    #[serde(default)]
    pub utc_offset_minutes: i32,
    pub min_severity: Severity,
}

impl QuietHours {
    fn parse_hhmm(s: &str) -> Option<u32> {
        let (h, m) = s.split_once(':')?;
        let (h, m): (u32, u32) = (h.trim().parse().ok()?, m.trim().parse().ok()?);
        (h < 24 && m < 60).then_some(h * 60 + m)
    }

    /// Whether `unix_ns` falls inside the quiet window.
    pub fn contains(&self, unix_ns: u64) -> bool {
        let (Some(s), Some(e)) = (Self::parse_hhmm(&self.start), Self::parse_hhmm(&self.end))
        else {
            return false;
        };
        let minutes = (unix_ns / 60_000_000_000) as i64 + i64::from(self.utc_offset_minutes);
        let m = minutes.rem_euclid(1440) as u32;
        if s <= e {
            m >= s && m < e
        } else {
            m >= s || m < e
        }
    }
}

fn default_severity() -> Severity {
    Severity::Medium
}
fn default_cooldown() -> u64 {
    120
}
fn default_true() -> bool {
    true
}
fn default_min_duration() -> f64 {
    5.0
}
fn default_delta() -> f64 {
    10.0
}

/// One rule.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RuleConfig {
    pub id: String,
    #[serde(default = "default_severity")]
    pub severity: Severity,
    /// Same rule + same subject (track / node) fires at most once per cooldown.
    #[serde(default = "default_cooldown")]
    pub cooldown_s: u64,
    /// Sink ids to deliver to.
    #[serde(default)]
    pub sinks: Vec<String>,
    #[serde(default = "default_true")]
    pub respect_quiet_hours: bool,
    #[serde(flatten)]
    pub condition: Condition,
}

/// Rule condition, selected by `kind`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Condition {
    /// Drone-like RF emitter, confirmed, with no matching Remote ID track.
    DroneWithoutRemoteId {
        #[serde(default)]
        bands: Vec<Band>,
        #[serde(default = "default_min_duration")]
        min_duration_s: f64,
    },
    /// Remote ID drone (optionally RF emitter centroid) inside a polygon.
    DroneInZone {
        zone: String,
        /// `[lat, lon]` vertices in degrees, in order; closing vertex optional.
        polygon: Vec<[f64; 2]>,
        /// Also test RF-only emitter centroids (coarse). Default false.
        #[serde(default)]
        include_rf_emitters: bool,
    },
    /// Noise-floor rise (possible interference) in a band.
    FloorRise {
        #[serde(default)]
        bands: Vec<Band>,
        #[serde(default = "default_delta")]
        min_delta_db: f64,
        #[serde(default)]
        min_duration_ms: u32,
    },
    /// No `Health` event from a node for `timeout_s`.
    NodeOffline { timeout_s: f64 },
}

/// Configuration errors.
#[derive(Debug, thiserror::Error)]
pub enum ConfigError {
    #[error("TOML: {0}")]
    Toml(#[from] toml::de::Error),
    #[error("rule {0}: {1}")]
    Invalid(String, String),
    #[error("duplicate rule id {0}")]
    Duplicate(String),
}

impl AlertConfig {
    pub fn from_toml(s: &str) -> Result<Self, ConfigError> {
        let cfg: AlertConfig = toml::from_str(s)?;
        cfg.validate()?;
        Ok(cfg)
    }

    pub fn validate(&self) -> Result<(), ConfigError> {
        let mut seen = HashSet::new();
        for r in &self.rules {
            if !seen.insert(r.id.as_str()) {
                return Err(ConfigError::Duplicate(r.id.clone()));
            }
            let bad = |m: &str| Err(ConfigError::Invalid(r.id.clone(), m.to_owned()));
            match &r.condition {
                Condition::DroneInZone { polygon, .. } => {
                    if crate::geofence::Polygon::new(polygon).is_none() {
                        return bad("polygon needs >= 3 distinct valid [lat, lon] vertices");
                    }
                }
                Condition::NodeOffline { timeout_s }
                    if !timeout_s.is_finite() || *timeout_s <= 0.0 =>
                {
                    return bad("timeout_s must be > 0");
                }
                Condition::DroneWithoutRemoteId { min_duration_s, .. }
                    if !min_duration_s.is_finite() || *min_duration_s < 0.0 =>
                {
                    return bad("min_duration_s must be >= 0");
                }
                _ => {}
            }
        }
        if let Some(q) = &self.quiet_hours
            && (QuietHours::parse_hhmm(&q.start).is_none()
                || QuietHours::parse_hhmm(&q.end).is_none())
        {
            return Err(ConfigError::Invalid(
                "quiet_hours".into(),
                "start/end must be HH:MM".into(),
            ));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn qh(start: &str, end: &str, off: i32) -> QuietHours {
        QuietHours {
            start: start.into(),
            end: end.into(),
            utc_offset_minutes: off,
            min_severity: Severity::High,
        }
    }
    fn at(h: u64, m: u64) -> u64 {
        // 2027-01-15 00:00 UTC + h:m
        1_800_000_000_000_000_000 / 86_400_000_000_000 * 86_400_000_000_000
            + (h * 60 + m) * 60_000_000_000
    }

    #[test]
    fn quiet_hours_wrap_midnight() {
        let q = qh("22:00", "06:00", 0);
        assert!(
            q.contains(at(22, 0))
                && q.contains(at(23, 59))
                && q.contains(at(0, 0))
                && q.contains(at(5, 59))
        );
        assert!(!q.contains(at(6, 0)) && !q.contains(at(12, 0)) && !q.contains(at(21, 59)));
    }

    #[test]
    fn quiet_hours_same_day_and_offset() {
        let q = qh("12:00", "13:00", -300);
        assert!(q.contains(at(17, 30)));
        assert!(!q.contains(at(12, 30)));
        assert!(!qh("bad", "13:00", 0).contains(at(12, 30)));
    }

    #[test]
    fn severity_order() {
        assert!(
            Severity::Info < Severity::Low
                && Severity::Medium < Severity::High
                && Severity::High < Severity::Critical
        );
    }
}
