//! Nominal GPS constellation (24 baseline slots) on circular Keplerian orbits.
//!
//! This is the *design* constellation, not the real sky on a given day: real satellites
//! drift within their slots, there are usually 30 or more of them, and orbits are
//! slightly eccentric. Visible counts and DOP are therefore representative (slightly
//! pessimistic), not a prediction for a specific date.

use crate::geo::{MU, OMEGA_E};
use serde::{Deserialize, Serialize};

/// Unix time of the slot-table epoch, 1993-07-01T00:00:00Z.
pub const EPOCH_UNIX_S: f64 = 741_484_800.0;

/// Seconds since the constellation epoch for a Unix time (leap seconds ignored: 18 s of
/// satellite motion is about 0.15 degrees of orbit, irrelevant for a nominal constellation).
#[must_use]
pub fn gps_time_from_unix_s(unix_s: f64) -> f64 {
    unix_s - EPOCH_UNIX_S
}

/// One orbital slot.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Slot {
    /// Slot name, for example "A1".
    pub id: String,
    /// Right ascension of the ascending node at epoch, degrees.
    pub raan_deg: f64,
    /// Argument of latitude at epoch, degrees.
    pub arg_lat_deg: f64,
}

/// A constellation of circular orbits sharing one radius and inclination.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Constellation {
    pub name: String,
    /// Where the slot table comes from.
    pub source: String,
    /// Date the slot table refers to.
    pub as_of: String,
    pub semi_major_axis_m: f64,
    pub inclination_deg: f64,
    /// Greenwich hour angle of the vernal equinox at epoch, degrees.
    pub gha_epoch_deg: f64,
    pub slots: Vec<Slot>,
}

/// GPS baseline 24-slot table: (slot, RAAN deg, argument of latitude deg).
/// Source: GPS Standard Positioning Service Performance Standard, 4th ed. (2008),
/// Table 3.2-1 "Reference Orbit Slot Assignments as of the Defined Epoch"
/// (epoch 0000Z 1 July 1993, GHA 18h 36m 14.4s). See MODELS.md for how it was checked.
const GPS_SLOTS: [(&str, f64, f64); 24] = [
    ("A1", 272.847, 268.126),
    ("A2", 272.847, 161.786),
    ("A3", 272.847, 11.676),
    ("A4", 272.847, 41.806),
    ("B1", 332.847, 80.956),
    ("B2", 332.847, 173.336),
    ("B3", 332.847, 309.976),
    ("B4", 332.847, 204.376),
    ("C1", 32.847, 111.876),
    ("C2", 32.847, 11.796),
    ("C3", 32.847, 339.666),
    ("C4", 32.847, 241.556),
    ("D1", 92.847, 135.226),
    ("D2", 92.847, 265.446),
    ("D3", 92.847, 35.156),
    ("D4", 92.847, 167.356),
    ("E1", 152.847, 197.046),
    ("E2", 152.847, 302.596),
    ("E3", 152.847, 66.066),
    ("E4", 152.847, 333.686),
    ("F1", 212.847, 238.886),
    ("F2", 212.847, 345.226),
    ("F3", 212.847, 105.206),
    ("F4", 212.847, 135.346),
];

impl Constellation {
    /// The nominal GPS 24-slot constellation.
    #[must_use]
    pub fn gps_nominal() -> Self {
        Self {
            name: "GPS nominal 24-slot".to_string(),
            source: "GPS SPS Performance Standard 4th ed. (2008) Table 3.2-1".to_string(),
            as_of: "1993-07-01".to_string(),
            semi_major_axis_m: 26_559_700.0,
            inclination_deg: 55.0,
            // 18h 36m 14.4s = 279.06 degrees.
            gha_epoch_deg: (18.0 + 36.0 / 60.0 + 14.4 / 3600.0) * 15.0,
            slots: GPS_SLOTS
                .iter()
                .map(|(id, raan, u)| Slot {
                    id: (*id).to_string(),
                    raan_deg: *raan,
                    arg_lat_deg: *u,
                })
                .collect(),
        }
    }

    /// Mean motion, rad/s.
    #[must_use]
    pub fn mean_motion_rad_s(&self) -> f64 {
        (MU / self.semi_major_axis_m.powi(3)).sqrt()
    }

    /// ECEF position (m) of slot `index` at `t_s` seconds after the epoch.
    /// Two-body circular motion; J2 nodal regression and all perturbations ignored.
    #[must_use]
    pub fn ecef(&self, index: usize, t_s: f64) -> Option<[f64; 3]> {
        let slot = self.slots.get(index)?;
        let u = slot.arg_lat_deg.to_radians() + self.mean_motion_rad_s() * t_s;
        // Longitude of the ascending node in the rotating Earth frame.
        let lan = (slot.raan_deg - self.gha_epoch_deg).to_radians() - OMEGA_E * t_s;
        let i = self.inclination_deg.to_radians();
        let (su, cu) = u.sin_cos();
        let (sl, cl) = lan.sin_cos();
        let (si, ci) = i.sin_cos();
        let r = self.semi_major_axis_m;
        Some([
            r * (cu * cl - su * ci * sl),
            r * (cu * sl + su * ci * cl),
            r * su * si,
        ])
    }

    /// ECEF positions of every slot at `t_s`.
    #[must_use]
    pub fn all_ecef(&self, t_s: f64) -> Vec<(String, [f64; 3])> {
        self.slots
            .iter()
            .enumerate()
            .filter_map(|(k, s)| self.ecef(k, t_s).map(|p| (s.id.clone(), p)))
            .collect()
    }
}
