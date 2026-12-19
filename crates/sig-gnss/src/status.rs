//! One-call receiver status: visibility, C/N0, interference, tracking and DOP.

use crate::GnssError;
use crate::cn0::{Cn0Config, carrier_power_dbm, cn0_dbhz};
use crate::constellation::Constellation;
use crate::dop::{Dop, dop_from_az_el};
use crate::geo::Geodetic;
use crate::interference::{
    Interference, TrackingConfig, effective_cn0_dbhz, jamming_indicator, noise_per_ms,
};
use crate::visibility::{Terrain, visible_sats};
use serde::{Deserialize, Serialize};

/// What the receiver measures for one visible satellite.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SatObservation {
    pub id: String,
    pub az_deg: f64,
    pub el_deg: f64,
    /// Interference-free C/N0, dB-Hz.
    pub cn0_dbhz: f64,
    /// C/N0 with the interference applied, dB-Hz.
    pub cn0_eff_dbhz: f64,
    /// Effective C/N0 is at or above the tracking threshold.
    pub tracked: bool,
}

/// Receiver status at one instant.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GnssStatus {
    pub sats: Vec<SatObservation>,
    pub n_visible: usize,
    pub n_tracked: usize,
    /// DOP using every visible satellite (`None` with fewer than 4 or singular geometry).
    pub dop_visible: Option<Dop>,
    /// DOP using only tracked satellites.
    pub dop_tracked: Option<Dop>,
    /// A 3D fix is possible (4 or more tracked, non-singular geometry).
    pub fix_possible: bool,
    /// Mean C/N0 drop across visible satellites, dB.
    pub mean_degradation_db: f64,
    /// Shaped like PX4 `SensorGps.noise_per_ms`; see [`noise_per_ms`].
    pub noise_per_ms: u16,
    /// Shaped like PX4 `SensorGps.jamming_indicator` (0 to 255); see [`jamming_indicator`].
    pub jamming_indicator: u8,
}

/// Evaluate the receiver at `site` and `t_s` (seconds after the constellation epoch).
///
/// The same received interference power is applied to every satellite channel (the
/// receive antenna's gain towards the interference source is the caller's business: it
/// is part of `received_power_dbm`).
#[allow(clippy::too_many_arguments)]
pub fn assess(
    constellation: &Constellation,
    site: Geodetic,
    t_s: f64,
    mask_deg: f64,
    terrain: Option<Terrain<'_>>,
    cn0: &Cn0Config,
    tracking: &TrackingConfig,
    interference: Option<&Interference>,
) -> Result<GnssStatus, GnssError> {
    let vis = visible_sats(constellation, site, t_s, mask_deg, terrain);
    let mut sats = Vec::with_capacity(vis.len());
    let mut deg_sum = 0.0;
    for v in &vis {
        let clean = cn0_dbhz(v.el_deg, cn0);
        let eff = match interference {
            Some(i) => effective_cn0_dbhz(clean, carrier_power_dbm(v.el_deg, cn0), i)?,
            None => clean,
        };
        deg_sum += clean - eff;
        sats.push(SatObservation {
            id: v.id.clone(),
            az_deg: v.az_deg,
            el_deg: v.el_deg,
            cn0_dbhz: clean,
            cn0_eff_dbhz: eff,
            tracked: eff >= tracking.tracking_threshold_dbhz,
        });
    }
    let all: Vec<(f64, f64)> = sats.iter().map(|s| (s.az_deg, s.el_deg)).collect();
    let trk: Vec<(f64, f64)> = sats
        .iter()
        .filter(|s| s.tracked)
        .map(|s| (s.az_deg, s.el_deg))
        .collect();
    let dop_tracked = dop_from_az_el(&trk).ok();
    let mean = if sats.is_empty() {
        0.0
    } else {
        deg_sum / sats.len() as f64
    };
    Ok(GnssStatus {
        n_visible: sats.len(),
        n_tracked: trk.len(),
        dop_visible: dop_from_az_el(&all).ok(),
        fix_possible: dop_tracked.is_some(),
        dop_tracked,
        mean_degradation_db: mean,
        noise_per_ms: noise_per_ms(mean),
        jamming_indicator: jamming_indicator(mean),
        sats,
    })
}
