//! Dated system parameter files (TOML, committed under `params/`).

use crate::SatError;
use serde::{Deserialize, Serialize};

/// A broadcast system description. Every file carries `source` and `as_of`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SatSystem {
    pub name: String,
    /// Where the values come from.
    pub source: String,
    /// Date the values were read from the source (ISO 8601).
    pub as_of: String,
    pub standard: String,
    pub symbol_rate_baud: f64,
    pub rolloff: f64,
    pub pilots: bool,
    pub fecframe: String,
    /// MODCOD name as in [`crate::dvbs2::MODCODS`].
    pub modcod: String,
    /// Minimum Es/N0 ("SNR") the operator states, dB.
    pub min_snr_db: f64,
    /// Clear-sky Es/N0 the operator recommends reaching, dB.
    pub recommended_snr_db: f64,
    /// Receive bit rate the operator's documentation quotes, bit/s.
    pub stated_bit_rate_bps: f64,
    /// Dish diameters the operator's tool offers, m.
    pub dish_sizes_m: Vec<f64>,
    /// Names of fields in this file that could not be verified from the stated source.
    pub unverified: Vec<String>,
    pub notes: String,
    pub beams: Vec<SystemBeam>,
}

/// One satellite beam of a system.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SystemBeam {
    pub satellite: String,
    pub alias: String,
    pub region: String,
    pub band: String,
    pub polarization: String,
    pub downlink_freq_hz: f64,
    /// Orbital longitude, degrees east (negative = west).
    pub orbital_lon_deg: f64,
    /// Carrier EIRP assumed for budgets, dBm; not published by the operator.
    pub assumed_carrier_eirp_dbm: f64,
}

impl SatSystem {
    /// Parse a parameter file.
    pub fn from_toml(text: &str) -> Result<Self, SatError> {
        toml::from_str(text).map_err(|e| SatError::Params(e.to_string()))
    }

    /// Beam by alias (e.g. "G18") or satellite name.
    #[must_use]
    pub fn beam(&self, key: &str) -> Option<&SystemBeam> {
        self.beams
            .iter()
            .find(|b| b.alias.eq_ignore_ascii_case(key) || b.satellite.eq_ignore_ascii_case(key))
    }
}

/// The committed Blockstream Satellite parameter file.
pub fn blockstream() -> Result<SatSystem, SatError> {
    SatSystem::from_toml(include_str!("../params/blockstream_satellite.toml"))
}
