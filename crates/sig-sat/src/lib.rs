//! Satellite broadcast link models. **Simulated only**: receiver-side quantities
//! (look angles, delay, C/N0, Es/N0, fade, which DVB-S2 MODCOD closes). No waveform is
//! generated and nothing is transmitted.
//!
//! Units follow `docs/sim-platform.md`: SI, `f64`, power in dBm (EIRP in dBm: add 30 to
//! a figure in dBW, see [`dbw_to_dbm`]), angles in degrees. See `MODELS.md`.

pub mod budget;
pub mod datalayer;
pub mod dvbs2;
pub mod geometry;
pub mod params;
pub mod rain;

pub use budget::{LinkBudget, LinkInput, dish_gain_dbi, fspl_db, link_budget, rain_noise_temp_k};
pub use datalayer::{BlockDelivery, block_delivery};
pub use dvbs2::{MODCODS, ModCod, ModCodResult, Modulation, closing_modcods, find_modcod};
pub use geometry::{GeoLook, LeoPass, LeoSat, Site, geo_look, geo_look_spherical};
pub use params::{SatSystem, SystemBeam, blockstream};
pub use rain::{
    P838, Polarization, RainPath, RainZone, p838_coefficients, rain_attenuation_db,
    rain_height_simple_m, specific_attenuation_db_km,
};

/// Speed of light, m/s.
pub const C_M_S: f64 = 299_792_458.0;
/// Boltzmann constant, dBm/K/Hz.
pub const BOLTZMANN_DBM_K_HZ: f64 = -198.599;

/// Convert dBW to dBm.
#[must_use]
pub fn dbw_to_dbm(dbw: f64) -> f64 {
    dbw + 30.0
}

/// Errors of this crate.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum SatError {
    #[error("invalid TLE: {0}")]
    Tle(String),
    #[error("orbit propagation failed: {0}")]
    Propagation(String),
    #[error("parameter file: {0}")]
    Params(String),
    #[error("invalid parameter: {0}")]
    Invalid(&'static str),
}
