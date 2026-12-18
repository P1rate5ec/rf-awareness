//! Deep-space link models: where the planets are, how long light takes, when a link is
//! geometrically possible, and what data rate a DSN-style link supports.
//! **Simulated only**: receiver-side numbers, no waveform, nothing transmitted.
//!
//! Positions are heliocentric ecliptic J2000 in metres; times are Julian dates (UTC is
//! used where TDB is strictly meant: the 69 s difference moves a planet by under
//! 2500 km, see `MODELS.md`). Power in dBm, angles in degrees.

pub mod budget;
pub mod contact;
pub mod ephem;
pub mod geometry;

pub use budget::{CODES, Code, DeepSpaceLink, LinkResult, deep_space_link, find_code};
pub use contact::{ContactConfig, ContactWindow, Station, contact_windows, dsn_stations};
pub use ephem::{
    AU_M, Body, C_M_S, distance_m, jd_from_unix_s, jd_from_utc, light_time_s, position_m,
    received_light_time_s,
};
pub use geometry::{Endpoint, elevation_deg, endpoint_position_m, sun_separation_deg};

/// Errors of this crate.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum DeepSpaceError {
    #[error("surface sites are only modelled on Earth and Mars, not on {0:?}")]
    NoRotationModel(Body),
    #[error("invalid parameter: {0}")]
    Invalid(&'static str),
}
