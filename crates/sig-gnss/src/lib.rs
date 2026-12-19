//! GNSS receiver-side models. **Simulated only**: nothing here produces samples, IQ or
//! any waveform. Interference exists only as a received power number that lowers the
//! modelled C/N0 of a receiver.
//!
//! Units follow `docs/sim-platform.md`: SI, `f64`, power in dBm, angles in degrees at
//! API boundaries. See `MODELS.md` for sources, validity and checks.

pub mod cn0;
pub mod constellation;
pub mod dop;
pub mod geo;
pub mod interference;
pub mod status;
pub mod visibility;

pub use cn0::{Cn0Config, cn0_dbhz, noise_density_dbm_hz, patch_gain_dbic, sv_power_excess_db};
pub use constellation::{Constellation, Slot, gps_time_from_unix_s};
pub use dop::{Dop, dop_from_az_el};
pub use geo::{AzElRange, Geodetic, az_el_range, ecef_to_geodetic, geodetic_to_ecef};
pub use interference::{
    Interference, InterferenceKind, TrackingConfig, effective_cn0_dbhz, effective_cn0_q_dbhz,
    jamming_indicator, noise_per_ms, ssc_per_hz, tolerable_js_db,
};
pub use status::{GnssStatus, SatObservation, assess};
pub use visibility::{Terrain, TerrainMask, VisibleSat, horizon_angle_deg, visible_sats};

/// Errors of this crate.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum GnssError {
    /// Fewer than four satellites, so no position/time solution geometry exists.
    #[error("need at least 4 satellites for DOP, got {0}")]
    TooFewSatellites(usize),
    /// The geometry matrix is singular (for example all satellites in one plane/cone).
    #[error("satellite geometry is singular")]
    SingularGeometry,
    /// A parameter is outside its valid range.
    #[error("invalid parameter: {0}")]
    Invalid(&'static str),
}
