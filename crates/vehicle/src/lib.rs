//! Vehicle motion for the simulation platform from interchangeable sources.
//!
//! Every source implements [`VehicleBackend`]:
//!
//! - [`Kinematic`]: default. Deterministic, limit-respecting waypoint follower. No forces.
//! - [`PointMass`]: point-mass multirotor with thrust, gravity, quadratic drag and a
//!   cascaded controller, integrated with RK4 at a fixed 100 Hz.
//! - `MavlinkBackend` (cargo feature `mavlink`): read-only adapter that listens for
//!   MAVLink telemetry from PX4 SITL (including SIH) or ArduPilot SITL.
//!
//! None of these is a 6-DOF rigid-body model. See `MODELS.md` for what each one is and is
//! not. Units are SI, angles are degrees at the API boundary, positions are WGS-84 with
//! altitude above mean sea level.

mod clock;
mod energy;
mod geo;
mod kinematic;
mod math;
mod mission;
mod pointmass;
mod rng;
mod wind;

#[cfg(feature = "mavlink")]
mod mavlink_backend;

pub use energy::{BatteryConfig, PowerModel, SimplePower};
pub use geo::{GeoPoint, LocalFrame};
pub use kinematic::{Kinematic, KinematicConfig};
pub use mission::{Mission, Position, Waypoint};
pub use pointmass::{EnergyAudit, PointMass, PointMassConfig, Propulsion, momentum_hover_power_w};
pub use wind::WindConfig;

#[cfg(feature = "mavlink")]
pub use mavlink_backend::{
    DEFAULT_GCS_BIND, DEFAULT_OFFBOARD_BIND, DEFAULT_STALE_AFTER_S, LinkStats, MavlinkBackend,
    MavlinkListener,
};

use serde::{Deserialize, Serialize};

/// Standard gravity, m/s^2 (CGPM 1901 conventional value).
pub const STANDARD_GRAVITY: f64 = 9.806_65;
/// ISA sea-level air density, kg/m^3.
pub const SEA_LEVEL_AIR_DENSITY: f64 = 1.225;

/// A source of vehicle motion.
///
/// `advance` takes absolute simulated time in seconds since scenario start. Built-in
/// backends step internally at a fixed rate, so the result does not depend on how often
/// `advance` is called. External backends only poll their input and never block.
pub trait VehicleBackend: Send {
    /// Identifier of the vehicle, unique within a run.
    fn id(&self) -> &str;
    /// Bring the backend up to simulated time `t_s`.
    fn advance(&mut self, t_s: f64) -> Result<(), VehicleError>;
    /// Latest state.
    fn state(&self) -> VehicleState;
    /// What this backend can report and how far it can be trusted.
    fn capabilities(&self) -> Capabilities;
}

/// Errors from vehicle backends.
#[derive(Debug, thiserror::Error)]
pub enum VehicleError {
    /// A configuration value is missing, not finite or out of range.
    #[error("invalid configuration: {0}")]
    InvalidConfig(String),
    /// `advance` was called with a time that is not finite or is before the last one.
    #[error("invalid time {t_s} s (last time was {last_t_s} s)")]
    InvalidTime {
        /// Time passed to `advance`.
        t_s: f64,
        /// Last accepted time.
        last_t_s: f64,
    },
    /// The model produced a non-finite number. The state is left at the last good step.
    #[error("numerical failure in {0}")]
    Numerical(&'static str),
    /// No telemetry from the external vehicle within the staleness timeout.
    #[error("no telemetry from vehicle for {age_s:.1} s (limit {limit_s:.1} s)")]
    Stale {
        /// Wall-clock seconds since the last message (or since start if none).
        age_s: f64,
        /// Configured limit.
        limit_s: f64,
    },
    /// Socket error in an external backend.
    #[error("i/o error: {0}")]
    Io(String),
}

/// Attitude as Euler angles (aerospace Z-Y-X sequence), degrees.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Attitude {
    /// Roll, right side down positive.
    pub roll_deg: f64,
    /// Pitch, nose up positive.
    pub pitch_deg: f64,
    /// Yaw (heading), clockwise from true north, 0..360.
    pub yaw_deg: f64,
}

/// Battery state. Each field is `None` when the source does not report it.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BatteryState {
    /// Pack voltage, V.
    pub voltage_v: Option<f64>,
    /// Discharge current, A.
    pub current_a: Option<f64>,
    /// Remaining energy, percent 0..100.
    pub remaining_pct: Option<f64>,
    /// Pack temperature, degrees Celsius.
    pub temperature_c: Option<f64>,
}

/// The vehicle's own telemetry-radio status, as carried by MAVLink `RADIO_STATUS` (#109).
///
/// RSSI and noise are in device-dependent units, not dBm. The message definition says
/// noise scales "approx 2x dB on SiK radios". `None` means the radio sent 255 (unknown).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RadioStatus {
    /// Local (vehicle side) received signal strength, device units 0..254.
    pub rssi: Option<u8>,
    /// Remote (ground side) received signal strength, device units 0..254.
    pub remote_rssi: Option<u8>,
    /// Local background noise, device units 0..254.
    pub noise: Option<u8>,
    /// Remote background noise, device units 0..254.
    pub remote_noise: Option<u8>,
    /// Remaining free transmit buffer, percent.
    pub tx_buffer_pct: u8,
    /// Count of radio packet receive errors since boot.
    pub rx_errors: u16,
    /// Count of error-corrected radio packets since boot.
    pub fixed: u16,
}

/// What a GNSS receiver says about interference, from MAVLink `GNSS_INTEGRITY` (#441).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum IntegrityState {
    /// Receiver checked and found nothing.
    Ok,
    /// Receiver detected it and reports that it mitigated it.
    Mitigated,
    /// Receiver detected it.
    Detected,
}

/// GNSS receiver status as reported by the vehicle.
///
/// MAVLink `GPS_RAW_INT` (#24) carries fix type, satellite count and `eph`/`epv`, which
/// the current `common.xml` defines as HDOP and VDOP (unitless, times 100). It does not
/// carry `noise_per_ms` or `jamming_indicator`: those are fields of PX4's internal uORB
/// GPS topic and never reach MAVLink. The interference information MAVLink does carry is
/// the jamming and spoofing state in `GNSS_INTEGRITY` (#441, `development.xml`, marked
/// work in progress), which PX4 streams.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct GnssStatus {
    /// MAVLink `GPS_FIX_TYPE`: 0 no GPS, 1 no fix, 2 2D, 3 3D, 4 DGPS, 5 RTK float,
    /// 6 RTK fixed, 7 static, 8 PPP.
    pub fix_type: u8,
    /// Satellites visible.
    pub satellites: Option<u8>,
    /// `GPS_RAW_INT.eph` / 100: horizontal dilution of precision, unitless.
    pub hdop: Option<f64>,
    /// `GPS_RAW_INT.epv` / 100: vertical dilution of precision, unitless.
    pub vdop: Option<f64>,
    /// `GNSS_INTEGRITY.jamming_state`. `None` when not sent or reported as unknown.
    pub jamming: Option<IntegrityState>,
    /// `GNSS_INTEGRITY.spoofing_state`. `None` when not sent or reported as unknown.
    pub spoofing: Option<IntegrityState>,
    /// `GNSS_INTEGRITY.gnss_signal_quality`, abstract 0..10. `None` when not available.
    pub signal_quality: Option<u8>,
}

/// State of one vehicle at one instant.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VehicleState {
    /// Simulated time of this state, seconds since scenario start.
    pub t_s: f64,
    /// False until the source has produced a position (external backends before the
    /// first position message). When false the position and velocity fields are zero.
    pub position_valid: bool,
    /// Seconds since the source last updated this state. Always 0 for built-in
    /// backends. Wall-clock for external backends.
    pub age_s: f64,
    /// WGS-84 latitude, degrees.
    pub lat_deg: f64,
    /// WGS-84 longitude, degrees.
    pub lon_deg: f64,
    /// Altitude above mean sea level, m.
    pub alt_msl_m: f64,
    /// Height above the home (launch) point, m.
    pub height_above_home_m: f64,
    /// Ground velocity, north-east-down, m/s.
    pub vel_ned_mps: [f64; 3],
    /// Attitude, when known.
    pub attitude: Option<Attitude>,
    /// Armed flag, when known.
    pub armed: Option<bool>,
    /// Flight mode name, when known.
    pub flight_mode: Option<String>,
    /// Airspeed, m/s, when known.
    pub airspeed_mps: Option<f64>,
    /// Throttle, percent 0..100, when known.
    pub throttle_pct: Option<f64>,
    /// Battery, when known.
    pub battery: Option<BatteryState>,
    /// The vehicle's own radio status, when known.
    pub radio: Option<RadioStatus>,
    /// GNSS receiver status, when known.
    pub gnss: Option<GnssStatus>,
}

impl VehicleState {
    /// Ground speed (horizontal), m/s.
    pub fn ground_speed_mps(&self) -> f64 {
        (self.vel_ned_mps[0] * self.vel_ned_mps[0] + self.vel_ned_mps[1] * self.vel_ned_mps[1])
            .sqrt()
    }

    /// Climb rate, m/s, up positive.
    pub fn climb_rate_mps(&self) -> f64 {
        -self.vel_ned_mps[2]
    }

    /// True when every floating-point field is finite.
    pub fn is_finite(&self) -> bool {
        let base = [
            self.t_s,
            self.age_s,
            self.lat_deg,
            self.lon_deg,
            self.alt_msl_m,
            self.height_above_home_m,
            self.vel_ned_mps[0],
            self.vel_ned_mps[1],
            self.vel_ned_mps[2],
        ];
        let att = self.attitude.is_none_or(|a| {
            a.roll_deg.is_finite() && a.pitch_deg.is_finite() && a.yaw_deg.is_finite()
        });
        let bat = self.battery.is_none_or(|b| {
            [b.voltage_v, b.current_a, b.remaining_pct, b.temperature_c]
                .iter()
                .all(|v| v.is_none_or(f64::is_finite))
        });
        base.iter().all(|v| v.is_finite())
            && att
            && bat
            && self.airspeed_mps.is_none_or(f64::is_finite)
            && self.throttle_pct.is_none_or(f64::is_finite)
    }
}

/// How the motion is produced.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Fidelity {
    /// Limit-respecting path follower. No forces.
    Kinematic,
    /// Point mass with thrust, drag and gravity.
    PointMass,
    /// An external autopilot and its own simulator, observed over MAVLink.
    ExternalAutopilot,
}

/// What a backend can report and how reproducible it is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct Capabilities {
    /// Kind of model.
    pub fidelity: Fidelity,
    /// Same inputs give the same output, bit for bit.
    pub deterministic: bool,
    /// Attitude is reported. For the kinematic backend it is an estimate.
    pub attitude: bool,
    /// Battery state can be reported (needs an energy model for built-in backends).
    pub battery: bool,
    /// The vehicle's own radio status can be reported.
    pub radio_status: bool,
    /// GNSS receiver status can be reported.
    pub gnss_status: bool,
    /// The backend can send commands to the vehicle. Always false in this crate.
    pub commands_vehicle: bool,
}
