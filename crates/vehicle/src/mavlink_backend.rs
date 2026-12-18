//! Read-only MAVLink adapter: vehicle state from PX4 SITL (including SIH) or ArduPilot
//! SITL, received over UDP.
//!
//! This module only ever receives. It binds a UDP socket, parses what arrives and
//! never calls `send`. There is no code path that commands a vehicle.
//!
//! Unlike the built-in backends this one uses the wall clock (for staleness) and the
//! network, and its output is not reproducible. See the crate README.

use crate::math::DEG;
use crate::{
    Attitude, BatteryState, Capabilities, Fidelity, GnssStatus, IntegrityState, RadioStatus,
    VehicleBackend, VehicleError, VehicleState,
};
use mavlink::dialects::development::{
    GpsJammingState, GpsSpoofingState, MavAutopilot, MavMessage, MavModeFlag, MavType,
};
use mavlink::error::MessageReadError;
use std::collections::BTreeMap;
use std::net::{SocketAddr, ToSocketAddrs, UdpSocket};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::Instant;

/// Where PX4 SITL and ArduPilot's `sim_vehicle.py` (through MAVProxy) send their
/// ground-station stream by default.
pub const DEFAULT_GCS_BIND: &str = "0.0.0.0:14550";
/// Where PX4 SITL instance 0 sends its offboard-API stream by default (14540 + instance).
pub const DEFAULT_OFFBOARD_BIND: &str = "0.0.0.0:14540";
/// Default staleness timeout, seconds of wall-clock time.
pub const DEFAULT_STALE_AFTER_S: f64 = 3.0;

/// Upper bound on datagrams handled per poll, so a flood cannot stall the caller.
const MAX_DATAGRAMS_PER_POLL: usize = 2048;
/// Upper bound on frames parsed out of one datagram.
const MAX_FRAMES_PER_DATAGRAM: usize = 64;

/// Receive counters for a listener.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct LinkStats {
    /// UDP datagrams received.
    pub datagrams: u64,
    /// MAVLink messages decoded (any system).
    pub messages: u64,
    /// Frames that were CRC-valid but not decodable in the dialect in use.
    pub undecodable: u64,
}

#[derive(Debug, Clone)]
struct SystemData {
    last_rx: Option<Instant>,
    position: Option<Position>,
    attitude: Option<Attitude>,
    heading_deg: Option<f64>,
    armed: Option<bool>,
    flight_mode: Option<String>,
    sys_battery: BatteryState,
    bat_battery: BatteryState,
    radio: Option<RadioStatus>,
    gps_raw: Option<GpsRaw>,
    integrity: Option<(Option<IntegrityState>, Option<IntegrityState>, Option<u8>)>,
    airspeed_mps: Option<f64>,
    throttle_pct: Option<f64>,
}

impl Default for SystemData {
    fn default() -> Self {
        Self {
            last_rx: None,
            position: None,
            attitude: None,
            heading_deg: None,
            armed: None,
            flight_mode: None,
            sys_battery: NO_BATTERY,
            bat_battery: NO_BATTERY,
            radio: None,
            gps_raw: None,
            integrity: None,
            airspeed_mps: None,
            throttle_pct: None,
        }
    }
}

/// Fix type, satellites, HDOP, VDOP from `GPS_RAW_INT`.
type GpsRaw = (u8, Option<u8>, Option<f64>, Option<f64>);

#[derive(Debug, Clone, Copy)]
struct Position {
    lat_deg: f64,
    lon_deg: f64,
    alt_msl_m: f64,
    rel_alt_m: f64,
    vel_ned: [f64; 3],
}

const NO_BATTERY: BatteryState = BatteryState {
    voltage_v: None,
    current_a: None,
    remaining_pct: None,
    temperature_c: None,
};

struct Inner {
    socket: UdpSocket,
    systems: BTreeMap<u8, SystemData>,
    stats: LinkStats,
    buf: Vec<u8>,
}

/// A UDP socket receiving MAVLink from one or more vehicles.
///
/// Several vehicles can send to the same port (PX4 instances all send their
/// ground-station stream to 14550), so the listener sorts messages by system id and
/// each [`MavlinkBackend`] reads the data of one system id. Cloning is cheap and shares
/// the socket.
#[derive(Clone)]
pub struct MavlinkListener {
    inner: Arc<Mutex<Inner>>,
}

impl MavlinkListener {
    /// Bind a UDP socket (for example [`DEFAULT_GCS_BIND`]) in non-blocking mode.
    pub fn bind(addr: impl ToSocketAddrs) -> Result<Self, VehicleError> {
        let socket = UdpSocket::bind(addr).map_err(io_err)?;
        socket.set_nonblocking(true).map_err(io_err)?;
        Ok(Self {
            inner: Arc::new(Mutex::new(Inner {
                socket,
                systems: BTreeMap::new(),
                stats: LinkStats::default(),
                buf: vec![0; 65_536],
            })),
        })
    }

    fn lock(&self) -> MutexGuard<'_, Inner> {
        // A poisoned lock only means another thread panicked mid-update; the data is
        // plain telemetry and still usable.
        self.inner
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    /// Address the socket is bound to.
    pub fn local_addr(&self) -> Result<SocketAddr, VehicleError> {
        self.lock().socket.local_addr().map_err(io_err)
    }

    /// Read everything that has arrived, without blocking. Returns the number of
    /// messages decoded.
    pub fn poll(&self) -> Result<usize, VehicleError> {
        let mut guard = self.lock();
        let inner = &mut *guard;
        let mut decoded = 0;
        for _ in 0..MAX_DATAGRAMS_PER_POLL {
            let n = match inner.socket.recv_from(&mut inner.buf) {
                Ok((n, _)) => n,
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => break,
                Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                // ICMP "port unreachable" surfaces here on some systems; not fatal.
                Err(e) if e.kind() == std::io::ErrorKind::ConnectionReset => continue,
                Err(e) => return Err(io_err(e)),
            };
            inner.stats.datagrams += 1;
            let now = Instant::now();
            let mut reader = mavlink::MavlinkReader::new(&inner.buf[..n]);
            for _ in 0..MAX_FRAMES_PER_DATAGRAM {
                match reader.read_any_message::<MavMessage>() {
                    Ok((header, msg)) => {
                        inner.stats.messages += 1;
                        decoded += 1;
                        let sys = inner.systems.entry(header.system_id).or_default();
                        sys.last_rx = Some(now);
                        apply(sys, &msg);
                    }
                    Err(MessageReadError::Parse(_)) => inner.stats.undecodable += 1,
                    Err(MessageReadError::Io(_)) => break,
                }
            }
        }
        Ok(decoded)
    }

    /// System ids heard so far, ascending.
    pub fn systems_seen(&self) -> Vec<u8> {
        self.lock().systems.keys().copied().collect()
    }

    /// Receive counters.
    pub fn stats(&self) -> LinkStats {
        self.lock().stats
    }

    /// A backend for the vehicle with MAVLink system id `system_id`.
    pub fn vehicle(&self, id: impl Into<String>, system_id: u8) -> MavlinkBackend {
        MavlinkBackend {
            id: id.into(),
            system_id,
            listener: self.clone(),
            stale_after_s: DEFAULT_STALE_AFTER_S,
            created: Instant::now(),
            state: empty_state(),
        }
    }
}

/// Vehicle state from one MAVLink system, read-only.
///
/// `advance` polls the shared socket without blocking and refreshes the state. It
/// returns [`VehicleError::Stale`] when nothing has been heard from the system for
/// longer than the staleness timeout; `state()` then still returns the last known
/// values with `age_s` showing how old they are.
pub struct MavlinkBackend {
    id: String,
    system_id: u8,
    listener: MavlinkListener,
    stale_after_s: f64,
    created: Instant,
    state: VehicleState,
}

impl MavlinkBackend {
    /// Bind a socket for a single vehicle. For several vehicles on one port use
    /// [`MavlinkListener::bind`] and [`MavlinkListener::vehicle`].
    pub fn bind(
        id: impl Into<String>,
        addr: impl ToSocketAddrs,
        system_id: u8,
    ) -> Result<Self, VehicleError> {
        Ok(MavlinkListener::bind(addr)?.vehicle(id, system_id))
    }

    /// Set the staleness timeout in wall-clock seconds.
    pub fn with_stale_after(mut self, seconds: f64) -> Self {
        if seconds.is_finite() && seconds > 0.0 {
            self.stale_after_s = seconds;
        }
        self
    }

    /// MAVLink system id this backend reads.
    pub fn system_id(&self) -> u8 {
        self.system_id
    }

    /// The shared listener.
    pub fn listener(&self) -> &MavlinkListener {
        &self.listener
    }
}

impl VehicleBackend for MavlinkBackend {
    fn id(&self) -> &str {
        &self.id
    }

    fn advance(&mut self, t_s: f64) -> Result<(), VehicleError> {
        if !t_s.is_finite() {
            return Err(VehicleError::InvalidTime {
                t_s,
                last_t_s: self.state.t_s,
            });
        }
        self.listener.poll()?;
        let now = Instant::now();
        let data = self
            .listener
            .lock()
            .systems
            .get(&self.system_id)
            .cloned()
            .unwrap_or_default();
        let age_s = now
            .duration_since(data.last_rx.unwrap_or(self.created))
            .as_secs_f64();
        self.state = build_state(t_s, age_s, &data);
        if age_s > self.stale_after_s {
            return Err(VehicleError::Stale {
                age_s,
                limit_s: self.stale_after_s,
            });
        }
        Ok(())
    }

    fn state(&self) -> VehicleState {
        self.state.clone()
    }

    fn capabilities(&self) -> Capabilities {
        Capabilities {
            fidelity: Fidelity::ExternalAutopilot,
            deterministic: false,
            attitude: true,
            battery: true,
            radio_status: true,
            gnss_status: true,
            commands_vehicle: false,
        }
    }
}

fn io_err(e: std::io::Error) -> VehicleError {
    VehicleError::Io(e.to_string())
}

fn empty_state() -> VehicleState {
    build_state(0.0, 0.0, &SystemData::default())
}

fn build_state(t_s: f64, age_s: f64, d: &SystemData) -> VehicleState {
    let pos = d.position;
    let attitude = d.attitude.or(d.heading_deg.map(|h| Attitude {
        roll_deg: 0.0,
        pitch_deg: 0.0,
        yaw_deg: h,
    }));
    // BATTERY_STATUS is the recommended source; SYS_STATUS fills what it lacks.
    let battery = BatteryState {
        voltage_v: d.bat_battery.voltage_v.or(d.sys_battery.voltage_v),
        current_a: d.bat_battery.current_a.or(d.sys_battery.current_a),
        remaining_pct: d.bat_battery.remaining_pct.or(d.sys_battery.remaining_pct),
        temperature_c: d.bat_battery.temperature_c,
    };
    let gnss = d.gps_raw.map(|(fix_type, satellites, hdop, vdop)| {
        let (jamming, spoofing, signal_quality) = d.integrity.unwrap_or((None, None, None));
        GnssStatus {
            fix_type,
            satellites,
            hdop,
            vdop,
            jamming,
            spoofing,
            signal_quality,
        }
    });
    VehicleState {
        t_s,
        position_valid: pos.is_some(),
        age_s,
        lat_deg: pos.map_or(0.0, |p| p.lat_deg),
        lon_deg: pos.map_or(0.0, |p| p.lon_deg),
        alt_msl_m: pos.map_or(0.0, |p| p.alt_msl_m),
        height_above_home_m: pos.map_or(0.0, |p| p.rel_alt_m),
        vel_ned_mps: pos.map_or([0.0; 3], |p| p.vel_ned),
        attitude,
        armed: d.armed,
        flight_mode: d.flight_mode.clone(),
        airspeed_mps: d.airspeed_mps,
        throttle_pct: d.throttle_pct,
        battery: (battery != NO_BATTERY).then_some(battery),
        radio: d.radio,
        gnss,
    }
}

fn valid_u8(v: u8) -> Option<u8> {
    (v != u8::MAX).then_some(v)
}

/// Fold one message into the per-system data. Invalid-value sentinels follow the
/// field definitions in MAVLink `common.xml`.
fn apply(d: &mut SystemData, msg: &MavMessage) {
    match msg {
        MavMessage::HEARTBEAT(m) => {
            // Only the flight controller's heartbeat says anything about arming and
            // mode; ground stations, cameras and gimbals send heartbeats too.
            let is_autopilot = m.autopilot != MavAutopilot::MAV_AUTOPILOT_INVALID
                && m.mavtype != MavType::MAV_TYPE_GCS;
            if is_autopilot {
                d.armed = Some(
                    m.base_mode
                        .contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED),
                );
                d.flight_mode = Some(flight_mode_name(m.autopilot, m.mavtype, m.custom_mode));
            }
        }
        MavMessage::GLOBAL_POSITION_INT(m) => {
            d.position = Some(Position {
                lat_deg: f64::from(m.lat) * 1e-7,
                lon_deg: f64::from(m.lon) * 1e-7,
                alt_msl_m: f64::from(m.alt) * 1e-3,
                rel_alt_m: f64::from(m.relative_alt) * 1e-3,
                vel_ned: [
                    f64::from(m.vx) * 0.01,
                    f64::from(m.vy) * 0.01,
                    f64::from(m.vz) * 0.01,
                ],
            });
            d.heading_deg = (m.hdg != u16::MAX).then(|| f64::from(m.hdg) * 0.01);
        }
        MavMessage::ATTITUDE(m) => {
            let yaw = f64::from(m.yaw) / DEG;
            d.attitude = Some(Attitude {
                roll_deg: f64::from(m.roll) / DEG,
                pitch_deg: f64::from(m.pitch) / DEG,
                yaw_deg: if yaw < 0.0 { yaw + 360.0 } else { yaw },
            });
        }
        MavMessage::SYS_STATUS(m) => {
            d.sys_battery = BatteryState {
                voltage_v: (m.voltage_battery != u16::MAX)
                    .then(|| f64::from(m.voltage_battery) * 1e-3),
                current_a: (m.current_battery != -1).then(|| f64::from(m.current_battery) * 0.01),
                remaining_pct: (m.battery_remaining != -1).then(|| f64::from(m.battery_remaining)),
                temperature_c: None,
            };
        }
        MavMessage::BATTERY_STATUS(m) => {
            // Only the first battery; multi-battery vehicles are not merged.
            if m.id == 0 {
                let cells: Vec<f64> = m
                    .voltages
                    .iter()
                    .filter(|&&v| v != u16::MAX)
                    .map(|&v| f64::from(v) * 1e-3)
                    .collect();
                d.bat_battery = BatteryState {
                    voltage_v: (!cells.is_empty()).then(|| cells.iter().sum()),
                    current_a: (m.current_battery != -1)
                        .then(|| f64::from(m.current_battery) * 0.01),
                    remaining_pct: (m.battery_remaining != -1)
                        .then(|| f64::from(m.battery_remaining)),
                    temperature_c: (m.temperature != i16::MAX)
                        .then(|| f64::from(m.temperature) * 0.01),
                };
            }
        }
        MavMessage::GPS_RAW_INT(m) => {
            d.gps_raw = Some((
                m.fix_type as u8,
                valid_u8(m.satellites_visible),
                (m.eph != u16::MAX).then(|| f64::from(m.eph) * 0.01),
                (m.epv != u16::MAX).then(|| f64::from(m.epv) * 0.01),
            ));
        }
        MavMessage::GNSS_INTEGRITY(m) => {
            let jamming = match m.jamming_state {
                GpsJammingState::GPS_JAMMING_STATE_UNKNOWN => None,
                GpsJammingState::GPS_JAMMING_STATE_NOT_JAMMED => Some(IntegrityState::Ok),
                GpsJammingState::GPS_JAMMING_STATE_MITIGATED => Some(IntegrityState::Mitigated),
                GpsJammingState::GPS_JAMMING_STATE_DETECTED => Some(IntegrityState::Detected),
            };
            let spoofing = match m.spoofing_state {
                GpsSpoofingState::GPS_SPOOFING_STATE_UNKNOWN => None,
                GpsSpoofingState::GPS_SPOOFING_STATE_NOT_SPOOFED => Some(IntegrityState::Ok),
                GpsSpoofingState::GPS_SPOOFING_STATE_MITIGATED => Some(IntegrityState::Mitigated),
                GpsSpoofingState::GPS_SPOOFING_STATE_DETECTED => Some(IntegrityState::Detected),
            };
            d.integrity = Some((jamming, spoofing, valid_u8(m.gnss_signal_quality)));
        }
        MavMessage::RADIO_STATUS(m) => {
            d.radio = Some(RadioStatus {
                rssi: valid_u8(m.rssi),
                remote_rssi: valid_u8(m.remrssi),
                noise: valid_u8(m.noise),
                remote_noise: valid_u8(m.remnoise),
                tx_buffer_pct: m.txbuf,
                rx_errors: m.rxerrors,
                fixed: m.fixed,
            });
        }
        MavMessage::VFR_HUD(m) => {
            d.airspeed_mps = Some(f64::from(m.airspeed));
            d.throttle_pct = Some(f64::from(m.throttle));
        }
        _ => {}
    }
}

/// Flight mode name from the autopilot-specific `HEARTBEAT.custom_mode`.
///
/// PX4: main mode in bits 16..24 and sub mode in bits 24..32 (`px4_custom_mode.h`).
/// ArduPilot: the mode number of the vehicle type (`ArduCopter/mode.h`,
/// `ArduPlane/mode.h`). Unknown values are returned as `custom:<number>`.
fn flight_mode_name(autopilot: MavAutopilot, mavtype: MavType, custom_mode: u32) -> String {
    let name = match autopilot {
        MavAutopilot::MAV_AUTOPILOT_PX4 => {
            let main = (custom_mode >> 16) & 0xFF;
            let sub = (custom_mode >> 24) & 0xFF;
            match (main, sub) {
                (1, _) => Some("MANUAL"),
                (2, _) => Some("ALTCTL"),
                (3, _) => Some("POSCTL"),
                (4, 1) => Some("AUTO.READY"),
                (4, 2) => Some("AUTO.TAKEOFF"),
                (4, 3) => Some("AUTO.LOITER"),
                (4, 4) => Some("AUTO.MISSION"),
                (4, 5) => Some("AUTO.RTL"),
                (4, 6) => Some("AUTO.LAND"),
                (4, 8) => Some("AUTO.FOLLOW_TARGET"),
                (4, 9) => Some("AUTO.PRECLAND"),
                (4, 10) => Some("AUTO.VTOL_TAKEOFF"),
                (5, _) => Some("ACRO"),
                (6, _) => Some("OFFBOARD"),
                (7, _) => Some("STABILIZED"),
                _ => None,
            }
        }
        MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA => match mavtype {
            MavType::MAV_TYPE_FIXED_WING => match custom_mode {
                0 => Some("MANUAL"),
                1 => Some("CIRCLE"),
                2 => Some("STABILIZE"),
                5 => Some("FBWA"),
                6 => Some("FBWB"),
                7 => Some("CRUISE"),
                10 => Some("AUTO"),
                11 => Some("RTL"),
                12 => Some("LOITER"),
                13 => Some("TAKEOFF"),
                15 => Some("GUIDED"),
                17 => Some("QSTABILIZE"),
                18 => Some("QHOVER"),
                19 => Some("QLOITER"),
                20 => Some("QLAND"),
                21 => Some("QRTL"),
                _ => None,
            },
            MavType::MAV_TYPE_QUADROTOR
            | MavType::MAV_TYPE_HEXAROTOR
            | MavType::MAV_TYPE_OCTOROTOR
            | MavType::MAV_TYPE_TRICOPTER
            | MavType::MAV_TYPE_COAXIAL
            | MavType::MAV_TYPE_HELICOPTER => match custom_mode {
                0 => Some("STABILIZE"),
                1 => Some("ACRO"),
                2 => Some("ALT_HOLD"),
                3 => Some("AUTO"),
                4 => Some("GUIDED"),
                5 => Some("LOITER"),
                6 => Some("RTL"),
                7 => Some("CIRCLE"),
                9 => Some("LAND"),
                16 => Some("POSHOLD"),
                17 => Some("BRAKE"),
                21 => Some("SMART_RTL"),
                _ => None,
            },
            _ => None,
        },
        _ => None,
    };
    name.map_or_else(|| format!("custom:{custom_mode}"), str::to_string)
}
