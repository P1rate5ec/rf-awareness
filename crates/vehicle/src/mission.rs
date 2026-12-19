//! Waypoints and missions shared by the built-in backends.

use crate::VehicleError;
use crate::geo::{GeoPoint, LocalFrame};
use serde::{Deserialize, Serialize};

/// Where a waypoint is.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "frame", rename_all = "snake_case")]
pub enum Position {
    /// Geographic position, altitude above mean sea level.
    Geo {
        /// WGS-84 latitude, degrees.
        lat_deg: f64,
        /// WGS-84 longitude, degrees.
        lon_deg: f64,
        /// Altitude above mean sea level, m.
        alt_msl_m: f64,
    },
    /// Offset from the mission origin.
    Local {
        /// East of the origin, m.
        east_m: f64,
        /// North of the origin, m.
        north_m: f64,
        /// Above the origin, m.
        up_m: f64,
    },
}

/// One mission item.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Waypoint {
    /// Target position.
    pub position: Position,
    /// Speed limit on the leg to this waypoint, m/s. `None` uses the vehicle's cruise speed.
    #[serde(default)]
    pub speed_mps: Option<f64>,
    /// Time to hover (loiter) at the waypoint after reaching it, s.
    #[serde(default)]
    pub hold_s: f64,
    /// Pass through without braking (kinematic backend only; the point-mass backend
    /// always brakes for a waypoint).
    #[serde(default)]
    pub fly_through: bool,
}

impl Waypoint {
    /// Stop-at waypoint at a local offset from the origin.
    pub fn local(east_m: f64, north_m: f64, up_m: f64) -> Self {
        Self {
            position: Position::Local {
                east_m,
                north_m,
                up_m,
            },
            speed_mps: None,
            hold_s: 0.0,
            fly_through: false,
        }
    }

    /// Stop-at waypoint at a geographic position.
    pub fn geo(lat_deg: f64, lon_deg: f64, alt_msl_m: f64) -> Self {
        Self {
            position: Position::Geo {
                lat_deg,
                lon_deg,
                alt_msl_m,
            },
            speed_mps: None,
            hold_s: 0.0,
            fly_through: false,
        }
    }

    /// Hover at the waypoint for `hold_s` seconds before continuing.
    pub fn with_hold(mut self, hold_s: f64) -> Self {
        self.hold_s = hold_s;
        self
    }

    /// Limit the speed on the leg to this waypoint.
    pub fn with_speed(mut self, speed_mps: f64) -> Self {
        self.speed_mps = Some(speed_mps);
        self
    }

    /// Pass through without braking.
    pub fn fly_through(mut self) -> Self {
        self.fly_through = true;
        self
    }
}

/// A list of waypoints and the origin they are relative to.
///
/// The origin is also the home point: the vehicle starts there unless a start position
/// is given, and `height_above_home_m` is measured from its altitude. After the last
/// waypoint the vehicle hovers there. With no waypoints it hovers at the start.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Mission {
    /// Origin of the local frame and home point.
    pub origin: GeoPoint,
    /// Waypoints in order.
    #[serde(default)]
    pub waypoints: Vec<Waypoint>,
}

/// A waypoint resolved into the local frame.
#[derive(Debug, Clone, Copy)]
pub(crate) struct ResolvedWaypoint {
    pub(crate) enu: [f64; 3],
    pub(crate) speed_mps: Option<f64>,
    pub(crate) hold_s: f64,
    pub(crate) fly_through: bool,
}

pub(crate) fn resolve_position(frame: &LocalFrame, p: &Position) -> [f64; 3] {
    match *p {
        Position::Geo {
            lat_deg,
            lon_deg,
            alt_msl_m,
        } => frame.to_enu(&GeoPoint {
            lat_deg,
            lon_deg,
            alt_msl_m,
        }),
        Position::Local {
            east_m,
            north_m,
            up_m,
        } => [east_m, north_m, up_m],
    }
}

pub(crate) fn resolve(
    mission: &Mission,
) -> Result<(LocalFrame, Vec<ResolvedWaypoint>), VehicleError> {
    let o = mission.origin;
    if !(o.lat_deg.is_finite() && o.lon_deg.is_finite() && o.alt_msl_m.is_finite())
        || o.lat_deg.abs() > 89.0
        || o.lon_deg.abs() > 180.0
    {
        return Err(VehicleError::InvalidConfig(
            "mission origin must be finite, |lat| <= 89, |lon| <= 180".into(),
        ));
    }
    let frame = LocalFrame::new(o);
    let mut out = Vec::with_capacity(mission.waypoints.len());
    for (i, w) in mission.waypoints.iter().enumerate() {
        let enu = resolve_position(&frame, &w.position);
        let speed_ok = w.speed_mps.is_none_or(|s| s.is_finite() && s > 0.0);
        if !enu.iter().all(|v| v.is_finite()) || !speed_ok || w.hold_s.is_nan() || w.hold_s < 0.0 {
            return Err(VehicleError::InvalidConfig(format!(
                "waypoint {i}: position must be finite, speed > 0, hold_s >= 0"
            )));
        }
        out.push(ResolvedWaypoint {
            enu,
            speed_mps: w.speed_mps,
            hold_s: w.hold_s,
            fly_through: w.fly_through,
        });
    }
    Ok((frame, out))
}

/// Mission progress shared by the built-in backends.
#[derive(Debug, Clone)]
pub(crate) struct Progress {
    pub(crate) index: usize,
    pub(crate) hold_remaining_s: Option<f64>,
    pub(crate) hold_point: [f64; 3],
}

impl Progress {
    pub(crate) fn new(start: [f64; 3]) -> Self {
        Self {
            index: 0,
            hold_remaining_s: None,
            hold_point: start,
        }
    }

    /// Current target and the waypoint being flown to, if any.
    pub(crate) fn target<'a>(
        &self,
        wps: &'a [ResolvedWaypoint],
    ) -> ([f64; 3], Option<&'a ResolvedWaypoint>) {
        if self.hold_remaining_s.is_some() {
            return (self.hold_point, None);
        }
        match wps.get(self.index) {
            Some(w) => (w.enu, Some(w)),
            None => (self.hold_point, None),
        }
    }

    pub(crate) fn complete(&self, wps: &[ResolvedWaypoint]) -> bool {
        self.index >= wps.len() && self.hold_remaining_s.is_none()
    }

    /// Call once per step after the position update. `reached` says whether the
    /// vehicle is inside the acceptance sphere of the current waypoint.
    pub(crate) fn update(&mut self, wps: &[ResolvedWaypoint], reached: bool, dt: f64) {
        if let Some(rem) = self.hold_remaining_s {
            let rem = rem - dt;
            self.hold_remaining_s = if rem > 0.0 { Some(rem) } else { None };
            return;
        }
        if let Some(w) = wps.get(self.index) {
            if reached {
                self.hold_point = w.enu;
                self.index += 1;
                if w.hold_s > 0.0 {
                    self.hold_remaining_s = Some(w.hold_s);
                }
            }
        }
    }
}
