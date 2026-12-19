//! Kinematic waypoint follower: the default, deterministic vehicle backend.

use crate::clock::StepClock;
use crate::energy::{Battery, BatteryConfig, PowerModel};
use crate::geo::LocalFrame;
use crate::math::{DEG, atan, atan2, cos, heading_deg, hypot2, sin, sqrt_controller, wrap_pi};
use crate::mission::{Mission, Position, Progress, ResolvedWaypoint, resolve, resolve_position};
use crate::wind::{Wind, WindConfig};
use crate::{
    Attitude, Capabilities, Fidelity, STANDARD_GRAVITY, VehicleBackend, VehicleError, VehicleState,
};
use serde::{Deserialize, Serialize};

/// Position gain of the speed law near a target, 1/s.
const KP: f64 = 1.0;
/// Fraction of the acceleration limit used when planning the braking distance.
const BRAKE_FRACTION: f64 = 0.7;
/// Below this commanded speed the turn-rate limit is not applied (a multirotor can
/// change direction at walking pace without flying an arc).
const TURN_MIN_SPEED_MPS: f64 = 1.0;
/// Heading follows the course only above this speed.
const YAW_MIN_SPEED_MPS: f64 = 0.5;

/// Parameters of the kinematic backend.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct KinematicConfig {
    /// Vehicle identifier.
    pub id: String,
    /// Mission to fly.
    pub mission: Mission,
    /// Start position. `None` starts at the mission origin.
    #[serde(default)]
    pub start: Option<Position>,
    /// Ground speed on a leg unless the waypoint sets its own, m/s.
    pub cruise_speed_mps: f64,
    /// Largest airspeed the vehicle can hold, m/s. Limits ground speed into a headwind.
    pub max_airspeed_mps: f64,
    /// Limit on horizontal acceleration (along-track and turning combined), m/s^2.
    pub max_accel_mps2: f64,
    /// Limit on climb rate, m/s.
    pub max_climb_mps: f64,
    /// Limit on descent rate, m/s.
    pub max_descent_mps: f64,
    /// Limit on vertical acceleration, m/s^2.
    pub max_vertical_accel_mps2: f64,
    /// Limit on the rate of change of course above 1 m/s, degrees per second.
    pub max_turn_rate_dps: f64,
    /// A waypoint counts as reached inside this distance (3D), m.
    pub accept_radius_m: f64,
    /// Integration step, s.
    pub dt_s: f64,
    /// Wind and turbulence.
    #[serde(default)]
    pub wind: WindConfig,
    /// Time constant with which the controller learns the gust and cancels it, s.
    pub gust_rejection_tau_s: f64,
}

impl KinematicConfig {
    /// Defaults for a small multirotor.
    pub fn new(id: impl Into<String>, mission: Mission) -> Self {
        Self {
            id: id.into(),
            mission,
            start: None,
            cruise_speed_mps: 8.0,
            max_airspeed_mps: 15.0,
            max_accel_mps2: 3.0,
            max_climb_mps: 3.0,
            max_descent_mps: 2.0,
            max_vertical_accel_mps2: 2.0,
            max_turn_rate_dps: 45.0,
            accept_radius_m: 1.0,
            dt_s: 0.02,
            wind: WindConfig::default(),
            gust_rejection_tau_s: 1.0,
        }
    }
}

/// Deterministic kinematic vehicle.
///
/// It moves a point along the mission while respecting speed, acceleration, climb-rate
/// and turn-rate limits. There are no forces, no mass and no attitude dynamics; the
/// reported roll and pitch are an estimate from the commanded acceleration. It is not a
/// 6-DOF model. See `MODELS.md`.
pub struct Kinematic {
    cfg: KinematicConfig,
    frame: LocalFrame,
    wps: Vec<ResolvedWaypoint>,
    clock: StepClock,
    progress: Progress,
    wind: Wind,
    /// Position, east-north-up, m.
    pos: [f64; 3],
    /// Commanded ground velocity (what the limits apply to), east and north, m/s.
    vel_cmd: [f64; 2],
    /// Actual ground velocity including the uncorrected part of the gust, m/s.
    vel_ground: [f64; 2],
    /// Vertical velocity, up positive, m/s.
    vz: f64,
    /// Controller's estimate of the gust, m/s.
    gust_est: [f64; 2],
    yaw_rad: f64,
    roll_rad: f64,
    pitch_rad: f64,
    airspeed: f64,
    energy: Option<(Battery, Box<dyn PowerModel>)>,
}

impl Kinematic {
    /// Build a vehicle at rest at its start position.
    pub fn new(cfg: KinematicConfig) -> Result<Self, VehicleError> {
        let positive = [
            ("cruise_speed_mps", cfg.cruise_speed_mps),
            ("max_airspeed_mps", cfg.max_airspeed_mps),
            ("max_accel_mps2", cfg.max_accel_mps2),
            ("max_climb_mps", cfg.max_climb_mps),
            ("max_descent_mps", cfg.max_descent_mps),
            ("max_vertical_accel_mps2", cfg.max_vertical_accel_mps2),
            ("max_turn_rate_dps", cfg.max_turn_rate_dps),
            ("accept_radius_m", cfg.accept_radius_m),
            ("gust_rejection_tau_s", cfg.gust_rejection_tau_s),
        ];
        for (name, v) in positive {
            if !(v.is_finite() && v > 0.0) {
                return Err(VehicleError::InvalidConfig(format!(
                    "{name} must be finite and > 0"
                )));
            }
        }
        let (frame, wps) = resolve(&cfg.mission)?;
        let clock = StepClock::new(cfg.dt_s)?;
        let wind = Wind::new(cfg.wind, cfg.dt_s)?;
        let pos = match &cfg.start {
            Some(p) => resolve_position(&frame, p),
            None => [0.0; 3],
        };
        if !pos.iter().all(|v| v.is_finite()) {
            return Err(VehicleError::InvalidConfig(
                "start position must be finite".into(),
            ));
        }
        let airspeed = hypot2(wind.total()[0], wind.total()[1]);
        Ok(Self {
            cfg,
            frame,
            wps,
            clock,
            progress: Progress::new(pos),
            wind,
            pos,
            vel_cmd: [0.0; 2],
            vel_ground: [0.0; 2],
            vz: 0.0,
            gust_est: [0.0; 2],
            yaw_rad: 0.0,
            roll_rad: 0.0,
            pitch_rad: 0.0,
            airspeed,
            energy: None,
        })
    }

    /// Attach the energy model hook: `power` gives electrical power in watts as a
    /// function of airspeed and climb rate; the battery state is integrated from it.
    pub fn with_energy(
        mut self,
        battery: BatteryConfig,
        power: impl PowerModel + 'static,
    ) -> Result<Self, VehicleError> {
        self.energy = Some((Battery::new(battery)?, Box::new(power)));
        Ok(self)
    }

    /// True once every waypoint has been reached and every hold has run out. The
    /// vehicle then hovers at the last waypoint.
    pub fn mission_complete(&self) -> bool {
        self.progress.complete(&self.wps)
    }

    /// Index of the waypoint being flown to (equals the waypoint count when done).
    pub fn waypoint_index(&self) -> usize {
        self.progress.index
    }

    /// Position in the mission's local frame: east, north, up in metres.
    pub fn position_enu_m(&self) -> [f64; 3] {
        self.pos
    }

    /// Horizontal airspeed, m/s.
    pub fn airspeed_mps(&self) -> f64 {
        self.airspeed
    }

    /// Energy drawn from the battery so far, Wh. `None` without an energy model.
    pub fn energy_used_wh(&self) -> Option<f64> {
        self.energy.as_ref().map(|(b, _)| b.used_wh())
    }

    fn step(&mut self) -> Result<(), VehicleError> {
        let dt = self.clock.dt();
        let c = &self.cfg;
        let (target, wp) = self.progress.target(&self.wps);
        let de = target[0] - self.pos[0];
        let dn = target[1] - self.pos[1];
        let dz = target[2] - self.pos[2];
        let dist = hypot2(de, dn);

        // --- Speed to command along the line to the target -------------------------
        let leg_speed = wp.and_then(|w| w.speed_mps).unwrap_or(c.cruise_speed_mps);
        let more_after = wp.is_some() && self.progress.index + 1 < self.wps.len();
        let brake = !(wp.is_some_and(|w| w.fly_through && w.hold_s <= 0.0) && more_after);
        let mut s_des = if brake {
            leg_speed.min(sqrt_controller(dist, KP, BRAKE_FRACTION * c.max_accel_mps2))
        } else {
            leg_speed
        };
        // Keep the flight-path angle within what the climb or descent limit allows, so
        // the vehicle arrives at the waypoint's altitude as it arrives over it.
        let vz_limit = if dz >= 0.0 {
            c.max_climb_mps
        } else {
            c.max_descent_mps
        };
        if dz.abs() > 0.5 * c.accept_radius_m {
            s_des = s_des.min(dist * vz_limit / dz.abs());
        }

        // --- Horizontal velocity command under acceleration and turn-rate limits ----
        let speed = hypot2(self.vel_cmd[0], self.vel_cmd[1]);
        let prev_cmd = self.vel_cmd;
        if speed < TURN_MIN_SPEED_MPS || dist < 1e-9 {
            let (ue, un) = if dist > 1e-9 {
                (de / dist, dn / dist)
            } else {
                (0.0, 0.0)
            };
            let dve = ue * s_des - self.vel_cmd[0];
            let dvn = un * s_des - self.vel_cmd[1];
            let dv = hypot2(dve, dvn);
            let lim = c.max_accel_mps2 * dt;
            let k = if dv > lim { lim / dv } else { 1.0 };
            self.vel_cmd[0] += dve * k;
            self.vel_cmd[1] += dvn * k;
        } else {
            let course = atan2(self.vel_cmd[0], self.vel_cmd[1]);
            let err = wrap_pi(atan2(de, dn) - course);
            // Slow down for large course errors so the turn radius shrinks.
            let s_des = s_des * cos(err).max(0.0);
            let rate_lim = (c.max_turn_rate_dps * DEG).min(c.max_accel_mps2 / speed);
            let dchi = err.clamp(-rate_lim * dt, rate_lim * dt);
            let a_lat = speed * dchi.abs() / dt;
            let a_long = (c.max_accel_mps2 * c.max_accel_mps2 - a_lat * a_lat)
                .max(0.0)
                .sqrt();
            let s_new = (speed + (s_des - speed).clamp(-a_long * dt, a_long * dt)).max(0.0);
            let v_new = [s_new * sin(course + dchi), s_new * cos(course + dchi)];
            // The arc and the speed change are limited separately above; clamp the
            // resulting velocity change so the total never exceeds the limit.
            let (dve, dvn) = (v_new[0] - prev_cmd[0], v_new[1] - prev_cmd[1]);
            let dv = hypot2(dve, dvn);
            let lim = c.max_accel_mps2 * dt;
            let k = if dv > lim { lim / dv } else { 1.0 };
            self.vel_cmd = [prev_cmd[0] + dve * k, prev_cmd[1] + dvn * k];
        }

        // --- Vertical velocity under climb, descent and acceleration limits ---------
        let vz_des = (sqrt_controller(dz.abs(), KP, BRAKE_FRACTION * c.max_vertical_accel_mps2)
            * dz.signum())
        .clamp(-c.max_descent_mps, c.max_climb_mps);
        let az = c.max_vertical_accel_mps2 * dt;
        self.vz += (vz_des - self.vz).clamp(-az, az);

        // --- Wind: mean is cancelled, the gust only as fast as it is learnt ----------
        self.wind.step();
        let gust = self.wind.turbulence();
        let mean = self.wind.mean();
        let total = self.wind.total();
        let learn = (dt / c.gust_rejection_tau_s).min(1.0);
        for (est, g) in self.gust_est.iter_mut().zip(gust) {
            *est += (g - *est) * learn;
        }
        // Air-relative velocity the vehicle must fly to make the commanded ground
        // velocity, given what it believes the wind is.
        let mut air = [
            self.vel_cmd[0] - mean[0] - self.gust_est[0],
            self.vel_cmd[1] - mean[1] - self.gust_est[1],
        ];
        let air_speed_cmd = hypot2(air[0], air[1]);
        if air_speed_cmd > c.max_airspeed_mps {
            let k = c.max_airspeed_mps / air_speed_cmd;
            air = [air[0] * k, air[1] * k];
            // The command cannot be met: carry what is achievable so it does not wind up.
            self.vel_cmd = [
                air[0] + mean[0] + self.gust_est[0],
                air[1] + mean[1] + self.gust_est[1],
            ];
        }
        self.vel_ground = [air[0] + total[0], air[1] + total[1]];
        self.airspeed = hypot2(air[0], air[1]);

        // --- Integrate position ------------------------------------------------------
        let next = [
            self.pos[0] + self.vel_ground[0] * dt,
            self.pos[1] + self.vel_ground[1] * dt,
            self.pos[2] + self.vz * dt,
        ];
        if !next.iter().all(|v| v.is_finite()) {
            return Err(VehicleError::Numerical("kinematic position update"));
        }
        self.pos = next;

        // --- Heading and an attitude estimate from the commanded acceleration --------
        let s_cmd = hypot2(self.vel_cmd[0], self.vel_cmd[1]);
        if s_cmd > YAW_MIN_SPEED_MPS {
            self.yaw_rad = atan2(self.vel_cmd[0], self.vel_cmd[1]);
        }
        let ae = (self.vel_cmd[0] - prev_cmd[0]) / dt;
        let an = (self.vel_cmd[1] - prev_cmd[1]) / dt;
        let (sy, cy) = (sin(self.yaw_rad), cos(self.yaw_rad));
        let a_fwd = ae * sy + an * cy;
        let a_right = ae * cy - an * sy;
        self.pitch_rad = -atan(a_fwd / STANDARD_GRAVITY);
        self.roll_rad = atan(a_right / STANDARD_GRAVITY);

        // --- Energy --------------------------------------------------------------------
        if let Some((battery, power)) = &mut self.energy {
            battery.step(power.power_w(self.airspeed, self.vz), dt);
        }

        // --- Mission progress ------------------------------------------------------------
        let reached = wp.is_some_and(|w| {
            let d = [
                w.enu[0] - self.pos[0],
                w.enu[1] - self.pos[1],
                w.enu[2] - self.pos[2],
            ];
            (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt() <= self.cfg.accept_radius_m
        });
        self.progress.update(&self.wps, reached, dt);
        self.clock.tick();
        Ok(())
    }
}

impl VehicleBackend for Kinematic {
    fn id(&self) -> &str {
        &self.cfg.id
    }

    fn advance(&mut self, t_s: f64) -> Result<(), VehicleError> {
        for _ in 0..self.clock.steps_until(t_s)? {
            self.step()?;
        }
        Ok(())
    }

    fn state(&self) -> VehicleState {
        let g = self.frame.to_geo(self.pos);
        let mode = if self.mission_complete() {
            "HOLD"
        } else if self.progress.hold_remaining_s.is_some() {
            "LOITER"
        } else {
            "MISSION"
        };
        VehicleState {
            t_s: self.clock.time(),
            position_valid: true,
            age_s: 0.0,
            lat_deg: g.lat_deg,
            lon_deg: g.lon_deg,
            alt_msl_m: g.alt_msl_m,
            height_above_home_m: self.pos[2],
            vel_ned_mps: [self.vel_ground[1], self.vel_ground[0], -self.vz],
            attitude: Some(Attitude {
                roll_deg: self.roll_rad / DEG,
                pitch_deg: self.pitch_rad / DEG,
                yaw_deg: heading_deg(self.yaw_rad),
            }),
            armed: Some(true),
            flight_mode: Some(mode.to_string()),
            airspeed_mps: Some(self.airspeed),
            throttle_pct: None,
            battery: self.energy.as_ref().map(|(b, _)| b.state()),
            radio: None,
            gnss: None,
        }
    }

    fn capabilities(&self) -> Capabilities {
        Capabilities {
            fidelity: Fidelity::Kinematic,
            deterministic: true,
            attitude: true,
            battery: self.energy.is_some(),
            radio_status: false,
            gnss_status: false,
            commands_vehicle: false,
        }
    }
}
