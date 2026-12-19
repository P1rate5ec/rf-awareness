//! Point-mass multirotor: thrust, gravity, quadratic drag, cascaded controller, RK4.

use crate::clock::StepClock;
use crate::energy::{Battery, BatteryConfig};
use crate::geo::LocalFrame;
use crate::math::{DEG, asin, atan2, cos, exp, heading_deg, hypot2, sin, sqrt_controller, tan};
use crate::mission::{Mission, Position, Progress, ResolvedWaypoint, resolve, resolve_position};
use crate::wind::{Wind, WindConfig};
use crate::{
    Attitude, Capabilities, Fidelity, SEA_LEVEL_AIR_DENSITY, STANDARD_GRAVITY, VehicleBackend,
    VehicleError, VehicleState,
};
use serde::{Deserialize, Serialize};

/// Fixed integration step: 100 Hz.
const DT_S: f64 = 0.01;
/// Lowest collective thrust the controller will command, as a fraction of weight.
const MIN_THRUST_FRACTION: f64 = 0.05;

/// Rotor and drive-train parameters for the electrical power estimate.
///
/// Power is ideal induced power from momentum theory in hover,
/// `T^1.5 / sqrt(2 * rho * A)`, divided by `efficiency`, plus `avionics_w`. That formula
/// is exact only for an ideal rotor in hover; in forward flight real rotors need less
/// induced power and more profile power, which is not modelled.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Propulsion {
    /// Total rotor disk area (all rotors), m^2.
    pub disk_area_m2: f64,
    /// Overall efficiency from battery to ideal induced power (rotor figure of merit
    /// times motor and ESC efficiency), 0..1.
    pub efficiency: f64,
    /// Constant draw of everything else, W.
    pub avionics_w: f64,
}

/// Ideal induced power of a hovering rotor from momentum theory, W:
/// `P = T^1.5 / sqrt(2 * rho * A)`.
pub fn momentum_hover_power_w(thrust_n: f64, air_density_kgm3: f64, disk_area_m2: f64) -> f64 {
    let t = thrust_n.max(0.0);
    t * t.sqrt() / (2.0 * air_density_kgm3 * disk_area_m2).sqrt()
}

/// Parameters of the point-mass multirotor.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PointMassConfig {
    /// Vehicle identifier.
    pub id: String,
    /// Mission to fly.
    pub mission: Mission,
    /// Start position. `None` starts on the ground at the mission origin.
    #[serde(default)]
    pub start: Option<Position>,
    /// Start armed. A disarmed vehicle produces no thrust.
    pub armed: bool,
    /// Mass, kg.
    pub mass_kg: f64,
    /// Largest total thrust, N.
    pub max_thrust_n: f64,
    /// Drag area `Cd * A`, m^2. Drag force is `0.5 * rho * CdA * |v_air| * v_air`.
    pub drag_area_m2: f64,
    /// Air density, kg/m^3.
    pub air_density_kgm3: f64,
    /// Gravitational acceleration, m/s^2.
    pub gravity_mps2: f64,
    /// Largest tilt of the thrust vector from vertical, degrees.
    pub max_tilt_deg: f64,
    /// Largest horizontal speed setpoint, m/s.
    pub max_speed_mps: f64,
    /// Largest climb-rate setpoint, m/s.
    pub max_climb_mps: f64,
    /// Largest descent-rate setpoint, m/s.
    pub max_descent_mps: f64,
    /// Position loop gain, 1/s.
    pub pos_p: f64,
    /// Horizontal velocity loop proportional gain, (m/s^2)/(m/s).
    pub vel_p: f64,
    /// Horizontal velocity loop integral gain, (m/s^2)/m.
    pub vel_i: f64,
    /// Vertical velocity loop proportional gain.
    pub vel_z_p: f64,
    /// Vertical velocity loop integral gain.
    pub vel_z_i: f64,
    /// Time constant with which the thrust vector follows its command (stands in for
    /// the attitude and motor response), s.
    pub thrust_tau_s: f64,
    /// A waypoint counts as reached inside this distance (3D), m.
    pub accept_radius_m: f64,
    /// Wind and turbulence.
    #[serde(default)]
    pub wind: WindConfig,
    /// Rotor data for the electrical power estimate. Needed for battery reporting.
    #[serde(default)]
    pub propulsion: Option<Propulsion>,
    /// Battery. Needs `propulsion`.
    #[serde(default)]
    pub battery: Option<BatteryConfig>,
}

impl PointMassConfig {
    /// Defaults for a 1.5 kg quadrotor with a 2:1 thrust-to-weight ratio.
    pub fn new(id: impl Into<String>, mission: Mission) -> Self {
        Self {
            id: id.into(),
            mission,
            start: None,
            armed: true,
            mass_kg: 1.5,
            max_thrust_n: 2.0 * 1.5 * STANDARD_GRAVITY,
            drag_area_m2: 0.05,
            air_density_kgm3: SEA_LEVEL_AIR_DENSITY,
            gravity_mps2: STANDARD_GRAVITY,
            max_tilt_deg: 35.0,
            max_speed_mps: 10.0,
            max_climb_mps: 3.0,
            max_descent_mps: 2.0,
            pos_p: 0.95,
            vel_p: 1.8,
            vel_i: 0.4,
            vel_z_p: 4.0,
            vel_z_i: 2.0,
            thrust_tau_s: 0.1,
            accept_radius_m: 1.0,
            wind: WindConfig::default(),
            propulsion: None,
            battery: None,
        }
    }

    /// Drag constant `k` in `F = k * |v| * v`, N/(m/s)^2.
    pub fn drag_k(&self) -> f64 {
        0.5 * self.air_density_kgm3 * self.drag_area_m2
    }
}

/// Running totals for checking the work-energy balance of the integrator.
///
/// `kinetic_j + potential_j` changes by exactly `thrust_work_j + drag_work_j -
/// ground_loss_j` in the continuous model.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct EnergyAudit {
    /// Kinetic energy now, J.
    pub kinetic_j: f64,
    /// Potential energy now relative to the home altitude, J.
    pub potential_j: f64,
    /// Work done by thrust since the start, J.
    pub thrust_work_j: f64,
    /// Work done by drag since the start, J (negative in still air).
    pub drag_work_j: f64,
    /// Kinetic energy removed by ground contact since the start, J.
    pub ground_loss_j: f64,
}

/// Point-mass multirotor.
///
/// Translation is real Newtonian dynamics of a point mass. Rotation is not simulated:
/// the thrust vector follows its command through a first-order lag and is limited in
/// tilt and magnitude. Not a 6-DOF model. See `MODELS.md`.
pub struct PointMass {
    cfg: PointMassConfig,
    frame: LocalFrame,
    wps: Vec<ResolvedWaypoint>,
    clock: StepClock,
    progress: Progress,
    wind: Wind,
    armed: bool,
    pos: [f64; 3],
    vel: [f64; 3],
    thrust: [f64; 3],
    integ: [f64; 3],
    yaw_rad: f64,
    thrust_alpha: f64,
    thrust_work_j: f64,
    drag_work_j: f64,
    ground_loss_j: f64,
    airspeed: f64,
    battery: Option<Battery>,
}

impl PointMass {
    /// Build a vehicle at rest at its start position.
    pub fn new(cfg: PointMassConfig) -> Result<Self, VehicleError> {
        let positive = [
            ("mass_kg", cfg.mass_kg),
            ("max_thrust_n", cfg.max_thrust_n),
            ("air_density_kgm3", cfg.air_density_kgm3),
            ("gravity_mps2", cfg.gravity_mps2),
            ("max_tilt_deg", cfg.max_tilt_deg),
            ("max_speed_mps", cfg.max_speed_mps),
            ("max_climb_mps", cfg.max_climb_mps),
            ("max_descent_mps", cfg.max_descent_mps),
            ("pos_p", cfg.pos_p),
            ("vel_p", cfg.vel_p),
            ("vel_z_p", cfg.vel_z_p),
            ("thrust_tau_s", cfg.thrust_tau_s),
            ("accept_radius_m", cfg.accept_radius_m),
        ];
        for (name, v) in positive {
            if !(v.is_finite() && v > 0.0) {
                return Err(VehicleError::InvalidConfig(format!(
                    "{name} must be finite and > 0"
                )));
            }
        }
        for (name, v) in [
            ("drag_area_m2", cfg.drag_area_m2),
            ("vel_i", cfg.vel_i),
            ("vel_z_i", cfg.vel_z_i),
        ] {
            if !(v.is_finite() && v >= 0.0) {
                return Err(VehicleError::InvalidConfig(format!(
                    "{name} must be finite and >= 0"
                )));
            }
        }
        if cfg.max_tilt_deg >= 80.0 {
            return Err(VehicleError::InvalidConfig(
                "max_tilt_deg must be below 80".into(),
            ));
        }
        if cfg.max_thrust_n <= cfg.mass_kg * cfg.gravity_mps2 {
            return Err(VehicleError::InvalidConfig(
                "max_thrust_n must exceed the weight, or the vehicle cannot hover".into(),
            ));
        }
        if let Some(p) = &cfg.propulsion {
            let ok = p.disk_area_m2.is_finite()
                && p.disk_area_m2 > 0.0
                && p.efficiency.is_finite()
                && p.efficiency > 0.0
                && p.efficiency <= 1.0
                && p.avionics_w.is_finite()
                && p.avionics_w >= 0.0;
            if !ok {
                return Err(VehicleError::InvalidConfig(
                    "propulsion: disk area > 0, 0 < efficiency <= 1, avionics >= 0".into(),
                ));
            }
        }
        let battery = match (&cfg.battery, &cfg.propulsion) {
            (Some(b), Some(_)) => Some(Battery::new(*b)?),
            (Some(_), None) => {
                return Err(VehicleError::InvalidConfig(
                    "battery needs propulsion data for the power estimate".into(),
                ));
            }
            _ => None,
        };
        let (frame, wps) = resolve(&cfg.mission)?;
        let wind = Wind::new(cfg.wind, DT_S)?;
        let pos = match &cfg.start {
            Some(p) => resolve_position(&frame, p),
            None => [0.0; 3],
        };
        if !pos.iter().all(|v| v.is_finite()) || pos[2] < 0.0 {
            return Err(VehicleError::InvalidConfig(
                "start position must be finite and not below the home altitude".into(),
            ));
        }
        Ok(Self {
            frame,
            wps,
            clock: StepClock::new(DT_S)?,
            progress: Progress::new(pos),
            airspeed: hypot2(wind.total()[0], wind.total()[1]),
            wind,
            armed: cfg.armed,
            pos,
            vel: [0.0; 3],
            thrust: [0.0; 3],
            integ: [0.0; 3],
            yaw_rad: 0.0,
            thrust_alpha: 1.0 - exp(-DT_S / cfg.thrust_tau_s),
            thrust_work_j: 0.0,
            drag_work_j: 0.0,
            ground_loss_j: 0.0,
            battery,
            cfg,
        })
    }

    /// Arm or disarm. A disarmed vehicle has zero thrust and falls.
    pub fn set_armed(&mut self, armed: bool) {
        self.armed = armed;
        if !armed {
            self.thrust = [0.0; 3];
            self.integ = [0.0; 3];
        }
    }

    /// True once every waypoint has been reached and every hold has run out.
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

    /// Velocity in the mission's local frame: east, north, up in m/s.
    pub fn velocity_enu_mps(&self) -> [f64; 3] {
        self.vel
    }

    /// Thrust vector now, east-north-up, N.
    pub fn thrust_enu_n(&self) -> [f64; 3] {
        self.thrust
    }

    /// Electrical power now, W. `None` without propulsion data.
    pub fn electrical_power_w(&self) -> Option<f64> {
        self.cfg.propulsion.map(|p| {
            if !self.armed {
                return p.avionics_w;
            }
            let t = norm3(self.thrust);
            momentum_hover_power_w(t, self.cfg.air_density_kgm3, p.disk_area_m2) / p.efficiency
                + p.avionics_w
        })
    }

    /// Work-energy totals for checking the integrator.
    pub fn energy_audit(&self) -> EnergyAudit {
        let v2 = self.vel[0] * self.vel[0] + self.vel[1] * self.vel[1] + self.vel[2] * self.vel[2];
        EnergyAudit {
            kinetic_j: 0.5 * self.cfg.mass_kg * v2,
            potential_j: self.cfg.mass_kg * self.cfg.gravity_mps2 * self.pos[2],
            thrust_work_j: self.thrust_work_j,
            drag_work_j: self.drag_work_j,
            ground_loss_j: self.ground_loss_j,
        }
    }

    /// Thrust command from the cascaded position and velocity controller.
    fn controller(&mut self, target: [f64; 3], speed_limit: f64) -> [f64; 3] {
        let c = &self.cfg;
        let m = c.mass_kg;
        let g = c.gravity_mps2;
        let weight = m * g;
        let tan_tilt = tan(c.max_tilt_deg * DEG);

        // Position loop: velocity setpoint, braking within what the tilt limit allows.
        let de = target[0] - self.pos[0];
        let dn = target[1] - self.pos[1];
        let dist = hypot2(de, dn);
        let s_sp = speed_limit.min(sqrt_controller(dist, c.pos_p, 0.5 * g * tan_tilt));
        let (ve_sp, vn_sp) = if dist > 1e-9 {
            (de / dist * s_sp, dn / dist * s_sp)
        } else {
            (0.0, 0.0)
        };
        let vz_sp =
            (c.pos_p * (target[2] - self.pos[2])).clamp(-c.max_descent_mps, c.max_climb_mps);

        // Velocity loop: PI to acceleration, gravity feed-forward.
        let err = [
            ve_sp - self.vel[0],
            vn_sp - self.vel[1],
            vz_sp - self.vel[2],
        ];
        let a_sp = [
            c.vel_p * err[0] + self.integ[0],
            c.vel_p * err[1] + self.integ[1],
            c.vel_z_p * err[2] + self.integ[2],
        ];
        let mut cmd = [m * a_sp[0], m * a_sp[1], m * (a_sp[2] + g)];

        // Limits. Vertical thrust has priority; the horizontal part gets what the tilt
        // limit and the remaining thrust allow.
        let tz_raw = cmd[2];
        cmd[2] = tz_raw.clamp(MIN_THRUST_FRACTION * weight, c.max_thrust_n);
        let sat_z = cmd[2] != tz_raw;
        let th = hypot2(cmd[0], cmd[1]);
        let th_max = (cmd[2] * tan_tilt).min(
            (c.max_thrust_n * c.max_thrust_n - cmd[2] * cmd[2])
                .max(0.0)
                .sqrt(),
        );
        let sat_h = th > th_max;
        if sat_h {
            let k = th_max / th;
            cmd[0] *= k;
            cmd[1] *= k;
        }

        // Integrators with conditional anti-windup.
        if !sat_h {
            self.integ[0] += c.vel_i * err[0] * DT_S;
            self.integ[1] += c.vel_i * err[1] * DT_S;
        }
        if !sat_z {
            self.integ[2] += c.vel_z_i * err[2] * DT_S;
        }
        let i_h_max = g * tan_tilt;
        let ih = hypot2(self.integ[0], self.integ[1]);
        if ih > i_h_max {
            self.integ[0] *= i_h_max / ih;
            self.integ[1] *= i_h_max / ih;
        }
        self.integ[2] = self.integ[2].clamp(-0.5 * g, 0.5 * g);
        cmd
    }

    /// Time derivative of velocity and of the two work integrals for a held thrust and wind.
    fn derivative(&self, vel: [f64; 3], wind: [f64; 2]) -> ([f64; 3], f64, f64) {
        let m = self.cfg.mass_kg;
        let k = self.cfg.drag_k();
        let va = [vel[0] - wind[0], vel[1] - wind[1], vel[2]];
        let s = norm3(va);
        let drag = [-k * s * va[0], -k * s * va[1], -k * s * va[2]];
        let t = self.thrust;
        let acc = [
            (t[0] + drag[0]) / m,
            (t[1] + drag[1]) / m,
            (t[2] + drag[2]) / m - self.cfg.gravity_mps2,
        ];
        (acc, dot3(t, vel), dot3(drag, vel))
    }

    fn step(&mut self) -> Result<(), VehicleError> {
        let dt = DT_S;
        let (target, wp) = self.progress.target(&self.wps);
        let wp = wp.copied();
        let speed_limit = wp
            .and_then(|w| w.speed_mps)
            .unwrap_or(self.cfg.max_speed_mps)
            .min(self.cfg.max_speed_mps);

        // Thrust follows its command through a first-order lag (exact for a held command).
        if self.armed {
            let cmd = self.controller(target, speed_limit);
            for (t, c) in self.thrust.iter_mut().zip(cmd) {
                *t += (c - *t) * self.thrust_alpha;
            }
        } else {
            self.thrust = [0.0; 3];
        }

        self.wind.step();
        let w = self.wind.total();
        let weight = self.cfg.mass_kg * self.cfg.gravity_mps2;
        let resting = self.pos[2] <= 0.0 && self.vel[2] <= 0.0 && self.thrust[2] <= weight;

        if resting {
            // Held by the ground: no motion. (Ground friction is taken as enough to
            // hold against wind and any horizontal thrust.)
            self.pos[2] = 0.0;
            self.vel = [0.0; 3];
        } else {
            // Classical RK4 on position, velocity and the two work integrals.
            let p0 = self.pos;
            let v0 = self.vel;
            let (a1, t1, d1) = self.derivative(v0, w);
            let v2 = add_scaled(v0, a1, 0.5 * dt);
            let (a2, t2, d2) = self.derivative(v2, w);
            let v3 = add_scaled(v0, a2, 0.5 * dt);
            let (a3, t3, d3) = self.derivative(v3, w);
            let v4 = add_scaled(v0, a3, dt);
            let (a4, t4, d4) = self.derivative(v4, w);
            let mut pos = p0;
            let mut vel = v0;
            for i in 0..3 {
                pos[i] += dt / 6.0 * (v0[i] + 2.0 * v2[i] + 2.0 * v3[i] + v4[i]);
                vel[i] += dt / 6.0 * (a1[i] + 2.0 * a2[i] + 2.0 * a3[i] + a4[i]);
            }
            if !(pos.iter().all(|v| v.is_finite()) && vel.iter().all(|v| v.is_finite())) {
                return Err(VehicleError::Numerical("point-mass RK4 step"));
            }
            self.thrust_work_j += dt / 6.0 * (t1 + 2.0 * t2 + 2.0 * t3 + t4);
            self.drag_work_j += dt / 6.0 * (d1 + 2.0 * d2 + 2.0 * d3 + d4);
            if pos[2] < 0.0 {
                // Inelastic ground contact at the home altitude: the vehicle stops.
                let m = self.cfg.mass_kg;
                self.ground_loss_j += 0.5 * m * dot3(vel, vel) + m * self.cfg.gravity_mps2 * pos[2];
                pos[2] = 0.0;
                vel = [0.0; 3];
            }
            self.pos = pos;
            self.vel = vel;
        }

        self.airspeed = hypot2(self.vel[0] - w[0], self.vel[1] - w[1]);
        if hypot2(self.vel[0], self.vel[1]) > 1.0 {
            self.yaw_rad = atan2(self.vel[0], self.vel[1]);
        }
        let power = self.electrical_power_w();
        if let (Some(b), Some(p)) = (&mut self.battery, power) {
            b.step(p, dt);
        }

        let reached = wp.is_some_and(|wpt| {
            let d = [
                wpt.enu[0] - self.pos[0],
                wpt.enu[1] - self.pos[1],
                wpt.enu[2] - self.pos[2],
            ];
            norm3(d) <= self.cfg.accept_radius_m
        });
        self.progress.update(&self.wps, reached, dt);
        self.clock.tick();
        Ok(())
    }

    fn attitude(&self) -> Attitude {
        let t = norm3(self.thrust);
        let (mut roll, mut pitch) = (0.0, 0.0);
        if t > 1e-9 {
            // Thrust direction in the heading frame: forward, right, up.
            let (sy, cy) = (sin(self.yaw_rad), cos(self.yaw_rad));
            let f = (self.thrust[0] * sy + self.thrust[1] * cy) / t;
            let r = (self.thrust[0] * cy - self.thrust[1] * sy) / t;
            let u = self.thrust[2] / t;
            roll = asin(r);
            pitch = atan2(-f, u);
        }
        Attitude {
            roll_deg: roll / DEG,
            pitch_deg: pitch / DEG,
            yaw_deg: heading_deg(self.yaw_rad),
        }
    }
}

fn norm3(v: [f64; 3]) -> f64 {
    dot3(v, v).sqrt()
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn add_scaled(a: [f64; 3], b: [f64; 3], k: f64) -> [f64; 3] {
    [a[0] + b[0] * k, a[1] + b[1] * k, a[2] + b[2] * k]
}

impl VehicleBackend for PointMass {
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
        let mode = if !self.armed {
            "DISARMED"
        } else if self.mission_complete() {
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
            vel_ned_mps: [self.vel[1], self.vel[0], -self.vel[2]],
            attitude: Some(self.attitude()),
            armed: Some(self.armed),
            flight_mode: Some(mode.to_string()),
            airspeed_mps: Some(self.airspeed),
            throttle_pct: Some(100.0 * norm3(self.thrust) / self.cfg.max_thrust_n),
            battery: self.battery.as_ref().map(Battery::state),
            radio: None,
            gnss: None,
        }
    }

    fn capabilities(&self) -> Capabilities {
        Capabilities {
            fidelity: Fidelity::PointMass,
            deterministic: true,
            attitude: true,
            battery: self.battery.is_some(),
            radio_status: false,
            gnss_status: false,
            commands_vehicle: false,
        }
    }
}
