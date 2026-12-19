//! Propulsion, battery, atmosphere and forward-flight models. See `MODELS.md` for
//! sources, validity ranges and simplifications. All quantities are SI unless a name
//! carries a unit.

use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// Standard gravity, m/s^2.
pub const G0: f64 = 9.806_65;
/// Specific gas constant of dry air, J/(kg K).
pub const R_AIR: f64 = 287.052_87;
/// ISA sea-level density, kg/m^3.
pub const RHO0: f64 = 1.225;
/// Metres per inch.
pub const INCH: f64 = 0.0254;
/// Induced-power factor (non-ideal inflow) used in forward flight.
pub const KAPPA: f64 = 1.15;
/// ESC efficiency (switching and conduction losses), assumed constant.
pub const ESC_EFFICIENCY: f64 = 0.95;
/// Wiring and connector resistance between pack and ESCs, ohms.
pub const WIRING_RESISTANCE_OHM: f64 = 0.005;
/// Full-throttle drive loss: extra series resistance, as a multiple of the motor's
/// winding resistance, that reproduces measured full-throttle speed (commutation and
/// timing losses, hot windings, ESC drop). Calibrated on one motor family, see MODELS.md.
pub const FULL_THROTTLE_LOSS_FACTOR: f64 = 3.0;
/// Peukert-like exponent for lithium packs above 1C (see MODELS.md).
pub const PEUKERT_K: f64 = 1.05;

/// ISA static pressure at a geopotential altitude in the troposphere (0 to 11 km), Pa.
pub fn isa_pressure_pa(altitude_m: f64) -> f64 {
    let h = altitude_m.clamp(-500.0, 11_000.0);
    101_325.0 * (1.0 - 2.255_77e-5 * h).powf(5.255_88)
}

/// ISA temperature at altitude, degrees C.
pub fn isa_temperature_c(altitude_m: f64) -> f64 {
    15.0 - 0.0065 * altitude_m.clamp(-500.0, 11_000.0)
}

/// Dry-air density from ISA pressure at `altitude_m` and the actual outside air
/// temperature (so a temperature offset from ISA is honoured), kg/m^3.
pub fn air_density(altitude_m: f64, temperature_c: f64) -> f64 {
    let t_k = (temperature_c + 273.15).max(150.0);
    isa_pressure_pa(altitude_m) / (R_AIR * t_k)
}

/// Representative static thrust and power coefficients from pitch-to-diameter ratio.
///
/// Our own two-constant form for thin carbon multirotor propellers, pitch ratio 0.25 to
/// 0.6: `CT = 0.22 p/D`, `CP = 0.12 (p/D)^1.5`, which fixes the figure of merit at about
/// 0.69. Anchored on one manufacturer bench test (see MODELS.md); expect about +/-15 %.
/// Not derived from any third-party table.
pub fn representative_coefficients(pitch_ratio: f64) -> (f64, f64) {
    let pr = pitch_ratio.clamp(0.2, 0.8);
    (0.22 * pr, 0.12 * pr.powf(1.5))
}

/// Static thrust of one propeller, N: `T = CT * rho * n^2 * D^4`, n in rev/s.
pub fn prop_thrust_n(ct: f64, rho: f64, n_rps: f64, diameter_m: f64) -> f64 {
    ct * rho * n_rps * n_rps * diameter_m.powi(4)
}

/// Static shaft power of one propeller, W: `P = CP * rho * n^3 * D^5`.
pub fn prop_power_w(cp: f64, rho: f64, n_rps: f64, diameter_m: f64) -> f64 {
    cp * rho * n_rps.powi(3) * diameter_m.powi(5)
}

/// Rotation rate that gives a static thrust, rev/s.
pub fn prop_speed_for_thrust(ct: f64, rho: f64, thrust_n: f64, diameter_m: f64) -> f64 {
    (thrust_n.max(0.0) / (ct * rho * diameter_m.powi(4))).sqrt()
}

/// Ideal (momentum theory) induced hover power, W: `P = T^1.5 / sqrt(2 rho A)`.
pub fn ideal_hover_power_w(thrust_n: f64, rho: f64, disk_area_m2: f64) -> f64 {
    thrust_n.max(0.0).powf(1.5) / (2.0 * rho * disk_area_m2).sqrt()
}

/// Hover shaft power with a figure of merit, W.
pub fn hover_power_w(thrust_n: f64, rho: f64, disk_area_m2: f64, figure_of_merit: f64) -> f64 {
    ideal_hover_power_w(thrust_n, rho, disk_area_m2) / figure_of_merit
}

/// Figure of merit implied by static coefficients: `FM = CT^1.5 / (CP * sqrt(pi/2))`.
///
/// Follows from the two definitions above with `A = pi D^2 / 4`.
pub fn figure_of_merit(ct: f64, cp: f64) -> f64 {
    ct.powf(1.5) / (cp * (PI / 2.0).sqrt())
}

/// Electrical operating point of one motor.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MotorPoint {
    pub rpm: f64,
    pub shaft_power_w: f64,
    /// Motor (phase-equivalent DC) current, A.
    pub current_a: f64,
    /// Equivalent DC voltage across the motor, V.
    pub voltage_v: f64,
    /// Shaft power over electrical power into the motor.
    pub efficiency: f64,
}

/// Three-constant motor model: current and voltage needed to turn a load.
///
/// `I = Q * Kv + I0`, `V = I R + omega / Kv`, with Kv in rad/s per volt and the torque
/// constant equal to `1/Kv`.
pub fn motor_point(
    kv_rpm_per_v: f64,
    resistance_ohm: f64,
    no_load_current_a: f64,
    n_rps: f64,
    shaft_power_w: f64,
) -> MotorPoint {
    let kv = kv_rpm_per_v * 2.0 * PI / 60.0;
    let omega = 2.0 * PI * n_rps;
    let torque = if omega > 0.0 {
        shaft_power_w / omega
    } else {
        0.0
    };
    let current = torque * kv + no_load_current_a;
    let voltage = current * resistance_ohm + omega / kv;
    let elec = voltage * current;
    MotorPoint {
        rpm: n_rps * 60.0,
        shaft_power_w,
        current_a: current,
        voltage_v: voltage,
        efficiency: if elec > 0.0 {
            shaft_power_w / elec
        } else {
            0.0
        },
    }
}

/// Battery pack as seen by the loads, at one temperature case.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Pack {
    /// Nominal open-circuit voltage, V.
    pub voc_v: f64,
    /// Pack plus wiring resistance, ohms.
    pub resistance_ohm: f64,
    /// Rated capacity (all parallel packs), Ah.
    pub rated_ah: f64,
    /// Capacity planned for use at this temperature (derated, reserve removed), Ah.
    pub usable_ah: f64,
}

impl Pack {
    /// Current and loaded voltage when the pack delivers `power_w`. `None` if the pack
    /// cannot deliver it (past the maximum-power point).
    pub fn draw(&self, power_w: f64) -> Option<(f64, f64)> {
        if power_w <= 0.0 {
            return Some((0.0, self.voc_v));
        }
        let disc = self.voc_v * self.voc_v - 4.0 * self.resistance_ohm * power_w;
        if disc < 0.0 {
            return None;
        }
        let i = if self.resistance_ohm > 0.0 {
            (self.voc_v - disc.sqrt()) / (2.0 * self.resistance_ohm)
        } else {
            power_w / self.voc_v
        };
        Some((i, self.voc_v - i * self.resistance_ohm))
    }

    /// Time to use the usable capacity at a constant current, s, with a mild
    /// Peukert-like reduction above 1C.
    pub fn endurance_s(&self, current_a: f64) -> f64 {
        if current_a <= 0.0 {
            return 0.0;
        }
        let c_rate = current_a / self.rated_ah;
        let factor = if c_rate > 1.0 {
            c_rate.powf(-(PEUKERT_K - 1.0))
        } else {
            1.0
        };
        self.usable_ah * factor / current_a * 3600.0
    }
}

/// Low, expected and high multipliers at one cell temperature.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Derating {
    /// Cell temperature the factors apply to, degrees C.
    pub cell_temperature_c: f64,
    /// Capacity multiplier: pessimistic, expected, optimistic.
    pub capacity_low: f64,
    pub capacity_expected: f64,
    pub capacity_high: f64,
    /// Internal-resistance multiplier matching each capacity case
    /// (largest for the pessimistic case).
    pub resistance_low_case: f64,
    pub resistance_expected: f64,
    pub resistance_high_case: f64,
}

/// Cold-derating table: (cell temperature C, capacity low/expected/high, resistance
/// multiplier expected). Our own approximation, see MODELS.md: NOT fitted to a pouch
/// LiPo data set, because no open one was found.
pub const DERATING_TABLE: [(f64, f64, f64, f64, f64); 6] = [
    (-30.0, 0.20, 0.40, 0.58, 7.0),
    (-20.0, 0.40, 0.58, 0.72, 4.5),
    (-10.0, 0.65, 0.75, 0.85, 3.0),
    (0.0, 0.80, 0.88, 0.94, 2.0),
    (10.0, 0.90, 0.95, 0.98, 1.4),
    (25.0, 1.00, 1.00, 1.00, 1.0),
];

/// Capacity and resistance multipliers at a cell temperature, linearly interpolated in
/// [`DERATING_TABLE`] and held constant outside it.
pub fn cold_derating(cell_temperature_c: f64) -> Derating {
    let t = cell_temperature_c.clamp(DERATING_TABLE[0].0, DERATING_TABLE[5].0);
    let mut row = DERATING_TABLE[5];
    for w in DERATING_TABLE.windows(2) {
        let (a, b) = (w[0], w[1]);
        if t >= a.0 && t <= b.0 {
            let f = (t - a.0) / (b.0 - a.0);
            let l = |x: f64, y: f64| x + (y - x) * f;
            row = (t, l(a.1, b.1), l(a.2, b.2), l(a.3, b.3), l(a.4, b.4));
            break;
        }
    }
    // Resistance band: 1 + (m - 1) scaled by 0.6 (optimistic) and 1.5 (pessimistic).
    let m = row.4;
    Derating {
        cell_temperature_c,
        capacity_low: row.1,
        capacity_expected: row.2,
        capacity_high: row.3,
        resistance_low_case: 1.0 + (m - 1.0) * 1.5,
        resistance_expected: m,
        resistance_high_case: 1.0 + (m - 1.0) * 0.6,
    }
}

/// Shaft power in steady level forward flight, all rotors together.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ForwardPoint {
    pub airspeed_mps: f64,
    /// Total rotor thrust needed (weight and drag), N.
    pub thrust_n: f64,
    pub induced_w: f64,
    pub profile_w: f64,
    pub parasite_w: f64,
    pub shaft_power_w: f64,
}

/// Forward-flight shaft power: Glauert induced velocity, constant-coefficient profile
/// power and flat-plate parasitic drag. At zero speed it equals [`hover_power_w`].
pub fn forward_flight(
    weight_n: f64,
    rho: f64,
    total_disk_area_m2: f64,
    drag_area_m2: f64,
    figure_of_merit: f64,
    airspeed_mps: f64,
) -> ForwardPoint {
    let v = airspeed_mps.max(0.0);
    let drag = 0.5 * rho * drag_area_m2 * v * v;
    let thrust = (weight_n * weight_n + drag * drag).sqrt();
    let tilt = drag.atan2(weight_n);
    let vh = (thrust / (2.0 * rho * total_disk_area_m2)).sqrt();
    // Glauert: vi = vh^2 / sqrt((v cos a)^2 + (v sin a + vi)^2), damped fixed point.
    let (vc, vs) = (v * tilt.cos(), v * tilt.sin());
    let mut vi = vh;
    for _ in 0..200 {
        let next = vh * vh / (vc * vc + (vs + vi) * (vs + vi)).sqrt();
        vi = 0.5 * (vi + next);
    }
    let induced = KAPPA * thrust * vi;
    let profile = (thrust * vh * (1.0 / figure_of_merit - KAPPA)).max(0.0);
    let parasite = drag * v;
    ForwardPoint {
        airspeed_mps: v,
        thrust_n: thrust,
        induced_w: induced,
        profile_w: profile,
        parasite_w: parasite,
        shaft_power_w: induced + profile + parasite,
    }
}

/// Find the full-throttle rotation rate of one motor and propeller on a pack shared by
/// `motor_count` motors, including voltage sag. Returns rev/s.
#[allow(clippy::too_many_arguments)]
pub fn full_throttle_speed_rps(
    kv_rpm_per_v: f64,
    resistance_ohm: f64,
    no_load_current_a: f64,
    cp: f64,
    rho: f64,
    diameter_m: f64,
    motor_count: u32,
    pack: &Pack,
    other_current_a: f64,
) -> f64 {
    let kv = kv_rpm_per_v * 2.0 * PI / 60.0;
    let (mut lo, mut hi) = (0.0_f64, pack.voc_v * kv / (2.0 * PI));
    for _ in 0..80 {
        let n = 0.5 * (lo + hi);
        let p = prop_power_w(cp, rho, n, diameter_m);
        let m = motor_point(kv_rpm_per_v, resistance_ohm, no_load_current_a, n, p);
        let pack_current = f64::from(motor_count) * m.current_a / ESC_EFFICIENCY + other_current_a;
        let available = pack.voc_v - pack_current * pack.resistance_ohm;
        let needed = m.voltage_v + FULL_THROTTLE_LOSS_FACTOR * resistance_ohm * m.current_a;
        if needed > available {
            hi = n;
        } else {
            lo = n;
        }
    }
    lo
}
