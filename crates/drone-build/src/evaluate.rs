//! `evaluate()`: one pure function from a build selection to a full report, and
//! `sweep()` to compare variants. Output order is deterministic.

use crate::catalog::{BuildSelection, Catalog, Chemistry, PartInfo, RadioRole};
use crate::physics::{
    self, Derating, ESC_EFFICIENCY, G0, INCH, MotorPoint, Pack, WIRING_RESISTANCE_OHM,
};
use crate::radio::{self, LinkEnvironment, RadioReport};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// Flight and link conditions for an evaluation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Conditions {
    /// Flight altitude above mean sea level, m (used for air density).
    pub altitude_m: f64,
    /// Outside air temperature, degrees C.
    pub temperature_c: f64,
    /// Battery cell temperature, degrees C. `None` means the pack is at outside air
    /// temperature (no pre-heating, no insulation, no self-heating credit).
    pub battery_temperature_c: Option<f64>,
    /// Steady wind, m/s, taken as a headwind outbound and a tailwind on return.
    pub wind_mps: f64,
    /// Cruise airspeed, m/s. `None` uses the still-air best-range speed.
    pub cruise_speed_mps: Option<f64>,
    /// Thrust-to-weight ratio used for "payload capacity remaining".
    pub target_thrust_to_weight: f64,
    /// Log-distance path-loss exponent for the radio range (2.0 is free space).
    pub path_loss_exponent: f64,
    /// Fade margin kept in every link budget, dB.
    pub fade_margin_db: f64,
    /// Vehicle height above ground for the radio-horizon note, m.
    pub vehicle_height_agl_m: f64,
    /// Ground antenna height above ground, m.
    pub ground_antenna_height_m: f64,
}

impl Default for Conditions {
    fn default() -> Self {
        Conditions {
            altitude_m: 0.0,
            temperature_c: 15.0,
            battery_temperature_c: None,
            wind_mps: 0.0,
            cruise_speed_mps: None,
            target_thrust_to_weight: 2.0,
            path_loss_exponent: 2.3,
            fade_margin_db: 10.0,
            vehicle_height_agl_m: 100.0,
            ground_antenna_height_m: 2.0,
        }
    }
}

/// Pessimistic, expected and optimistic value of one quantity.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Band {
    pub low: f64,
    pub expected: f64,
    pub high: f64,
}

/// Severity of an issue. `Error` means the build is not valid as selected.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Severity {
    Error,
    Warning,
    Info,
}

/// One warning, error or note.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Issue {
    pub severity: Severity,
    /// Stable machine-readable code, e.g. `voltage_incompatible`.
    pub code: String,
    pub message: String,
    /// Source of a regulatory or empirical statement, if any.
    pub source: Option<String>,
}

/// One line of the mass breakdown.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MassItem {
    pub class: String,
    pub id: String,
    pub name: String,
    pub count: u32,
    pub mass_g_each: f64,
    pub mass_g_total: f64,
}

/// Mass of the vehicle by part.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MassBreakdown {
    pub items: Vec<MassItem>,
    pub all_up_mass_g: f64,
    pub battery_mass_g: f64,
    pub payload_mass_g: f64,
}

/// Cost estimate in Canadian dollars.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CostReport {
    /// Sum of the estimates, including ground antennas.
    pub total_cad_est: f64,
    /// How many selected catalogue entries are estimates (`verified = false`).
    pub unverified_parts: u32,
    pub selected_parts: u32,
    pub note: String,
}

/// Battery figures at the evaluated temperature.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BatteryReport {
    pub nominal_voltage_v: f64,
    pub nominal_energy_wh: f64,
    /// Energy planned for use at this cell temperature (derated, reserve removed), Wh.
    pub usable_energy_wh: Band,
    pub cell_temperature_c: f64,
    pub derating: Derating,
    /// Pack plus wiring resistance in the expected case, ohms.
    pub pack_resistance_ohm: f64,
    /// Loaded voltage per cell in hover at nominal open-circuit voltage, expected case.
    pub hover_cell_voltage_v: f64,
    /// Heat generated inside the pack in hover (I^2 R), expected case, W.
    pub hover_self_heating_w: f64,
}

/// Flight performance.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Performance {
    pub air_density_kg_m3: f64,
    pub all_up_mass_kg: f64,
    /// Static thrust coefficients used and the figure of merit they imply.
    pub ct_static: f64,
    pub cp_static: f64,
    pub figure_of_merit: f64,
    pub disk_loading_n_m2: f64,
    /// Total full-throttle static thrust with battery sag, N.
    pub max_thrust_n: f64,
    pub thrust_to_weight: f64,
    /// Hover motor voltage over full-throttle motor voltage (0 to 1). A throttle
    /// estimate only: the stick-to-voltage mapping depends on the ESC.
    pub hover_throttle: f64,
    /// Hover thrust over maximum thrust (the inverse of thrust-to-weight).
    pub hover_thrust_fraction: f64,
    /// Battery power in hover including avionics, W.
    pub hover_power_w: f64,
    /// Battery current in hover, A.
    pub hover_current_a: f64,
    /// Ideal momentum-theory hover power, all rotors, W.
    pub hover_ideal_power_w: f64,
    /// Avionics, computer, radio and payload draw, W.
    pub avionics_power_w: f64,
    /// One motor at hover and at full throttle.
    pub hover_motor: MotorPoint,
    pub max_motor: MotorPoint,
    /// Battery current at full throttle, A.
    pub max_pack_current_a: f64,
    /// Shaft power over battery power for propulsion at hover.
    pub drive_efficiency: f64,
    pub hover_endurance_s: Band,
    pub best_endurance_speed_mps: f64,
    pub best_endurance_power_w: f64,
    pub best_range_speed_mps: f64,
    pub cruise_speed_mps: f64,
    pub cruise_power_w: f64,
    pub cruise_endurance_s: Band,
    /// One-way distance in still air at the best-range speed, m.
    pub range_still_air_m: Band,
    pub wind_mps: f64,
    /// One-way distance flown entirely into the wind, at the best speed for that, m.
    pub range_headwind_m: Band,
    /// Out-and-back radius with headwind out and tailwind back, m.
    pub radius_out_and_back_m: Band,
    /// Highest airspeed in the power curve at which thrust is still available, m/s.
    pub max_speed_mps: f64,
    pub target_thrust_to_weight: f64,
    /// Mass that can still be added before thrust-to-weight falls to the target, g.
    /// Negative if the build is already below the target.
    pub payload_capacity_remaining_g: f64,
    pub battery: BatteryReport,
}

/// One point of the power-versus-airspeed curve.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PowerPoint {
    pub speed_mps: f64,
    /// Battery power in steady level flight, W.
    pub power_w: f64,
}

/// A radio as the simulator needs it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VehicleRadio {
    pub id: String,
    pub role: RadioRole,
    pub mode: String,
    pub freq_hz: f64,
    /// Vehicle transmitter e.i.r.p., dBm.
    pub eirp_dbm: f64,
    /// Vehicle receiver sensitivity, dBm.
    pub sensitivity_dbm: f64,
    pub antenna_gain_dbi: f64,
    /// Ground transmitter e.i.r.p., dBm. `None` for a one-way downlink (video).
    pub ground_eirp_dbm: Option<f64>,
    /// Ground receiver sensitivity, dBm.
    pub ground_sensitivity_dbm: f64,
    pub ground_antenna_gain_dbi: f64,
}

/// What the simulator needs to fly this build.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VehicleDefinition {
    pub name: String,
    pub mass_kg: f64,
    pub rotor_count: u32,
    pub arm_length_m: f64,
    pub max_thrust_n: f64,
    pub hover_throttle: f64,
    pub hover_thrust_fraction: f64,
    pub hover_power_w: f64,
    /// Flat-plate drag area (Cd times area), m^2. An estimate.
    pub drag_area_m2: f64,
    /// Rough moments of inertia about roll, pitch and yaw axes, kg m^2.
    pub inertia_kg_m2: [f64; 3],
    pub max_speed_mps: f64,
    pub power_curve: Vec<PowerPoint>,
    /// Usable battery energy at the evaluated temperature, expected case, Wh.
    pub battery_energy_wh: f64,
    pub battery_nominal_energy_wh: f64,
    pub battery_nominal_voltage_v: f64,
    pub radios: Vec<VehicleRadio>,
}

/// Full result of [`evaluate`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BuildReport {
    pub name: String,
    /// True when there is no issue of severity `error`.
    pub valid: bool,
    pub conditions: Conditions,
    pub issues: Vec<Issue>,
    pub mass: Option<MassBreakdown>,
    pub performance: Option<Performance>,
    pub radios: Vec<RadioReport>,
    pub cost: CostReport,
    pub vehicle: Option<VehicleDefinition>,
}

fn issue(sev: Severity, code: &str, message: String) -> Issue {
    Issue {
        severity: sev,
        code: code.to_string(),
        message,
        source: None,
    }
}

struct Tally {
    cost: f64,
    selected: u32,
    unverified: u32,
}

impl Tally {
    fn add(&mut self, info: &PartInfo, count: u32) {
        self.cost += info.price_cad_est * f64::from(count);
        self.selected += 1;
        if !info.verified {
            self.unverified += 1;
        }
    }
}

struct Hover {
    motor: MotorPoint,
    pack_power_w: f64,
    pack_current_a: f64,
    pack_voltage_v: f64,
}

struct Rotor {
    count: u32,
    diameter_m: f64,
    ct: f64,
    cp: f64,
    kv: f64,
    r: f64,
    i0: f64,
}

fn hover_point(thrust_n: f64, rho: f64, rotor: &Rotor, pack: &Pack, aux_w: f64) -> Option<Hover> {
    let per = thrust_n / f64::from(rotor.count);
    let n = physics::prop_speed_for_thrust(rotor.ct, rho, per, rotor.diameter_m);
    let shaft = physics::prop_power_w(rotor.cp, rho, n, rotor.diameter_m);
    let m = physics::motor_point(rotor.kv, rotor.r, rotor.i0, n, shaft);
    let power = f64::from(rotor.count) * m.voltage_v * m.current_a / ESC_EFFICIENCY + aux_w;
    let (i, v) = pack.draw(power)?;
    if m.voltage_v + physics::FULL_THROTTLE_LOSS_FACTOR * rotor.r * m.current_a > v {
        return None;
    }
    Some(Hover {
        motor: m,
        pack_power_w: power,
        pack_current_a: i,
        pack_voltage_v: v,
    })
}

fn endurance_at(pack: &Pack, power_w: f64) -> f64 {
    match pack.draw(power_w) {
        Some((i, _)) => pack.endurance_s(i),
        None => 0.0,
    }
}

fn band(f: impl Fn(usize) -> f64) -> Band {
    Band {
        low: f(0),
        expected: f(1),
        high: f(2),
    }
}

/// Evaluate a build. Never panics and never fails: problems are reported as issues, and
/// `performance`, `mass` and `vehicle` are `None` when a core part id is unknown.
pub fn evaluate(build: &BuildSelection, catalog: &Catalog, conditions: &Conditions) -> BuildReport {
    let mut issues: Vec<Issue> = Vec::new();
    let mut tally = Tally {
        cost: 0.0,
        selected: 0,
        unverified: 0,
    };
    let missing = |issues: &mut Vec<Issue>, class: &str, id: &str| {
        issues.push(issue(
            Severity::Error,
            "unknown_part",
            format!("No {class} with id `{id}` in the catalogue."),
        ));
    };

    let frame = catalog.frame(&build.frame);
    let motor = catalog.motor(&build.motor);
    let prop = catalog.propeller(&build.propeller);
    let esc = catalog.esc(&build.esc);
    let battery = catalog.battery(&build.battery);
    let fc = catalog.flight_controller(&build.flight_controller);
    for (found, class, id) in [
        (frame.is_some(), "frame", &build.frame),
        (motor.is_some(), "motor", &build.motor),
        (prop.is_some(), "propeller", &build.propeller),
        (esc.is_some(), "ESC", &build.esc),
        (battery.is_some(), "battery", &build.battery),
        (fc.is_some(), "flight controller", &build.flight_controller),
    ] {
        if !found {
            missing(&mut issues, class, id);
        }
    }
    if build.battery_count == 0 {
        issues.push(issue(
            Severity::Error,
            "no_battery",
            "battery_count must be at least 1.".to_string(),
        ));
    }
    for (name, v) in [
        ("altitude_m", conditions.altitude_m),
        ("temperature_c", conditions.temperature_c),
        ("wind_mps", conditions.wind_mps),
        (
            "target_thrust_to_weight",
            conditions.target_thrust_to_weight,
        ),
        ("path_loss_exponent", conditions.path_loss_exponent),
        ("fade_margin_db", conditions.fade_margin_db),
        ("extra_mass_g", build.extra_mass_g),
    ] {
        if !v.is_finite() {
            issues.push(issue(
                Severity::Error,
                "bad_input",
                format!("`{name}` is not a finite number."),
            ));
        }
    }
    if conditions.target_thrust_to_weight <= 0.0 || build.extra_mass_g < 0.0 {
        issues.push(issue(
            Severity::Error,
            "bad_input",
            "target_thrust_to_weight must be positive and extra_mass_g must not be negative."
                .to_string(),
        ));
    }

    // ---- Mass, auxiliary power, drag area, cost -------------------------------------
    let mut items: Vec<MassItem> = Vec::new();
    let mut push = |class: &str, info: &PartInfo, count: u32, each: f64| {
        items.push(MassItem {
            class: class.to_string(),
            id: info.id.clone(),
            name: info.name.clone(),
            count,
            mass_g_each: each,
            mass_g_total: each * f64::from(count),
        });
    };
    let mut aux_w = 0.0;
    let mut drag_area = 0.0;
    let mut payload_mass = 0.0;
    let n_rotors = frame.map_or(0, |f| f.motor_count);
    if let Some(f) = frame {
        push("frame", &f.info, 1, f.mass_g);
        tally.add(&f.info, 1);
        drag_area += f.drag_area_m2;
    }
    if let Some(m) = motor {
        push("motor", &m.info, n_rotors, m.mass_g);
        tally.add(&m.info, n_rotors);
    }
    if let Some(p) = prop {
        push("propeller", &p.info, n_rotors, p.mass_g);
        tally.add(&p.info, n_rotors);
    }
    if let Some(e) = esc {
        let n = n_rotors.div_ceil(e.motors_served.max(1));
        push("esc", &e.info, n, e.mass_g);
        tally.add(&e.info, n);
    }
    if let Some(b) = battery {
        push("battery", &b.info, build.battery_count, b.mass_g);
        tally.add(&b.info, build.battery_count);
    }
    if let Some(c) = fc {
        push("flight_controller", &c.info, 1, c.mass_g);
        tally.add(&c.info, 1);
        aux_w += c.power_w;
        if let Some(t) = c.min_temp_c.filter(|t| conditions.temperature_c < *t) {
            issues.push(issue(
                Severity::Warning,
                "cold_electronics",
                format!(
                    "{}: outside air at {:.0} C is below its listed minimum of {t:.0} C.",
                    c.info.id, conditions.temperature_c
                ),
            ));
        }
    }
    if let Some(id) = &build.companion {
        match catalog.companion(id) {
            Some(c) => {
                push("companion", &c.info, 1, c.mass_g);
                tally.add(&c.info, 1);
                aux_w += c.power_w;
                if let Some(t) = c.min_temp_c.filter(|t| conditions.temperature_c < *t) {
                    issues.push(issue(
                        Severity::Warning,
                        "cold_electronics",
                        format!(
                            "{}: outside air at {:.0} C is below its listed minimum of {t:.0} C.",
                            c.info.id, conditions.temperature_c
                        ),
                    ));
                }
            }
            None => missing(&mut issues, "companion computer", id),
        }
    }

    // ---- Radios ----------------------------------------------------------------------
    let env = LinkEnvironment {
        fade_margin_db: conditions.fade_margin_db,
        path_loss_exponent: conditions.path_loss_exponent,
        vehicle_height_agl_m: conditions.vehicle_height_agl_m,
        ground_antenna_height_m: conditions.ground_antenna_height_m,
    };
    let mut radio_reports: Vec<RadioReport> = Vec::new();
    let mut vehicle_radios: Vec<VehicleRadio> = Vec::new();
    for sel in &build.radios {
        let radio = catalog.radio(&sel.radio);
        let va = catalog.antenna(&sel.vehicle_antenna);
        let ga = catalog.antenna(&sel.ground_antenna);
        if radio.is_none() {
            missing(&mut issues, "radio", &sel.radio);
        }
        if va.is_none() {
            missing(&mut issues, "antenna", &sel.vehicle_antenna);
        }
        if ga.is_none() {
            missing(&mut issues, "antenna", &sel.ground_antenna);
        }
        let (Some(radio), Some(va), Some(ga)) = (radio, va, ga) else {
            continue;
        };
        push("radio", &radio.info, 1, radio.mass_g);
        push("antenna", &va.info, 1, va.mass_g);
        tally.add(&radio.info, 1);
        tally.add(&va.info, 1);
        tally.add(&ga.info, 1);
        aux_w += radio.power_w;
        let mode = match &sel.mode {
            Some(name) => radio.modes.iter().find(|m| &m.name == name),
            None => radio.modes.first(),
        };
        let Some(mode) = mode else {
            issues.push(issue(
                Severity::Error,
                "unknown_radio_mode",
                format!(
                    "Radio `{}` has no mode `{}`.",
                    radio.info.id,
                    sel.mode.clone().unwrap_or_default()
                ),
            ));
            continue;
        };
        for a in [va, ga] {
            if radio.freq_hz < a.freq_min_hz || radio.freq_hz > a.freq_max_hz {
                issues.push(issue(
                    Severity::Warning,
                    "antenna_band_mismatch",
                    format!(
                        "Antenna `{}` does not cover {:.0} MHz used by `{}`; the stated gain does not apply.",
                        a.info.id,
                        radio.freq_hz / 1e6,
                        radio.info.id
                    ),
                ));
            }
        }
        let rep = radio::radio_report(radio, mode, va, ga, &env);
        issues.extend(radio::regulatory_notes(radio, &rep));
        vehicle_radios.push(VehicleRadio {
            id: radio.info.id.clone(),
            role: radio.role,
            mode: mode.name.clone(),
            freq_hz: radio.freq_hz,
            eirp_dbm: rep.downlink.eirp_dbm,
            sensitivity_dbm: mode.sensitivity_dbm,
            antenna_gain_dbi: va.gain_dbi,
            ground_eirp_dbm: rep.uplink.as_ref().map(|u| u.eirp_dbm),
            ground_sensitivity_dbm: rep.downlink.rx_sensitivity_dbm,
            ground_antenna_gain_dbi: ga.gain_dbi,
        });
        radio_reports.push(rep);
    }

    for id in &build.payloads {
        match catalog.payload(id) {
            Some(p) => {
                push("payload", &p.info, 1, p.mass_g);
                tally.add(&p.info, 1);
                aux_w += p.power_w;
                drag_area += p.drag_area_m2;
                payload_mass += p.mass_g;
            }
            None => missing(&mut issues, "payload", id),
        }
    }
    if build.extra_mass_g > 0.0 {
        items.push(MassItem {
            class: "extra".to_string(),
            id: "extra_mass".to_string(),
            name: "Wiring, connectors, fasteners, mounts".to_string(),
            count: 1,
            mass_g_each: build.extra_mass_g,
            mass_g_total: build.extra_mass_g,
        });
    }

    let cost = CostReport {
        total_cad_est: tally.cost,
        unverified_parts: tally.unverified,
        selected_parts: tally.selected,
        note: catalog.price_note.clone(),
    };
    let finish = |mut issues: Vec<Issue>,
                  mass: Option<MassBreakdown>,
                  performance: Option<Performance>,
                  vehicle: Option<VehicleDefinition>,
                  radios: Vec<RadioReport>,
                  cost: CostReport| {
        issues.sort_by_key(|i| i.severity);
        BuildReport {
            name: build.name.clone(),
            valid: issues.iter().all(|i| i.severity != Severity::Error),
            conditions: conditions.clone(),
            issues,
            mass,
            performance,
            radios,
            cost,
            vehicle,
        }
    };

    let bad_input = issues
        .iter()
        .any(|i| i.code == "bad_input" || i.code == "no_battery");
    let (Some(frame), Some(motor), Some(prop), Some(esc), Some(battery), Some(_fc), false) =
        (frame, motor, prop, esc, battery, fc, bad_input)
    else {
        return finish(issues, None, None, None, radio_reports, cost);
    };

    let all_up_g: f64 = items.iter().map(|i| i.mass_g_total).sum();
    let battery_mass = battery.mass_g * f64::from(build.battery_count);
    let mass = MassBreakdown {
        items,
        all_up_mass_g: all_up_g,
        battery_mass_g: battery_mass,
        payload_mass_g: payload_mass,
    };
    let mass_kg = all_up_g / 1000.0;
    let weight_n = mass_kg * G0;

    // ---- Compatibility ---------------------------------------------------------------
    for (what, id, lo, hi) in [
        ("Motor", &motor.info.id, motor.min_cells, motor.max_cells),
        ("ESC", &esc.info.id, esc.min_cells, esc.max_cells),
    ] {
        if battery.cells < lo || battery.cells > hi {
            issues.push(issue(
                Severity::Error,
                "voltage_incompatible",
                format!(
                    "{what} `{id}` is rated for {lo}S to {hi}S, but battery `{}` is {}S.",
                    battery.info.id, battery.cells
                ),
            ));
        }
    }
    let spacing_in = frame.wheelbase_mm * (PI / f64::from(frame.motor_count)).sin() / 25.4;
    let limit_in = frame
        .max_prop_in
        .map_or(spacing_in - 0.2, |m| m.min(spacing_in - 0.2));
    if prop.diameter_in > limit_in {
        issues.push(issue(
            Severity::Error,
            "prop_too_big",
            format!(
                "Propeller `{}` is {:.1} in; frame `{}` takes at most {:.1} in (adjacent motors are {:.1} in apart).",
                prop.info.id, prop.diameter_in, frame.info.id, limit_in, spacing_in
            ),
        ));
    }

    // ---- Propulsion ------------------------------------------------------------------
    let rho = physics::air_density(conditions.altitude_m, conditions.temperature_c);
    let diameter_m = prop.diameter_in * INCH;
    let (ct_rep, cp_rep) = physics::representative_coefficients(prop.pitch_in / prop.diameter_in);
    let rotor = Rotor {
        count: frame.motor_count,
        diameter_m,
        ct: prop.ct_static.unwrap_or(ct_rep),
        cp: prop.cp_static.unwrap_or(cp_rep),
        kv: motor.kv_rpm_per_v,
        r: motor.resistance_ohm,
        i0: motor.no_load_current_a,
    };
    let fm = physics::figure_of_merit(rotor.ct, rotor.cp);
    let disk_area = f64::from(rotor.count) * PI * diameter_m * diameter_m / 4.0;

    let cell_temp = conditions
        .battery_temperature_c
        .unwrap_or(conditions.temperature_c);
    let der = physics::cold_derating(cell_temp);
    let packs = f64::from(build.battery_count);
    let rated_ah = battery.capacity_mah / 1000.0 * packs;
    let voc = f64::from(battery.cells) * battery.chemistry.nominal_cell_v();
    let r25 = f64::from(battery.cells) * battery.cell_resistance_mohm / 1000.0 / packs;
    let pack_case = |cap: f64, rmult: f64| Pack {
        voc_v: voc,
        resistance_ohm: r25 * rmult + WIRING_RESISTANCE_OHM,
        rated_ah,
        usable_ah: rated_ah * cap * battery.usable_fraction,
    };
    // Index 0 = pessimistic, 1 = expected, 2 = optimistic.
    let cases = [
        pack_case(der.capacity_low, der.resistance_low_case),
        pack_case(der.capacity_expected, der.resistance_expected),
        pack_case(der.capacity_high, der.resistance_high_case),
    ];
    let pack = &cases[1];

    let n_max = physics::full_throttle_speed_rps(
        rotor.kv,
        rotor.r,
        rotor.i0,
        rotor.cp,
        rho,
        diameter_m,
        rotor.count,
        pack,
        aux_w / voc,
    );
    let max_motor = physics::motor_point(
        rotor.kv,
        rotor.r,
        rotor.i0,
        n_max,
        physics::prop_power_w(rotor.cp, rho, n_max, diameter_m),
    );
    let max_thrust =
        f64::from(rotor.count) * physics::prop_thrust_n(rotor.ct, rho, n_max, diameter_m);
    let max_pack_current =
        f64::from(rotor.count) * max_motor.current_a / ESC_EFFICIENCY + aux_w / voc;
    let twr = max_thrust / weight_n;
    let pack_limit_a = battery.max_discharge_c * rated_ah;

    if twr < 1.0 {
        issues.push(issue(
            Severity::Error,
            "cannot_lift",
            format!("Thrust-to-weight is {twr:.2}: the vehicle cannot lift off."),
        ));
    } else if twr < 1.5 {
        issues.push(issue(
            Severity::Warning,
            "low_thrust_to_weight",
            format!(
                "Thrust-to-weight is {twr:.2}, below 1.5: too little margin for control, gusts and a sagging battery."
            ),
        ));
    }
    if max_motor.current_a > motor.max_current_a {
        issues.push(issue(
            Severity::Warning,
            "motor_overcurrent_max",
            format!(
                "At full throttle each motor draws about {:.0} A; `{}` is rated for {:.0} A continuous.",
                max_motor.current_a, motor.info.id, motor.max_current_a
            ),
        ));
    }
    if max_motor.current_a > esc.max_current_a {
        issues.push(issue(
            Severity::Warning,
            "esc_overcurrent_max",
            format!(
                "At full throttle each motor draws about {:.0} A; ESC `{}` is rated for {:.0} A.",
                max_motor.current_a, esc.info.id, esc.max_current_a
            ),
        ));
    }
    if max_pack_current > pack_limit_a {
        issues.push(issue(
            Severity::Warning,
            "battery_c_rate_max",
            format!(
                "Full throttle draws about {:.0} A from the battery; its continuous limit is {:.0} A ({:.0}C).",
                max_pack_current, pack_limit_a, battery.max_discharge_c
            ),
        ));
    }

    if mass_kg > 25.0 {
        issues.push(Issue {
            severity: Severity::Warning,
            code: "over_25kg".to_string(),
            message: format!(
                "All-up mass {mass_kg:.1} kg is above 25 kg: this is outside the small RPAS class in Canada and falls under different rules. {}",
                radio::REG_LABEL
            ),
            source: Some(
                "Canadian Aviation Regulations, Part IX (25 kg small RPAS boundary); entered from memory, not checked today.".to_string(),
            ),
        });
    }

    if let Some(mtow) = frame.max_takeoff_g.filter(|m| all_up_g > *m) {
        issues.push(issue(
            Severity::Warning,
            "over_frame_mtow",
            format!(
                "All-up mass {all_up_g:.0} g is above the frame maker's maximum take-off mass of {mtow:.0} g."
            ),
        ));
    }
    let hover = hover_point(weight_n, rho, &rotor, pack, aux_w);
    let Some(hover) = hover else {
        issues.push(issue(
            Severity::Error,
            "cannot_hover",
            "The motors cannot reach hover thrust on this battery at this temperature (voltage or power limit).".to_string(),
        ));
        return finish(issues, Some(mass), None, None, radio_reports, cost);
    };
    if hover.motor.current_a > motor.max_current_a {
        issues.push(issue(
            Severity::Error,
            "motor_overcurrent_hover",
            format!(
                "Hover needs {:.0} A per motor; `{}` is rated for {:.0} A.",
                hover.motor.current_a, motor.info.id, motor.max_current_a
            ),
        ));
    }
    if hover.motor.current_a > esc.max_current_a {
        issues.push(issue(
            Severity::Error,
            "esc_overcurrent_hover",
            format!(
                "Hover needs {:.0} A per motor; ESC `{}` is rated for {:.0} A.",
                hover.motor.current_a, esc.info.id, esc.max_current_a
            ),
        ));
    }
    if hover.pack_current_a > pack_limit_a {
        issues.push(issue(
            Severity::Error,
            "battery_c_rate_hover",
            format!(
                "Hover draws {:.0} A; the battery's continuous limit is {:.0} A.",
                hover.pack_current_a, pack_limit_a
            ),
        ));
    }
    let hover_throttle = (hover.motor.voltage_v / max_motor.voltage_v.max(1e-9)).min(1.0);
    if hover_throttle > 0.75 && twr >= 1.5 {
        issues.push(issue(
            Severity::Warning,
            "high_hover_throttle",
            format!(
                "Hover needs about {:.0} % throttle; aim for under 65 %.",
                hover_throttle * 100.0
            ),
        ));
    }
    // ---- Forward flight --------------------------------------------------------------
    let drive_eff =
        f64::from(rotor.count) * hover.motor.shaft_power_w / (hover.pack_power_w - aux_w).max(1e-9);
    let mut curve: Vec<PowerPoint> = Vec::new();
    for k in 0..=80u32 {
        let v = f64::from(k) * 0.5;
        let fp = physics::forward_flight(weight_n, rho, disk_area, drag_area, fm, v);
        if fp.thrust_n > max_thrust {
            break;
        }
        curve.push(PowerPoint {
            speed_mps: v,
            power_w: fp.shaft_power_w / drive_eff + aux_w,
        });
    }
    if curve.is_empty() {
        curve.push(PowerPoint {
            speed_mps: 0.0,
            power_w: hover.pack_power_w,
        });
    }
    let power_at = |v: f64| -> f64 {
        physics::forward_flight(weight_n, rho, disk_area, drag_area, fm, v).shaft_power_w
            / drive_eff
            + aux_w
    };
    let best = |score: &dyn Fn(&PowerPoint) -> f64| -> PowerPoint {
        let mut b = curve[0];
        for p in &curve {
            if score(p) > score(&b) {
                b = *p;
            }
        }
        b
    };
    let wind = conditions.wind_mps.abs();
    let be = best(&|p| -p.power_w);
    let br = best(&|p| p.speed_mps / p.power_w);
    let bh = best(&|p| (p.speed_mps - wind) / p.power_w);
    let bo = best(&|p| {
        if p.speed_mps > wind {
            (p.speed_mps * p.speed_mps - wind * wind) / (2.0 * p.speed_mps) / p.power_w
        } else {
            0.0
        }
    });
    let max_speed = curve.last().map_or(0.0, |p| p.speed_mps);
    let cruise_v = conditions
        .cruise_speed_mps
        .filter(|v| v.is_finite() && *v >= 0.0)
        .unwrap_or(br.speed_mps);
    if cruise_v > max_speed {
        issues.push(issue(
            Severity::Warning,
            "cruise_speed_too_high",
            format!(
                "Cruise speed {cruise_v:.1} m/s is above the estimated maximum of {max_speed:.1} m/s; cruise figures are extrapolated."
            ),
        ));
    }
    let cruise_p = power_at(cruise_v);
    if wind > 0.0 && wind >= max_speed {
        issues.push(issue(
            Severity::Warning,
            "wind_exceeds_speed",
            format!(
                "Wind {wind:.1} m/s is at or above the estimated maximum airspeed {max_speed:.1} m/s: no progress upwind."
            ),
        ));
    }

    let hover_end = band(|i| {
        hover_point(weight_n, rho, &rotor, &cases[i], aux_w)
            .map_or(0.0, |h| cases[i].endurance_s(h.pack_current_a))
    });
    let cruise_end = band(|i| endurance_at(&cases[i], cruise_p));
    let range_still = band(|i| br.speed_mps * endurance_at(&cases[i], br.power_w));
    let range_head = band(|i| (bh.speed_mps - wind).max(0.0) * endurance_at(&cases[i], bh.power_w));
    let radius = band(|i| {
        if bo.speed_mps > wind {
            (bo.speed_mps * bo.speed_mps - wind * wind) / (2.0 * bo.speed_mps)
                * endurance_at(&cases[i], bo.power_w)
        } else {
            0.0
        }
    });

    // ---- Cold notes ------------------------------------------------------------------
    let derating_src = "Our own approximate curve (see MODELS.md, battery section): not fitted to pouch LiPo data, because no open data set was found. The research note it was anchored to gives 20 to 30 % capacity loss at -10 C unheated.";
    if cell_temp < 10.0 {
        issues.push(Issue {
            severity: Severity::Warning,
            code: "cold_battery".to_string(),
            message: format!(
                "Battery cells at {cell_temp:.0} C: capacity taken as {:.0} % of rated (range {:.0} to {:.0} %) and internal resistance as {:.1} times the room-temperature value. This is an approximation with wide error bars: hover endurance {:.1} min (range {:.1} to {:.1}).",
                der.capacity_expected * 100.0,
                der.capacity_low * 100.0,
                der.capacity_high * 100.0,
                der.resistance_expected,
                hover_end.expected / 60.0,
                hover_end.low / 60.0,
                hover_end.high / 60.0
            ),
            source: Some(derating_src.to_string()),
        });
        if conditions.battery_temperature_c.is_none() {
            issues.push(issue(
                Severity::Info,
                "battery_self_heating",
                format!(
                    "The pack is assumed to stay at outside air temperature. In hover it generates about {:.0} W of heat itself; an insulated pack that starts warm stays warmer than this. Set battery_temperature_c to model a pre-heated or insulated pack.",
                    hover.pack_current_a * hover.pack_current_a * pack.resistance_ohm
                ),
            ));
        }
    }
    if cell_temp < -20.0 {
        issues.push(issue(
            Severity::Warning,
            "cold_below_rating",
            format!(
                "Battery cells at {cell_temp:.0} C are below the -20 C discharge limit typical of lithium packs (check the pack's datasheet). Below -30 C the model holds its -30 C values and is not valid."
            ),
        ));
    }
    if hover_end.low <= 0.0 {
        issues.push(issue(
            Severity::Warning,
            "cold_sag_risk",
            "In the pessimistic cold case the battery voltage sags too far to hover at all."
                .to_string(),
        ));
    }
    let cell_v = hover.pack_voltage_v / f64::from(battery.cells);
    let cutoff = match battery.chemistry {
        Chemistry::Lipo => 3.3,
        Chemistry::LiIon => 3.0,
    };
    if cell_v < cutoff {
        issues.push(issue(
            Severity::Warning,
            "voltage_sag",
            format!(
                "In hover the loaded voltage is {cell_v:.2} V per cell at mid charge, below {cutoff:.1} V: a low-voltage failsafe will trigger well before the planned capacity is used."
            ),
        ));
    }
    if conditions.temperature_c <= 2.0 {
        issues.push(Issue {
            severity: Severity::Info,
            code: "icing".to_string(),
            message: "Near or below freezing, visible moisture can ice the propellers within minutes and halve thrust. Icing is not modelled; freezing precipitation is a no-fly condition.".to_string(),
            source: Some("Project research file drone-plan/03-airframe-hardware.md (NRC propeller icing tests, -2 to -12 C).".to_string()),
        });
    }
    if tally.unverified > 0 {
        issues.push(issue(
            Severity::Info,
            "estimated_parts",
            format!(
                "{} of {} selected catalogue entries are estimates, not verified against a datasheet.",
                tally.unverified, tally.selected
            ),
        ));
    }

    let nominal_wh = voc * rated_ah;
    let performance = Performance {
        air_density_kg_m3: rho,
        all_up_mass_kg: mass_kg,
        ct_static: rotor.ct,
        cp_static: rotor.cp,
        figure_of_merit: fm,
        disk_loading_n_m2: weight_n / disk_area,
        max_thrust_n: max_thrust,
        thrust_to_weight: twr,
        hover_throttle,
        hover_thrust_fraction: weight_n / max_thrust,
        hover_power_w: hover.pack_power_w,
        hover_current_a: hover.pack_current_a,
        hover_ideal_power_w: physics::ideal_hover_power_w(weight_n, rho, disk_area),
        avionics_power_w: aux_w,
        hover_motor: hover.motor,
        max_motor,
        max_pack_current_a: max_pack_current,
        drive_efficiency: drive_eff,
        hover_endurance_s: hover_end,
        best_endurance_speed_mps: be.speed_mps,
        best_endurance_power_w: be.power_w,
        best_range_speed_mps: br.speed_mps,
        cruise_speed_mps: cruise_v,
        cruise_power_w: cruise_p,
        cruise_endurance_s: cruise_end,
        range_still_air_m: range_still,
        wind_mps: wind,
        range_headwind_m: range_head,
        radius_out_and_back_m: radius,
        max_speed_mps: max_speed,
        target_thrust_to_weight: conditions.target_thrust_to_weight,
        payload_capacity_remaining_g: (max_thrust / (G0 * conditions.target_thrust_to_weight)
            - mass_kg)
            * 1000.0,
        battery: BatteryReport {
            nominal_voltage_v: voc,
            nominal_energy_wh: nominal_wh,
            usable_energy_wh: band(|i| cases[i].usable_ah * voc),
            cell_temperature_c: cell_temp,
            derating: der,
            pack_resistance_ohm: pack.resistance_ohm,
            hover_cell_voltage_v: cell_v,
            hover_self_heating_w: hover.pack_current_a * hover.pack_current_a * pack.resistance_ohm,
        },
    };

    // ---- Vehicle definition ----------------------------------------------------------
    let arm = frame.wheelbase_mm / 2000.0;
    let n = f64::from(rotor.count);
    let esc_on_arm = if esc.motors_served == 1 {
        esc.mass_g
    } else {
        0.0
    };
    let arm_mass = (motor.mass_g + prop.mass_g + esc_on_arm) / 1000.0;
    let centre = (mass_kg - n * arm_mass).max(0.0);
    let rg = 0.3 * arm; // radius of gyration of everything that is not on the arm tips
    let izz = n * arm_mass * arm * arm + centre * rg * rg;
    let vehicle = VehicleDefinition {
        name: build.name.clone(),
        mass_kg,
        rotor_count: rotor.count,
        arm_length_m: arm,
        max_thrust_n: max_thrust,
        hover_throttle,
        hover_thrust_fraction: weight_n / max_thrust,
        hover_power_w: hover.pack_power_w,
        drag_area_m2: drag_area,
        inertia_kg_m2: [izz / 2.0, izz / 2.0, izz],
        max_speed_mps: max_speed,
        power_curve: curve.iter().step_by(2).copied().collect(),
        battery_energy_wh: pack.usable_ah * voc,
        battery_nominal_energy_wh: nominal_wh,
        battery_nominal_voltage_v: voc,
        radios: vehicle_radios,
    };

    finish(
        issues,
        Some(mass),
        Some(performance),
        Some(vehicle),
        radio_reports,
        cost,
    )
}

/// What to vary in a [`sweep`]. An empty id list means every entry of that class.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SweepAxis {
    Battery(Vec<String>),
    Propeller(Vec<String>),
    Motor(Vec<String>),
    BatteryCount(Vec<u32>),
    /// Values of `extra_mass_g` (for example payload mass), grams.
    ExtraMassG(Vec<f64>),
    /// Outside air temperatures, degrees C.
    TemperatureC(Vec<f64>),
    /// Wind speeds, m/s.
    WindMps(Vec<f64>),
}

/// One variant of a sweep, with the headline numbers for charts. Numbers are zero when
/// the variant could not be evaluated (`valid` is false and `errors` is not zero).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SweepPoint {
    pub label: String,
    /// Numeric value of the swept quantity, when it has one.
    pub value: Option<f64>,
    pub valid: bool,
    pub errors: u32,
    pub warnings: u32,
    pub all_up_mass_g: f64,
    pub thrust_to_weight: f64,
    pub hover_power_w: f64,
    pub hover_endurance_s: Band,
    pub range_still_air_m: Band,
    pub radius_out_and_back_m: Band,
    pub total_cost_cad_est: f64,
}

fn summarize(label: String, value: Option<f64>, r: &BuildReport) -> SweepPoint {
    let count = |s: Severity| r.issues.iter().filter(|i| i.severity == s).count() as u32;
    let p = r.performance.as_ref();
    SweepPoint {
        label,
        value,
        valid: r.valid,
        errors: count(Severity::Error),
        warnings: count(Severity::Warning),
        all_up_mass_g: r.mass.as_ref().map_or(0.0, |m| m.all_up_mass_g),
        thrust_to_weight: p.map_or(0.0, |p| p.thrust_to_weight),
        hover_power_w: p.map_or(0.0, |p| p.hover_power_w),
        hover_endurance_s: p.map_or(Band::default(), |p| p.hover_endurance_s),
        range_still_air_m: p.map_or(Band::default(), |p| p.range_still_air_m),
        radius_out_and_back_m: p.map_or(Band::default(), |p| p.radius_out_and_back_m),
        total_cost_cad_est: r.cost.total_cad_est,
    }
}

/// Evaluate variants of a base build along one axis, in the order given (or catalogue
/// id order when the id list is empty).
pub fn sweep(
    base: &BuildSelection,
    catalog: &Catalog,
    conditions: &Conditions,
    axis: &SweepAxis,
) -> Vec<SweepPoint> {
    let ids = |given: &Vec<String>, all: Vec<String>| -> Vec<String> {
        if given.is_empty() { all } else { given.clone() }
    };
    let mut out = Vec::new();
    let mut run = |label: String, value: Option<f64>, b: &BuildSelection, c: &Conditions| {
        out.push(summarize(label, value, &evaluate(b, catalog, c)));
    };
    match axis {
        SweepAxis::Battery(v) => {
            let all = catalog
                .batteries
                .iter()
                .map(|p| p.info.id.clone())
                .collect();
            for id in ids(v, all) {
                let mut b = base.clone();
                b.battery = id.clone();
                run(id, None, &b, conditions);
            }
        }
        SweepAxis::Propeller(v) => {
            let all = catalog
                .propellers
                .iter()
                .map(|p| p.info.id.clone())
                .collect();
            for id in ids(v, all) {
                let mut b = base.clone();
                b.propeller = id.clone();
                run(id, None, &b, conditions);
            }
        }
        SweepAxis::Motor(v) => {
            let all = catalog.motors.iter().map(|p| p.info.id.clone()).collect();
            for id in ids(v, all) {
                let mut b = base.clone();
                b.motor = id.clone();
                run(id, None, &b, conditions);
            }
        }
        SweepAxis::BatteryCount(v) => {
            for &n in v {
                let mut b = base.clone();
                b.battery_count = n;
                run(format!("{n} pack(s)"), Some(f64::from(n)), &b, conditions);
            }
        }
        SweepAxis::ExtraMassG(v) => {
            for &g in v {
                let mut b = base.clone();
                b.extra_mass_g = g;
                run(format!("{g:.0} g"), Some(g), &b, conditions);
            }
        }
        SweepAxis::TemperatureC(v) => {
            for &t in v {
                let mut c = conditions.clone();
                c.temperature_c = t;
                run(format!("{t:.0} C"), Some(t), base, &c);
            }
        }
        SweepAxis::WindMps(v) => {
            for &w in v {
                let mut c = conditions.clone();
                c.wind_mps = w;
                run(format!("{w:.1} m/s"), Some(w), base, &c);
            }
        }
    }
    out
}
