//! Validation of the point-mass multirotor against closed-form results.

use vehicle::{
    BatteryConfig, GeoPoint, Mission, PointMass, PointMassConfig, Position, Propulsion,
    STANDARD_GRAVITY, VehicleBackend, Waypoint, WindConfig, momentum_hover_power_w,
};

const ORIGIN: GeoPoint = GeoPoint {
    lat_deg: 43.851,
    lon_deg: -79.031,
    alt_msl_m: 170.0,
};
const DT: f64 = 0.01;

fn hover_cfg(height: f64) -> PointMassConfig {
    let mission = Mission {
        origin: ORIGIN,
        waypoints: vec![],
    };
    let mut cfg = PointMassConfig::new("p1", mission);
    cfg.start = Some(Position::Local {
        east_m: 0.0,
        north_m: 0.0,
        up_m: height,
    });
    cfg
}

fn norm(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

#[test]
fn hover_thrust_equals_weight() {
    let cfg = hover_cfg(50.0);
    let weight = cfg.mass_kg * cfg.gravity_mps2;
    let mut p = PointMass::new(cfg).unwrap();
    p.advance(30.0).unwrap();
    let t = p.thrust_enu_n();
    assert!(
        (t[2] - weight).abs() < 1e-6 * weight,
        "Tz {} vs weight {weight}",
        t[2]
    );
    assert!(t[0].abs() < 1e-9 && t[1].abs() < 1e-9);
    assert!(norm(p.velocity_enu_mps()) < 1e-6);
    // It sagged while the thrust spooled up, then came back to the start height.
    assert!(
        (p.position_enu_m()[2] - 50.0).abs() < 1e-3,
        "{:?}",
        p.position_enu_m()
    );
    let s = p.state();
    assert!(
        (s.throttle_pct.unwrap() - 50.0).abs() < 1e-3,
        "2:1 thrust-to-weight hovers at 50 %"
    );
    let a = s.attitude.unwrap();
    assert!(a.roll_deg.abs() < 1e-6 && a.pitch_deg.abs() < 1e-6);
}

#[test]
fn hover_in_wind_tilts_by_the_drag_force() {
    // Steady 8 m/s wind: holding position needs horizontal thrust k*w^2 against it,
    // so tan(tilt) = k w^2 / (m g).
    let mut cfg = hover_cfg(50.0);
    cfg.wind = WindConfig {
        east_mps: 8.0,
        ..Default::default()
    };
    let k = cfg.drag_k();
    let weight = cfg.mass_kg * cfg.gravity_mps2;
    let mut p = PointMass::new(cfg).unwrap();
    p.advance(120.0).unwrap();
    let t = p.thrust_enu_n();
    let expect = k * 64.0;
    assert!(
        (t[0] + expect).abs() < 1e-3 * expect,
        "Tx {} expected {}",
        t[0],
        -expect
    );
    assert!((t[2] - weight).abs() < 1e-5 * weight);
    assert!(norm(p.velocity_enu_mps()) < 1e-4);
    let e = p.position_enu_m();
    assert!(
        e[0].abs() < 0.01 && e[1].abs() < 0.01,
        "did not hold position: {e:?}"
    );
    assert!((p.state().airspeed_mps.unwrap() - 8.0).abs() < 1e-3);
}

#[test]
fn free_fall_follows_the_drag_equation() {
    // Disarmed drop. With F = k v^2 the closed form is v(t) = vt * tanh(g t / vt),
    // vt = sqrt(m g / k) (any mechanics text, e.g. Taylor, Classical Mechanics, eq. 2.57).
    let mut cfg = hover_cfg(1000.0);
    cfg.armed = false;
    let (m, g, k) = (cfg.mass_kg, cfg.gravity_mps2, cfg.drag_k());
    let vt = (m * g / k).sqrt();
    assert!(
        (vt - 21.917).abs() < 0.01,
        "hand value for 1.5 kg, CdA 0.05 m^2: {vt}"
    );
    let mut p = PointMass::new(cfg).unwrap();
    for t in [0.5, 1.0, 2.0, 4.0, 8.0] {
        p.advance(t).unwrap();
        let v = -p.velocity_enu_mps()[2];
        let exact = vt * (g * t / vt).tanh();
        assert!((v - exact).abs() < 1e-7 * vt, "t={t}: {v} vs {exact}");
        // z(t) = z0 - (vt^2 / g) ln cosh(g t / vt)
        let z = 1000.0 - vt * vt / g * (g * t / vt).cosh().ln();
        assert!((p.position_enu_m()[2] - z).abs() < 1e-6, "t={t}");
    }
    p.advance(25.0).unwrap();
    let v = -p.velocity_enu_mps()[2];
    assert!((v - vt).abs() < 1e-6 * vt, "terminal speed {v} vs {vt}");
    assert_eq!(p.state().armed, Some(false));
    // And it stops at the ground instead of falling through it.
    p.advance(120.0).unwrap();
    assert_eq!(p.position_enu_m()[2], 0.0);
    assert_eq!(norm(p.velocity_enu_mps()), 0.0);
    let a = p.energy_audit();
    assert!(a.ground_loss_j > 0.0);
    let balance = a.kinetic_j + a.potential_j
        - m * g * 1000.0
        - (a.thrust_work_j + a.drag_work_j - a.ground_loss_j);
    assert!(balance.abs() < 1e-3, "energy balance off by {balance} J");
}

#[test]
fn level_top_speed_matches_drag_at_the_tilt_limit() {
    // Ask for more speed than the tilt limit can give. In level flight the vertical
    // thrust is m g, the horizontal thrust at the limit is m g tan(tilt), and it
    // balances k v^2: v = sqrt(m g tan(tilt) / k).
    let mission = Mission {
        origin: ORIGIN,
        waypoints: vec![Waypoint::local(0.0, 100_000.0, 50.0)],
    };
    let mut cfg = PointMassConfig::new("p1", mission);
    cfg.start = Some(Position::Local {
        east_m: 0.0,
        north_m: 0.0,
        up_m: 50.0,
    });
    cfg.max_speed_mps = 100.0;
    let expect = (cfg.mass_kg * cfg.gravity_mps2 * cfg.max_tilt_deg.to_radians().tan()
        / cfg.drag_k())
    .sqrt();
    assert!((expect - 18.34).abs() < 0.01, "hand value: {expect}");
    let tilt = cfg.max_tilt_deg;
    let mut p = PointMass::new(cfg).unwrap();
    p.advance(60.0).unwrap();
    let s = p.state();
    assert!(
        (s.ground_speed_mps() - expect).abs() < 1e-4 * expect,
        "{} vs {expect}",
        s.ground_speed_mps()
    );
    assert!(s.climb_rate_mps().abs() < 1e-4);
    assert!((s.height_above_home_m - 50.0).abs() < 0.01);
    let a = s.attitude.unwrap();
    assert!(
        (a.pitch_deg + tilt).abs() < 1e-3,
        "pitch {} (nose down is negative)",
        a.pitch_deg
    );
    assert!(a.roll_deg.abs() < 1e-6 && a.yaw_deg.abs() < 1e-6);
}

#[test]
fn step_response_is_stable() {
    // 20 m horizontal step and 10 m climb from hover.
    let mission = Mission {
        origin: ORIGIN,
        waypoints: vec![Waypoint::local(20.0, 0.0, 40.0)],
    };
    let mut cfg = PointMassConfig::new("p1", mission);
    cfg.start = Some(Position::Local {
        east_m: 0.0,
        north_m: 0.0,
        up_m: 30.0,
    });
    let lim = cfg.clone();
    let weight = cfg.mass_kg * cfg.gravity_mps2;
    let mut p = PointMass::new(cfg).unwrap();
    let (mut max_e, mut max_u, mut max_tilt, mut max_thrust, mut max_acc) =
        (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64);
    let mut prev_v = p.velocity_enu_mps();
    let mut settled_at = None;
    for i in 1..=4000 {
        let t = i as f64 * DT;
        p.advance(t).unwrap();
        let s = p.state();
        assert!(s.is_finite(), "non-finite at t={t}");
        let pos = p.position_enu_m();
        let v = p.velocity_enu_mps();
        let th = p.thrust_enu_n();
        max_e = max_e.max(pos[0]);
        max_u = max_u.max(pos[2]);
        max_thrust = max_thrust.max(norm(th));
        if th[2] > 0.0 {
            max_tilt = max_tilt.max(
                (th[0] * th[0] + th[1] * th[1])
                    .sqrt()
                    .atan2(th[2])
                    .to_degrees(),
            );
        }
        max_acc = max_acc.max(norm([v[0] - prev_v[0], v[1] - prev_v[1], v[2] - prev_v[2]]) / DT);
        prev_v = v;
        assert!(
            pos[1].abs() < 1e-9,
            "cross-track motion appeared from nowhere"
        );
        assert!(s.ground_speed_mps() <= lim.max_speed_mps + 0.5);
        assert!(
            s.climb_rate_mps() <= lim.max_climb_mps + 0.3,
            "climb {}",
            s.climb_rate_mps()
        );
        let err = norm([pos[0] - 20.0, pos[1], pos[2] - 40.0]);
        if err > 0.1 {
            settled_at = None;
        } else if settled_at.is_none() {
            settled_at = Some(t);
        }
    }
    assert!(max_e < 20.0 * 1.10, "horizontal overshoot: peak {max_e} m");
    assert!(max_u < 40.0 + 0.5, "vertical overshoot: peak {max_u} m");
    assert!(max_tilt <= lim.max_tilt_deg + 1e-6, "tilt {max_tilt}");
    assert!(max_thrust <= lim.max_thrust_n + 1e-9, "thrust {max_thrust}");
    // Acceleration can never exceed what the thrust limit plus gravity plus drag allow.
    assert!(
        max_acc <= lim.max_thrust_n / lim.mass_kg + STANDARD_GRAVITY,
        "accel {max_acc}"
    );
    let t_settle = settled_at.expect("never settled within 0.1 m");
    assert!(t_settle < 15.0, "settled only at {t_settle} s");
    assert!(p.mission_complete());
    // Still there, still quiet, thrust back to weight.
    assert!(norm(p.velocity_enu_mps()) < 1e-3);
    assert!((norm(p.thrust_enu_n()) - weight).abs() < 1e-3 * weight);
}

#[test]
fn takes_off_from_the_ground_and_flies_a_mission_deterministically() {
    let mission = Mission {
        origin: ORIGIN,
        waypoints: vec![
            Waypoint::local(0.0, 0.0, 30.0),
            Waypoint::local(120.0, 60.0, 30.0).with_hold(3.0),
            Waypoint::local(120.0, 60.0, 5.0),
        ],
    };
    let mut cfg = PointMassConfig::new("p1", mission);
    cfg.wind = WindConfig {
        east_mps: -3.0,
        north_mps: 2.0,
        turbulence_sigma_mps: 1.0,
        turbulence_tau_s: 2.0,
        seed: 11,
    };
    let run = |cfg: PointMassConfig, step: f64| {
        let mut p = PointMass::new(cfg).unwrap();
        let mut out = Vec::new();
        for i in 1..=(120.0 / step).round() as usize {
            p.advance(i as f64 * step).unwrap();
            let s = p.state();
            assert!(s.is_finite());
            assert!(s.height_above_home_m >= 0.0);
            out.push(s);
        }
        (p, out)
    };
    let (p, a) = run(cfg.clone(), 0.5);
    assert!(
        p.mission_complete(),
        "stopped at waypoint {}",
        p.waypoint_index()
    );
    let e = p.position_enu_m();
    assert!(
        ((e[0] - 120.0).powi(2) + (e[1] - 60.0).powi(2)).sqrt() < 1.0 && (e[2] - 5.0).abs() < 0.3,
        "{e:?}"
    );
    let (_, b) = run(cfg.clone(), 0.5);
    assert_eq!(
        serde_json::to_string(&a).unwrap(),
        serde_json::to_string(&b).unwrap()
    );
    let (_, fine) = run(cfg, 0.01);
    for (i, s) in a.iter().enumerate() {
        assert_eq!(s, &fine[(i + 1) * 50 - 1]);
    }
}

#[test]
fn energy_is_conserved_by_the_integrator_and_the_battery_drains() {
    let mission = Mission {
        origin: ORIGIN,
        waypoints: vec![
            Waypoint::local(0.0, 0.0, 30.0),
            Waypoint::local(150.0, -80.0, 45.0),
            Waypoint::local(0.0, 0.0, 30.0),
        ],
    };
    let mut cfg = PointMassConfig::new("p1", mission);
    // Four 10-inch rotors.
    let disk = 4.0 * std::f64::consts::PI * 0.127_f64.powi(2);
    cfg.propulsion = Some(Propulsion {
        disk_area_m2: disk,
        efficiency: 0.5,
        avionics_w: 5.0,
    });
    cfg.battery = Some(BatteryConfig {
        capacity_wh: 60.0,
        voltage_full_v: 16.8,
        voltage_empty_v: 13.2,
        initial_remaining_pct: 100.0,
        temperature_c: None,
    });
    let (m, g, rho) = (cfg.mass_kg, cfg.gravity_mps2, cfg.air_density_kgm3);
    let mut p = PointMass::new(cfg).unwrap();
    let mut prev_pct = 100.0;
    let mut prev_drag = 0.0;
    let mut worst = 0.0_f64;
    for i in 1..=180 {
        p.advance(i as f64).unwrap();
        let a = p.energy_audit();
        // Work-energy theorem: mechanical energy changes only by thrust and drag work.
        let balance =
            a.kinetic_j + a.potential_j - (a.thrust_work_j + a.drag_work_j - a.ground_loss_j);
        worst = worst.max(balance.abs());
        // Drag only ever removes energy in still air.
        assert!(a.drag_work_j <= prev_drag + 1e-12);
        prev_drag = a.drag_work_j;
        let pct = p.state().battery.unwrap().remaining_pct.unwrap();
        assert!(pct < prev_pct, "battery did not fall at t={i}");
        prev_pct = pct;
    }
    assert!(p.mission_complete());
    let a = p.energy_audit();
    assert!(a.thrust_work_j > 0.0 && a.drag_work_j < 0.0);
    assert!(
        worst < 1e-3 * a.thrust_work_j.abs(),
        "balance error {worst} J of {} J",
        a.thrust_work_j
    );

    // Hover power: ideal induced power T^1.5 / sqrt(2 rho A) (Leishman, Principles of
    // Helicopter Aerodynamics, eq. 2.13 with T = W), over efficiency, plus avionics.
    // Hand value for 1.5 kg on 0.2027 m^2: 14.71^1.5 / sqrt(2 * 1.225 * 0.2027) = 80.1 W.
    let ideal = momentum_hover_power_w(m * g, rho, disk);
    assert!((ideal - 80.1).abs() < 0.1, "{ideal}");
    p.advance(240.0).unwrap();
    let power = p.electrical_power_w().unwrap();
    assert!((power - (ideal / 0.5 + 5.0)).abs() < 1e-3, "{power}");
    let b = p.state().battery.unwrap();
    assert!((b.current_a.unwrap() * b.voltage_v.unwrap() - power).abs() < 1e-6);
    // Sanity on the total: 240 s near hover power is about 11 Wh.
    let used = (100.0 - b.remaining_pct.unwrap()) / 100.0 * 60.0;
    assert!(
        used > 240.0 * power / 3600.0 * 0.9 && used < 240.0 * power / 3600.0 * 1.6,
        "used {used} Wh"
    );
}

#[test]
fn rejects_configurations_that_cannot_fly() {
    let mut cfg = hover_cfg(10.0);
    cfg.max_thrust_n = cfg.mass_kg * cfg.gravity_mps2 * 0.9;
    assert!(PointMass::new(cfg).is_err());
    let mut cfg = hover_cfg(10.0);
    cfg.battery = Some(BatteryConfig {
        capacity_wh: 60.0,
        voltage_full_v: 16.8,
        voltage_empty_v: 13.2,
        initial_remaining_pct: 100.0,
        temperature_c: None,
    });
    assert!(
        PointMass::new(cfg).is_err(),
        "battery without propulsion data"
    );
    let cfg = hover_cfg(10.0);
    let back: PointMassConfig =
        serde_json::from_str(&serde_json::to_string(&cfg).unwrap()).unwrap();
    assert_eq!(cfg, back);
}
