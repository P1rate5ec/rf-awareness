//! Physical-plausibility and determinism checks for the kinematic backend.

use vehicle::{
    BatteryConfig, GeoPoint, Kinematic, KinematicConfig, LocalFrame, Mission, SimplePower,
    VehicleBackend, VehicleState, Waypoint, WindConfig,
};

const ORIGIN: GeoPoint = GeoPoint {
    lat_deg: 43.851,
    lon_deg: -79.031,
    alt_msl_m: 170.0,
};

fn square_mission() -> Mission {
    Mission {
        origin: ORIGIN,
        waypoints: vec![
            Waypoint::local(0.0, 0.0, 40.0),
            Waypoint::local(200.0, 0.0, 40.0).fly_through(),
            Waypoint::local(200.0, 200.0, 60.0),
            Waypoint::local(0.0, 200.0, 60.0).with_hold(5.0),
            Waypoint::local(0.0, 0.0, 40.0).with_speed(4.0),
        ],
    }
}

fn battery() -> BatteryConfig {
    BatteryConfig {
        capacity_wh: 80.0,
        voltage_full_v: 16.8,
        voltage_empty_v: 13.2,
        initial_remaining_pct: 100.0,
        temperature_c: Some(15.0),
    }
}

fn run(cfg: KinematicConfig, t_end: f64, step: f64) -> (Kinematic, Vec<VehicleState>) {
    let mut k = Kinematic::new(cfg)
        .unwrap()
        .with_energy(
            battery(),
            SimplePower {
                hover_w: 180.0,
                drag_w_per_mps3: 0.05,
                climb_w_per_mps: 20.0,
            },
        )
        .unwrap();
    let mut out = vec![k.state()];
    let n = (t_end / step).round() as usize;
    for i in 1..=n {
        k.advance(i as f64 * step).unwrap();
        out.push(k.state());
    }
    (k, out)
}

#[test]
fn flies_the_mission_within_all_limits() {
    let cfg = KinematicConfig::new("k1", square_mission());
    let dt = cfg.dt_s;
    let lim = cfg.clone();
    let (k, states) = run(cfg, 400.0, dt);
    assert!(
        k.mission_complete(),
        "stopped at waypoint {}",
        k.waypoint_index()
    );

    let mut max_speed = 0.0_f64;
    let mut max_acc = 0.0_f64;
    let mut max_turn = 0.0_f64;
    let mut max_vacc = 0.0_f64;
    for w in states.windows(2) {
        let (a, b) = (&w[0], &w[1]);
        assert!(b.is_finite(), "non-finite state at t={}", b.t_s);
        let speed = b.ground_speed_mps();
        max_speed = max_speed.max(speed);
        assert!(b.climb_rate_mps() <= lim.max_climb_mps + 1e-9);
        assert!(b.climb_rate_mps() >= -lim.max_descent_mps - 1e-9);
        let dvn = b.vel_ned_mps[0] - a.vel_ned_mps[0];
        let dve = b.vel_ned_mps[1] - a.vel_ned_mps[1];
        max_acc = max_acc.max((dvn * dvn + dve * dve).sqrt() / dt);
        max_vacc = max_vacc.max((b.vel_ned_mps[2] - a.vel_ned_mps[2]).abs() / dt);
        if a.ground_speed_mps() > 1.0 && speed > 1.0 {
            let c0 = a.vel_ned_mps[1].atan2(a.vel_ned_mps[0]);
            let c1 = b.vel_ned_mps[1].atan2(b.vel_ned_mps[0]);
            let mut d = (c1 - c0).abs();
            if d > std::f64::consts::PI {
                d = 2.0 * std::f64::consts::PI - d;
            }
            max_turn = max_turn.max(d.to_degrees() / dt);
        }
        // Position must be the integral of velocity: no teleporting.
        let f = LocalFrame::new(ORIGIN);
        let pa = f.to_enu(&GeoPoint {
            lat_deg: a.lat_deg,
            lon_deg: a.lon_deg,
            alt_msl_m: a.alt_msl_m,
        });
        let pb = f.to_enu(&GeoPoint {
            lat_deg: b.lat_deg,
            lon_deg: b.lon_deg,
            alt_msl_m: b.alt_msl_m,
        });
        assert!((pb[0] - pa[0] - b.vel_ned_mps[1] * dt).abs() < 1e-6);
        assert!((pb[1] - pa[1] - b.vel_ned_mps[0] * dt).abs() < 1e-6);
        assert!((pb[2] - pa[2] + b.vel_ned_mps[2] * dt).abs() < 1e-6);
    }
    assert!(
        max_speed <= lim.cruise_speed_mps + 1e-9,
        "max speed {max_speed}"
    );
    assert!(
        max_speed > 0.95 * lim.cruise_speed_mps,
        "never reached cruise: {max_speed}"
    );
    assert!(
        max_acc <= lim.max_accel_mps2 * (1.0 + 1e-9),
        "max accel {max_acc}"
    );
    assert!(
        max_vacc <= lim.max_vertical_accel_mps2 * (1.0 + 1e-9),
        "max vertical accel {max_vacc}"
    );
    assert!(
        max_turn <= lim.max_turn_rate_dps * 1.001,
        "max turn rate {max_turn}"
    );
    assert!(
        max_acc > 0.9 * lim.max_accel_mps2,
        "limit never exercised: {max_acc}"
    );
    assert!(
        max_turn > 5.0,
        "turn-rate limit never exercised: {max_turn}"
    );

    // Ends hovering on the last waypoint.
    let last = states.last().unwrap();
    let p = k.position_enu_m();
    assert!(
        p[0].abs() < 0.05 && p[1].abs() < 0.05 && (p[2] - 40.0).abs() < 0.05,
        "{p:?}"
    );
    assert!(last.ground_speed_mps() < 0.05);
    assert_eq!(last.flight_mode.as_deref(), Some("HOLD"));
    assert!((last.height_above_home_m - 40.0).abs() < 0.05);
    assert!((last.alt_msl_m - 210.0).abs() < 0.05);
}

#[test]
fn passes_every_waypoint_in_order_and_honours_hold_and_leg_speed() {
    let cfg = KinematicConfig::new("k1", square_mission());
    let dt = cfg.dt_s;
    let mut k = Kinematic::new(cfg).unwrap();
    let targets = [
        [0.0, 0.0, 40.0],
        [200.0, 0.0, 40.0],
        [200.0, 200.0, 60.0],
        [0.0, 200.0, 60.0],
        [0.0, 0.0, 40.0],
    ];
    let mut reached_at = vec![None; targets.len()];
    let mut idx = 0;
    let mut last_leg_max_speed = 0.0_f64;
    for i in 1..=(400.0 / dt) as usize {
        let t = i as f64 * dt;
        k.advance(t).unwrap();
        if k.waypoint_index() > idx {
            let p = k.position_enu_m();
            let tgt = targets[idx];
            let d = ((p[0] - tgt[0]).powi(2) + (p[1] - tgt[1]).powi(2) + (p[2] - tgt[2]).powi(2))
                .sqrt();
            assert!(d <= 1.0 + 1e-9, "waypoint {idx} accepted {d} m away");
            reached_at[idx] = Some(t);
            idx = k.waypoint_index();
        }
        if k.waypoint_index() == 4 && k.state().flight_mode.as_deref() == Some("MISSION") {
            last_leg_max_speed = last_leg_max_speed.max(k.state().ground_speed_mps());
        }
    }
    assert!(reached_at.iter().all(Option::is_some), "{reached_at:?}");
    // The fly-through waypoint is crossed at speed; the stop waypoint is not.
    // Leg 4 has a 4 m/s limit, and it starts only after the 5 s hold at waypoint 3.
    assert!(
        last_leg_max_speed <= 4.0 + 1e-9 && last_leg_max_speed > 3.8,
        "{last_leg_max_speed}"
    );
    let leg = reached_at[4].unwrap() - reached_at[3].unwrap();
    // 200 m horizontal with 20 m of descent at 2 m/s: at least 5 s hold + 200/4 s.
    assert!(leg >= 5.0 + 50.0, "last leg took {leg} s");
    assert!(leg < 5.0 + 50.0 + 15.0, "last leg took {leg} s");
}

#[test]
fn same_inputs_same_bits_and_call_cadence_does_not_matter() {
    let mut cfg = KinematicConfig::new("k1", square_mission());
    cfg.wind = WindConfig {
        east_mps: 3.0,
        north_mps: -1.0,
        turbulence_sigma_mps: 1.0,
        turbulence_tau_s: 2.0,
        seed: 99,
    };
    let (_, a) = run(cfg.clone(), 120.0, 0.02);
    let (_, b) = run(cfg.clone(), 120.0, 0.02);
    assert_eq!(
        serde_json::to_string(&a).unwrap(),
        serde_json::to_string(&b).unwrap()
    );
    // Coarse and irregular advance calls land on the same states.
    let (_, coarse) = run(cfg.clone(), 120.0, 1.0);
    for (i, s) in coarse.iter().enumerate() {
        assert_eq!(s, &a[i * 50], "t = {i} s");
    }
    let mut other = cfg;
    other.wind.seed = 100;
    let (_, c) = run(other, 120.0, 0.02);
    assert_ne!(a.last().unwrap(), c.last().unwrap());
}

#[test]
fn wind_and_turbulence_are_corrected_and_headwind_costs_ground_speed() {
    // Steady 6 m/s wind blowing east plus gusts; fly west into it, then hover.
    let mission = Mission {
        origin: ORIGIN,
        waypoints: vec![
            Waypoint::local(0.0, 0.0, 30.0),
            Waypoint::local(-300.0, 0.0, 30.0),
        ],
    };
    let mut cfg = KinematicConfig::new("k1", mission);
    cfg.cruise_speed_mps = 12.0;
    cfg.max_airspeed_mps = 15.0;
    cfg.wind = WindConfig {
        east_mps: 6.0,
        north_mps: 0.0,
        turbulence_sigma_mps: 1.0,
        turbulence_tau_s: 3.0,
        seed: 5,
    };
    let (k, states) = run(cfg, 300.0, 0.02);
    assert!(k.mission_complete());
    let mut max_air = 0.0_f64;
    let mut max_ground = 0.0_f64;
    for s in &states {
        assert!(s.is_finite());
        max_air = max_air.max(s.airspeed_mps.unwrap());
        max_ground = max_ground.max(s.ground_speed_mps());
    }
    assert!(max_air <= 15.0 + 1e-9, "airspeed {max_air}");
    // 15 m/s of airspeed into a 6 m/s headwind leaves about 9 m/s over the ground
    // (gusts move it a little), well short of the 12 m/s cruise setting.
    assert!(
        max_ground < 11.5 && max_ground > 7.0,
        "ground speed {max_ground}"
    );
    // In the final hover the gust pushes the vehicle around but the controller holds
    // it near the waypoint, and it is flying into the wind to do so.
    let tail = &states[states.len() - 3000..];
    let f = LocalFrame::new(ORIGIN);
    let mut worst = 0.0_f64;
    let mut mean_air = 0.0;
    for s in tail {
        let p = f.to_enu(&GeoPoint {
            lat_deg: s.lat_deg,
            lon_deg: s.lon_deg,
            alt_msl_m: s.alt_msl_m,
        });
        worst = worst.max(((p[0] + 300.0).powi(2) + p[1].powi(2)).sqrt());
        mean_air += s.airspeed_mps.unwrap() / tail.len() as f64;
    }
    assert!(worst < 2.0, "drifted {worst} m in hover");
    assert!(worst > 0.01, "gusts had no effect at all");
    assert!(
        (mean_air - 6.0).abs() < 1.0,
        "mean hover airspeed {mean_air}"
    );
}

#[test]
fn energy_decreases_and_matches_the_power_model() {
    let cfg = KinematicConfig::new(
        "k1",
        Mission {
            origin: ORIGIN,
            waypoints: vec![],
        },
    );
    let (k, states) = run(cfg, 600.0, 1.0);
    let mut prev = 100.0;
    for s in &states[1..] {
        let b = s.battery.unwrap();
        let pct = b.remaining_pct.unwrap();
        assert!(pct < prev, "battery did not fall at t={}", s.t_s);
        prev = pct;
        assert!(b.voltage_v.unwrap() <= 16.8 && b.voltage_v.unwrap() >= 13.2);
        assert_eq!(b.temperature_c, Some(15.0));
    }
    // Pure hover for 600 s at 180 W is 30 Wh of an 80 Wh pack.
    assert!((k.energy_used_wh().unwrap() - 30.0).abs() < 1e-6);
    assert!((prev - 62.5).abs() < 1e-6, "remaining {prev}");

    // Flying the mission costs more than hovering for the same time.
    let (k2, _) = run(KinematicConfig::new("k1", square_mission()), 600.0, 1.0);
    assert!(k2.energy_used_wh().unwrap() > 30.0);
}

#[test]
fn geographic_waypoints_and_errors() {
    let f = LocalFrame::new(ORIGIN);
    let g = f.to_geo([150.0, -80.0, 25.0]);
    let mission = Mission {
        origin: ORIGIN,
        waypoints: vec![Waypoint::geo(g.lat_deg, g.lon_deg, g.alt_msl_m)],
    };
    let mut k = Kinematic::new(KinematicConfig::new("k1", mission.clone())).unwrap();
    k.advance(120.0).unwrap();
    let s = k.state();
    assert!((s.lat_deg - g.lat_deg).abs() < 1e-6 && (s.lon_deg - g.lon_deg).abs() < 1e-6);
    assert!((s.alt_msl_m - g.alt_msl_m).abs() < 0.05);
    assert!(k.advance(60.0).is_err(), "time must not go backwards");
    assert!(k.advance(f64::NAN).is_err());
    let mut bad = KinematicConfig::new("k1", mission);
    bad.max_accel_mps2 = 0.0;
    assert!(Kinematic::new(bad).is_err());
    // Config round-trips through serde.
    let cfg = KinematicConfig::new("k1", square_mission());
    let back: KinematicConfig =
        serde_json::from_str(&serde_json::to_string(&cfg).unwrap()).unwrap();
    assert_eq!(cfg, back);
}
