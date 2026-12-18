//! Whole-build checks: published hover times, monotonic properties, error cases, the
//! reference prototype, and deterministic JSON.

use drone_build::{
    BuildSelection, Catalog, Conditions, RadioSelection, Severity, SweepAxis, evaluate,
    reference_build, sweep,
};

fn catalog() -> Catalog {
    Catalog::builtin().expect("built-in catalogue loads")
}

fn base(frame: &str, motor: &str, prop: &str, esc: &str, battery: &str) -> BuildSelection {
    BuildSelection {
        name: "test".to_string(),
        frame: frame.to_string(),
        motor: motor.to_string(),
        propeller: prop.to_string(),
        esc: esc.to_string(),
        battery: battery.to_string(),
        battery_count: 1,
        flight_controller: "pixhawk_6x".to_string(),
        companion: None,
        radios: vec![RadioSelection {
            radio: "sik_915_100mw".to_string(),
            mode: None,
            vehicle_antenna: "dipole_900".to_string(),
            ground_antenna: "dipole_900".to_string(),
        }],
        payloads: vec!["gps_m10".to_string(), "power_module".to_string()],
        extra_mass_g: 0.0,
    }
}

/// The Holybro X650 development kit as sold, with the 6S 10000 mAh pack of the maker's
/// hover-time statement.
fn x650_kit() -> BuildSelection {
    base(
        "holybro_x650",
        "tmotor_mn4014_kv330",
        "gemfan_1555_cf",
        "tekko32_f4_45a",
        "lipo_6s_10000",
    )
}

fn x500_kit() -> BuildSelection {
    base(
        "holybro_x500_v2",
        "holybro_2216_kv920",
        "plastic_1045",
        "blheli_s_20a",
        "lipo_4s_5000",
    )
}

fn codes(report: &drone_build::BuildReport, sev: Severity) -> Vec<String> {
    report
        .issues
        .iter()
        .filter(|i| i.severity == sev)
        .map(|i| i.code.clone())
        .collect()
}

#[test]
fn x650_hover_time_is_near_the_makers_figure() {
    // Holybro, X650 development kit page (read 2026-12-18): kit 2000 g without battery;
    // "about 30 minutes" hover with a 6S 10000 mAh battery (1200 g) and no extra payload.
    // https://docs.holybro.com/drone-development-kit/x650-development-kit/overview
    let r = evaluate(&x650_kit(), &catalog(), &Conditions::default());
    assert!(r.valid, "{:?}", r.issues);
    let mass = r.mass.as_ref().expect("mass").all_up_mass_g;
    assert!((mass - 3200.0).abs() < 60.0, "all-up mass {mass}");
    let p = r.performance.as_ref().expect("performance");
    let minutes = p.hover_endurance_s.expected / 60.0;
    // Band: -20 % / +20 % around the maker's 30 minutes. The model plans to use 80 % of
    // the pack; the maker's test conditions and end point are not stated.
    assert!((24.0..=36.0).contains(&minutes), "hover {minutes:.1} min");
    // Hover power sanity: 30 min on 222 Wh means between 355 W (80 % used) and 444 W
    // (100 % used) if the maker's figure is exact. Allow 15 % below that.
    assert!(
        (300.0..=444.0).contains(&p.hover_power_w),
        "hover {:.0} W",
        p.hover_power_w
    );
    assert!(p.thrust_to_weight > 2.0);
}

#[test]
fn x500_v2_hover_time_is_near_the_makers_figure() {
    // Holybro, X500 V2 kit page (read 2026-12-18): "~18 minutes hover with no additional
    // payload. Tested with a 5000mAh Battery" (4S).
    // https://docs.holybro.com/drone-development-kit/px4-development-kit-x500v2
    let r = evaluate(&x500_kit(), &catalog(), &Conditions::default());
    assert!(r.valid, "{:?}", r.issues);
    let minutes = r
        .performance
        .as_ref()
        .expect("performance")
        .hover_endurance_s
        .expected
        / 60.0;
    assert!((14.4..=21.6).contains(&minutes), "hover {minutes:.1} min");
}

#[test]
fn reference_prototype_evaluates_without_errors() {
    let build = reference_build().expect("reference build parses");
    let r = evaluate(&build, &catalog(), &Conditions::default());
    assert!(r.valid);
    assert!(codes(&r, Severity::Error).is_empty(), "{:?}", r.issues);
    let p = r.performance.as_ref().expect("performance");
    let v = r.vehicle.as_ref().expect("vehicle definition");
    assert!(p.thrust_to_weight > 1.5);
    assert!(p.hover_throttle > 0.3 && p.hover_throttle < 0.8);
    assert!(p.figure_of_merit > 0.5 && p.figure_of_merit < 0.8);
    assert!(p.best_endurance_speed_mps < p.best_range_speed_mps);
    assert!(p.hover_endurance_s.low <= p.hover_endurance_s.expected);
    assert!(p.hover_endurance_s.expected <= p.hover_endurance_s.high);
    assert_eq!(r.radios.len(), 3);
    assert_eq!(v.radios.len(), 3);
    assert!((v.mass_kg - p.all_up_mass_kg).abs() < 1e-12);
    assert!((v.max_thrust_n - p.max_thrust_n).abs() < 1e-12);
    assert!(v.power_curve.len() > 10);
    assert_eq!(v.power_curve[0].speed_mps, 0.0);
    assert!((v.power_curve[0].power_w - p.hover_power_w).abs() < 1e-6 * p.hover_power_w);
    assert!(v.battery_energy_wh < v.battery_nominal_energy_wh);
    assert!(v.inertia_kg_m2.iter().all(|i| *i > 0.0));
    // Mass items add up.
    let m = r.mass.as_ref().expect("mass");
    let sum: f64 = m.items.iter().map(|i| i.mass_g_total).sum();
    assert!((sum - m.all_up_mass_g).abs() < 1e-9);
    // The cellular note is informational and labelled.
    assert!(r.issues.iter().any(|i| i.code == "reg_cellular_airborne"
        && i.severity == Severity::Info
        && i.message.contains("check before relying on this")));
    // It also evaluates in an Ontario winter without errors.
    let cold = Conditions {
        temperature_c: -15.0,
        wind_mps: 6.4,
        ..Conditions::default()
    };
    let rc = evaluate(&build, &catalog(), &cold);
    assert!(rc.valid, "{:?}", rc.issues);
    assert!(codes(&rc, Severity::Warning).contains(&"cold_battery".to_string()));
}

#[test]
fn more_payload_gives_less_endurance_and_range() {
    let cat = catalog();
    let pts = sweep(
        &x650_kit(),
        &cat,
        &Conditions::default(),
        &SweepAxis::ExtraMassG(vec![0.0, 250.0, 500.0, 1000.0, 1500.0, 2000.0]),
    );
    assert_eq!(pts.len(), 6);
    for w in pts.windows(2) {
        assert!(w[1].all_up_mass_g > w[0].all_up_mass_g);
        assert!(w[1].hover_endurance_s.expected < w[0].hover_endurance_s.expected);
        assert!(w[1].range_still_air_m.expected < w[0].range_still_air_m.expected);
        assert!(w[1].hover_power_w > w[0].hover_power_w);
        assert!(w[1].thrust_to_weight < w[0].thrust_to_weight);
    }
}

#[test]
fn colder_gives_less_endurance() {
    let cat = catalog();
    let temps = vec![25.0, 15.0, 5.0, 0.0, -5.0, -10.0, -20.0, -30.0];
    let pts = sweep(
        &x650_kit(),
        &cat,
        &Conditions::default(),
        &SweepAxis::TemperatureC(temps),
    );
    for w in pts.windows(2) {
        assert!(w[1].hover_endurance_s.expected < w[0].hover_endurance_s.expected);
        assert!(w[1].hover_endurance_s.low <= w[0].hover_endurance_s.low);
        assert!(w[1].range_still_air_m.expected < w[0].range_still_air_m.expected);
    }
    for p in &pts {
        assert!(p.hover_endurance_s.low <= p.hover_endurance_s.expected);
        assert!(p.hover_endurance_s.expected <= p.hover_endurance_s.high);
    }
    // A pre-heated pack in cold air recovers the endurance (and denser air helps a little).
    let cold = Conditions {
        temperature_c: -10.0,
        ..Conditions::default()
    };
    let warm_pack = Conditions {
        battery_temperature_c: Some(25.0),
        ..cold.clone()
    };
    let a = evaluate(&x650_kit(), &cat, &cold);
    let b = evaluate(&x650_kit(), &cat, &warm_pack);
    let e =
        |r: &drone_build::BuildReport| r.performance.as_ref().map(|p| p.hover_endurance_s.expected);
    assert!(e(&b) > e(&a));
}

#[test]
fn wind_and_altitude_effects() {
    let cat = catalog();
    let pts = sweep(
        &x650_kit(),
        &cat,
        &Conditions::default(),
        &SweepAxis::WindMps(vec![0.0, 3.0, 6.0, 9.0, 12.0]),
    );
    for w in pts.windows(2) {
        assert!(w[1].radius_out_and_back_m.expected < w[0].radius_out_and_back_m.expected);
        // Still-air range does not depend on wind.
        assert_eq!(
            w[1].range_still_air_m.expected,
            w[0].range_still_air_m.expected
        );
    }
    // In still air the out-and-back radius is half the one-way range.
    assert!(
        (pts[0].radius_out_and_back_m.expected * 2.0 - pts[0].range_still_air_m.expected).abs()
            < 1e-6
    );
    // Thinner air at altitude needs more hover power and gives less thrust.
    let high = Conditions {
        altitude_m: 2000.0,
        temperature_c: 2.0,
        ..Conditions::default()
    };
    let lo = evaluate(&x650_kit(), &cat, &Conditions::default());
    let hi = evaluate(&x650_kit(), &cat, &high);
    let (pl, ph) = (lo.performance.expect("p"), hi.performance.expect("p"));
    assert!(ph.air_density_kg_m3 < pl.air_density_kg_m3);
    assert!(ph.hover_ideal_power_w > pl.hover_ideal_power_w);
    assert!(ph.max_thrust_n < pl.max_thrust_n);
}

#[test]
fn error_and_warning_cases() {
    let cat = catalog();
    let c = Conditions::default();

    // Unknown part.
    let mut b = x650_kit();
    b.motor = "no_such_motor".to_string();
    let r = evaluate(&b, &cat, &c);
    assert!(!r.valid && r.performance.is_none() && r.vehicle.is_none());
    assert_eq!(codes(&r, Severity::Error), vec!["unknown_part".to_string()]);

    // 6S battery on a 4S ESC.
    let mut b = x650_kit();
    b.esc = "blheli_s_20a".to_string();
    let r = evaluate(&b, &cat, &c);
    assert!(!r.valid);
    assert!(codes(&r, Severity::Error).contains(&"voltage_incompatible".to_string()));

    // 17 inch propeller on a 500 mm frame.
    let mut b = x500_kit();
    b.propeller = "generic_1758_cf".to_string();
    let r = evaluate(&b, &cat, &c);
    assert!(codes(&r, Severity::Error).contains(&"prop_too_big".to_string()));

    // Heavy payload: thrust-to-weight below 1.5 is a warning, below 1 an error.
    let mut b = x650_kit();
    b.extra_mass_g = 2500.0;
    let r = evaluate(&b, &cat, &c);
    let twr = r
        .performance
        .as_ref()
        .expect("performance")
        .thrust_to_weight;
    assert!(twr < 1.5 && twr > 1.0, "{twr}");
    assert!(codes(&r, Severity::Warning).contains(&"low_thrust_to_weight".to_string()));
    assert!(
        r.performance
            .as_ref()
            .expect("p")
            .payload_capacity_remaining_g
            < 0.0
    );
    b.extra_mass_g = 6000.0;
    let r = evaluate(&b, &cat, &c);
    assert!(!r.valid);
    assert!(codes(&r, Severity::Error).contains(&"cannot_lift".to_string()));
    assert!(codes(&r, Severity::Warning).contains(&"over_frame_mtow".to_string()));

    // Over 25 kg: regulatory class note, labelled.
    b.extra_mass_g = 23_000.0;
    let r = evaluate(&b, &cat, &c);
    let note = r
        .issues
        .iter()
        .find(|i| i.code == "over_25kg")
        .expect("25 kg note");
    assert!(note.message.contains("check before relying on this") && note.source.is_some());

    // Over-current: a small ESC on a large motor at full throttle.
    let mut b = base(
        "generic_hex_900",
        "generic_4114_kv400",
        "generic_1758_cf",
        "generic_4in1_50a_6s",
        "liion_6s4p_20000",
    );
    b.extra_mass_g = 3000.0;
    let r = evaluate(&b, &cat, &c);
    let all: Vec<String> = r.issues.iter().map(|i| i.code.clone()).collect();
    assert!(all.contains(&"battery_c_rate_max".to_string()), "{all:?}");

    // Unknown radio mode and unknown antenna.
    let mut b = x650_kit();
    b.radios[0].mode = Some("warp".to_string());
    assert!(
        codes(&evaluate(&b, &cat, &c), Severity::Error).contains(&"unknown_radio_mode".to_string())
    );
    b.radios[0].mode = None;
    b.radios[0].ground_antenna = "patch_5g8_14dbi".to_string();
    assert!(
        codes(&evaluate(&b, &cat, &c), Severity::Warning)
            .contains(&"antenna_band_mismatch".to_string())
    );

    // E.i.r.p. above the licence-exempt ceiling is an informational warning with a source.
    let mut b = x650_kit();
    b.radios[0] = RadioSelection {
        radio: "elrs_900_rx".to_string(),
        mode: None,
        vehicle_antenna: "dipole_900".to_string(),
        ground_antenna: "yagi_900_9dbi".to_string(),
    };
    let r = evaluate(&b, &cat, &c);
    assert!(r.valid);
    let w = r
        .issues
        .iter()
        .find(|i| i.code == "reg_ism_power")
        .expect("power note");
    assert!(w.message.contains("check before relying on this"));
    assert!(w.source.as_ref().is_some_and(|s| s.contains("RSS-247")));

    // Non-finite input and zero batteries.
    let bad = Conditions {
        temperature_c: f64::NAN,
        ..Conditions::default()
    };
    assert!(
        codes(&evaluate(&x650_kit(), &cat, &bad), Severity::Error)
            .contains(&"bad_input".to_string())
    );
    let mut b = x650_kit();
    b.battery_count = 0;
    assert!(codes(&evaluate(&b, &cat, &c), Severity::Error).contains(&"no_battery".to_string()));

    // Very cold: below the typical discharge rating.
    let frigid = Conditions {
        temperature_c: -28.0,
        ..Conditions::default()
    };
    let r = evaluate(&x650_kit(), &cat, &frigid);
    let w = codes(&r, Severity::Warning);
    assert!(
        w.contains(&"cold_below_rating".to_string()) && w.contains(&"cold_electronics".to_string())
    );
}

#[test]
fn radio_ranges_behave() {
    let cat = catalog();
    let build = reference_build().expect("build");
    let free = Conditions {
        path_loss_exponent: 2.0,
        ..Conditions::default()
    };
    let r = evaluate(&build, &cat, &free);
    for radio in &r.radios {
        assert!(
            (radio.range_log_distance_m - radio.range_free_space_m).abs()
                < 1e-6 * radio.range_free_space_m
        );
        assert!(radio.range_limited_m <= radio.radio_horizon_m);
        assert!(radio.fresnel_radius_m > 0.0);
    }
    let lossy = Conditions {
        path_loss_exponent: 3.0,
        fade_margin_db: 20.0,
        ..Conditions::default()
    };
    let r2 = evaluate(&build, &cat, &lossy);
    for (a, b) in r.radios.iter().zip(&r2.radios) {
        assert!(b.range_log_distance_m < a.range_log_distance_m);
    }
    // ELRS 900 at 50 Hz: uplink budget 30 + 2.15 + 2.15 + 120 - 10 = 144.3 dB.
    let elrs = &r.radios[0];
    let up = elrs.uplink.as_ref().expect("two-way");
    assert!((up.max_path_loss_db - 144.3).abs() < 1e-9);
    assert!((up.eirp_dbm - 32.15).abs() < 1e-9);
    // A lower packet rate has better sensitivity and so more range.
    let mut slow = build.clone();
    slow.radios[0].mode = Some("25hz".to_string());
    let r3 = evaluate(&slow, &cat, &free);
    assert!(r3.radios[0].range_free_space_m > elrs.range_free_space_m);
    // One-way video has no uplink.
    let mut video = build.clone();
    video.radios[1].radio = "analog_vtx_5g8_200mw".to_string();
    video.radios[1].mode = None;
    let r4 = evaluate(&video, &cat, &free);
    assert!(r4.radios[1].uplink.is_none());
    assert_eq!(r4.radios[1].limiting_direction, "downlink");
    assert!(r4.issues.iter().any(|i| i.code == "reg_analog_video"));
}

#[test]
fn catalogue_is_well_formed_and_json_is_deterministic() {
    let cat = catalog();
    let json = serde_json::to_value(&cat).expect("catalogue to JSON");
    let classes = [
        "frames",
        "motors",
        "propellers",
        "escs",
        "batteries",
        "flight_controllers",
        "companions",
        "radios",
        "antennas",
        "payloads",
    ];
    let mut verified = 0;
    for class in classes {
        let list = json[class].as_array().expect("class is a list");
        assert!(!list.is_empty(), "{class} is empty");
        let ids: Vec<&str> = list.iter().map(|p| p["id"].as_str().expect("id")).collect();
        let mut sorted = ids.clone();
        sorted.sort_unstable();
        assert_eq!(ids, sorted, "{class} is sorted by id");
        for p in list {
            assert!(!p["source"].as_str().expect("source").is_empty());
            assert_eq!(p["as_of"].as_str().expect("as_of").len(), 10);
            assert!(p["price_cad_est"].as_f64().expect("price") >= 0.0);
            if p["verified"].as_bool().expect("verified") {
                verified += 1;
                assert!(
                    p["source"]
                        .as_str()
                        .expect("source")
                        .starts_with("https://")
                );
            } else {
                assert!(
                    !p["note"].as_str().expect("note").is_empty(),
                    "estimates say so"
                );
            }
        }
    }
    assert!(verified >= 1);
    assert!(
        json["price_note"]
            .as_str()
            .expect("note")
            .contains("estimates")
    );

    // Round trips: catalogue, selection, conditions, report.
    let back: Catalog = serde_json::from_value(json).expect("catalogue from JSON");
    assert_eq!(back, cat);
    let build = reference_build().expect("build");
    let sel: BuildSelection =
        serde_json::from_str(&serde_json::to_string(&build).expect("ser")).expect("de");
    assert_eq!(sel, build);
    let cond: Conditions =
        serde_json::from_str(r#"{"temperature_c": -5.0}"#).expect("defaults fill in");
    assert_eq!(cond.fade_margin_db, Conditions::default().fade_margin_db);

    let a = serde_json::to_string(&evaluate(&build, &cat, &cond)).expect("ser");
    let b = serde_json::to_string(&evaluate(&build, &cat, &cond)).expect("ser");
    assert_eq!(a, b);
    let report: drone_build::BuildReport = serde_json::from_str(&a).expect("report from JSON");
    assert!(report.valid);
    // Issues are ordered by severity.
    let sev: Vec<Severity> = report.issues.iter().map(|i| i.severity).collect();
    let mut sorted = sev.clone();
    sorted.sort();
    assert_eq!(sev, sorted);
}

#[test]
fn battery_sweep_covers_every_pack() {
    let cat = catalog();
    let pts = sweep(
        &x650_kit(),
        &cat,
        &Conditions::default(),
        &SweepAxis::Battery(Vec::new()),
    );
    assert_eq!(pts.len(), cat.batteries.len());
    let labels: Vec<&str> = pts.iter().map(|p| p.label.as_str()).collect();
    let ids: Vec<&str> = cat.batteries.iter().map(|b| b.info.id.as_str()).collect();
    assert_eq!(labels, ids);
    let get = |id: &str| pts.iter().find(|p| p.label == id).expect("point");
    // A bigger pack of the same chemistry flies longer here, and two packs longer than one.
    assert!(
        get("lipo_6s_10000").hover_endurance_s.expected
            > get("lipo_6s_5200").hover_endurance_s.expected
    );
    let two = sweep(
        &x650_kit(),
        &cat,
        &Conditions::default(),
        &SweepAxis::BatteryCount(vec![1, 2]),
    );
    assert!(two[1].hover_endurance_s.expected > two[0].hover_endurance_s.expected);
    assert!(two[1].hover_endurance_s.expected < 2.0 * two[0].hover_endurance_s.expected);
    // Sweep axis is plain JSON.
    let axis: SweepAxis = serde_json::from_str(r#"{"battery":["lipo_6s_8000"]}"#).expect("axis");
    assert_eq!(
        sweep(&x650_kit(), &cat, &Conditions::default(), &axis).len(),
        1
    );
}

#[test]
fn catalogue_loader_rejects_bad_data() {
    let mut texts = [""; 10];
    texts[1] = r#"
[[item]]
id = "m"
name = "m"
price_cad_est = 1.0
source = "s"
as_of = "2026-12-18"
verified = false
mass_g = 10.0
kv_rpm_per_v = 0.0
resistance_ohm = 0.1
no_load_current_a = 0.5
max_current_a = 10.0
min_cells = 3
max_cells = 4
"#;
    assert!(matches!(
        Catalog::from_toml_texts(&texts),
        Err(drone_build::CatalogError::Invalid { .. })
    ));
    let dup = texts[1]
        .replace("kv_rpm_per_v = 0.0", "kv_rpm_per_v = 900.0")
        .repeat(2);
    texts[1] = &dup;
    assert!(matches!(
        Catalog::from_toml_texts(&texts),
        Err(drone_build::CatalogError::DuplicateId { .. })
    ));
    texts[1] = "[[item]]\nid = 3";
    assert!(matches!(
        Catalog::from_toml_texts(&texts),
        Err(drone_build::CatalogError::Parse { .. })
    ));
    // The committed directory loads from disk and equals the embedded copy.
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("catalog");
    assert_eq!(Catalog::from_dir(&dir).expect("from_dir"), catalog());
}
