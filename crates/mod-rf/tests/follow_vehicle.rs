//! RF drones driven by the `vehicles` module (`follow_vehicle`): one drone, one
//! trajectory. Runs `scenarios/platform/rf-vehicles.toml` through `simkit::Engine`.

use std::path::{Path, PathBuf};

use simkit::{Engine, Frame, Registry, Scenario};

fn platform_dir() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios/platform")
}

fn registry() -> Registry {
    let mut reg = Registry::new();
    mod_world::register(&mut reg);
    mod_rf::register(&mut reg);
    reg
}

fn rf_settings(sc: &mut Scenario) -> &mut toml::Table {
    &mut sc
        .modules
        .iter_mut()
        .find(|m| m.kind == mod_rf::KIND)
        .expect("rf-awareness module")
        .settings
}

fn load() -> Scenario {
    let mut sc = Scenario::load(&platform_dir().join("rf-vehicles.toml")).expect("scenario loads");
    // Ed25519 is slow in unoptimised builds; sign one event in 50 (see tests/platform.rs).
    rf_settings(&mut sc).insert("sign_every".to_owned(), toml::Value::Integer(50));
    sc
}

fn run(sc: &Scenario) -> (Vec<Frame>, String) {
    let mut engine = Engine::new(sc, &registry(), None).expect("engine builds");
    let mut frames = Vec::new();
    let mut lines = String::new();
    while let Some(f) = engine.next_frame().expect("step") {
        lines.push_str(&serde_json::to_string(&f).expect("frame serialises"));
        lines.push('\n');
        frames.push(f);
    }
    (frames, lines)
}

/// Distance in metres between two points (small-distance approximation).
fn dist_m(a: (f64, f64), b: (f64, f64)) -> f64 {
    let dn = (a.0 - b.0).to_radians() * 6_371_000.0;
    let de = (a.1 - b.1).to_radians() * 6_371_000.0 * a.0.to_radians().cos();
    dn.hypot(de)
}

#[test]
fn followed_drone_flies_the_vehicle_trajectory() {
    let sc = load();
    let (frames, lines) = run(&sc);
    assert_eq!(frames.len(), 300);
    assert!(!lines.contains("CAN-OP-SIM") && !lines.contains("operator_position"));

    let mut moved = 0.0;
    let mut first: Option<(f64, f64)> = None;
    let mut track_near = 0;
    for f in &frames {
        let v = f
            .entities
            .iter()
            .find(|e| e.id == "survey")
            .expect("vehicle");
        let d = f
            .entities
            .iter()
            .find(|e| e.id == "rf/f1")
            .expect("rf drone");
        let (vp, dp) = (
            (v.lat.unwrap(), v.lon.unwrap()),
            (d.lat.unwrap(), d.lon.unwrap()),
        );
        // Same position and altitude in every frame (the state is taken at the same
        // simulated time; centimetre rounding of the RF side only).
        assert!(
            dist_m(vp, dp) < 0.5,
            "t={} ms: {} m apart",
            f.t_ms,
            dist_m(vp, dp)
        );
        assert!(
            (v.alt_m.unwrap() - d.alt_m.unwrap()).abs() < 0.5,
            "t={} ms",
            f.t_ms
        );
        assert_eq!(d.props["follows_vehicle"], "survey");
        let start = *first.get_or_insert(dp);
        moved = f64::max(moved, dist_m(start, dp));

        // The fused Remote ID track of f1 follows the vehicle too.
        if f.t_ms >= 60_000
            && f.entities.iter().any(|e| {
                e.kind == "track"
                    && e.props.get("uas_id").and_then(|u| u.as_str()) == Some("SIMFRIEND0000000001")
                    && e.lat.zip(e.lon).is_some_and(|p| dist_m(p, vp) < 40.0)
            })
        {
            track_near += 1;
        }
    }
    assert!(moved > 300.0, "the vehicle flew its loop: {moved} m");
    assert!(
        track_near > 150,
        "f1 track near the vehicle in {track_near} frames"
    );

    // f2 is not followed and keeps its own path; f1's links still report.
    let last = frames.last().unwrap();
    let f2 = last.entities.iter().find(|e| e.id == "rf/f2").unwrap();
    assert!(!f2.props.contains_key("follows_vehicle"));
    assert!(last.links.iter().any(|l| l.id == "rf/f1/control"));
    let row = last
        .panels
        .iter()
        .flat_map(|p| &p.rows)
        .find(|r| r.label == "Drone motion")
        .expect("panel row");
    assert_eq!(row.value, "f1 follows vehicle survey");

    // Deterministic.
    assert_eq!(run(&sc).1, lines);
}

#[test]
fn follow_vehicle_errors_are_clear() {
    let reg = registry();
    let err = |sc: &Scenario| match Engine::new(sc, &reg, None) {
        Ok(_) => panic!("engine should not build"),
        Err(e) => e.to_string(),
    };

    let mut sc = load();
    let mut t = toml::Table::new();
    t.insert("f1".into(), toml::Value::String("nope".into()));
    rf_settings(&mut sc).insert("follow_vehicle".into(), toml::Value::Table(t));
    let e = err(&sc);
    assert!(
        e.contains("no vehicle `nope`") && e.contains("survey"),
        "{e}"
    );

    let mut sc = load();
    let mut t = toml::Table::new();
    t.insert("zz".into(), toml::Value::String("survey".into()));
    rf_settings(&mut sc).insert("follow_vehicle".into(), toml::Value::Table(t));
    let e = err(&sc);
    assert!(e.contains("no drone `zz`"), "{e}");

    // Without a vehicles module before it.
    let mut sc = load();
    sc.modules.retain(|m| m.kind != "vehicles");
    let e = err(&sc);
    assert!(e.contains("needs a `vehicles` module"), "{e}");
}
