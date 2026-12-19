//! Whole-scenario and service tests. Offline: terrain comes from the fixture tiles
//! built into the crate, never from a cache directory.

use std::path::{Path, PathBuf};

use mod_world::TerrainSources;
use sim_services::{TerrainService, VehicleStates};
use simkit::{BuildCtx, Engine, Frame, Registry, Scenario, Shared, SimError};

fn registry() -> Registry {
    let mut reg = Registry::new();
    mod_world::register(&mut reg);
    reg
}

fn scenario_path(file: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../scenarios/platform")
        .join(file)
}

fn run(sc: &Scenario) -> Result<(Vec<Frame>, Engine), SimError> {
    let mut eng = Engine::new(sc, &registry(), None)?;
    let mut frames = Vec::new();
    while let Some(f) = eng.next_frame()? {
        frames.push(f);
    }
    Ok((frames, eng))
}

fn jsonl(frames: &[Frame]) -> String {
    frames
        .iter()
        .map(|f| serde_json::to_string(f).unwrap())
        .collect::<Vec<_>>()
        .join("\n")
}

fn no_null(v: &serde_json::Value, what: &str) {
    match v {
        serde_json::Value::Null => panic!("non-finite number (null) in {what}"),
        serde_json::Value::Array(a) => a.iter().for_each(|x| no_null(x, what)),
        serde_json::Value::Object(o) => o.values().for_each(|x| no_null(x, what)),
        _ => {}
    }
}

fn assert_finite(frames: &[Frame]) {
    for f in frames {
        for e in &f.entities {
            for v in [e.lat, e.lon, e.alt_m, e.heading_deg].into_iter().flatten() {
                assert!(v.is_finite(), "entity {} at {}", e.id, f.t_ms);
            }
            e.props.values().for_each(|v| no_null(v, &e.id));
        }
        for l in &f.links {
            assert!(l.metrics.values().all(|v| v.is_finite()), "link {}", l.id);
            l.props.values().for_each(|v| no_null(v, &l.id));
        }
        for p in &f.panels {
            for r in &p.rows {
                no_null(&r.value, &format!("{} / {}", p.title, r.label));
            }
        }
        assert!(f.series.iter().all(|s| s.value.is_finite()));
        assert!(f.counters.values().all(|v| v.is_finite()));
        for e in &f.events {
            assert!(e.lat.is_none_or(f64::is_finite) && e.lon.is_none_or(f64::is_finite));
        }
    }
}

fn series(frames: &[Frame], key: &str) -> Vec<f64> {
    frames
        .iter()
        .filter_map(|f| f.series.iter().find(|s| s.key == key).map(|s| s.value))
        .collect()
}

fn events(frames: &[Frame]) -> Vec<(u64, String)> {
    frames
        .iter()
        .flat_map(|f| f.events.iter().map(|e| (e.t_ms, e.text.clone())))
        .collect()
}

fn panel_value(f: &Frame, title: &str, label: &str) -> serde_json::Value {
    f.panels
        .iter()
        .find(|p| p.title == title)
        .unwrap_or_else(|| panic!("no panel {title}"))
        .rows
        .iter()
        .find(|r| r.label.starts_with(label))
        .unwrap_or_else(|| panic!("no row {label} in {title}"))
        .value
        .clone()
}

/// Builds one module directly and returns what it put into `Shared`.
fn build_alone(kind: &str, settings: &str) -> Result<Shared, SimError> {
    let sc = Scenario::from_toml_str(
        "[sim]\nid = \"t\"\ntitle = \"t\"\nduration_s = 10\n",
        Path::new("."),
    )?;
    let table: toml::Table = toml::from_str(settings).unwrap();
    let mut shared = Shared::default();
    let reg = registry();
    let info = reg.get(kind).unwrap();
    {
        let mut ctx = BuildCtx {
            sim: &sc.sim,
            start_unix_s: 0,
            scenario_dir: Path::new("."),
            cache_dir: None,
            shared: &mut shared,
        };
        (info.factory)(kind, &table, &mut ctx)?;
    }
    Ok(shared)
}

#[test]
fn registers_three_kinds() {
    let reg = registry();
    let kinds: Vec<&str> = reg.kinds().map(|k| k.kind).collect();
    assert_eq!(kinds, ["build-check", "terrain", "vehicles"]);
}

#[test]
fn world_terrain_scenario() {
    let sc = Scenario::load(&scenario_path("world-terrain.toml")).unwrap();
    let (frames, eng) = run(&sc).unwrap();
    assert_eq!(frames.len(), 60);
    assert_finite(&frames);
    let f = &frames[0];
    assert_eq!(f.entities.len(), 6, "two ends for each of three profiles");
    assert_eq!(f.links.len(), 3);
    assert!(f.links.iter().all(|l| l.kind == "profile"));
    assert_eq!(f.fields.len(), 1);
    assert_eq!(f.fields[0].id, "terrain/elevation");

    // Offline, the fixture tiles answer for the whole box: all real data.
    assert_eq!(
        panel_value(f, "Terrain source", "Real data share"),
        serde_json::json!(100.0)
    );
    let answering = panel_value(f, "Terrain source", "Answering source");
    assert!(
        answering.as_str().unwrap().contains("fixture"),
        "{answering}"
    );
    assert!(
        f.panels
            .iter()
            .filter(|p| p.title.starts_with("Path: "))
            .count()
            == 3
    );

    let grid = eng.field("terrain/elevation").unwrap();
    assert_eq!(grid.values.len(), grid.rows * grid.cols);
    assert!(
        grid.values
            .iter()
            .all(|v| v.is_finite() && *v != grid.nodata)
    );
    // Lake Ontario is about 74 m above sea level; the land north of Ajax rises well
    // above 150 m.
    assert!(grid.min > 60.0 && grid.min < 100.0, "min {}", grid.min);
    assert!(grid.max > 150.0 && grid.max < 400.0, "max {}", grid.max);
    assert!(eng.field("terrain/other").is_none());

    for l in &f.links {
        println!("{}: {:?} {:?}", l.label, l.status, l.metrics);
    }
    println!("grid min {:.1} max {:.1}", grid.min, grid.max);

    let (again, _) = run(&sc).unwrap();
    assert_eq!(jsonl(&frames), jsonl(&again));
    assert_eq!(frames.last().unwrap().state, "finished");
}

#[test]
fn vehicles_demo_scenario() {
    let sc = Scenario::load(&scenario_path("vehicles-demo.toml")).unwrap();
    let (frames, _) = run(&sc).unwrap();
    assert_eq!(frames.len(), 1260);
    assert_finite(&frames);
    for f in &frames {
        let drones: Vec<_> = f.entities.iter().filter(|e| e.kind == "drone").collect();
        assert_eq!(drones.len(), 3, "t = {}", f.t_ms);
        for d in drones {
            // Limits: ground speed stays within the airspeed limit plus the wind.
            let speed = d.props["speed_mps"].as_f64().unwrap();
            let limit = d.props["speed_limit_mps"].as_f64().unwrap();
            assert!(speed <= limit + 8.0, "{} speed {speed} limit {limit}", d.id);
            assert!(d.props["climb_mps"].as_f64().unwrap().abs() <= 6.0);
            assert!(d.props.contains_key("height_above_ground_m"));
            assert!(d.props["fidelity"].as_str().unwrap().len() > 10);
        }
        assert_eq!(
            f.panels
                .iter()
                .filter(|p| p.title.starts_with("Vehicle "))
                .count(),
            3
        );
        assert!(f.panels.iter().any(|p| p.title.starts_with("Build check")));
    }
    // Still air for d1 and d3: the kinematic limit holds exactly.
    assert!(
        series(&frames, "d1/speed_mps")
            .iter()
            .all(|v| *v <= 10.0 + 0.2)
    );
    assert!(
        series(&frames, "d3/speed_mps")
            .iter()
            .all(|v| *v <= 9.0 + 0.2)
    );

    // The battery only goes down, and the cold build is the one that runs out.
    for id in ["d1", "d2", "d3"] {
        let b = series(&frames, &format!("{id}/battery_pct"));
        assert_eq!(b.len(), frames.len());
        assert!(
            b.windows(2).all(|w| w[1] <= w[0] + 1e-9),
            "{id} battery rises"
        );
        assert!(b.iter().all(|v| (0.0..=100.0).contains(v)));
    }
    let warm = *series(&frames, "d2/battery_pct").last().unwrap();
    let cold = *series(&frames, "d3/battery_pct").last().unwrap();
    assert!(cold < warm, "cold {cold} warm {warm}");
    let ev = events(&frames);
    for (t, text) in &ev {
        if !text.contains("reached waypoint") {
            println!("{:>7.1} s  {text}", *t as f64 / 1000.0);
        }
    }
    assert!(
        ev.iter()
            .any(|(_, t)| t.contains("-20 C") && t.contains("descending"))
    );
    assert!(
        ev.iter()
            .any(|(_, t)| t.contains("-20 C") && t.contains("on the ground"))
    );
    assert!(ev.iter().any(|(_, t)| t.contains("battery at 30 %")));
    assert!(
        ev.iter()
            .any(|(_, t)| t.contains("reached waypoint 2 of 4"))
    );
    // After the landing the cold drone sits on the terrain.
    let agl = series(&frames, "d3/height_above_ground_m");
    assert!(agl.last().unwrap().abs() < 2.0, "agl {:?}", agl.last());
    assert!(agl.iter().cloned().fold(f64::MIN, f64::max) > 40.0);

    // Build check: endurance falls as the temperature sweeps down.
    let e = series(&frames, "build-check/endurance_expected_min");
    let lo = series(&frames, "build-check/endurance_low_min");
    let hi = series(&frames, "build-check/endurance_high_min");
    assert!(e.first().unwrap() > e.last().unwrap());
    assert!(
        lo.iter()
            .zip(&e)
            .zip(&hi)
            .all(|((l, e), h)| l <= e && e <= h)
    );
    println!(
        "build-check endurance min: +20 C {:.1}, -30 C {:.1} (low {:.1}, high {:.1}); d2 {warm:.1} %, d3 {cold:.1} %",
        e[0],
        e.last().unwrap(),
        lo.last().unwrap(),
        hi.last().unwrap()
    );
    let last = frames.last().unwrap();
    for p in last
        .panels
        .iter()
        .filter(|p| p.title.starts_with("Vehicle "))
    {
        println!("{}", serde_json::to_string(p).unwrap());
    }
}

#[test]
fn vehicles_demo_is_deterministic() {
    let mut sc = Scenario::load(&scenario_path("vehicles-demo.toml")).unwrap();
    sc.sim.duration_s = 240.0;
    let (a, _) = run(&sc).unwrap();
    let (b, _) = run(&sc).unwrap();
    assert_eq!(a.len(), 240);
    assert_eq!(jsonl(&a), jsonl(&b));
}

#[test]
fn terrain_service_is_real_on_fixture_and_labelled_elsewhere() {
    let shared = build_alone("terrain", "fallback = \"synthetic\"").unwrap();
    let service = shared.get::<TerrainService>().expect("terrain service");
    let sources = shared.get::<TerrainSources>().expect("terrain sources");

    // Ajax: covered by the committed fixture tiles. Compare with the terrain crate's
    // own reader on the same files.
    let reference = terrain::TerrariumCache::new(
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../terrain/tests/fixtures/terrarium"),
        11,
    );
    for (lat, lon) in [
        (43.85, -79.03),
        (43.90, -79.06),
        (43.75, -79.00),
        (43.83, -78.95),
    ] {
        let h = service.elevation.elevation_m(lat, lon).unwrap();
        let want = terrain::Elevation::elevation_m(&reference, lat, lon).unwrap();
        assert!((h - want).abs() < 1e-6, "{lat},{lon}: {h} vs {want}");
        let at = sources.source_at(lat, lon).unwrap();
        assert!(at.real && at.label.contains("fixture"), "{at:?}");
    }
    let town = service.elevation.elevation_m(43.85, -79.03).unwrap();
    assert!((70.0..140.0).contains(&town), "Ajax elevation {town}");
    assert!(service.source.contains("fixture"));
    assert!(service.source.contains("100 %"));

    // Ottawa: no tiles, so the labelled synthetic fill answers.
    let at = sources.source_at(45.42, -75.69).unwrap();
    assert!(!at.real && at.label.contains("synthetic") && at.label.contains("NOT real"));
    assert!(!sources.is_real_at(45.42, -75.69));
    assert!(service.elevation.elevation_m(45.42, -75.69).is_some());

    // Flat fill, and a box away from the fixture: the panel must say 0 % real.
    let shared = build_alone(
        "terrain",
        "fallback = \"flat\"\nflat_height_m = 12.0\nbox = { south = 45.3, west = -75.8, north = 45.5, east = -75.6 }",
    )
    .unwrap();
    let service = shared.get::<TerrainService>().unwrap();
    assert_eq!(service.elevation.elevation_m(45.42, -75.69), Some(12.0));
    assert!(service.source.contains("flat") && service.source.contains("NOT real"));
    assert!(
        service.source.contains("real data for 0 %"),
        "{}",
        service.source
    );

    // No fill at all: no data away from the tiles.
    let shared = build_alone("terrain", "fallback = \"none\"").unwrap();
    let service = shared.get::<TerrainService>().unwrap();
    assert!(service.elevation.elevation_m(45.42, -75.69).is_none());
    assert!(service.elevation.elevation_m(43.85, -79.03).is_some());
}

#[test]
fn terrain_degrades_when_cache_is_absent_and_rejects_bad_settings() {
    let shared = build_alone(
        "terrain",
        "terrarium_dir = \"no-such-cache-dir\"\nfallback = \"synthetic\"",
    )
    .unwrap();
    assert!(
        shared
            .get::<TerrainService>()
            .unwrap()
            .source
            .contains("fixture")
    );

    let err = |s: &str| build_alone("terrain", s).err().unwrap().to_string();
    assert!(err("geotiff = [\"missing.tif\"]").contains("missing.tif"));
    assert!(err("colour = 3").contains("bad settings"));
    assert!(
        err("box = { south = 44.0, west = -79.0, north = 43.0, east = -78.0 }").contains("box")
    );
    assert!(
        err("[[profile]]\nid = \"p\"\nfreq_hz = 0.0\nfrom = { lat = 43.8, lon = -79.0 }\nto = { lat = 43.9, lon = -79.0 }")
            .contains("freq_hz")
    );
}

#[test]
fn geotiff_layer_comes_first() {
    let tif =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../terrain/tests/fixtures/plane_tiled_f32.tif");
    let shared = build_alone(
        "terrain",
        &format!(
            "geotiff = [{:?}]\nfallback = \"none\"",
            tif.to_str().unwrap()
        ),
    )
    .unwrap();
    let sources = shared.get::<TerrainSources>().unwrap();
    assert!(sources.labels()[0].starts_with("GeoTIFF plane_tiled_f32.tif"));
    let dem = terrain::GeoTiffDem::open(&tif).unwrap();
    let (s, w, n, e) = dem.bounds();
    let (lat, lon) = ((s + n) / 2.0, (w + e) / 2.0);
    let at = sources.source_at(lat, lon).unwrap();
    assert!(at.label.starts_with("GeoTIFF") && at.real);
    assert_eq!(
        Some(at.elevation_m),
        terrain::Elevation::elevation_m(&dem, lat, lon)
    );
}

const HOVER: &str = r#"
[sim]
id = "cold"
title = "Cold"
duration_s = 600
dt_ms = 500
frame_ms = 5000

[[module]]
kind = "terrain"

[[module]]
kind = "vehicles"
land_at_pct = 5.0

[[module.vehicle]]
id = "h"
build = "reference"
temperature_c = TEMP
initial_battery_pct = 40.0
origin = { lat = 43.85, lon = -79.03 }
waypoints = [{ east_m = 0.0, north_m = 0.0, up_m = 30.0 }]
"#;

/// Seconds until the forced battery landing starts, and battery percent at 60 s.
fn hover_endurance(temp: &str, backend: &str) -> (f64, f64) {
    let text = HOVER.replace("TEMP", temp).replace(
        "id = \"h\"",
        &format!("id = \"h\"\nbackend = \"{backend}\""),
    );
    let sc = Scenario::from_toml_str(&text, Path::new(".")).unwrap();
    let (frames, _) = run(&sc).unwrap();
    assert_finite(&frames);
    let landing = events(&frames)
        .into_iter()
        .find(|(_, t)| t.contains("descending"))
        .map(|(t, _)| t as f64 / 1000.0)
        .expect("battery landing within the run");
    let pct = series(&frames, "h/battery_pct")[11];
    (landing, pct)
}

#[test]
fn colder_air_gives_shorter_endurance() {
    for backend in ["kinematic", "point-mass"] {
        let (warm_s, warm_pct) = hover_endurance("20.0", backend);
        let (cool_s, _) = hover_endurance("0.0", backend);
        let (cold_s, cold_pct) = hover_endurance("-20.0", backend);
        println!(
            "{backend}: landing after {warm_s:.0} s at +20 C, {cool_s:.0} s at 0 C, {cold_s:.0} s at -20 C"
        );
        assert!(
            warm_s > cool_s && cool_s > cold_s,
            "{warm_s} {cool_s} {cold_s}"
        );
        assert!(cold_s < 0.8 * warm_s);
        assert!(cold_pct < warm_pct);
    }
}

#[cfg(not(feature = "mavlink"))]
#[test]
fn mavlink_without_the_feature_is_a_clear_error() {
    let err = build_alone(
        "vehicles",
        "[[vehicle]]\nid = \"px4\"\nbackend = \"mavlink\"\norigin = { lat = 43.85, lon = -79.03 }",
    )
    .err()
    .unwrap()
    .to_string();
    assert!(err.contains("px4"), "{err}");
    assert!(err.contains("built without MAVLink support"), "{err}");
    assert!(err.contains("--features mod-world/mavlink"), "{err}");
}

#[test]
fn vehicles_reject_bad_settings() {
    let err = |s: &str| build_alone("vehicles", s).err().unwrap().to_string();
    let origin = "origin = { lat = 43.85, lon = -79.03 }";
    assert!(err("").contains("no vehicles"));
    assert!(
        err(&format!(
            "[[vehicle]]\nid = \"a\"\nbackend = \"rocket\"\n{origin}"
        ))
        .contains("unknown backend")
    );
    assert!(
        err(&format!(
            "[[vehicle]]\nid = \"a\"\n{origin}\nwaypoints = [{{ east_m = 1.0 }}]"
        ))
        .contains("waypoint 1")
    );
    assert!(
        err(&format!(
            "[[vehicle]]\nid = \"a\"\n{origin}\n[[vehicle]]\nid = \"a\"\n{origin}"
        ))
        .contains("used twice")
    );
    assert!(
        err(&format!(
            "[[vehicle]]\nid = \"a\"\n{origin}\nbuild = \"no-such-build.toml\""
        ))
        .contains("no-such-build.toml")
    );
    assert!(
        err(&format!(
            "[[vehicle]]\nid = \"a\"\n{origin}\ntemperature_c = -5.0"
        ))
        .contains("drone build")
    );
    assert!(
        err(&format!(
            "[[vehicle]]\nid = \"a\"\n{origin}\ncruise_speed_mps = -1.0"
        ))
        .contains("cruise_speed_mps")
    );
    assert!(err(&format!("[[vehicle]]\nid = \"a\"\n{origin}\nwings = 2")).contains("bad settings"));
    assert!(build_alone("build-check", "axis = \"colour\"").is_err());
    assert!(
        build_alone("build-check", "build = \"nope.toml\"")
            .err()
            .unwrap()
            .to_string()
            .contains("nope.toml")
    );
}

/// A waypoint at infinity (or very far away) used to send the terrain check along the
/// mission into an endless loop. It is now refused before that check runs.
#[test]
fn far_or_infinite_waypoints_are_refused_quickly_with_terrain() {
    for east in ["inf", "-inf", "nan", "1e12"] {
        let text = format!(
            "[sim]\nid = \"t\"\ntitle = \"t\"\nduration_s = 10\n\n[[module]]\nkind = \"terrain\"\n\n\
             [[module]]\nkind = \"vehicles\"\n[[module.vehicle]]\nid = \"a\"\n\
             origin = {{ lat = 43.85, lon = -79.03 }}\n\
             waypoints = [{{ east_m = {east}, north_m = 0.0, up_m = 30.0 }}]\n"
        );
        let sc = Scenario::from_toml_str(&text, Path::new(".")).unwrap();
        let started = std::time::Instant::now();
        let e = Engine::new(&sc, &registry(), None)
            .err()
            .expect(east)
            .to_string();
        assert!(e.contains("waypoint 1"), "{east}: {e}");
        assert!(started.elapsed().as_secs() < 5, "{east}");
    }
    let geo = "[[vehicle]]\nid = \"a\"\norigin = { lat = 43.85, lon = -79.03 }\n\
               waypoints = [{ lat = 43.86, lon = -79.03, alt_m = nan }]";
    assert!(
        build_alone("vehicles", geo)
            .err()
            .unwrap()
            .to_string()
            .contains("waypoint 1")
    );
}

#[test]
fn vehicle_states_are_shared_without_terrain() {
    let shared = build_alone(
        "vehicles",
        "[[vehicle]]\nid = \"a\"\norigin = { lat = 43.85, lon = -79.03, alt_m = 95.0 }\nwaypoints = [{ east_m = 50.0, north_m = 0.0, up_m = 20.0 }]",
    )
    .unwrap();
    let states = shared.get::<VehicleStates>().unwrap();
    let a = &states.by_id["a"];
    assert!(a.position_valid && (a.alt_msl_m - 95.0).abs() < 1e-9);
}

const LOW_PASS: &str = r#"
[sim]
id = "low"
title = "Low"
duration_s = 400
dt_ms = 200
frame_ms = 2000

[[module]]
kind = "terrain"

[[module]]
kind = "vehicles"
clearance_warn_m = 25.0

# Starts at the lake shore and flies north at a fixed altitude while the land rises.
[[module.vehicle]]
id = "low"
origin = { lat = 43.82, lon = -79.03 }
cruise_speed_mps = 15.0
max_speed_mps = 15.0
waypoints = [
  { east_m = 0.0, north_m = 0.0, up_m = 30.0 },
  { east_m = 0.0, north_m = 5000.0, up_m = 30.0 },
]
"#;

#[test]
fn mission_below_clearance_warns_at_start_and_in_flight() {
    let sc = Scenario::from_toml_str(LOW_PASS, Path::new(".")).unwrap();
    let (frames, _) = run(&sc).unwrap();
    assert_finite(&frames);
    let first = &frames[0];
    let plan = first
        .events
        .iter()
        .find(|e| e.kind == "terrain-clearance" && e.t_ms == 0)
        .expect("plan warning at t = 0");
    assert!(plan.text.contains("planned mission"), "{}", plan.text);
    println!("{}", plan.text);
    let flight: Vec<_> = frames
        .iter()
        .flat_map(|f| &f.events)
        .filter(|e| e.kind == "terrain-clearance" && e.t_ms > 0)
        .collect();
    assert!(!flight.is_empty(), "in-flight clearance warning");
    println!("{} s: {}", flight[0].t_ms / 1000, flight[0].text);
    let agl = series(&frames, "low/height_above_ground_m");
    let min = agl.iter().cloned().fold(f64::MAX, f64::min);
    assert!(min < 25.0, "lowest height above ground {min}");
    let warned = frames.iter().any(|f| {
        f.entities
            .iter()
            .any(|e| e.id == "low" && e.status != simkit::Status::Good)
    });
    assert!(warned);
}

#[cfg(feature = "mavlink")]
#[test]
fn mavlink_vehicle_builds_and_waits_for_telemetry() {
    // Binds a local UDP port and only listens; nothing is sent to it in this test.
    let shared = build_alone(
        "vehicles",
        "[[vehicle]]\nid = \"px4\"\nbackend = \"mavlink\"\nmavlink_bind = \"127.0.0.1:0\"\norigin = { lat = 43.85, lon = -79.03 }",
    )
    .unwrap();
    let states = shared.get::<VehicleStates>().unwrap();
    assert!(!states.by_id["px4"].position_valid);
}

/// Manual check against a real tile cache:
/// `SIM_CACHE_DIR=~/sim-cache cargo test -p mod-world -- --ignored --nocapture`.
#[test]
#[ignore = "needs a terrain tile cache; set SIM_CACHE_DIR"]
fn world_terrain_with_a_real_cache() {
    let Some(dir) = std::env::var_os("SIM_CACHE_DIR") else {
        return;
    };
    let sc = Scenario::load(&scenario_path("world-terrain.toml")).unwrap();
    let mut eng = Engine::new(&sc, &registry(), Some(Path::new(&dir))).unwrap();
    let f = eng.next_frame().unwrap().unwrap();
    let p = f
        .panels
        .iter()
        .find(|p| p.title == "Terrain source")
        .unwrap();
    println!("{}", serde_json::to_string_pretty(p).unwrap());
    assert!(
        panel_value(&f, "Terrain source", "Answering source")
            .as_str()
            .unwrap()
            .contains("tile cache")
    );
}
