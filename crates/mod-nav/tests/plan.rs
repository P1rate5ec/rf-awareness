//! Planner and module tests: the route avoids no-fly zones, stays above the minimum
//! height over terrain, and bad input is an error, never a panic.

use std::path::Path;

use mod_nav::{LatLon, NoFlyZone, PlanConfig, PlanError, Route, plan_route};
use sim_services::Elevation;
use simkit::{Engine, Registry, Scenario, Status};
use vehicle::{GeoPoint, LocalFrame};

const LAT0: f64 = 43.85;
const LON0: f64 = -79.03;

/// Base 100 m with a smooth Gaussian hill `peak_m` high, `sigma_m` wide, centred
/// `east_m`/`north_m` from (LAT0, LON0).
struct Hill {
    frame: LocalFrame,
    east_m: f64,
    north_m: f64,
    peak_m: f64,
    sigma_m: f64,
}

impl Hill {
    fn new(east_m: f64, north_m: f64, peak_m: f64, sigma_m: f64) -> Self {
        Self {
            frame: frame(),
            east_m,
            north_m,
            peak_m,
            sigma_m,
        }
    }
}

impl Elevation for Hill {
    fn elevation_m(&self, lat: f64, lon: f64) -> Option<f64> {
        let p = self.frame.to_enu(&GeoPoint {
            lat_deg: lat,
            lon_deg: lon,
            alt_msl_m: 0.0,
        });
        let d2 = (p[0] - self.east_m).powi(2) + (p[1] - self.north_m).powi(2);
        Some(100.0 + self.peak_m * (-d2 / (2.0 * self.sigma_m * self.sigma_m)).exp())
    }
}

struct NoData;

impl Elevation for NoData {
    fn elevation_m(&self, _lat: f64, _lon: f64) -> Option<f64> {
        None
    }
}

fn frame() -> LocalFrame {
    LocalFrame::new(GeoPoint {
        lat_deg: LAT0,
        lon_deg: LON0,
        alt_msl_m: 0.0,
    })
}

/// Position `east_m`, `north_m` from (LAT0, LON0).
fn at(east_m: f64, north_m: f64) -> LatLon {
    let g = frame().to_geo([east_m, north_m, 0.0]);
    LatLon::new(g.lat_deg, g.lon_deg)
}

fn xy(ll: LatLon) -> (f64, f64) {
    let p = frame().to_enu(&GeoPoint {
        lat_deg: ll.lat,
        lon_deg: ll.lon,
        alt_msl_m: 0.0,
    });
    (p[0], p[1])
}

/// A rectangle given in local metres.
fn rect_zone(id: &str, w: f64, s: f64, e: f64, n: f64) -> NoFlyZone {
    NoFlyZone {
        id: id.into(),
        name: id.into(),
        polygon: vec![at(w, s), at(e, s), at(e, n), at(w, n)],
    }
}

/// Every horizontal point of the route at `step_m` spacing, in local metres.
fn samples(route: &Route, step_m: f64) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for w in route.waypoints.windows(2) {
        let (a, b) = (
            xy(LatLon::new(w[0].lat, w[0].lon)),
            xy(LatLon::new(w[1].lat, w[1].lon)),
        );
        let l = (b.0 - a.0).hypot(b.1 - a.1);
        let n = ((l / step_m).ceil() as usize).max(1);
        for k in 0..=n {
            let t = k as f64 / n as f64;
            out.push((a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t));
        }
    }
    out
}

/// Distance from a point to an axis-aligned rectangle (0 inside).
fn rect_dist(p: (f64, f64), w: f64, s: f64, e: f64, n: f64) -> f64 {
    let dx = (w - p.0).max(0.0).max(p.0 - e);
    let dy = (s - p.1).max(0.0).max(p.1 - n);
    dx.hypot(dy)
}

#[test]
fn route_avoids_no_fly_zone() {
    let terrain = Hill::new(0.0, 0.0, 0.0, 1.0);
    let cfg = PlanConfig::default();
    let from = at(-1500.0, 0.0);
    let to = at(1500.0, 0.0);
    // A wall across the straight line, open to the north.
    let (w, s, e, n) = (-150.0, -900.0, 150.0, 300.0);
    let zones = vec![rect_zone("wall", w, s, e, n)];
    let route = plan_route(&terrain, &cfg, from, to, &zones).unwrap();
    assert!(route.warnings.is_empty(), "{:?}", route.warnings);
    // Longer than the straight 3000 m, and goes round the north end.
    assert!(route.horizontal_m > 3050.0, "{}", route.horizontal_m);
    let pts = samples(&route, 2.0);
    let closest = pts
        .iter()
        .map(|&p| rect_dist(p, w, s, e, n))
        .fold(f64::INFINITY, f64::min);
    assert!(
        closest >= cfg.buffer_m - 0.5,
        "came within {closest:.1} m of the zone"
    );
    assert!(
        pts.iter().any(|p| p.1 > n),
        "did not pass north of the wall"
    );
    // Without the zone the route is (nearly) straight.
    let direct = plan_route(&terrain, &cfg, from, to, &[]).unwrap();
    assert!(direct.horizontal_m < 3001.0, "{}", direct.horizontal_m);
    // Same input, same route.
    assert_eq!(plan_route(&terrain, &cfg, from, to, &zones).unwrap(), route);
}

#[test]
fn stays_above_min_agl_over_terrain() {
    // A 150 m hill on the straight line; climbing costs nothing, so the route goes over.
    let terrain = Hill::new(0.0, 0.0, 150.0, 300.0);
    let cfg = PlanConfig {
        min_agl_m: 40.0,
        cruise_agl_m: 50.0,
        altitude_weight: 0.0,
        ..PlanConfig::default()
    };
    let from = at(-2000.0, 0.0);
    let to = at(2000.0, 0.0);
    let route = plan_route(&terrain, &cfg, from, to, &[]).unwrap();
    assert!(route.horizontal_m < 4001.0, "{}", route.horizontal_m);
    assert!(route.max_alt_msl_m >= 100.0 + 150.0 + 40.0 - 1e-6);
    // Independent check at 1 m along every airborne leg.
    let (min_agl, _) = route.sampled_min_agl(&terrain, 1.0).unwrap();
    assert!(min_agl >= cfg.min_agl_m - 0.5, "lowest {min_agl:.2} m");
    assert!(route.min_agl_m >= cfg.min_agl_m - 0.5);
    for w in route.airborne() {
        assert!(w.agl_m <= cfg.max_agl_m + 1e-6, "{w:?}");
        assert!(w.agl_m >= cfg.min_agl_m - 1e-6, "{w:?}");
    }
    // Starts and ends on the ground.
    assert_eq!(route.waypoints[0].agl_m, 0.0);
    assert_eq!(route.waypoints.last().unwrap().agl_m, 0.0);
    // Climbs no steeper than allowed between airborne waypoints.
    for w in route.airborne().windows(2) {
        let d = w[1].along_m - w[0].along_m;
        let dz = w[1].alt_msl_m - w[0].alt_msl_m;
        assert!(
            dz <= cfg.climb_gradient * d + 1e-6,
            "too steep: {dz} m over {d} m"
        );
        assert!(-dz <= cfg.descent_gradient * d + 1e-6);
    }

    // With a ceiling below hilltop + min_agl the route goes round the hill instead.
    let capped = PlanConfig {
        max_alt_msl_m: Some(220.0),
        ..cfg
    };
    let round = plan_route(&terrain, &capped, from, to, &[]).unwrap();
    assert!(
        round.max_alt_msl_m <= 220.0 + 1e-6,
        "{}",
        round.max_alt_msl_m
    );
    let (min_agl, _) = round.sampled_min_agl(&terrain, 1.0).unwrap();
    assert!(min_agl >= cfg.min_agl_m - 0.5, "lowest {min_agl:.2} m");
    assert!(round.horizontal_m > route.horizontal_m);
}

#[test]
fn bad_input_is_an_error_not_a_panic() {
    let terrain = Hill::new(0.0, 0.0, 50.0, 200.0);
    let cfg = PlanConfig::default();
    let from = at(-1000.0, 0.0);
    let to = at(1000.0, 0.0);
    let zone = rect_zone("z", -100.0, -100.0, 100.0, 100.0);

    let invalid = |r: Result<Route, PlanError>| {
        assert!(matches!(r, Err(PlanError::Invalid(_))), "{r:?}");
    };
    invalid(plan_route(
        &terrain,
        &cfg,
        LatLon::new(f64::NAN, 0.0),
        to,
        &[],
    ));
    invalid(plan_route(
        &terrain,
        &cfg,
        from,
        LatLon::new(0.0, 200.0),
        &[],
    ));
    invalid(plan_route(&terrain, &cfg, from, from, &[]));
    invalid(plan_route(&terrain, &cfg, from, at(200_000.0, 0.0), &[]));
    let two_points = NoFlyZone {
        polygon: vec![at(0.0, 0.0), at(10.0, 0.0)],
        ..zone.clone()
    };
    invalid(plan_route(&terrain, &cfg, from, to, &[two_points]));
    let bad_vertex = NoFlyZone {
        polygon: vec![at(0.0, 0.0), at(10.0, 0.0), LatLon::new(f64::INFINITY, 0.0)],
        ..zone.clone()
    };
    invalid(plan_route(&terrain, &cfg, from, to, &[bad_vertex]));
    for bad in [
        PlanConfig { grid_m: 0.0, ..cfg },
        PlanConfig {
            min_agl_m: f64::NAN,
            ..cfg
        },
        PlanConfig {
            cruise_agl_m: 500.0,
            ..cfg
        },
        PlanConfig {
            max_alt_msl_m: Some(f64::INFINITY),
            ..cfg
        },
        PlanConfig {
            climb_gradient: -1.0,
            ..cfg
        },
        PlanConfig {
            max_expansions: 0,
            ..cfg
        },
    ] {
        invalid(plan_route(&terrain, &bad, from, to, &[]));
    }

    // Endpoint inside or too close to a zone.
    assert!(matches!(
        plan_route(
            &terrain,
            &cfg,
            at(0.0, 0.0),
            to,
            std::slice::from_ref(&zone)
        ),
        Err(PlanError::InsideNoFly { .. })
    ));
    assert!(matches!(
        plan_route(
            &terrain,
            &cfg,
            at(0.0, 110.0),
            to,
            std::slice::from_ref(&zone)
        ),
        Err(PlanError::NearNoFly { .. })
    ));
    // No terrain, terrain too high for the ceiling, too big an area, cut off.
    assert!(matches!(
        plan_route(&NoData, &cfg, from, to, &[]),
        Err(PlanError::NoTerrain { .. })
    ));
    let low = PlanConfig {
        max_alt_msl_m: Some(110.0),
        ..cfg
    };
    assert!(matches!(
        plan_route(&terrain, &low, from, to, &[]),
        Err(PlanError::TooHigh { .. })
    ));
    let small = PlanConfig {
        max_cells: 100,
        ..cfg
    };
    assert!(matches!(
        plan_route(&terrain, &small, from, to, &[]),
        Err(PlanError::AreaTooLarge { .. })
    ));
    let wall = rect_zone("wall", -50.0, -5000.0, 50.0, 5000.0);
    let r = plan_route(&terrain, &cfg, from, to, &[wall]);
    match r {
        Err(PlanError::NoRoute(m)) => assert!(m.contains("wall"), "{m}"),
        other => panic!("{other:?}"),
    }
    let tight = PlanConfig {
        max_expansions: 5,
        ..cfg
    };
    assert!(matches!(
        plan_route(&terrain, &tight, from, to, &[]),
        Err(PlanError::NoRoute(_))
    ));
}

const SCENARIO: &str = r#"
[sim]
id = "nav-test"
title = "Nav test"
duration_s = 600
dt_ms = 500
frame_ms = 5000

[[module]]
kind = "route-planner"
name = "nav"
flat_ground_m = 80.0
min_agl_m = 30.0
cruise_agl_m = 50.0
cruise_speed_mps = 12.0

[[module.no_fly]]
id = "box"
name = "Test box"
points = [[43.8455, -79.0330], [43.8455, -79.0270], [43.8545, -79.0270], [43.8545, -79.0330]]

[[module.route]]
id = "r1"
label = "West to east"
from = { lat = 43.8500, lon = -79.0450, label = "west pad" }
to = { lat = 43.8500, lon = -79.0150, label = "east pad" }
"#;

fn registry() -> Registry {
    let mut reg = Registry::new();
    mod_nav::register(&mut reg);
    reg
}

#[test]
fn module_plans_flies_and_draws_the_route() {
    let sc = Scenario::from_toml_str(SCENARIO, Path::new(".")).unwrap();
    let mut eng = Engine::new(&sc, &registry(), None).unwrap();
    let zone_ring = (
        xy(LatLon::new(43.8455, -79.0330)),
        xy(LatLon::new(43.8545, -79.0270)),
    );
    let mut frames = 0;
    let mut first = None;
    let mut last = None;
    while let Some(f) = eng.next_frame().unwrap() {
        frames += 1;
        let d = f.entities.iter().find(|e| e.id == "r1").expect("drone");
        let p = xy(LatLon::new(d.lat.unwrap(), d.lon.unwrap()));
        let dz = rect_dist(
            p,
            zone_ring.0.0,
            zone_ring.0.1,
            zone_ring.1.0,
            zone_ring.1.1,
        );
        assert!(dz > 5.0, "drone within {dz:.1} m of the zone at {}", f.t_ms);
        if first.is_none() {
            first = Some(f.clone());
        }
        last = Some(f);
    }
    assert!(frames > 10);
    let first = first.unwrap();
    assert!(first.entities.iter().any(|e| e.kind == "waypoint"));
    assert!(first.links.iter().any(|l| l.kind == "route"));
    assert_eq!(first.links.iter().filter(|l| l.kind == "no-fly").count(), 4);
    assert!(first.events.iter().any(|e| e.kind == "route-planned"));
    let wp0 = first
        .entities
        .iter()
        .find(|e| e.id == "nav/r1/wp0")
        .unwrap();
    assert_eq!(wp0.props["geometry"]["type"], "LineString");
    // Every link joins entities of the same frame.
    for l in &first.links {
        assert!(first.entities.iter().any(|e| e.id == l.from), "{}", l.from);
        assert!(first.entities.iter().any(|e| e.id == l.to), "{}", l.to);
    }
    let last = last.unwrap();
    let d = last.entities.iter().find(|e| e.id == "r1").unwrap();
    assert_eq!(d.props["mode"], "landed", "{:?}", d.props);
    assert_eq!(d.status, Status::Off);
    let panel = last
        .panels
        .iter()
        .find(|p| p.title == "Route West to east")
        .unwrap();
    let flown = panel
        .rows
        .iter()
        .find(|r| r.label == "Lowest flown above terrain")
        .unwrap();
    assert!(flown.value.as_f64().unwrap() >= 29.0, "{:?}", flown.value);
}

#[test]
fn bad_module_settings_are_errors() {
    for (from, to) in [
        ("min_agl_m = 30.0", "min_agl_m = nan"),
        ("min_agl_m = 30.0", "min_agl_m = -1.0"),
        ("min_agl_m = 30.0", "min_agl_m = 30.0\ngrid_m = 0.0"),
        ("min_agl_m = 30.0", "min_agl_m = 30.0\nmax_cells = -1"),
        ("min_agl_m = 30.0", "min_agl_m = 30.0\nbogus = 1"),
        ("cruise_speed_mps = 12.0", "cruise_speed_mps = inf"),
        ("cruise_speed_mps = 12.0", "cruise_speed_mps = 0"),
        ("flat_ground_m = 80.0", "flat_ground_m = nan"),
        (
            "lat = 43.8500, lon = -79.0450",
            "lat = 95.0, lon = -79.0450",
        ),
        ("[43.8455, -79.0330], [43.8455, -79.0270], ", ""),
        ("id = \"r1\"", "id = \"\""),
    ] {
        let text = SCENARIO.replace(from, to);
        assert_ne!(text, SCENARIO, "{from}");
        let sc = Scenario::from_toml_str(&text, Path::new(".")).unwrap();
        assert!(
            Engine::new(&sc, &registry(), None).is_err(),
            "accepted {to}"
        );
    }
    // A route that cannot be planned is reported, not fatal.
    let text = SCENARIO.replace(
        "lat = 43.8500, lon = -79.0150",
        "lat = 43.8500, lon = -79.0300",
    );
    let sc = Scenario::from_toml_str(&text, Path::new(".")).unwrap();
    let mut eng = Engine::new(&sc, &registry(), None).unwrap();
    let f = eng.next_frame().unwrap().unwrap();
    assert!(
        f.events
            .iter()
            .any(|e| e.kind == "route-failed" && e.text.contains("inside no-fly zone"))
    );
    assert!(!f.entities.iter().any(|e| e.kind == "drone"));
}

/// The shipped scenario plans both routes over the terrain module's elevation, and
/// both drones land with the planned clearance kept.
#[test]
fn shipped_scenario_plans_and_flies_both_routes() {
    let path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios/platform/route-plan.toml");
    let sc = Scenario::load(&path).unwrap();
    let mut reg = registry();
    mod_world::register(&mut reg);
    let mut eng = Engine::new(&sc, &reg, None).unwrap();
    let mut last = None;
    let mut planned = 0;
    while let Some(f) = eng.next_frame().unwrap() {
        planned += f
            .events
            .iter()
            .filter(|e| e.kind == "route-planned")
            .count();
        assert!(
            !f.events.iter().any(|e| e.kind == "route-failed"),
            "{:?}",
            f.events
        );
        last = Some(f);
    }
    assert_eq!(planned, 2);
    let last = last.unwrap();
    for id in ["nav1", "nav2"] {
        let d = last.entities.iter().find(|e| e.id == id).unwrap();
        assert_eq!(d.props["mode"], "landed", "{id}: {:?}", d.props);
    }
    for p in last.panels.iter().filter(|p| p.title.starts_with("Route ")) {
        let row = |label: &str| {
            p.rows
                .iter()
                .find(|r| r.label == label)
                .and_then(|r| r.value.as_f64())
                .unwrap_or_else(|| panic!("{}: no {label}", p.title))
        };
        assert!(row("Lowest above terrain") >= 29.0, "{}", p.title);
        assert!(row("Lowest flown above terrain") >= 25.0, "{}", p.title);
        assert!(!p.rows.iter().any(|r| r.label == "Warning"), "{:?}", p.rows);
    }
}
