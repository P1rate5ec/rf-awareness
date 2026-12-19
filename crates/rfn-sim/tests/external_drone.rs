//! A drone driven from outside the scenario (`Simulator::set_drone_state`), as the
//! simulation platform does when an RF drone follows a vehicle of the `vehicles` module.

use std::path::PathBuf;

use rfn_sim::{ExternalDroneState, Scenario, Simulator, VecSink};
use rfn_types::Event;

fn two_drones() -> Scenario {
    let p = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../scenarios/two-drones.toml");
    Scenario::load(p).expect("scenario loads")
}

fn lat_lon(p: &rfn_types::GeoPoint) -> (f64, f64) {
    (f64::from(p.lat_e7) / 1e7, f64::from(p.lon_e7) / 1e7)
}

#[test]
fn supplied_state_replaces_the_waypoints() {
    let sc = two_drones();
    let mut sim = Simulator::new(&sc).unwrap();
    assert_eq!(sim.drone_ids(), vec!["d1".to_owned(), "d2".to_owned()]);
    let o = sim.origin();
    let (lat, lon) = (o.lat + 0.001, o.lon - 0.002);
    let mut sink = VecSink::default();
    for i in 0..300 {
        let t_s = i as f64 * 0.1;
        assert!(sim.set_drone_state(
            "d1",
            ExternalDroneState {
                t_s,
                lat,
                lon,
                alt_msl_m: o.alt_m + 80.0,
                vel_enu_mps: [0.0; 3],
                airborne: true,
            },
        ));
        sim.step(&mut sink);
    }
    let d1 = &sim.drone_truth()[0];
    let (tl, tn) = lat_lon(&d1.position);
    assert!((tl - lat).abs() < 1e-6 && (tn - lon).abs() < 1e-6);
    assert_eq!(
        d1.position.alt_dm,
        Some(((o.alt_m + 80.0) * 10.0).round() as i32)
    );

    // Remote ID reports carry the supplied position (1.5 m GNSS noise).
    let rid: Vec<_> = sink
        .events
        .iter()
        .filter_map(|e| match &e.event {
            Event::RidObservation(r) if r.uas_id.as_str() == "SIMRID0000000000001" => r.ua_position,
            _ => None,
        })
        .collect();
    assert!(rid.len() > 10, "Remote ID heard: {}", rid.len());
    for p in &rid {
        let (pl, pn) = lat_lon(p);
        assert!((pl - lat).abs() < 1e-4 && (pn - lon).abs() < 1e-4);
    }

    // Unknown ids and non-finite values are refused; clearing returns to the path.
    let bad = ExternalDroneState {
        t_s: 0.0,
        lat: f64::NAN,
        lon,
        alt_msl_m: 0.0,
        vel_enu_mps: [0.0; 3],
        airborne: true,
    };
    assert!(!sim.set_drone_state("d1", bad));
    assert!(!sim.set_drone_state("nope", ExternalDroneState { lat, ..bad }));
    assert!(sim.clear_drone_state("d1"));
    assert!(!sim.clear_drone_state("nope"));
}

#[test]
fn not_airborne_silences_the_drone_and_untouched_runs_are_unchanged() {
    let sc = two_drones();
    let mut plain = Simulator::new(&sc).unwrap();
    let mut a = VecSink::default();
    plain.run(&mut a);

    let mut off = Simulator::new(&sc).unwrap();
    let o = off.origin();
    let mut b = VecSink::default();
    while !off.is_finished() {
        off.set_drone_state(
            "d1",
            ExternalDroneState {
                t_s: off.now_ms() as f64 / 1000.0,
                lat: o.lat,
                lon: o.lon,
                alt_msl_m: o.alt_m,
                vel_enu_mps: [0.0; 3],
                airborne: false,
            },
        );
        off.step(&mut b);
    }
    let rid_d1 = |s: &VecSink| {
        s.events
            .iter()
            .filter(|e| {
                matches!(&e.event, Event::RidObservation(r) if r.uas_id.as_str() == "SIMRID0000000000001")
            })
            .count()
    };
    assert!(rid_d1(&a) > 0);
    assert_eq!(rid_d1(&b), 0);

    // A second plain run is byte-identical: the new seam changes nothing unless used.
    let mut again = Simulator::new(&sc).unwrap();
    let mut c = VecSink::default();
    again.run(&mut c);
    assert_eq!(a.stream_hash(), c.stream_hash());
}
