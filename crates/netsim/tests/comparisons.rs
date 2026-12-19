//! The ready-made comparisons, with the numbers each one is expected to show.

use netsim::compare::{
    compare_deep_space, loss_sweep, mathis_throughput_bps, scenario_clean_lan, scenario_earth_mars,
    scenario_geo_hop,
};
use netsim::{
    BundleOutcome, ConvergenceLayer, LinkParams, LinkProfile, Sample, TcpScenario,
    run_bundle_scenario, run_tcp_transfer, run_tcp_transfer_with,
};

/// Step-series value at time `t`.
fn at(series: &[Sample], t: f64) -> f64 {
    series
        .iter()
        .take_while(|s| s.t_s <= t)
        .last()
        .map_or(0.0, |s| s.value)
}

#[test]
fn a_clean_lan_runs_at_about_the_link_rate() {
    let r = run_tcp_transfer(&scenario_clean_lan(1));
    assert!(r.completed, "{:?}", r.failure);
    assert!(r.data_intact);
    assert_eq!(r.bytes_delivered, 10_000_000);
    assert_eq!(r.retransmitted_segments, 0);
    assert_eq!(r.forward.dropped_queue + r.forward.dropped_loss, 0);
    // 1460 payload bytes per 1500-byte packet: at most 97.3 % of 100 Mbit/s is payload.
    let ceiling = 100e6 * 1460.0 / 1500.0;
    assert!(r.goodput_bps <= ceiling, "{}", r.goodput_bps);
    assert!(r.goodput_bps > 0.90 * 100e6, "{}", r.goodput_bps);
}

#[test]
fn mathis_formula_worked_value() {
    // MSS 1460 bytes, RTT 100 ms, p = 1 %: 1460 * 8 / 0.1 * sqrt(1.5) / 0.1
    // = 116800 * 12.2474 = 1.4305 Mbit/s.
    let bw = mathis_throughput_bps(1460.0, 0.1, 0.01);
    assert!((bw - 1.4305e6).abs() < 100.0, "{bw}");
}

#[test]
fn b_goodput_falls_with_loss_and_tracks_mathis_at_low_loss() {
    let pts = loss_sweep(&[0.003, 0.01, 0.03, 0.1], 1);
    for w in pts.windows(2) {
        assert!(w[0].completed && w[1].completed);
        assert!(
            w[1].goodput_bps < w[0].goodput_bps,
            "goodput must fall as loss rises: {pts:?}"
        );
    }
    // At 0.3 % and 1 % loss the real stack is within a factor 0.6 to 1.2 of Mathis
    // (measured over seeds 1 to 3: 0.77 to 1.01).
    for p in &pts[..2] {
        assert!(
            (0.6..=1.2).contains(&p.ratio_to_mathis),
            "ratio at p={}: {}",
            p.loss_prob,
            p.ratio_to_mathis
        );
    }
    // At 10 % loss retransmission timeouts (minimum RTO 1 s = 20 round trips, no SACK)
    // dominate and the stack is far below Mathis, as the formula's validity range says.
    assert!(pts[3].ratio_to_mathis < 0.3, "{}", pts[3].ratio_to_mathis);
}

#[test]
fn c_geo_hop_works_and_shows_slow_start() {
    let r = run_tcp_transfer(&scenario_geo_hop(1));
    assert!(r.completed && r.data_intact, "{:?}", r.failure);
    assert_eq!(r.retransmitted_segments, 0);
    assert_eq!(r.handshake.syn_sent, 1);
    // One round trip of 2 x 250 ms for SYN and SYN-ACK, one more half trip for the ACK.
    let c = r.handshake.client_established_s.unwrap();
    let s = r.handshake.server_established_s.unwrap();
    assert!((c - 0.5).abs() < 0.005, "{c}");
    assert!((s - 0.75).abs() < 0.005, "{s}");
    // Slow start: bytes delivered per round trip grow geometrically at first.
    let rtt = 0.5;
    let per_rtt: Vec<f64> = (0..7)
        .map(|k| {
            let t0 = 0.76 + rtt * f64::from(k);
            at(&r.delivered, t0 + rtt) - at(&r.delivered, t0)
        })
        .collect();
    for w in per_rtt.windows(2) {
        assert!(
            w[0] > 0.0 && w[1] >= 1.3 * w[0],
            "per-RTT bytes {per_rtt:?}"
        );
    }
    // The start-up costs so much that 2 MB averages well under the 10 Mbit/s link rate.
    assert!(r.goodput_bps < 0.5 * 10e6, "{}", r.goodput_bps);
    assert!(r.goodput_bps > 1e6, "{}", r.goodput_bps);
}

#[test]
fn d_earth_mars_what_the_real_stack_does() {
    // Default smoltcp settings (no user timeout), 240 s one-way light time.
    let r = run_tcp_transfer(&scenario_earth_mars(240.0, None, 1));
    // SYN is retransmitted with RTO 1 s doubling to the 60 s cap (RFC 6298 backoff):
    let syn_times: Vec<f64> = r
        .events
        .iter()
        .filter(|e| e.kind == "syn")
        .map(|e| e.t_s)
        .collect();
    let expect = [
        0.0, 1.0, 3.0, 7.0, 15.0, 31.0, 63.0, 123.0, 183.0, 243.0, 303.0, 363.0, 423.0,
    ];
    assert_eq!(syn_times.len(), expect.len(), "{syn_times:?}");
    for (a, b) in syn_times.iter().zip(expect) {
        assert!((a - b).abs() < 0.01, "{syn_times:?}");
    }
    assert_eq!(r.handshake.syn_sent, 13);
    // The first SYN-ACK arrives after one round trip of 480 s.
    let c = r.handshake.client_established_s.unwrap();
    assert!((c - 480.0).abs() < 0.01, "{c}");
    // Data does get through, but every segment times out (RTO cap 60 s < RTT 480 s)
    // and is sent again several times: most data segments on the wire are repeats and
    // 100 kB over a 1 Mbit/s link takes about two hours.
    assert!(r.completed && r.data_intact, "{:?}", r.failure);
    assert!(r.retransmitted_segments * 2 > r.data_segments_sent);
    assert!(r.completion_time_s.unwrap() > 3600.0);
    assert!(r.goodput_bps < 1e6 / 1000.0, "{}", r.goodput_bps);

    // With a 60 s user timeout the client gives up before its first SYN has even
    // reached Mars.
    let r = run_tcp_transfer(&scenario_earth_mars(240.0, Some(60.0), 1));
    assert!(!r.completed && !r.handshake.completed);
    assert_eq!(r.handshake.syn_sent, 6);
    assert_eq!(r.handshake.syn_ack_sent, 0);
    assert_eq!(r.bytes_delivered, 0);
    let f = r.failure.unwrap();
    assert!((f.t_s - 60.0).abs() < 0.01, "{f:?}");
    assert!(f.reason.contains("user timeout"), "{f:?}");
    assert_eq!(r.client_state, "CLOSED");
}

#[test]
fn e_bundles_cross_the_outage() {
    let c = compare_deep_space(240.0, 1).unwrap();
    let b = &c.bundles;
    assert!((b.delivery_ratio - 1.0).abs() < 1e-12);
    assert_eq!(b.bundles.len(), 10);
    for f in &b.bundles {
        assert_eq!(f.outcome, BundleOutcome::Delivered);
        assert_eq!(f.path, ["earth", "orbiter", "lander"]);
    }
    // Hand calculation for the first bundle: 10 kB at 1 Mbit/s x 0.95 (5 % segment
    // loss repaired by LTP) = 0.084211 s; + 240 s light time; waits at the orbiter for
    // the pass at 900 s; 10 kB at 2 Mbit/s = 0.04 s; + 0.01 s.
    assert!(
        (b.bundles[0].t_s - 900.05).abs() < 1e-6,
        "{}",
        b.bundles[0].t_s
    );
    // Bundles created at 700 s, inside the outage, wait for the contact at 4200 s and
    // the lander pass at 5400 s.
    assert!(
        (b.bundles[5].t_s - 5400.05).abs() < 1e-6,
        "{}",
        b.bundles[5].t_s
    );
    assert!((b.bundles[5].latency_s.unwrap() - 4700.05).abs() < 1e-6);
    let total: u64 = 100_000;
    assert!((b.delivered.last().unwrap().value - total as f64).abs() < 0.5);
    for s in &b.storage {
        assert!(s.peak_bytes <= 2 * total);
    }
    assert_eq!(b.storage[1].peak_bytes, 50_000);
    // Same payload, same light time: bundles finish before TCP does.
    assert!(b.end_time_s < c.tcp_default.completion_time_s.unwrap());
    assert!(!c.tcp_timeout_60s.completed);
}

fn lossy_scenario(seed: u64) -> TcpScenario {
    TcpScenario {
        name: "lossy".to_owned(),
        seed,
        payload_bytes: 300_000,
        link: LinkProfile::Constant(LinkParams {
            delay_s: 0.02,
            jitter_s: 0.005,
            loss_prob: 0.02,
            bit_error_rate: 1e-7,
            rate_bps: 2e6,
            queue_bytes: 30_000,
            ..LinkParams::default()
        }),
        ..TcpScenario::default()
    }
}

#[test]
fn runs_are_byte_for_byte_reproducible() {
    let a = serde_json::to_string(&run_tcp_transfer(&lossy_scenario(7))).unwrap();
    let b = serde_json::to_string(&run_tcp_transfer(&lossy_scenario(7))).unwrap();
    assert_eq!(a, b);
    let c = serde_json::to_string(&run_tcp_transfer(&lossy_scenario(8))).unwrap();
    assert_ne!(a, c);

    let mut scn = netsim::compare::scenario_bundles_over_outage(2_000_000, 20_000, 240.0, 1e6, 3);
    scn.convergence_layer = ConvergenceLayer::Unreliable;
    let a = serde_json::to_string(&run_bundle_scenario(&scn).unwrap()).unwrap();
    let b = serde_json::to_string(&run_bundle_scenario(&scn).unwrap()).unwrap();
    assert_eq!(a, b);
    scn.seed = 4;
    let c = serde_json::to_string(&run_bundle_scenario(&scn).unwrap()).unwrap();
    assert_ne!(a, c);

    // Scenarios and results survive a JSON round trip.
    let s = lossy_scenario(7);
    let back: TcpScenario = serde_json::from_str(&serde_json::to_string(&s).unwrap()).unwrap();
    assert_eq!(s, back);
}

#[test]
fn lossy_link_retransmissions_are_counted_on_the_wire() {
    let mut scn = lossy_scenario(11);
    scn.link = LinkProfile::Constant(LinkParams {
        delay_s: 0.02,
        loss_prob: 0.02,
        rate_bps: 0.0,
        ..LinkParams::default()
    });
    scn.reverse_link = Some(LinkProfile::Constant(LinkParams {
        delay_s: 0.02,
        rate_bps: 0.0,
        ..LinkParams::default()
    }));
    let r = run_tcp_transfer(&scn);
    assert!(r.completed && r.data_intact, "{:?}", r.failure);
    assert!(r.forward.dropped_loss > 0);
    // Every lost data segment has to cross the wire again; allow two for the
    // non-data frames (handshake ACK, FIN) that may be among the losses.
    assert!(r.retransmitted_segments + 2 >= r.forward.dropped_loss);
    // Without SACK the stack also resends some segments that were not lost, but not
    // wildly more than were lost.
    assert!(r.retransmitted_segments <= 20 * r.forward.dropped_loss);
    assert_eq!(
        r.events.iter().filter(|e| e.kind == "retransmit").count() as u64,
        r.retransmitted_segments
    );
}

#[test]
fn closure_driven_outage_stalls_then_recovers() {
    let scn = scenario_geo_hop(1);
    let up = LinkParams {
        delay_s: 0.25,
        rate_bps: 10e6,
        queue_bytes: 1_000_000,
        ..LinkParams::default()
    };
    // Contact window supplied by "another module": down from 3 s to 13 s.
    let link = move |t: f64| LinkParams {
        up: !(3.0..13.0).contains(&t),
        ..up
    };
    let r = run_tcp_transfer_with(&scn, &link, &link);
    assert!(r.completed && r.data_intact, "{:?}", r.failure);
    assert!(r.forward.dropped_down > 0);
    assert!(r.retransmitted_segments > 0);
    // Nothing new is delivered during the outage (allow the 0.25 s already in flight).
    assert!((at(&r.delivered, 13.0) - at(&r.delivered, 3.3)).abs() < 0.5);
    let clean = run_tcp_transfer(&scn);
    assert!(r.completion_time_s.unwrap() > clean.completion_time_s.unwrap() + 10.0);
    // The link-state series shows the window.
    let downs: Vec<f64> = r
        .link_state
        .iter()
        .filter(|l| !l.up)
        .map(|l| l.t_s)
        .collect();
    assert_eq!(downs.len(), 1);
    assert!((downs[0] - 3.0).abs() < 0.051, "{downs:?}");
}

#[test]
fn invalid_scenarios_fail_cleanly() {
    let mut scn = TcpScenario::default();
    scn.tunables.rx_buffer_bytes = 0;
    let r = run_tcp_transfer(&scn);
    assert!(!r.completed);
    assert!(r.failure.unwrap().reason.contains("invalid scenario"));

    // A link that is never up: SYNs are dropped until the time limit.
    let scn = TcpScenario {
        link: LinkProfile::Steps(Vec::new()),
        max_sim_time_s: 20.0,
        ..TcpScenario::default()
    };
    let r = run_tcp_transfer(&scn);
    assert!(!r.completed && !r.handshake.completed);
    assert_eq!(r.forward.delivered, 0);
    assert_eq!(r.handshake.syn_sent, 5); // at 0, 1, 3, 7, 15 s
    assert!(r.failure.unwrap().reason.contains("time limit"));
}
