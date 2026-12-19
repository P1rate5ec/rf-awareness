//! One group of tests per module kind: the frame contract, bad settings, and sanity
//! checks on the physics.

mod common;

use std::path::Path;

use common::{check_field, check_frames, registry, run_str, scenario};
use simkit::{Engine, Scenario, Status};

fn build_error(modules: &str) -> String {
    let sc = Scenario::from_toml_str(&scenario(10, 1000, 1000, modules), Path::new("."))
        .expect("scenario parses");
    match Engine::new(&sc, &registry(), None) {
        Ok(_) => panic!("the engine built with bad settings"),
        Err(e) => e.to_string(),
    }
}

// ---------------------------------------------------------------- p2p-link

fn p2p(name: &str, model: &str, b_lat: f64, extra: &str) -> String {
    format!(
        r#"
[[module]]
kind = "p2p-link"
name = "{name}"
model = "{model}"
frequency_hz = 450e6
tx_power_dbm = 30
{extra}
[module.a]
name = "Hill"
lat = 43.80
lon = -79.03
height_agl_m = 30
gain_dbi = 6
[module.b]
name = "Town {name}"
lat = {b_lat}
lon = -79.03
height_agl_m = 10
gain_dbi = 6
"#
    )
}

#[test]
fn p2p_every_model_gives_a_link_and_margin_falls_with_distance() {
    for model in [
        "itm",
        "diffraction",
        "free-space",
        "two-ray",
        "tr38901-rma",
        "tr38901-uma",
        "tr38901-umi",
        "tr36777-rma-av",
        "tr36777-uma-av",
        "tr36777-umi-av",
    ] {
        // 43.845 is about 5 km north of the first site, 44.07 about 30 km.
        let modules = format!(
            "{}{}",
            p2p("near", model, 43.845, ""),
            p2p("far", model, 44.07, "")
        );
        let run = run_str(&scenario(3, 1000, 1000, &modules));
        check_frames(&run);
        let near = run.metric("near/link", "margin_db");
        let far = run.metric("far/link", "margin_db");
        assert_eq!(near.len(), 3, "{model}: no margin for the near link");
        assert_eq!(far.len(), 3, "{model}: no margin for the far link");
        assert!(
            near[0].1 > far[0].1 + 5.0,
            "{model}: margin {} dB at 5 km, {} dB at 30 km",
            near[0].1,
            far[0].1
        );
        let d = run.metric("far/link", "distance_km")[0].1;
        assert!((d - 30.0).abs() < 1.0, "distance {d} km");
        let delay = run.metric("far/link", "delay_s")[0].1;
        assert!((delay - d * 1000.0 / 299_792_458.0).abs() < 1e-6);
        assert_eq!(
            run.last_row("Link Hill to Town far", "Terrain").as_deref(),
            Some("flat (no terrain service in this run)")
        );
        let f = run.frames.last().unwrap();
        assert!(
            f.entities
                .iter()
                .any(|e| e.id == "far/a" && e.kind == "station")
        );
        assert!(
            f.entities
                .iter()
                .any(|e| e.id == "far/b" && e.label == "Town far")
        );
    }
}

#[test]
fn p2p_free_space_matches_the_formula() {
    let run = run_str(&scenario(
        1,
        1000,
        1000,
        &p2p("l", "free-space", 43.845, ""),
    ));
    let d_m = run.metric("l/link", "distance_km")[0].1 * 1000.0;
    let loss = run.metric("l/link", "path_loss_db")[0].1;
    // 20 log10(4 pi d f / c); the slant path adds under 0.01 dB here.
    let want = 20.0 * (4.0 * std::f64::consts::PI * d_m * 450e6 / 299_792_458.0).log10();
    assert!(
        (loss - want).abs() < 0.01,
        "loss {loss} dB, formula {want} dB"
    );
    // 30 dBm + 6 + 6 dBi - loss.
    let rx = run.metric("l/link", "rx_power_dbm")[0].1;
    assert!((rx - (42.0 - loss)).abs() < 1e-9);
    // Noise floor: k T B at 290 K is -173.975 dBm/Hz + 10 log10(12500) = -133.006 dBm,
    // plus the 6 dB noise figure.
    let snr = run.metric("l/link", "snr_db")[0].1;
    assert!((snr - (rx + 127.006)).abs() < 0.01);
}

#[test]
fn p2p_uses_terrain_and_serves_a_coverage_field() {
    let cov = "[module.coverage]\nradius_m = 15000\nrows = 9\ncols = 11\n";
    let flat = run_str(&scenario(
        2,
        1000,
        1000,
        &format!("{}{cov}", p2p("l", "itm", 44.0, "")),
    ));
    let hills = run_str(&scenario(
        2,
        1000,
        1000,
        &format!(
            "[[module]]\nkind = \"terrain\"\namplitude_m = 400.0\n{}{cov}",
            p2p("l", "itm", 44.0, "")
        ),
    ));
    check_frames(&flat);
    check_frames(&hills);
    assert_eq!(
        hills.last_row("Link Hill to Town l", "Terrain").as_deref(),
        Some("synthetic test hills")
    );
    let link = |r: &common::Run| {
        r.frames[0]
            .links
            .iter()
            .find(|l| l.id == "l/link")
            .cloned()
            .unwrap()
    };
    let (lf, lh) = (link(&flat), link(&hills));
    assert_eq!(lf.props["highest_terrain_m"], 0.0);
    assert!(lh.props["highest_terrain_m"].as_f64().unwrap() > 100.0);
    assert!(lh.props.contains_key("line_of_sight"));
    assert!(lh.props.contains_key("min_clearance_m"));
    // 400 m hills on a 22 km path change the loss.
    assert!((lf.metrics["path_loss_db"] - lh.metrics["path_loss_db"]).abs() > 1.0);
    for run in [&flat, &hills] {
        assert_eq!(run.frames[0].fields.len(), 1);
        let g = run.field("l/coverage").expect("coverage field");
        check_field(&g);
        assert_eq!((g.rows, g.cols), (9, 11));
        assert_eq!(g.unit, "dBm");
        // Strongest next to the site (centre cell), weaker at the corners.
        let centre = g.values[4 * 11 + 5];
        assert!(
            centre > g.values[0] + 10.0,
            "centre {centre}, corner {}",
            g.values[0]
        );
    }
    assert!(flat.field("l/other").is_none());
}

#[test]
fn p2p_rejects_bad_settings() {
    assert!(build_error(&p2p("l", "itm", 44.0, "colour = 3")).contains("bad settings"));
    assert!(build_error(&p2p("l", "okumura", 44.0, "")).contains("unknown model"));
    assert!(build_error(&p2p("l", "itm", 144.0, "")).contains("lat"));
    assert!(build_error(&p2p("l", "itm", 44.0, "bandwidth_hz = 0")).contains("bandwidth_hz"));
}

#[test]
fn p2p_reports_a_model_error_in_the_panel() {
    // ITM does not accept 5 MHz: the module keeps running and says why.
    let run = run_str(&scenario(
        1,
        1000,
        1000,
        &p2p("l", "itm", 44.0, "").replace("450e6", "5e6"),
    ));
    check_frames(&run);
    assert!(run.last_row("Link Hill to Town l", "Model error").is_some());
    assert!(run.metric("l/link", "margin_db").is_empty());
}

// ---------------------------------------------------------------- lora-network

fn lora(extra: &str, scatter: usize) -> String {
    format!(
        r#"
[[module]]
kind = "lora-network"
name = "lora"
mean_interval_s = 10
window_s = 20
{extra}
[module.gateway]
name = "GW"
lat = 43.85
lon = -79.02
height_agl_m = 25
gain_dbi = 3
[[module.devices]]
name = "Shed"
lat = 43.853
lon = -79.02
height_agl_m = 2
[module.scatter]
count = {scatter}
radius_m = 6000
[module.coverage]
radius_m = 8000
rows = 9
cols = 9
"#
    )
}

#[test]
fn lora_network_budgets_spreading_factors_and_aloha() {
    let run = run_str(&scenario(100, 1000, 1000, &lora("", 30)));
    check_frames(&run);
    let last = run.frames.last().unwrap();
    assert_eq!(
        last.entities.iter().filter(|e| e.kind == "gateway").count(),
        1
    );
    let nodes: Vec<_> = last.entities.iter().filter(|e| e.kind == "node").collect();
    assert_eq!(nodes.len(), 31);
    assert_eq!(last.links.iter().filter(|l| l.kind == "lora").count(), 31);
    // The device 330 m from the gateway closes on the lowest spreading factor.
    let shed = last
        .links
        .iter()
        .find(|l| l.id == "lora/shed/uplink")
        .unwrap();
    assert_eq!(shed.metrics["sf"], 7.0);
    assert!(shed.metrics["margin_db"] > 10.0);
    assert_eq!(shed.status, Status::Good);
    // Margin falls with distance: rank correlation over the scattered devices.
    let gw = (43.85, -79.02);
    let mut pairs: Vec<(f64, f64)> = last
        .links
        .iter()
        .filter(|l| l.kind == "lora")
        .map(|l| {
            let e = last.entities.iter().find(|e| e.id == l.from).unwrap();
            let d = terrain::geo::distance_m(gw, (e.lat.unwrap(), e.lon.unwrap()));
            // Compare at one spreading factor: add back the SF's sensitivity step.
            (d, l.metrics["rssi_dbm"])
        })
        .collect();
    pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
    assert!(
        pairs.windows(2).all(|w| w[1].1 <= w[0].1 + 1e-9),
        "rssi must fall with distance"
    );
    // Spreading factors stay in range, and far devices need higher ones.
    for l in last.links.iter().filter(|l| l.kind == "lora") {
        let sf = l.metrics["sf"];
        assert!((7.0..=12.0).contains(&sf));
        assert!(l.metrics["airtime_ms"] > 0.0);
    }
    // Five 20 s windows have run.
    let ratio = run.series("lora/delivery_ratio");
    assert_eq!(
        ratio.len(),
        81,
        "one sample per frame from the first window on"
    );
    assert!(ratio.iter().all(|r| (0.0..=1.0).contains(r)));
    assert!(last.counters["lora/packets_sent"] > 100.0);
    assert!(last.counters["lora/packets_delivered"] <= last.counters["lora/packets_sent"]);
    assert!(
        run.frames[5]
            .series
            .iter()
            .all(|s| s.key != "lora/delivery_ratio")
    );
    // Coverage: the lowest spreading factor that closes, 7 near the gateway.
    let g = run.field("lora/best_sf").expect("field");
    check_field(&g);
    assert_eq!(g.unit, "SF");
    assert_eq!(g.values[4 * 9 + 4], 7.0);
    assert!(
        g.values
            .iter()
            .all(|v| *v == g.nodata || (7.0..=12.0).contains(v))
    );
    assert!(g.max > 7.0 || g.values.contains(&g.nodata));
}

#[test]
fn lora_more_traffic_means_more_collisions_and_fixed_sf_is_honoured() {
    let collisions = |interval: &str| {
        let run = run_str(&scenario(
            200,
            1000,
            20_000,
            &lora(&format!("sf = 9\nchannels = 1\n{interval}"), 40)
                .replace("mean_interval_s = 10\n", ""),
        ));
        check_frames(&run);
        let last = run.frames.last().unwrap();
        assert!(last.links.iter().all(|l| l.metrics["sf"] == 9.0));
        run.last_row("LoRa network at GW", "Lost to collisions")
            .unwrap()
            .parse::<f64>()
            .unwrap()
            / last.counters["lora/packets_sent"]
    };
    let light = collisions("mean_interval_s = 120");
    let heavy = collisions("mean_interval_s = 4");
    assert!(
        heavy > light + 0.1,
        "collision share {light} light, {heavy} heavy"
    );
}

#[test]
fn lora_seed_places_the_devices() {
    let a = run_str(&scenario(20, 1000, 1000, &lora("", 10)));
    let b = run_str(&scenario(20, 1000, 1000, &lora("", 10)));
    assert_eq!(a.jsonl, b.jsonl);
    let c = run_str(&scenario(20, 1000, 1000, &lora("", 10)).replace("seed = 3", "seed = 4"));
    assert_ne!(a.jsonl, c.jsonl);
    // Scattered devices stay inside the ring.
    for e in a.frames[0]
        .entities
        .iter()
        .filter(|e| e.label.starts_with("dev"))
    {
        let d = terrain::geo::distance_m((43.85, -79.02), (e.lat.unwrap(), e.lon.unwrap()));
        assert!((199.0..=6001.0).contains(&d), "{} at {d} m", e.id);
    }
}

#[test]
fn lora_rejects_bad_settings() {
    assert!(build_error(&lora("sf = 6", 5)).contains("sf"));
    assert!(build_error(&lora("payload_len = 300", 5)).contains("payload_len"));
    assert!(build_error(&lora("nonsense = true", 5)).contains("bad settings"));
    let none = "[[module]]\nkind = \"lora-network\"\n[module.gateway]\nname = \"GW\"\nlat = 43.85\nlon = -79.02\n";
    assert!(build_error(none).contains("no devices"));
}

// ---------------------------------------------------------------- hf-link

fn hf(extra: &str) -> String {
    format!(
        r#"
[[module]]
kind = "hf-link"
name = "hf"
frequencies_hz = [3.6e6, 7.1e6, 14.2e6, 21.3e6]
r12 = 100
{extra}
[module.tx]
name = "Toronto"
lat = 43.65
lon = -79.38
[module.rx]
name = "Vancouver"
lat = 49.28
lon = -123.12
[module.coverage]
frequency_hz = 14.2e6
rows = 9
cols = 15
"#
    )
}

#[test]
fn hf_link_follows_the_day() {
    // 96 s x 900 = 24 model hours from 04:00 UTC (night on the path) through the day.
    let run = run_str(&scenario(
        96,
        1000,
        1000,
        &hf("time_scale = 900\nupdate_s = 900"),
    ));
    check_frames(&run);
    let muf = run.series("hf/muf_mhz");
    assert_eq!(muf.len(), 96);
    let (lo, hi) = muf
        .iter()
        .fold((f64::MAX, f64::MIN), |a, v| (a.0.min(*v), a.1.max(*v)));
    assert!(lo > 2.0 && hi < 45.0, "MUF range {lo} to {hi} MHz");
    assert!(
        hi > 1.4 * lo,
        "MUF must differ between day and night: {lo} to {hi} MHz"
    );
    // Night at the start (04:00 UTC is 23:00 to 20:00 local along the path), day 14 h on.
    let night = muf[0];
    let day = muf[58];
    assert!(day > night + 3.0, "night {night} MHz, day {day} MHz");
    // By day the D layer absorbs 3.6 MHz: far weaker than at night.
    let low = run.metric("hf/3.6MHz", "snr_db");
    assert!(low[0].1 > low[58].1 + 20.0);
    // 21.3 MHz is closed at night and opens for part of the day; each change is logged.
    let usable = run.series("hf/21.3MHz/usable");
    assert_eq!(usable[0], 0.0);
    assert!(usable.contains(&1.0));
    assert!(!run.events("hf_open").is_empty());
    assert!(
        run.events("hf_open")
            .iter()
            .all(|e| e.text.contains("not VOACAP"))
    );
    let f = run.frames.last().unwrap();
    assert_eq!(f.links.iter().filter(|l| l.kind == "hf").count(), 4);
    for l in f.links.iter().filter(|l| l.kind == "hf") {
        assert!(l.metrics["hops"] >= 1.0);
        assert!(l.props.contains_key("mode"));
        assert_eq!(l.props["model"], "simplified HF model, not VOACAP");
    }
    assert_eq!(
        run.last_row("HF Toronto to Vancouver", "Model").as_deref(),
        Some("simplified HF model, not VOACAP")
    );
    assert_eq!(
        run.last_row("HF Toronto to Vancouver", "Model time (UTC)")
            .as_deref(),
        Some("2027-03-21T04:00:00Z")
    );
    assert!(
        run.last_row("HF Toronto to Vancouver", "LUF (this link)")
            .is_some()
    );
    // Great-circle Toronto to Vancouver is about 3360 km.
    let d: f64 = run
        .last_row("HF Toronto to Vancouver", "Distance")
        .unwrap()
        .parse()
        .unwrap();
    assert!((d - 3360.0).abs() < 30.0, "distance {d} km");
}

#[test]
fn hf_coverage_field_shows_a_skip_zone_and_is_recomputed_on_its_cadence() {
    // 14 model hours in: day on the path. One platform second is 10 model minutes.
    let run = run_str(
        &scenario(12, 1000, 1000, &hf("time_scale = 600\nupdate_s = 600"))
            .replace("04:00:00Z", "18:00:00Z"),
    );
    check_frames(&run);
    let g = run.field("hf/snr").expect("field");
    check_field(&g);
    assert_eq!((g.rows, g.cols), (9, 15));
    assert!(g.title.contains("not VOACAP"));
    // The cell on the sending station is inside the skip zone at 14.2 MHz: no data.
    assert_eq!(g.values[4 * 15 + 7], g.nodata);
    assert!(
        g.values.iter().any(|v| *v != g.nodata),
        "some cells are open by day"
    );
    // Recomputed every 900 model seconds = every 1.5 s of platform time, so every 2nd step.
    let stamps: Vec<u64> = run
        .frames
        .iter()
        .map(|f| f.fields[0].updated_t_ms)
        .collect();
    let mut distinct = stamps.clone();
    distinct.dedup();
    assert_eq!(distinct, vec![1000, 3000, 5000, 7000, 9000, 11000]);
}

#[test]
fn hf_rejects_bad_settings() {
    assert!(build_error(&hf("environment = \"moon\"")).contains("environment"));
    assert!(build_error(&hf("ground_wave = \"lava\"")).contains("ground_wave"));
    assert!(build_error(&hf("").replace("21.3e6", "45e6")).contains("frequencies_hz"));
    assert!(build_error(&hf("power = 3")).contains("bad settings"));
}

// ---------------------------------------------------------------- gnss

fn gnss(extra: &str) -> String {
    format!(
        r#"
[[module]]
kind = "gnss"
name = "gnss"
{extra}
[[module.receivers]]
name = "Ajax"
lat = 43.85
lon = -79.02
[[module.receivers]]
name = "Rover"
lat = 43.90
lon = -79.10
path = [ {{ t_s = 0, lat = 43.90, lon = -79.10 }}, {{ t_s = 60, lat = 43.96, lon = -79.10 }} ]
[[module.interference]]
start_s = 20
end_s = 30
received_power_dbm = -93
[[module.interference]]
start_s = 30
end_s = 40
received_power_dbm = -80
receiver = "Ajax"
"#
    )
}

#[test]
fn gnss_tracking_falls_during_interference_and_recovers() {
    let run = run_str(&scenario(60, 1000, 1000, &gnss("")));
    check_frames(&run);
    let tracked = run.series("gnss/ajax/tracked");
    let visible = run.series("gnss/ajax/visible");
    assert_eq!(tracked.len(), 60);
    // Frame i is t = i + 1 s. Before: everything visible is tracked.
    assert!(
        visible[0] >= 6.0 && visible[0] <= 14.0,
        "{} visible",
        visible[0]
    );
    assert_eq!(tracked[10], visible[10]);
    // Moderate period (20 to 30 s): some satellites drop.
    assert!(
        tracked[24] < tracked[10],
        "{} then {}",
        tracked[10],
        tracked[24]
    );
    // Strong period (30 to 40 s): none are tracked, no fix.
    assert_eq!(tracked[34], 0.0);
    // After: back to all.
    assert_eq!(tracked[45], visible[45]);
    assert!(tracked[45] >= 6.0);
    // C/N0 falls and comes back; the indicator rises and returns to 0.
    let cn0 = run.series("gnss/ajax/cn0_mean_dbhz");
    assert!(cn0[10] > 38.0 && cn0[10] < 52.0, "clean C/N0 {}", cn0[10]);
    assert!(cn0[34] < cn0[24] && cn0[24] < cn0[10]);
    assert!((cn0[45] - cn0[10]).abs() < 0.5);
    let jam = run.series("gnss/ajax/jamming_indicator");
    assert_eq!(jam[10], 0.0);
    assert!(jam[34] > jam[24] && jam[24] > 0.0);
    assert_eq!(jam[45], 0.0);
    // The second period names only Ajax: the rover recovers at 30 s.
    let rover = run.series("gnss/rover/tracked");
    assert!(rover[24] < rover[10]);
    assert_eq!(rover[34], run.series("gnss/rover/visible")[34]);
    assert_eq!(run.events("gnss_interference_start").len(), 2);
    assert_eq!(run.events("gnss_interference_end").len(), 2);
    assert_eq!(run.events("gnss_fix_lost").len(), 1);
    assert_eq!(run.events("gnss_fix_regained").len(), 1);
    // HDOP with a full sky is near 1.
    let hdop = run.series("gnss/ajax/hdop");
    assert!(hdop[10] > 0.5 && hdop[10] < 2.5, "HDOP {}", hdop[10]);
    assert_eq!(hdop.len(), 50, "no HDOP while nothing is tracked");
}

#[test]
fn gnss_satellites_are_entities_and_the_rover_moves() {
    let run = run_str(&scenario(60, 1000, 10_000, &gnss("")));
    check_frames(&run);
    let f = run.frames.last().unwrap();
    let sats: Vec<_> = f
        .entities
        .iter()
        .filter(|e| e.kind == "satellite")
        .collect();
    assert_eq!(sats.len(), 24);
    for s in &sats {
        // GPS: 20 200 km up, inclination 55 degrees.
        let alt = s.alt_m.unwrap();
        assert!((alt - 20.2e6).abs() < 0.2e6, "{} at {alt} m", s.id);
        assert!(s.lat.unwrap().abs() <= 55.5);
    }
    let visible = sats.iter().filter(|s| s.status != Status::Off).count();
    assert_eq!(
        visible as f64,
        *run.series("gnss/ajax/visible").last().unwrap()
    );
    assert!(
        f.links
            .iter()
            .any(|l| l.kind == "gnss" && l.to == "gnss/ajax")
    );
    let rover = |i: usize| {
        let e = run.frames[i]
            .entities
            .iter()
            .find(|e| e.id == "gnss/rover")
            .unwrap();
        e.lat.unwrap()
    };
    assert!((rover(0) - 43.91).abs() < 1e-9);
    assert!((rover(5) - 43.96).abs() < 1e-9);
    assert_eq!(
        run.last_row("GNSS at Ajax", "Terrain masking").as_deref(),
        Some("none: flat (no terrain service in this run)")
    );
    // Without satellite entities there are no satellite links either.
    let quiet = run_str(&scenario(5, 1000, 1000, &gnss("show_satellites = false")));
    check_frames(&quiet);
    assert!(
        quiet.frames[0]
            .entities
            .iter()
            .all(|e| e.kind == "receiver")
    );
    assert!(quiet.frames[0].links.is_empty());
}

#[test]
fn gnss_terrain_masks_low_satellites() {
    let hills = "[[module]]\nkind = \"terrain\"\namplitude_m = 3000.0\n";
    let flat = run_str(&scenario(5, 1000, 1000, &gnss("mask_deg = 0")));
    let masked = run_str(&scenario(
        5,
        1000,
        1000,
        &format!("{hills}{}", gnss("mask_deg = 0")),
    ));
    check_frames(&masked);
    assert_eq!(
        masked
            .last_row("GNSS at Ajax", "Terrain masking")
            .as_deref(),
        Some("synthetic test hills")
    );
    let (a, b) = (
        flat.series("gnss/ajax/visible")[0],
        masked.series("gnss/ajax/visible")[0],
    );
    assert!(
        b < a,
        "3 km hills must hide satellites near the horizon: {a} flat, {b} masked"
    );
    assert!(b >= 4.0);
}

#[test]
fn gnss_rejects_bad_settings() {
    assert!(build_error(&gnss("mask_deg = 80")).contains("mask_deg"));
    assert!(
        build_error(&gnss("").replace("receiver = \"Ajax\"", "receiver = \"Nobody\""))
            .contains("unknown receiver")
    );
    assert!(build_error(&gnss("").replace("end_s = 30", "end_s = 10")).contains("end_s"));
    assert!(
        build_error(&gnss("").replace("-93", "-93\nkind = \"sweep\""))
            .contains("interference kind")
    );
}

// ---------------------------------------------------------------- satcom

fn satcom(extra: &str) -> String {
    format!(
        r#"
[[module]]
kind = "satcom"
name = "sat"
dish_diameter_m = 0.6
{extra}
[module.site]
name = "Ajax"
lat = 43.8509
lon = -79.0204
alt_m = 90
[[module.rain_events]]
start_s = 10
end_s = 20
rate_mm_h = 10
[[module.rain_events]]
start_s = 20
end_s = 30
rate_mm_h = 80
"#
    )
}

#[test]
fn satcom_blockstream_look_angles_budget_and_rain() {
    let run = run_str(&scenario(40, 500, 1000, &satcom("")));
    check_frames(&run);
    // Galaxy 18 at 123 W from Ajax: south-west, about 23 degrees up, about 39 200 km.
    let az = run.metric("sat/downlink", "azimuth_deg")[0].1;
    let el = run.metric("sat/downlink", "elevation_deg")[0].1;
    let range = run.metric("sat/downlink", "slant_range_km")[0].1;
    let delay = run.metric("sat/downlink", "delay_s")[0].1;
    assert!((az - 234.0).abs() < 2.0, "azimuth {az}");
    assert!((el - 23.3).abs() < 1.0, "elevation {el}");
    assert!((range - 39_230.0).abs() < 100.0, "range {range} km");
    assert!((delay - range * 1000.0 / 299_792_458.0).abs() < 1e-6);
    // Margin: clear, then light rain, then heavy rain, then clear again.
    let margin = run.series("sat/downlink/margin_db");
    let fade = run.series("sat/downlink/rain_fade_db");
    assert_eq!(margin.len(), 40);
    assert_eq!(fade[5], 0.0);
    assert!(
        fade[14] > 1.0 && fade[14] < 8.0,
        "10 mm/h fade {} dB",
        fade[14]
    );
    assert!(fade[24] > fade[14] + 5.0, "80 mm/h fade {} dB", fade[24]);
    assert!(margin[5] > 3.0, "clear-sky margin {} dB", margin[5]);
    // Rain costs more than its attenuation: the noise temperature rises as well.
    assert!(margin[5] - margin[14] > fade[14]);
    assert!(
        margin[24] < 0.0,
        "80 mm/h closes the link: {} dB",
        margin[24]
    );
    assert!((margin[35] - margin[5]).abs() < 1e-9);
    assert_eq!(run.events("satcom_down").len(), 1);
    assert_eq!(run.events("satcom_up").len(), 1);
    assert_eq!(run.events("rain_start").len(), 1);
    // A 1.5 MB block at QPSK 3/5 on 1 Mbaud (about 1.16 Mbit/s) with 10 % overhead: 11.4 s.
    let block = run.series("sat/block_delivery_s");
    assert!((block[0] - 11.4).abs() < 0.3, "block time {} s", block[0]);
    assert!(block.len() < 40, "no delivery time while the link is down");
    let title = "Blockstream Satellite at Ajax";
    assert!(
        run.frames[24].panels[0]
            .rows
            .iter()
            .any(|r| r.label.starts_with("Bitcoin block")
                && r.value.as_str().is_some_and(|v| v.contains("not arriving")))
    );
    // What is assumed is said plainly.
    assert!(
        run.last_row(title, "Assumed, not published")
            .unwrap()
            .contains("EIRP 64 dBm")
    );
    assert!(
        run.last_row(title, "Assumed receive side")
            .unwrap()
            .contains("LNB noise figure")
    );
    let f = run.frames.last().unwrap();
    let unverified = f.panels[0]
        .rows
        .iter()
        .filter(|r| r.label.starts_with("Unverified"))
        .count();
    assert_eq!(unverified, 5);
    assert_eq!(f.links[0].props["unverified"].as_array().unwrap().len(), 5);
    let sat = f.entities.iter().find(|e| e.kind == "satellite").unwrap();
    assert_eq!(
        (sat.lat, sat.lon, sat.alt_m),
        (Some(0.0), Some(-123.0), Some(35_786_000.0))
    );
    assert!(
        f.entities
            .iter()
            .any(|e| e.id == "sat/site" && e.kind == "station")
    );
}

#[test]
fn satcom_bigger_dish_more_margin_and_other_beams() {
    let margin = |modules: String| {
        run_str(&scenario(2, 1000, 1000, &modules)).series("sat/downlink/margin_db")[0]
    };
    let small = margin(satcom(""));
    let big = margin(satcom("").replace("dish_diameter_m = 0.6", "dish_diameter_m = 1.2"));
    // Twice the diameter is 6.02 dB more gain.
    let d = big - small;
    assert!((d - 6.02).abs() < 0.01, "gain step {d} dB");
    // Telstar 18V at 138 E is below the horizon from Ajax: reported, not an error.
    let far = run_str(&scenario(2, 1000, 1000, &satcom("beam = \"T18V Ku\"")));
    check_frames(&far);
    assert!(
        far.last_row("Blockstream Satellite at Ajax", "Elevation")
            .unwrap()
            .contains("no link")
    );
    assert_eq!(far.frames[0].links[0].status, Status::Bad);
    assert!(build_error(&satcom("beam = \"nope\"")).contains("no beam"));
    assert!(build_error(&satcom("system = \"missing-file.toml\"")).contains("system file"));
    assert!(build_error(&satcom("dish_efficiency = 2.0")).contains("dish_efficiency"));
}

// ---------------------------------------------------------------- deep-space

#[test]
fn deep_space_mars_light_time_planets_and_contacts() {
    // One platform second is ten model days: 80 s covers a full synodic period (780 d).
    // At that pace a contact search per frame would dominate the run: keep it short.
    let modules = "[[module]]\nkind = \"deep-space\"\nname = \"deep\"\ntime_scale = 864000\ncontact_horizon_s = 7200\ncontact_step_s = 1800\n";
    let run = run_str(&scenario(80, 1000, 1000, modules));
    check_frames(&run);
    let lt = run.series("deep/earth-mars/light_time_min");
    assert_eq!(lt.len(), 80);
    let (lo, hi) = lt
        .iter()
        .fold((f64::MAX, f64::MIN), |a, v| (a.0.min(*v), a.1.max(*v)));
    assert!(lo >= 3.0 && hi <= 23.0, "Mars light time {lo} to {hi} min");
    assert!(
        lo < 7.0 && hi > 19.0,
        "a synodic period spans near and far: {lo} to {hi} min"
    );
    // Light time is distance over c: 1 AU is 8.317 light minutes.
    let au = run.series("deep/earth-mars/distance_au");
    for (a, l) in au.iter().zip(&lt) {
        assert!((a * 8.3167 - l).abs() < 0.001);
    }
    // The data rate falls with the square of the distance.
    let rate = run.series("deep/earth-mars/data_rate_bps");
    let (i_near, i_far) = (0..80).fold((0, 0), |(n, f), i| {
        (
            if au[i] < au[n] { i } else { n },
            if au[i] > au[f] { i } else { f },
        )
    });
    let want = (au[i_far] / au[i_near]).powi(2);
    assert!((rate[i_near] / rate[i_far] / want - 1.0).abs() < 1e-6);
    // Conjunction: Mars passes behind the Sun once in a synodic period.
    let sep = run.series("deep/earth-mars/sun_earth_probe_deg");
    assert!(sep.iter().any(|s| *s < 10.0) && sep.iter().any(|s| *s > 150.0));
    // Planets are solar-frame entities at sensible distances from the Sun.
    let f = run.frames.last().unwrap();
    let r_of = |id: &str| {
        let e = f
            .entities
            .iter()
            .find(|e| e.id == id)
            .unwrap_or_else(|| panic!("{id} missing"));
        assert_eq!(e.frame, "solar");
        let p = e.pos_au.unwrap();
        (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt()
    };
    assert!((r_of("deep/earth") - 1.0).abs() < 0.02);
    assert!((1.38..=1.67).contains(&r_of("deep/mars")));
    assert!((0.71..=0.73).contains(&r_of("deep/venus")));
    assert_eq!(r_of("deep/sun"), 0.0);
    // Earth moves: half a year apart it is on the other side of the Sun.
    let earth = |i: usize| {
        run.frames[i]
            .entities
            .iter()
            .find(|e| e.id == "deep/earth")
            .unwrap()
            .pos_au
            .unwrap()
    };
    let (a, b) = (earth(0), earth(18));
    assert!(((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt() > 1.9);
    // Three DSN-like stations on Earth, and the model date in the panel.
    let stations: Vec<_> = f.entities.iter().filter(|e| e.kind == "station").collect();
    assert_eq!(stations.len(), 3);
    assert!(stations.iter().all(|s| s.frame == "earth"));
    let title = "Deep space: Mars to Earth";
    assert_eq!(
        run.last_row(title, "Model date (UTC)").as_deref(),
        Some("2029-05-28T04:00:00Z")
    );
    assert!(
        run.last_row(title, "Time scale")
            .unwrap()
            .contains("10.0 d")
    );
    assert!(run.last_row(title, "Contact: Goldstone").is_some());
    let link = &f.links[0];
    assert_eq!(
        (link.kind.as_str(), link.from.as_str(), link.to.as_str()),
        ("deepspace", "deep/mars", "deep/earth")
    );
}

#[test]
fn deep_space_contacts_follow_the_rotation_of_the_earth() {
    // One platform second is one model hour: two model days.
    let modules = "[[module]]\nkind = \"deep-space\"\nname = \"deep\"\nalso = [\"jupiter\"]\n";
    let run = run_str(&scenario(48, 1000, 1000, modules));
    check_frames(&run);
    // Every station sees Mars for part of each day, and the three together nearly always.
    let in_view = run.series("deep/earth-mars/stations_in_view");
    assert!(in_view.iter().all(|n| (0.0..=3.0).contains(n)));
    assert!(in_view.iter().filter(|n| **n >= 1.0).count() >= 44);
    let starts = run.events("contact_start");
    let ends = run.events("contact_end");
    assert!(
        starts.len() >= 6 && ends.len() >= 6,
        "{} starts, {} ends",
        starts.len(),
        ends.len()
    );
    // Jupiter is 4 to 6.5 AU away: 33 to 54 light minutes.
    let lt = run.series("deep/earth-jupiter/light_time_min");
    assert!(lt.iter().all(|l| (33.0..=54.0).contains(l)), "{lt:?}");
    assert_eq!(run.frames[0].panels.len(), 2);
    assert!(
        build_error("[[module]]\nkind = \"deep-space\"\nremote = \"earth\"\n")
            .contains("other than Earth")
    );
    assert!(
        build_error("[[module]]\nkind = \"deep-space\"\n[module.link]\ncode = \"magic\"\n")
            .contains("link.code")
    );
    assert!(
        build_error("[[module]]\nkind = \"deep-space\"\nremote = \"pluto\"\n")
            .contains("bad settings")
    );
}

// ---------------------------------------------------------------- net-transfer

fn net(name: &str, body: &str) -> String {
    format!("[[module]]\nkind = \"net-transfer\"\nname = \"{name}\"\n{body}\n")
}

#[test]
fn net_bundles_arrive_while_tcp_crawls_over_a_mars_delay() {
    // 240 s x 60 = 4 model hours.
    let run = run_str(&scenario(
        240,
        1000,
        1000,
        &net(
            "m",
            "protocol = \"both\"\npreset = \"mars\"\ntime_scale = 60",
        ),
    ));
    check_frames(&run);
    let tcp = run.series("m/tcp/bytes_delivered");
    let bundle = run.series("m/bundle/bytes_delivered");
    assert_eq!(tcp.len(), 240);
    assert!(
        tcp.windows(2).all(|w| w[1] >= w[0]),
        "replayed bytes never go down"
    );
    assert!(bundle.windows(2).all(|w| w[1] >= w[0]));
    // Bundles: sent at once, delivered one light time (240 s) later: frame 5 is t = 300 s.
    assert_eq!(bundle[2], 0.0);
    assert_eq!(bundle[5], 100_000.0);
    // Real TCP: the SYN-ACK cannot be back before two light times (480 s), and the SYN
    // timer (1 s, doubling to 60 s) fires many times before that.
    let syn = run.series("m/tcp/syn_sent");
    assert!(syn[7] >= 8.0, "{} SYNs after 8 minutes", syn[7]);
    assert_eq!(tcp[8], 0.0, "no data can arrive before 12 minutes");
    // When every bundle is in, TCP has delivered nothing at all.
    let t_bundles = bundle.iter().position(|b| *b >= 100_000.0).unwrap();
    assert_eq!(tcp[t_bundles], 0.0);
    // TCP needs more than ten times as long as the bundles, or never finishes.
    let t_tcp = tcp.iter().position(|b| *b >= 100_000.0);
    match t_tcp {
        Some(i) => assert!(
            i > 10 * t_bundles,
            "TCP done at frame {i}, bundles at {t_bundles}"
        ),
        None => assert!(*tcp.last().unwrap() < 100_000.0),
    }
    let retrans = run.series("m/tcp/retransmissions");
    assert!(
        *retrans.last().unwrap() > 20.0,
        "{} retransmissions",
        retrans.last().unwrap()
    );
    assert!(run.last_row("TCP over mars", "State").is_some());
    assert!(
        run.last_row("Bundles over mars", "State")
            .unwrap()
            .starts_with("all 10 bundles delivered")
    );
    assert_eq!(run.events("bundle_result").len(), 1);
    assert!(run.events("tcp_result").len() <= 1);
    // The log is thinned, the counters are not.
    let last = run.frames.last().unwrap();
    assert!(run.events("tcp_retransmit").len() < 12);
    assert_eq!(last.counters["m/tcp_retransmit"], *retrans.last().unwrap());
    assert_eq!(last.counters["m/tcp_syn"], *syn.last().unwrap());
}

#[test]
fn net_store_and_forward_through_an_outage() {
    // No contact for the first 20 model minutes.
    let body = "protocol = \"both\"\npreset = \"mars\"\ntime_scale = 60\n[module.outage]\nstart_s = 0\nend_s = 1200";
    let run = run_str(&scenario(120, 1000, 1000, &net("m", body)));
    check_frames(&run);
    let stored = run.series("m/bundle/stored_bytes/sender");
    let bundle = run.series("m/bundle/bytes_delivered");
    // Waiting in storage through the outage, sent when the contact opens, delivered one
    // light time later.
    assert_eq!(stored[10], 100_000.0);
    assert_eq!(bundle[19], 0.0);
    assert_eq!(stored[21], 0.0);
    assert_eq!(bundle[23], 0.0);
    assert_eq!(bundle[25], 100_000.0);
    // TCP only starts to get through after the outage: handshake no earlier than 28 min.
    let tcp = run.series("m/tcp/bytes_delivered");
    assert_eq!(tcp[27], 0.0);
    assert!(run.frames[10].panels[0].rows.iter().any(|r| {
        r.label == "Outage"
            && r.value
                .as_str()
                .is_some_and(|v| v.contains("link down now"))
    }));
    assert!(run.frames[10].counters["m/tcp_drop"] > 0.0);
}

#[test]
fn net_tcp_presets_and_links_between_entities() {
    let modules = format!(
        "{}{}{}{}",
        "[[module]]\nkind = \"deep-space\"\nname = \"deep\"\n",
        net(
            "g",
            "protocol = \"tcp\"\npreset = \"geo\"\ntime_scale = 0.5\nfrom_entity = \"deep/earth\"\nto_entity = \"deep/mars\""
        ),
        net(
            "l",
            "protocol = \"tcp\"\npreset = \"lan\"\ntime_scale = 0.05\npayload_bytes = 200000"
        ),
        net(
            "r",
            "protocol = \"both\"\npreset = \"lora-hop\"\ntime_scale = 20\npayload_bytes = 2000\nbundle_bytes = 200"
        ),
    );
    let run = run_str(&scenario(30, 500, 1000, &modules));
    check_frames(&run);
    // GEO: 250 ms each way, so the client is connected at 0.5 s and no earlier.
    assert_eq!(
        run.last_row("TCP over geo", "Handshake").as_deref(),
        Some("client connected at 0.5 s")
    );
    assert!(
        run.last_row("TCP over geo", "State")
            .unwrap()
            .starts_with("complete after")
    );
    assert_eq!(
        *run.series("g/tcp/bytes_delivered").last().unwrap(),
        500_000.0
    );
    assert_eq!(run.series("g/tcp/bytes_delivered")[0], 0.0);
    let link = run.frames[0]
        .links
        .iter()
        .find(|l| l.id == "g/tcp")
        .expect("tcp link");
    assert_eq!(
        (link.kind.as_str(), link.from.as_str()),
        ("tcp", "deep/earth")
    );
    // LAN: done in well under a second of model time.
    assert!(
        run.last_row("TCP over lan", "State")
            .unwrap()
            .starts_with("complete after 0.")
    );
    // LoRa hop: 1.76 kbit/s and 5 % loss. 2 kB cannot take less than 2000 x 8 / 1758 = 9.1 s.
    let lora_tcp = run.series("r/tcp/bytes_delivered");
    assert!(lora_tcp[0] < 2000.0, "not done after 20 s of model time");
    assert_eq!(*lora_tcp.last().unwrap(), 2000.0);
    assert_eq!(
        *run.series("r/bundle/bundles_delivered").last().unwrap(),
        10.0
    );
    // A custom link, and a transfer that cannot finish in the time allowed.
    let slow = run_str(&scenario(
        20,
        1000,
        1000,
        &net(
            "c",
            "protocol = \"tcp\"\ndelay_s = 0.05\nrate_bps = 8000\npayload_bytes = 50000\nmax_model_time_s = 10\ntime_scale = 1",
        ),
    ));
    check_frames(&slow);
    assert!(
        slow.last_row("TCP over custom link", "State")
            .unwrap()
            .starts_with("not complete after 10.0 s")
    );
    assert!(*slow.series("c/tcp/bytes_delivered").last().unwrap() < 12_000.0);
    assert_eq!(slow.events("tcp_result").len(), 1);
}

#[test]
fn net_rejects_bad_settings() {
    assert!(build_error(&net("n", "preset = \"moon\"")).contains("unknown preset"));
    assert!(
        build_error(&net("n", "protocol = \"udp\"\npreset = \"lan\"")).contains("bad settings")
    );
    assert!(build_error(&net("n", "delay_s = 1.0")).contains("give a preset"));
    assert!(
        build_error(&net("n", "preset = \"lan\"\nfrom_entity = \"a\""))
            .contains("both from_entity and to_entity")
    );
    assert!(build_error(&net("n", "preset = \"lan\"\nloss_prob = 1.5")).contains("loss_prob"));
}

// ---------------------------------------------------------------- registry

#[test]
fn every_kind_is_registered_with_a_summary() {
    let mut reg = simkit::Registry::new();
    mod_signals::register(&mut reg);
    let kinds: Vec<&str> = reg.kinds().map(|k| k.kind).collect();
    assert_eq!(
        kinds,
        [
            "deep-space",
            "gnss",
            "hf-link",
            "lora-network",
            "net-transfer",
            "p2p-link",
            "satcom"
        ]
    );
    assert!(reg.kinds().all(|k| k.summary.len() > 20));
}
