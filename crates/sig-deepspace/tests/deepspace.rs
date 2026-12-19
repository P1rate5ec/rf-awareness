//! Numeric checks; sources cited per test and summarised in MODELS.md.

use sig_deepspace::budget::ebn0_at_rate_db;
use sig_deepspace::*;

fn close(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

#[test]
fn julian_dates() {
    // J2000.0 = 2000-01-01 12:00 = JD 2451545.0; Unix epoch = JD 2440587.5.
    assert!(close(
        jd_from_utc(2000, 1, 1, 12, 0, 0.0),
        2_451_545.0,
        1e-9
    ));
    assert!(close(jd_from_unix_s(0.0), 2_440_587.5, 1e-9));
    assert!(close(jd_from_unix_s(946_728_000.0), 2_451_545.0, 1e-9));
    // Meeus, "Astronomical Algorithms", example 7.a: 1957-10-04.81 = JD 2436116.31.
    assert!(close(
        jd_from_utc(1957, 10, 4, 19, 26, 24.0),
        2_436_116.31,
        1e-6
    ));
}

#[test]
fn earth_mars_distance_at_published_close_approaches() {
    // NASA/JPL published close-approach distances (computed by JPL from its
    // ephemerides; JPL Horizons itself was not reachable from the build environment):
    //   2003-08-27 09:51 UTC: 55 758 006 km (NASA "Mars Close Approach" pages)
    //   2018-07-31 07:50 UTC: 57.59 million km (35.78 million miles)
    //   2020-10-06 14:18 UTC: 62.07 million km (38.57 million miles)
    let cases = [
        (jd_from_utc(2003, 8, 27, 9, 51, 0.0), 55_758_006e3, 2.0e-4),
        (jd_from_utc(2018, 7, 31, 7, 50, 0.0), 57.59e9, 5.0e-4),
        (jd_from_utc(2020, 10, 6, 14, 18, 0.0), 62.07e9, 5.0e-4),
    ];
    for (jd, expect, rel) in cases {
        let d = distance_m(Body::Earth, Body::Mars, jd);
        println!(
            "JD {jd:.4}: {:.0} km (published {:.0} km), light time {:.2} s",
            d / 1e3,
            expect / 1e3,
            d / C_M_S
        );
        assert!(close(d / expect, 1.0, rel), "distance {d} vs {expect}");
    }
    // Light time at the 2003 approach: 55 758 006 km / c = 185.99 s (3.1 minutes).
    let lt = light_time_s(Body::Earth, Body::Mars, cases[0].0);
    assert!(close(lt, 185.99, 0.05), "{lt}");
    // The minimum of our distance curve falls at the published instant (within 30 min).
    let (mut best_t, mut best_d) = (0.0, f64::MAX);
    for k in -144..=144 {
        let jd = cases[0].0 + f64::from(k) * 5.0 / 1440.0;
        let d = distance_m(Body::Earth, Body::Mars, jd);
        if d < best_d {
            (best_t, best_d) = (f64::from(k) * 5.0, d);
        }
    }
    println!(
        "2003 minimum at {best_t} min from 09:51 UTC, {:.0} km",
        best_d / 1e3
    );
    assert!(best_t.abs() <= 30.0);
}

#[test]
fn mars_light_time_range_and_other_bodies() {
    // Earth-Mars one-way light time spans about 3 to 22 minutes (0.37 to 2.68 AU).
    let (mut lo, mut hi) = (f64::MAX, 0.0f64);
    let start = jd_from_utc(2000, 1, 1, 0, 0, 0.0);
    for step in 0..(18 * 365) {
        let lt = light_time_s(Body::Earth, Body::Mars, start + 2.0 * f64::from(step)) / 60.0;
        lo = lo.min(lt);
        hi = hi.max(lt);
    }
    println!("Mars light time {lo:.2} to {hi:.2} min");
    assert!((3.0..3.3).contains(&lo), "{lo}");
    assert!((22.0..22.4).contains(&hi), "{hi}");
    // Earth perihelion 2020-01-05 07:48 UTC: 0.9832436 AU (USNO "Earth's Seasons and
    // Apsides" table).
    let d = distance_m(Body::Earth, Body::Sun, jd_from_utc(2020, 1, 5, 7, 48, 0.0)) / AU_M;
    assert!(close(d, 0.983_243_6, 2e-6), "{d}");
    // Sunlight takes 499.0 s per AU.
    assert!(close(AU_M / C_M_S, 499.005, 0.001));
    // Moon: geocentric distance stays within the known perigee/apogee extremes
    // (356 400 to 406 700 km) and averages about 385 000 km.
    let (mut mn, mut mx, mut sum) = (f64::MAX, 0.0f64, 0.0);
    for h in 0..(8 * 365) {
        let d = distance_m(Body::Earth, Body::Moon, start + f64::from(h) / 8.0);
        mn = mn.min(d);
        mx = mx.max(d);
        sum += d;
    }
    println!(
        "Moon {:.0} to {:.0} km, mean {:.0}",
        mn / 1e3,
        mx / 1e3,
        sum / 2920.0 / 1e3
    );
    assert!(mn > 355.5e6 && mx < 407.5e6);
    assert!(close(sum / 2920.0, 385.0e6, 1.5e6));
    // Iterated light time differs from the instantaneous one by v/c effects only.
    let jd = jd_from_utc(2027, 1, 15, 0, 0, 0.0);
    let a = light_time_s(Body::Mars, Body::Earth, jd);
    let b = received_light_time_s(Body::Mars, Body::Earth, jd);
    assert!((a - b).abs() < 0.2 && a > 180.0);
    // Jupiter and Neptune distances are in their known ranges (AU).
    let j = distance_m(Body::Sun, Body::Jupiter, jd) / AU_M;
    let n = distance_m(Body::Sun, Body::Neptune, jd) / AU_M;
    assert!((4.95..5.46).contains(&j) && (29.8..30.4).contains(&n));
}

#[test]
fn earth_rotation_and_sun_geometry() {
    // March equinox 2024-03-20 03:06 UTC. At 12:00 UTC that day the equation of time
    // is -7.4 min (the Sun crosses the Greenwich meridian at 12:07.4), so the sub-solar
    // point is 1.85 degrees east of Greenwich, at declination +0.15 degrees.
    let jd = jd_from_utc(2024, 3, 20, 12, 0, 0.0);
    let sun = [0.0; 3];
    let site = |lat: f64, lon: f64| Endpoint::Surface {
        body: Body::Earth,
        lat_deg: lat,
        lon_deg: lon,
        alt_m: 0.0,
    };
    let el = elevation_deg(&site(0.15, 1.85), sun, jd).unwrap();
    println!("Sun elevation at sub-solar estimate: {el:.2}");
    assert!(el > 89.7, "{el}");
    // Opposite side of the Earth: Sun far below the horizon.
    assert!(elevation_deg(&site(0.0, -178.0), sun, jd).unwrap() < -85.0);
    // North pole near equinox: Sun on the horizon (declination +0.15 deg by noon).
    assert!(close(
        elevation_deg(&site(90.0, 0.0), sun, jd).unwrap(),
        0.15,
        0.1
    ));
    // June solstice noon at Goldstone longitude: elevation = 90 - (35.43 - 23.44) = 78.0.
    let jd = jd_from_utc(2024, 6, 20, 19, 49, 0.0); // local apparent noon at 116.89 W
    let el = elevation_deg(&site(35.426, -116.890), sun, jd).unwrap();
    assert!(close(el, 78.0, 0.3), "{el}");
    // Surface endpoint is one body radius from the centre.
    let p = endpoint_position_m(&site(10.0, 20.0), jd).unwrap();
    let c = position_m(Body::Earth, jd);
    let r = ((p[0] - c[0]).powi(2) + (p[1] - c[1]).powi(2) + (p[2] - c[2]).powi(2)).sqrt();
    assert!(close(r, 6_371_000.0, 1e-3));
    // No rotation model for Jupiter.
    let bad = Endpoint::Surface {
        body: Body::Jupiter,
        lat_deg: 0.0,
        lon_deg: 0.0,
        alt_m: 0.0,
    };
    assert!(endpoint_position_m(&bad, jd).is_err());
}

#[test]
fn solar_conjunction_of_mars() {
    // Mars solar conjunctions: 2021-10-08 and 2023-11-18 (NASA: Mars missions paused
    // commanding 2021-10-02..16 and 2023-11-11..25). Sun-Earth-Mars angle is below 3
    // degrees around those dates and large at opposition (2022-12-08).
    let sep = |y, m, d| {
        let jd = jd_from_utc(y, m, d, 0, 0, 0.0);
        sun_separation_deg(position_m(Body::Earth, jd), position_m(Body::Mars, jd))
    };
    println!(
        "SEP 2021-10-08 {:.2}, 2023-11-18 {:.2}, 2022-12-08 {:.1}",
        sep(2021, 10, 8),
        sep(2023, 11, 18),
        sep(2022, 12, 8)
    );
    assert!(sep(2021, 10, 8) < 1.0);
    assert!(sep(2023, 11, 18) < 1.0);
    assert!(sep(2021, 10, 2) < 3.0 && sep(2021, 10, 16) < 3.0);
    assert!(sep(2022, 12, 8) > 170.0);
}

#[test]
fn contact_windows_dsn_to_mars() {
    let jd = jd_from_utc(2027, 1, 15, 0, 0, 0.0);
    let mut cfg = ContactConfig {
        remote: Endpoint::Center { body: Body::Mars },
        stations: dsn_stations(),
        station_mask_deg: 10.0,
        remote_mask_deg: 10.0,
        min_sun_earth_probe_deg: 3.0,
    };
    let w = contact_windows(&cfg, jd, 3.0 * 86_400.0, 120.0).unwrap();
    for x in &w {
        println!(
            "{:10} {:8.0} .. {:8.0} s ({:.1} h) lt {:.0} s sep {:.0}",
            x.station,
            x.start_s,
            x.end_s,
            (x.end_s - x.start_s) / 3600.0,
            x.light_time_s,
            x.min_sep_deg
        );
    }
    // Each station sees Mars once per day for several hours; three days -> 9 +- 1
    // windows per network (a window may be cut by the span edges).
    assert!((8..=12).contains(&w.len()), "{}", w.len());
    for x in &w {
        let h = (x.end_s - x.start_s) / 3600.0;
        assert!(h > 0.0 && h < 16.0);
        assert!(x.light_time_s > 180.0 && x.light_time_s < 1350.0);
    }
    // The three sites are spread in longitude so that Mars is nearly always in view of
    // at least one: union coverage above 90 % of the span.
    let mut covered = 0;
    let total = 3 * 720;
    for k in 0..total {
        let t = f64::from(k) * 120.0;
        if w.iter().any(|x| x.start_s <= t && t <= x.end_s) {
            covered += 1;
        }
    }
    println!(
        "coverage {:.1} %",
        100.0 * f64::from(covered) / f64::from(total)
    );
    assert!(f64::from(covered) / f64::from(total) > 0.90);
    // Sorted, deterministic.
    assert!(w.windows(2).all(|p| p[0].start_s <= p[1].start_s));
    assert_eq!(w, contact_windows(&cfg, jd, 3.0 * 86_400.0, 120.0).unwrap());

    // A surface site on Mars adds its own rotation: contacts are shorter and fewer
    // (Earth must be above the lander's horizon too; a sol is 24 h 39.6 min).
    cfg.remote = Endpoint::Surface {
        body: Body::Mars,
        lat_deg: 18.4,
        lon_deg: 77.5,
        alt_m: 0.0,
    };
    let ws = contact_windows(&cfg, jd, 3.0 * 86_400.0, 120.0).unwrap();
    let sum = |v: &[ContactWindow]| v.iter().map(|x| x.end_s - x.start_s).sum::<f64>();
    println!(
        "orbiter-style total {:.1} h, lander total {:.1} h",
        sum(&w) / 3600.0,
        sum(&ws) / 3600.0
    );
    assert!(!ws.is_empty() && sum(&ws) < 0.7 * sum(&w));

    // During solar conjunction there are no windows at all.
    cfg.remote = Endpoint::Center { body: Body::Mars };
    let conj =
        contact_windows(&cfg, jd_from_utc(2023, 11, 18, 0, 0, 0.0), 86_400.0, 120.0).unwrap();
    assert!(conj.is_empty());
    assert!(contact_windows(&cfg, jd, 0.0, 60.0).is_err());
}

#[test]
fn mars_rotation_period() {
    // A Mars surface site returns to the same inertial direction after one sidereal
    // rotation, 24.6229 h (NSSDC Mars fact sheet).
    let e = Endpoint::Surface {
        body: Body::Mars,
        lat_deg: 0.0,
        lon_deg: 0.0,
        alt_m: 0.0,
    };
    let jd = 2_460_000.5;
    let rel = |jd: f64| {
        let p = endpoint_position_m(&e, jd).unwrap();
        let c = position_m(Body::Mars, jd);
        [p[0] - c[0], p[1] - c[1], p[2] - c[2]]
    };
    let (a, b) = (rel(jd), rel(jd + 24.6229 / 24.0));
    let d = ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt();
    assert!(d < 2_000.0, "{d}"); // 2 km of 21 000 km circumference
    let half = rel(jd + 12.31145 / 24.0);
    let dh =
        ((a[0] - half[0]).powi(2) + (a[1] - half[1]).powi(2) + (a[2] - half[2]).powi(2)).sqrt();
    assert!(close(dh, 2.0 * 3_389_500.0, 5_000.0));
}

#[test]
fn mro_class_link_budget() {
    // Mars Reconnaissance Orbiter X-band downlink, values from the DESCANSO Design and
    // Performance Summary Series, Article 12, "Mars Reconnaissance Orbiter
    // Telecommunications" (Taylor, Lee, Shambayati, JPL 2006), as recalled: 100 W TWTA,
    // 3 m high-gain antenna (46.7 dBi at 8.439 GHz), DSN 34 m beam-waveguide antenna
    // (68.2 dBi), and a published capability of about 500 kbit/s at maximum Earth-Mars
    // range (about 2.67 AU = 400 million km) rising to several Mbit/s at close range.
    let link = DeepSpaceLink {
        tx_power_w: 100.0,
        tx_dish_diameter_m: 3.0,
        tx_dish_efficiency: 0.66,
        rx_dish_diameter_m: 34.0,
        rx_dish_efficiency: 0.73,
        freq_hz: 8.439e9,
        range_m: 2.67 * AU_M,
        system_noise_temp_k: 30.0,
        losses_db: 2.0,
        modulation_loss_db: 0.0,
        margin_db: 3.0,
    };
    let r = deep_space_link(&link, find_code("turbo-1/2").unwrap()).unwrap();
    println!(
        "MRO-class: Gt {:.1} dBi, Gr {:.1} dBi, EIRP {:.1} dBm, space loss {:.1} dB, Pr {:.1} dBm, Pt/N0 {:.1} dB-Hz, rate {:.0} bit/s",
        r.tx_gain_dbi,
        r.rx_gain_dbi,
        r.eirp_dbm,
        r.space_loss_db,
        r.rx_power_dbm,
        r.pt_n0_dbhz,
        r.max_data_rate_bps
    );
    // Gains reproduce the published antenna gains.
    assert!(close(r.tx_gain_dbi, 46.7, 0.2) && close(r.rx_gain_dbi, 68.2, 0.2));
    // Hand value: space loss = 20 log10(4 pi * 3.994e11 * 8.439e9 / c) = 283.0 dB.
    assert!(close(r.space_loss_db, 283.0, 0.1));
    // Supportable rate within 4 dB of the published 500 kbit/s.
    let delta_db = 10.0 * (r.max_data_rate_bps / 500e3).log10();
    println!("vs published 500 kbit/s: {delta_db:+.1} dB");
    assert!(delta_db.abs() < 4.0, "{delta_db}");
    // Eb/N0 at the published rate exceeds the code threshold.
    assert!(ebn0_at_rate_db(&r, &link, 500e3) > 1.0);
    // Inverse-square law: at 0.67 AU (a quarter of the range) the rate is 16 times
    // higher, which is in the published "several Mbit/s" class.
    let near = deep_space_link(
        &DeepSpaceLink {
            range_m: 2.67 * AU_M / 4.0,
            ..link
        },
        find_code("turbo-1/2").unwrap(),
    )
    .unwrap();
    assert!(close(
        near.max_data_rate_bps / r.max_data_rate_bps,
        16.0,
        1e-6
    ));
    // Code ordering and input validation.
    assert!(
        CODES
            .windows(2)
            .all(|w| w[1].required_ebn0_db < w[0].required_ebn0_db)
    );
    assert!(
        deep_space_link(
            &DeepSpaceLink {
                rx_dish_efficiency: 0.0,
                ..link
            },
            CODES[0]
        )
        .is_err()
    );
    assert!(find_code("nope").is_none());
}
