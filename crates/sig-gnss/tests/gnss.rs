//! Numeric checks. Sources are cited per test; see MODELS.md for the summary table.

use sig_gnss::interference::CA_CHIP_RATE_HZ;
use sig_gnss::*;

fn close(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

#[test]
fn geodetic_round_trip_and_known_point() {
    // Equator/prime meridian on the ellipsoid is (a, 0, 0); the pole is (0, 0, b).
    let p = geodetic_to_ecef(Geodetic {
        lat_deg: 0.0,
        lon_deg: 0.0,
        alt_m: 0.0,
    });
    assert!(close(p[0], 6_378_137.0, 1e-6) && p[1].abs() < 1e-6 && p[2].abs() < 1e-6);
    let p = geodetic_to_ecef(Geodetic {
        lat_deg: 90.0,
        lon_deg: 0.0,
        alt_m: 0.0,
    });
    assert!(close(p[2], 6_356_752.314_245, 1e-3));
    for &(lat, lon, alt) in &[
        (43.85, -79.03, 170.0),
        (-33.9, 151.2, 20_000_000.0),
        (78.2, 15.6, 5.0),
    ] {
        let g = ecef_to_geodetic(geodetic_to_ecef(Geodetic {
            lat_deg: lat,
            lon_deg: lon,
            alt_m: alt,
        }));
        assert!(
            close(g.lat_deg, lat, 1e-9) && close(g.lon_deg, lon, 1e-9) && close(g.alt_m, alt, 1e-3)
        );
    }
}

#[test]
fn az_el_of_simple_targets() {
    let site = Geodetic {
        lat_deg: 0.0,
        lon_deg: 0.0,
        alt_m: 0.0,
    };
    // Straight up.
    let a = az_el_range(site, [6_378_137.0 + 20_000_000.0, 0.0, 0.0]);
    assert!(close(a.el_deg, 90.0, 1e-6) && close(a.range_m, 20_000_000.0, 1e-3));
    // Due north on the horizon plane, due east.
    assert!(close(
        az_el_range(site, [6_378_137.0, 0.0, 1000.0]).az_deg,
        0.0,
        1e-6
    ));
    assert!(close(
        az_el_range(site, [6_378_137.0, 1000.0, 0.0]).az_deg,
        90.0,
        1e-6
    ));
}

#[test]
fn orbit_radius_period_and_ground_track_repeat() {
    let c = Constellation::gps_nominal();
    assert_eq!(c.slots.len(), 24);
    // GPS orbital period is half a sidereal day, 43 082 s (IS-GPS-200; any GPS text).
    let period = 2.0 * std::f64::consts::PI / c.mean_motion_rad_s();
    assert!(close(period, 43_082.0, 5.0), "period {period}");
    // Ground track repeats after one sidereal day (two orbits).
    let p0 = c.ecef(0, 1000.0).unwrap();
    let p1 = c.ecef(0, 1000.0 + 86_164.09).unwrap();
    let d = ((p0[0] - p1[0]).powi(2) + (p0[1] - p1[1]).powi(2) + (p0[2] - p1[2]).powi(2)).sqrt();
    // Two-body motion with the nominal semi-major axis gives two orbits in 86 155 s,
    // 9 s short of a sidereal day (the real constellation closes the gap through J2),
    // so the repeat error is about 9 s * 3.9 km/s plus Earth rotation: under 50 km,
    // 0.1 degrees of orbit.
    assert!(d < 50_000.0, "repeat error {d} m");
    for k in 0..24 {
        let p = c.ecef(k, 12_345.0).unwrap();
        let r = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
        assert!(close(r, 26_559_700.0, 1.0));
        // Latitude never exceeds the 55 degree inclination.
        assert!((p[2] / r).asin().to_degrees().abs() <= 55.0 + 1e-9);
    }
    assert!(close(gps_time_from_unix_s(741_484_800.0), 0.0, 1e-9));
}

#[test]
fn dop_textbook_geometry_one_zenith_three_on_horizon() {
    // One satellite at zenith and three on the horizon 120 degrees apart: the classic
    // best four-satellite geometry. By hand: G^T G = diag(1.5, 1.5) + [[1,1],[1,4]]
    // (up/clock block), so HDOP = sqrt(4/3), VDOP = sqrt(4/3), TDOP = sqrt(1/3),
    // PDOP = sqrt(8/3) = 1.633, GDOP = sqrt(3) = 1.732. The value 1.73 (often quoted
    // with PDOP 1.63) is the textbook minimum GDOP for four satellites above the
    // horizon (e.g. Misra & Enge, "Global Positioning System", ch. 6; Kaplan & Hegarty 7.3).
    let d = dop_from_az_el(&[(0.0, 90.0), (0.0, 0.0), (120.0, 0.0), (240.0, 0.0)]).unwrap();
    assert!(close(d.hdop, (4.0f64 / 3.0).sqrt(), 1e-9));
    assert!(close(d.vdop, (4.0f64 / 3.0).sqrt(), 1e-9));
    assert!(close(d.tdop, (1.0f64 / 3.0).sqrt(), 1e-9));
    assert!(close(d.pdop, 1.632_993, 1e-6));
    assert!(close(d.gdop, 1.732_051, 1e-6));
}

#[test]
fn dop_errors() {
    assert_eq!(
        dop_from_az_el(&[(0.0, 10.0); 3]),
        Err(GnssError::TooFewSatellites(3))
    );
    // All satellites at the same elevation: the up and clock columns are proportional.
    let ring = [(0.0, 30.0), (90.0, 30.0), (180.0, 30.0), (270.0, 30.0)];
    assert_eq!(dop_from_az_el(&ring), Err(GnssError::SingularGeometry));
}

#[test]
fn visible_counts_and_dop_at_mid_latitudes() {
    // Published expectation: with the 24-slot baseline a user sees "6 to 12" (commonly
    // quoted) satellites; the SPS Performance Standard's global PDOP <= 6 availability
    // is >= 98 % with a 5 degree mask.
    let c = Constellation::gps_nominal();
    let (mut lo, mut hi, mut n, mut good_pdop) = (usize::MAX, 0usize, 0usize, 0usize);
    for &(lat, lon) in &[
        (43.85, -79.03),
        (51.5, 0.0),
        (35.7, 139.7),
        (-33.9, 151.2),
        (40.4, -3.7),
    ] {
        let site = Geodetic {
            lat_deg: lat,
            lon_deg: lon,
            alt_m: 100.0,
        };
        for step in 0..288 {
            let t = 1.0e9 + f64::from(step) * 300.0;
            let v = visible_sats(&c, site, t, 5.0, None);
            lo = lo.min(v.len());
            hi = hi.max(v.len());
            n += 1;
            let az_el: Vec<(f64, f64)> = v.iter().map(|s| (s.az_deg, s.el_deg)).collect();
            if dop_from_az_el(&az_el).is_ok_and(|d| d.pdop <= 6.0) {
                good_pdop += 1;
            }
            assert!(v.iter().all(|s| s.range_m > 20.0e6 && s.range_m < 25.8e6));
        }
    }
    println!("visible min {lo} max {hi}; PDOP<=6 in {good_pdop}/{n}");
    assert!((5..=7).contains(&lo), "min visible {lo}");
    assert!((9..=12).contains(&hi), "max visible {hi}");
    assert!(good_pdop as f64 / n as f64 >= 0.98);
    // A 10 degree mask can only remove satellites.
    let site = Geodetic {
        lat_deg: 43.85,
        lon_deg: -79.03,
        alt_m: 100.0,
    };
    let v5 = visible_sats(&c, site, 1.0e9, 5.0, None).len();
    let v10 = visible_sats(&c, site, 1.0e9, 10.0, None).len();
    assert!(v10 <= v5 && v10 >= 4);
}

#[test]
fn terrain_horizon_and_masking() {
    let site = Geodetic {
        lat_deg: 45.0,
        lon_deg: 7.0,
        alt_m: 0.0,
    };
    // A 1000 m ridge everywhere north of 45.09 N (10 km away), flat sea level elsewhere.
    let ridge = |lat: f64, _lon: f64| {
        Some(if lat >= 45.0 + 10_000.0 / 111_195.0 {
            1000.0
        } else {
            0.0
        })
    };
    let cfg = TerrainMask {
        max_distance_m: 30_000.0,
        step_m: 50.0,
        antenna_agl_m: 2.0,
    };
    // By hand: atan((1000 - 2 - 10000^2/(2*6371000)) / 10000) = atan(0.09902) = 5.655 deg.
    let h = horizon_angle_deg(site, 0.0, &ridge, cfg);
    assert!(close(h, 5.655, 0.05), "horizon {h}");
    // Looking south over flat ground the horizon is just below zero.
    let s = horizon_angle_deg(site, 180.0, &ridge, cfg);
    assert!(s < 0.0 && s > -1.0);
    // No data anywhere: nothing is masked.
    assert!(close(
        horizon_angle_deg(site, 0.0, &|_, _| None, cfg),
        -90.0,
        1e-9
    ));

    // A 4000 m wall close by to the north removes northern low satellites only.
    let wall = |lat: f64, _lon: f64| Some(if lat >= 45.02 { 4000.0 } else { 0.0 });
    let c = Constellation::gps_nominal();
    let (mut open, mut masked) = (0, 0);
    for step in 0..48 {
        let t = 1.0e9 + f64::from(step) * 1800.0;
        let a = visible_sats(&c, site, t, 5.0, None);
        let b = visible_sats(&c, site, t, 5.0, Some((&wall, cfg)));
        assert!(b.len() <= a.len());
        // Everything removed lies in the northern half.
        for s in &a {
            if !b.iter().any(|x| x.id == s.id) {
                assert!(s.az_deg < 90.0 || s.az_deg > 270.0);
            }
        }
        open += a.len();
        masked += b.len();
    }
    assert!(masked < open);
}

#[test]
fn nominal_cn0_in_expected_range() {
    // Expected nominal L1 C/A C/N0 for a consumer receiver outdoors: about 44 to 50
    // dB-Hz at medium/high elevation (e.g. Kaplan & Hegarty ch. 6; u-blox app notes).
    let cfg = Cn0Config::default();
    // By hand: N0 = -198.6 + 10 log10(100 + 290*(10^0.2 - 1)) = -198.6 + 24.3 = -174.3 dBm/Hz.
    assert!(close(noise_density_dbm_hz(&cfg), -174.3, 0.05));
    for el in [30.0, 45.0, 60.0, 90.0] {
        let c = cn0_dbhz(el, &cfg);
        assert!((44.0..=50.0).contains(&c), "el {el}: {c}");
    }
    // Zenith by hand: -128.5 + 0 + 4 - 2 + 174.3 = 47.8 dB-Hz.
    assert!(close(cn0_dbhz(90.0, &cfg), 47.8, 0.1));
    // Low elevation is weaker, but still trackable.
    let low = cn0_dbhz(5.0, &cfg);
    assert!(low < cn0_dbhz(45.0, &cfg) && low > 38.0, "{low}");
    // Specification-minimum case with a 0 dBic antenna and no losses:
    let spec = Cn0Config {
        apply_sv_excess: false,
        antenna_zenith_gain_dbic: 0.0,
        antenna_horizon_gain_dbic: 0.0,
        implementation_loss_db: 0.0,
        ..cfg
    };
    assert!(close(cn0_dbhz(20.0, &spec), -128.5 + 174.3, 0.05));
}

#[test]
fn spectral_separation_coefficients() {
    let rc = CA_CHIP_RATE_HZ;
    // Q = 1/(kappa Rc): 1 for centred narrowband, 1.5 matched (Kaplan & Hegarty 2nd ed.
    // Table 6.4 values for BPSK-R; Betz, "Effect of Narrowband Interference on GPS Code
    // Tracking Accuracy", ION NTM 2000, for the SSC definition).
    let nb = ssc_per_hz(InterferenceKind::Narrowband { offset_hz: 0.0 }).unwrap();
    assert!(close(1.0 / (nb * rc), 1.0, 1e-12));
    let ms = ssc_per_hz(InterferenceKind::MatchedSpectrum).unwrap();
    assert!(close(1.0 / (ms * rc), 1.5, 1e-12));
    // Flat noise over the null-to-null bandwidth 2 Rc: the main lobe of sinc^2 holds
    // 90.28 % of the power, so kappa = 0.9028/(2 Rc) and Q = 2.215. Kaplan & Hegarty
    // round this to Q = 2 ("wideband Gaussian noise").
    let wb = ssc_per_hz(InterferenceKind::WidebandNoise {
        bandwidth_hz: 2.0 * rc,
    })
    .unwrap();
    assert!(close(wb * 2.0 * rc, 0.9028, 2e-4), "{}", wb * 2.0 * rc);
    // Very wide noise: only B^-1 of it lands in the code spectrum (integral -> 1).
    let vw = ssc_per_hz(InterferenceKind::WidebandNoise {
        bandwidth_hz: 40.0 * rc,
    })
    .unwrap();
    assert!(close(vw * 40.0 * rc, 1.0, 0.02));
    // A tone at the first spectral null couples (in this smooth-spectrum model) to zero.
    let null = ssc_per_hz(InterferenceKind::Narrowband { offset_hz: rc }).unwrap();
    assert!(null * rc < 1e-12);
    assert!(ssc_per_hz(InterferenceKind::WidebandNoise { bandwidth_hz: 0.0 }).is_err());
}

#[test]
fn effective_cn0_worked_example() {
    // Kaplan & Hegarty, "Understanding GPS", 2nd ed., section 6.2.2, equations
    // (C/N0)_eff = 1/(1/(C/N0) + (J/S)/(Q Rc)) and its inverse for J/S.
    // Worked by hand from those equations (the book's own numeric example was not
    // available offline, see MODELS.md): C/N0 = 45 dB-Hz, J/S = 30 dB, Q = 2, Rc = 1.023e6:
    //   1/(C/N0) = 3.1623e-5; (J/S)/(Q Rc) = 1000/2.046e6 = 4.8876e-4; sum = 5.2038e-4
    //   -> 32.84 dB-Hz.
    let e = effective_cn0_q_dbhz(45.0, 30.0, 2.0, CA_CHIP_RATE_HZ);
    assert!(close(e, 32.84, 0.01), "{e}");
    // Inverse: J/S that brings 45 dB-Hz down to a 28 dB-Hz threshold with Q = 2:
    //   10 log10(2.046e6 * (1.5849e-3 - 3.1623e-5)) = 10 log10(3178.0) = 35.02 dB.
    let js = tolerable_js_db(45.0, 28.0, 2.0, CA_CHIP_RATE_HZ).unwrap();
    assert!(close(js, 35.02, 0.01), "{js}");
    assert!(close(
        effective_cn0_q_dbhz(45.0, js, 2.0, CA_CHIP_RATE_HZ),
        28.0,
        1e-9
    ));
    assert!(tolerable_js_db(27.0, 28.0, 2.0, CA_CHIP_RATE_HZ).is_none());

    // The SSC form agrees with the Q form: matched spectrum is exactly Q = 1.5.
    let i = Interference {
        received_power_dbm: -98.5,
        kind: InterferenceKind::MatchedSpectrum,
    };
    let ssc = effective_cn0_dbhz(45.0, -128.5, &i).unwrap();
    assert!(close(
        ssc,
        effective_cn0_q_dbhz(45.0, 30.0, 1.5, CA_CHIP_RATE_HZ),
        1e-9
    ));
    // Narrowband on centre is the worst case, wideband the mildest, for equal power.
    let nb = Interference {
        received_power_dbm: -98.5,
        kind: InterferenceKind::Narrowband { offset_hz: 0.0 },
    };
    let wb = Interference {
        received_power_dbm: -98.5,
        kind: InterferenceKind::WidebandNoise {
            bandwidth_hz: 2.046e6,
        },
    };
    let (nb, wb) = (
        effective_cn0_dbhz(45.0, -128.5, &nb).unwrap(),
        effective_cn0_dbhz(45.0, -128.5, &wb).unwrap(),
    );
    assert!(nb < ssc && ssc < wb);
    // Negligible interference leaves C/N0 untouched.
    let tiny = Interference {
        received_power_dbm: -200.0,
        kind: InterferenceKind::MatchedSpectrum,
    };
    assert!(close(
        effective_cn0_dbhz(45.0, -128.5, &tiny).unwrap(),
        45.0,
        1e-3
    ));
}

#[test]
fn indicators_mapping() {
    assert_eq!(jamming_indicator(0.0), 0);
    assert_eq!(jamming_indicator(4.0), 40);
    assert_eq!(jamming_indicator(60.0), 255);
    assert_eq!(noise_per_ms(0.0), 100);
    assert_eq!(noise_per_ms(20.0), 1000);
    assert_eq!(noise_per_ms(-3.0), 100);
}

#[test]
fn status_degrades_with_interference() {
    let c = Constellation::gps_nominal();
    let site = Geodetic {
        lat_deg: 43.85,
        lon_deg: -79.03,
        alt_m: 170.0,
    };
    let (cn0, trk) = (Cn0Config::default(), TrackingConfig::default());
    let clean = assess(&c, site, 1.0e9, 5.0, None, &cn0, &trk, None).unwrap();
    assert_eq!(clean.n_tracked, clean.n_visible);
    assert!(clean.fix_possible && clean.jamming_indicator == 0 && clean.noise_per_ms == 100);
    assert_eq!(clean.dop_tracked, clean.dop_visible);

    let mut last = clean.clone();
    let mut lost_some = false;
    for p in [-110.0, -100.0, -95.0, -92.0, -90.0, -88.0, -85.0, -70.0] {
        let i = Interference {
            received_power_dbm: p,
            kind: InterferenceKind::WidebandNoise {
                bandwidth_hz: 2.046e6,
            },
        };
        let s = assess(&c, site, 1.0e9, 5.0, None, &cn0, &trk, Some(&i)).unwrap();
        assert_eq!(s.n_visible, clean.n_visible);
        assert!(s.n_tracked <= last.n_tracked);
        assert!(s.jamming_indicator >= last.jamming_indicator);
        assert!(s.noise_per_ms >= last.noise_per_ms);
        if s.n_tracked < clean.n_visible && s.n_tracked >= 4 {
            lost_some = true;
            // Losing satellites can only worsen (or keep) the geometry.
            if let (Some(a), Some(b)) = (s.dop_tracked, clean.dop_visible) {
                assert!(a.gdop >= b.gdop - 1e-9);
            }
            // The weakest (lowest) satellites go first.
            let min_tracked = s
                .sats
                .iter()
                .filter(|x| x.tracked)
                .map(|x| x.cn0_dbhz)
                .fold(f64::MAX, f64::min);
            assert!(
                s.sats
                    .iter()
                    .filter(|x| !x.tracked)
                    .all(|x| x.cn0_dbhz <= min_tracked)
            );
        }
        last = s;
    }
    assert!(lost_some, "expected a partial-loss step in the sweep");
    assert_eq!(last.n_tracked, 0);
    assert!(!last.fix_possible && last.dop_tracked.is_none());
    assert_eq!(last.jamming_indicator, 255);

    // Serde round trip of the public status type, and determinism.
    let json = serde_json::to_string(&last).unwrap();
    let back: GnssStatus = serde_json::from_str(&json).unwrap();
    // (serde_json's default float parsing may differ in the last bit, so compare fields.)
    assert_eq!(back.n_visible, last.n_visible);
    assert_eq!(back.jamming_indicator, last.jamming_indicator);
    assert!(close(
        back.mean_degradation_db,
        last.mean_degradation_db,
        1e-9
    ));
    let i: Interference = serde_json::from_str(
        r#"{"received_power_dbm":-90.0,"kind":"wideband_noise","bandwidth_hz":2046000.0}"#,
    )
    .unwrap();
    let a = assess(&c, site, 1.0e9, 5.0, None, &cn0, &trk, Some(&i)).unwrap();
    let b = assess(&c, site, 1.0e9, 5.0, None, &cn0, &trk, Some(&i)).unwrap();
    assert_eq!(
        serde_json::to_string(&a).unwrap(),
        serde_json::to_string(&b).unwrap()
    );
}
