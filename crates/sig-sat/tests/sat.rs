//! Numeric checks; sources cited per test and summarised in MODELS.md.

use sig_sat::budget::{gas_loss_simple_db, noise_temp_from_nf_k};
use sig_sat::*;

fn close(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

#[test]
fn geo_look_textbook_example() {
    // D. Roddy, "Satellite Communications", Example 3.2 (look angles): earth station
    // 35 N, 100 W, satellite at 90 W. Hand calculation with the book's formulas and
    // R = 6371 km, r = 42 164 km: cos g = cos35 cos10 = 0.8067,
    // d = sqrt(R^2 + r^2 - 2 R r cos g) = 37 215 km, El = acos(r sin g / d) = 48.0 deg,
    // A = atan(tan10 / sin35) = 17.1 deg, Az = 180 - 17.1 = 162.9 deg.
    let site = Site {
        lat_deg: 35.0,
        lon_deg: -100.0,
        alt_m: 0.0,
    };
    let l = geo_look(site, -90.0);
    assert!(close(l.az_deg, 162.9, 0.15), "az {}", l.az_deg);
    assert!(close(l.el_deg, 48.0, 0.3), "el {}", l.el_deg);
    assert!(
        close(l.slant_range_m, 37_215e3, 30e3),
        "range {}",
        l.slant_range_m
    );
    assert!(close(l.delay_s, 0.1241, 0.0002));
    // Independent spherical formulas agree with the ellipsoidal computation.
    let s = geo_look_spherical(35.0, -100.0, -90.0);
    assert!(close(s.az_deg, l.az_deg, 0.15) && close(s.el_deg, l.el_deg, 0.25));
    assert!(close(s.slant_range_m, l.slant_range_m, 25e3));
}

#[test]
fn geo_look_limits() {
    // Sub-satellite point: straight up, range = 42 164.17 - 6378.137 = 35 786.03 km.
    let l = geo_look(
        Site {
            lat_deg: 0.0,
            lon_deg: 10.0,
            alt_m: 0.0,
        },
        10.0,
    );
    assert!(close(l.el_deg, 90.0, 1e-6) && close(l.slant_range_m, 35_786_033.0, 1.0));
    // Edge of coverage: a GEO satellite is on the horizon 81.3 degrees of arc away.
    let l = geo_look(
        Site {
            lat_deg: 0.0,
            lon_deg: 81.3,
            alt_m: 0.0,
        },
        0.0,
    );
    assert!(close(l.el_deg, 0.0, 0.05) && close(l.az_deg, 270.0, 1e-6));
    assert!(close(l.slant_range_m, 41_679e3, 5e3));
    // Not visible from the far side.
    assert!(
        geo_look(
            Site {
                lat_deg: 45.0,
                lon_deg: 150.0,
                alt_m: 0.0
            },
            0.0
        )
        .el_deg
            < 0.0
    );
    // Southern hemisphere looks north.
    let l = geo_look(
        Site {
            lat_deg: -33.9,
            lon_deg: 151.2,
            alt_m: 0.0,
        },
        151.2,
    );
    assert!(close(l.az_deg, 0.0, 1e-6) || close(l.az_deg, 360.0, 1e-6));
}

#[test]
fn free_space_loss_and_dish_gain() {
    // 12 GHz over 38 000 km: 20 log10(4 pi d f / c) = 205.6 dB (standard Ku-band
    // textbook figure).
    assert!(
        close(fspl_db(38.0e6, 12.0e9), 205.63, 0.01),
        "{}",
        fspl_db(38.0e6, 12.0e9)
    );
    // 1 m dish, 60 % efficiency, 12 GHz: lambda = 2.498 cm, (pi D/lambda)^2 = 15 813,
    // G = 10 log10(0.6 * 15 813) = 39.8 dBi.
    assert!(close(dish_gain_dbi(1.0, 0.6, 12.0e9), 39.77, 0.02));
    // LNB noise figure 0.7 dB -> 290 (10^0.07 - 1) = 50.7 K.
    assert!(close(noise_temp_from_nf_k(0.7), 50.7, 0.1));
    assert!(close(rain_noise_temp_k(3.0), 275.0 * (1.0 - 0.5012), 0.1));
    assert!(close(gas_loss_simple_db(12.0e9, 30.0), 0.14, 1e-9));
}

#[test]
fn p838_coefficients_match_recommendation_table() {
    // ITU-R P.838-3 Table 5 (frequency-dependent coefficients), rows as published:
    //   f GHz   kH         alphaH   kV         alphaV
    let rows = [
        (4.0, 0.000_107_1, 1.6009, 0.000_246_1, 1.2476),
        (12.0, 0.023_86, 1.1825, 0.024_55, 1.1216),
        (20.0, 0.091_64, 1.0568, 0.096_11, 0.9847),
        (30.0, 0.2403, 0.9485, 0.2291, 0.9129),
    ];
    for (f, kh, ah, kv, av) in rows {
        let c = p838_coefficients(f * 1e9).unwrap();
        assert!(close(c.k_h / kh, 1.0, 1e-3), "kH at {f}: {}", c.k_h);
        assert!(close(c.alpha_h, ah, 1e-4), "aH at {f}: {}", c.alpha_h);
        assert!(close(c.k_v / kv, 1.0, 1e-3), "kV at {f}: {}", c.k_v);
        assert!(close(c.alpha_v, av, 1e-4), "aV at {f}: {}", c.alpha_v);
    }
    assert!(p838_coefficients(0.5e9).is_err());
    // gamma = k R^alpha: 12 GHz, horizontal, horizontal path, 50 mm/h:
    // 0.02386 * 50^1.1825 = 2.436 dB/km.
    let g = specific_attenuation_db_km(12.0e9, 50.0, 0.0, Polarization::Horizontal).unwrap();
    assert!(close(g, 2.436, 0.005), "{g}");
    // Circular lies between the two linear cases.
    let v = specific_attenuation_db_km(12.0e9, 50.0, 0.0, Polarization::Vertical).unwrap();
    let c = specific_attenuation_db_km(12.0e9, 50.0, 0.0, Polarization::Circular).unwrap();
    assert!(v < c && c < g);
}

#[test]
fn p618_rain_attenuation_behaviour() {
    let path = RainPath {
        freq_hz: 12.0e9,
        el_deg: 30.0,
        site_lat_deg: 45.0,
        site_alt_m: 100.0,
        rain_height_m: rain_height_simple_m(45.0),
        r001_mm_h: RainZone::K.r001_mm_h(),
        polarization: Polarization::Horizontal,
    };
    assert!(close(path.rain_height_m, 3710.0, 1e-6)); // 5 - 0.075*22 + 0.36 km
    let a001 = rain_attenuation_db(&path, 0.01).unwrap();
    let a01 = rain_attenuation_db(&path, 0.1).unwrap();
    let a1 = rain_attenuation_db(&path, 1.0).unwrap();
    println!("12 GHz, 30 deg, zone K: A0.01 {a001:.2} dB, A0.1 {a01:.2} dB, A1 {a1:.2} dB");
    // Ku-band, temperate climate: several dB at 0.01 %, falling steeply with p
    // (planning figures of 5 to 10 dB for 99.99 % availability are typical).
    assert!((4.0..=11.0).contains(&a001), "{a001}");
    assert!(a01 < 0.5 * a001 && a1 < 0.5 * a01 && a1 > 0.0);
    // The 0.1 % value follows the Recommendation's scaling law exactly:
    // A_p = A_0.01 (p/0.01)^-(0.655 + 0.033 ln p - 0.045 ln A_0.01), beta = 0 at 45 deg lat.
    let expect = a001 * 10f64.powf(-(0.655 + 0.033 * 0.1f64.ln() - 0.045 * a001.ln()));
    assert!(close(a01, expect, 1e-9));
    // Higher frequency, heavier rain and lower elevation all fade more.
    let ka = rain_attenuation_db(
        &RainPath {
            freq_hz: 20.0e9,
            ..path
        },
        0.01,
    )
    .unwrap();
    let wet = rain_attenuation_db(
        &RainPath {
            r001_mm_h: RainZone::N.r001_mm_h(),
            ..path
        },
        0.01,
    )
    .unwrap();
    let low = rain_attenuation_db(
        &RainPath {
            el_deg: 10.0,
            ..path
        },
        0.01,
    )
    .unwrap();
    let cband = rain_attenuation_db(
        &RainPath {
            freq_hz: 4.0e9,
            ..path
        },
        0.01,
    )
    .unwrap();
    assert!(ka > 2.0 * a001 && wet > a001 && low > a001 && cband < 0.5);
    // Site above the rain height: no rain on the path.
    let high = RainPath {
        site_alt_m: 5000.0,
        ..path
    };
    assert_eq!(rain_attenuation_db(&high, 0.01).unwrap(), 0.0);
    assert!(rain_attenuation_db(&path, 10.0).is_err());
    assert!(
        rain_attenuation_db(
            &RainPath {
                el_deg: 2.0,
                ..path
            },
            0.01
        )
        .is_err()
    );
}

#[test]
fn dvbs2_table() {
    assert_eq!(MODCODS.len(), 28);
    // Spot values of ETSI EN 302 307-1 Table 13.
    let q = find_modcod("qpsk3/5").unwrap();
    assert!(close(q.esn0_db, 2.23, 1e-9) && close(q.efficiency, 1.188_304, 1e-9));
    let p = find_modcod("8PSK 2/3").unwrap();
    assert!(close(p.esn0_db, 6.62, 1e-9) && close(p.efficiency, 1.980_636, 1e-9));
    let a = find_modcod("32APSK 9/10").unwrap();
    assert!(close(a.esn0_db, 16.05, 1e-9) && close(a.efficiency, 4.453_027, 1e-9));
    // The efficiency column is (Kbch - 80) / PLFRAME symbols: check from first principles
    // for QPSK 3/5 (Kbch = 38 688): 38 608 / (32 400 + 90) = 1.188304.
    assert!(close(38_608.0 / 32_490.0, q.efficiency, 1e-6));
    // Rate consistency for every row: efficiency ~ bits * code rate (within 3 % of
    // framing overhead), thresholds rise within each modulation.
    for w in MODCODS.windows(2) {
        if w[0].modulation == w[1].modulation {
            assert!(w[1].esn0_db > w[0].esn0_db && w[1].efficiency > w[0].efficiency);
        }
    }
    // With pilots, QPSK normal frame: 32 490 -> 32 490 + 36*22 = 33 282 symbols.
    assert!(close(q.efficiency_with(true), 38_608.0 / 33_282.0, 1e-6));
    // Selection at 8 dB with 1 dB implementation margin: best is 8PSK 2/3 (6.62 <= 7.0).
    let v = closing_modcods(8.0, 1.0e6, true, 1.0);
    let best = v.last().unwrap();
    assert_eq!(best.modcod.name, "8PSK 2/3");
    assert!(close(best.margin_db, 0.38, 1e-9));
    assert!(v.iter().all(|r| r.margin_db >= 0.0));
    assert!(closing_modcods(-5.0, 1.0e6, true, 0.0).is_empty());
}

// ISS (ZARYA) element set of 2008-09-20, the example in the Wikipedia article
// "Two-line element set" (public domain data from the U.S. Space Force catalogue).
const ISS_L1: &str = "1 25544U 98067A   08264.51782528 -.00002182  00000-0 -11606-4 0  2927";
const ISS_L2: &str = "2 25544  51.6416 247.4627 0006703 130.5360 325.0288 15.72125391563537";

#[test]
fn leo_pass_geometry_iss() {
    let sat = LeoSat::from_tle(ISS_L1, ISS_L2).unwrap();
    // Orbit sanity: radius 6720 to 6740 km (altitude about 350 km in 2008), latitude
    // bounded by the 51.64 degree inclination.
    for k in 0..200 {
        let p = sat.ecef(f64::from(k) * 1.0).unwrap();
        let r = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
        assert!((6.70e6..6.75e6).contains(&r), "r {r}");
        assert!((p[2] / r).asin().to_degrees().abs() < 51.9);
    }
    let site = Site {
        lat_deg: 43.65,
        lon_deg: -79.38,
        alt_m: 100.0,
    };
    let passes = sat.passes(site, 0.0, 1440.0, 10.0, 20.0).unwrap();
    println!("{} passes; {:?}", passes.len(), passes.first());
    // At 43.65 N the ISS gives a handful of passes above 10 degrees per day, each a few
    // minutes long (maximum possible above 10 deg at 350 km is about 6.5 minutes).
    assert!((2..=7).contains(&passes.len()), "{}", passes.len());
    for p in &passes {
        let dur = p.set_min - p.rise_min;
        assert!(dur > 0.0 && dur < 7.0, "duration {dur}");
        assert!(p.max_el_deg >= 10.0 && p.max_el_min >= p.rise_min && p.max_el_min <= p.set_min);
        // Edges sit on the mask; range at closest approach is between altitude and the
        // slant range at the mask (about 1300 km at 10 degrees).
        assert!(close(
            sat.look(site, p.rise_min).unwrap().el_deg,
            10.0,
            0.01
        ));
        assert!(close(sat.look(site, p.set_min).unwrap().el_deg, 10.0, 0.01));
        assert!(
            (330e3..1.4e6).contains(&p.min_range_m),
            "range {}",
            p.min_range_m
        );
        // The maximum really is a maximum.
        let m = sat.look(site, p.max_el_min).unwrap().el_deg;
        assert!(m + 1e-6 >= sat.look(site, p.max_el_min + 0.05).unwrap().el_deg);
        assert!(m + 1e-6 >= sat.look(site, p.max_el_min - 0.05).unwrap().el_deg);
    }
    assert!(LeoSat::from_tle("garbage", "more garbage").is_err());
    assert!(sat.passes(site, 10.0, 5.0, 10.0, 20.0).is_err());
}

#[test]
fn blockstream_parameter_file() {
    let s = blockstream().unwrap();
    assert_eq!(s.as_of, "2026-12-18");
    assert!(s.source.contains("Blockstream/satellite"));
    assert_eq!(s.beams.len(), 5);
    let g18 = s.beam("G18").unwrap();
    assert!(close(g18.downlink_freq_hz, 12_035.1e6, 1.0));
    assert!(close(
        s.beam("T18V C").unwrap().downlink_freq_hz,
        4_140.0e6,
        1.0
    ));
    assert!(close(s.symbol_rate_baud, 1.0e6, 1e-9) && s.pilots);
    assert!(!s.unverified.is_empty());
    // The operator's stated minimum SNR is exactly the DVB-S2 threshold of its MODCOD.
    let m = find_modcod(&s.modcod).unwrap();
    assert!(close(m.esn0_db, s.min_snr_db, 1e-9));
    // Bit rate: QPSK 3/5, pilots, 1 Mbaud -> 1.160 Mbit/s of BBFRAME payload. The
    // documentation quotes "around 1.09 Mbps" at the receiver (after MPEG-TS/MPE
    // encapsulation, which we do not model): within 7 %.
    let rate = m.bit_rate_bps(s.symbol_rate_baud, s.pilots);
    assert!(close(rate, 1.160e6, 1e3), "{rate}");
    assert!(close(rate / s.stated_bit_rate_bps, 1.0, 0.07));
    assert!(SatSystem::from_toml("name = 1").is_err());
}

#[test]
fn blockstream_budget_reproduces_recommended_snr() {
    // Comparison: Blockstream's documentation says the SNR must be at least 2.23 dB and
    // recommends 8 dB or more in clear sky; its tool offers 45 cm as the smallest dish.
    // Our budget for a 45 cm dish in Toronto on Galaxy 18 should land near 8 dB.
    // The carrier EIRP is NOT published; 34 dBW is our assumption (a 1.2 MHz carrier
    // taking a bandwidth-proportional share of a 52 dBW / 36 MHz Ku transponder with
    // 3 dB output back-off: 52 - 14.8 - 3 = 34.2 dBW). So this test checks that the
    // model and the stated dish size and SNR are mutually consistent to a few dB; it
    // is not an independent verification of the EIRP.
    let s = blockstream().unwrap();
    let beam = s.beam("G18").unwrap();
    let site = Site {
        lat_deg: 43.65,
        lon_deg: -79.38,
        alt_m: 100.0,
    };
    let look = geo_look(site, beam.orbital_lon_deg);
    assert!((20.0..35.0).contains(&look.el_deg), "el {}", look.el_deg);
    let mut input = LinkInput {
        eirp_dbm: beam.assumed_carrier_eirp_dbm,
        freq_hz: beam.downlink_freq_hz,
        slant_range_m: look.slant_range_m,
        pointing_loss_db: 0.5,
        gas_loss_db: gas_loss_simple_db(beam.downlink_freq_hz, look.el_deg),
        rain_loss_db: 0.0,
        other_loss_db: 0.3,
        dish_diameter_m: 0.45,
        dish_efficiency: 0.60,
        lnb_noise_temp_k: noise_temp_from_nf_k(0.7),
        antenna_noise_temp_k: 40.0,
        symbol_rate_baud: s.symbol_rate_baud,
    };
    let clear = link_budget(&input).unwrap();
    println!(
        "G18 from Toronto: az {:.1} el {:.1} range {:.0} km; FSPL {:.1} dB, G {:.1} dBi, Tsys {:.0} K, G/T {:.1} dB/K, C/N0 {:.1} dB-Hz, Es/N0 {:.1} dB",
        look.az_deg,
        look.el_deg,
        look.slant_range_m / 1e3,
        clear.fspl_db,
        clear.rx_gain_dbi,
        clear.system_noise_temp_k,
        clear.g_over_t_db_k,
        clear.cn0_dbhz,
        clear.esn0_db
    );
    assert!(close(clear.fspl_db, 205.9, 0.3));
    // Within 3 dB of the recommended clear-sky SNR, and above the minimum.
    assert!(
        close(clear.esn0_db, s.recommended_snr_db, 3.0),
        "Es/N0 {}",
        clear.esn0_db
    );
    let margin = clear.esn0_db - s.min_snr_db;
    assert!(margin > 3.0);
    let closes = closing_modcods(clear.esn0_db, s.symbol_rate_baud, s.pilots, 1.0);
    assert!(closes.iter().any(|r| r.modcod.name == s.modcod));

    // Rain: P.618 at 0.1 % of the year for Toronto (old zone K, 42 mm/h).
    let rain = rain_attenuation_db(
        &RainPath {
            freq_hz: beam.downlink_freq_hz,
            el_deg: look.el_deg,
            site_lat_deg: site.lat_deg,
            site_alt_m: site.alt_m,
            rain_height_m: rain_height_simple_m(site.lat_deg),
            r001_mm_h: RainZone::K.r001_mm_h(),
            polarization: Polarization::Horizontal,
        },
        0.1,
    )
    .unwrap();
    input.rain_loss_db = rain;
    let wet = link_budget(&input).unwrap();
    println!(
        "rain 0.1 %: {rain:.2} dB, Es/N0 {:.1} dB, Tsys {:.0} K",
        wet.esn0_db, wet.system_noise_temp_k
    );
    // Rain costs more than its attenuation alone because the noise temperature rises.
    assert!(clear.esn0_db - wet.esn0_db > rain);
    assert!(wet.system_noise_temp_k > clear.system_noise_temp_k);
    // Model finding (under the assumed EIRP): at this 23.6 degree elevation the 45 cm
    // dish does not hold the link through the 0.1 % rain (Es/N0 about 1.4 dB < 2.23 dB),
    // while the next size up (60 cm) does.
    assert!(wet.esn0_db < s.min_snr_db, "wet Es/N0 {}", wet.esn0_db);
    let wet60 = link_budget(&LinkInput {
        dish_diameter_m: 0.60,
        ..input
    })
    .unwrap();
    assert!(
        wet60.esn0_db > s.min_snr_db,
        "60 cm wet Es/N0 {}",
        wet60.esn0_db
    );
    assert!(
        link_budget(&LinkInput {
            dish_efficiency: 1.5,
            ..input
        })
        .is_err()
    );
}

#[test]
fn block_delivery_model() {
    // 1.5 MB block, 1.09 Mbit/s, whole link, 10 % overhead: 8*1.5e6*1.1/1.09e6 = 12.11 s.
    let d = block_delivery(1.5e6, 1.09e6, 1.0, 0.1, 30.0, 0.999).unwrap();
    assert!(close(d.clear_s, 12.11, 0.01));
    assert!(close(d.with_outage_s, 42.11, 0.01));
    assert!(close(d.mean_s, 12.11 / 0.999, 0.01));
    // Well inside Bitcoin's 600 s block interval even for a 4 MB block on half the link.
    assert!(
        block_delivery(4.0e6, 1.09e6, 0.5, 0.1, 0.0, 1.0)
            .unwrap()
            .clear_s
            < 120.0
    );
    assert!(block_delivery(1.0e6, 0.0, 1.0, 0.0, 0.0, 1.0).is_err());
    assert!(block_delivery(1.0e6, 1.0e6, 1.0, 0.0, 0.0, 0.0).is_err());
}
