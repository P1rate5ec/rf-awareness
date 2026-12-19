//! Wrapper API, error codes, warning flags and robustness (no panics on bad input).

use itm_ntia::reference::{itm_area_cr, itm_area_tls, itm_p2p_cr, itm_p2p_tls, itm_p2p_tls_ex};
use itm_ntia::{
    AreaParams, Climate, CommonParams, ErrorCode, ItmError, ModeOfVariability, P2pParams,
    Polarization, PropagationMode, SitingCriteria, Variability, Warnings, area, p2p,
};

const PFL_TXT: &str = include_str!("fixtures/cmd_examples/pfl.txt");

fn example_pfl() -> Vec<f64> {
    PFL_TXT
        .split(',')
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(|s| s.parse().unwrap())
        .collect()
}

fn flat(n: usize) -> Vec<f64> {
    vec![100.0; n]
}

#[test]
fn defaults_are_as_documented() {
    let p = P2pParams::new(10.0, 2.0, 900.0e6);
    assert_eq!(p.climate, Climate::ContinentalTemperate);
    assert_eq!(p.n_0, 301.0);
    assert_eq!(p.polarization, Polarization::Vertical);
    assert_eq!(p.epsilon, 15.0);
    assert_eq!(p.sigma, 0.005);
    assert_eq!(p.mode_of_variability, ModeOfVariability::Broadcast);
    assert_eq!(p.mdvar(), 3);
    assert_eq!(p.variability, Variability::default());
    let mut q = p;
    q.eliminate_location_variability = true;
    q.eliminate_situation_variability = true;
    q.mode_of_variability = ModeOfVariability::Mobile;
    assert_eq!(q.mdvar(), 32);
}

#[test]
fn wrapper_matches_reference_example() {
    // NTIA cmd_examples/o_p2ptls.txt: 114.5 dB, free space 114.5 dB, line of sight.
    let pfl = example_pfl();
    let mut p = P2pParams::new(15.0, 3.0, 3500.0e6);
    p.mode_of_variability = ModeOfVariability::Accidental;
    let r = p2p(&pfl[2..], pfl[1], &p).unwrap();
    assert!((r.loss_db - 114.5).abs() < 0.05);
    assert!((r.free_space_loss_db - 114.5).abs() < 0.05);
    assert_eq!(r.mode, PropagationMode::LineOfSight);
    assert!(r.warnings.is_empty());
    assert!((r.intermediate.d_km - 3.635).abs() < 0.0005);

    // Same through confidence/reliability: o_p2pcr_tbl.txt, reliability 90, confidence 90.
    p.variability = Variability::Cr {
        confidence_pct: 90.0,
        reliability_pct: 90.0,
    };
    let r = p2p(&pfl[2..], pfl[1], &p).unwrap();
    assert!((r.loss_db - 129.3).abs() < 0.051);
}

#[test]
fn area_wrapper_matches_reference_example() {
    // NTIA cmd_examples/o_areatls.txt: 134.5 dB, A_ref 11.2 dB.
    let mut common = CommonParams::new(15.0, 3.0, 3500.0e6);
    common.mode_of_variability = ModeOfVariability::Accidental;
    let r = area(&AreaParams {
        common,
        distance_m: 10_000.0,
        delta_h_m: 20.0,
        tx_siting: SitingCriteria::Random,
        rx_siting: SitingCriteria::Random,
    })
    .unwrap();
    assert!((r.loss_db - 134.5).abs() < 0.051);
    assert!((r.reference_attenuation_db - 11.2).abs() < 0.051);
}

#[test]
fn non_ex_entry_points_agree_with_ex() {
    let pfl = example_pfl();
    let ex = itm_p2p_tls_ex(
        15.0, 3.0, &pfl, 5, 301.0, 3500.0, 1, 15.0, 0.005, 1, 20.0, 50.0, 70.0,
    )
    .unwrap();
    let (a, w) = itm_p2p_tls(
        15.0, 3.0, &pfl, 5, 301.0, 3500.0, 1, 15.0, 0.005, 1, 20.0, 50.0, 70.0,
    )
    .unwrap();
    assert_eq!(a, ex.a_db);
    assert_eq!(w, ex.warnings);
    // CR is TLS with time = reliability, location = 50, situation = confidence.
    let (a_cr, _) = itm_p2p_cr(
        15.0, 3.0, &pfl, 5, 301.0, 3500.0, 1, 15.0, 0.005, 1, 70.0, 20.0,
    )
    .unwrap();
    assert_eq!(a_cr, ex.a_db);
    let (a1, _) = itm_area_tls(
        15.0, 3.0, 0, 0, 10.0, 20.0, 5, 301.0, 3500.0, 1, 15.0, 0.005, 1, 20.0, 50.0, 70.0,
    )
    .unwrap();
    let (a2, _) = itm_area_cr(
        15.0, 3.0, 0, 0, 10.0, 20.0, 5, 301.0, 3500.0, 1, 15.0, 0.005, 1, 70.0, 20.0,
    )
    .unwrap();
    assert_eq!(a1, a2);
}

/// Runs the reference P2P entry point with one input changed from a valid baseline.
fn p2p_err(f: impl Fn(&mut [f64; 9], &mut [i32; 3])) -> ItmError {
    // h_tx, h_rx, n_0, f, eps, sigma, time, loc, sit ; climate, pol, mdvar
    let mut x = [10.0, 2.0, 301.0, 900.0, 15.0, 0.005, 50.0, 50.0, 50.0];
    let mut k = [5, 1, 3];
    f(&mut x, &mut k);
    let mut pfl = vec![99.0, 100.0];
    pfl.extend(flat(100));
    itm_p2p_tls_ex(
        x[0], x[1], &pfl, k[0], x[2], x[3], k[1], x[4], x[5], k[2], x[6], x[7], x[8],
    )
    .unwrap_err()
}

#[test]
fn error_codes_match_reference() {
    let cases: [(ItmError, ErrorCode, i32); 14] = [
        (
            p2p_err(|x, _| x[0] = 0.4),
            ErrorCode::TxTerminalHeight,
            1000,
        ),
        (
            p2p_err(|x, _| x[0] = 3000.1),
            ErrorCode::TxTerminalHeight,
            1000,
        ),
        (
            p2p_err(|x, _| x[1] = 0.4),
            ErrorCode::RxTerminalHeight,
            1001,
        ),
        (
            p2p_err(|_, k| k[0] = 0),
            ErrorCode::InvalidRadioClimate,
            1002,
        ),
        (
            p2p_err(|_, k| k[0] = 8),
            ErrorCode::InvalidRadioClimate,
            1002,
        ),
        (p2p_err(|x, _| x[6] = 0.0), ErrorCode::InvalidTime, 1003),
        (
            p2p_err(|x, _| x[7] = 100.0),
            ErrorCode::InvalidLocation,
            1004,
        ),
        (
            p2p_err(|x, _| x[8] = 100.0),
            ErrorCode::InvalidSituation,
            1005,
        ),
        (p2p_err(|x, _| x[2] = 249.0), ErrorCode::Refractivity, 1008),
        (p2p_err(|x, _| x[3] = 19.0), ErrorCode::Frequency, 1009),
        (p2p_err(|_, k| k[1] = 2), ErrorCode::Polarization, 1010),
        (p2p_err(|x, _| x[4] = 0.9), ErrorCode::Epsilon, 1011),
        (p2p_err(|x, _| x[5] = 0.0), ErrorCode::Sigma, 1012),
        (p2p_err(|_, k| k[2] = 4), ErrorCode::Mdvar, 1014),
    ];
    for (got, want, code) in cases {
        assert_eq!(got, ItmError::Reference(want));
        assert_eq!(got.code(), Some(code));
    }
    // Order of checks: situation is tested before time, as in ValidateInputs.cpp.
    assert_eq!(
        p2p_err(|x, _| {
            x[6] = 0.0;
            x[8] = 0.0;
        }),
        ItmError::Reference(ErrorCode::InvalidSituation)
    );
}

#[test]
fn cr_error_codes_are_translated() {
    let mut pfl = vec![99.0, 100.0];
    pfl.extend(flat(100));
    let e = itm_p2p_cr(
        10.0, 2.0, &pfl, 5, 301.0, 900.0, 1, 15.0, 0.005, 3, 100.0, 50.0,
    );
    assert_eq!(e.unwrap_err().code(), Some(1006));
    let e = itm_p2p_cr(
        10.0, 2.0, &pfl, 5, 301.0, 900.0, 1, 15.0, 0.005, 3, 50.0, 0.0,
    );
    assert_eq!(e.unwrap_err().code(), Some(1007));
    let e = itm_area_cr(
        10.0, 2.0, 0, 0, 10.0, 20.0, 5, 301.0, 900.0, 1, 15.0, 0.005, 3, 0.0, 50.0,
    );
    assert_eq!(e.unwrap_err().code(), Some(1006));
}

#[test]
fn area_error_codes_match_reference() {
    let run = |tx: i32, rx: i32, d: f64, dh: f64, sigma: f64, f: f64| {
        itm_area_tls(
            10.0, 2.0, tx, rx, d, dh, 5, 301.0, f, 0, 15.0, sigma, 3, 50.0, 50.0, 50.0,
        )
    };
    assert_eq!(
        run(0, 0, 0.0, 20.0, 0.005, 900.0).unwrap_err().code(),
        Some(1017)
    );
    assert_eq!(
        run(0, 0, 10.0, -1.0, 0.005, 900.0).unwrap_err().code(),
        Some(1018)
    );
    assert_eq!(
        run(3, 0, 10.0, 20.0, 0.005, 900.0).unwrap_err().code(),
        Some(1019)
    );
    assert_eq!(
        run(0, -1, 10.0, 20.0, 0.005, 900.0).unwrap_err().code(),
        Some(1020)
    );
    // A very conductive ground at the lowest frequency is still a valid input.
    assert!(run(0, 0, 10.0, 20.0, 50.0, 20.0).is_ok());
}

#[test]
fn surface_refractivity_and_internal_checks() {
    // A path at about 4 km above sea level: N_s = 301 exp(-4000/9460) = 197 < 250
    // gives the surface refractivity warning (0x4000).
    let mut pfl = vec![99.0, 100.0];
    pfl.extend(vec![4000.0; 100]);
    let out = itm_p2p_tls_ex(
        10.0, 2.0, &pfl, 5, 301.0, 900.0, 1, 15.0, 0.005, 3, 50.0, 50.0, 50.0,
    )
    .unwrap();
    assert!(out.warnings.contains(Warnings::SURFACE_REFRACTIVITY));
    assert_eq!(out.return_code(), 1);
    assert!((out.inter_values.n_s - 301.0 * (-4000.0f64 / 9460.0).exp()).abs() < 1e-9);

    // At about 7 km: N_s = 143.6 < 150 gives ERROR__SURFACE_REFRACTIVITY_SMALL.
    let mut pfl = vec![99.0, 100.0];
    pfl.extend(vec![7000.0; 100]);
    let e = itm_p2p_tls_ex(
        10.0, 2.0, &pfl, 5, 301.0, 900.0, 1, 15.0, 0.005, 3, 50.0, 50.0, 50.0,
    )
    .unwrap_err();
    assert_eq!(e, ItmError::Reference(ErrorCode::SurfaceRefractivitySmall));
}

#[test]
fn warning_flags() {
    let mut pfl = vec![99.0, 100.0];
    pfl.extend(flat(100));
    // Low terminals and a frequency near the limit.
    let out = itm_p2p_tls_ex(
        0.6, 0.7, &pfl, 5, 301.0, 30.0, 1, 15.0, 0.005, 3, 50.0, 50.0, 50.0,
    )
    .unwrap();
    for w in [
        Warnings::TX_TERMINAL_HEIGHT,
        Warnings::RX_TERMINAL_HEIGHT,
        Warnings::FREQUENCY,
    ] {
        assert!(out.warnings.contains(w), "{:?}", out.warnings);
    }
    // Extreme variability: 99.95 % is beyond |z| = 3.10.
    let out = itm_p2p_tls_ex(
        10.0, 2.0, &pfl, 5, 301.0, 900.0, 1, 15.0, 0.005, 3, 99.95, 50.0, 50.0,
    )
    .unwrap();
    assert_eq!(out.warnings, Warnings::EXTREME_VARIABILITIES);
    assert_eq!(out.warnings.bits(), 0x2000);
    assert_eq!(
        out.warnings.names().collect::<Vec<_>>(),
        ["EXTREME_VARIABILITIES"]
    );
    // Short path (under 1 km): 0x0040.
    let mut short = vec![5.0, 100.0];
    short.extend(flat(6));
    let out = itm_p2p_tls_ex(
        10.0, 2.0, &short, 5, 301.0, 900.0, 1, 15.0, 0.005, 3, 50.0, 50.0, 50.0,
    )
    .unwrap();
    assert!(out.warnings.contains(Warnings::PATH_DISTANCE_TOO_SMALL_2));
    // Very long area path: both distance warnings.
    let (_, w) = itm_area_tls(
        10.0, 2.0, 0, 0, 2500.0, 20.0, 5, 301.0, 900.0, 1, 15.0, 0.005, 3, 50.0, 50.0, 50.0,
    )
    .unwrap();
    assert!(w.contains(Warnings::PATH_DISTANCE_TOO_BIG_1 | Warnings::PATH_DISTANCE_TOO_BIG_2));
}

#[test]
fn malformed_profiles_are_rejected_not_panicking() {
    let p = P2pParams::new(10.0, 2.0, 900.0e6);
    assert_eq!(p2p(&[], 100.0, &p), Err(ItmError::InvalidProfile));
    assert_eq!(p2p(&[1.0], 100.0, &p), Err(ItmError::InvalidProfile));
    assert_eq!(p2p(&flat(50), 0.0, &p), Err(ItmError::InvalidProfile));
    assert_eq!(p2p(&flat(50), f64::NAN, &p), Err(ItmError::InvalidProfile));
    let mut h = flat(50);
    h[7] = f64::INFINITY;
    assert_eq!(p2p(&h, 100.0, &p), Err(ItmError::InvalidProfile));
    // Header claims more points than the slice holds.
    let run = |pfl: &[f64]| {
        itm_p2p_tls_ex(
            10.0, 2.0, pfl, 5, 301.0, 900.0, 1, 15.0, 0.005, 3, 50.0, 50.0, 50.0,
        )
    };
    assert_eq!(run(&[10.0, 100.0, 1.0, 2.0]), Err(ItmError::InvalidProfile));
    assert_eq!(run(&[]), Err(ItmError::InvalidProfile));
    assert_eq!(
        run(&[2.5, 100.0, 1.0, 2.0, 3.0, 4.0]),
        Err(ItmError::InvalidProfile)
    );
    // NaN inputs are rejected with the matching range error.
    let mut q = p;
    q.h_tx_m = f64::NAN;
    assert_eq!(p2p(&flat(50), 100.0, &q).unwrap_err().code(), Some(1000));
}

/// SplitMix64, so the sweep is deterministic and needs no dependency.
struct SplitMix64(u64);
impl SplitMix64 {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    fn unit(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.unit()
    }
}

#[test]
fn random_sweep_never_panics_and_is_deterministic() {
    let run = |seed: u64| {
        let mut rng = SplitMix64(seed);
        let mut acc = Vec::new();
        for _ in 0..3000 {
            let n = 2 + (rng.next() % 400) as usize;
            let spacing = rng.range(1.0, 2000.0);
            let rough = rng.range(0.0, 300.0);
            let mut h = 500.0;
            let heights: Vec<f64> = (0..n)
                .map(|_| {
                    h = (h + rng.range(-rough, rough)).clamp(0.0, 3000.0);
                    h
                })
                .collect();
            let mut p = P2pParams::new(
                rng.range(0.5, 300.0),
                rng.range(0.5, 300.0),
                rng.range(20.0e6, 20.0e9),
            );
            p.climate = match rng.next() % 7 {
                0 => Climate::Equatorial,
                1 => Climate::ContinentalSubtropical,
                2 => Climate::MaritimeSubtropical,
                3 => Climate::Desert,
                4 => Climate::ContinentalTemperate,
                5 => Climate::MaritimeTemperateOverLand,
                _ => Climate::MaritimeTemperateOverSea,
            };
            p.polarization = if rng.next() % 2 == 0 {
                Polarization::Horizontal
            } else {
                Polarization::Vertical
            };
            p.mode_of_variability = match rng.next() % 4 {
                0 => ModeOfVariability::SingleMessage,
                1 => ModeOfVariability::Accidental,
                2 => ModeOfVariability::Mobile,
                _ => ModeOfVariability::Broadcast,
            };
            p.eliminate_location_variability = rng.next() % 2 == 0;
            p.variability = Variability::Tls {
                time_pct: rng.range(0.1, 99.9),
                location_pct: rng.range(0.1, 99.9),
                situation_pct: rng.range(0.1, 99.9),
            };
            match p2p(&heights, spacing, &p) {
                Ok(r) => {
                    assert!(r.loss_db.is_finite());
                    assert!(r.reference_attenuation_db >= 0.0);
                    assert_ne!(r.mode, PropagationMode::NotSet);
                    acc.push(r.loss_db.to_bits());
                }
                Err(e) => acc.push(u64::from(e.code().unwrap_or(0).unsigned_abs())),
            }
        }
        acc
    };
    let a = run(42);
    assert_eq!(a, run(42));
    // Most random cases must produce a prediction, not an error.
    let ok = a.iter().filter(|&&v| v > 100_000).count();
    assert!(ok > 2500, "only {ok} of 3000 succeeded");
}

#[test]
fn physical_sanity() {
    // A hill in the middle of a 20 km path adds loss over flat ground. Note that ITM's
    // "mode" is decided by distance against the smooth-earth horizon distance of the
    // effective heights, not by geometric obstruction, so it is not asserted here.
    let n = 201;
    let flat_profile = flat(n);
    let mut hill = flat(n);
    for (i, h) in hill.iter_mut().enumerate() {
        let x = (i as f64 - 100.0) / 15.0;
        *h += 400.0 * (-x * x).exp();
    }
    let p = P2pParams::new(20.0, 5.0, 450.0e6);
    let a = p2p(&flat_profile, 100.0, &p).unwrap();
    let b = p2p(&hill, 100.0, &p).unwrap();
    assert_eq!(a.mode, PropagationMode::LineOfSight);
    println!("flat {a:?}\nhill {b:?}");
    assert!(
        b.loss_db > a.loss_db + 15.0,
        "{} vs {}",
        b.loss_db,
        a.loss_db
    );
    // Free-space loss, 20 km at 450 MHz: 32.45 + 20 log10(450) + 20 log10(20) = 111.53 dB.
    assert!((a.free_space_loss_db - 111.535).abs() < 0.01);
    // A higher required reliability can only increase the predicted loss.
    let mut q = p;
    q.variability = Variability::Cr {
        confidence_pct: 50.0,
        reliability_pct: 99.0,
    };
    assert!(p2p(&hill, 100.0, &q).unwrap().loss_db > b.loss_db);
}

#[cfg(feature = "serde")]
#[test]
fn types_implement_serde() {
    fn assert_serde<T: serde::Serialize + for<'a> serde::Deserialize<'a>>() {}
    assert_serde::<P2pParams>();
    assert_serde::<AreaParams>();
    assert_serde::<itm_ntia::ItmResult>();
    assert_serde::<ItmError>();
    assert_serde::<Warnings>();
}
