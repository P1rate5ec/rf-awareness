//! Numeric checks of every model against published reference values or values worked
//! by hand from the standard's formulas (the arithmetic is shown in the comments).

use propagation::{
    AerialScenario, BsEnd, Composite, DiffractionMethod, Endpoint, Environment, FreeSpace,
    LinkBudgetInput, LogDistance, LosMode, PathInput, PathModel, Profile, PropError, Scenario,
    TerrainDiffraction, Tr36777, Tr38901, TwoRay, bullington_loss_db, default_model_for,
    dominant_edge, free_space_loss_db, knife_edge_loss_db, knife_edge_v, tr36777, tr38901,
};

fn close(got: f64, want: f64, tol: f64) {
    assert!(
        (got - want).abs() <= tol,
        "got {got}, want {want} +/- {tol}"
    );
}

// ------------------------------------------------------------------------- free space

/// Friis: FSPL[dB] = 32.45 + 20 log10(f[MHz]) + 20 log10(d[km]) (ITU-R P.525).
#[test]
fn friis_reference_values() {
    close(free_space_loss_db(1_000.0, 1e9), 92.45, 0.01);
    close(free_space_loss_db(1_000.0, 2.4e9), 100.05, 0.01);
    close(free_space_loss_db(100_000.0, 100e6), 112.45, 0.01);
    // Geostationary slant range 35 786 km at 12 GHz: 205.1 dB (standard Ku-band figure).
    close(free_space_loss_db(35_786e3, 12e9), 205.1, 0.05);
    // 6 dB per doubling of distance or of frequency.
    close(
        free_space_loss_db(2_000.0, 1e9) - free_space_loss_db(1_000.0, 1e9),
        6.0206,
        1e-3,
    );
}

#[test]
fn free_space_model_uses_slant_distance_and_reports_delay() {
    let input = PathInput::from_distance(3_000.0, 2.4e9, 4_002.0, 2.0);
    close(input.distance_2d_m(), 3_000.0, 1e-6);
    close(input.distance_3d_m(), 5_000.0, 1e-6);
    let r = FreeSpace.path_loss(&input).unwrap();
    close(r.loss_db, free_space_loss_db(5_000.0, 2.4e9), 1e-9);
    close(r.delay_s, 5_000.0 / 299_792_458.0, 1e-15);
    close(r.distance_m, 3_000.0, 1e-6);
    assert!(r.los);
    assert_eq!(r.components.len(), 1);
}

#[test]
fn real_coordinates_give_geodesic_distance() {
    // Toronto (CN Tower) to Ajax, Ontario: about 37 km.
    let tx = Endpoint::new(43.6426, -79.3871, 300.0);
    let rx = Endpoint::new(43.85, -79.03, 10.0);
    let input = PathInput::new(tx, rx, 915e6);
    let d = input.distance_2d_m();
    assert!((36_000.0..39_000.0).contains(&d), "d = {d}");
    let r = FreeSpace.path_loss(&input).unwrap();
    close(
        r.loss_db,
        32.45 + 20.0 * 915f64.log10() + 20.0 * (d.hypot(290.0) / 1e3).log10(),
        0.01,
    );
}

#[test]
fn invalid_inputs_are_errors_not_panics() {
    let same = PathInput::new(
        Endpoint::new(1.0, 1.0, 2.0),
        Endpoint::new(1.0, 1.0, 2.0),
        1e9,
    );
    assert!(matches!(
        FreeSpace.path_loss(&same),
        Err(PropError::InvalidInput(_))
    ));
    let mut bad = PathInput::from_distance(100.0, 0.0, 2.0, 2.0);
    assert!(FreeSpace.path_loss(&bad).is_err());
    bad.freq_hz = f64::NAN;
    assert!(Tr38901::new(Scenario::UMa).path_loss(&bad).is_err());
    let no_profile = PathInput::from_distance(1_000.0, 1e9, 10.0, 10.0);
    assert!(matches!(
        TerrainDiffraction::default().path_loss(&no_profile),
        Err(PropError::MissingProfile(_))
    ));
    assert!(
        TwoRay::default()
            .path_loss(&PathInput::from_distance(100.0, 1e9, 0.0, 2.0))
            .is_err()
    );
}

// ----------------------------------------------------------------------- log-distance

#[test]
fn log_distance_slope_and_reference() {
    let m = LogDistance::new(3.5);
    let at = |d: f64| {
        m.path_loss(&PathInput::from_distance(d, 2.4e9, 1.5, 1.5))
            .unwrap()
            .loss_db
    };
    // Reference: free space at 1 m and 2.4 GHz = 40.05 dB.
    close(at(1.0), 40.05, 0.01);
    close(at(100.0) - at(10.0), 35.0, 1e-9);
    // n = 2 reproduces free space.
    let fs = LogDistance::new(2.0);
    let input = PathInput::from_distance(750.0, 5.8e9, 1.5, 1.5);
    close(
        fs.path_loss(&input).unwrap().loss_db,
        FreeSpace.path_loss(&input).unwrap().loss_db,
        1e-9,
    );
    // Explicit reference loss.
    let custom = LogDistance {
        reference_distance_m: 100.0,
        reference_loss_db: Some(80.0),
        ..LogDistance::new(4.0)
    };
    close(
        custom
            .path_loss(&PathInput::from_distance(1_000.0, 1e9, 1.5, 1.5))
            .unwrap()
            .loss_db,
        120.0,
        1e-6,
    );
}

#[test]
fn log_distance_shadowing_is_seeded_and_has_the_right_spread() {
    let median = LogDistance::new(3.0);
    let shadowed = median.with_shadowing(8.0, 1234);
    let mut draws = Vec::new();
    for i in 0..4000 {
        let input = PathInput::from_distance(500.0 + f64::from(i), 915e6, 10.0, 1.5);
        let a = shadowed.path_loss(&input).unwrap();
        let b = shadowed.path_loss(&input).unwrap();
        assert_eq!(
            a.loss_db.to_bits(),
            b.loss_db.to_bits(),
            "same link, same draw"
        );
        draws.push(a.loss_db - median.path_loss(&input).unwrap().loss_db);
        close(
            a.component("shadowing").unwrap(),
            *draws.last().unwrap(),
            1e-9,
        );
    }
    let n = draws.len() as f64;
    let mean = draws.iter().sum::<f64>() / n;
    let sd = (draws.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / n).sqrt();
    assert!(mean.abs() < 0.5, "mean = {mean}");
    assert!((sd - 8.0).abs() < 0.4, "sd = {sd}");
    // A different seed gives different draws.
    let other = median.with_shadowing(8.0, 99);
    let input = PathInput::from_distance(500.0, 915e6, 10.0, 1.5);
    assert_ne!(
        other.path_loss(&input).unwrap().loss_db,
        shadowed.path_loss(&input).unwrap().loss_db
    );
}

// ---------------------------------------------------------------------------- two-ray

#[test]
fn two_ray_far_field_follows_the_fourth_power_law() {
    // Beyond the crossover the exact model converges to 40 log d - 20 log(ht hr)
    // (Rappaport, Wireless Communications, eq. 4.52 with unit gains).
    let (ht, hr, f) = (30.0, 1.5, 900e6);
    let dc = TwoRay::crossover_distance_m(f, ht, hr);
    close(
        dc,
        4.0 * std::f64::consts::PI * 45.0 / (299_792_458.0 / f),
        1e-9,
    );
    for d in [20.0 * dc, 50.0 * dc] {
        let exact = TwoRay::default()
            .path_loss(&PathInput::from_distance(d, f, ht, hr))
            .unwrap();
        let want = 40.0 * d.log10() - 20.0 * (ht * hr).log10();
        close(exact.loss_db, want, 0.1);
        let asym = TwoRay::asymptotic()
            .path_loss(&PathInput::from_distance(d, f, ht, hr))
            .unwrap();
        close(asym.loss_db, want, 1e-6);
    }
    // 12 dB per doubling of distance in that region.
    let at = |d: f64| {
        TwoRay::asymptotic()
            .path_loss(&PathInput::from_distance(d, f, ht, hr))
            .unwrap()
            .loss_db
    };
    close(at(40.0 * dc) - at(20.0 * dc), 12.04, 0.01);
}

#[test]
fn two_ray_near_field_oscillates_around_free_space() {
    let (ht, hr, f) = (30.0, 1.5, 900e6);
    let dc = TwoRay::crossover_distance_m(f, ht, hr);
    let (mut lo, mut hi) = (f64::MAX, f64::MIN);
    let mut d = 50.0;
    while d < dc / 2.0 {
        let r = TwoRay::default()
            .path_loss(&PathInput::from_distance(d, f, ht, hr))
            .unwrap();
        let rel = r.component("ground_reflection").unwrap();
        lo = lo.min(rel);
        hi = hi.max(rel);
        assert!(rel <= TwoRay::MAX_NULL_DB);
        d += 0.25;
    }
    // Constructive peaks approach -6 dB (field doubling), nulls are deep.
    assert!((-6.03..=-5.0).contains(&lo), "lo = {lo}");
    assert!(hi > 15.0, "hi = {hi}");
    // The asymptotic variant is monotonic over the whole range.
    let mut prev = 0.0;
    let mut d = 10.0;
    while d < 20.0 * dc {
        let l = TwoRay::asymptotic()
            .path_loss(&PathInput::from_distance(d, f, ht, hr))
            .unwrap()
            .loss_db;
        assert!(l >= prev - 1e-9, "d = {d}");
        prev = l;
        d *= 1.05;
    }
}

// ------------------------------------------------------------------- P.526 diffraction

/// Exact knife-edge loss from the Fresnel integrals (P.526-15 eq. 27 to 30), integrated
/// numerically here as an independent check of the eq. 31 approximation:
/// J(v) = -20 log10( sqrt((1 - C - S)^2 + (C - S)^2) / 2 ).
fn exact_knife_edge_db(v: f64) -> f64 {
    let n = 200_000;
    let (mut c, mut s) = (0.0, 0.0);
    let h = v / f64::from(n);
    for i in 0..n {
        let t = (f64::from(i) + 0.5) * h;
        let a = std::f64::consts::FRAC_PI_2 * t * t;
        c += a.cos() * h;
        s += a.sin() * h;
    }
    -20.0 * (((1.0 - c - s).powi(2) + (c - s).powi(2)).sqrt() / 2.0).log10()
}

#[test]
fn knife_edge_j_of_v_reference_values() {
    // Grazing incidence: exactly half the field, 6.02 dB (P.526-15 section 4.1, Fig. 9).
    close(knife_edge_loss_db(0.0), 6.02, 0.02);
    close(exact_knife_edge_db(0.0), 6.0206, 1e-4);
    // Below v = -0.78 the loss is taken as zero; the formula is continuous there.
    assert_eq!(knife_edge_loss_db(-0.78), 0.0);
    assert_eq!(knife_edge_loss_db(-3.0), 0.0);
    close(knife_edge_loss_db(-0.779), 0.0, 0.02);
    // Rappaport, Wireless Communications 2nd ed., Example 4.7: v = 2.74 gives 21.7 dB
    // with the Lee approximation (22 dB read from the curve).
    close(knife_edge_loss_db(2.74), 21.7, 0.1);
    // For large v the exact loss tends to 20 log10(sqrt(2) pi v) = 12.95 + 20 log10(v);
    // equation (31) sits 0.1 dB under that asymptote.
    close(knife_edge_loss_db(10.0), 12.95 + 20.0, 0.15);
    // Against the exact Fresnel-integral value across the useful range. In the shadow
    // region the approximation is within 0.15 dB; in the lit region the exact curve
    // ripples around 0 dB and the approximation smooths it.
    for v in [0.0, 0.5, 1.0, 1.5, 2.0, 2.4, 3.0, 4.0, 5.0, 8.0] {
        close(knife_edge_loss_db(v), exact_knife_edge_db(v), 0.15);
    }
    for v in [-0.7, -0.5, -0.25] {
        close(knife_edge_loss_db(v), exact_knife_edge_db(v), 0.6);
    }
    // Monotonic in v.
    let mut prev = 0.0;
    for i in -100..600 {
        let j = knife_edge_loss_db(f64::from(i) * 0.01);
        assert!(j >= prev);
        prev = j;
    }
}

/// A flat profile with one sharp obstacle. Antennas at 0 m AGL so the obstacle height is
/// the height above the direct ray; k is made huge to remove the earth bulge.
fn one_hill(total_m: f64, at: usize, n: usize, height_m: f64) -> Profile {
    let mut h = vec![0.0; n];
    h[at] = height_m;
    Profile::from_heights(total_m, &h)
}

const NO_BULGE: f64 = 1e9;

#[test]
fn rappaport_example_4_7_single_knife_edge() {
    // lambda = 1/3 m, d1 = d2 = 1 km. (a) h = 25 m: v = 2.74, loss 21.7 dB.
    // (b) h = 0: v = 0, 6 dB. (c) h = -25 m: v = -2.74, about 0 dB.
    let f = 299_792_458.0 * 3.0;
    close(knife_edge_v(25.0, 1_000.0, 1_000.0, f), 2.74, 0.005);
    let model = TerrainDiffraction {
        method: DiffractionMethod::SingleKnifeEdge,
        k_factor: NO_BULGE,
    };
    for (h, v, loss, los) in [(25.0, 2.74, 21.7, false), (-25.0, -2.74, 0.0, true)] {
        let p = one_hill(2_000.0, 100, 201, h);
        // Lift the end points instead of digging a hole for case (c): same geometry.
        let edge = dominant_edge(&p, 0.0, 0.0, f, NO_BULGE).unwrap();
        if h > 0.0 {
            assert_eq!(edge.index, 100);
            close(edge.v, v, 0.005);
        }
        let input = PathInput::from_distance(2_000.0, f, 1e-9, 1e-9).with_profile(p);
        let r = model.path_loss(&input).unwrap();
        if h > 0.0 {
            close(r.component("diffraction").unwrap(), loss, 0.1);
            assert_eq!(r.los, los);
            close(
                r.loss_db,
                free_space_loss_db(2_000.0, f) + r.component("diffraction").unwrap(),
                1e-9,
            );
        }
    }
    // Case (c) with a real clear path: antennas 25 m above a flat profile.
    let flat = Profile::from_heights(2_000.0, &vec![0.0; 201]);
    let input = PathInput::from_distance(2_000.0, f, 25.0, 25.0).with_profile(flat);
    let r = model.path_loss(&input).unwrap();
    assert!(r.los);
    close(r.component("diffraction").unwrap(), 0.0, 1e-12);
    close(
        dominant_edge(input.profile.as_ref().unwrap(), 25.0, 25.0, f, NO_BULGE)
            .unwrap()
            .v,
        -2.74,
        0.01,
    );
}

#[test]
fn bullington_reduces_to_one_edge_plus_the_p526_correction() {
    // One obstacle that blocks the path: the Bullington point is the obstacle itself, so
    // L = J(v) + (1 - exp(-J/6)) * (10 + 0.02 d[km])   (P.526-15 eq. 69 and 70).
    let f = 1e9;
    let p = one_hill(20_000.0, 80, 201, 60.0);
    let v = knife_edge_v(60.0, 8_000.0, 12_000.0, f);
    let j = knife_edge_loss_db(v);
    let want = j + (1.0 - (-j / 6.0).exp()) * (10.0 + 0.02 * 20.0);
    close(
        bullington_loss_db(&p, 0.0, 0.0, f, NO_BULGE).unwrap(),
        want,
        1e-6,
    );
    // Hand value: v = 60 * sqrt(2 / 0.29979 * (1/8000 + 1/12000)) = 2.236;
    // J = 6.9 + 20 log10(sqrt(2.136^2 + 1) + 2.136) = 6.9 + 20 log10(4.4945) = 19.95 dB;
    // total 19.95 + (1 - exp(-3.326)) * 10.4 = 19.95 + 0.9641 * 10.4 = 29.98 dB.
    close(v, 2.236, 0.002);
    close(j, 19.95, 0.02);
    close(want, 29.98, 0.03);
}

#[test]
fn bullington_two_edges_uses_the_horizon_ray_intersection() {
    // Two equal 50 m edges at 5 km and 15 km of a 20 km path, antennas at ground level:
    // horizon rays have slopes +/- 50/5000, meet at mid-path at 100 m.
    let f = 300e6;
    let mut h = vec![0.0; 201];
    h[50] = 50.0;
    h[150] = 50.0;
    let p = Profile::from_heights(20_000.0, &h);
    let v = knife_edge_v(100.0, 10_000.0, 10_000.0, f);
    let j = knife_edge_loss_db(v);
    let want = j + (1.0 - (-j / 6.0).exp()) * 10.4;
    let got = bullington_loss_db(&p, 0.0, 0.0, f, NO_BULGE).unwrap();
    close(got, want, 1e-6);
    // More than the single dominant edge alone.
    let single = knife_edge_loss_db(dominant_edge(&p, 0.0, 0.0, f, NO_BULGE).unwrap().v);
    assert!(got > single + 3.0, "got {got}, single {single}");
}

#[test]
fn diffraction_clear_path_is_lossless_and_loss_grows_with_obstruction() {
    let f = 2.4e9;
    let flat = Profile::from_heights(5_000.0, &vec![100.0; 101]);
    let input = PathInput::from_distance(5_000.0, f, 50.0, 50.0).with_profile(flat);
    for m in [
        TerrainDiffraction::bullington(),
        TerrainDiffraction::single_knife_edge(),
    ] {
        let r = m.path_loss(&input).unwrap();
        close(r.component("diffraction").unwrap(), 0.0, 1e-9);
        assert!(r.los);
        close(r.loss_db, free_space_loss_db(5_000.0, f), 1e-9);
    }
    // Raising a hill never reduces the loss; raising the antennas never increases it.
    for m in [
        TerrainDiffraction::bullington(),
        TerrainDiffraction::single_knife_edge(),
    ] {
        let mut prev = -1.0;
        for hill in 0..60 {
            let p = one_hill(5_000.0, 40, 101, f64::from(hill) * 2.0);
            let l = m
                .path_loss(&PathInput::from_distance(5_000.0, f, 10.0, 10.0).with_profile(p))
                .unwrap()
                .loss_db;
            assert!(l >= prev - 1e-9, "{} hill {hill}", m.name());
            prev = l;
        }
        let mut prev = f64::MAX;
        for mast in 1..40 {
            let p = one_hill(5_000.0, 40, 101, 40.0);
            let l = m
                .path_loss(
                    &PathInput::from_distance(5_000.0, f, f64::from(mast) * 2.0, 10.0)
                        .with_profile(p),
                )
                .unwrap()
                .component("diffraction")
                .unwrap();
            assert!(l <= prev + 1e-9, "{} mast {mast}", m.name());
            prev = l;
        }
    }
}

#[test]
fn earth_curvature_alone_obstructs_long_paths() {
    // Smooth sea, two 30 m masts: horizon sum is 45.2 km at k = 4/3. At 80 km the bulge
    // blocks the path; with k = 4/3 the mid-path bulge is 80^2 / (8 * 8495) = 94.2 m.
    let p = Profile::from_heights(80_000.0, &vec![0.0; 801]);
    let input = PathInput::from_distance(80_000.0, 450e6, 30.0, 30.0).with_profile(p);
    let r = TerrainDiffraction::bullington().path_loss(&input).unwrap();
    assert!(!r.los);
    assert!(r.component("diffraction").unwrap() > 20.0);
    // A smaller k (sub-refraction) makes it worse; a flat earth makes the path clear.
    let worse = TerrainDiffraction {
        k_factor: 2.0 / 3.0,
        ..Default::default()
    }
    .path_loss(&input)
    .unwrap();
    assert!(worse.loss_db > r.loss_db);
    let flat = TerrainDiffraction {
        k_factor: NO_BULGE,
        ..Default::default()
    }
    .path_loss(&input)
    .unwrap();
    // Still not lossless: 30 m of clearance is a quarter of the 115 m first Fresnel
    // zone (v = -0.37, J = 3.0 dB, plus the Bullington correction), but far below the
    // curved-earth loss.
    assert!(flat.los);
    let d = flat.component("diffraction").unwrap();
    assert!(
        (3.0..9.0).contains(&d) && d < r.component("diffraction").unwrap() - 15.0,
        "d = {d}"
    );
}

// ------------------------------------------------------------------------ TR 38.901

const GHZ: f64 = 1e9;

#[test]
fn tr38901_uma_hand_values() {
    // UMa, fc = 3.5 GHz, d2D = 100 m, hBS = 25 m, hUT = 1.5 m.
    // d3D = sqrt(100^2 + 23.5^2) = 102.724 m, log10 = 2.01167.
    // d'BP = 4 * 24 * 0.5 * 3.5e9 / 3e8 = 560 m, so PL1 applies.
    // LOS  = 28.0 + 22 * 2.01167 + 20 log10(3.5) = 28.0 + 44.257 + 10.881 = 83.14 dB.
    // NLOS = 13.54 + 39.08 * 2.01167 + 10.881 - 0.6 * 0 = 103.04 dB.
    close(
        tr38901::urban_breakpoint_m(3.5 * GHZ, 25.0, 1.5),
        560.0,
        1e-9,
    );
    close(
        tr38901::uma_los_db(100.0, 3.5 * GHZ, 25.0, 1.5),
        83.14,
        0.01,
    );
    close(
        tr38901::uma_nlos_db(100.0, 3.5 * GHZ, 25.0, 1.5),
        103.04,
        0.01,
    );
    // Beyond the breakpoint, d2D = 1000 m: d3D = 1000.276, log10 = 3.00012.
    // PL2 = 28.0 + 40 * 3.00012 + 10.881 - 9 log10(560^2 + 23.5^2)
    //     = 28.0 + 120.005 + 10.881 - 9 * 5.49712 = 109.41 dB.
    close(
        tr38901::uma_los_db(1000.0, 3.5 * GHZ, 25.0, 1.5),
        109.41,
        0.01,
    );
    // LOS probability at 100 m, hUT <= 13 m: 18/100 + exp(-100/63) * 0.82 = 0.3477.
    close(tr38901::uma_los_probability(100.0, 1.5), 0.3477, 2e-4);
    close(tr38901::uma_los_probability(18.0, 1.5), 1.0, 0.0);
    // Height term at hUT = 23 m: C' = 1, factor 1 + 1.25 * 1 * exp(-100/150) = 1.6418.
    close(
        tr38901::uma_los_probability(100.0, 23.0),
        0.3477 * 1.6418,
        5e-4,
    );
}

#[test]
fn tr38901_umi_hand_values() {
    // UMi street canyon, fc = 28 GHz, d2D = 50 m, hBS = 10 m, hUT = 1.5 m.
    // d3D = sqrt(2500 + 72.25) = 50.717 m, log10 = 1.70515; 20 log10(28) = 28.943.
    // LOS  = 32.4 + 21 * 1.70515 + 28.943 = 97.15 dB.
    // NLOS = 35.3 * 1.70515 + 22.4 + 21.3 * 1.44716 = 60.192 + 22.4 + 30.824 = 113.42 dB.
    close(
        tr38901::umi_los_db(50.0, 28.0 * GHZ, 10.0, 1.5),
        97.15,
        0.01,
    );
    close(
        tr38901::umi_nlos_db(50.0, 28.0 * GHZ, 10.0, 1.5),
        113.42,
        0.01,
    );
    // LOS probability at 100 m: 0.18 + exp(-100/36) * 0.82 = 0.18 + 0.06217 * 0.82 = 0.2310.
    close(tr38901::umi_los_probability(100.0), 0.2310, 2e-4);
}

#[test]
fn tr38901_rma_hand_values() {
    // RMa, fc = 0.7 GHz, hBS = 35 m, hUT = 1.5 m, h = 5 m, W = 20 m.
    // dBP = 2 pi * 35 * 1.5 * 0.7e9 / 3e8 = 769.69 m.
    close(
        tr38901::rma_breakpoint_m(0.7 * GHZ, 35.0, 1.5),
        769.69,
        0.01,
    );
    // d2D = 500 m: d3D = sqrt(500^2 + 33.5^2) = 501.121 m, log10 = 2.69994.
    // 20 log10(40 pi * 501.121 * 0.7 / 3) = 20 log10(14693.6) = 83.343
    // h^1.72 = 5^1.72 = 15.930; min(0.03 * 15.930, 10) = 0.4779; * 2.69994 = 1.290
    // min(0.044 * 15.930, 14.77) = 0.7009
    // 0.002 * log10(5) * 501.121 = 0.7005
    // LOS = 83.343 + 1.290 - 0.701 + 0.7005 = 84.63 dB.
    close(
        tr38901::rma_los_db(500.0, 0.7 * GHZ, 35.0, 1.5, 5.0),
        84.63,
        0.02,
    );
    // NLOS at 500 m:
    // 161.04 - 7.1 log10(20) + 7.5 log10(5) - (24.37 - 3.7 (5/35)^2) log10(35)
    //   + (43.42 - 3.1 log10(35)) (2.69994 - 3) + 20 log10(0.7) - (3.2 (log10(17.625))^2 - 4.97)
    // = 161.04 - 9.237 + 5.242 - 24.2945 * 1.54407 + 38.6334 * (-0.30006) - 3.098 - (4.9698 - 4.97)
    // = 161.04 - 9.237 + 5.242 - 37.513 - 11.592 - 3.098 + 0.000 = 104.84 dB.
    close(
        tr38901::rma_nlos_db(500.0, 0.7 * GHZ, 35.0, 1.5, 5.0, 20.0),
        104.84,
        0.03,
    );
    // LOS probability: exp(-(1010 - 10) / 1000) = 0.3679.
    close(tr38901::rma_los_probability(1010.0), 0.3679, 1e-4);
    close(tr38901::rma_los_probability(5.0), 1.0, 0.0);
}

#[test]
fn tr38901_breakpoint_behaviour() {
    // Continuous at the breakpoint, then 40 dB per decade (UMa, UMi exactly in d3D for
    // large d; RMa by construction).
    let f = 2.0 * GHZ;
    for (name, los, d_bp) in [
        (
            "uma",
            Box::new(|d| tr38901::uma_los_db(d, f, 25.0, 1.5)) as Box<dyn Fn(f64) -> f64>,
            tr38901::urban_breakpoint_m(f, 25.0, 1.5),
        ),
        (
            "umi",
            Box::new(|d| tr38901::umi_los_db(d, f, 10.0, 1.5)),
            tr38901::urban_breakpoint_m(f, 10.0, 1.5),
        ),
        (
            "rma",
            Box::new(|d| tr38901::rma_los_db(d, f, 35.0, 1.5, 5.0)),
            tr38901::rma_breakpoint_m(f, 35.0, 1.5),
        ),
    ] {
        let step = los(d_bp * 1.0001) - los(d_bp * 0.9999);
        assert!(
            step.abs() < 0.2,
            "{name}: step {step} dB at the breakpoint {d_bp} m"
        );
        // Slope well before and well after the breakpoint, dB per decade.
        let before = (los(d_bp * 0.5) - los(d_bp * 0.25)) / 2f64.log10();
        let after = (los(d_bp * 4.0) - los(d_bp * 2.0)) / 2f64.log10();
        assert!(
            (20.0..27.0).contains(&before),
            "{name}: slope before {before}"
        );
        close(after, 40.0, 0.2);
    }
    close(
        tr38901::urban_breakpoint_m(f, 25.0, 1.5),
        4.0 * 24.0 * 0.5 * 2e9 / 3e8,
        1e-9,
    );
}

#[test]
fn tr38901_monotonic_and_ordered() {
    for scenario in [Scenario::RMa, Scenario::UMa, Scenario::UMi] {
        let m = Tr38901::new(scenario);
        let h_bs = match scenario {
            Scenario::RMa => 35.0,
            Scenario::UMa => 25.0,
            Scenario::UMi => 10.0,
        };
        let (mut prev_los, mut prev_nlos, mut prev_p) = (0.0, 0.0, 1.0);
        let mut d = 10.0;
        while d <= 5_000.0 {
            let (los, nlos, p) = m.losses_db(d, 3.5 * GHZ, h_bs, 1.5);
            assert!(los >= prev_los - 1e-9, "{scenario:?} LOS at {d}");
            assert!(nlos >= prev_nlos - 1e-9, "{scenario:?} NLOS at {d}");
            assert!(nlos >= los - 1e-9, "{scenario:?} NLOS >= LOS at {d}");
            assert!(
                p <= prev_p + 1e-12 && (0.0..=1.0).contains(&p),
                "{scenario:?} P at {d}"
            );
            // Never below free space by more than the model's near-field offset.
            assert!(los > free_space_loss_db(d.hypot(h_bs - 1.5), 3.5 * GHZ) - 5.0);
            (prev_los, prev_nlos, prev_p) = (los, nlos, p);
            d *= 1.07;
        }
        // Loss rises with frequency.
        let lo = m.losses_db(300.0, 2.0 * GHZ, h_bs, 1.5);
        let hi = m.losses_db(300.0, 6.0 * GHZ, h_bs, 1.5);
        assert!(hi.0 > lo.0 && hi.1 > lo.1);
    }
}

#[test]
fn tr38901_path_model_modes() {
    let input = PathInput::new(
        Endpoint::new(0.0, 0.0, 1.5),
        Endpoint::new(0.0, 0.001, 25.0),
        3.5 * GHZ,
    );
    let d2 = input.distance_2d_m();
    close(d2, 111.319, 0.01);
    let (pl_los, pl_nlos, p) = Tr38901::new(Scenario::UMa).losses_db(d2, 3.5 * GHZ, 25.0, 1.5);
    let run = |mode| {
        Tr38901::new(Scenario::UMa)
            .with_los(mode)
            .path_loss(&input)
            .unwrap()
    };
    let los = run(LosMode::Los);
    let nlos = run(LosMode::Nlos);
    let mean = run(LosMode::Expected);
    close(los.loss_db, pl_los, 1e-9);
    close(nlos.loss_db, pl_nlos, 1e-9);
    close(mean.loss_db, p * pl_los + (1.0 - p) * pl_nlos, 1e-9);
    assert!(los.los && !nlos.los);
    // The higher end is the base station whichever way the link points.
    let reversed = PathInput::new(input.rx, input.tx, input.freq_hz);
    close(
        Tr38901::new(Scenario::UMa)
            .with_los(LosMode::Los)
            .path_loss(&reversed)
            .unwrap()
            .loss_db,
        pl_los,
        1e-9,
    );
    let forced = Tr38901::new(Scenario::UMa)
        .with_los(LosMode::Los)
        .with_bs(BsEnd::Tx)
        .path_loss(&input)
        .unwrap();
    close(
        forced.loss_db,
        tr38901::uma_los_db(d2, 3.5 * GHZ, 1.5, 25.0),
        1e-9,
    );
    // Components always sum to the loss.
    for r in [&los, &nlos, &mean] {
        close(
            r.components.iter().map(|c| c.1).sum::<f64>(),
            r.loss_db,
            1e-9,
        );
        assert_eq!(r.components[0].0, "free_space");
    }
    // Sampled: reproducible, and over many links the LOS share matches the probability.
    let model = Tr38901::new(Scenario::UMa).with_los(LosMode::Sampled { seed: 7 });
    assert_eq!(
        model.path_loss(&input).unwrap(),
        model.path_loss(&input).unwrap()
    );
    let mut n_los = 0;
    let trials = 4000;
    for i in 0..trials {
        let rx = Endpoint::new(1e-7 * f64::from(i), 0.001, 25.0);
        n_los += usize::from(
            model
                .path_loss(&PathInput::new(input.tx, rx, input.freq_hz))
                .unwrap()
                .los,
        );
    }
    close(n_los as f64 / f64::from(trials), p, 0.03);
    // Terrain mode needs a profile.
    let terrain = Tr38901::new(Scenario::UMa).with_los(LosMode::Terrain);
    assert!(matches!(
        terrain.path_loss(&input),
        Err(PropError::MissingProfile(_))
    ));
    let mut hills = vec![0.0; 51];
    hills[25] = 60.0;
    let blocked = input
        .clone()
        .with_profile(Profile::from_heights(d2, &hills));
    assert!(!terrain.path_loss(&blocked).unwrap().los);
    // Out-of-range inputs answer with a note.
    let far = PathInput::from_distance(20_000.0, 3.5 * GHZ, 25.0, 1.5);
    let r = Tr38901::new(Scenario::UMa).path_loss(&far).unwrap();
    assert!(
        r.notes
            .iter()
            .any(|n| n.contains("outside the model range"))
    );
}

// ------------------------------------------------------------------------ TR 36.777

#[test]
fn tr36777_hand_values() {
    use AerialScenario::*;
    // UMa-AV, hUT = 100 m, hBS = 25 m, d2D = 1000 m, fc = 2 GHz.
    // d3D = sqrt(1000^2 + 75^2) = 1002.809 m, log10 = 3.001218.
    // LOS  = 28.0 + 22 * 3.001218 + 20 log10(2) = 28.0 + 66.027 + 6.021 = 100.05 dB.
    // NLOS = -17.5 + (46 - 7 log10(100)) * 3.001218 + 20 log10(40 pi * 2 / 3)
    //      = -17.5 + 32 * 3.001218 + 38.463 = 117.00 dB.
    let d3 = 1000f64.hypot(75.0);
    close(
        tr36777::av_los_db(UmaAv, d3, 2.0 * GHZ, 100.0).unwrap(),
        100.05,
        0.01,
    );
    close(
        tr36777::av_nlos_db(UmaAv, d3, 2.0 * GHZ, 100.0).unwrap(),
        117.00,
        0.01,
    );
    // LOS probability at hUT = 100 m: d1 = max(460 * 2 - 700, 18) = 220 m,
    // p1 = 4300 * 2 - 3800 = 4800 m; P = 0.22 + exp(-1000/4800) * 0.78 = 0.8533.
    close(
        tr36777::av_los_probability(UmaAv, 1000.0, 100.0).unwrap(),
        0.8533,
        2e-4,
    );
    close(
        tr36777::av_los_probability(UmaAv, 200.0, 100.0).unwrap(),
        1.0,
        0.0,
    );
    close(
        tr36777::av_los_probability(UmaAv, 3000.0, 100.1).unwrap(),
        1.0,
        0.0,
    );

    // RMa-AV, hUT = 100 m, hBS = 35 m, d2D = 5000 m, fc = 0.7 GHz.
    // d3D = sqrt(5000^2 + 65^2) = 5000.422 m, log10 = 3.699007.
    // LOS = max(23.9 - 1.8 * 2, 20) * 3.699007 + 20 log10(40 pi * 0.7 / 3)
    //     = 20.3 * 3.699007 + 29.343 = 104.43 dB.
    let d3 = 5000f64.hypot(65.0);
    close(
        tr36777::av_los_db(RmaAv, d3, 0.7 * GHZ, 100.0).unwrap(),
        104.43,
        0.01,
    );
    // RMa-AV NLOS at hUT = 30 m, d3D = 2000 m, fc = 0.7 GHz:
    // -12 + (35 - 5.3 * 1.47712) * 3.30103 + 29.343 = -12 + 27.1713 * 3.30103 + 29.343 = 107.04 dB
    // (LOS there: max(23.9 - 2.659, 20) * 3.30103 + 29.343 = 99.46 dB, so NLOS governs).
    close(
        tr36777::av_nlos_db(RmaAv, 2000.0, 0.7 * GHZ, 30.0).unwrap(),
        107.04,
        0.02,
    );
    // RMa-AV LOS probability at hUT = 40 m: d1 = max(1350.8 * 1.60206 - 1602, 18) = 562.1 m,
    // p1 = max(15021 * 1.60206 - 16053, 1000) = 8011.5 m;
    // d2D = 5000: 0.11241 + exp(-0.62410) * 0.88759 = 0.5880.
    close(
        tr36777::av_los_probability(RmaAv, 5000.0, 40.0).unwrap(),
        0.5880,
        5e-4,
    );
    close(
        tr36777::av_los_probability(RmaAv, 5000.0, 40.1).unwrap(),
        1.0,
        0.0,
    );

    // UMi-AV, hUT = 50 m, hBS = 10 m, d2D = 200 m, fc = 2 GHz.
    // d3D = sqrt(200^2 + 40^2) = 203.961 m, log10 = 2.30955.
    // LOS  = max(FSPL = 84.66, 30.9 + (22.25 - 0.5 * 1.69897) * 2.30955 + 6.021) = 86.35 dB.
    // NLOS = max(LOS, 32.4 + (43.2 - 7.6 * 1.69897) * 2.30955 + 6.021)
    //      = 32.4 + 30.2878 * 2.30955 + 6.021 = 108.37 dB.
    let d3 = 200f64.hypot(40.0);
    close(
        tr36777::av_los_db(UmiAv, d3, 2.0 * GHZ, 50.0).unwrap(),
        86.35,
        0.01,
    );
    close(
        tr36777::av_nlos_db(UmiAv, d3, 2.0 * GHZ, 50.0).unwrap(),
        108.37,
        0.02,
    );
    // UMi-AV LOS probability at hUT = 50 m: d1 = max(294.05 * 1.69897 - 432.94, 18) = 66.64 m,
    // p1 = 233.98 * 1.69897 - 0.95 = 396.58 m; d2D = 200: 0.33321 + exp(-0.50431) * 0.66679 = 0.7359.
    close(
        tr36777::av_los_probability(UmiAv, 200.0, 50.0).unwrap(),
        0.7359,
        5e-4,
    );
}

#[test]
fn tr36777_height_ranges() {
    use AerialScenario::*;
    // Below the aerial range the Annex B functions decline and the model falls back to
    // the terrestrial TR 38.901 formulas.
    assert!(tr36777::av_los_db(UmaAv, 500.0, 2.0 * GHZ, 22.5).is_none());
    assert!(tr36777::av_los_db(UmaAv, 500.0, 2.0 * GHZ, 22.6).is_some());
    assert!(tr36777::av_los_db(RmaAv, 500.0, 2.0 * GHZ, 10.0).is_none());
    assert!(tr36777::av_nlos_db(UmaAv, 500.0, 2.0 * GHZ, 15.0).is_some());
    assert!(tr36777::av_nlos_db(UmiAv, 500.0, 2.0 * GHZ, 15.0).is_none());
    assert!(tr36777::av_los_probability(UmiAv, 500.0, 22.5).is_none());

    // (The default takes the lower antenna as base station, so a terminal below the
    // base station needs the roles stated.)
    let low = PathInput::from_distance(500.0, 2.0 * GHZ, 25.0, 1.5);
    let av = Tr36777::new(UmaAv)
        .with_los(LosMode::Los)
        .with_bs(BsEnd::Tx)
        .path_loss(&low)
        .unwrap();
    let ground = Tr38901::new(Scenario::UMa)
        .with_los(LosMode::Los)
        .path_loss(&low)
        .unwrap();
    close(av.loss_db, ground.loss_db, 1e-9);
    assert!(av.notes.iter().any(|n| n.contains("terrestrial")));

    // A drone at 120 m in UMa-AV is always LOS: the weighted mean equals the LOS loss.
    let high = PathInput::from_distance(2_000.0, 2.0 * GHZ, 25.0, 120.0);
    let mean = Tr36777::new(UmaAv).path_loss(&high).unwrap();
    let d3 = 2000f64.hypot(95.0);
    close(
        mean.loss_db,
        tr36777::av_los_db(UmaAv, d3, 2.0 * GHZ, 120.0).unwrap(),
        1e-6,
    );
    assert!(mean.los);
    // The lower end is the base station regardless of link direction.
    let down = PathInput::from_distance(2_000.0, 2.0 * GHZ, 120.0, 25.0);
    close(
        Tr36777::new(UmaAv).path_loss(&down).unwrap().loss_db,
        mean.loss_db,
        1e-9,
    );
    // Above 300 m and beyond 4 km: answered with notes.
    let out = PathInput::from_distance(6_000.0, 2.0 * GHZ, 25.0, 400.0);
    let r = Tr36777::new(UmaAv).path_loss(&out).unwrap();
    assert!(r.notes.iter().any(|n| n.contains("above the 300 m")));
    assert!(
        r.notes
            .iter()
            .any(|n| n.contains("outside the model range"))
    );
    let v = Tr36777::new(UmaAv).validity();
    assert_eq!(v.ut_height_m, Some((1.5, 300.0)));
    assert_eq!(v.distance_m.1, 4_000.0);
    assert_eq!(Tr36777::new(RmaAv).validity().distance_m.1, 10_000.0);
}

#[test]
fn tr36777_monotonic_properties() {
    use AerialScenario::*;
    for s in [RmaAv, UmaAv, UmiAv] {
        let h_bs = match s {
            RmaAv => 35.0,
            UmaAv => 25.0,
            UmiAv => 10.0,
        };
        // LOS probability does not fall as the aircraft climbs (within the aerial range)
        // and does not rise with distance.
        for d in [300.0, 1_000.0, 3_000.0] {
            let mut prev = 0.0;
            let mut h = s.aerial_min_height_m() + 0.5;
            while h <= 300.0 {
                let p = tr36777::av_los_probability(s, d, h).unwrap();
                assert!((0.0..=1.0).contains(&p));
                assert!(p >= prev - 1e-9, "{s:?} d {d} h {h}: {p} < {prev}");
                prev = p;
                h += 2.5;
            }
        }
        for h in [30.0, 60.0, 150.0] {
            let (mut prev_p, mut prev_los, mut prev_nlos) = (1.0, 0.0, 0.0);
            let mut d = 20.0;
            while d <= s.max_distance_m() {
                let d3 = f64::hypot(d, h - h_bs);
                let p = tr36777::av_los_probability(s, d, h).unwrap();
                let los = tr36777::av_los_db(s, d3, 2.0 * GHZ, h).unwrap();
                let nlos = tr36777::av_nlos_db(s, d3, 2.0 * GHZ, h).unwrap();
                assert!(p <= prev_p + 1e-12, "{s:?} h {h} d {d}");
                assert!(
                    los >= prev_los - 1e-9 && nlos >= prev_nlos - 1e-9,
                    "{s:?} h {h} d {d}"
                );
                (prev_p, prev_los, prev_nlos) = (p, los, nlos);
                d *= 1.1;
            }
        }
        // Higher aircraft: smaller NLOS excess at a fixed slant distance.
        let a = tr36777::av_nlos_db(s, 2_000.0, 2.0 * GHZ, 30.0).unwrap();
        let b = tr36777::av_nlos_db(s, 2_000.0, 2.0 * GHZ, 39.0).unwrap();
        assert!(b <= a, "{s:?}");
    }
}

// ------------------------------------------------------- composite, budget, defaults

struct Clutter(f64);
impl propagation::ExtraLoss for Clutter {
    fn name(&self) -> &str {
        "clutter"
    }
    fn loss_db(
        &self,
        input: &PathInput,
        _base: &propagation::PathResult,
    ) -> Result<f64, PropError> {
        Ok(if input.environment == Environment::Urban {
            self.0
        } else {
            0.0
        })
    }
}

#[test]
fn composite_adds_named_terms() {
    let model = Composite::new(FreeSpace)
        .with(Clutter(12.0))
        .with_fn("rain", |input, base| {
            Ok(0.01 * base.distance_m / 1000.0 * (input.freq_hz / 1e9))
        });
    assert_eq!(model.name(), "free_space+extras");
    let input =
        PathInput::from_distance(10_000.0, 10e9, 30.0, 30.0).with_environment(Environment::Urban);
    let r = model.path_loss(&input).unwrap();
    let fs = FreeSpace.path_loss(&input).unwrap().loss_db;
    close(r.loss_db, fs + 12.0 + 1.0, 1e-9);
    close(r.component("clutter").unwrap(), 12.0, 0.0);
    close(r.component("rain").unwrap(), 1.0, 1e-6);
    assert!(model.validity().notes.contains("clutter, rain"));
    // Errors and non-finite values from a term surface as errors.
    let bad = Composite::new(FreeSpace).with_fn("nan", |_, _| Ok(f64::NAN));
    assert!(matches!(
        bad.path_loss(&input),
        Err(PropError::Extra { .. })
    ));
    // A composite is itself a PathModel and can be boxed and nested.
    let boxed: Box<dyn PathModel> =
        Box::new(Composite::new(model).named("stack").with(Clutter(1.0)));
    assert_eq!(boxed.name(), "stack");
    close(boxed.path_loss(&input).unwrap().loss_db, fs + 14.0, 1e-9);
}

#[test]
fn link_budget_from_a_path() {
    let mut input = PathInput::from_distance(1_000.0, 2.4e9, 10.0, 10.0);
    input.tx.antenna_gain_dbi = 3.0;
    input.rx.antenna_gain_dbi = 6.0;
    let r = FreeSpace.path_loss(&input).unwrap();
    // 20 dBm + 3 dBi - 100.05 dB + 6 dBi = -71.05 dBm; noise -113.98 + 10 log10(20) + 5
    // = -95.96 dBm in 20 MHz with NF 5 dB; SNR 24.9 dB; margin over 10 dB: 14.9 dB.
    let b = LinkBudgetInput::for_path(&input, &r, 20.0, 20e6, 5.0, 10.0).evaluate();
    close(b.eirp_dbm, 23.0, 1e-12);
    close(b.rx_power_dbm, -71.05, 0.01);
    close(b.noise_floor_dbm, -95.96, 0.01);
    close(b.margin_db, 14.91, 0.02);
    assert!(b.closes());
}

#[test]
fn default_models_and_serde() {
    assert_eq!(
        default_model_for(Environment::Open, false).name(),
        "free_space"
    );
    assert_eq!(
        default_model_for(Environment::Rural, false).name(),
        "tr38901_rma"
    );
    assert_eq!(
        default_model_for(Environment::Urban, false).name(),
        "tr38901_uma"
    );
    assert_eq!(
        default_model_for(Environment::DenseUrban, true).name(),
        "tr36777_umi_av"
    );
    let input = PathInput::from_distance(1_000.0, 2.4e9, 10.0, 10.0)
        .with_profile(Profile::from_heights(1_000.0, &[0.0, 5.0, 0.0]))
        .with_environment(Environment::Suburban);
    let json = serde_json::to_string(&input).unwrap();
    assert!(json.contains("\"environment\":\"suburban\""));
    assert_eq!(serde_json::from_str::<PathInput>(&json).unwrap(), input);
    let r = TerrainDiffraction::default().path_loss(&input).unwrap();
    let back: propagation::PathResult =
        serde_json::from_str(&serde_json::to_string(&r).unwrap()).unwrap();
    assert_eq!(back, r);
    // Every model is usable as a shared trait object.
    fn assert_send_sync<T: Send + Sync + ?Sized>() {}
    assert_send_sync::<dyn PathModel>();
    let models: Vec<Box<dyn PathModel>> = vec![
        Box::new(FreeSpace),
        Box::new(LogDistance::new(3.0)),
        Box::new(TwoRay::default()),
        Box::new(TerrainDiffraction::default()),
        Box::new(Tr38901::new(Scenario::UMi)),
        Box::new(Tr36777::new(AerialScenario::RmaAv)),
    ];
    for m in &models {
        let r = m.path_loss(&input).unwrap();
        assert!(
            r.loss_db.is_finite() && r.loss_db > 60.0,
            "{}: {}",
            m.name(),
            r.loss_db
        );
        close(
            r.components.iter().map(|c| c.1).sum::<f64>(),
            r.loss_db,
            1e-9,
        );
        assert!(r.delay_s > 3.3e-6 && r.delay_s < 3.4e-6);
        let v = m.validity();
        assert!(v.freq_hz.0 < v.freq_hz.1 && !v.notes.is_empty());
    }
}
