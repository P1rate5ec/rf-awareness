//! Unit checks of the physics and radio formulas against closed forms and published
//! reference values.

use drone_build::import::{ImportError, fit_static_coefficients};
use drone_build::physics::*;
use drone_build::radio::*;

fn close(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * b.abs()
}

#[test]
fn isa_density_reference_values() {
    // ICAO standard atmosphere: 1.2250 kg/m^3 at sea level, 1.1117 at 1000 m, 0.9093 at 3000 m.
    assert!(close(air_density(0.0, 15.0), 1.2250, 1e-3));
    assert!(close(
        air_density(1000.0, isa_temperature_c(1000.0)),
        1.1117,
        1e-3
    ));
    assert!(close(
        air_density(3000.0, isa_temperature_c(3000.0)),
        0.9093,
        1e-3
    ));
    // Colder air at the same pressure is denser.
    assert!(air_density(0.0, -20.0) > air_density(0.0, 15.0));
}

#[test]
fn momentum_theory_closed_form() {
    // P = T^1.5 / sqrt(2 rho A): T = 10 N, rho = 1.225, A = 0.1 m^2 -> 63.888 W.
    let p = ideal_hover_power_w(10.0, 1.225, 0.1);
    assert!(close(
        p,
        10f64.powf(1.5) / (2.0f64 * 1.225 * 0.1).sqrt(),
        1e-12
    ));
    assert!(close(p, 63.888, 1e-4));
    // Induced velocity form: P = T * sqrt(T / (2 rho A)).
    assert!(close(
        p,
        10.0 * (10.0f64 / (2.0 * 1.225 * 0.1)).sqrt(),
        1e-12
    ));
    assert!(close(hover_power_w(10.0, 1.225, 0.1, 0.5), 2.0 * p, 1e-12));
}

#[test]
fn coefficient_and_momentum_forms_agree() {
    // Shaft power from CP must equal ideal power over the figure of merit implied by CT, CP.
    let (ct, cp, d, rho) = (0.08, 0.027, 0.381, 1.1);
    let n = prop_speed_for_thrust(ct, rho, 9.0, d);
    assert!(close(prop_thrust_n(ct, rho, n, d), 9.0, 1e-12));
    let area = std::f64::consts::PI * d * d / 4.0;
    let from_cp = prop_power_w(cp, rho, n, d);
    let from_fm = hover_power_w(9.0, rho, area, figure_of_merit(ct, cp));
    assert!(close(from_cp, from_fm, 1e-10));
}

#[test]
fn forward_flight_reduces_to_hover_at_zero_speed() {
    let (w, rho, a, fm) = (35.0, 1.225, 0.456, 0.69);
    let f = forward_flight(w, rho, a, 0.06, fm, 0.0);
    assert!(close(f.shaft_power_w, hover_power_w(w, rho, a, fm), 1e-9));
    assert!(close(f.thrust_n, w, 1e-12));
    // Induced power falls with speed, parasite power grows with the cube of speed.
    let f10 = forward_flight(w, rho, a, 0.06, fm, 10.0);
    let f20 = forward_flight(w, rho, a, 0.06, fm, 20.0);
    assert!(f10.induced_w < f.induced_w && f20.induced_w < f10.induced_w);
    assert!(close(f20.parasite_w / f10.parasite_w, 8.0, 1e-9));
    // High-speed limit of Glauert: vi -> vh^2 / v.
    let f40 = forward_flight(w, rho, a, 0.0, fm, 40.0);
    let vh2 = w / (2.0 * rho * a);
    assert!(close(f40.induced_w, KAPPA * w * vh2 / 40.0, 0.02));
}

#[test]
fn motor_model_identities() {
    // No load: current is the no-load current, voltage is I0 R + back-EMF.
    let m = motor_point(330.0, 0.085, 1.1, 50.0, 0.0);
    assert!(close(m.current_a, 1.1, 1e-12));
    assert!(close(m.voltage_v, 1.1 * 0.085 + 3000.0 / 330.0, 1e-12));
    // Loaded: electrical power = shaft + copper loss + no-load loss.
    let m = motor_point(330.0, 0.085, 1.1, 65.0, 65.0);
    let copper = m.current_a * m.current_a * 0.085;
    let no_load = 1.1 * (m.voltage_v - m.current_a * 0.085);
    assert!(close(
        m.voltage_v * m.current_a,
        65.0 + copper + no_load,
        1e-9
    ));
    assert!(m.efficiency > 0.6 && m.efficiency < 0.95);
}

/// T-Motor's published bench test of the MN4014 KV330 at 22.2 V
/// (https://store.tmotor.com/product/mn4014-kv330-motor-navigator-type.html, read
/// 2026-12-18). A few rows only, as reference values: (diameter in, pitch in,
/// RPM, thrust g, input power W).
const BENCH: [(f64, f64, f64, f64, f64); 6] = [
    (15.0, 5.0, 3900.0, 830.0, 79.92),
    (15.0, 5.0, 5100.0, 1430.0, 173.16),
    (15.0, 5.0, 6000.0, 1920.0, 264.18),
    (16.0, 5.4, 3700.0, 950.0, 95.46),
    (17.0, 5.8, 3400.0, 1050.0, 104.34),
    (17.0, 5.8, 5400.0, 2600.0, 377.40),
];

#[test]
fn propeller_and_motor_model_match_manufacturer_bench_test() {
    let rho = 1.225; // bench air density is not stated; sea-level standard assumed
    for (d_in, p_in, rpm, thrust_g, power_w) in BENCH {
        let (ct, cp) = representative_coefficients(p_in / d_in);
        let (d, n) = (d_in * INCH, rpm / 60.0);
        let thrust = prop_thrust_n(ct, rho, n, d) / G0 * 1000.0;
        assert!(
            close(thrust, thrust_g, 0.12),
            "{d_in}x{p_in} at {rpm} RPM: thrust {thrust:.0} g vs {thrust_g} g"
        );
        let m = motor_point(330.0, 0.085, 1.1, n, prop_power_w(cp, rho, n, d));
        let input = m.voltage_v * m.current_a / ESC_EFFICIENCY;
        assert!(
            close(input, power_w, 0.15),
            "{d_in}x{p_in} at {rpm} RPM: input {input:.0} W vs {power_w} W"
        );
    }
}

#[test]
fn full_throttle_point_matches_manufacturer_bench_test() {
    // 100 % throttle rows: 15x5 -> 6000 RPM, 1920 g; 16x5.4 -> 5600 RPM, 2390 g;
    // 17x5.8 -> 5400 RPM, 2600 g. Stiff 22.2 V supply.
    let supply = Pack {
        voc_v: 22.2,
        resistance_ohm: 0.0,
        rated_ah: 100.0,
        usable_ah: 100.0,
    };
    for (d_in, p_in, rpm, thrust_g) in [
        (15.0, 5.0, 6000.0, 1920.0),
        (16.0, 5.4, 5600.0, 2390.0),
        (17.0, 5.8, 5400.0, 2600.0),
    ] {
        let (ct, cp) = representative_coefficients(p_in / d_in);
        let d = d_in * INCH;
        let n = full_throttle_speed_rps(330.0, 0.085, 1.1, cp, 1.225, d, 1, &supply, 0.0);
        let thrust = prop_thrust_n(ct, 1.225, n, d) / G0 * 1000.0;
        assert!(
            close(n * 60.0, rpm, 0.07),
            "{d_in} in: {:.0} RPM vs {rpm}",
            n * 60.0
        );
        assert!(
            close(thrust, thrust_g, 0.15),
            "{d_in} in: {thrust:.0} g vs {thrust_g} g"
        );
    }
}

#[test]
fn pack_draw_and_endurance() {
    let pack = Pack {
        voc_v: 22.2,
        resistance_ohm: 0.02,
        rated_ah: 10.0,
        usable_ah: 8.0,
    };
    let (i, v) = pack.draw(400.0).expect("deliverable");
    assert!(close(i * v, 400.0, 1e-9));
    assert!(close(v, 22.2 - i * 0.02, 1e-12));
    // Past the maximum-power point V^2 / 4R the pack cannot deliver.
    assert!(pack.draw(22.2 * 22.2 / (4.0 * 0.02) * 1.01).is_none());
    // At or below 1C there is no Peukert reduction: 8 Ah at 8 A is one hour.
    assert!(close(pack.endurance_s(8.0), 3600.0, 1e-12));
    // Above 1C the delivered capacity is slightly lower.
    assert!(pack.endurance_s(40.0) < 8.0 / 40.0 * 3600.0);
    assert!(pack.endurance_s(40.0) > 0.9 * 8.0 / 40.0 * 3600.0);
}

#[test]
fn cold_derating_is_ordered_and_monotonic() {
    let mut last = cold_derating(-40.0);
    for t in -39..=40 {
        let d = cold_derating(f64::from(t));
        assert!(d.capacity_low <= d.capacity_expected && d.capacity_expected <= d.capacity_high);
        assert!(d.resistance_low_case >= d.resistance_expected);
        assert!(d.resistance_expected >= d.resistance_high_case);
        assert!(d.capacity_expected >= last.capacity_expected);
        assert!(d.resistance_expected <= last.resistance_expected);
        last = d;
    }
    let room = cold_derating(25.0);
    assert_eq!(room.capacity_expected, 1.0);
    assert_eq!(room.resistance_expected, 1.0);
    // Anchor from the project's research note: 20 to 30 % capacity loss at -10 C unheated.
    let d = cold_derating(-10.0);
    assert!(d.capacity_expected >= 0.70 && d.capacity_expected <= 0.80);
}

#[test]
fn link_budget_reference_values() {
    // Free-space loss at 1 km, 2.4 GHz is 100.05 dB (32.45 + 20 log f_MHz + 20 log d_km).
    assert!((fspl_db(1000.0, 2.4e9) - 100.05).abs() < 0.01);
    // 915 MHz at 10 km: 111.68 dB.
    assert!((fspl_db(10_000.0, 915e6) - 111.68).abs() < 0.01);
    // Inversion round trip.
    assert!(close(
        free_space_range_m(fspl_db(4321.0, 5.8e9), 5.8e9),
        4321.0,
        1e-9
    ));
    // Exponent 2 equals free space; a larger exponent gives a shorter range.
    assert!(close(
        log_distance_range_m(120.0, 915e6, 2.0),
        free_space_range_m(120.0, 915e6),
        1e-9
    ));
    assert!(log_distance_range_m(120.0, 915e6, 3.0) < log_distance_range_m(120.0, 915e6, 2.0));
    // First Fresnel zone at mid-path: r = 8.657 sqrt(d_km / f_GHz) m -> 5.59 m at 1 km, 2.4 GHz.
    assert!((fresnel_radius_mid_m(1000.0, 2.4e9) - 5.59).abs() < 0.01);
    // Radio horizon with 4/3 earth: 4.12 km (sqrt(h1) + sqrt(h2)) -> 100 m and 2 m: 47.0 km.
    assert!((radio_horizon_m(100.0, 2.0) - 47_026.0).abs() < 10.0);
}

#[test]
fn importer_recovers_coefficients() {
    let (ct, cp, d, rho) = (0.081, 0.0265, 0.381, 1.19);
    let mut csv = String::from("# my thrust stand\nrpm,thrust_n,power_w\n");
    for rpm in [2000.0, 3000.0, 4000.0, 5000.0] {
        let n = rpm / 60.0;
        csv.push_str(&format!(
            "{rpm},{},{}\n",
            prop_thrust_n(ct, rho, n, d),
            prop_power_w(cp, rho, n, d)
        ));
    }
    let fit = fit_static_coefficients(&csv, d, rho).expect("fit");
    assert_eq!(fit.points, 4);
    assert!(close(fit.ct_static, ct, 1e-9) && close(fit.cp_static, cp, 1e-9));
    assert!(fit.max_thrust_error < 1e-9 && fit.max_power_error < 1e-9);
    assert!(close(fit.figure_of_merit, figure_of_merit(ct, cp), 1e-9));

    assert_eq!(
        fit_static_coefficients("rpm,thrust_n,power_w\n", d, rho),
        Err(ImportError::NoData)
    );
    assert_eq!(
        fit_static_coefficients("1,2,3", 0.0, rho),
        Err(ImportError::BadInput)
    );
    assert!(matches!(
        fit_static_coefficients("rpm,thrust_n,power_w\n3000,abc,4\n", d, rho),
        Err(ImportError::BadRow { line: 2, .. })
    ));
}
