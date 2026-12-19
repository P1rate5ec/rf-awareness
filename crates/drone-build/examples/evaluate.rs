//! Prints a report for the reference build.
//!
//! `cargo run -p drone-build --example evaluate` prints a text summary at 15 C and at
//! -10 C, then a battery sweep. Add `--json` to print the full report as JSON instead.

use drone_build::{BuildReport, Catalog, Conditions, Severity, SweepAxis, evaluate, sweep};

fn print(report: &BuildReport) {
    println!("== {} ==", report.name);
    println!(
        "conditions: {:.0} m, {:.0} C, wind {:.1} m/s, path-loss exponent {:.1}, fade margin {:.0} dB",
        report.conditions.altitude_m,
        report.conditions.temperature_c,
        report.conditions.wind_mps,
        report.conditions.path_loss_exponent,
        report.conditions.fade_margin_db
    );
    if let Some(m) = &report.mass {
        for i in &m.items {
            println!(
                "  {:<18} {:<28} x{} {:>7.0} g",
                i.class, i.id, i.count, i.mass_g_total
            );
        }
        println!("  all-up mass {:.0} g", m.all_up_mass_g);
    }
    if let Some(p) = &report.performance {
        println!(
            "thrust: max {:.1} N, thrust-to-weight {:.2}, hover throttle {:.0} %",
            p.max_thrust_n,
            p.thrust_to_weight,
            p.hover_throttle * 100.0
        );
        println!(
            "hover: {:.0} W, {:.1} A, {:.0} RPM, figure of merit {:.2}, drive efficiency {:.2}",
            p.hover_power_w,
            p.hover_current_a,
            p.hover_motor.rpm,
            p.figure_of_merit,
            p.drive_efficiency
        );
        println!(
            "full throttle: {:.1} A per motor, {:.0} RPM, {:.0} A from the pack",
            p.max_motor.current_a, p.max_motor.rpm, p.max_pack_current_a
        );
        let min = |s: f64| s / 60.0;
        println!(
            "hover endurance: {:.1} min (range {:.1} to {:.1})",
            min(p.hover_endurance_s.expected),
            min(p.hover_endurance_s.low),
            min(p.hover_endurance_s.high)
        );
        println!(
            "best endurance speed {:.1} m/s ({:.0} W); best range speed {:.1} m/s; cruise {:.1} m/s at {:.0} W for {:.1} min",
            p.best_endurance_speed_mps,
            p.best_endurance_power_w,
            p.best_range_speed_mps,
            p.cruise_speed_mps,
            p.cruise_power_w,
            min(p.cruise_endurance_s.expected)
        );
        println!(
            "range, still air: {:.1} km (range {:.1} to {:.1}); into wind: {:.1} km; out-and-back radius: {:.1} km",
            p.range_still_air_m.expected / 1e3,
            p.range_still_air_m.low / 1e3,
            p.range_still_air_m.high / 1e3,
            p.range_headwind_m.expected / 1e3,
            p.radius_out_and_back_m.expected / 1e3
        );
        println!(
            "payload capacity to thrust-to-weight {:.1}: {:.0} g; battery usable {:.0} Wh of {:.0} Wh",
            p.target_thrust_to_weight,
            p.payload_capacity_remaining_g,
            p.battery.usable_energy_wh.expected,
            p.battery.nominal_energy_wh
        );
    }
    for r in &report.radios {
        println!(
            "radio {:<20} {:<16} free space {:>8.1} km, exponent {:.1}: {:>6.2} km, horizon {:.1} km, limited by {}",
            r.radio_id,
            r.mode,
            r.range_free_space_m / 1e3,
            r.path_loss_exponent,
            r.range_log_distance_m / 1e3,
            r.radio_horizon_m / 1e3,
            r.limiting_direction
        );
    }
    println!(
        "cost estimate: {:.0} CAD ({} of {} entries are estimates)",
        report.cost.total_cad_est, report.cost.unverified_parts, report.cost.selected_parts
    );
    for i in &report.issues {
        let tag = match i.severity {
            Severity::Error => "ERROR",
            Severity::Warning => "warn ",
            Severity::Info => "info ",
        };
        println!("  [{tag}] {}: {}", i.code, i.message);
    }
    println!();
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let catalog = Catalog::builtin()?;
    let build = drone_build::reference_build()?;
    let mild = Conditions::default();
    let cold = Conditions {
        temperature_c: -10.0,
        wind_mps: 6.4,
        ..Conditions::default()
    };
    if std::env::args().any(|a| a == "--json") {
        println!(
            "{}",
            serde_json::to_string_pretty(&evaluate(&build, &catalog, &mild))?
        );
        return Ok(());
    }
    print(&evaluate(&build, &catalog, &mild));
    print(&evaluate(&build, &catalog, &cold));
    println!("== battery sweep at 15 C ==");
    for p in sweep(&build, &catalog, &mild, &SweepAxis::Battery(Vec::new())) {
        println!(
            "  {:<20} {:>6.0} g  T/W {:.2}  hover {:>5.1} min  range {:>5.1} km  {:>5.0} CAD  errors {} warnings {}",
            p.label,
            p.all_up_mass_g,
            p.thrust_to_weight,
            p.hover_endurance_s.expected / 60.0,
            p.range_still_air_m.expected / 1e3,
            p.total_cost_cad_est,
            p.errors,
            p.warnings
        );
    }
    Ok(())
}
