//! Runs every test vector shipped in the NTIA/itm repository (v1.4) through the port.
//!
//! Fixtures (copied unmodified from the repository root and `cmd_examples/`):
//! `p2p.csv` + `pfls.csv` (5 point-to-point cases), `area.csv` (5 area cases), and the
//! command-line driver examples `i_*.txt` / `o_*.txt` / `pfl.txt`, which also give the
//! warning flags, return code and intermediate values.

use itm_ntia::reference::{itm_area_cr_ex, itm_area_tls_ex, itm_p2p_cr_ex, itm_p2p_tls_ex};
use itm_ntia::{ItmOutput, PropagationMode};

const P2P_CSV: &str = include_str!("fixtures/p2p.csv");
const PFLS_CSV: &str = include_str!("fixtures/pfls.csv");
const AREA_CSV: &str = include_str!("fixtures/area.csv");
const PFL_TXT: &str = include_str!("fixtures/cmd_examples/pfl.txt");
const O_P2PTLS: &str = include_str!("fixtures/cmd_examples/o_p2ptls.txt");
const O_P2PCR: &str = include_str!("fixtures/cmd_examples/o_p2pcr.txt");
const O_P2PCR_TBL: &str = include_str!("fixtures/cmd_examples/o_p2pcr_tbl.txt");
const O_AREATLS: &str = include_str!("fixtures/cmd_examples/o_areatls.txt");
const O_AREACR: &str = include_str!("fixtures/cmd_examples/o_areacr.txt");
const O_AREACR_TBL: &str = include_str!("fixtures/cmd_examples/o_areacr_tbl.txt");

/// Tolerance required by the task.
const TOL_DB: f64 = 0.1;

fn nums(line: &str) -> Vec<f64> {
    line.split(',')
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(|s| s.parse::<f64>().unwrap())
        .collect()
}

fn rows(csv: &str) -> Vec<Vec<f64>> {
    csv.lines()
        .skip(1)
        .filter(|l| !l.trim().is_empty())
        .map(nums)
        .collect()
}

/// Value of a `Name   value   (unit)` line in a driver output file.
fn field(report: &str, name: &str) -> String {
    report
        .lines()
        .find_map(|l| l.strip_prefix(name))
        .unwrap_or_else(|| panic!("no field {name}"))
        .split_whitespace()
        .next()
        .unwrap()
        .to_string()
}

fn fnum(report: &str, name: &str) -> f64 {
    field(report, name).parse().unwrap()
}

/// Number of decimals printed, so the comparison allows for the report's rounding.
fn close_printed(actual: f64, printed: &str) -> bool {
    let decimals = printed.split('.').nth(1).map_or(0, str::len) as i32;
    let half_step = 0.5 * 10f64.powi(-decimals);
    (actual - printed.parse::<f64>().unwrap()).abs() <= half_step * 1.02
}

/// Checks warnings, return code and every intermediate value against a driver report.
fn check_report(out: &ItmOutput, report: &str) {
    let warn = u32::from_str_radix(
        field(report, "ITM Warning Flags").trim_start_matches("0x"),
        16,
    )
    .unwrap();
    assert_eq!(out.warnings.bits(), warn, "warning flags");
    assert_eq!(
        out.return_code(),
        fnum(report, "ITM Return Code") as i32,
        "return code"
    );
    let iv = &out.inter_values;
    let checks: [(&str, f64); 11] = [
        ("Free Space", iv.a_fs_db),
        ("d__km", iv.d_km),
        ("theta_hzn_tx", iv.theta_hzn[0] * 1000.0),
        ("theta_hzn_rx", iv.theta_hzn[1] * 1000.0),
        ("d_hzn_tx__meter", iv.d_hzn_meter[0]),
        ("d_hzn_rx__meter", iv.d_hzn_meter[1]),
        ("h_e_tx__meter", iv.h_e_meter[0]),
        ("h_e_rx__meter", iv.h_e_meter[1]),
        ("N_s", iv.n_s),
        ("A_ref__db", iv.a_ref_db),
        ("Mode of Propagation", f64::from(iv.mode.code())),
    ];
    for (name, actual) in checks {
        // "d__km" and "delta_h__meter" also appear in the Inputs section of area
        // reports; search only the Intermediate Values section.
        let section = report.split("Intermediate Values").nth(1).unwrap();
        let printed = field(section, name);
        assert!(
            close_printed(actual, &printed),
            "{name}: got {actual}, report says {printed}"
        );
    }
    let section = report.split("Intermediate Values").nth(1).unwrap();
    let printed = field(section, "delta_h__meter");
    assert!(close_printed(iv.delta_h_meter, &printed), "delta_h");
}

#[test]
fn p2p_csv_vectors() {
    let cases = rows(P2P_CSV);
    let pfls: Vec<Vec<f64>> = PFLS_CSV
        .lines()
        .filter(|l| !l.trim().is_empty())
        .map(nums)
        .collect();
    assert_eq!(cases.len(), 5);
    assert_eq!(pfls.len(), cases.len());
    let mut worst: f64 = 0.0;
    for (c, pfl) in cases.iter().zip(&pfls) {
        // h_tx,h_rx,epsilon,sigma,N_0,f,pol,climate,time,location,situation,mdvar,A
        let out = itm_p2p_tls_ex(
            c[0],
            c[1],
            pfl,
            c[7] as i32,
            c[4],
            c[5],
            c[6] as i32,
            c[2],
            c[3],
            c[11] as i32,
            c[8],
            c[9],
            c[10],
        )
        .unwrap();
        let err = (out.a_db - c[12]).abs();
        worst = worst.max(err);
        assert!(err <= TOL_DB, "expected {} got {}", c[12], out.a_db);
    }
    println!("p2p.csv: 5/5 pass, worst error {worst:.4} dB");
    // Values are printed to 0.01 dB in the fixture, so half a step is the floor.
    assert!(worst <= 0.0051, "worst {worst}");
}

#[test]
fn area_csv_vectors() {
    let cases = rows(AREA_CSV);
    assert_eq!(cases.len(), 5);
    let mut worst: f64 = 0.0;
    for c in &cases {
        // h_tx,h_rx,delta_h,mdvar,d_km,tx_site,rx_site,epsilon,sigma,N_0,f,pol,climate,
        // time,location,situation,A
        let out = itm_area_tls_ex(
            c[0],
            c[1],
            c[5] as i32,
            c[6] as i32,
            c[4],
            c[2],
            c[12] as i32,
            c[9],
            c[10],
            c[11] as i32,
            c[7],
            c[8],
            c[3] as i32,
            c[13],
            c[14],
            c[15],
        )
        .unwrap();
        let err = (out.a_db - c[16]).abs();
        worst = worst.max(err);
        assert!(err <= TOL_DB, "expected {} got {}", c[16], out.a_db);
    }
    println!("area.csv: 5/5 pass, worst error {worst:.4} dB");
    assert!(worst <= 0.051, "worst {worst}");
}

#[test]
fn cmd_example_p2p_tls() {
    let pfl = nums(PFL_TXT);
    let out = itm_p2p_tls_ex(
        15.0, 3.0, &pfl, 5, 301.0, 3500.0, 1, 15.0, 0.005, 1, 50.0, 50.0, 50.0,
    )
    .unwrap();
    assert!(close_printed(
        out.a_db,
        &field(O_P2PTLS, "Basic Transmission Loss")
    ));
    assert_eq!(out.inter_values.mode, PropagationMode::LineOfSight);
    check_report(&out, O_P2PTLS);
}

#[test]
fn cmd_example_p2p_cr() {
    let pfl = nums(PFL_TXT);
    let out = itm_p2p_cr_ex(
        15.0, 3.0, &pfl, 5, 301.0, 3500.0, 1, 15.0, 0.005, 1, 50.0, 50.0,
    )
    .unwrap();
    assert!(close_printed(
        out.a_db,
        &field(O_P2PCR, "Basic Transmission Loss")
    ));
    check_report(&out, O_P2PCR);
}

#[test]
fn cmd_example_p2p_cr_table() {
    let pfl = nums(PFL_TXT);
    let confidences = [10.0, 60.0, 90.0];
    let mut count = 0;
    let mut worst: f64 = 0.0;
    let table = O_P2PCR_TBL.split("with Confidence").nth(1).unwrap();
    for line in table.lines().skip(2).take(3) {
        let v: Vec<f64> = line
            .split_whitespace()
            .map(|s| s.parse().unwrap())
            .collect();
        assert_eq!(v.len(), 4);
        for (k, &conf) in confidences.iter().enumerate() {
            let out = itm_p2p_cr_ex(
                15.0, 3.0, &pfl, 5, 301.0, 3500.0, 1, 15.0, 0.005, 1, conf, v[0],
            )
            .unwrap();
            assert!(out.warnings.is_empty());
            let err = (out.a_db - v[k + 1]).abs();
            worst = worst.max(err);
            assert!(
                err <= 0.051,
                "rel {} conf {conf}: {} vs {}",
                v[0],
                out.a_db,
                v[k + 1]
            );
            count += 1;
        }
    }
    assert_eq!(count, 9);
    println!("o_p2pcr_tbl: 9/9 pass, worst error {worst:.4} dB");
    let out = itm_p2p_cr_ex(
        15.0, 3.0, &pfl, 5, 301.0, 3500.0, 1, 15.0, 0.005, 1, 10.0, 10.0,
    )
    .unwrap();
    check_report(&out, O_P2PCR_TBL);
}

#[test]
fn cmd_example_area_tls() {
    let out = itm_area_tls_ex(
        15.0, 3.0, 0, 0, 10.0, 20.0, 5, 301.0, 3500.0, 1, 15.0, 0.005, 1, 50.0, 50.0, 50.0,
    )
    .unwrap();
    assert!(close_printed(
        out.a_db,
        &field(O_AREATLS, "Basic Transmission Loss")
    ));
    check_report(&out, O_AREATLS);
}

#[test]
fn cmd_example_area_cr() {
    let out = itm_area_cr_ex(
        3.0, 3.0, 0, 0, 1.0, 0.0, 5, 301.0, 10000.0, 1, 15.0, 0.005, 3, 77.0, 90.0,
    )
    .unwrap();
    assert!(close_printed(
        out.a_db,
        &field(O_AREACR, "Basic Transmission Loss")
    ));
    check_report(&out, O_AREACR);
}

#[test]
fn cmd_example_area_cr_table() {
    let confidences = [50.0, 75.0, 90.0];
    let table = O_AREACR_TBL.split("Space     50").nth(1).unwrap();
    let mut count = 0;
    let mut worst: f64 = 0.0;
    let mut modes = [0usize; 4];
    for line in table.lines().skip(1).filter(|l| !l.trim().is_empty()) {
        let v: Vec<f64> = line
            .split_whitespace()
            .map(|s| s.parse().unwrap())
            .collect();
        assert_eq!(v.len(), 5);
        for (k, &conf) in confidences.iter().enumerate() {
            let out = itm_area_cr_ex(
                3.0, 3.0, 0, 0, v[0], 0.0, 5, 301.0, 10000.0, 1, 15.0, 0.005, 3, conf, 90.0,
            )
            .unwrap();
            // The report states warning flags 0x0000 for the whole table.
            assert!(out.warnings.is_empty(), "d {}: {:?}", v[0], out.warnings);
            let fs_err = (out.inter_values.a_fs_db - v[1]).abs();
            assert!(fs_err <= 0.051);
            let err = (out.a_db - v[k + 2]).abs();
            worst = worst.max(err);
            assert!(
                err <= 0.051,
                "d {} conf {conf}: {} vs {}",
                v[0],
                out.a_db,
                v[k + 2]
            );
            modes[out.inter_values.mode.code() as usize] += 1;
            count += 1;
        }
    }
    assert_eq!(count, 57);
    println!("o_areacr_tbl: 57/57 pass, worst error {worst:.4} dB, modes {modes:?}");
    // The table must exercise all three propagation modes to be a meaningful check.
    assert!(modes[1] > 0 && modes[2] > 0 && modes[3] > 0, "{modes:?}");
}
