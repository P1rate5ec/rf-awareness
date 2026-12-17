//! End-to-end: run the real `xtask` binary against fixture trees with the repository's
//! own `compliance/` configuration and check exit codes and output.

use std::path::{Path, PathBuf};
use std::process::{Command, Output};

fn manifest_dir() -> &'static Path {
    Path::new(env!("CARGO_MANIFEST_DIR"))
}

fn config_dir() -> PathBuf {
    manifest_dir().join("../../compliance")
}

fn run(fixture: &str, extra: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_xtask"))
        .arg("compliance")
        .arg("--root")
        .arg(manifest_dir().join("fixtures").join(fixture))
        .arg("--config")
        .arg(config_dir())
        .args(extra)
        .output()
        .expect("xtask runs")
}

fn stdout(o: &Output) -> String {
    String::from_utf8_lossy(&o.stdout).into_owned()
}

#[test]
fn clean_tree_passes_every_check() {
    let o = run("clean", &[]);
    assert_eq!(o.status.code(), Some(0), "{}", stdout(&o));
    assert!(stdout(&o).contains("all checks passed"));
}

#[test]
fn each_failing_tree_fails_with_its_rule() {
    for (fixture, rule) in [
        ("r1-fail", "[R1]"),
        ("banned-fail", "[R8]"),
        ("banned-firmware-fail", "[R1]"),
        ("r3-fail", "[R3]"),
        ("r4-fail", "[R4]"),
        ("r9-fail", "[R9]"),
    ] {
        let o = run(fixture, &[]);
        assert_eq!(o.status.code(), Some(1), "{fixture}: {}", stdout(&o));
        assert!(stdout(&o).contains(rule), "{fixture}: {}", stdout(&o));
    }
}

#[test]
fn only_flag_limits_checks() {
    // r4-fail breaks R4 only, so running R9 alone passes.
    let o = run("r4-fail", &["--only", "r9"]);
    assert_eq!(o.status.code(), Some(0), "{}", stdout(&o));
    let o = run("r4-fail", &["--only", "r4"]);
    assert_eq!(o.status.code(), Some(1), "{}", stdout(&o));
}

#[test]
fn binary_symbol_check_runs_on_a_real_binary() {
    // The xtask binary itself contains no SDR transmit symbols.
    let o = run(
        "clean",
        &["--only", "r1", "--binary", env!("CARGO_BIN_EXE_xtask")],
    );
    assert_eq!(o.status.code(), Some(0), "{}", stdout(&o));
    assert!(stdout(&o).contains("R4 transmit symbols in"));
}

#[test]
fn usage_errors_exit_2() {
    let o = run("clean", &["--only", "r42"]);
    assert_eq!(o.status.code(), Some(2));
    let o = Command::new(env!("CARGO_BIN_EXE_xtask"))
        .arg("frobnicate")
        .output()
        .unwrap();
    assert_eq!(o.status.code(), Some(2));
}
