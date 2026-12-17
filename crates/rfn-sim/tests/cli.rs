//! CLI smoke tests: `validate` exit codes/messages and `run --fast --out`.

use std::path::PathBuf;
use std::process::Command;

fn bin() -> Command {
    Command::new(env!("CARGO_BIN_EXE_rfn-sim"))
}

fn scenario(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../scenarios")
        .join(name)
}

#[test]
fn validate_ok_and_invalid() {
    let out = bin()
        .arg("validate")
        .arg(scenario("two-drones.toml"))
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    assert!(String::from_utf8_lossy(&out.stdout).starts_with("OK:"));

    let dir = std::env::temp_dir().join(format!("rfn-sim-cli-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let bad = dir.join("bad.toml");
    std::fs::write(&bad, "[scenario]\nname = \"x\"\nduration_s = -1\nseed = 1\n[site]\nname = \"t\"\norigin = { lat = 43.85, lon = -79.03 }\n").unwrap();
    let out = bin().arg("validate").arg(&bad).output().unwrap();
    assert!(!out.status.success());
    let err = String::from_utf8_lossy(&out.stderr);
    assert!(
        err.contains("scenario.duration_s") && err.contains("at least one [[node]]"),
        "{err}"
    );
    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn run_fast_writes_jsonl() {
    let dir = std::env::temp_dir().join(format!("rfn-sim-run-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let out_path = dir.join("events.jsonl");
    let out = bin()
        .args(["run", "--fast", "--duration-s", "60", "--out"])
        .arg(&out_path)
        .arg(scenario("two-drones.toml"))
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(
        stderr.contains("stream sha256") && stderr.contains("rid_observation"),
        "{stderr}"
    );
    let file = std::fs::File::open(&out_path).unwrap();
    let events = rfn_sim::read_jsonl(std::io::BufReader::new(file)).unwrap();
    assert!(!events.is_empty());
    // Default output carries no operator data (R5).
    let text = std::fs::read_to_string(&out_path).unwrap();
    assert!(!text.contains("CAN-OP-SIM"));
    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn run_realtime_fast_speed() {
    // Real-time path (tokio interval) at high speed: 2 s of scenario at x40.
    let out = bin()
        .args(["run", "--speed", "40", "--duration-s", "2"])
        .arg(scenario("quiet-background.toml"))
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert_eq!(
        stdout.lines().count(),
        3,
        "one Health per node at t = 0:\n{stdout}"
    );
}
