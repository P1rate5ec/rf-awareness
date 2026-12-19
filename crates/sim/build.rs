//! Rebuild when the dashboard files change: they are embedded with `include_dir`.
fn main() {
    println!("cargo:rerun-if-changed=../../web");
    println!("cargo:rerun-if-changed=../../scenarios/platform/clock-demo.toml");
}
