//! Guards for ADR 0003: the `smoltcp` device in `src/phy.rs` is the one place this crate
//! names `transmit`, and nothing in the crate can reach a real network interface, a
//! socket, a file or a radio. These checks read the crate's own sources and manifest.

use std::path::Path;

const MANIFEST: &str = include_str!("../Cargo.toml");
const PHY: &str = include_str!("../src/phy.rs");

/// `smoltcp` feature prefixes that open a real interface (`phy-raw_socket`,
/// `phy-tuntap_interface`) or pull in `libc`.
const HARDWARE_FEATURES: [&str; 2] = ["phy-", "libc"];

#[test]
fn smoltcp_has_no_interface_features() {
    let doc: toml::Table = toml::from_str(MANIFEST).unwrap();
    let smol = &doc["dependencies"]["smoltcp"];
    assert_eq!(
        smol.get("default-features").and_then(toml::Value::as_bool),
        Some(false),
        "default features would enable the raw-socket and TUN/TAP devices"
    );
    for f in smol["features"].as_array().unwrap() {
        let f = f.as_str().unwrap();
        for bad in HARDWARE_FEATURES {
            assert!(
                !f.starts_with(bad),
                "smoltcp feature `{f}` reaches hardware"
            );
        }
    }
}

#[test]
fn no_os_network_or_radio_dependency() {
    let doc: toml::Table = toml::from_str(MANIFEST).unwrap();
    let deps = doc["dependencies"].as_table().unwrap();
    let names: Vec<&str> = deps.keys().map(String::as_str).collect();
    assert_eq!(
        names,
        ["serde", "smoltcp", "thiserror"],
        "new dependency: review against ADR 0003"
    );
}

#[test]
fn phy_device_stays_in_memory_and_is_the_only_tx_site() {
    // The device appends to a Vec; it must not touch the OS.
    for banned in [
        "std::net",
        "std::fs",
        "std::process",
        "std::os",
        "unsafe",
        "extern",
    ] {
        assert!(!PHY.contains(banned), "phy.rs uses `{banned}`");
    }
    assert!(
        PHY.contains("pub(crate) struct SimDevice"),
        "device must stay crate-private"
    );
    let src = Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
    for entry in std::fs::read_dir(src).unwrap() {
        let path = entry.unwrap().path();
        if path.file_name().is_some_and(|n| n == "phy.rs") {
            continue;
        }
        let text = std::fs::read_to_string(&path).unwrap();
        for (i, line) in text.lines().enumerate() {
            // Code only, as the xtask R4 scan sees it; comments may say the word.
            let code = line.split("//").next().unwrap_or("");
            let mentions = code
                .split(|c: char| !(c.is_alphanumeric() || c == '_'))
                .any(|w| w == "transmit" || w == "r#transmit");
            assert!(!mentions, "{}:{} names `transmit`", path.display(), i + 1);
        }
    }
}
