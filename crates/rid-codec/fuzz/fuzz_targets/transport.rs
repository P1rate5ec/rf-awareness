#![no_main]
//! BLE and Wi-Fi transport unwrappers must never panic.
use libfuzzer_sys::fuzz_target;
use rid_codec::transport;

fuzz_target!(|data: &[u8]| {
    let _ = transport::unwrap_ble_legacy(data).map(|p| p.decode());
    let _ = transport::unwrap_ble_long_range(data).map(|p| p.decode());
    let _ = transport::unwrap_wifi_beacon(data).map(|p| p.decode());
    let _ = transport::unwrap_wifi_nan(data).map(|p| p.decode());
});
