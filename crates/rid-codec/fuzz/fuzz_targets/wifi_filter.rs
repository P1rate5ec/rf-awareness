#![no_main]
//! R1 filter: never panics; Remote ID output only for frames carrying the ASTM vendor IE
//! or the NAN ODID service ID.
use libfuzzer_sys::fuzz_target;
use rid_codec::transport::{ASTM_OUI, ASTM_OUI_TYPE, NAN_SERVICE_ID};
use rid_codec::{FilterResult, filter_wifi_mgmt};

fn contains(hay: &[u8], needle: &[u8]) -> bool {
    hay.windows(needle.len()).any(|w| w == needle)
}

fuzz_target!(|data: &[u8]| {
    if let FilterResult::RemoteId(_) = filter_wifi_mgmt(data) {
        let ie = [ASTM_OUI[0], ASTM_OUI[1], ASTM_OUI[2], ASTM_OUI_TYPE];
        assert!(contains(data, &ie) || contains(data, &NAN_SERVICE_ID));
    }
});
