#![no_main]
//! Single messages and message packs: parse must never panic; anything that parses must
//! re-encode and re-parse to the same value.
use libfuzzer_sys::fuzz_target;
use rid_codec::{Message, decode_payload};

fuzz_target!(|data: &[u8]| {
    if let Ok(m) = Message::parse(data) {
        let bytes = m.encode().expect("parsed message must encode");
        assert_eq!(Message::parse(&bytes).expect("re-parse"), m);
    }
    let _ = decode_payload(data);
});
