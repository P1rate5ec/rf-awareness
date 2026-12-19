# rid-codec

`no_std`, no-alloc, `forbid(unsafe_code)` codec for ASTM F3411-22a / Open Drone ID
(ODID) broadcast Remote ID. It is the only crate that parses payload bytes, and it only
parses Remote ID, which is a public broadcast (design rule R2). Field layouts and scaling
follow the Apache-2.0 [opendroneid-core-c](https://github.com/opendroneid/opendroneid-core-c)
reference (licence checked 2026-12-17). No code was copied from it.

## API

| Item | Purpose |
|---|---|
| `Message::parse(&[u8])` / `Message::encode()` | 25-byte messages: Basic ID (0x0), Location/Vector (0x1), Authentication (0x2, header only), Self-ID (0x3), System (0x4), Operator ID (0x5) |
| `MessagePack::parse`, `encode_pack`, `decode_payload` | Message Pack (0xF); `decode_payload` flattens one message or a pack into `Messages` (`heapless::Vec<Message, 9>`) |
| `Location::{direction_deg, speed_cms, vspeed_cms, position, timestamp}` and setters, `Altitude::{from_dm, decimetres}` | Integer physical units. Lat/lon in 1e-7 deg, altitude `(m + 1000) * 2` in 0.5 m units, speed 0.25 m/s (or 0.75 m/s above 63.75 m/s with the multiplier), vertical speed 0.5 m/s, timestamp in tenths of a second after the hour |
| `transport::unwrap_ble_legacy` / `unwrap_ble_long_range` | BLE Service Data AD (type 0x16, UUID 0xFFFA, app code 0x0D, counter, payload) |
| `transport::unwrap_wifi_beacon` | Beacon / probe response vendor IE (OUI FA:0B:BC, type 0x0D, counter, pack) |
| `transport::unwrap_wifi_nan` | NAN Service Discovery Frame, service ID = SHA-256("org.opendroneid.remoteid")[..6] |
| `transport::write_*` | Builders for simulation and tests (they only write bytes into buffers; nothing here touches a radio, R4) |
| `filter_wifi_mgmt(&[u8]) -> FilterResult` | R1 gate: `RemoteId(RidFrame)` or `Counters { frame_type, subtype }` and nothing else |
| `UasData::ingest`, `to_rid_obs(&UasData, transport, rssi, channel) -> rfn_types::RidObs` | Aggregates Basic ID + Location + System + Operator ID; operator ID and operator location are wrapped in `PersonalInfo` (R5) |

Privacy (R5): `System::operator` is a `PersonalInfo<OperatorLocation>` and `OperatorId::id`
is a `PersonalInfo<[u8; 20]>`, so their `Debug` output is redacted inside this crate too.
Do not log them.

## Notes and limits

- The decoder accepts any protocol version nibble; the encoder writes version 2 (F3411-22a).
- Binary UAS IDs (UTM UUID, specific session ID) are shown in `RidObs::uas_id` as hex of
  the first 10 bytes, because the schema field is `String<20>`.
- NAN: the order of the optional Service Descriptor Attribute fields (binding bitmap,
  matching filter, service response filter, service info) is **unverified** against the
  Wi-Fi Aware spec. Frames laid out like opendroneid-core-c's sender are tested.
- TODO(phase1): authentication page assembly and signature checks; differential tests
  against opendroneid-core-c and real captures; per-transmitter aggregation keyed by a
  hashed MAC (done by the caller today).

## Testing

```sh
cargo test -p rid-codec      # unit, known-vector and proptest suites (~15 s)
cargo clippy -p rid-codec --all-targets -- -D warnings
# Fuzzing (separate workspace, needs nightly + cargo-fuzz):
cd crates/rid-codec/fuzz && cargo +nightly fuzz run wifi_filter
```

The R1 property test feeds 100 000 random frames plus 20 000 random management frames
through `filter_wifi_mgmt` and asserts that only counters come out unless the frame
carries the ASTM vendor IE or the NAN service ID.
