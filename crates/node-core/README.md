# node-core

`no_std`, allocation-free core logic shared by the ESP32 node firmware
(`firmware/node-esp32`) and host tools/simulators. No HAL, no radio access (R4), so all of
it is tested on the host with `cargo test`.

## API

| Module | Key items | Purpose |
|---|---|---|
| `hop` | `HopConfig::{default_rid, uniform, new}`, `HopScheduler::{new, poll, current, deadline_ms}` | 2.4 GHz channel-hop plan. Default 1 (100 ms) → 6 (300 ms) → 11 (100 ms). Driven by a ms clock; late polls skip slots without drift. |
| `counters` | `ChannelCounters::{record, take_window}` | Per-channel frame/mgmt/RSSI counters → `rfn_types::ChannelStats` windows (R1: counters only). |
| `queue` | `EventQueue<T, N>` (tail drop, `dropped()`, `high_water()`), `DropCounter` (atomic) | Bounded buffering with drop accounting for `Health.dropped_events`. |
| `filter` | `prefilter(frame, ch, rssi) -> FrameClass`, `prefilter_ble_adv`, `RidCandidate`, `trait RidFilter`, `NullRidFilter` | **R1 boundary.** Classifies 802.11 frames; copies only the Remote ID container (ASTM OUI `FA:0B:BC` type `0x0D` vendor IE body, or NAN Service Descriptor Attribute with service id `88:69:19:9D:92:09`). Everything else becomes a counter class. `RidFilter` is implemented in firmware with `rid-codec`. |
| `framing` | `encode_frame`, `Deframer::{push, push_raw, feed, stats}`, `FrameError`, `MAX_FRAME` | Serial uplink: `00 | COBS(postcard(Envelope) ‖ CRC-32/ISO-HDLC LE) | 00`. Streaming deframer resyncs on every `00`. |
| `envelope` | `EnvelopeBuilder::{new, build}` | Unsigned envelopes with monotonically increasing `seq`. Signing (`sig`) is TODO via `rfn-envelope`. |

`RidCandidate.bytes` layout: Wi-Fi beacon → vendor IE body from the OUI
(`FA 0B BC 0D counter pack…`); NAN → SDA body from the service id; BLE → service data after
UUID `0xFFFA` (`0D counter msg…`).

`ChannelStats.window_ms` is the wall-clock window, not the time actually spent listening
on that channel (the hopper splits time 20/60/20 by default).

## Tests

```sh
cargo test -p node-core          # unit + proptest + tests/pipeline.rs
cargo clippy -p node-core --all-targets -- -D warnings
cargo build -p node-core --target riscv32imac-unknown-none-elf   # no_std check
```

Property tests: 100k random frames through `prefilter` (plan R1 acceptance test: nothing
but counters or an exact RID container leaves it), structured beacons with random IE soup,
framing round trips of arbitrary envelopes, random garbage and truncated frames
interleaved with valid frames (every valid frame recovered in order, nothing invented),
pure noise never accepted, queue conservation (pushed = popped + dropped).
