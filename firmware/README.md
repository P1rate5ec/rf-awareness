# firmware/ — ESP32 Remote ID node

Separate Cargo workspace (not a member of the host workspace) so the embedded target and
the esp-* crates stay out of the host lockfile. Shared logic is the host crate
`crates/node-core` (path dependency), which carries all host tests.

`node-esp32`: Embassy firmware, plan section 4.1. Receive-only.

| Task | Does |
|---|---|
| `wifi_sniffer` | Owns the esp-radio `Sniffer`, registers `sniffer::on_frame`, enables promiscuous mode. |
| `channel_hopper` | `node_core::HopScheduler` (1/6/11, 300 ms dwell on 6); closes a `ChannelStats` window every 10 s. |
| `encoder` | `RID_CH` + `EVENT_CH` → `RidFilter` (rid-codec, TODO) → `EnvelopeBuilder` → `ENV_CH`. Signing TODO via `rfn-envelope`. |
| `uplink` | `node_core::encode_frame` → USB-Serial-JTAG. 500 ms write timeout; unread frames are dropped and counted. |
| `health` | Every 30 s: uptime, free heap, total drops, fw version (temperature TODO). |
| `ble_scanner` | TODO(phase1), notes in `src/tasks.rs`. |

Logs (`esp-println`) go to **UART0**, so the USB-Serial-JTAG port carries only frames.

## R1 filter guarantee

The promiscuous callback (`src/sniffer.rs`) runs in the Wi-Fi driver context and:

1. counts every frame per channel (frames, management frames, RSSI) — counters only;
2. parses only frames the driver tags as management, with `node_core::prefilter`;
3. copies **only** the Remote ID container — the ASTM vendor IE (OUI `FA:0B:BC`, type
   `0x0D`) of a beacon/probe response, or the NAN Service Descriptor Attribute whose
   service id is the Remote ID one — into a bounded 32-slot channel (`try_send`; full ⇒
   drop and count). Addresses, SSIDs, other IEs, data and control frames are never copied.

Remote ID is public broadcast (R2); decoding the container is `rid-codec`'s job. The R1
property test (100k random frames) lives in `crates/node-core/src/filter.rs`.

R4: the node never associates or scans actively. `firmware/clippy.toml` denies
`Sniffer::send_raw_frame`, `WifiController::connect_async` and
`WifiController::scan_async` (verified: a call to `send_raw_frame` fails clippy).

## Versions

Pinned to the last esp-rs generation that supports rustc 1.97 (the workspace
`rust-version`, so the MSRV-aware resolver selects it): esp-hal 1.2.3, esp-radio
`=1.0.0-beta.1` (beta.2 is yanked; 1.0.0-rc.0 / esp-hal 1.3 need rustc 1.100),
esp-rtos 0.4, esp-alloc 0.11, esp-backtrace 0.20, esp-println 0.18,
esp-bootloader-esp-idf 0.6, embassy-executor 0.10, embassy-time 0.5, embassy-sync 0.8.
`sniffer` and `unstable` features of esp-radio are required: these APIs can change
between releases; all radio calls are in `src/sniffer.rs` and `src/tasks.rs`.

## Build (no hardware needed)

ESP32-C6 (RISC-V, stable Rust) is the CI target:

```sh
rustup target add riscv32imac-unknown-none-elf
cd firmware
cargo build --release          # target set in .cargo/config.toml
cargo clippy --release -- -D warnings
```

ESP32-S3 (Xtensa) is documented, not built in CI: install the `esp` toolchain with
[`espup`](https://github.com/esp-rs/espup) (`espup install`, then source `export-esp.sh`), and

```sh
cargo +esp build --release --target xtensa-esp32s3-none-elf \
  --no-default-features --features esp32s3 -Zbuild-std=core,alloc
```

S3 also needs an `xtensa-esp32s3-none-elf` section in `.cargo/config.toml` (runner
`espflash flash --monitor --chip esp32s3`, same `force-frame-pointers` flag). Unverified.

## Flashing (future, with a board)

Not done by CI or agents. With [`espflash`](https://github.com/esp-rs/espflash):

```sh
cargo install espflash --locked
cargo run --release            # runner: espflash flash --monitor --chip esp32c6
```

The hub reads frames from the USB-Serial-JTAG CDC device (e.g. `/dev/ttyACM0`) with
`node_core::Deframer`; logs are on UART0 (separate USB-UART adapter, 115200 baud).

## What cannot be tested without hardware

- Wi-Fi promiscuous capture, channel switching, RSSI and the driver's frame-type tags.
  Espressif's QEMU fork emulates CPU/memory/some peripherals but has **no Wi-Fi or
  Bluetooth**, and Wokwi has no promiscuous capture [unverified], so radio code is
  only compile-checked. A QEMU/Wokwi boot smoke test (scheduler, encoder, framing on the
  serial port) is milestone F2, not done yet.
- Whether NAN service discovery frames reach the promiscuous callback on channel 6.
- USB-Serial-JTAG throughput and behaviour when no host is attached (write timeout path).
- BLE Remote ID (not implemented; coded-PHY scanning support in Rust is unverified).
- Miss rate under Wi-Fi/BLE coexistence (Phase 1 measurement).

Everything chip-independent (filter, hopping, counters, queues, framing, envelopes) is
covered by `cargo test -p node-core` on the host.
