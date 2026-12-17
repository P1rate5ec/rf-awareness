//! RF awareness ESP32 Remote ID node (Phase 0 sketch, plan section 4.1).
//!
//! Receive-only (R4). Task graph:
//!
//! ```text
//! Wi-Fi driver ──promiscuous cb──► sniffer::on_frame ──(RID containers only)──► RID_CH ─┐
//!                     │                                                                ├─► encoder ─► ENV_CH ─► uplink ─► USB-Serial-JTAG
//!                     └─► COUNTERS (counters only, R1) ◄── channel_hopper ─► EVENT_CH ─┤
//!                                                              health ─► EVENT_CH ─────┘
//! ```
//!
//! Everything that is not chip-specific lives in `node-core` and is host-tested there.
#![no_std]
#![no_main]

extern crate alloc;

mod rid;
mod sniffer;
mod tasks;

use embassy_executor::Spawner;
use esp_hal::clock::CpuClock;
use esp_hal::timer::timg::TimerGroup;
use esp_hal::usb::usb_serial_jtag::UsbSerialJtag;
use esp_radio::wifi::{ControllerConfig, PowerSaveMode, WifiController};
use rfn_types::NodeId;
use static_cell::StaticCell;

use esp_backtrace as _;
use esp_println as _;

// Image header expected by the ESP-IDF second-stage bootloader.
esp_bootloader_esp_idf::esp_app_desc!();

/// Firmware version reported in `Health`.
pub const FW_VERSION: &str = env!("CARGO_PKG_VERSION");

#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    esp_println::logger::init_logger_from_env();
    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    // esp-radio needs a heap for the Wi-Fi blobs.
    esp_alloc::heap_allocator!(size: 96 * 1024);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0, peripherals.FROM_CPU_INTR0);

    let node = node_id();
    log::info!("node-esp32 {FW_VERSION} node={node}");

    // Wi-Fi in station mode, never associated: the radio only listens (R4).
    static WIFI: StaticCell<WifiController<'static>> = StaticCell::new();
    let mut controller =
        WifiController::new(peripherals.WIFI, ControllerConfig::default()).expect("wifi init");
    // No modem sleep: we want every beacon.
    controller
        .set_power_saving(PowerSaveMode::None)
        .expect("power save");
    let controller = WIFI.init(controller);

    let sniffer = controller.sniffer();

    let usb = UsbSerialJtag::new(peripherals.USB_DEVICE).into_async();
    let (_rx, tx) = usb.split();

    spawner.spawn(tasks::wifi_sniffer(sniffer).expect("spawn sniffer"));
    spawner.spawn(tasks::channel_hopper(controller).expect("spawn hopper"));
    spawner.spawn(tasks::encoder(node).expect("spawn encoder"));
    spawner.spawn(tasks::uplink(tx).expect("spawn uplink"));
    spawner.spawn(tasks::health().expect("spawn health"));
    // TODO(phase1): spawner.spawn(tasks::ble_scanner(..)) -- see tasks::ble_scanner notes.

    loop {
        embassy_time::Timer::after_secs(3600).await;
    }
}

/// Node identity: `"RFN1"` + base MAC + 6 zero bytes.
/// TODO(phase1): replace with the provisioned id stored next to the Ed25519 key in
/// encrypted NVS (plan section 4.4); the id is also the TLS certificate CN.
fn node_id() -> NodeId {
    let mac = esp_hal::efuse::base_mac_address();
    let mut id = [0u8; 16];
    id[..4].copy_from_slice(b"RFN1");
    id[4..10].copy_from_slice(mac.as_bytes());
    NodeId(id)
}
