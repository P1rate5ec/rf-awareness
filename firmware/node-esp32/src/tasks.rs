//! Embassy tasks (plan section 4.1).

use embassy_futures::select::{Either, select};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Instant, Ticker, Timer, with_timeout};
use embedded_io_async::Write;
use esp_hal::Async;
use esp_hal::usb::usb_serial_jtag::UsbSerialJtagTx;
use esp_radio::wifi::sniffer::Sniffer;
use esp_radio::wifi::{SecondaryChannel, WifiController};
use heapless::String;
use node_core::{
    DropCounter, EnvelopeBuilder, HopConfig, HopScheduler, MAX_FRAME, RidFilter, encode_frame,
};
use rfn_types::{Envelope, Event, Health, NodeId, TimeQuality, Timestamp};

use crate::sniffer::{COUNTERS, RID_CH, RID_DROPS};

/// Non-RID events (channel stats, health) waiting for the encoder.
static EVENT_CH: Channel<CriticalSectionRawMutex, Event, 8> = Channel::new();
static EVENT_DROPS: DropCounter = DropCounter::new();
/// Signed (TODO) envelopes waiting for the uplink.
static ENV_CH: Channel<CriticalSectionRawMutex, Envelope, 16> = Channel::new();
/// Envelopes dropped because the host was not reading (write timeout).
static UPLINK_DROPS: DropCounter = DropCounter::new();

/// Channel-stats window length.
const STATS_WINDOW: Duration = Duration::from_secs(10);
const HEALTH_PERIOD: Duration = Duration::from_secs(30);
/// A frame not accepted by the host within this time is dropped and counted.
const UPLINK_WRITE_TIMEOUT: Duration = Duration::from_millis(500);

fn now_ms() -> u64 {
    Instant::now().as_millis()
}

/// No time sync on the node yet: uptime, marked `Free`. The hub re-stamps on ingest.
/// TODO(phase1): GNSS/PPS or hub-provided time sync.
fn now_ts() -> Timestamp {
    Timestamp {
        unix_ns: Instant::now().as_micros().saturating_mul(1000),
        quality: TimeQuality::Free,
    }
}

fn push_event(ev: Event) {
    if EVENT_CH.try_send(ev).is_err() {
        EVENT_DROPS.inc();
    }
}

/// Owns the sniffer for the life of the firmware (dropping it disables promiscuous mode).
#[embassy_executor::task]
pub async fn wifi_sniffer(mut sniffer: Sniffer) {
    sniffer.set_receive_cb(crate::sniffer::on_frame);
    sniffer
        .set_promiscuous_mode(true)
        .expect("promiscuous mode");
    log::info!("sniffer: promiscuous mode on");
    // TODO(phase1): NAN SDFs are sent in discovery windows on channel 6; check whether the
    // blob delivers them in promiscuous mode or needs esp_wifi_set_promiscuous_filter.
    core::future::pending::<()>().await;
}

/// Hops 1/6/11 (longer dwell on 6) and closes a channel-stats window every `STATS_WINDOW`.
#[embassy_executor::task]
pub async fn channel_hopper(wifi: &'static mut WifiController<'static>) {
    let mut hop = HopScheduler::new(HopConfig::default_rid(), now_ms());
    if let Err(e) = wifi.set_channel(hop.current(), SecondaryChannel::None) {
        log::warn!("set_channel: {e:?}");
    }
    critical_section::with(|cs| {
        COUNTERS.borrow_ref_mut(cs).take_window(now_ms());
    });
    let mut next_window = Instant::now() + STATS_WINDOW;
    loop {
        let deadline = Instant::from_millis(hop.deadline_ms()).min(next_window);
        Timer::at(deadline).await;
        if let Some(ch) = hop.poll(now_ms())
            && let Err(e) = wifi.set_channel(ch, SecondaryChannel::None)
        {
            log::warn!("set_channel({ch}): {e:?}");
        }
        if Instant::now() >= next_window {
            next_window += STATS_WINDOW;
            let windows =
                critical_section::with(|cs| COUNTERS.borrow_ref_mut(cs).take_window(now_ms()));
            for w in windows {
                push_event(Event::ChannelStats(w));
            }
        }
    }
}

/// Turns RID candidates and other events into envelopes.
#[embassy_executor::task]
pub async fn encoder(node: NodeId) {
    // TODO(phase1): restore the sequence base from NVS so `seq` is monotonic across reboots.
    let mut builder = EnvelopeBuilder::new(node, 0);
    let mut rid = crate::rid::filter();
    loop {
        let ev = match select(RID_CH.receive(), EVENT_CH.receive()).await {
            Either::First(candidate) => match rid.decode(&candidate) {
                Some(obs) => Event::RidObservation(obs),
                None => continue,
            },
            Either::Second(ev) => ev,
        };
        match builder.build(&ev, now_ts()) {
            // TODO(phase1): sign with rfn-envelope (Ed25519 over Envelope::signed_part) using
            // the node key from encrypted NVS before queueing. Until then sig is all zeros
            // and the hub must treat serial-attached nodes as unauthenticated.
            Ok(env) => ENV_CH.send(env).await,
            Err(e) => log::warn!("encode: {e:?}"),
        }
    }
}

/// Writes COBS+CRC frames to USB-Serial-JTAG. Logs go to UART0, never to this port.
#[embassy_executor::task]
pub async fn uplink(mut tx: UsbSerialJtagTx<'static, Async>) {
    let mut buf = [0u8; MAX_FRAME];
    loop {
        let env = ENV_CH.receive().await;
        let n = match encode_frame(&env, &mut buf) {
            Ok(n) => n,
            Err(e) => {
                log::warn!("frame: {e:?}");
                continue;
            }
        };
        // If no host is reading, the FIFO never drains: drop and count instead of stalling.
        match with_timeout(UPLINK_WRITE_TIMEOUT, tx.write_all(&buf[..n])).await {
            Ok(Ok(())) => {}
            _ => UPLINK_DROPS.inc(),
        }
    }
}

/// Heap, drops and uptime every 30 s.
#[embassy_executor::task]
pub async fn health() {
    let mut ticker = Ticker::every(HEALTH_PERIOD);
    loop {
        ticker.next().await;
        let dropped = RID_DROPS
            .get()
            .saturating_add(EVENT_DROPS.get())
            .saturating_add(UPLINK_DROPS.get());
        let mut fw_version = String::new();
        let _ = fw_version.push_str(crate::FW_VERSION);
        push_event(Event::Health(Health {
            uptime_s: u32::try_from(Instant::now().as_secs()).unwrap_or(u32::MAX),
            // TODO(phase1): on-die temperature sensor (esp_hal::tsens, unstable).
            temp_cdeg: None,
            free_heap: u32::try_from(esp_alloc::HEAP.free()).ok(),
            dropped_events: dropped,
            fw_version,
        }));
    }
}

// TODO(phase1): BLE Remote ID scanner.
//
// #[embassy_executor::task]
// async fn ble_scanner(ble: BleConnector<'static>) { ... }
//
// Notes:
// - esp-radio's `ble` feature (unstable) exposes an HCI transport (`bt-hci`); the host
//   would be `trouble-host`. Needs `coex` with Wi-Fi: one radio time-sliced, so expect
//   missed messages; measure the miss rate in Phase 1.
// - Legacy (BT4) Remote ID: passive scan, 1M PHY, AD type 0x16 service data UUID 0xFFFA.
// - Long range (BT5): extended advertising on LE Coded PHY. Unverified that esp-radio's
//   controller + trouble-host expose LE Set Extended Scan Parameters with Coded PHY on
//   C6/S3; fallback is raw HCI commands, or an ESP-IDF BLE component (plan 4.1 risks).
// - Scanning must be PASSIVE (no SCAN_REQ) to stay receive-only (R4).
// - Each advertisement goes through `node_core::filter::prefilter_ble_adv`, which keeps
//   only the Remote ID service data (R1), then into RID_CH like Wi-Fi candidates.
