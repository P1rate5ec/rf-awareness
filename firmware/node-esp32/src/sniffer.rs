//! Promiscuous-mode callback: the R1 boundary on the device.
//!
//! Runs in the Wi-Fi driver's context, so it does only O(frame length) parsing and
//! non-blocking work. Every frame increments counters. Only management frames that carry
//! a Remote ID container (ASTM OUI `FA:0B:BC` vendor IE, or NAN RID service descriptor)
//! have *that container* copied, by `node_core::prefilter`, into the bounded `RID_CH`.
//! No other byte of any frame is stored or forwarded.

use core::cell::RefCell;

use critical_section::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use esp_radio::wifi::sniffer::PromiscuousPkt;
use node_core::{ChannelCounters, DropCounter, FrameClass, RidCandidate, prefilter};

/// `wifi_promiscuous_pkt_type_t::WIFI_PKT_MGMT` (esp-wifi-sys; the module is not public).
const WIFI_PKT_MGMT: u32 = 0;

/// RID containers waiting for the encoder. Full => drop newest and count.
pub static RID_CH: Channel<CriticalSectionRawMutex, RidCandidate, 32> = Channel::new();
/// RID containers dropped because `RID_CH` was full.
pub static RID_DROPS: DropCounter = DropCounter::new();
/// Per-channel counters; window taken by the channel hopper.
pub static COUNTERS: Mutex<RefCell<ChannelCounters>> =
    Mutex::new(RefCell::new(ChannelCounters::new(0)));

/// Registered with `Sniffer::set_receive_cb`.
pub fn on_frame(pkt: PromiscuousPkt<'_>) {
    let channel = u8::try_from(pkt.rx_cntl.channel).unwrap_or(0);
    let rssi = pkt
        .rx_cntl
        .rssi
        .clamp(i32::from(i8::MIN), i32::from(i8::MAX)) as i8;
    // The driver already knows the frame type; skip parsing anything that is not management.
    let class = if pkt.frame_type == WIFI_PKT_MGMT {
        prefilter(pkt.data, channel, rssi)
    } else {
        FrameClass::Other
    };
    critical_section::with(|cs| {
        COUNTERS
            .borrow_ref_mut(cs)
            .record(channel, rssi, class.is_mgmt())
    });
    if let FrameClass::Rid(candidate) = class
        && RID_CH.try_send(candidate).is_err()
    {
        RID_DROPS.inc();
    }
}
