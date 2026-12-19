//! Per-channel 2.4 GHz frame counters (R1: counters only, no frame content).
//!
//! The Wi-Fi sniffer callback calls [`ChannelCounters::record`] for every frame it sees;
//! a periodic task calls [`ChannelCounters::take_window`] to turn the accumulated counts
//! into [`ChannelStats`] events and start a new window. In firmware the aggregator lives
//! behind a `critical_section::Mutex<RefCell<_>>` because the callback runs in the Wi-Fi
//! driver context.

use heapless::Vec;
use rfn_types::ChannelStats;

/// Number of 2.4 GHz channels (1..=14).
pub const CHANNELS: usize = 14;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Slot {
    frames: u32,
    mgmt: u32,
    rssi_sum: i64,
    rssi_max: i8,
}

/// Aggregates per-channel counters over a time window.
#[derive(Clone, Debug)]
pub struct ChannelCounters {
    window_start_ms: u64,
    slots: [Slot; CHANNELS],
    /// Frames reported with a channel outside 1..=14 (driver oddities). Never reset.
    invalid_channel: u32,
}

impl ChannelCounters {
    pub const fn new(now_ms: u64) -> Self {
        const EMPTY: Slot = Slot {
            frames: 0,
            mgmt: 0,
            rssi_sum: 0,
            rssi_max: i8::MIN,
        };
        Self {
            window_start_ms: now_ms,
            slots: [EMPTY; CHANNELS],
            invalid_channel: 0,
        }
    }

    /// Count one received frame. O(1), no allocation, safe to call from the driver callback.
    pub fn record(&mut self, channel: u8, rssi_dbm: i8, is_mgmt: bool) {
        let Some(slot) = channel
            .checked_sub(1)
            .and_then(|i| self.slots.get_mut(usize::from(i)))
        else {
            self.invalid_channel = self.invalid_channel.saturating_add(1);
            return;
        };
        if slot.frames == 0 {
            slot.rssi_max = i8::MIN;
        }
        slot.frames = slot.frames.saturating_add(1);
        if is_mgmt {
            slot.mgmt = slot.mgmt.saturating_add(1);
        }
        slot.rssi_sum += i64::from(rssi_dbm);
        slot.rssi_max = slot.rssi_max.max(rssi_dbm);
    }

    pub fn invalid_channel(&self) -> u32 {
        self.invalid_channel
    }

    pub fn window_start_ms(&self) -> u64 {
        self.window_start_ms
    }

    /// Close the current window at `now_ms` and return one [`ChannelStats`] per channel
    /// that saw at least one frame, ordered by channel. Counters are reset.
    ///
    /// `window_ms` is the wall-clock window length (not the time the radio actually
    /// dwelt on that channel; see the crate README).
    pub fn take_window(&mut self, now_ms: u64) -> Vec<ChannelStats, CHANNELS> {
        let window_ms =
            u32::try_from(now_ms.saturating_sub(self.window_start_ms)).unwrap_or(u32::MAX);
        let mut out = Vec::new();
        for (i, slot) in self.slots.iter_mut().enumerate() {
            if slot.frames > 0 {
                let mean = div_round(slot.rssi_sum, i64::from(slot.frames));
                let stats = ChannelStats {
                    channel: (i + 1) as u8,
                    window_ms,
                    frames: slot.frames,
                    mgmt_frames: slot.mgmt,
                    mean_rssi_dbm: mean.clamp(i64::from(i8::MIN), i64::from(i8::MAX)) as i8,
                    max_rssi_dbm: slot.rssi_max,
                };
                // Capacity equals the number of slots, so this cannot fail.
                let _ = out.push(stats);
            }
            *slot = Slot {
                rssi_max: i8::MIN,
                ..Slot::default()
            };
        }
        self.window_start_ms = now_ms;
        out
    }
}

/// Integer division rounding half away from zero.
fn div_round(n: i64, d: i64) -> i64 {
    if (n < 0) == (d < 0) {
        (n + d / 2) / d
    } else {
        (n - d / 2) / d
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn window_aggregates_and_resets() {
        let mut c = ChannelCounters::new(1_000);
        c.record(6, -60, true);
        c.record(6, -70, false);
        c.record(6, -81, true);
        c.record(1, -90, false);
        let w = c.take_window(6_000);
        assert_eq!(w.len(), 2);
        assert_eq!(
            w[0],
            ChannelStats {
                channel: 1,
                window_ms: 5_000,
                frames: 1,
                mgmt_frames: 0,
                mean_rssi_dbm: -90,
                max_rssi_dbm: -90
            }
        );
        assert_eq!(
            w[1],
            ChannelStats {
                channel: 6,
                window_ms: 5_000,
                frames: 3,
                mgmt_frames: 2,
                mean_rssi_dbm: -70,
                max_rssi_dbm: -60
            }
        );
        // Next window starts empty and at the close time.
        assert!(c.take_window(7_000).is_empty());
        c.record(11, -50, false);
        let w = c.take_window(8_000);
        assert_eq!(w[0].window_ms, 1_000);
        assert_eq!(w[0].max_rssi_dbm, -50);
    }

    #[test]
    fn invalid_channels_are_counted_not_reported() {
        let mut c = ChannelCounters::new(0);
        c.record(0, -50, true);
        c.record(15, -50, true);
        c.record(200, -50, true);
        assert_eq!(c.invalid_channel(), 3);
        assert!(c.take_window(10).is_empty());
    }

    #[test]
    fn mean_rounds_to_nearest() {
        let mut c = ChannelCounters::new(0);
        c.record(3, -60, false);
        c.record(3, -61, false);
        // -60.5 rounds away from zero.
        assert_eq!(c.take_window(1)[0].mean_rssi_dbm, -61);
        c.record(3, 10, false);
        c.record(3, 11, false);
        assert_eq!(c.take_window(2)[0].mean_rssi_dbm, 11);
    }

    #[test]
    fn huge_window_saturates() {
        let mut c = ChannelCounters::new(0);
        c.record(1, -40, false);
        assert_eq!(c.take_window(u64::MAX)[0].window_ms, u32::MAX);
    }
}
