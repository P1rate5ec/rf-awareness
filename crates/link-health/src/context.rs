//! Spectrum context from receive-only sensor nodes, kept in time order.

use rfn_types::{Band, EmitterClass, Event, NodeId};

/// One context observation, in engineering units.
#[derive(Clone, Debug, PartialEq)]
pub enum CtxKind {
    /// Noise-floor rise in a band.
    Floor {
        band: Band,
        rise_db: f64,
        duration_s: f64,
    },
    /// An RF detection (features only).
    Det {
        band: Band,
        center_hz: f64,
        bw_hz: f64,
        duration_s: f64,
        burst_rate_hz: f64,
        hopping: bool,
        class: EmitterClass,
    },
    /// Wi-Fi channel counters.
    Chan { channel: u8, fps: f64 },
}

#[derive(Clone, Debug, PartialEq)]
pub struct CtxEvent {
    pub t_ns: u64,
    pub node: NodeId,
    pub kind: CtxKind,
}

/// Time-ordered store of context observations.
#[derive(Clone, Debug, Default)]
pub struct ContextStore {
    events: Vec<CtxEvent>,
}

impl ContextStore {
    /// Convert and store a node event. Returns false for events that are not context.
    pub fn push(&mut self, node: NodeId, t_ns: u64, ev: &Event) -> bool {
        let kind = match ev {
            Event::FloorRise(f) => CtxKind::Floor {
                band: f.band,
                rise_db: (f64::from(f.current_cdb) - f64::from(f.baseline_cdb)) / 10.0,
                duration_s: f64::from(f.duration_ms) / 1e3,
            },
            Event::RfDetection(d) => CtxKind::Det {
                band: d.band,
                center_hz: d.center_hz as f64,
                bw_hz: f64::from(d.bandwidth_hz),
                duration_s: f64::from(d.duration_us) / 1e6,
                burst_rate_hz: f64::from(d.burst_rate_x100) / 100.0,
                hopping: d.hopping,
                class: d.class,
            },
            Event::ChannelStats(c) => CtxKind::Chan {
                channel: c.channel,
                fps: if c.window_ms == 0 {
                    0.0
                } else {
                    f64::from(c.frames) * 1e3 / f64::from(c.window_ms)
                },
            },
            _ => return false,
        };
        let e = CtxEvent { t_ns, node, kind };
        // Keep time order; equal times keep arrival order.
        let at = self.events.partition_point(|x| x.t_ns <= t_ns);
        self.events.insert(at, e);
        true
    }

    pub fn is_empty(&self) -> bool {
        self.events.is_empty()
    }

    pub fn len(&self) -> usize {
        self.events.len()
    }

    /// Events with `t0_ns <= t <= t1_ns`.
    pub fn range(&self, t0_ns: u64, t1_ns: u64) -> &[CtxEvent] {
        let a = self.events.partition_point(|x| x.t_ns < t0_ns);
        let b = self.events.partition_point(|x| x.t_ns <= t1_ns);
        self.events.get(a..b).unwrap_or(&[])
    }
}

/// Centre frequency (Hz) of a 2.4 GHz Wi-Fi channel (IEEE 802.11, channels 1 to 14).
pub fn wifi_channel_center_hz(channel: u8) -> Option<f64> {
    match channel {
        1..=13 => Some(2.412e9 + 5.0e6 * f64::from(channel - 1)),
        14 => Some(2.484e9),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wifi_centres_match_ieee_802_11() {
        // IEEE 802.11-2020, 2.4 GHz channel plan: ch 1 = 2412, ch 6 = 2437, ch 11 = 2462 MHz.
        assert_eq!(wifi_channel_center_hz(1), Some(2.412e9));
        assert_eq!(wifi_channel_center_hz(6), Some(2.437e9));
        assert_eq!(wifi_channel_center_hz(11), Some(2.462e9));
        assert_eq!(wifi_channel_center_hz(14), Some(2.484e9));
        assert_eq!(wifi_channel_center_hz(0), None);
    }
}
