//! R1 gate for raw 802.11 frames from a promiscuous sniffer.
//!
//! [`filter_wifi_mgmt`] returns either decoded Remote ID ([`FilterResult::RemoteId`]) or
//! only the frame type and subtype ([`FilterResult::Counters`]). Nothing else from a
//! non-Remote ID frame (addresses, SSIDs, payload bytes) can leave this function: the
//! result types have no field that could carry them.

use crate::pack::Messages;
use crate::transport::{RidPayload, mgmt_body, subtype, unwrap_wifi_beacon, unwrap_wifi_nan};
use rfn_types::RidTransport;

/// `frame_type`/`subtype` value used when the frame is too short to have a frame-control
/// byte.
pub const MALFORMED: u8 = 0xFF;

/// Decoded Remote ID content of one frame. Only public-broadcast Remote ID fields.
#[derive(Debug, Clone, PartialEq)]
pub struct RidFrame {
    /// Transport (Wi-Fi beacon or NAN).
    pub transport: RidTransport,
    /// Transport message counter.
    pub counter: u8,
    /// Decoded messages (pack flattened).
    pub messages: Messages,
}

/// Output of [`filter_wifi_mgmt`].
// no_std/no-alloc: boxing the large variant is not an option; ~0.5 KB on the stack is fine.
#[allow(clippy::large_enum_variant)]
#[derive(Debug, Clone, PartialEq)]
pub enum FilterResult {
    /// The frame is a Remote ID broadcast; here are its messages.
    RemoteId(RidFrame),
    /// Not Remote ID (or not decodable): only the 802.11 type/subtype for counters.
    Counters {
        /// 802.11 frame type (0 mgmt, 1 ctrl, 2 data, 3 ext), or [`MALFORMED`].
        frame_type: u8,
        /// 802.11 subtype, or [`MALFORMED`].
        subtype: u8,
    },
}

/// Classify a raw 802.11 frame (starting at frame control; strip radiotap first).
///
/// Remote ID is recognised in beacons / probe responses (ASTM vendor IE, OUI FA:0B:BC
/// type 0x0D) and in NAN service discovery action frames (ODID service ID). A frame that
/// looks like Remote ID but fails to decode is reduced to counters.
pub fn filter_wifi_mgmt(frame: &[u8]) -> FilterResult {
    let Some(&b0) = frame.first() else {
        return FilterResult::Counters {
            frame_type: MALFORMED,
            subtype: MALFORMED,
        };
    };
    let counters = FilterResult::Counters {
        frame_type: (b0 >> 2) & 0x03,
        subtype: b0 >> 4,
    };
    let Some((fc, _sa, _body)) = mgmt_body(frame) else {
        return counters;
    };
    let payload = match fc.subtype {
        subtype::BEACON | subtype::PROBE_RESP => unwrap_wifi_beacon(frame),
        subtype::ACTION => unwrap_wifi_nan(frame),
        _ => return counters,
    };
    match payload.and_then(|p: RidPayload<'_>| p.decode().map(|m| (p, m))) {
        Ok((p, messages)) => FilterResult::RemoteId(RidFrame {
            transport: p.transport,
            counter: p.counter,
            messages,
        }),
        Err(_) => counters,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn short_and_non_mgmt_frames_are_counters() {
        assert_eq!(
            filter_wifi_mgmt(&[]),
            FilterResult::Counters {
                frame_type: MALFORMED,
                subtype: MALFORMED
            }
        );
        assert_eq!(
            filter_wifi_mgmt(&[0x88]),
            FilterResult::Counters {
                frame_type: 2,
                subtype: 8
            }
        );
        assert_eq!(
            filter_wifi_mgmt(&[0x80, 0, 0]),
            FilterResult::Counters {
                frame_type: 0,
                subtype: 8
            }
        );
    }
}
