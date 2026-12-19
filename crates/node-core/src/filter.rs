//! R1 boundary: the only place raw 802.11 / BLE bytes are looked at on the node.
//!
//! [`prefilter`] runs inside the Wi-Fi driver's promiscuous callback. It classifies a frame
//! and, only for management frames that carry a Remote ID container, copies *just that
//! container* (the ASTM vendor IE body, or the NAN Remote ID service descriptor) into a
//! fixed-size [`RidCandidate`]. Addresses, other IEs, data frames and everything else
//! never leave this function: the caller only gets a [`FrameClass`] to bump counters.
//!
//! Remote ID (ASTM F3411 / Open Drone ID) is public broadcast and may be decoded (R2);
//! decoding the candidate into a [`rfn_types::RidObs`] is the job of a [`RidFilter`]
//! implementation backed by `rid-codec` (only `rid-codec` parses Remote ID payloads).

use heapless::Vec;
use rfn_types::{RidObs, RidTransport};

/// ASTM International IEEE OUI used for Remote ID vendor-specific IEs.
pub const ASTM_OUI: [u8; 3] = [0xFA, 0x0B, 0xBC];
/// Vendor-specific OUI type for Open Drone ID inside the ASTM OUI.
pub const ASTM_OUI_TYPE_ODID: u8 = 0x0D;
/// Wi-Fi Alliance OUI (carrier of NAN service discovery frames).
pub const WFA_OUI: [u8; 3] = [0x50, 0x6F, 0x9A];
/// WFA OUI type for NAN.
pub const WFA_OUI_TYPE_NAN: u8 = 0x13;
/// NAN service ID for Remote ID: first 6 bytes of SHA-256("org.opendroneid.remoteid").
pub const NAN_RID_SERVICE_ID: [u8; 6] = [0x88, 0x69, 0x19, 0x9D, 0x92, 0x09];
/// BLE 16-bit service UUID assigned to ASTM Remote ID.
pub const BLE_RID_UUID16: u16 = 0xFFFA;
/// Application code that follows the UUID in BLE Remote ID service data.
pub const BLE_RID_APP_CODE: u8 = 0x0D;

/// Max bytes copied out of a frame (one IE body fits in 255; NAN SDA bodies are bounded).
pub const MAX_CANDIDATE: usize = 255;

const IE_VENDOR: u8 = 221;
const NAN_ATTR_SDA: u8 = 0x03;
const ACTION_CAT_PUBLIC: u8 = 4;
const ACTION_PUBLIC_VENDOR: u8 = 9;
const AD_SERVICE_DATA_16: u8 = 0x16;

/// Remote ID container bytes copied out of a frame, plus reception metadata.
///
/// `bytes` layout by transport:
/// - `WifiBeacon`: the vendor IE body starting at the OUI: `FA 0B BC 0D <counter> <message pack>`.
/// - `WifiNan`: the NAN Service Descriptor Attribute body, starting at the 6-byte service id.
/// - `BleLegacy` / `BleLongRange`: the service-data AD body after the UUID:
///   `0D <counter> <message>`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RidCandidate {
    pub transport: RidTransport,
    pub channel: u8,
    pub rssi_dbm: i8,
    pub bytes: Vec<u8, MAX_CANDIDATE>,
}

/// What the pre-filter made of a frame. Only `Rid` carries bytes.
// The size difference is intentional: no heap in the Wi-Fi callback, and the value is
// moved straight into a fixed-size channel slot.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum FrameClass {
    /// Control or data frame, or not parseable as 802.11: counters only.
    Other,
    /// Management frame without a Remote ID container: counters only.
    Mgmt,
    /// Management frame with a Remote ID container.
    Rid(RidCandidate),
}

impl FrameClass {
    pub fn is_mgmt(&self) -> bool {
        !matches!(self, FrameClass::Other)
    }
}

/// Decodes Remote ID containers into observations. The firmware implements this with
/// `rid-codec`; `&mut self` lets an implementation merge messages across frames
/// (BLE legacy sends one message per advertisement).
pub trait RidFilter {
    fn decode(&mut self, candidate: &RidCandidate) -> Option<RidObs>;
}

/// A filter that decodes nothing (placeholder until `rid-codec` is wired in).
#[derive(Clone, Copy, Debug, Default)]
pub struct NullRidFilter;

impl RidFilter for NullRidFilter {
    fn decode(&mut self, _candidate: &RidCandidate) -> Option<RidObs> {
        None
    }
}

/// Classify a raw 802.11 frame (as delivered by a promiscuous-mode driver, starting at the
/// frame control field; a trailing FCS is tolerated) and copy out a Remote ID container if
/// there is one. Never panics, never allocates.
pub fn prefilter(frame: &[u8], channel: u8, rssi_dbm: i8) -> FrameClass {
    let [fc0, fc1, ..] = *frame else {
        return FrameClass::Other;
    };
    let version = fc0 & 0x03;
    let ftype = (fc0 >> 2) & 0x03;
    let subtype = fc0 >> 4;
    if version != 0 || ftype != 0 {
        return FrameClass::Other;
    }
    // Management header is 24 bytes, plus 4 for HT Control when the Order bit is set.
    let hdr = if fc1 & 0x80 != 0 { 28 } else { 24 };
    let Some(body) = frame.get(hdr..) else {
        return FrameClass::Mgmt;
    };
    let found = match subtype {
        // Beacon (8) or Probe Response (5): 12 fixed bytes, then IEs.
        5 | 8 => body
            .get(12..)
            .and_then(find_astm_ie)
            .map(|b| (RidTransport::WifiBeacon, b)),
        // Action (13) / Action No Ack (14): NAN Service Discovery Frame.
        13 | 14 => find_nan_rid(body).map(|b| (RidTransport::WifiNan, b)),
        _ => None,
    };
    match found.and_then(|(t, b)| candidate(t, b, channel, rssi_dbm)) {
        Some(c) => FrameClass::Rid(c),
        None => FrameClass::Mgmt,
    }
}

/// Extract a Remote ID container from BLE advertising data (AD structures). The caller
/// says which PHY it came from (legacy 1M or coded long range). Returns `None` for any
/// advertisement that is not Remote ID; its content is not retained.
pub fn prefilter_ble_adv(
    adv_data: &[u8],
    transport: RidTransport,
    rssi_dbm: i8,
) -> Option<RidCandidate> {
    let mut rest = adv_data;
    while let [len, tail @ ..] = rest {
        let len = usize::from(*len);
        if len == 0 {
            break;
        }
        let ad = tail.get(..len)?;
        rest = &tail[len..];
        if let [AD_SERVICE_DATA_16, u0, u1, data @ ..] = ad
            && u16::from_le_bytes([*u0, *u1]) == BLE_RID_UUID16
            && data.first() == Some(&BLE_RID_APP_CODE)
        {
            // BLE has no Wi-Fi channel; 0 means "not applicable".
            return candidate(transport, data, 0, rssi_dbm);
        }
    }
    None
}

fn candidate(
    transport: RidTransport,
    bytes: &[u8],
    channel: u8,
    rssi_dbm: i8,
) -> Option<RidCandidate> {
    Some(RidCandidate {
        transport,
        channel,
        rssi_dbm,
        bytes: Vec::from_slice(bytes).ok()?,
    })
}

/// Walk IEs and return the body (from the OUI) of the first ASTM Remote ID vendor IE.
fn find_astm_ie(mut ies: &[u8]) -> Option<&[u8]> {
    while let [id, len, tail @ ..] = ies {
        let body = tail.get(..usize::from(*len))?;
        if *id == IE_VENDOR
            && body.len() >= 4
            && body[..3] == ASTM_OUI
            && body[3] == ASTM_OUI_TYPE_ODID
        {
            return Some(body);
        }
        ies = &tail[usize::from(*len)..];
    }
    None
}

/// Return the Service Descriptor Attribute body of a NAN SDF announcing Remote ID.
fn find_nan_rid(action: &[u8]) -> Option<&[u8]> {
    let [
        ACTION_CAT_PUBLIC,
        ACTION_PUBLIC_VENDOR,
        o0,
        o1,
        o2,
        WFA_OUI_TYPE_NAN,
        attrs @ ..,
    ] = action
    else {
        return None;
    };
    if [*o0, *o1, *o2] != WFA_OUI {
        return None;
    }
    let mut rest = attrs;
    while let [id, l0, l1, tail @ ..] = rest {
        let len = usize::from(u16::from_le_bytes([*l0, *l1]));
        let body = tail.get(..len)?;
        if *id == NAN_ATTR_SDA && body.len() >= 6 && body[..6] == NAN_RID_SERVICE_ID {
            return Some(body);
        }
        rest = &tail[len..];
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use sha2::{Digest, Sha256};
    use std::vec::Vec as StdVec;

    fn mgmt_header(subtype: u8) -> StdVec<u8> {
        let mut f = vec![subtype << 4, 0x00, 0, 0];
        f.extend_from_slice(&[0xFF; 6]); // DA
        f.extend_from_slice(&[0x02, 0x11, 0x22, 0x33, 0x44, 0x55]); // SA
        f.extend_from_slice(&[0x02, 0x11, 0x22, 0x33, 0x44, 0x55]); // BSSID
        f.extend_from_slice(&[0x10, 0x00]); // seq ctl
        f
    }

    fn beacon(ies: &[&[u8]]) -> StdVec<u8> {
        let mut f = mgmt_header(8);
        f.extend_from_slice(&[0u8; 12]);
        for ie in ies {
            f.extend_from_slice(ie);
        }
        f
    }

    fn rid_ie(payload: &[u8]) -> StdVec<u8> {
        let mut ie = vec![IE_VENDOR, (4 + payload.len()) as u8];
        ie.extend_from_slice(&ASTM_OUI);
        ie.push(ASTM_OUI_TYPE_ODID);
        ie.extend_from_slice(payload);
        ie
    }

    #[test]
    fn nan_service_id_is_sha256_prefix() {
        let h = Sha256::digest(b"org.opendroneid.remoteid");
        assert_eq!(h[..6], NAN_RID_SERVICE_ID);
    }

    #[test]
    fn beacon_with_rid_ie_yields_only_ie_body() {
        let ssid: &[u8] = &[0, 4, b'h', b'o', b'm', b'e'];
        let other_vendor: &[u8] = &[221, 5, 0x00, 0x50, 0xF2, 0x02, 0x01];
        let rid = rid_ie(&[0x07, 0xF0, 0x19, 0x01, 0xAA]);
        let mut f = beacon(&[ssid, other_vendor, &rid]);
        f.extend_from_slice(&[0xDE, 0xAD, 0xBE, 0xEF]); // FCS
        match prefilter(&f, 6, -55) {
            FrameClass::Rid(c) => {
                assert_eq!(c.transport, RidTransport::WifiBeacon);
                assert_eq!(c.channel, 6);
                assert_eq!(c.rssi_dbm, -55);
                assert_eq!(&c.bytes[..], &rid[2..]);
            }
            other => panic!("expected Rid, got {other:?}"),
        }
    }

    #[test]
    fn beacon_without_rid_is_counted_only() {
        let f = beacon(&[
            &[0, 4, b'h', b'o', b'm', b'e'],
            &[221, 4, 0xFA, 0x0B, 0xBC, 0x0E],
        ]);
        assert_eq!(prefilter(&f, 1, -40), FrameClass::Mgmt);
    }

    #[test]
    fn data_and_control_frames_are_other() {
        // Data frame whose body contains a perfect-looking RID IE: must not be extracted.
        let mut f = beacon(&[&rid_ie(&[1, 2, 3])]);
        f[0] = 0x08; // type = data
        assert_eq!(prefilter(&f, 6, -40), FrameClass::Other);
        f[0] = 0xD4; // ACK (control)
        assert_eq!(prefilter(&f, 6, -40), FrameClass::Other);
        assert_eq!(prefilter(&[], 6, -40), FrameClass::Other);
        assert_eq!(prefilter(&[0x80], 6, -40), FrameClass::Other);
    }

    #[test]
    fn ht_control_offset_respected() {
        let rid = rid_ie(&[9, 9]);
        let mut f = mgmt_header(8);
        f[1] |= 0x80;
        f.extend_from_slice(&[0u8; 4]); // HT control
        f.extend_from_slice(&[0u8; 12]);
        f.extend_from_slice(&rid);
        assert!(matches!(prefilter(&f, 6, -40), FrameClass::Rid(_)));
    }

    #[test]
    fn nan_sdf_extracts_service_descriptor() {
        let mut sda = NAN_RID_SERVICE_ID.to_vec();
        sda.extend_from_slice(&[0x01, 0x00, 0x10, 0x05, 0x0D, 0x01, 0xF0, 0x02, 0x03]);
        let mut f = mgmt_header(13);
        f.extend_from_slice(&[ACTION_CAT_PUBLIC, ACTION_PUBLIC_VENDOR]);
        f.extend_from_slice(&WFA_OUI);
        f.push(WFA_OUI_TYPE_NAN);
        f.extend_from_slice(&[0x02, 0x01, 0x00, 0xAB]); // some other attribute
        f.push(NAN_ATTR_SDA);
        f.extend_from_slice(&(sda.len() as u16).to_le_bytes());
        f.extend_from_slice(&sda);
        match prefilter(&f, 6, -70) {
            FrameClass::Rid(c) => {
                assert_eq!(c.transport, RidTransport::WifiNan);
                assert_eq!(&c.bytes[..], &sda[..]);
            }
            other => panic!("expected Rid, got {other:?}"),
        }
        // Different service id: not RID.
        let n = f.len() - sda.len();
        f[n] ^= 0xFF;
        assert_eq!(prefilter(&f, 6, -70), FrameClass::Mgmt);
    }

    #[test]
    fn ble_service_data() {
        let adv = [
            0x02, 0x01, 0x06, // flags
            0x07, 0x16, 0xFA, 0xFF, 0x0D, 0x03, 0x02, 0x10, // RID service data
        ];
        let c = prefilter_ble_adv(&adv, RidTransport::BleLegacy, -80).unwrap();
        assert_eq!(&c.bytes[..], &[0x0D, 0x03, 0x02, 0x10]);
        // Other UUID: nothing.
        let adv2 = [0x05, 0x16, 0x0F, 0x18, 0x0D, 0x00];
        assert_eq!(prefilter_ble_adv(&adv2, RidTransport::BleLegacy, -80), None);
        // Truncated AD structure: nothing, no panic.
        assert_eq!(
            prefilter_ble_adv(&[0x09, 0x16, 0xFA], RidTransport::BleLegacy, -80),
            None
        );
    }

    fn is_subslice(hay: &[u8], needle: &[u8]) -> bool {
        needle.is_empty() || hay.windows(needle.len()).any(|w| w == needle)
    }

    fn arb_ie() -> impl Strategy<Value = StdVec<u8>> {
        prop_oneof![
            // Random IE (sometimes vendor-specific).
            (
                prop_oneof![Just(IE_VENDOR), any::<u8>()],
                proptest::collection::vec(any::<u8>(), 0..40)
            )
                .prop_map(|(id, body)| {
                    let mut ie = vec![id, body.len() as u8];
                    ie.extend(body);
                    ie
                }),
            proptest::collection::vec(any::<u8>(), 0..30).prop_map(|p| rid_ie(&p)),
        ]
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: 100_000, ..ProptestConfig::default() })]

        /// R1 property (plan section 2): random frames never panic, and whatever leaves the
        /// filter is either a class (counters only) or an exact Remote ID container copied
        /// from the frame: it starts with the ASTM OUI / NAN RID service id and is a
        /// contiguous sub-slice of the input that is shorter than the frame (so headers,
        /// addresses and other IEs never leave).
        #[test]
        fn r1_random_frames(frame in proptest::collection::vec(any::<u8>(), 0..400), ch in 1u8..=14, rssi in any::<i8>()) {
            check_r1(&frame, ch, rssi)?;
        }
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: 5_000, ..ProptestConfig::default() })]

        /// Structured beacons with random IE soup: a RID IE present => it is found; the
        /// output is the first well-formed RID IE body.
        #[test]
        fn r1_structured_beacons(ies in proptest::collection::vec(arb_ie(), 0..8), sub in prop_oneof![Just(5u8), Just(8u8), any::<u8>().prop_map(|s| s & 0x0F)]) {
            let refs: StdVec<&[u8]> = ies.iter().map(|v| v.as_slice()).collect();
            let mut f = beacon(&refs);
            f[0] = sub << 4;
            check_r1(&f, 6, -50)?;
            let expected = ies.iter().find(|ie| ie[0] == IE_VENDOR && ie.len() >= 6 && ie[2..5] == ASTM_OUI && ie[5] == ASTM_OUI_TYPE_ODID);
            match (prefilter(&f, 6, -50), sub) {
                (FrameClass::Rid(c), 5 | 8) => prop_assert_eq!(Some(&c.bytes[..]), expected.map(|ie| &ie[2..])),
                (FrameClass::Mgmt, 5 | 8) => prop_assert!(expected.is_none()),
                (FrameClass::Mgmt, _) => {}
                (other, _) => prop_assert!(false, "unexpected {:?}", other),
            }
        }
    }

    fn check_r1(frame: &[u8], ch: u8, rssi: i8) -> Result<(), TestCaseError> {
        match prefilter(frame, ch, rssi) {
            FrameClass::Other | FrameClass::Mgmt => {}
            FrameClass::Rid(c) => {
                prop_assert!(c.bytes.len() < frame.len());
                prop_assert!(is_subslice(&frame[24..], &c.bytes));
                match c.transport {
                    RidTransport::WifiBeacon => {
                        prop_assert_eq!(&c.bytes[..4], &[0xFA, 0x0B, 0xBC, 0x0D])
                    }
                    RidTransport::WifiNan => prop_assert_eq!(&c.bytes[..6], &NAN_RID_SERVICE_ID),
                    t => prop_assert!(false, "unexpected transport {:?}", t),
                }
            }
        }
        Ok(())
    }
}
