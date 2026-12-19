//! Transport unwrappers (receive side) and builders (for the simulator and tests).
//!
//! Builders only write bytes into caller buffers; this crate has no radio access (R4).
//!
//! | Transport            | Container                                                       |
//! |----------------------|-----------------------------------------------------------------|
//! | BLE 4 legacy adv     | AD `[len][0x16][0xFA 0xFF][0x0D][counter][1 x 25-byte message]` |
//! | BLE 5 long range/ext | same Service Data AD, payload usually a Message Pack            |
//! | Wi-Fi beacon         | IE `[0xDD][len][FA 0B BC][0x0D][counter][Message Pack]`         |
//! | Wi-Fi NAN SDF        | Public Action, WFA OUI type 0x13, SDA with ODID service ID,     |
//! |                      | service info = `[counter][Message Pack]`                        |

use crate::pack::{Messages, decode_payload};
use crate::{Error, MESSAGE_SIZE};
use rfn_types::RidTransport;

/// ASTM International OUI used in the Wi-Fi beacon vendor-specific IE.
pub const ASTM_OUI: [u8; 3] = [0xFA, 0x0B, 0xBC];
/// Vendor-specific OUI type for Open Drone ID.
pub const ASTM_OUI_TYPE: u8 = 0x0D;
/// BLE 16-bit service UUID assigned to ASTM Remote ID.
pub const BLE_SERVICE_UUID: u16 = 0xFFFA;
/// Application code following the UUID in the BLE Service Data.
pub const BLE_APP_CODE: u8 = 0x0D;
/// BLE AD type "Service Data - 16-bit UUID".
pub const AD_TYPE_SERVICE_DATA_16: u8 = 0x16;
/// 802.11 vendor-specific element ID.
pub const IE_VENDOR_SPECIFIC: u8 = 0xDD;
/// Wi-Fi Alliance OUI (NAN).
pub const WFA_OUI: [u8; 3] = [0x50, 0x6F, 0x9A];
/// WFA OUI type for NAN.
pub const NAN_OUI_TYPE: u8 = 0x13;
/// NAN service ID: first 6 bytes of SHA-256("org.opendroneid.remoteid").
/// Verified by computing the hash (see `tests/vectors.rs`) and against opendroneid-core-c.
pub const NAN_SERVICE_ID: [u8; 6] = [0x88, 0x69, 0x19, 0x9D, 0x92, 0x09];
/// NAN network ID used as destination address for NAN SDFs (opendroneid-core-c).
pub const NAN_NETWORK_ID: [u8; 6] = [0x51, 0x6F, 0x9A, 0x01, 0x00, 0x00];
/// Fixed NAN cluster ID specified for Remote ID (opendroneid-core-c comment, ASTM v1.1).
pub const NAN_CLUSTER_ID: [u8; 6] = [0x50, 0x6F, 0x9A, 0x01, 0x00, 0xFF];

/// 802.11 management subtypes used here.
pub mod subtype {
    /// Probe response.
    pub const PROBE_RESP: u8 = 5;
    /// Beacon.
    pub const BEACON: u8 = 8;
    /// Action.
    pub const ACTION: u8 = 13;
}

/// A Remote ID payload located inside a transport frame (borrowed).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RidPayload<'a> {
    /// Transport it came from.
    pub transport: RidTransport,
    /// Transport-level message counter.
    pub counter: u8,
    /// A single 25-byte message or a Message Pack.
    pub data: &'a [u8],
}

impl RidPayload<'_> {
    /// Decode the payload into messages.
    pub fn decode(&self) -> Result<Messages, Error> {
        decode_payload(self.data)
    }
}

// ---------------------------------------------------------------------------------------
// BLE
// ---------------------------------------------------------------------------------------

/// Walk BLE AD structures and return `(counter, payload)` of the Remote ID Service Data.
fn find_ble_service_data(adv: &[u8]) -> Result<(u8, &[u8]), Error> {
    let mut rest = adv;
    while let Some((&len, tail)) = rest.split_first() {
        if len == 0 {
            break; // zero-length AD terminates significant part
        }
        let Some(ad) = tail.get(..usize::from(len)) else {
            break;
        };
        rest = &tail[usize::from(len)..];
        // ad = [type][data...]
        if let [
            AD_TYPE_SERVICE_DATA_16,
            0xFA,
            0xFF,
            BLE_APP_CODE,
            counter,
            payload @ ..,
        ] = ad
        {
            return Ok((*counter, payload));
        }
    }
    Err(Error::NotRemoteId)
}

/// Unwrap BLE 4 legacy advertising data (the AD payload, up to 31 bytes). The payload is
/// exactly one 25-byte message.
pub fn unwrap_ble_legacy(adv: &[u8]) -> Result<RidPayload<'_>, Error> {
    let (counter, payload) = find_ble_service_data(adv)?;
    let data = payload.get(..MESSAGE_SIZE).ok_or(Error::Truncated)?;
    Ok(RidPayload {
        transport: RidTransport::BleLegacy,
        counter,
        data,
    })
}

/// Unwrap BLE 5 extended / long-range (coded PHY) advertising data. The payload is a
/// Message Pack (or, tolerated, a single message).
pub fn unwrap_ble_long_range(adv: &[u8]) -> Result<RidPayload<'_>, Error> {
    let (counter, data) = find_ble_service_data(adv)?;
    if data.is_empty() {
        return Err(Error::Truncated);
    }
    Ok(RidPayload {
        transport: RidTransport::BleLongRange,
        counter,
        data,
    })
}

/// Write the Remote ID Service Data AD structure; returns bytes written.
/// For BLE legacy, `payload` must be one 25-byte message (31 bytes total).
pub fn write_ble_service_data(out: &mut [u8], counter: u8, payload: &[u8]) -> Result<usize, Error> {
    let ad_len = 5 + payload.len(); // type + uuid(2) + app code + counter + payload
    if ad_len > 255 {
        return Err(Error::FieldOutOfRange);
    }
    let out = out.get_mut(..1 + ad_len).ok_or(Error::BufferTooSmall)?;
    out[0] = ad_len as u8;
    out[1] = AD_TYPE_SERVICE_DATA_16;
    out[2..4].copy_from_slice(&BLE_SERVICE_UUID.to_le_bytes());
    out[4] = BLE_APP_CODE;
    out[5] = counter;
    out[6..].copy_from_slice(payload);
    Ok(1 + ad_len)
}

// ---------------------------------------------------------------------------------------
// 802.11 helpers
// ---------------------------------------------------------------------------------------

/// Parsed 802.11 frame-control essentials.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FrameControl {
    /// Protocol version (2 bits).
    pub version: u8,
    /// Frame type (0 mgmt, 1 control, 2 data, 3 extension).
    pub frame_type: u8,
    /// Subtype (4 bits).
    pub subtype: u8,
    /// Order / +HTC bit.
    pub order: bool,
}

impl FrameControl {
    /// Decode from the first two frame bytes.
    pub fn parse(b0: u8, b1: u8) -> Self {
        Self {
            version: b0 & 0x03,
            frame_type: (b0 >> 2) & 0x03,
            subtype: b0 >> 4,
            order: b1 & 0x80 != 0,
        }
    }
}

/// Length of the management MAC header (without +HTC).
pub const MGMT_HEADER_LEN: usize = 24;

/// Split a management frame into (frame control, transmitter address, body).
/// The body may include a trailing FCS if the capture kept it; IE walking tolerates that.
pub fn mgmt_body(frame: &[u8]) -> Option<(FrameControl, [u8; 6], &[u8])> {
    let fc = FrameControl::parse(*frame.first()?, *frame.get(1)?);
    if fc.version != 0 || fc.frame_type != 0 {
        return None;
    }
    let hdr = if fc.order {
        MGMT_HEADER_LEN + 4
    } else {
        MGMT_HEADER_LEN
    };
    let body = frame.get(hdr..)?;
    let mut sa = [0u8; 6];
    sa.copy_from_slice(&frame[10..16]);
    Some((fc, sa, body))
}

/// Iterate information elements `(id, data)`; stops at the first malformed element.
pub fn ies(mut b: &[u8]) -> impl Iterator<Item = (u8, &[u8])> {
    core::iter::from_fn(move || {
        let (&id, rest) = b.split_first()?;
        let (&len, rest) = rest.split_first()?;
        let data = rest.get(..usize::from(len))?;
        b = &rest[usize::from(len)..];
        Some((id, data))
    })
}

/// True if an IE list contains the ASTM Remote ID vendor IE.
pub fn has_astm_ie(ie_bytes: &[u8]) -> bool {
    find_astm_ie(ie_bytes).is_some()
}

fn find_astm_ie(ie_bytes: &[u8]) -> Option<&[u8]> {
    ies(ie_bytes).find_map(|(id, d)| match d {
        [a, b, c, t, rest @ ..]
            if id == IE_VENDOR_SPECIFIC && [*a, *b, *c] == ASTM_OUI && *t == ASTM_OUI_TYPE =>
        {
            Some(rest)
        }
        _ => None,
    })
}

// ---------------------------------------------------------------------------------------
// Wi-Fi beacon
// ---------------------------------------------------------------------------------------

/// Unwrap a Remote ID Wi-Fi beacon (or probe response) frame, starting at the 802.11
/// frame control field (no radiotap header).
pub fn unwrap_wifi_beacon(frame: &[u8]) -> Result<RidPayload<'_>, Error> {
    let (fc, _sa, body) = mgmt_body(frame).ok_or(Error::NotRemoteId)?;
    if fc.subtype != subtype::BEACON && fc.subtype != subtype::PROBE_RESP {
        return Err(Error::NotRemoteId);
    }
    // Fixed fields: timestamp(8) + beacon interval(2) + capability(2).
    let ie_bytes = body.get(12..).ok_or(Error::NotRemoteId)?;
    let vs = find_astm_ie(ie_bytes).ok_or(Error::NotRemoteId)?;
    let (&counter, data) = vs.split_first().ok_or(Error::Truncated)?;
    if data.is_empty() {
        return Err(Error::Truncated);
    }
    Ok(RidPayload {
        transport: RidTransport::WifiBeacon,
        counter,
        data,
    })
}

/// Write the ASTM vendor-specific IE carrying `[counter][pack]`; returns bytes written.
pub fn write_wifi_vendor_ie(out: &mut [u8], counter: u8, pack: &[u8]) -> Result<usize, Error> {
    let len = 5 + pack.len();
    if len > 255 {
        return Err(Error::FieldOutOfRange);
    }
    let out = out.get_mut(..2 + len).ok_or(Error::BufferTooSmall)?;
    out[0] = IE_VENDOR_SPECIFIC;
    out[1] = len as u8;
    out[2..5].copy_from_slice(&ASTM_OUI);
    out[5] = ASTM_OUI_TYPE;
    out[6] = counter;
    out[7..].copy_from_slice(pack);
    Ok(2 + len)
}

fn write_mgmt_header(out: &mut [u8], subtype: u8, da: &[u8; 6], sa: &[u8; 6], bssid: &[u8; 6]) {
    out[0] = subtype << 4; // version 0, type 0 (mgmt)
    out[1] = 0;
    out[2..4].fill(0); // duration
    out[4..10].copy_from_slice(da);
    out[10..16].copy_from_slice(sa);
    out[16..22].copy_from_slice(bssid);
    out[22..24].fill(0); // sequence control
}

/// Build a complete Remote ID beacon frame (no FCS) for simulation: header, fixed fields,
/// an empty SSID IE, a supported-rates IE (6 Mbps) and the ASTM vendor IE.
pub fn write_wifi_beacon(
    out: &mut [u8],
    src: &[u8; 6],
    counter: u8,
    pack: &[u8],
) -> Result<usize, Error> {
    const FIXED: usize = MGMT_HEADER_LEN + 12 + 2 + 3;
    if out.len() < FIXED {
        return Err(Error::BufferTooSmall);
    }
    write_mgmt_header(out, subtype::BEACON, &[0xFF; 6], src, src);
    let f = &mut out[MGMT_HEADER_LEN..FIXED];
    f[..8].fill(0); // TSF timestamp
    f[8..10].copy_from_slice(&100u16.to_le_bytes()); // beacon interval, TU
    f[10..12].copy_from_slice(&0x0001u16.to_le_bytes()); // capability: ESS
    f[12..14].copy_from_slice(&[0x00, 0x00]); // SSID, empty
    f[14..17].copy_from_slice(&[0x01, 0x01, 0x8C]); // supported rates: 6 Mbps
    let n = write_wifi_vendor_ie(&mut out[FIXED..], counter, pack)?;
    Ok(FIXED + n)
}

// ---------------------------------------------------------------------------------------
// Wi-Fi NAN service discovery frame
// ---------------------------------------------------------------------------------------

/// NAN attribute IDs.
const NAN_ATTR_SDA: u8 = 0x03;
const NAN_ATTR_SDEA: u8 = 0x0E;

/// Iterate NAN attributes `(id, body)` (`[id][len: u16 LE][body]`).
fn nan_attrs(mut b: &[u8]) -> impl Iterator<Item = (u8, &[u8])> {
    core::iter::from_fn(move || {
        let id = *b.first()?;
        let len = usize::from(u16::from_le_bytes([*b.get(1)?, *b.get(2)?]));
        let body = b.get(3..3 + len)?;
        b = &b[3 + len..];
        Some((id, body))
    })
}

/// Extract the service info of a Service Descriptor Attribute body if it is the ODID
/// service. Optional-field order after Service Control (binding bitmap, matching filter,
/// service response filter, service info) follows the Wi-Fi Aware spec as recalled;
/// **unverified** against the WFA document. Frames built like opendroneid-core-c
/// (service control 0x10: publish + service info present) are verified to parse.
fn sda_service_info(sda: &[u8]) -> Option<&[u8]> {
    if sda.get(..6)? != NAN_SERVICE_ID {
        return None;
    }
    let control = *sda.get(8)?;
    let mut rest = sda.get(9..)?;
    if control & 0x40 != 0 {
        rest = rest.get(2..)?; // binding bitmap
    }
    for bit in [0x04u8, 0x08] {
        // matching filter, service response filter
        if control & bit != 0 {
            let l = usize::from(*rest.first()?);
            rest = rest.get(1 + l..)?;
        }
    }
    if control & 0x10 == 0 {
        return None; // no service info
    }
    let l = usize::from(*rest.first()?);
    rest.get(1..1 + l)
}

/// True if the action frame body is a NAN SDF carrying the ODID service ID.
pub(crate) fn nan_service_info(body: &[u8]) -> Option<&[u8]> {
    let [0x04, 0x09, o1, o2, o3, NAN_OUI_TYPE, attrs @ ..] = body else {
        return None;
    };
    if [*o1, *o2, *o3] != WFA_OUI {
        return None;
    }
    nan_attrs(attrs)
        .filter(|(id, _)| *id == NAN_ATTR_SDA)
        .find_map(|(_, b)| sda_service_info(b))
}

/// Unwrap a Wi-Fi NAN Service Discovery Frame (802.11 Public Action, vendor specific,
/// WFA OUI type 0x13) carrying the ODID service. The destination address is not checked.
pub fn unwrap_wifi_nan(frame: &[u8]) -> Result<RidPayload<'_>, Error> {
    let (fc, _sa, body) = mgmt_body(frame).ok_or(Error::NotRemoteId)?;
    if fc.subtype != subtype::ACTION {
        return Err(Error::NotRemoteId);
    }
    let info = nan_service_info(body).ok_or(Error::NotRemoteId)?;
    let (&counter, data) = info.split_first().ok_or(Error::Truncated)?;
    if data.is_empty() {
        return Err(Error::Truncated);
    }
    Ok(RidPayload {
        transport: RidTransport::WifiNan,
        counter,
        data,
    })
}

/// Build a NAN SDF (publish, service info present) carrying `[counter][pack]`, laid out
/// like opendroneid-core-c's sender: SDA followed by an SDEA. For simulation and tests.
pub fn write_wifi_nan_sdf(
    out: &mut [u8],
    src: &[u8; 6],
    counter: u8,
    pack: &[u8],
) -> Result<usize, Error> {
    let info_len = 1 + pack.len();
    if info_len > 255 {
        return Err(Error::FieldOutOfRange);
    }
    let sda_body = 6 + 1 + 1 + 1 + 1 + info_len;
    let total = MGMT_HEADER_LEN + 6 + 3 + sda_body + 3 + 4;
    let out = out.get_mut(..total).ok_or(Error::BufferTooSmall)?;
    write_mgmt_header(out, subtype::ACTION, &NAN_NETWORK_ID, src, &NAN_CLUSTER_ID);
    let mut i = MGMT_HEADER_LEN;
    let mut put = |bytes: &[u8]| {
        out[i..i + bytes.len()].copy_from_slice(bytes);
        i += bytes.len();
    };
    put(&[0x04, 0x09]); // Public Action, vendor specific
    put(&WFA_OUI);
    put(&[NAN_OUI_TYPE]);
    put(&[NAN_ATTR_SDA]);
    put(&(sda_body as u16).to_le_bytes());
    put(&NAN_SERVICE_ID);
    put(&[0x01, 0x00, 0x10, info_len as u8]); // instance, requestor, control, info len
    put(&[counter]);
    put(pack);
    put(&[NAN_ATTR_SDEA, 0x04, 0x00, 0x01]); // SDEA, len 4, instance 1
    put(&0x0200u16.to_le_bytes()); // control
    put(&[counter]); // service update indicator
    Ok(total)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ble_walks_past_other_ads() {
        // flags AD, then the service data AD.
        let mut adv = [0u8; 40];
        adv[..3].copy_from_slice(&[0x02, 0x01, 0x06]);
        let n = write_ble_service_data(&mut adv[3..], 7, &[0x52; 25]).unwrap();
        let p = unwrap_ble_legacy(&adv[..3 + n]).unwrap();
        assert_eq!((p.counter, p.data.len()), (7, 25));
        assert_eq!(
            unwrap_ble_legacy(&adv[..3 + n - 1]),
            Err(Error::NotRemoteId)
        );
    }

    #[test]
    fn ies_stop_on_malformed() {
        let v: heapless::Vec<(u8, usize), 4> = ies(&[0, 1, b'a', 0xDD, 9, 1])
            .map(|(i, d)| (i, d.len()))
            .collect();
        assert_eq!(v.as_slice(), &[(0, 1)]);
    }
}
