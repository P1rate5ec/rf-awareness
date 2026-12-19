//! Property tests: encode -> parse round trips, transports, robustness, and the R1 filter.

use proptest::prelude::*;
use rfn_types::{PersonalInfo, RidTransport};
use rid_codec::transport::{self, ASTM_OUI, NAN_SERVICE_ID};
use rid_codec::*;

fn nib() -> impl Strategy<Value = u8> {
    0u8..=15
}

fn basic_id() -> impl Strategy<Value = BasicId> {
    (nib(), nib(), any::<[u8; 20]>()).prop_map(|(t, u, id)| BasicId {
        id_type: IdType::from_nibble(t),
        ua_type: UaType::from_nibble(u),
        uas_id: id,
    })
}

fn location() -> impl Strategy<Value = Location> {
    (
        (
            nib(),
            any::<bool>(),
            any::<u8>(),
            any::<bool>(),
            any::<u8>(),
            any::<bool>(),
            any::<i8>(),
        ),
        (
            any::<i32>(),
            any::<i32>(),
            any::<u16>(),
            any::<u16>(),
            any::<u16>(),
        ),
        (nib(), nib(), nib(), nib(), any::<u16>(), nib()),
    )
        .prop_map(
            |((st, hr, dr, dw, sr, sm, vs), (lat, lon, ab, ag, h), (ha, va, ba, sa, ts, ta))| {
                Location {
                    status: Status::from_nibble(st),
                    height_ref: if hr {
                        HeightRef::OverGround
                    } else {
                        HeightRef::OverTakeoff
                    },
                    direction_raw: dr,
                    direction_west: dw,
                    speed_raw: sr,
                    speed_mult: sm,
                    vspeed_raw: vs,
                    lat_e7: lat,
                    lon_e7: lon,
                    alt_baro: Altitude(ab),
                    alt_geo: Altitude(ag),
                    height: Altitude(h),
                    horiz_accuracy: ha,
                    vert_accuracy: va,
                    baro_accuracy: ba,
                    speed_accuracy: sa,
                    timestamp_ds: ts,
                    timestamp_accuracy: ta,
                }
            },
        )
}

fn auth() -> impl Strategy<Value = AuthHeader> {
    (nib(), nib(), any::<u8>(), any::<u8>(), any::<u32>()).prop_map(|(t, p, l, n, ts)| AuthHeader {
        auth_type: t,
        page: p,
        page0: (p == 0).then_some(AuthPage0 {
            last_page_index: l,
            length: n,
            timestamp: ts,
        }),
    })
}

fn self_id() -> impl Strategy<Value = SelfId> {
    (any::<u8>(), any::<[u8; 23]>()).prop_map(|(desc_type, desc)| SelfId { desc_type, desc })
}

fn system() -> impl Strategy<Value = System> {
    (
        (0u8..=3, 0u8..=7, any::<i32>(), any::<i32>(), any::<u16>()),
        (
            any::<u16>(),
            any::<u8>(),
            any::<u16>(),
            any::<u16>(),
            nib(),
            nib(),
            any::<u32>(),
        ),
    )
        .prop_map(
            |((olt, ct, lat, lon, oalt), (ac, ar, ceil, floor, cat, cls, ts))| System {
                operator_location_type: olt,
                classification_type: ct,
                operator: PersonalInfo::new(OperatorLocation {
                    lat_e7: lat,
                    lon_e7: lon,
                    alt_geo: Altitude(oalt),
                }),
                area_count: ac,
                area_radius_raw: ar,
                area_ceiling: Altitude(ceil),
                area_floor: Altitude(floor),
                category_eu: cat,
                class_eu: cls,
                timestamp: ts,
            },
        )
}

fn operator_id() -> impl Strategy<Value = OperatorId> {
    (any::<u8>(), any::<[u8; 20]>()).prop_map(|(t, id)| OperatorId {
        id_type: t,
        id: PersonalInfo::new(id),
    })
}

fn message() -> impl Strategy<Value = Message> {
    prop_oneof![
        basic_id().prop_map(Message::BasicId),
        location().prop_map(Message::Location),
        auth().prop_map(Message::Auth),
        self_id().prop_map(Message::SelfId),
        system().prop_map(Message::System),
        operator_id().prop_map(Message::OperatorId),
    ]
}

fn pack_of(msgs: &[Message]) -> Vec<u8> {
    let mut buf = [0u8; MAX_PACK_SIZE];
    let n = encode_pack(msgs, &mut buf).unwrap();
    buf[..n].to_vec()
}

proptest! {
    #[test]
    fn message_roundtrip(m in message()) {
        let bytes = m.encode().unwrap();
        prop_assert_eq!(bytes[0] & 0x0F, PROTOCOL_VERSION);
        prop_assert_eq!(Message::parse(&bytes).unwrap(), m);
    }

    #[test]
    fn pack_roundtrip(msgs in prop::collection::vec(message(), 1..=9)) {
        let bytes = pack_of(&msgs);
        prop_assert_eq!(bytes.len(), 3 + 25 * msgs.len());
        let got = decode_payload(&bytes).unwrap();
        prop_assert_eq!(got.as_slice(), msgs.as_slice());
    }

    /// Any 25 bytes that parse re-encode to bytes that parse to the same message
    /// (canonical form: reserved bits cleared, version set).
    #[test]
    fn parse_encode_parse_is_stable(bytes in any::<[u8; 25]>()) {
        if let Ok(m) = Message::parse(&bytes) {
            let again = Message::parse(&m.encode().unwrap()).unwrap();
            prop_assert_eq!(again, m);
        }
    }

    #[test]
    fn physical_unit_setters_roundtrip(
        dir in 0u16..360, cms in 0u32..=6375, vs in -124i32..=124, dm in -9_995i32..=300_000,
    ) {
        let mut l = Location::unknown();
        l.set_direction_deg(Some(dir));
        prop_assert_eq!(l.direction_deg(), Some(dir));
        let q = cms / 25 * 25;
        l.set_speed_cms(Some(q));
        prop_assert_eq!(l.speed_cms(), Some(q as u16));
        l.set_vspeed_cms(Some(vs * 50));
        prop_assert_eq!(l.vspeed_cms(), Some((vs * 50) as i16));
        let qdm = dm.div_euclid(5) * 5;
        prop_assert_eq!(Altitude::from_dm(qdm).decimetres(), Some(qdm));
    }

    #[test]
    fn transports_roundtrip(msgs in prop::collection::vec(message(), 1..=9), counter in any::<u8>(), mac in any::<[u8; 6]>()) {
        let pack = pack_of(&msgs);
        let mut buf = [0u8; 400];

        let n = transport::write_ble_service_data(&mut buf, counter, &pack).unwrap();
        let p = transport::unwrap_ble_long_range(&buf[..n]).unwrap();
        prop_assert_eq!((p.transport, p.counter), (RidTransport::BleLongRange, counter));
        let got = p.decode().unwrap();
        prop_assert_eq!(got.as_slice(), msgs.as_slice());

        let single = msgs[0].encode().unwrap();
        let n = transport::write_ble_service_data(&mut buf, counter, &single).unwrap();
        prop_assert_eq!(n, 31);
        let p = transport::unwrap_ble_legacy(&buf[..n]).unwrap();
        prop_assert_eq!(p.decode().unwrap()[0], msgs[0]);

        let n = transport::write_wifi_beacon(&mut buf, &mac, counter, &pack).unwrap();
        match filter_wifi_mgmt(&buf[..n]) {
            FilterResult::RemoteId(rf) => {
                prop_assert_eq!((rf.transport, rf.counter), (RidTransport::WifiBeacon, counter));
                prop_assert_eq!(rf.messages.as_slice(), msgs.as_slice());
            }
            other => prop_assert!(false, "beacon not recognised: {:?}", other),
        }

        let n = transport::write_wifi_nan_sdf(&mut buf, &mac, counter, &pack).unwrap();
        match filter_wifi_mgmt(&buf[..n]) {
            FilterResult::RemoteId(rf) => {
                prop_assert_eq!((rf.transport, rf.counter), (RidTransport::WifiNan, counter));
                prop_assert_eq!(rf.messages.as_slice(), msgs.as_slice());
            }
            other => prop_assert!(false, "NAN not recognised: {:?}", other),
        }
    }

    /// Malformed input never panics anywhere.
    #[test]
    fn arbitrary_bytes_never_panic(bytes in prop::collection::vec(any::<u8>(), 0..400)) {
        let _ = Message::parse(&bytes);
        let _ = decode_payload(&bytes);
        let _ = MessagePack::parse(&bytes).map(|p| p.iter().count());
        let _ = transport::unwrap_ble_legacy(&bytes);
        let _ = transport::unwrap_ble_long_range(&bytes).map(|p| p.decode());
        let _ = transport::unwrap_wifi_beacon(&bytes).map(|p| p.decode());
        let _ = transport::unwrap_wifi_nan(&bytes).map(|p| p.decode());
        let _ = filter_wifi_mgmt(&bytes);
    }
}

fn contains(hay: &[u8], needle: &[u8]) -> bool {
    hay.windows(needle.len()).any(|w| w == needle)
}

/// A frame may only produce Remote ID output if it carries the ASTM vendor IE
/// (OUI FA:0B:BC, type 0x0D) or the NAN ODID service ID.
fn carries_rid_marker(frame: &[u8]) -> bool {
    contains(frame, &[ASTM_OUI[0], ASTM_OUI[1], ASTM_OUI[2], 0x0D])
        || contains(frame, &NAN_SERVICE_ID)
}

fn assert_r1(frame: &[u8]) -> Result<(), TestCaseError> {
    match filter_wifi_mgmt(frame) {
        FilterResult::Counters {
            frame_type,
            subtype,
        } => match frame.first() {
            None => prop_assert_eq!(
                (frame_type, subtype),
                (filter::MALFORMED, filter::MALFORMED)
            ),
            Some(&b0) => prop_assert_eq!((frame_type, subtype), ((b0 >> 2) & 3, b0 >> 4)),
        },
        FilterResult::RemoteId(_) => {
            prop_assert!(carries_rid_marker(frame), "RID output from unmarked frame")
        }
    }
    Ok(())
}

/// Random management frame with random IEs (beacon / probe response / action / other).
fn random_mgmt_frame() -> impl Strategy<Value = Vec<u8>> {
    (
        0u8..16,
        any::<[u8; 23]>(),
        any::<[u8; 12]>(),
        prop::collection::vec(
            (any::<u8>(), prop::collection::vec(any::<u8>(), 0..40)),
            0..8,
        ),
        prop::collection::vec(any::<u8>(), 0..8),
    )
        .prop_map(|(st, hdr, fixed, ies, tail)| {
            let mut f = vec![st << 4];
            f.extend_from_slice(&hdr);
            f[1] &= 0x7F;
            f.extend_from_slice(&fixed);
            for (id, d) in ies {
                f.push(id);
                f.push(d.len() as u8);
                f.extend_from_slice(&d);
            }
            f.extend_from_slice(&tail);
            f
        })
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 100_000, failure_persistence: None, ..ProptestConfig::default() })]

    /// R1: random 802.11 frames yield only counters unless they carry the RID marker.
    #[test]
    fn r1_random_frames_only_counters(frame in prop::collection::vec(any::<u8>(), 0..512)) {
        assert_r1(&frame)?;
    }
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 20_000, failure_persistence: None, ..ProptestConfig::default() })]

    /// R1 with structurally valid management frames (much more likely to reach the IE walk).
    #[test]
    fn r1_random_mgmt_frames_only_counters(frame in random_mgmt_frame()) {
        assert_r1(&frame)?;
    }

    /// Valid RID beacons with extra random IEs are still recognised; corrupting the OUI
    /// turns them into counters.
    #[test]
    fn r1_rid_beacon_detected_and_oui_required(msgs in prop::collection::vec(message(), 1..=9), mac in any::<[u8; 6]>()) {
        let pack = pack_of(&msgs);
        let mut buf = [0u8; 400];
        let n = transport::write_wifi_beacon(&mut buf, &mac, 1, &pack).unwrap();
        let mut f = buf[..n].to_vec();
        prop_assert!(matches!(filter_wifi_mgmt(&f), FilterResult::RemoteId(_)));
        let pos = f.windows(4).position(|w| w == [0xFA, 0x0B, 0xBC, 0x0D]).unwrap();
        f[pos + 1] ^= 0x01;
        if !carries_rid_marker(&f) {
            prop_assert_eq!(filter_wifi_mgmt(&f), FilterResult::Counters { frame_type: 0, subtype: 8 });
        }
    }
}
