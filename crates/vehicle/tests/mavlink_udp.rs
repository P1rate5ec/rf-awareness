//! MAVLink backend test without any autopilot: a fake vehicle thread encodes real
//! MAVLink frames with the `mavlink` crate and sends them over localhost UDP; the
//! backend must decode them into the right `VehicleState`. Loopback only.
#![cfg(feature = "mavlink")]

use mavlink::dialects::development::{
    ATTITUDE_DATA, BATTERY_STATUS_DATA, GLOBAL_POSITION_INT_DATA, GNSS_INTEGRITY_DATA,
    GPS_RAW_INT_DATA, GpsFixType, GpsJammingState, GpsSpoofingState, HEARTBEAT_DATA, MavAutopilot,
    MavMessage, MavModeFlag, MavState, MavType, RADIO_STATUS_DATA, SYS_STATUS_DATA, VFR_HUD_DATA,
};
use mavlink::{MavHeader, MavlinkVersion};
use std::net::{SocketAddr, UdpSocket};
use std::time::{Duration, Instant};
use vehicle::{
    Fidelity, IntegrityState, MavlinkBackend, MavlinkListener, VehicleBackend, VehicleError,
};

fn frame(
    version: MavlinkVersion,
    system_id: u8,
    component_id: u8,
    seq: u8,
    msg: &MavMessage,
) -> Vec<u8> {
    let mut out = Vec::new();
    let header = MavHeader {
        system_id,
        component_id,
        sequence: seq,
    };
    mavlink::write_versioned_msg(&mut out, version, header, msg).unwrap();
    out
}

/// What a PX4 quadrotor in AUTO.MISSION would send, with known values.
fn px4_messages() -> Vec<MavMessage> {
    vec![
        MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            custom_mode: (4 << 16) | (4 << 24),
            mavtype: MavType::MAV_TYPE_QUADROTOR,
            autopilot: MavAutopilot::MAV_AUTOPILOT_PX4,
            base_mode: MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED
                | MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            system_status: MavState::MAV_STATE_ACTIVE,
            mavlink_version: 3,
        }),
        MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
            time_boot_ms: 123_456,
            lat: 438_510_000,
            lon: -790_310_000,
            alt: 210_500,
            relative_alt: 40_500,
            vx: 300,
            vy: -400,
            vz: -150,
            hdg: 30_687,
        }),
        MavMessage::ATTITUDE(ATTITUDE_DATA {
            time_boot_ms: 123_456,
            roll: 0.1,
            pitch: -0.2,
            yaw: -0.927_295_2,
            rollspeed: 0.0,
            pitchspeed: 0.0,
            yawspeed: 0.0,
        }),
        MavMessage::SYS_STATUS(SYS_STATUS_DATA {
            voltage_battery: 15_200,
            current_battery: 1_234,
            battery_remaining: 76,
            ..Default::default()
        }),
        MavMessage::BATTERY_STATUS(BATTERY_STATUS_DATA {
            id: 0,
            temperature: 2_550,
            voltages: [
                3_800,
                3_800,
                3_810,
                3_790,
                u16::MAX,
                u16::MAX,
                u16::MAX,
                u16::MAX,
                u16::MAX,
                u16::MAX,
            ],
            current_battery: 1_250,
            current_consumed: 900,
            energy_consumed: -1,
            battery_remaining: 75,
            ..Default::default()
        }),
        MavMessage::GPS_RAW_INT(GPS_RAW_INT_DATA {
            time_usec: 123_456_000,
            lat: 438_510_000,
            lon: -790_310_000,
            alt: 210_500,
            eph: 85,
            epv: 130,
            vel: 500,
            cog: 30_687,
            fix_type: GpsFixType::GPS_FIX_TYPE_3D_FIX,
            satellites_visible: 14,
        }),
        MavMessage::GNSS_INTEGRITY(GNSS_INTEGRITY_DATA {
            jamming_state: GpsJammingState::GPS_JAMMING_STATE_DETECTED,
            spoofing_state: GpsSpoofingState::GPS_SPOOFING_STATE_NOT_SPOOFED,
            gnss_signal_quality: 3,
            corrections_quality: u8::MAX,
            ..Default::default()
        }),
        MavMessage::RADIO_STATUS(RADIO_STATUS_DATA {
            rxerrors: 7,
            fixed: 2,
            rssi: 180,
            remrssi: 172,
            txbuf: 96,
            noise: 41,
            remnoise: u8::MAX,
        }),
        MavMessage::VFR_HUD(VFR_HUD_DATA {
            airspeed: 5.5,
            groundspeed: 5.0,
            alt: 210.5,
            climb: 1.5,
            heading: 307,
            throttle: 62,
        }),
    ]
}

fn poll_until(b: &mut MavlinkBackend, want_messages: u64) {
    let start = Instant::now();
    while b.listener().stats().messages < want_messages {
        assert!(
            start.elapsed() < Duration::from_secs(5),
            "timed out: {:?}",
            b.listener().stats()
        );
        let _ = b.advance(1.0);
        std::thread::sleep(Duration::from_millis(2));
    }
}

fn close(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

#[test]
fn decodes_a_fake_px4_vehicle_over_localhost_udp() {
    let listener = MavlinkListener::bind("127.0.0.1:0").unwrap();
    let addr: SocketAddr = listener.local_addr().unwrap();
    let mut px4 = listener.vehicle("drone-1", 1);
    let mut ardu = listener.vehicle("drone-2", 2);
    let mut nobody = listener.vehicle("ghost", 9).with_stale_after(0.05);
    assert_eq!(px4.id(), "drone-1");
    assert_eq!(px4.system_id(), 1);

    // Before anything arrives: no position, no error yet, and the call returns at once.
    let t0 = Instant::now();
    px4.advance(0.0).unwrap();
    assert!(t0.elapsed() < Duration::from_millis(200), "advance blocked");
    let s = px4.state();
    assert!(!s.position_valid && s.attitude.is_none() && s.battery.is_none() && s.gnss.is_none());

    // The fake vehicles.
    let sender = std::thread::spawn(move || {
        let sock = UdpSocket::bind("127.0.0.1:0").unwrap();
        let mut sent = 0u64;
        // System 1: PX4, one MAVLink 2 frame per datagram.
        for (i, m) in px4_messages().iter().enumerate() {
            sock.send_to(&frame(MavlinkVersion::V2, 1, 1, i as u8, m), addr)
                .unwrap();
            sent += 1;
        }
        // Noise that must be ignored: junk bytes, and a camera heartbeat on system 1
        // that must not overwrite the autopilot's armed flag and mode.
        sock.send_to(&[0xde, 0xad, 0xbe, 0xef, 0xfd, 0x01], addr)
            .unwrap();
        let camera = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            custom_mode: 0,
            mavtype: MavType::MAV_TYPE_CAMERA,
            autopilot: MavAutopilot::MAV_AUTOPILOT_INVALID,
            base_mode: MavModeFlag::empty(),
            system_status: MavState::MAV_STATE_ACTIVE,
            mavlink_version: 3,
        });
        sock.send_to(&frame(MavlinkVersion::V2, 1, 100, 0, &camera), addr)
            .unwrap();
        sent += 1;
        // System 2: ArduCopter, disarmed in LOITER, MAVLink 1, two frames in one datagram.
        let hb = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            custom_mode: 5,
            mavtype: MavType::MAV_TYPE_QUADROTOR,
            autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            base_mode: MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            system_status: MavState::MAV_STATE_STANDBY,
            mavlink_version: 3,
        });
        let pos = MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
            time_boot_ms: 1,
            lat: -353_632_610,
            lon: 1_491_652_300,
            alt: 584_000,
            relative_alt: 0,
            vx: 0,
            vy: 0,
            vz: 0,
            hdg: u16::MAX,
        });
        let mut both = frame(MavlinkVersion::V1, 2, 1, 0, &hb);
        both.extend(frame(MavlinkVersion::V1, 2, 1, 1, &pos));
        sock.send_to(&both, addr).unwrap();
        sent + 2
    });
    let sent = sender.join().unwrap();
    poll_until(&mut px4, sent);
    px4.advance(12.5).unwrap();
    ardu.advance(12.5).unwrap();

    assert_eq!(listener.systems_seen(), vec![1, 2]);
    assert_eq!(listener.stats().messages, sent);

    // --- system 1 ---
    let s = px4.state();
    assert_eq!(s.t_s, 12.5);
    assert!(s.position_valid && s.is_finite());
    assert!(s.age_s < 5.0);
    assert!(close(s.lat_deg, 43.851, 1e-9) && close(s.lon_deg, -79.031, 1e-9));
    assert!(close(s.alt_msl_m, 210.5, 1e-9) && close(s.height_above_home_m, 40.5, 1e-9));
    assert!(
        close(s.vel_ned_mps[0], 3.0, 1e-9)
            && close(s.vel_ned_mps[1], -4.0, 1e-9)
            && close(s.vel_ned_mps[2], -1.5, 1e-9)
    );
    assert!(close(s.ground_speed_mps(), 5.0, 1e-9) && close(s.climb_rate_mps(), 1.5, 1e-9));
    let a = s.attitude.unwrap();
    assert!(
        close(a.roll_deg, 0.1_f64.to_degrees(), 1e-4)
            && close(a.pitch_deg, -0.2_f64.to_degrees(), 1e-4)
    );
    assert!(
        close(a.yaw_deg, 306.87, 0.01),
        "yaw {} (-0.9273 rad wraps to 306.87 deg)",
        a.yaw_deg
    );
    assert_eq!(s.armed, Some(true));
    assert_eq!(s.flight_mode.as_deref(), Some("AUTO.MISSION"));
    let b = s.battery.unwrap();
    // BATTERY_STATUS wins where it has a value: 4 cells sum to 15.2 V, 12.50 A, 75 %, 25.5 C.
    assert!(close(b.voltage_v.unwrap(), 15.2, 1e-9) && close(b.current_a.unwrap(), 12.5, 1e-9));
    assert_eq!(b.remaining_pct, Some(75.0));
    assert!(close(b.temperature_c.unwrap(), 25.5, 1e-9));
    let r = s.radio.unwrap();
    assert_eq!(
        (r.rssi, r.remote_rssi, r.noise, r.remote_noise),
        (Some(180), Some(172), Some(41), None)
    );
    assert_eq!((r.tx_buffer_pct, r.rx_errors, r.fixed), (96, 7, 2));
    let g = s.gnss.unwrap();
    assert_eq!((g.fix_type, g.satellites), (3, Some(14)));
    assert!(close(g.hdop.unwrap(), 0.85, 1e-9) && close(g.vdop.unwrap(), 1.30, 1e-9));
    assert_eq!(g.jamming, Some(IntegrityState::Detected));
    assert_eq!(g.spoofing, Some(IntegrityState::Ok));
    assert_eq!(g.signal_quality, Some(3));
    assert!(close(s.airspeed_mps.unwrap(), 5.5, 1e-6));
    assert_eq!(s.throttle_pct, Some(62.0));

    // --- system 2 shares the port but not the data ---
    let s2 = ardu.state();
    assert!(s2.position_valid);
    assert!(close(s2.lat_deg, -35.363_261, 1e-9) && close(s2.lon_deg, 149.165_23, 1e-9));
    assert!(close(s2.alt_msl_m, 584.0, 1e-9));
    assert_eq!(s2.armed, Some(false));
    assert_eq!(s2.flight_mode.as_deref(), Some("LOITER"));
    assert!(s2.attitude.is_none(), "no ATTITUDE and heading unknown");
    assert!(s2.battery.is_none() && s2.radio.is_none() && s2.gnss.is_none());

    // --- capabilities and staleness ---
    let c = px4.capabilities();
    assert_eq!(c.fidelity, Fidelity::ExternalAutopilot);
    assert!(!c.deterministic && !c.commands_vehicle && c.gnss_status && c.radio_status);
    std::thread::sleep(Duration::from_millis(120));
    assert!(matches!(
        nobody.advance(13.0),
        Err(VehicleError::Stale { .. })
    ));
    assert!(!nobody.state().position_valid);
    let mut px4 = px4.with_stale_after(0.05);
    match px4.advance(13.0) {
        Err(VehicleError::Stale { age_s, limit_s }) => assert!(age_s > 0.05 && limit_s == 0.05),
        other => panic!("expected Stale, got {other:?}"),
    }
    // The last known values stay available, marked old.
    let old = px4.state();
    assert!(old.position_valid && old.age_s > 0.05 && close(old.alt_msl_m, 210.5, 1e-9));
}

#[test]
fn single_vehicle_bind_and_port_in_use() {
    let b = MavlinkBackend::bind("solo", "127.0.0.1:0", 1).unwrap();
    let addr = b.listener().local_addr().unwrap();
    assert!(
        MavlinkBackend::bind("clash", addr, 1).is_err(),
        "second bind on the same port must fail"
    );
}
