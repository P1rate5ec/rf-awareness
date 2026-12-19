//! Synthetic log writers built from the format specifications, plus a small PRNG.
#![allow(dead_code)]

use std::collections::HashMap;

/// Deterministic xorshift64* generator.
pub struct Rng(pub u64);
impl Rng {
    pub fn next(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    pub fn below(&mut self, n: usize) -> usize {
        (self.next() % n.max(1) as u64) as usize
    }
    pub fn bytes(&mut self, n: usize) -> Vec<u8> {
        (0..n).map(|_| self.next() as u8).collect()
    }
}

// ---------------------------------------------------------------- ULog

/// A field value for [`ulog_encode`].
#[derive(Clone, Debug)]
pub enum V {
    N(f64),
    Arr(Vec<f64>),
}

/// ULog writer following the "ULog File Format" spec.
pub struct ULogW {
    pub b: Vec<u8>,
    formats: HashMap<String, String>,
}

pub const ULOG_MAGIC: [u8; 7] = [0x55, 0x4c, 0x6f, 0x67, 0x01, 0x12, 0x35];
pub const ULOG_SYNC: [u8; 8] = [0x2F, 0x73, 0x13, 0x20, 0x25, 0x0C, 0xBB, 0x12];

impl ULogW {
    pub fn new(start_us: u64) -> Self {
        let mut b = ULOG_MAGIC.to_vec();
        b.push(1);
        b.extend_from_slice(&start_us.to_le_bytes());
        let mut w = Self {
            b,
            formats: HashMap::new(),
        };
        // Flag bits: compat[8], incompat[8], appended_offsets[3] u64.
        w.msg(b'B', &[0u8; 40]);
        w
    }
    pub fn msg(&mut self, ty: u8, payload: &[u8]) {
        self.b
            .extend_from_slice(&(payload.len() as u16).to_le_bytes());
        self.b.push(ty);
        self.b.extend_from_slice(payload);
    }
    pub fn format(&mut self, text: &str) {
        let (name, _) = text.split_once(':').unwrap();
        self.formats.insert(name.to_string(), text.to_string());
        self.msg(b'F', text.as_bytes());
    }
    pub fn info(&mut self, key: &str, value: &[u8]) {
        let mut p = vec![key.len() as u8];
        p.extend_from_slice(key.as_bytes());
        p.extend_from_slice(value);
        self.msg(b'I', &p);
    }
    pub fn add(&mut self, multi_id: u8, msg_id: u16, name: &str) {
        let mut p = vec![multi_id];
        p.extend_from_slice(&msg_id.to_le_bytes());
        p.extend_from_slice(name.as_bytes());
        self.msg(b'A', &p);
    }
    pub fn data(&mut self, msg_id: u16, topic: &str, vals: &[(&str, V)]) {
        let body = ulog_encode(self.formats.get(topic).unwrap(), vals);
        let mut p = msg_id.to_le_bytes().to_vec();
        p.extend_from_slice(&body);
        self.msg(b'D', &p);
    }
    pub fn sync(&mut self) {
        self.msg(b'S', &ULOG_SYNC);
    }
    pub fn logged_string(&mut self, t: u64, s: &str) {
        let mut p = vec![b'6'];
        p.extend_from_slice(&t.to_le_bytes());
        p.extend_from_slice(s.as_bytes());
        self.msg(b'L', &p);
    }
}

/// Encode one topic sample of a primitive-only format. Missing fields are zero; a
/// trailing `_padding` field is left out, as the spec allows.
pub fn ulog_encode(format: &str, vals: &[(&str, V)]) -> Vec<u8> {
    let (_, fields) = format.split_once(':').unwrap();
    let fields: Vec<&str> = fields.split(';').filter(|f| !f.is_empty()).collect();
    let mut out = Vec::new();
    for (i, f) in fields.iter().enumerate() {
        let (ty, name) = f.split_once(' ').unwrap();
        let (ty, n) = match ty.split_once('[') {
            Some((t, n)) => (t, n.trim_end_matches(']').parse::<usize>().unwrap()),
            None => (ty, 1),
        };
        if name.starts_with("_padding") && i == fields.len() - 1 {
            break;
        }
        let v = vals
            .iter()
            .find(|(k, _)| *k == name)
            .map(|(_, v)| v.clone());
        let elems: Vec<f64> = match v {
            Some(V::N(x)) => vec![x],
            Some(V::Arr(a)) => a,
            None => vec![],
        };
        for k in 0..n {
            let x = elems.get(k).copied().unwrap_or(0.0);
            match ty {
                "int8_t" => out.push(x as i8 as u8),
                "uint8_t" | "char" => out.push(x as u8),
                "bool" => out.push(u8::from(x != 0.0)),
                "int16_t" => out.extend_from_slice(&(x as i16).to_le_bytes()),
                "uint16_t" => out.extend_from_slice(&(x as u16).to_le_bytes()),
                "int32_t" => out.extend_from_slice(&(x as i32).to_le_bytes()),
                "uint32_t" => out.extend_from_slice(&(x as u32).to_le_bytes()),
                "int64_t" => out.extend_from_slice(&(x as i64).to_le_bytes()),
                "uint64_t" => out.extend_from_slice(&(x as u64).to_le_bytes()),
                "float" => out.extend_from_slice(&(x as f32).to_le_bytes()),
                "double" => out.extend_from_slice(&x.to_le_bytes()),
                other => panic!("type {other} not supported by the test encoder"),
            }
        }
    }
    out
}

/// PX4 v1.14-style topic definitions (subset of fields, real names and types).
pub const FMT_INPUT_RC: &str = "input_rc:uint64_t timestamp;uint64_t timestamp_last_signal;int32_t rssi;float rssi_dbm;uint16_t rc_lost_frame_count;uint16_t rc_total_frame_count;uint16_t rc_ppm_frame_length;uint16_t[18] values;uint8_t channel_count;bool rc_failsafe;bool rc_lost;uint8_t input_source;int8_t link_quality;uint8_t[1] _padding0;";
pub const FMT_SENSOR_GPS: &str = "sensor_gps:uint64_t timestamp;uint64_t timestamp_sample;double latitude_deg;double longitude_deg;double altitude_msl_m;double altitude_ellipsoid_m;uint64_t time_utc_usec;uint32_t device_id;float eph;float epv;float hdop;float vdop;int32_t noise_per_ms;int32_t jamming_indicator;float vel_m_s;uint8_t fix_type;uint8_t jamming_state;uint8_t spoofing_state;uint8_t satellites_used;uint8_t[4] _padding0;";
/// Older PX4 (<= 1.13) GPS topic with integer position.
pub const FMT_VEHICLE_GPS_OLD: &str = "vehicle_gps_position:uint64_t timestamp;uint64_t time_utc_usec;int32_t lat;int32_t lon;int32_t alt;int32_t alt_ellipsoid;float s_variance_m_s;float c_variance_rad;float eph;float epv;float hdop;float vdop;int32_t noise_per_ms;int32_t timestamp_time_relative;float vel_m_s;uint16_t jamming_indicator;uint8_t fix_type;uint8_t satellites_used;uint8_t[4] _padding0;";
pub const FMT_SATELLITE_INFO: &str = "satellite_info:uint64_t timestamp;uint8_t count;uint8_t[20] svid;uint8_t[20] used;uint8_t[20] elevation;uint8_t[20] azimuth;uint8_t[20] snr;uint8_t[20] prn;uint8_t[7] _padding0;";
pub const FMT_RADIO_STATUS: &str = "radio_status:uint64_t timestamp;uint16_t rxerrors;uint16_t fix;uint8_t rssi;uint8_t remote_rssi;uint8_t txbuf;uint8_t noise;uint8_t remote_noise;uint8_t[7] _padding0;";

// ---------------------------------------------------------------- DataFlash

/// ArduPilot DataFlash writer (`LogStructure.h` layout).
pub struct DfW {
    pub b: Vec<u8>,
    fmts: HashMap<u8, String>,
}

impl DfW {
    pub fn new() -> Self {
        let mut w = Self {
            b: Vec::new(),
            fmts: HashMap::new(),
        };
        w.fmt(128, "FMT", "BBnNZ", "Type,Length,Name,Format,Columns");
        w
    }
    fn padded(s: &str, n: usize) -> Vec<u8> {
        let mut v = s.as_bytes().to_vec();
        v.resize(n, 0);
        v
    }
    pub fn fmt(&mut self, ty: u8, name: &str, format: &str, cols: &str) {
        let len = 3 + format.bytes().map(df_size).sum::<usize>();
        self.b.extend_from_slice(&[0xA3, 0x95, 0x80, ty, len as u8]);
        self.b.extend(Self::padded(name, 4));
        self.b.extend(Self::padded(format, 16));
        self.b.extend(Self::padded(cols, 64));
        self.fmts.insert(ty, format.to_string());
    }
    /// Values in column order, already in the stored integer/float units (no x100
    /// scaling is applied here).
    pub fn msg(&mut self, ty: u8, vals: &[f64]) {
        let f = self.fmts.get(&ty).unwrap().clone();
        self.b.extend_from_slice(&[0xA3, 0x95, ty]);
        for (c, &x) in f.bytes().zip(vals.iter().chain(std::iter::repeat(&0.0))) {
            match c {
                b'b' => self.b.push(x as i8 as u8),
                b'B' | b'M' => self.b.push(x as u8),
                b'h' | b'c' => self.b.extend((x as i16).to_le_bytes()),
                b'H' | b'C' => self.b.extend((x as u16).to_le_bytes()),
                b'i' | b'e' | b'L' => self.b.extend((x as i32).to_le_bytes()),
                b'I' | b'E' => self.b.extend((x as u32).to_le_bytes()),
                b'f' => self.b.extend((x as f32).to_le_bytes()),
                b'd' => self.b.extend(x.to_le_bytes()),
                b'q' => self.b.extend((x as i64).to_le_bytes()),
                b'Q' => self.b.extend((x as u64).to_le_bytes()),
                b'n' => self.b.extend([0u8; 4]),
                b'N' => self.b.extend([0u8; 16]),
                b'Z' | b'a' => self.b.extend([0u8; 64]),
                _ => panic!("format char"),
            }
        }
    }
}

pub fn df_size(c: u8) -> usize {
    match c {
        b'b' | b'B' | b'M' => 1,
        b'h' | b'H' | b'c' | b'C' => 2,
        b'i' | b'I' | b'f' | b'e' | b'E' | b'L' | b'n' => 4,
        b'd' | b'q' | b'Q' => 8,
        b'N' => 16,
        b'Z' | b'a' => 64,
        _ => panic!("format char"),
    }
}

// ---------------------------------------------------------------- tlog

use mavlink::dialects::development as dev;

/// tlog writer using the independent `mavlink` crate to encode frames.
pub struct TlogW {
    pub b: Vec<u8>,
    seq: HashMap<(u8, u8), u8>,
}

impl TlogW {
    pub fn new() -> Self {
        Self {
            b: Vec::new(),
            seq: HashMap::new(),
        }
    }
    /// Append one record. `skip_seq` advances the sender's sequence number first,
    /// simulating `skip_seq` lost frames.
    pub fn put(
        &mut self,
        t_us: u64,
        sys: u8,
        comp: u8,
        msg: &dev::MavMessage,
        v2: bool,
        skip_seq: u8,
    ) {
        let s = self.seq.entry((sys, comp)).or_insert(0);
        *s = s.wrapping_add(skip_seq);
        let header = mavlink::MavHeader {
            system_id: sys,
            component_id: comp,
            sequence: *s,
        };
        *s = s.wrapping_add(1);
        self.b.extend_from_slice(&t_us.to_be_bytes());
        let version = if v2 {
            mavlink::MavlinkVersion::V2
        } else {
            mavlink::MavlinkVersion::V1
        };
        mavlink::write_versioned_msg(&mut self.b, version, header, msg).unwrap();
    }
}

pub fn heartbeat() -> dev::MavMessage {
    dev::MavMessage::HEARTBEAT(dev::HEARTBEAT_DATA {
        mavtype: dev::MavType::MAV_TYPE_QUADROTOR,
        autopilot: dev::MavAutopilot::MAV_AUTOPILOT_PX4,
        mavlink_version: 3,
        ..Default::default()
    })
}

pub fn radio_status(rssi: u8, remrssi: u8, noise: u8, remnoise: u8) -> dev::MavMessage {
    dev::MavMessage::RADIO_STATUS(dev::RADIO_STATUS_DATA {
        rssi,
        remrssi,
        noise,
        remnoise,
        txbuf: 100,
        ..Default::default()
    })
}

pub fn gps_raw(lat: i32, lon: i32, sats: u8, eph: u16) -> dev::MavMessage {
    dev::MavMessage::GPS_RAW_INT(dev::GPS_RAW_INT_DATA {
        lat,
        lon,
        alt: 120_000,
        eph,
        epv: 150,
        fix_type: dev::GpsFixType::GPS_FIX_TYPE_3D_FIX,
        satellites_visible: sats,
        ..Default::default()
    })
}

pub fn gnss_integrity(jam: dev::GpsJammingState) -> dev::MavMessage {
    dev::MavMessage::GNSS_INTEGRITY(dev::GNSS_INTEGRITY_DATA {
        id: 0,
        jamming_state: jam,
        ..Default::default()
    })
}

pub fn rc_channels(rssi: u8) -> dev::MavMessage {
    dev::MavMessage::RC_CHANNELS(dev::RC_CHANNELS_DATA {
        chancount: 8,
        chan1_raw: 1500,
        rssi,
        ..Default::default()
    })
}

pub fn gps_status(snr: &[u8]) -> dev::MavMessage {
    let mut d = dev::GPS_STATUS_DATA {
        satellites_visible: snr.len() as u8,
        ..Default::default()
    };
    for (i, &s) in snr.iter().enumerate().take(20) {
        d.satellite_prn[i] = i as u8 + 1;
        d.satellite_used[i] = 1;
        d.satellite_snr[i] = s;
    }
    dev::MavMessage::GPS_STATUS(d)
}

// ---------------------------------------------------------------- shared

/// Unix µs of 2024-06-01 12:00:00 UTC.
pub const T0_UNIX_US: u64 = 1_717_243_200_000_000;

// ---------------------------------------------------------------- sample logs

/// 10 s of PX4 data: input_rc 10 Hz, sensor_gps 5 Hz, satellite_info and radio_status
/// 1 Hz. Boot time starts at 1 s.
pub fn sample_ulog() -> Vec<u8> {
    let mut w = ULogW::new(1_000_000);
    w.info("sys_name", b"PX4");
    w.format(FMT_INPUT_RC);
    w.format(FMT_SENSOR_GPS);
    w.format(FMT_SATELLITE_INFO);
    w.format(FMT_RADIO_STATUS);
    w.add(0, 0, "input_rc");
    w.add(0, 1, "sensor_gps");
    w.add(0, 2, "satellite_info");
    w.add(0, 3, "radio_status");
    w.add(1, 4, "sensor_gps"); // second receiver: ignored
    let (mut total, mut lost) = (0u16, 0u16);
    for i in 0..100u64 {
        let t = 1_000_000 + i * 100_000;
        total = total.wrapping_add(50);
        if (50..60).contains(&i) {
            lost = lost.wrapping_add(10);
        }
        w.data(
            0,
            "input_rc",
            &[
                ("timestamp", V::N(t as f64)),
                ("rssi", V::N(80.0)),
                ("rssi_dbm", V::N(if i < 50 { -70.0 } else { -95.0 })),
                ("rc_lost_frame_count", V::N(f64::from(lost))),
                ("rc_total_frame_count", V::N(f64::from(total))),
                ("rc_lost", V::N(if i == 99 { 1.0 } else { 0.0 })),
                (
                    "link_quality",
                    V::N(if (50..60).contains(&i) { 80.0 } else { 100.0 }),
                ),
                ("channel_count", V::N(16.0)),
            ],
        );
        if i % 2 == 0 {
            w.data(
                1,
                "sensor_gps",
                &[
                    ("timestamp", V::N(t as f64)),
                    ("latitude_deg", V::N(45.1)),
                    ("longitude_deg", V::N(-75.7)),
                    ("altitude_msl_m", V::N(100.0)),
                    ("time_utc_usec", V::N((T0_UNIX_US + t) as f64)),
                    ("hdop", V::N(0.8)),
                    ("noise_per_ms", V::N(90.0)),
                    ("jamming_indicator", V::N(30.0)),
                    ("fix_type", V::N(3.0)),
                    ("jamming_state", V::N(1.0)),
                    ("satellites_used", V::N(12.0)),
                ],
            );
            w.data(
                4,
                "sensor_gps",
                &[("timestamp", V::N(t as f64)), ("fix_type", V::N(0.0))],
            );
        }
        if i % 10 == 5 {
            w.data(
                2,
                "satellite_info",
                &[
                    ("timestamp", V::N(t as f64)),
                    ("count", V::N(4.0)),
                    ("used", V::Arr(vec![1.0, 1.0, 1.0, 0.0])),
                    ("snr", V::Arr(vec![40.0, 42.0, 44.0, 10.0])),
                ],
            );
            w.data(
                3,
                "radio_status",
                &[
                    ("timestamp", V::N(t as f64)),
                    ("rssi", V::N(190.0)),
                    ("remote_rssi", V::N(180.0)),
                    ("noise", V::N(60.0)),
                    ("remote_noise", V::N(70.0)),
                ],
            );
            w.sync();
            w.logged_string(t, "hello");
        }
    }
    w.b
}

fn gps_week_ms(unix_us: u64) -> (u32, u32) {
    let gps_ms = unix_us / 1000 - 315_964_800_000 + 18_000;
    ((gps_ms / 604_800_000) as u32, (gps_ms % 604_800_000) as u32)
}

pub fn sample_dataflash() -> Vec<u8> {
    let mut w = DfW::new();
    w.fmt(
        130,
        "GPS",
        "QBBIHBcLLeffffB",
        "TimeUS,I,Status,GMS,GWk,NSats,HDop,Lat,Lng,Alt,Spd,GCrs,VZ,Yaw,U",
    );
    w.fmt(131, "RSSI", "Qff", "TimeUS,RXRSSI,RXLQ");
    w.fmt(
        132,
        "RAD",
        "QBBBBBHH",
        "TimeUS,RSSI,RemRSSI,TxBuf,Noise,RemNoise,RxErrors,Fixed",
    );
    w.fmt(
        133,
        "UBX1",
        "QBHBBHI",
        "TimeUS,Instance,noisePerMS,jamInd,aPower,agcCnt,config",
    );
    w.fmt(
        134,
        "ATT",
        "QccccCCCC",
        "TimeUS,DesRoll,Roll,DesPitch,Pitch,DesYaw,Yaw,ErrRP,ErrYaw",
    );
    for i in 0..50u64 {
        let t = 5_000_000 + i * 200_000;
        let (wk, ms) = gps_week_ms(T0_UNIX_US + t);
        w.msg(
            130,
            &[
                t as f64,
                0.0,
                3.0,
                f64::from(ms),
                f64::from(wk),
                11.0,
                95.0, // HDop x100
                451_000_000.0,
                -757_000_000.0,
                12_345.0, // Alt cm
            ],
        );
        w.msg(130, &[t as f64, 1.0, 1.0]); // second GPS without fix: ignored
        w.msg(131, &[t as f64, 0.75, if i >= 25 { 60.0 } else { 99.0 }]);
        w.msg(134, &[t as f64; 9]);
        if i % 5 == 0 {
            w.msg(132, &[t as f64, 150.0, 160.0, 90.0, 40.0, 30.0, 3.0, 1.0]);
            w.msg(133, &[t as f64, 0.0, 80.0, 25.0, 0.0, 0.0, 0.0]);
        }
    }
    w.b
}

/// 20 s of GCS-side tlog: vehicle sys 1 (heartbeat, GPS, RC_CHANNELS, GPS_STATUS,
/// GNSS_INTEGRITY), SiK ground radio sys 51 (RADIO_STATUS). From 10 s on, two of
/// every ten vehicle frames are lost.
pub fn sample_tlog() -> Vec<u8> {
    let mut w = TlogW::new();
    for i in 0..100u64 {
        let t = T0_UNIX_US + i * 200_000;
        let lossy = i >= 50;
        let v2 = i % 3 != 0;
        let skip = |k: u64| if lossy && k % 5 == 0 { 2 } else { 0 };
        w.put(t, 1, 1, &heartbeat(), v2, 0);
        w.put(
            t + 1,
            1,
            1,
            &gps_raw(451_000_000, -757_000_000, 14, 85),
            v2,
            0,
        );
        w.put(t + 2, 1, 1, &rc_channels(200), v2, 0);
        w.put(t + 3, 1, 1, &gps_status(&[30, 40, 50, 0]), v2, skip(i));
        let jam = if i >= 50 {
            dev::GpsJammingState::GPS_JAMMING_STATE_DETECTED
        } else {
            dev::GpsJammingState::GPS_JAMMING_STATE_NOT_JAMMED
        };
        w.put(t + 4, 1, 1, &gnss_integrity(jam), true, 0);
        if i % 5 == 0 {
            // Trailing zero (remnoise 0) is truncated by MAVLink 2.
            w.put(t + 5, 51, 68, &radio_status(200, 170, 50, 0), true, 0);
        }
    }
    w.b
}

pub fn sample_edgetx() -> Vec<u8> {
    let mut s = String::from(
        "Date,Time,1RSS(dB),2RSS(dB),RQly(%),RSNR(dB),ANT,RFMD,TPWR(mW),TRSS(dB),TQly(%),TSNR(dB),RxBt(V),GPS,Sats,Rud,Ele\r\n",
    );
    for i in 0..40 {
        let ms = i * 250;
        let (rq, r1) = if (20..30).contains(&i) {
            (55, -101)
        } else {
            (100, -62)
        };
        s += &format!(
            "2024-06-01,12:00:{:02}.{:03},{r1},{},{rq},{},0,6,100,-70,100,9,16.1,45.100000 -75.700000,12,0,0\r\n",
            ms / 1000,
            ms % 1000,
            r1 - 3,
            if rq < 100 { -2 } else { 9 }
        );
    }
    s.into_bytes()
}

pub fn crsf_link_stats_frame(p: [u8; 10]) -> Vec<u8> {
    let mut f = vec![0xC8, 12, 0x14];
    f.extend_from_slice(&p);
    let crc = log_ingest::crsf::crc8_dvb_s2(&f[2..]);
    f.push(crc);
    f
}
