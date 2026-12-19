//! Crossfire / ExpressLRS (CRSF protocol) `LINK_STATISTICS` frame decoder.
//!
//! A CRSF frame is `address u8, length u8, type u8, payload, crc8`, where `length`
//! counts type, payload and CRC (2 to 62) and the CRC is CRC-8/DVB-S2 (poly 0xD5) over
//! type and payload. `LINK_STATISTICS` (type 0x14) has a 10-byte payload:
//! uplink RSSI antenna 1 and 2 (dBm x -1), uplink LQ (%), uplink SNR (dB, signed),
//! active antenna, RF mode, uplink power (enum), downlink RSSI (dBm x -1), downlink LQ,
//! downlink SNR. "Uplink" is the control direction (received on the vehicle),
//! "downlink" the telemetry direction (received at the handset).
//!
//! The raw stream has no clock, so [`scan`] returns statistics in stream order; a
//! caller with its own timestamps can turn each into samples with
//! [`LinkStatistics::samples`]. In logs, the same numbers appear as EdgeTX CSV columns
//! ([`crate::edgetx`]), PX4 `input_rc.rssi_dbm`/`link_quality` and ArduPilot
//! `RSSI.RXLQ`.

use crate::read::{i8_at, slice, u8_at};
use crate::table::LinkSample;

pub const TYPE_LINK_STATISTICS: u8 = 0x14;
const MAX_FRAME_LEN: usize = 64;

/// CRC-8/DVB-S2.
pub fn crc8_dvb_s2(data: &[u8]) -> u8 {
    data.iter().fold(0u8, |mut crc, &b| {
        crc ^= b;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 {
                (crc << 1) ^ 0xD5
            } else {
                crc << 1
            };
        }
        crc
    })
}

/// Decoded `LINK_STATISTICS`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LinkStatistics {
    pub uplink_rssi_ant1_dbm: i16,
    pub uplink_rssi_ant2_dbm: i16,
    pub uplink_lq: u8,
    pub uplink_snr_db: i8,
    pub active_antenna: u8,
    pub rf_mode: u8,
    /// Uplink power in mW, from the CRSF power enum (`None` if out of range).
    pub uplink_power_mw: Option<u16>,
    pub downlink_rssi_dbm: i16,
    pub downlink_lq: u8,
    pub downlink_snr_db: i8,
}

impl LinkStatistics {
    /// Decode a 10-byte payload.
    pub fn decode(p: &[u8]) -> Option<Self> {
        let neg = |o: usize| u8_at(p, o).map(|v| -i16::from(v));
        let power = u8_at(p, 6)?;
        Some(Self {
            uplink_rssi_ant1_dbm: neg(0)?,
            uplink_rssi_ant2_dbm: neg(1)?,
            uplink_lq: u8_at(p, 2)?,
            uplink_snr_db: i8_at(p, 3)?,
            active_antenna: u8_at(p, 4)?,
            rf_mode: u8_at(p, 5)?,
            uplink_power_mw: match power {
                0 => Some(0),
                1 => Some(10),
                2 => Some(25),
                3 => Some(100),
                4 => Some(500),
                5 => Some(1000),
                6 => Some(2000),
                7 => Some(250),
                8 => Some(50),
                _ => None,
            },
            downlink_rssi_dbm: neg(7)?,
            downlink_lq: u8_at(p, 8)?,
            downlink_snr_db: i8_at(p, 9)?,
        })
    }

    /// (control-link sample, telemetry-link sample). The control RSSI is the active
    /// antenna's.
    pub fn samples(&self) -> (LinkSample, LinkSample) {
        let up_rssi = if self.active_antenna == 1 {
            self.uplink_rssi_ant2_dbm
        } else {
            self.uplink_rssi_ant1_dbm
        };
        (
            LinkSample {
                rssi_dbm: Some(f32::from(up_rssi)),
                lq_pct: Some(f32::from(self.uplink_lq.min(100))),
                snr_db: Some(f32::from(self.uplink_snr_db)),
                ..LinkSample::default()
            },
            LinkSample {
                rssi_dbm: Some(f32::from(self.downlink_rssi_dbm)),
                lq_pct: Some(f32::from(self.downlink_lq.min(100))),
                snr_db: Some(f32::from(self.downlink_snr_db)),
                ..LinkSample::default()
            },
        )
    }
}

/// Scan a raw CRSF byte stream for valid `LINK_STATISTICS` frames (CRC checked).
/// Returns them in order and the number of bytes skipped. At most `max` results.
pub fn scan(b: &[u8], max: usize) -> (Vec<LinkStatistics>, usize) {
    let mut out = Vec::new();
    let mut pos = 0usize;
    let mut skipped = 0usize;
    while pos < b.len() && out.len() < max {
        let frame = u8_at(b, pos.saturating_add(1)).and_then(|len| {
            let len = usize::from(len);
            if !(2..=MAX_FRAME_LEN - 2).contains(&len) {
                return None;
            }
            let body = slice(b, pos.saturating_add(2), len)?;
            let (data, crc) = body.split_at(len - 1);
            (crc8_dvb_s2(data) == *crc.first()?).then_some((len, data))
        });
        match frame {
            Some((len, data)) => {
                if let (Some(&TYPE_LINK_STATISTICS), Some(p)) = (data.first(), data.get(1..))
                    && let Some(s) = LinkStatistics::decode(p)
                {
                    out.push(s);
                }
                pos = pos.saturating_add(2).saturating_add(len);
            }
            None => {
                pos = pos.saturating_add(1);
                skipped = skipped.saturating_add(1);
            }
        }
    }
    (out, skipped)
}
