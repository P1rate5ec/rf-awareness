//! Time on air, symbol time and bit rate (Semtech formulas).
//!
//! Sources: SX1276/77/78/79 datasheet section 4.1.1.6 and 4.1.1.7; AN1200.13 "LoRa
//! Modem Designer's Guide" section 4; SX1261/2 datasheet section 6.1.4 for SF5 and SF6.

use crate::LoraError;
use serde::{Deserialize, Serialize};

/// Forward error correction rate.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CodingRate {
    /// 4/5
    Cr4_5,
    /// 4/6
    Cr4_6,
    /// 4/7
    Cr4_7,
    /// 4/8
    Cr4_8,
}

impl CodingRate {
    /// The datasheet's `CR` index, 1 to 4 (code rate is `4 / (4 + CR)`).
    #[must_use]
    pub fn index(self) -> u32 {
        match self {
            Self::Cr4_5 => 1,
            Self::Cr4_6 => 2,
            Self::Cr4_7 => 3,
            Self::Cr4_8 => 4,
        }
    }

    /// Code rate as a fraction, for example 0.8 for 4/5.
    #[must_use]
    pub fn rate(self) -> f64 {
        4.0 / (4.0 + f64::from(self.index()))
    }
}

/// Explicit header (length, rate and CRC flag sent on air) or implicit (fixed length).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum HeaderMode {
    /// Header is sent.
    Explicit,
    /// No header.
    Implicit,
}

/// Low data rate optimisation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum LdroMode {
    /// On when the symbol time is 16 ms or longer (the datasheet's requirement; this is
    /// SF11 and SF12 at 125 kHz, SF12 at 250 kHz).
    Auto,
    /// Forced on.
    On,
    /// Forced off.
    Off,
}

/// LoRa modem settings for one packet.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LoraParams {
    /// Spreading factor, 5 to 12.
    pub sf: u8,
    /// Bandwidth in Hz, for example 125 000.
    pub bandwidth_hz: f64,
    /// Coding rate.
    pub coding_rate: CodingRate,
    /// Programmed preamble length in symbols (8 for LoRaWAN).
    pub preamble_symbols: u16,
    /// Header mode.
    pub header: HeaderMode,
    /// Payload CRC present (on for LoRaWAN uplinks, off for downlinks).
    pub crc: bool,
    /// Low data rate optimisation.
    pub ldro: LdroMode,
}

/// Result of the time-on-air calculation.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Airtime {
    /// One symbol, s.
    pub symbol_time_s: f64,
    /// Preamble including the sync word and start-of-frame symbols, s.
    pub preamble_time_s: f64,
    /// Number of header plus payload symbols.
    pub payload_symbols: u32,
    /// Header plus payload, s.
    pub payload_time_s: f64,
    /// Whole packet, s.
    pub total_s: f64,
    /// Whether low data rate optimisation was applied.
    pub ldro: bool,
}

impl LoraParams {
    /// LoRaWAN-style uplink defaults: CR 4/5, 8 preamble symbols, explicit header, CRC
    /// on, automatic low data rate optimisation.
    #[must_use]
    pub fn lorawan_uplink(sf: u8, bandwidth_hz: f64) -> Self {
        Self {
            sf,
            bandwidth_hz,
            coding_rate: CodingRate::Cr4_5,
            preamble_symbols: 8,
            header: HeaderMode::Explicit,
            crc: true,
            ldro: LdroMode::Auto,
        }
    }

    /// Check the spreading factor and bandwidth.
    ///
    /// # Errors
    /// When the spreading factor is outside 5 to 12 or the bandwidth is not positive.
    pub fn validate(&self) -> Result<(), LoraError> {
        if !(5..=12).contains(&self.sf) {
            return Err(LoraError::SpreadingFactor(self.sf));
        }
        if !(self.bandwidth_hz.is_finite() && self.bandwidth_hz > 0.0) {
            return Err(LoraError::Bandwidth(self.bandwidth_hz));
        }
        Ok(())
    }

    /// Symbol time `2^SF / BW`, s.
    ///
    /// # Errors
    /// When the parameters are not valid.
    pub fn symbol_time_s(&self) -> Result<f64, LoraError> {
        self.validate()?;
        Ok(f64::from(1u32 << self.sf) / self.bandwidth_hz)
    }

    /// Whether low data rate optimisation is in effect.
    ///
    /// # Errors
    /// When the parameters are not valid.
    pub fn ldro_enabled(&self) -> Result<bool, LoraError> {
        let ts = self.symbol_time_s()?;
        Ok(match self.ldro {
            LdroMode::On => true,
            LdroMode::Off => false,
            LdroMode::Auto => ts >= 0.016,
        })
    }

    /// Nominal bit rate `SF * (BW / 2^SF) * 4 / (4 + CR)`, bit/s (SX1276 datasheet
    /// section 4.1.1.1 with the code rate applied).
    ///
    /// # Errors
    /// When the parameters are not valid.
    pub fn bit_rate_bps(&self) -> Result<f64, LoraError> {
        let ts = self.symbol_time_s()?;
        Ok(f64::from(self.sf) / ts * self.coding_rate.rate())
    }

    /// Time on air for a payload of `payload_len` bytes.
    ///
    /// SF7 to SF12 (SX1276 datasheet 4.1.1.7, AN1200.13 section 4):
    /// `n = 8 + max(ceil((8 PL - 4 SF + 28 + 16 CRC - 20 IH) / (4 (SF - 2 DE))) (CR + 4), 0)`
    /// and the preamble lasts `n_preamble + 4.25` symbols.
    ///
    /// SF5 and SF6 (SX1261/2 datasheet 6.1.4): the preamble lasts `n_preamble + 6.25`
    /// symbols and the numerator has no `+ 8` term:
    /// `n = 8 + ceil(max(8 PL + 16 CRC - 4 SF + N_header, 0) / (4 SF)) (CR + 4)` with
    /// `N_header` 20 for an explicit header and 0 for implicit.
    ///
    /// # Errors
    /// When the parameters are not valid or the payload is longer than 255 bytes.
    pub fn airtime(&self, payload_len: usize) -> Result<Airtime, LoraError> {
        let ts = self.symbol_time_s()?;
        if payload_len > 255 {
            return Err(LoraError::Payload(payload_len));
        }
        let ldro = self.ldro_enabled()?;
        let sf = i64::from(self.sf);
        let pl = payload_len as i64;
        let crc = if self.crc { 16 } else { 0 };
        let header = match self.header {
            HeaderMode::Explicit => 20,
            HeaderMode::Implicit => 0,
        };
        let cr = i64::from(self.coding_rate.index());
        let (preamble_extra, num, den) = if self.sf <= 6 {
            (6.25, 8 * pl + crc - 4 * sf + header, 4 * sf)
        } else {
            let de = i64::from(ldro);
            (4.25, 8 * pl + crc - 4 * sf + 8 + header, 4 * (sf - 2 * de))
        };
        let blocks = if num <= 0 { 0 } else { (num + den - 1) / den };
        let payload_symbols = (8 + blocks * (cr + 4)) as u32;
        let preamble_time_s = (f64::from(self.preamble_symbols) + preamble_extra) * ts;
        let payload_time_s = f64::from(payload_symbols) * ts;
        Ok(Airtime {
            symbol_time_s: ts,
            preamble_time_s,
            payload_symbols,
            payload_time_s,
            total_s: preamble_time_s + payload_time_s,
            ldro,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ms(sf: u8, bw: f64, pl: usize) -> f64 {
        LoraParams::lorawan_uplink(sf, bw)
            .airtime(pl)
            .unwrap()
            .total_s
            * 1e3
    }

    /// Hand calculation from the SX1276 formula; the same numbers are given by the
    /// Semtech LoRa Calculator and the public TTN/avbentem airtime calculator.
    /// SF7, 125 kHz, CR 4/5, 8-symbol preamble, explicit header, CRC on:
    /// Ts = 1.024 ms, preamble 12.25 Ts = 12.544 ms.
    /// 10 bytes: ceil(96 / 28) = 4 blocks, 8 + 20 = 28 symbols, total 41.216 ms.
    /// 51 bytes: ceil(424 / 28) = 16 blocks, 8 + 80 = 88 symbols, total 102.656 ms.
    #[test]
    fn sf7_125k_known_values() {
        assert!((ms(7, 125e3, 10) - 41.216).abs() < 1e-9);
        assert!((ms(7, 125e3, 51) - 102.656).abs() < 1e-9);
        let a = LoraParams::lorawan_uplink(7, 125e3).airtime(10).unwrap();
        assert_eq!(a.payload_symbols, 28);
        assert!(!a.ldro);
    }

    /// SF12, 125 kHz, 51 bytes with low data rate optimisation: Ts = 32.768 ms,
    /// ceil(404 / 40) = 11 blocks, 63 symbols, 75.25 symbols in all = 2465.792 ms
    /// (the widely quoted 2465.79 ms). SF10, 125 kHz, 11 bytes (US915 DR0 maximum
    /// payload): ceil(92 / 40) = 3 blocks, 23 symbols, 35.25 Ts = 288.768 ms.
    #[test]
    fn slow_rates_known_values() {
        assert!((ms(12, 125e3, 51) - 2465.792).abs() < 1e-9);
        assert!(
            LoraParams::lorawan_uplink(12, 125e3)
                .ldro_enabled()
                .unwrap()
        );
        assert!(
            LoraParams::lorawan_uplink(11, 125e3)
                .ldro_enabled()
                .unwrap()
        );
        assert!(
            !LoraParams::lorawan_uplink(10, 125e3)
                .ldro_enabled()
                .unwrap()
        );
        assert!((ms(10, 125e3, 11) - 288.768).abs() < 1e-9);
    }

    /// SF8, 500 kHz, 20 bytes: Ts = 0.512 ms, ceil(172 / 32) = 6 blocks, 38 symbols,
    /// 50.25 Ts = 25.728 ms (hand calculation).
    #[test]
    fn sf8_500k() {
        assert!((ms(8, 500e3, 20) - 25.728).abs() < 1e-9);
    }

    /// SF5 and SF6 use the SX126x form. SF6, 125 kHz, 10 bytes, explicit, CRC:
    /// Ts = 0.512 ms, ceil((80 + 16 - 24 + 20) / 24) = 4 blocks, 28 symbols, preamble
    /// 14.25 symbols, total 42.25 Ts = 21.632 ms (hand calculation).
    #[test]
    fn sf5_sf6_form() {
        assert!((ms(6, 125e3, 10) - 21.632).abs() < 1e-9);
        // SF5: Ts = 0.256 ms, ceil((80 + 16 - 20 + 20) / 20) = 5 blocks, 33 symbols,
        // 47.25 Ts = 12.096 ms.
        assert!((ms(5, 125e3, 10) - 12.096).abs() < 1e-9);
    }

    #[test]
    fn options_change_airtime_as_expected() {
        let base = LoraParams::lorawan_uplink(9, 125e3);
        let t = base.airtime(20).unwrap().total_s;
        let no_crc = LoraParams { crc: false, ..base }
            .airtime(20)
            .unwrap()
            .total_s;
        let implicit = LoraParams {
            header: HeaderMode::Implicit,
            ..base
        }
        .airtime(20)
        .unwrap()
        .total_s;
        let cr48 = LoraParams {
            coding_rate: CodingRate::Cr4_8,
            ..base
        }
        .airtime(20)
        .unwrap()
        .total_s;
        let long_pre = LoraParams {
            preamble_symbols: 16,
            ..base
        }
        .airtime(20)
        .unwrap()
        .total_s;
        assert!(no_crc <= t && implicit <= t);
        assert!(cr48 > t);
        assert!((long_pre - t - 8.0 * 512.0 / 125e3).abs() < 1e-12);
        // Empty payload, implicit header, no CRC: numerator is negative, 8 symbols.
        let p = LoraParams {
            header: HeaderMode::Implicit,
            crc: false,
            ..LoraParams::lorawan_uplink(12, 125e3)
        };
        assert_eq!(p.airtime(0).unwrap().payload_symbols, 8);
    }

    /// SX1276 datasheet table of nominal bit rates: SF7/125 kHz/CR 4/5 is 5469 bit/s,
    /// SF12/125 kHz/CR 4/5 is 293 bit/s.
    #[test]
    fn bit_rate() {
        let r7 = LoraParams::lorawan_uplink(7, 125e3).bit_rate_bps().unwrap();
        let r12 = LoraParams::lorawan_uplink(12, 125e3)
            .bit_rate_bps()
            .unwrap();
        assert!((r7 - 5468.75).abs() < 1e-6);
        assert!((r12 - 292.97).abs() < 0.01);
    }

    #[test]
    fn rejects_bad_input() {
        assert_eq!(
            LoraParams::lorawan_uplink(4, 125e3).airtime(1),
            Err(LoraError::SpreadingFactor(4))
        );
        assert!(LoraParams::lorawan_uplink(7, 0.0).airtime(1).is_err());
        assert_eq!(
            LoraParams::lorawan_uplink(7, 125e3).airtime(256),
            Err(LoraError::Payload(256))
        );
    }
}
