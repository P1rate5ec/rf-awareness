//! Regional parameter presets as data.
//!
//! These are planning figures for a simulation, entered from the documents named in
//! each preset's `source` field as understood on the `as_of` date. Rules change;
//! re-check the current edition of the regulation before planning a real deployment.

use serde::{Deserialize, Serialize};

/// A group of equally spaced channels.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ChannelGroup {
    /// What the group is.
    pub label: String,
    /// Centre of the first channel, Hz.
    pub first_hz: f64,
    /// Spacing, Hz.
    pub step_hz: f64,
    /// Number of channels.
    pub count: u32,
    /// LoRa bandwidth, Hz.
    pub bandwidth_hz: f64,
    /// Lowest spreading factor used on these channels.
    pub sf_min: u8,
    /// Highest spreading factor used on these channels.
    pub sf_max: u8,
}

/// A regulatory sub-band.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SubBand {
    /// Lower edge, Hz.
    pub low_hz: f64,
    /// Upper edge, Hz.
    pub high_hz: f64,
    /// Duty-cycle limit as a fraction, if any.
    pub duty_cycle: Option<f64>,
    /// Maximum radiated power, dBm EIRP.
    pub max_eirp_dbm: f64,
}

/// One region's parameters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RegionPreset {
    /// Short name, for example `EU868`.
    pub name: String,
    /// Where the numbers come from.
    pub source: String,
    /// Date the numbers were entered (ISO 8601).
    pub as_of: String,
    /// Band edges, Hz.
    pub band_hz: (f64, f64),
    /// Uplink channel groups of the LoRaWAN channel plan.
    pub channels: Vec<ChannelGroup>,
    /// Regulatory sub-bands with their own limits (empty when the band is uniform).
    pub sub_bands: Vec<SubBand>,
    /// Default maximum EIRP of the LoRaWAN channel plan, dBm.
    pub lorawan_max_eirp_dbm: f64,
    /// Regulatory maximum EIRP, dBm.
    pub regulatory_max_eirp_dbm: f64,
    /// Duty-cycle limit that applies to the default channels, as a fraction.
    pub duty_cycle: Option<f64>,
    /// Maximum dwell time on one channel, s, and the period it is counted over, s.
    pub dwell_time_s: Option<(f64, f64)>,
    /// Caveats.
    pub notes: String,
}

/// ERP to EIRP: a half-wave dipole has 2.15 dBi gain.
const ERP_TO_EIRP_DB: f64 = 2.15;

impl RegionPreset {
    /// EU868.
    #[must_use]
    pub fn eu868() -> Self {
        let sb = |lo: f64, hi: f64, dc: f64, erp_dbm: f64| SubBand {
            low_hz: lo,
            high_hz: hi,
            duty_cycle: Some(dc),
            max_eirp_dbm: erp_dbm + ERP_TO_EIRP_DB,
        };
        Self {
            name: "EU868".into(),
            source: "LoRaWAN Regional Parameters RP002-1.0.4 (EU863-870); ETSI EN 300 220-2 \
                     V3.2.1 and ERC Recommendation 70-03 Annex 1 for sub-band limits"
                .into(),
            as_of: "2026-12-18".into(),
            band_hz: (863e6, 870e6),
            channels: vec![ChannelGroup {
                label: "default join channels 868.1, 868.3, 868.5 MHz".into(),
                first_hz: 868.1e6,
                step_hz: 200e3,
                count: 3,
                bandwidth_hz: 125e3,
                sf_min: 7,
                sf_max: 12,
            }],
            sub_bands: vec![
                sb(865.0e6, 868.0e6, 0.01, 14.0),
                sb(868.0e6, 868.6e6, 0.01, 14.0),
                sb(868.7e6, 869.2e6, 0.001, 14.0),
                sb(869.4e6, 869.65e6, 0.10, 27.0),
                sb(869.7e6, 870.0e6, 0.01, 14.0),
            ],
            lorawan_max_eirp_dbm: 16.0,
            regulatory_max_eirp_dbm: 14.0 + ERP_TO_EIRP_DB,
            duty_cycle: Some(0.01),
            dwell_time_s: None,
            notes: "Limits are in ERP in the regulation (25 mW = 14 dBm ERP, 500 mW = 27 dBm \
                    ERP) and converted here with +2.15 dB. Duty cycle is per sub-band over \
                    one hour. Polite spectrum access (listen before talk) alternatives are \
                    not modelled."
                .into(),
        }
    }

    /// US915. The same channel plan and limits are used in Canada (see
    /// [`RegionPreset::canada915`]).
    #[must_use]
    pub fn us915() -> Self {
        Self {
            name: "US915".into(),
            source: "LoRaWAN Regional Parameters RP002-1.0.4 (US902-928); FCC 47 CFR 15.247".into(),
            as_of: "2026-12-18".into(),
            band_hz: (902e6, 928e6),
            channels: vec![
                ChannelGroup {
                    label: "64 uplink channels, 125 kHz, DR0 to DR3".into(),
                    first_hz: 902.3e6,
                    step_hz: 200e3,
                    count: 64,
                    bandwidth_hz: 125e3,
                    sf_min: 7,
                    sf_max: 10,
                },
                ChannelGroup {
                    label: "8 uplink channels, 500 kHz, DR4".into(),
                    first_hz: 903.0e6,
                    step_hz: 1.6e6,
                    count: 8,
                    bandwidth_hz: 500e3,
                    sf_min: 8,
                    sf_max: 8,
                },
            ],
            sub_bands: Vec::new(),
            lorawan_max_eirp_dbm: 30.0,
            regulatory_max_eirp_dbm: 36.0,
            duty_cycle: None,
            dwell_time_s: Some((0.4, 20.0)),
            notes: "Frequency hopping over at least 50 channels: 1 W conducted, 6 dBi antenna \
                    without back-off (36 dBm EIRP), average occupancy at most 0.4 s per \
                    channel in 20 s. The dwell limit applies to the 125 kHz hopping channels; \
                    the 500 kHz channels fall under the digital-modulation rules (no dwell \
                    limit, power spectral density limit instead). The 0.4 s limit is why \
                    SF11 and SF12 are not used at 125 kHz and why DR0 (SF10) carries at \
                    most 11 bytes of application payload."
                .into(),
        }
    }

    /// Canada, 902 to 928 MHz: the US915 channel plan under ISED RSS-247.
    #[must_use]
    pub fn canada915() -> Self {
        let mut p = Self::us915();
        p.name = "CA915".into();
        p.source = "LoRaWAN Regional Parameters RP002-1.0.4 (US902-928, used in Canada); ISED \
                    RSS-247 Issue 3 section 5 (frequency hopping and digital transmission \
                    systems, 902 to 928 MHz)"
            .into();
        p
    }

    /// Whether a packet of `airtime_s` respects the dwell-time limit (always true when
    /// the region has none).
    #[must_use]
    pub fn dwell_ok(&self, airtime_s: f64) -> bool {
        self.dwell_time_s.is_none_or(|(max, _)| airtime_s <= max)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::LoraParams;

    #[test]
    fn presets_are_consistent() {
        let eu = RegionPreset::eu868();
        assert_eq!(eu.duty_cycle, Some(0.01));
        assert!((eu.regulatory_max_eirp_dbm - 16.15).abs() < 1e-9);
        assert!(eu.dwell_ok(3.0));
        let us = RegionPreset::us915();
        assert_eq!(us.channels[0].count, 64);
        // Last 125 kHz channel is 914.9 MHz, last 500 kHz channel 914.2 MHz.
        let g = &us.channels[0];
        assert!((g.first_hz + g.step_hz * f64::from(g.count - 1) - 914.9e6).abs() < 1.0);
        let ca = RegionPreset::canada915();
        assert_eq!(ca.channels, us.channels);
        assert_eq!(ca.dwell_time_s, Some((0.4, 20.0)));
        for p in [eu, us, ca] {
            assert!(!p.source.is_empty() && !p.as_of.is_empty());
            let back: RegionPreset =
                serde_json::from_str(&serde_json::to_string(&p).unwrap()).unwrap();
            assert_eq!(back, p);
        }
    }

    /// The 0.4 s dwell limit: SF10/125 kHz with 11 payload bytes plus the 13-byte
    /// LoRaWAN overhead (24 bytes, 370.7 ms) fits; SF11 and SF12 do not even with an
    /// empty frame.
    #[test]
    fn us_dwell_time_explains_the_data_rates() {
        let us = RegionPreset::us915();
        let t = |sf: u8, n: usize| {
            LoraParams::lorawan_uplink(sf, 125e3)
                .airtime(n)
                .unwrap()
                .total_s
        };
        assert!((t(10, 24) - 0.370_688).abs() < 1e-9);
        assert!(us.dwell_ok(t(10, 24)));
        assert!(!us.dwell_ok(t(10, 40)));
        assert!(!us.dwell_ok(t(11, 13)));
        assert!(!us.dwell_ok(t(12, 13)));
    }
}
