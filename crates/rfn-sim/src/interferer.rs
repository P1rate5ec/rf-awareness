//! Interference sources as numbers: where they are, when they are on, what
//! spectrum they occupy, and how much of a victim receiver's packets they reach.
//!
//! Software-only model (R4, R11): nothing here is transmitted and no waveform is
//! generated. The functions return shares and power fractions; `MODELS.md`
//! documents each rule and its simplifications.

use serde::{Deserialize, Serialize};

use crate::propagation::Enu;
use crate::scenario::{BandName, InterfererKind};

/// Finest share of a multi-carrier channel that a very narrow source can affect
/// (one subcarrier group in 64).
pub const MIN_SUBCARRIER_SHARE: f64 = 1.0 / 64.0;
/// Fixed-frequency links at least this wide are treated as multi-carrier (OFDM-like).
pub const MULTICARRIER_MIN_BW_HZ: f64 = 5.0e6;

/// How a source is spread in time while it is active.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum TimeShape {
    Continuous,
    Pulsed {
        period_s: f64,
        width_s: f64,
    },
    /// Share of time the channel is occupied (Wi-Fi-like traffic).
    Occupancy(f64),
    /// Sawtooth sweep across the occupied range at this rate.
    Swept {
        rate_hz_per_s: f64,
    },
}

/// One interference source: a scenario `[[interferer]]` or a background emitter.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Emitter {
    pub id: String,
    pub kind: InterfererKind,
    pub band: BandName,
    pub pos: Enu,
    pub eirp_dbm: f64,
    /// Occupied spectrum; for a swept source, the sweep range.
    pub lo_hz: f64,
    pub hi_hz: f64,
    /// Instantaneous bandwidth (equals `hi_hz - lo_hz` unless swept).
    pub inst_bw_hz: f64,
    /// Active windows in seconds; always active when empty.
    pub windows: Vec<(f64, f64)>,
    pub time: TimeShape,
    /// A background emitter (Wi-Fi access point), not a scenario `[[interferer]]`.
    pub background: bool,
}

fn overlap(a_lo: f64, a_hi: f64, b_lo: f64, b_hi: f64) -> f64 {
    (a_hi.min(b_hi) - a_lo.max(b_lo)).max(0.0)
}

impl Emitter {
    pub fn active(&self, t_s: f64) -> bool {
        self.windows.is_empty() || self.windows.iter().any(|&(a, b)| t_s >= a && t_s < b)
    }

    /// Share of time the source radiates while active.
    pub fn duty(&self) -> f64 {
        match self.time {
            TimeShape::Continuous | TimeShape::Swept { .. } => 1.0,
            TimeShape::Pulsed { period_s, width_s } => (width_s / period_s).clamp(0.0, 1.0),
            TimeShape::Occupancy(o) => o.clamp(0.0, 1.0),
        }
    }

    /// Centre of the occupied spectrum (of the sweep range when swept).
    pub fn center_hz(&self) -> f64 {
        (self.lo_hz + self.hi_hz) / 2.0
    }

    /// Instantaneous centre frequency at `t_s`.
    pub fn center_at(&self, t_s: f64) -> f64 {
        match self.time {
            TimeShape::Swept { rate_hz_per_s } => {
                let span = self.hi_hz - self.lo_hz;
                let start = self
                    .windows
                    .iter()
                    .find(|&&(a, b)| t_s >= a && t_s < b)
                    .map_or(0.0, |w| w.0);
                self.lo_hz + ((t_s - start) * rate_hz_per_s).rem_euclid(span.max(1.0))
            }
            _ => self.center_hz(),
        }
    }

    /// Time-averaged share of the radiated power that falls inside `[lo, hi]` Hz.
    pub fn band_fraction(&self, lo: f64, hi: f64) -> f64 {
        let span = (self.hi_hz - self.lo_hz).max(1.0);
        overlap(self.lo_hz, self.hi_hz, lo, hi) / span * self.duty()
    }

    /// Spectral quality factor Q for the effective-C/N0 relation.
    pub fn gnss_q(&self) -> f64 {
        if self.kind == InterfererKind::Narrowband {
            1.0
        } else {
            2.0
        }
    }
}

/// The receiver an interference source acts on.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Victim {
    /// The channel (fixed link) or the whole hop set (hopping link).
    pub lo_hz: f64,
    pub hi_hz: f64,
    /// Receiver channel bandwidth (one hop channel when hopping).
    pub bw_hz: f64,
    pub hopping: bool,
    /// Airtime of one packet (s).
    pub airtime_s: f64,
}

/// Result of [`hit`]: which share of packets the source reaches, and how strong
/// it is inside the receiver channel when it does.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Hit {
    /// Share of packets (or of the packet's subcarriers) reached, 0..=1.
    pub share: f64,
    /// In-channel interference power when reached, as a fraction of the source's
    /// total received power. May exceed 1 for a narrow source on a multi-carrier
    /// channel, where it is the power-density equivalent (see `MODELS.md`).
    pub power_frac: f64,
}

const MISS: Hit = Hit {
    share: 0.0,
    power_frac: 0.0,
};

/// How source `e` reaches receiver `v`. Pure geometry in frequency and time.
pub fn hit(e: &Emitter, v: &Victim) -> Hit {
    let b = v.bw_hz.max(1.0);
    let vspan = (v.hi_hz - v.lo_hz).max(1.0);
    if let TimeShape::Swept { rate_hz_per_s } = e.time {
        let ib = e.inst_bw_hz.max(1.0);
        let sweep_span = (e.hi_hz - e.lo_hz).max(1.0);
        let reach_hz = overlap(e.lo_hz - ib / 2.0, e.hi_hz + ib / 2.0, v.lo_hz, v.hi_hz);
        let reach = if v.hopping {
            (reach_hz / vspan).min(1.0)
        } else if reach_hz > 0.0 {
            1.0
        } else {
            0.0
        };
        if reach <= 0.0 {
            return MISS;
        }
        let period = sweep_span / rate_hz_per_s;
        let dwell = ((b + ib) / rate_hz_per_s).min(period);
        let time_share = ((dwell + v.airtime_s) / period).min(1.0);
        // Mean in-channel power over a packet that the sweep crosses.
        let avg = if period <= v.airtime_s {
            dwell / period
        } else {
            (dwell / v.airtime_s.max(1e-9)).min(1.0)
        };
        return Hit {
            share: reach * time_share,
            power_frac: (b / ib).min(1.0) * avg,
        };
    }

    let ebw = (e.hi_hz - e.lo_hz).max(1.0);
    let time_share = match e.time {
        TimeShape::Pulsed { period_s, width_s } => ((width_s + v.airtime_s) / period_s).min(1.0),
        TimeShape::Occupancy(o) => o.clamp(0.0, 1.0),
        _ => 1.0,
    };
    if v.hopping {
        // Share of hop channels whose passband touches the source.
        let hz = overlap(e.lo_hz - b / 2.0, e.hi_hz + b / 2.0, v.lo_hz, v.hi_hz);
        if hz <= 0.0 {
            return MISS;
        }
        return Hit {
            share: (hz / vspan).min(1.0) * time_share,
            power_frac: (b / ebw).min(1.0),
        };
    }
    let ov = overlap(e.lo_hz, e.hi_hz, v.lo_hz, v.hi_hz);
    if ov <= 0.0 {
        return MISS;
    }
    if e.kind == InterfererKind::Narrowband && b >= MULTICARRIER_MIN_BW_HZ {
        // Multi-carrier channel: only the overlapped subcarriers are affected, at the
        // local power density.
        let width = ov.max(b * MIN_SUBCARRIER_SHARE).min(b);
        return Hit {
            share: width / b * time_share,
            power_frac: (ov / ebw) * (b / width),
        };
    }
    Hit {
        share: time_share,
        power_frac: ov / ebw,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn em(kind: InterfererKind, lo: f64, hi: f64, time: TimeShape) -> Emitter {
        Emitter {
            id: "x".into(),
            kind,
            band: BandName::Ism2400,
            pos: [0.0; 3],
            eirp_dbm: 0.0,
            lo_hz: lo,
            hi_hz: hi,
            inst_bw_hz: if matches!(time, TimeShape::Swept { .. }) {
                1e6
            } else {
                hi - lo
            },
            windows: vec![],
            time,
            background: false,
        }
    }
    const FIXED: Victim = Victim {
        lo_hz: 2440e6,
        hi_hz: 2450e6,
        bw_hz: 10e6,
        hopping: false,
        airtime_s: 1e-3,
    };
    const HOP: Victim = Victim {
        lo_hz: 2400e6,
        hi_hz: 2480e6,
        bw_hz: 1e6,
        hopping: true,
        airtime_s: 2e-3,
    };

    #[test]
    fn wideband_noise_reaches_every_packet_with_its_in_band_power() {
        let e = em(
            InterfererKind::WidebandNoise,
            2400e6,
            2480e6,
            TimeShape::Continuous,
        );
        let h = hit(&e, &FIXED);
        assert_eq!(h.share, 1.0);
        assert!((h.power_frac - 10.0 / 80.0).abs() < 1e-12);
        let h = hit(&e, &HOP);
        assert!((h.share - 1.0).abs() < 1e-12 && (h.power_frac - 1.0 / 80.0).abs() < 1e-12);
    }

    #[test]
    fn narrowband_reaches_only_overlapped_channels_or_subcarriers() {
        let e = em(
            InterfererKind::Narrowband,
            2444e6,
            2446e6,
            TimeShape::Continuous,
        );
        let h = hit(&e, &FIXED);
        assert!((h.share - 0.2).abs() < 1e-12, "2 of 10 MHz of subcarriers");
        assert!((h.power_frac - 5.0).abs() < 1e-12, "density equivalent");
        let h = hit(&e, &HOP);
        assert!(
            (h.share - 3.0 / 80.0).abs() < 1e-12,
            "(2 + 1) MHz of an 80 MHz hop set"
        );
        assert!((h.power_frac - 0.5).abs() < 1e-12);
        // Outside the channel: no effect.
        let e = em(
            InterfererKind::Narrowband,
            2460e6,
            2461e6,
            TimeShape::Continuous,
        );
        assert_eq!(hit(&e, &FIXED).share, 0.0);
    }

    #[test]
    fn pulsed_and_wifi_scale_with_duty_and_occupancy() {
        let p = TimeShape::Pulsed {
            period_s: 0.02,
            width_s: 0.004,
        };
        let e = em(InterfererKind::Pulsed, 2400e6, 2480e6, p);
        assert!((e.duty() - 0.2).abs() < 1e-12);
        assert!(
            (hit(&e, &FIXED).share - 0.25).abs() < 1e-12,
            "(4 + 1) / 20 ms"
        );
        let e = em(
            InterfererKind::CoChannelWifi,
            2435e6,
            2455e6,
            TimeShape::Occupancy(0.4),
        );
        let h = hit(&e, &FIXED);
        assert!((h.share - 0.4).abs() < 1e-12 && (h.power_frac - 0.5).abs() < 1e-12);
    }

    #[test]
    fn swept_scales_with_dwell() {
        // 40 MHz range at 400 MHz/s: one pass per 0.1 s; (10 + 1) MHz takes 27.5 ms.
        let e = em(
            InterfererKind::Swept,
            2425e6,
            2465e6,
            TimeShape::Swept {
                rate_hz_per_s: 400e6,
            },
        );
        let h = hit(&e, &FIXED);
        assert!((h.share - 0.285).abs() < 1e-9, "{h:?}");
        assert!((h.power_frac - 1.0).abs() < 1e-12);
        assert!((e.center_at(0.05) - 2445e6).abs() < 1.0);
        // A sweep range that misses the channel has no effect.
        let e = em(
            InterfererKind::Swept,
            2460e6,
            2480e6,
            TimeShape::Swept {
                rate_hz_per_s: 400e6,
            },
        );
        assert_eq!(hit(&e, &FIXED).share, 0.0);
    }
}
