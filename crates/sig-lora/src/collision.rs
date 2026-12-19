//! Collisions between LoRa packets at one receiver: time overlap that accounts for
//! the preamble, same-SF capture and imperfect orthogonality between spreading factors.
//!
//! Sources:
//! - C. Goursaud and J.-M. Gorce, "Dedicated networks for IoT: PHY/MAC state of the
//!   art and challenges", EAI Endorsed Transactions on Internet of Things, 2015,
//!   Table of co-channel rejection (the 6 dB same-SF capture threshold and the
//!   inter-SF thresholds).
//! - M. Bor, U. Roedig, T. Voigt and J. Alonso, "Do LoRa Low-Power Wide-Area Networks
//!   Scale?", MSWiM 2016 (a receiver needs about 5 clean preamble symbols to lock, so
//!   interference that ends before the last 5 preamble symbols is harmless).

use crate::LoraError;
use serde::{Deserialize, Serialize};

/// How packets with different spreading factors interfere.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum InterSfModel {
    /// Different spreading factors never interfere; same SF needs 6 dB.
    Orthogonal,
    /// Goursaud and Gorce 2015 co-channel rejection matrix.
    Goursaud2015,
}

/// Signal-to-interference thresholds from Goursaud and Gorce 2015, dB. Row is the
/// wanted packet's SF (7 to 12), column the interferer's SF (7 to 12). The wanted
/// packet survives when its power exceeds the interferer's by at least this much.
/// Checked against the copy in the ns-3 `lorawan` module's interference helper.
pub const GOURSAUD_2015_SIR_DB: [[f64; 6]; 6] = [
    [6.0, -16.0, -18.0, -19.0, -19.0, -20.0],
    [-24.0, 6.0, -20.0, -22.0, -22.0, -22.0],
    [-27.0, -27.0, 6.0, -23.0, -25.0, -25.0],
    [-30.0, -30.0, -30.0, 6.0, -26.0, -28.0],
    [-33.0, -33.0, -33.0, -33.0, 6.0, -29.0],
    [-36.0, -36.0, -36.0, -36.0, -36.0, 6.0],
];

/// Same-SF capture threshold, dB (Goursaud and Gorce 2015; Semtech quotes the same
/// 6 dB co-channel rejection).
pub const SAME_SF_CAPTURE_DB: f64 = 6.0;

/// Required signal-to-interference ratio, dB, for a wanted packet of `wanted_sf`
/// against interference of `interferer_sf`. `f64::NEG_INFINITY` means no interference.
///
/// The paper covers SF7 to SF12. SF5 and SF6 use the SF7 row or column, which is an
/// extrapolation.
///
/// # Errors
/// When a spreading factor is outside 5 to 12.
pub fn sir_threshold_db(
    model: InterSfModel,
    wanted_sf: u8,
    interferer_sf: u8,
) -> Result<f64, LoraError> {
    for sf in [wanted_sf, interferer_sf] {
        if !(5..=12).contains(&sf) {
            return Err(LoraError::SpreadingFactor(sf));
        }
    }
    if wanted_sf == interferer_sf {
        return Ok(SAME_SF_CAPTURE_DB);
    }
    Ok(match model {
        InterSfModel::Orthogonal => f64::NEG_INFINITY,
        InterSfModel::Goursaud2015 => {
            let row = usize::from(wanted_sf.max(7) - 7);
            let col = usize::from(interferer_sf.max(7) - 7);
            if row == col {
                // SF5 against SF6 or SF7 after clamping: use the weakest isolation in
                // the SF7 row rather than the same-SF threshold.
                -16.0
            } else {
                GOURSAUD_2015_SIR_DB
                    .get(row)
                    .and_then(|r| r.get(col))
                    .copied()
                    .unwrap_or(f64::NEG_INFINITY)
            }
        }
    })
}

/// One packet as seen at the receiver.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Reception {
    /// Arrival time of the first preamble symbol, s.
    pub start_s: f64,
    /// Time on air, s.
    pub airtime_s: f64,
    /// Symbol time, s.
    pub symbol_time_s: f64,
    /// Programmed preamble length, symbols.
    pub preamble_symbols: u16,
    /// Spreading factor.
    pub sf: u8,
    /// Received power, dBm.
    pub rx_power_dbm: f64,
    /// Channel index. Packets on different channels never collide.
    pub channel: u32,
}

impl Reception {
    /// End of the packet, s.
    #[must_use]
    pub fn end_s(&self) -> f64 {
        self.start_s + self.airtime_s
    }
}

/// What happens when packets overlap.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum CollisionRule {
    /// Textbook pure ALOHA: any time overlap with a packet of the same SF on the same
    /// channel destroys the packet, whatever the powers. Different SFs are orthogonal.
    Destructive,
    /// Preamble-aware overlap plus power capture.
    Capture {
        /// Inter-SF model.
        inter_sf: InterSfModel,
        /// Clean preamble symbols the receiver needs to lock (5 in Bor et al. 2016).
        lock_symbols: u16,
    },
}

impl CollisionRule {
    /// The default realistic rule: Goursaud matrix and a 5-symbol lock.
    #[must_use]
    pub fn realistic() -> Self {
        Self::Capture {
            inter_sf: InterSfModel::Goursaud2015,
            lock_symbols: 5,
        }
    }
}

/// Whether two packets overlap in time at all (same channel assumed).
#[must_use]
pub fn overlaps(a: &Reception, b: &Reception) -> bool {
    a.start_s < b.end_s() && b.start_s < a.end_s()
}

/// Start of the part of `wanted` that must stay clean: the last `lock_symbols`
/// preamble symbols onward (Bor et al. 2016).
#[must_use]
pub fn critical_start_s(wanted: &Reception, lock_symbols: u16) -> f64 {
    let free = f64::from(wanted.preamble_symbols.saturating_sub(lock_symbols));
    wanted.start_s + free * wanted.symbol_time_s
}

/// Whether `interferer` overlaps the critical part of `wanted`.
#[must_use]
pub fn overlaps_critical(wanted: &Reception, interferer: &Reception, lock_symbols: u16) -> bool {
    interferer.start_s < wanted.end_s()
        && interferer.end_s() > critical_start_s(wanted, lock_symbols)
}

/// Whether `wanted` is received despite `interferers` (which must not include
/// `wanted` itself). Noise is handled separately.
///
/// Under [`CollisionRule::Capture`] the powers of all interferers of one spreading
/// factor that overlap the critical part are added, and the wanted power must exceed
/// each per-SF sum by the threshold for that SF pair. Interference is counted at full
/// power however short the overlap, which is slightly pessimistic.
///
/// # Errors
/// When a spreading factor is outside 5 to 12.
pub fn survives(
    wanted: &Reception,
    interferers: &[Reception],
    rule: CollisionRule,
) -> Result<bool, LoraError> {
    match rule {
        CollisionRule::Destructive => Ok(!interferers
            .iter()
            .any(|i| i.channel == wanted.channel && i.sf == wanted.sf && overlaps(wanted, i))),
        CollisionRule::Capture {
            inter_sf,
            lock_symbols,
        } => {
            // Index 0 is SF5.
            let mut sum_mw = [0.0f64; 8];
            for i in interferers {
                if i.channel != wanted.channel || !overlaps_critical(wanted, i, lock_symbols) {
                    continue;
                }
                if !(5..=12).contains(&i.sf) {
                    return Err(LoraError::SpreadingFactor(i.sf));
                }
                if let Some(slot) = sum_mw.get_mut(usize::from(i.sf - 5)) {
                    *slot += 10f64.powf(i.rx_power_dbm / 10.0);
                }
            }
            for (k, mw) in sum_mw.iter().enumerate() {
                if *mw <= 0.0 {
                    continue;
                }
                let sf_i = 5 + k as u8;
                let need = sir_threshold_db(inter_sf, wanted.sf, sf_i)?;
                let sir = wanted.rx_power_dbm - 10.0 * mw.log10();
                if sir < need {
                    return Ok(false);
                }
            }
            Ok(true)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::LoraParams;

    fn rx(start: f64, sf: u8, p: f64) -> Reception {
        let a = LoraParams::lorawan_uplink(sf, 125e3).airtime(20).unwrap();
        Reception {
            start_s: start,
            airtime_s: a.total_s,
            symbol_time_s: a.symbol_time_s,
            preamble_symbols: 8,
            sf,
            rx_power_dbm: p,
            channel: 0,
        }
    }

    /// Spot values from the Goursaud and Gorce table.
    #[test]
    fn matrix_values() {
        let m = InterSfModel::Goursaud2015;
        assert_eq!(sir_threshold_db(m, 7, 7).unwrap(), 6.0);
        assert_eq!(sir_threshold_db(m, 7, 8).unwrap(), -16.0);
        assert_eq!(sir_threshold_db(m, 12, 7).unwrap(), -36.0);
        assert_eq!(sir_threshold_db(m, 10, 12).unwrap(), -28.0);
        assert_eq!(sir_threshold_db(m, 9, 11).unwrap(), -25.0);
        assert_eq!(
            sir_threshold_db(InterSfModel::Orthogonal, 7, 9).unwrap(),
            f64::NEG_INFINITY
        );
        assert_eq!(sir_threshold_db(m, 5, 6).unwrap(), -16.0);
        assert!(sir_threshold_db(m, 4, 7).is_err());
    }

    #[test]
    fn same_sf_capture_needs_6_db() {
        let rule = CollisionRule::realistic();
        let w = rx(0.0, 9, -100.0);
        assert!(survives(&w, &[rx(0.05, 9, -106.5)], rule).unwrap());
        assert!(!survives(&w, &[rx(0.05, 9, -105.0)], rule).unwrap());
        // Two interferers each 8 dB down add to 5 dB down: lost.
        assert!(survives(&w, &[rx(0.05, 9, -108.0)], rule).unwrap());
        assert!(!survives(&w, &[rx(0.05, 9, -108.0), rx(0.06, 9, -108.0)], rule).unwrap());
        // Destructive rule ignores power.
        assert!(!survives(&w, &[rx(0.05, 9, -140.0)], CollisionRule::Destructive).unwrap());
    }

    #[test]
    fn inter_sf_rejection() {
        let rule = CollisionRule::realistic();
        let w = rx(0.0, 7, -110.0);
        // SF7 wanted against SF9: survives down to -18 dB SIR.
        assert!(survives(&w, &[rx(0.0, 9, -93.0)], rule).unwrap());
        assert!(!survives(&w, &[rx(0.0, 9, -91.0)], rule).unwrap());
        // Orthogonal model never loses to another SF.
        let orth = CollisionRule::Capture {
            inter_sf: InterSfModel::Orthogonal,
            lock_symbols: 5,
        };
        assert!(survives(&w, &[rx(0.0, 9, -50.0)], orth).unwrap());
        // Another channel never collides.
        let mut other = rx(0.0, 7, -50.0);
        other.channel = 3;
        assert!(survives(&w, &[other], rule).unwrap());
    }

    /// SF9 at 125 kHz has 4.096 ms symbols; with 8 preamble symbols and a 5-symbol
    /// lock the first 3 symbols (12.288 ms) may be hit without loss.
    #[test]
    fn preamble_rule() {
        let rule = CollisionRule::realistic();
        let w = rx(1.0, 9, -110.0);
        assert!((critical_start_s(&w, 5) - 1.012_288).abs() < 1e-9);
        let mut early = rx(0.0, 9, -90.0);
        early.airtime_s = 1.010; // ends 10 ms into the wanted preamble
        assert!(overlaps(&w, &early));
        assert!(survives(&w, &[early], rule).unwrap());
        early.airtime_s = 1.020; // ends inside the last 5 preamble symbols
        assert!(!survives(&w, &[early], rule).unwrap());
        // Destructive rule counts any overlap.
        early.airtime_s = 1.010;
        assert!(!survives(&w, &[early], CollisionRule::Destructive).unwrap());
        // A strong packet arriving after the wanted one ended does nothing.
        let late = rx(w.end_s() + 0.001, 9, -60.0);
        assert!(survives(&w, &[late], rule).unwrap());
    }
}
