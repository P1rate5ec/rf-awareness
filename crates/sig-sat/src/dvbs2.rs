//! DVB-S2 MODCOD table: ETSI EN 302 307-1, Table 13 ("Es/N0 performance at quasi error
//! free PER = 1e-7, AWGN channel", normal FECFRAME of 64 800 bits, ideal demodulation).

use serde::{Deserialize, Serialize};

/// Modulation order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Modulation {
    Qpsk,
    Psk8,
    Apsk16,
    Apsk32,
}

impl Modulation {
    /// Bits per symbol.
    #[must_use]
    pub fn bits(self) -> u32 {
        match self {
            Self::Qpsk => 2,
            Self::Psk8 => 3,
            Self::Apsk16 => 4,
            Self::Apsk32 => 5,
        }
    }
}

/// One row of the table.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct ModCod {
    /// Name as used in the standard and in Blockstream's tools, e.g. "QPSK 3/5".
    pub name: &'static str,
    pub modulation: Modulation,
    /// Spectral efficiency, bits per symbol, normal frame, no pilots (includes the
    /// BBHEADER and PLHEADER overhead as in the standard's table).
    pub efficiency: f64,
    /// Ideal Es/N0 threshold, dB.
    pub esn0_db: f64,
}

macro_rules! mc {
    ($n:literal, $m:ident, $e:literal, $t:literal) => {
        ModCod {
            name: $n,
            modulation: Modulation::$m,
            efficiency: $e,
            esn0_db: $t,
        }
    };
}

/// All 28 MODCODs, QPSK 1/4 to 32APSK 9/10.
pub const MODCODS: [ModCod; 28] = [
    mc!("QPSK 1/4", Qpsk, 0.490243, -2.35),
    mc!("QPSK 1/3", Qpsk, 0.656448, -1.24),
    mc!("QPSK 2/5", Qpsk, 0.789412, -0.30),
    mc!("QPSK 1/2", Qpsk, 0.988858, 1.00),
    mc!("QPSK 3/5", Qpsk, 1.188304, 2.23),
    mc!("QPSK 2/3", Qpsk, 1.322253, 3.10),
    mc!("QPSK 3/4", Qpsk, 1.487473, 4.03),
    mc!("QPSK 4/5", Qpsk, 1.587196, 4.68),
    mc!("QPSK 5/6", Qpsk, 1.654663, 5.18),
    mc!("QPSK 8/9", Qpsk, 1.766451, 6.20),
    mc!("QPSK 9/10", Qpsk, 1.788612, 6.42),
    mc!("8PSK 3/5", Psk8, 1.779991, 5.50),
    mc!("8PSK 2/3", Psk8, 1.980636, 6.62),
    mc!("8PSK 3/4", Psk8, 2.228124, 7.91),
    mc!("8PSK 5/6", Psk8, 2.478562, 9.35),
    mc!("8PSK 8/9", Psk8, 2.646012, 10.69),
    mc!("8PSK 9/10", Psk8, 2.679207, 10.98),
    mc!("16APSK 2/3", Apsk16, 2.637201, 8.97),
    mc!("16APSK 3/4", Apsk16, 2.966728, 10.21),
    mc!("16APSK 4/5", Apsk16, 3.165623, 11.03),
    mc!("16APSK 5/6", Apsk16, 3.300184, 11.61),
    mc!("16APSK 8/9", Apsk16, 3.523143, 12.89),
    mc!("16APSK 9/10", Apsk16, 3.567342, 13.13),
    mc!("32APSK 3/4", Apsk32, 3.703295, 12.73),
    mc!("32APSK 4/5", Apsk32, 3.951571, 13.64),
    mc!("32APSK 5/6", Apsk32, 4.119540, 14.28),
    mc!("32APSK 8/9", Apsk32, 4.397854, 15.69),
    mc!("32APSK 9/10", Apsk32, 4.453027, 16.05),
];

impl ModCod {
    /// Spectral efficiency with or without pilot blocks. With pilots a 36-symbol block
    /// follows every 16 slots of 90 symbols (EN 302 307-1 section 5.5.3), so the
    /// PLFRAME grows from `90 (S + 1)` to `90 (S + 1) + 36 floor((S - 1) / 16)` symbols,
    /// `S = 64800 / (90 bits)`.
    #[must_use]
    pub fn efficiency_with(&self, pilots: bool) -> f64 {
        if !pilots {
            return self.efficiency;
        }
        let slots = 64_800 / (90 * self.modulation.bits());
        let plain = f64::from(90 * (slots + 1));
        let piloted = plain + f64::from(36 * ((slots - 1) / 16));
        self.efficiency * plain / piloted
    }

    /// Useful bit rate (BBFRAME payload) at `symbol_rate_baud`, bit/s.
    #[must_use]
    pub fn bit_rate_bps(&self, symbol_rate_baud: f64, pilots: bool) -> f64 {
        symbol_rate_baud * self.efficiency_with(pilots)
    }
}

/// A MODCOD that closes at the given Es/N0.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct ModCodResult {
    pub modcod: ModCod,
    /// Es/N0 minus threshold minus implementation margin, dB.
    pub margin_db: f64,
    pub bit_rate_bps: f64,
}

/// Find a MODCOD by name, ignoring case and spaces ("qpsk3/5" matches "QPSK 3/5").
#[must_use]
pub fn find_modcod(name: &str) -> Option<ModCod> {
    let norm = |s: &str| {
        s.chars()
            .filter(|c| !c.is_whitespace())
            .collect::<String>()
            .to_lowercase()
    };
    let want = norm(name);
    MODCODS.iter().copied().find(|m| norm(m.name) == want)
}

/// MODCODs that close at `esn0_db`, ordered by rising bit rate. `implementation_margin_db`
/// is subtracted from the available Es/N0 first (the table is for an ideal demodulator;
/// 0.5 to 1.5 dB is common for consumer hardware).
#[must_use]
pub fn closing_modcods(
    esn0_db: f64,
    symbol_rate_baud: f64,
    pilots: bool,
    implementation_margin_db: f64,
) -> Vec<ModCodResult> {
    let mut v: Vec<ModCodResult> = MODCODS
        .iter()
        .filter_map(|m| {
            let margin = esn0_db - implementation_margin_db - m.esn0_db;
            (margin >= 0.0).then(|| ModCodResult {
                modcod: *m,
                margin_db: margin,
                bit_rate_bps: m.bit_rate_bps(symbol_rate_baud, pilots),
            })
        })
        .collect();
    v.sort_by(|a, b| a.bit_rate_bps.total_cmp(&b.bit_rate_bps));
    v
}
