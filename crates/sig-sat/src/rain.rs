//! Rain attenuation: ITU-R P.838-3 specific attenuation and the ITU-R P.618 slant-path
//! method (section 2.2.1.1) for a caller-supplied rain rate and rain height.

use crate::SatError;
use serde::{Deserialize, Serialize};

/// P.838-3 coefficients at one frequency.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct P838 {
    pub k_h: f64,
    pub alpha_h: f64,
    pub k_v: f64,
    pub alpha_v: f64,
}

// ITU-R P.838-3 Tables 1 to 4: (a_j, b_j, c_j), then m and c.
const KH: ([(f64, f64, f64); 4], f64, f64) = (
    [
        (-5.33980, -0.10008, 1.13098),
        (-0.35351, 1.26970, 0.45400),
        (-0.23789, 0.86036, 0.15354),
        (-0.94158, 0.64552, 0.16817),
    ],
    -0.18961,
    0.71147,
);
const KV: ([(f64, f64, f64); 4], f64, f64) = (
    [
        (-3.80595, 0.56934, 0.81061),
        (-3.44965, -0.22911, 0.51059),
        (-0.39902, 0.73042, 0.11899),
        (0.50167, 1.07319, 0.27195),
    ],
    -0.16398,
    0.63297,
);
const AH: ([(f64, f64, f64); 5], f64, f64) = (
    [
        (-0.14318, 1.82442, -0.55187),
        (0.29591, 0.77564, 0.19822),
        (0.32177, 0.63773, 0.13164),
        (-5.37610, -0.96230, 1.47828),
        (16.1721, -3.29980, 3.43990),
    ],
    0.67849,
    -1.95537,
);
const AV: ([(f64, f64, f64); 5], f64, f64) = (
    [
        (-0.07771, 2.33840, -0.76284),
        (0.56727, 0.95545, 0.54039),
        (-0.20238, 1.14520, 0.26809),
        (-48.2991, 0.791669, 0.116226),
        (48.5833, 0.791459, 0.116479),
    ],
    -0.053739,
    0.83433,
);

fn gauss_sum(terms: &[(f64, f64, f64)], m: f64, c: f64, lf: f64) -> f64 {
    terms
        .iter()
        .map(|&(a, b, cj)| a * (-((lf - b) / cj).powi(2)).exp())
        .sum::<f64>()
        + m * lf
        + c
}

/// P.838-3 `k` and `alpha` for horizontal and vertical polarisation. Valid 1 to 1000 GHz.
pub fn p838_coefficients(freq_hz: f64) -> Result<P838, SatError> {
    let f = freq_hz / 1e9;
    if !(1.0..=1000.0).contains(&f) {
        return Err(SatError::Invalid("P.838 is valid from 1 to 1000 GHz"));
    }
    let lf = f.log10();
    Ok(P838 {
        k_h: 10f64.powf(gauss_sum(&KH.0, KH.1, KH.2, lf)),
        alpha_h: gauss_sum(&AH.0, AH.1, AH.2, lf),
        k_v: 10f64.powf(gauss_sum(&KV.0, KV.1, KV.2, lf)),
        alpha_v: gauss_sum(&AV.0, AV.1, AV.2, lf),
    })
}

/// Polarisation of the wave.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Polarization {
    Horizontal,
    Vertical,
    Circular,
    /// Linear, tilted by this many degrees from horizontal.
    Tilt(f64),
}

impl Polarization {
    fn tilt_deg(self) -> f64 {
        match self {
            Self::Horizontal => 0.0,
            Self::Vertical => 90.0,
            Self::Circular => 45.0,
            Self::Tilt(t) => t,
        }
    }
}

/// Specific attenuation `gamma = k R^alpha` in dB/km (P.838-3 equations 1, 4 and 5).
pub fn specific_attenuation_db_km(
    freq_hz: f64,
    rain_mm_h: f64,
    el_deg: f64,
    pol: Polarization,
) -> Result<f64, SatError> {
    if rain_mm_h <= 0.0 {
        return Ok(0.0);
    }
    let c = p838_coefficients(freq_hz)?;
    let ce2 = el_deg.to_radians().cos().powi(2);
    let c2t = (2.0 * pol.tilt_deg()).to_radians().cos();
    let k = (c.k_h + c.k_v + (c.k_h - c.k_v) * ce2 * c2t) / 2.0;
    let a = (c.k_h * c.alpha_h
        + c.k_v * c.alpha_v
        + (c.k_h * c.alpha_h - c.k_v * c.alpha_v) * ce2 * c2t)
        / (2.0 * k);
    Ok(k * rain_mm_h.powf(a))
}

/// Rain-rate zones of the old ITU-R P.837-1 climate table: rain rate (mm/h) exceeded for
/// 0.01 % of an average year. A coarse, documented stand-in for the digital maps of
/// current P.837 versions: prefer a locally measured R0.01 when one is known.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum RainZone {
    A,
    B,
    C,
    D,
    E,
    F,
    G,
    H,
    J,
    K,
    L,
    M,
    N,
    P,
    Q,
}

impl RainZone {
    /// R0.01 in mm/h.
    #[must_use]
    pub fn r001_mm_h(self) -> f64 {
        match self {
            Self::A => 8.0,
            Self::B => 12.0,
            Self::C => 15.0,
            Self::D => 19.0,
            Self::E => 22.0,
            Self::F => 28.0,
            Self::G => 30.0,
            Self::H => 32.0,
            Self::J => 35.0,
            Self::K => 42.0,
            Self::L => 60.0,
            Self::M => 63.0,
            Self::N => 95.0,
            Self::P => 145.0,
            Self::Q => 115.0,
        }
    }
}

/// Mean rain height above mean sea level, m, from latitude only: the closed-form of
/// ITU-R P.839-2 (1999), `h_R = h_0 + 360 m`. Current P.839 uses a digital map of `h_0`;
/// this is a simple documented fallback (errors of several hundred metres are possible).
#[must_use]
pub fn rain_height_simple_m(lat_deg: f64) -> f64 {
    let h0_km = if lat_deg > 23.0 {
        5.0 - 0.075 * (lat_deg - 23.0)
    } else if lat_deg >= -21.0 {
        5.0
    } else if lat_deg >= -71.0 {
        5.0 + 0.1 * (lat_deg + 21.0)
    } else {
        0.0
    };
    (h0_km.max(0.0) + 0.36) * 1000.0
}

/// Geometry and climate of a slant path for the P.618 rain method.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RainPath {
    pub freq_hz: f64,
    /// Elevation angle, degrees (the method here is for 5 degrees and above).
    pub el_deg: f64,
    pub site_lat_deg: f64,
    /// Site height above mean sea level, m.
    pub site_alt_m: f64,
    /// Rain height above mean sea level, m (see [`rain_height_simple_m`]).
    pub rain_height_m: f64,
    /// Point rain rate exceeded for 0.01 % of an average year, mm/h.
    pub r001_mm_h: f64,
    pub polarization: Polarization,
}

/// Rain attenuation (dB) exceeded for `p_percent` of an average year (0.001 to 5 %).
///
/// ITU-R P.618-13 section 2.2.1.1, steps 1 to 10: slant path below the rain height,
/// horizontal and vertical reduction factors, effective path length, attenuation at
/// 0.01 % and scaling to other percentages. The rain rate and rain height are inputs
/// (the Recommendation takes them from the P.837 and P.839 maps). Valid up to 55 GHz.
pub fn rain_attenuation_db(path: &RainPath, p_percent: f64) -> Result<f64, SatError> {
    if !(0.001..=5.0).contains(&p_percent) {
        return Err(SatError::Invalid("p_percent must be within 0.001 to 5"));
    }
    if !(5.0..=90.0).contains(&path.el_deg) {
        return Err(SatError::Invalid(
            "elevation must be within 5 to 90 degrees",
        ));
    }
    let f = path.freq_hz / 1e9;
    let dh = (path.rain_height_m - path.site_alt_m) / 1000.0;
    if dh <= 0.0 || path.r001_mm_h <= 0.0 {
        return Ok(0.0);
    }
    let th = path.el_deg.to_radians();
    let ls = dh / th.sin();
    let lg = ls * th.cos();
    let gamma =
        specific_attenuation_db_km(path.freq_hz, path.r001_mm_h, path.el_deg, path.polarization)?;
    let r001 = 1.0 / (1.0 + 0.78 * (lg * gamma / f).sqrt() - 0.38 * (1.0 - (-2.0 * lg).exp()));
    let zeta = dh.atan2(lg * r001);
    let lr = if zeta > th {
        lg * r001 / th.cos()
    } else {
        dh / th.sin()
    };
    let lat = path.site_lat_deg.abs();
    let chi = if lat < 36.0 { 36.0 - lat } else { 0.0 };
    let v001 = 1.0
        / (1.0
            + th.sin().sqrt()
                * (31.0 * (1.0 - (-(path.el_deg / (1.0 + chi))).exp()) * (lr * gamma).sqrt()
                    / (f * f)
                    - 0.45));
    let a001 = gamma * lr * v001;
    if a001 <= 0.0 {
        return Ok(0.0);
    }
    let beta = if p_percent >= 1.0 || lat >= 36.0 {
        0.0
    } else if path.el_deg >= 25.0 {
        -0.005 * (lat - 36.0)
    } else {
        -0.005 * (lat - 36.0) + 1.8 - 4.25 * th.sin()
    };
    let exponent =
        -(0.655 + 0.033 * p_percent.ln() - 0.045 * a001.ln() - beta * (1.0 - p_percent) * th.sin());
    Ok(a001 * (p_percent / 0.01).powf(exponent))
}
