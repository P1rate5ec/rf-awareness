//! Rust port of the NTIA/ITS Longley-Rice Irregular Terrain Model (ITM), version 1.4.
//!
//! ITM predicts terrestrial basic transmission loss between 20 MHz and 20 GHz for
//! paths of roughly 1 km to 2000 km, from free-space loss, two-ray line-of-sight
//! theory, knife-edge and smooth-earth diffraction, troposcatter, and empirical
//! variability in time, location and situation.
//!
//! Two layers:
//!
//! * [`reference`]: a line-by-line port of the C++ (`ITM_P2P_TLS`, `ITM_P2P_CR`,
//!   `ITM_AREA_TLS`, `ITM_AREA_CR`, their `_Ex` variants and every helper), with the
//!   reference's names in snake case, units (MHz, metres, percent) and integer enums.
//! * [`p2p`] and [`area`]: wrappers in this workspace's conventions (Hz, typed enums).
//!
//! This is a receiver-side prediction model only: it computes path loss numbers. See
//! `MODELS.md` for sources, validity range and validation, and `NOTICE` for the NTIA
//! licence terms and the statement of changes.

mod complex;
pub mod reference;
mod types;

pub use complex::Complex;
pub use types::{
    Climate, ErrorCode, IntermediateValues, ItmError, ItmOutput, ModeOfVariability, Polarization,
    PropagationMode, SitingCriteria, Warnings, raw,
};

/// How the statistical variability of the prediction is specified.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "snake_case"))]
pub enum Variability {
    /// Time / location / situation percentages, each strictly between 0 and 100. The
    /// loss returned is not exceeded for that percentage of time, locations and
    /// situations.
    Tls {
        /// Time percentage.
        time_pct: f64,
        /// Location percentage.
        location_pct: f64,
        /// Situation percentage.
        situation_pct: f64,
    },
    /// Confidence / reliability percentages, each strictly between 0 and 100. The
    /// reference maps this to time = reliability, location = 50, situation = confidence.
    Cr {
        /// Confidence percentage.
        confidence_pct: f64,
        /// Reliability percentage.
        reliability_pct: f64,
    },
}

impl Default for Variability {
    /// Median: time 50 %, location 50 %, situation 50 %.
    fn default() -> Self {
        Self::Tls {
            time_pct: 50.0,
            location_pct: 50.0,
            situation_pct: 50.0,
        }
    }
}

/// Inputs shared by point-to-point and area predictions.
///
/// Defaults set by [`CommonParams::new`] (also used when a field is missing in serde
/// input):
///
/// | Field | Default |
/// |---|---|
/// | `climate` | [`Climate::ContinentalTemperate`] |
/// | `n_0` | 301 N-units |
/// | `polarization` | [`Polarization::Vertical`] |
/// | `epsilon` | 15 (average ground) |
/// | `sigma` | 0.005 S/m (average ground) |
/// | `mode_of_variability` | [`ModeOfVariability::Broadcast`] |
/// | `eliminate_location_variability` | `false` (reference `mdvar` + 10 when `true`) |
/// | `eliminate_situation_variability` | `false` (reference `mdvar` + 20 when `true`) |
/// | `variability` | time 50 %, location 50 %, situation 50 % |
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct CommonParams {
    /// Structural height of the transmitter above ground, m (0.5 to 3000).
    pub h_tx_m: f64,
    /// Structural height of the receiver above ground, m (0.5 to 3000).
    pub h_rx_m: f64,
    /// Frequency, Hz (20 MHz to 20 GHz).
    pub frequency_hz: f64,
    /// Radio climate.
    #[cfg_attr(feature = "serde", serde(default = "default_climate"))]
    pub climate: Climate,
    /// Minimum monthly mean surface refractivity reduced to sea level, N-units
    /// (250 to 400).
    #[cfg_attr(feature = "serde", serde(default = "default_n_0"))]
    pub n_0: f64,
    /// Polarization.
    #[cfg_attr(feature = "serde", serde(default = "default_polarization"))]
    pub polarization: Polarization,
    /// Relative permittivity of the ground (at least 1).
    #[cfg_attr(feature = "serde", serde(default = "default_epsilon"))]
    pub epsilon: f64,
    /// Ground conductivity, S/m (greater than 0).
    #[cfg_attr(feature = "serde", serde(default = "default_sigma"))]
    pub sigma: f64,
    /// Mode of variability.
    #[cfg_attr(feature = "serde", serde(default = "default_mode_of_variability"))]
    pub mode_of_variability: ModeOfVariability,
    /// Eliminate location variability (reference `mdvar` + 10). Appropriate when the
    /// path is one specific, known path.
    #[cfg_attr(feature = "serde", serde(default))]
    pub eliminate_location_variability: bool,
    /// Eliminate direct situation variability (reference `mdvar` + 20).
    #[cfg_attr(feature = "serde", serde(default))]
    pub eliminate_situation_variability: bool,
    /// Variability percentages.
    #[cfg_attr(feature = "serde", serde(default))]
    pub variability: Variability,
}

#[cfg(feature = "serde")]
const fn default_climate() -> Climate {
    Climate::ContinentalTemperate
}
#[cfg(feature = "serde")]
const fn default_n_0() -> f64 {
    301.0
}
#[cfg(feature = "serde")]
const fn default_polarization() -> Polarization {
    Polarization::Vertical
}
#[cfg(feature = "serde")]
const fn default_epsilon() -> f64 {
    15.0
}
#[cfg(feature = "serde")]
const fn default_sigma() -> f64 {
    0.005
}
#[cfg(feature = "serde")]
const fn default_mode_of_variability() -> ModeOfVariability {
    ModeOfVariability::Broadcast
}

impl CommonParams {
    /// Terminal heights and frequency, with every other field at its documented default.
    #[must_use]
    pub const fn new(h_tx_m: f64, h_rx_m: f64, frequency_hz: f64) -> Self {
        Self {
            h_tx_m,
            h_rx_m,
            frequency_hz,
            climate: Climate::ContinentalTemperate,
            n_0: 301.0,
            polarization: Polarization::Vertical,
            epsilon: 15.0,
            sigma: 0.005,
            mode_of_variability: ModeOfVariability::Broadcast,
            eliminate_location_variability: false,
            eliminate_situation_variability: false,
            variability: Variability::Tls {
                time_pct: 50.0,
                location_pct: 50.0,
                situation_pct: 50.0,
            },
        }
    }

    /// The reference's integer `mdvar`: mode, +10 and +20 modifiers.
    #[must_use]
    pub const fn mdvar(&self) -> i32 {
        let mut mdvar = self.mode_of_variability as i32;
        if self.eliminate_location_variability {
            mdvar += 10;
        }
        if self.eliminate_situation_variability {
            mdvar += 20;
        }
        mdvar
    }
}

/// Parameters of a point-to-point prediction. See [`CommonParams`] for the defaults.
pub type P2pParams = CommonParams;

/// Parameters of an area-mode prediction.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AreaParams {
    /// Common inputs.
    pub common: CommonParams,
    /// Path distance, m (greater than 0).
    pub distance_m: f64,
    /// Terrain irregularity parameter delta-h, m (0 or more; 90 is "average" terrain).
    pub delta_h_m: f64,
    /// Siting criteria of the transmitter.
    pub tx_siting: SitingCriteria,
    /// Siting criteria of the receiver.
    pub rx_siting: SitingCriteria,
}

/// Result of a prediction.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ItmResult {
    /// Basic transmission loss, dB (positive).
    pub loss_db: f64,
    /// Free-space basic transmission loss over the same distance, dB.
    pub free_space_loss_db: f64,
    /// Reference (median) attenuation relative to free space before variability, dB.
    pub reference_attenuation_db: f64,
    /// Mode of propagation that produced the reference attenuation.
    pub mode: PropagationMode,
    /// Warning flags. A result with warnings is usable but is outside the range in
    /// which the model is well supported.
    pub warnings: Warnings,
    /// All intermediate values of the reference's `_Ex` functions.
    pub intermediate: IntermediateValues,
}

impl From<ItmOutput> for ItmResult {
    fn from(out: ItmOutput) -> Self {
        Self {
            loss_db: out.a_db,
            free_space_loss_db: out.inter_values.a_fs_db,
            reference_attenuation_db: out.inter_values.a_ref_db,
            mode: out.inter_values.mode,
            warnings: out.warnings,
            intermediate: out.inter_values,
        }
    }
}

/// Point-to-point prediction over a terrain profile.
///
/// `profile_heights_m` are terrain elevations above mean sea level, equally spaced by
/// `spacing_m`, from the transmitter (first) to the receiver (last); the path length is
/// `(len - 1) * spacing_m`. At least two points are needed.
///
/// # Errors
///
/// [`ItmError::Reference`] with the NTIA error code when an input is out of range, and
/// [`ItmError::InvalidProfile`] when the profile is malformed or the result is not
/// finite.
pub fn p2p(
    profile_heights_m: &[f64],
    spacing_m: f64,
    params: &P2pParams,
) -> Result<ItmResult, ItmError> {
    if profile_heights_m.len() < 2 {
        return Err(ItmError::InvalidProfile);
    }
    let mut pfl = Vec::with_capacity(profile_heights_m.len() + 2);
    pfl.push((profile_heights_m.len() - 1) as f64);
    pfl.push(spacing_m);
    pfl.extend_from_slice(profile_heights_m);

    let p = params;
    let f_mhz = p.frequency_hz / 1.0e6;
    let out = match p.variability {
        Variability::Tls {
            time_pct,
            location_pct,
            situation_pct,
        } => reference::itm_p2p_tls_ex(
            p.h_tx_m,
            p.h_rx_m,
            &pfl,
            p.climate as i32,
            p.n_0,
            f_mhz,
            p.polarization as i32,
            p.epsilon,
            p.sigma,
            p.mdvar(),
            time_pct,
            location_pct,
            situation_pct,
        ),
        Variability::Cr {
            confidence_pct,
            reliability_pct,
        } => reference::itm_p2p_cr_ex(
            p.h_tx_m,
            p.h_rx_m,
            &pfl,
            p.climate as i32,
            p.n_0,
            f_mhz,
            p.polarization as i32,
            p.epsilon,
            p.sigma,
            p.mdvar(),
            confidence_pct,
            reliability_pct,
        ),
    }?;
    Ok(out.into())
}

/// Area-mode prediction: no terrain profile, terrain described by delta-h and siting
/// criteria.
///
/// # Errors
///
/// [`ItmError::Reference`] with the NTIA error code when an input is out of range, and
/// [`ItmError::InvalidProfile`] when the result is not finite (NaN inputs).
pub fn area(params: &AreaParams) -> Result<ItmResult, ItmError> {
    let p = &params.common;
    let f_mhz = p.frequency_hz / 1.0e6;
    let d_km = params.distance_m / 1000.0;
    let out = match p.variability {
        Variability::Tls {
            time_pct,
            location_pct,
            situation_pct,
        } => reference::itm_area_tls_ex(
            p.h_tx_m,
            p.h_rx_m,
            params.tx_siting as i32,
            params.rx_siting as i32,
            d_km,
            params.delta_h_m,
            p.climate as i32,
            p.n_0,
            f_mhz,
            p.polarization as i32,
            p.epsilon,
            p.sigma,
            p.mdvar(),
            time_pct,
            location_pct,
            situation_pct,
        ),
        Variability::Cr {
            confidence_pct,
            reliability_pct,
        } => reference::itm_area_cr_ex(
            p.h_tx_m,
            p.h_rx_m,
            params.tx_siting as i32,
            params.rx_siting as i32,
            d_km,
            params.delta_h_m,
            p.climate as i32,
            p.n_0,
            f_mhz,
            p.polarization as i32,
            p.epsilon,
            p.sigma,
            p.mdvar(),
            confidence_pct,
            reliability_pct,
        ),
    }?;
    Ok(out.into())
}
