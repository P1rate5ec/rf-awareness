//! Line-by-line port of the NTIA/ITS ITM C++ reference, version 1.4.
//!
//! Each function carries the name of the C++ source file it was ported from and keeps
//! the reference's variable names (a double underscore before a unit became a single
//! one: `d__meter` is `d_meter`). C++ out-parameters became return values or `&mut`
//! arguments; nothing else was restructured, so this file can be read side by side with
//! the C++.
//!
//! Terrain profiles use the reference's PFL layout: `pfl[0]` is the number of points
//! minus one, `pfl[1]` the spacing in metres, `pfl[2..]` the elevations in metres from
//! TX to RX.
//!
//! Modified from the NTIA original on 2026-12-18: translated from C++ to Rust; array
//! reads outside a profile yield NaN instead of undefined behaviour; malformed profiles
//! and non-finite results are reported as [`ItmError::InvalidProfile`].

#![allow(
    clippy::too_many_arguments,
    clippy::needless_range_loop,
    clippy::manual_clamp,
    clippy::neg_multiply,
    clippy::manual_range_contains,
    clippy::neg_cmp_op_on_partial_ord,
    clippy::doc_markdown
)]

use crate::complex::Complex;
use crate::types::raw::{
    ACCIDENTAL_MODE, MOBILE_MODE, MODE_P2P, POLARIZATION_HORIZONTAL, POLARIZATION_VERTICAL,
    SINGLE_MESSAGE_MODE, SITING_CRITERIA_CAREFUL, SITING_CRITERIA_RANDOM,
    SITING_CRITERIA_VERY_CAREFUL,
};
use crate::types::{
    ErrorCode, IntermediateValues, ItmError, ItmOutput, PropagationMode, Warnings, raw,
};

// ---------------------------------------------------------------------------
// itm.h: macros and constants

const PI: f64 = core::f64::consts::PI;
const A_0_METER: f64 = 6370e3;
const A_9000_METER: f64 = 9000e3;
const THIRD: f64 = 1.0 / 3.0;

/// `MAX(x, y)` macro: `x > y ? x : y` (keeps the macro's NaN behaviour).
#[inline]
fn max(x: f64, y: f64) -> f64 {
    if x > y { x } else { y }
}

/// `MIN(x, y)` macro: `x < y ? x : y`.
#[inline]
fn min(x: f64, y: f64) -> f64 {
    if x < y { x } else { y }
}

/// `DIM(x, y)` macro and C `fdim`: `x > y ? x - y : 0`.
#[inline]
fn dim(x: f64, y: f64) -> f64 {
    if x > y { x - y } else { 0.0 }
}

/// `pfl[i]` with a bounds check: out-of-range reads give NaN (undefined behaviour in C++).
#[inline]
fn at(pfl: &[f64], i: i32) -> f64 {
    usize::try_from(i)
        .ok()
        .and_then(|i| pfl.get(i))
        .copied()
        .unwrap_or(f64::NAN)
}

// ---------------------------------------------------------------------------
// itm_p2p.cpp

/// `ITM_P2P_TLS`: point-to-point mode, variability as time/location/situation.
/// Returns `(A__db, warnings)`.
pub fn itm_p2p_tls(
    h_tx_meter: f64,
    h_rx_meter: f64,
    pfl: &[f64],
    climate: i32,
    n_0: f64,
    f_mhz: f64,
    pol: i32,
    epsilon: f64,
    sigma: f64,
    mdvar: i32,
    time: f64,
    location: f64,
    situation: f64,
) -> Result<(f64, Warnings), ItmError> {
    let out = itm_p2p_tls_ex(
        h_tx_meter, h_rx_meter, pfl, climate, n_0, f_mhz, pol, epsilon, sigma, mdvar, time,
        location, situation,
    )?;
    Ok((out.a_db, out.warnings))
}

/// `ITM_P2P_CR`: point-to-point mode, variability as confidence/reliability.
/// Returns `(A__db, warnings)`.
pub fn itm_p2p_cr(
    h_tx_meter: f64,
    h_rx_meter: f64,
    pfl: &[f64],
    climate: i32,
    n_0: f64,
    f_mhz: f64,
    pol: i32,
    epsilon: f64,
    sigma: f64,
    mdvar: i32,
    confidence: f64,
    reliability: f64,
) -> Result<(f64, Warnings), ItmError> {
    let out = itm_p2p_cr_ex(
        h_tx_meter,
        h_rx_meter,
        pfl,
        climate,
        n_0,
        f_mhz,
        pol,
        epsilon,
        sigma,
        mdvar,
        confidence,
        reliability,
    )?;
    Ok((out.a_db, out.warnings))
}

/// Converts TLS error codes for time and situation into CR error codes for reliability
/// and confidence (the tail of every `_CR` function in the reference).
fn convert_tls_error_to_cr(rtn: ItmError) -> ItmError {
    match rtn {
        ItmError::Reference(ErrorCode::InvalidTime) => {
            ItmError::Reference(ErrorCode::InvalidReliability)
        }
        ItmError::Reference(ErrorCode::InvalidSituation) => {
            ItmError::Reference(ErrorCode::InvalidConfidence)
        }
        other => other,
    }
}

/// `ITM_P2P_CR_Ex`: as [`itm_p2p_cr`], with intermediate values.
pub fn itm_p2p_cr_ex(
    h_tx_meter: f64,
    h_rx_meter: f64,
    pfl: &[f64],
    climate: i32,
    n_0: f64,
    f_mhz: f64,
    pol: i32,
    epsilon: f64,
    sigma: f64,
    mdvar: i32,
    confidence: f64,
    reliability: f64,
) -> Result<ItmOutput, ItmError> {
    itm_p2p_tls_ex(
        h_tx_meter,
        h_rx_meter,
        pfl,
        climate,
        n_0,
        f_mhz,
        pol,
        epsilon,
        sigma,
        mdvar,
        reliability,
        50.0,
        confidence,
    )
    .map_err(convert_tls_error_to_cr)
}

/// Rust-only guard (not in the reference): the PFL array must be self-consistent so
/// that the port never reads outside it.
fn check_pfl(pfl: &[f64]) -> Result<(), ItmError> {
    let (Some(&np), Some(&xi)) = (pfl.first(), pfl.get(1)) else {
        return Err(ItmError::InvalidProfile);
    };
    if !np.is_finite() || np < 1.0 || np.fract() != 0.0 || np > 1.0e7 {
        return Err(ItmError::InvalidProfile);
    }
    if !xi.is_finite() || xi <= 0.0 {
        return Err(ItmError::InvalidProfile);
    }
    let np = np as usize;
    if pfl.len() < np + 3 {
        return Err(ItmError::InvalidProfile);
    }
    if pfl.iter().skip(2).take(np + 1).any(|h| !h.is_finite()) {
        return Err(ItmError::InvalidProfile);
    }
    Ok(())
}

/// `ITM_P2P_TLS_Ex`: as [`itm_p2p_tls`], with intermediate values.
pub fn itm_p2p_tls_ex(
    h_tx_meter: f64,
    h_rx_meter: f64,
    pfl: &[f64],
    climate: i32,
    n_0: f64,
    f_mhz: f64,
    pol: i32,
    epsilon: f64,
    sigma: f64,
    mdvar: i32,
    time: f64,
    location: f64,
    situation: f64,
) -> Result<ItmOutput, ItmError> {
    let mut warnings = Warnings::NONE; // Initialize to no warnings

    // initial input validation check - some validation occurs later in calculations
    validate_inputs(
        h_tx_meter,
        h_rx_meter,
        climate,
        time,
        location,
        situation,
        n_0,
        f_mhz,
        pol,
        epsilon,
        sigma,
        mdvar,
        &mut warnings,
    )?;

    check_pfl(pfl)?;

    let d_km = (pfl[0] * pfl[1]) / 1000.0;

    let np = pfl[0] as i32; // number of points in the pfl

    // compute the average path height, ignoring first and last 10%
    let p10 = (0.1 * f64::from(np)) as i32; // 10% of np
    let mut h_sys_meter = 0.0; // Height of the system above mean sea level

    for i in p10..=(np - p10) {
        h_sys_meter += at(pfl, i + 2);
    }

    h_sys_meter /= f64::from(np - 2 * p10 + 1);

    let (z_g, gamma_e, n_s) =
        initialize_point_to_point(f_mhz, h_sys_meter, n_0, pol, epsilon, sigma);

    let h_meter = [h_tx_meter, h_rx_meter];
    let mut theta_hzn = [0.0; 2];
    let mut d_hzn_meter = [0.0; 2];
    let mut h_e_meter = [0.0; 2];
    let (delta_h_meter, d_meter) = quick_pfl(
        pfl,
        gamma_e,
        &h_meter,
        &mut theta_hzn,
        &mut d_hzn_meter,
        &mut h_e_meter,
    );

    // Reference attenuation, in dB
    let (a_ref_db, propmode) = longley_rice(
        &theta_hzn,
        f_mhz,
        z_g,
        &d_hzn_meter,
        &h_e_meter,
        gamma_e,
        n_s,
        delta_h_meter,
        &h_meter,
        d_meter,
        MODE_P2P,
        &mut warnings,
    )?;

    let a_fs_db = free_space_loss(d_meter, f_mhz);

    let a_db = variability(
        time,
        location,
        situation,
        &h_e_meter,
        delta_h_meter,
        f_mhz,
        d_meter,
        a_ref_db,
        climate,
        mdvar,
        &mut warnings,
    ) + a_fs_db;

    if !a_db.is_finite() {
        return Err(ItmError::InvalidProfile);
    }

    // Save off intermediate values
    Ok(ItmOutput {
        a_db,
        warnings,
        inter_values: IntermediateValues {
            theta_hzn,
            d_hzn_meter,
            h_e_meter,
            n_s,
            delta_h_meter,
            a_ref_db,
            a_fs_db,
            d_km,
            mode: propmode,
        },
    })
}

// ---------------------------------------------------------------------------
// itm_area.cpp

/// `ITM_AREA_TLS`: area mode, variability as time/location/situation.
/// Returns `(A__db, warnings)`.
pub fn itm_area_tls(
    h_tx_meter: f64,
    h_rx_meter: f64,
    tx_site_criteria: i32,
    rx_site_criteria: i32,
    d_km: f64,
    delta_h_meter: f64,
    climate: i32,
    n_0: f64,
    f_mhz: f64,
    pol: i32,
    epsilon: f64,
    sigma: f64,
    mdvar: i32,
    time: f64,
    location: f64,
    situation: f64,
) -> Result<(f64, Warnings), ItmError> {
    let out = itm_area_tls_ex(
        h_tx_meter,
        h_rx_meter,
        tx_site_criteria,
        rx_site_criteria,
        d_km,
        delta_h_meter,
        climate,
        n_0,
        f_mhz,
        pol,
        epsilon,
        sigma,
        mdvar,
        time,
        location,
        situation,
    )?;
    Ok((out.a_db, out.warnings))
}

/// `ITM_AREA_TLS_Ex`: as [`itm_area_tls`], with intermediate values.
pub fn itm_area_tls_ex(
    h_tx_meter: f64,
    h_rx_meter: f64,
    tx_site_criteria: i32,
    rx_site_criteria: i32,
    d_km: f64,
    delta_h_meter: f64,
    climate: i32,
    n_0: f64,
    f_mhz: f64,
    pol: i32,
    epsilon: f64,
    sigma: f64,
    mdvar: i32,
    time: f64,
    location: f64,
    situation: f64,
) -> Result<ItmOutput, ItmError> {
    let mut warnings = Warnings::NONE;

    // inital input validation check - some validation occurs later in calculations
    validate_inputs(
        h_tx_meter,
        h_rx_meter,
        climate,
        time,
        location,
        situation,
        n_0,
        f_mhz,
        pol,
        epsilon,
        sigma,
        mdvar,
        &mut warnings,
    )?;

    // additional area mode parameter validation checks
    if d_km <= 0.0 {
        return Err(ErrorCode::PathDistance.into());
    }
    if delta_h_meter < 0.0 {
        return Err(ErrorCode::DeltaH.into());
    }
    if tx_site_criteria != SITING_CRITERIA_RANDOM
        && tx_site_criteria != SITING_CRITERIA_CAREFUL
        && tx_site_criteria != SITING_CRITERIA_VERY_CAREFUL
    {
        return Err(ErrorCode::TxSitingCriteria.into());
    }
    if rx_site_criteria != SITING_CRITERIA_RANDOM
        && rx_site_criteria != SITING_CRITERIA_CAREFUL
        && rx_site_criteria != SITING_CRITERIA_VERY_CAREFUL
    {
        return Err(ErrorCode::RxSitingCriteria.into());
    }

    let site_criteria = [tx_site_criteria, rx_site_criteria];
    let h_meter = [h_tx_meter, h_rx_meter];

    let mut theta_hzn = [0.0; 2];
    let mut d_hzn_meter = [0.0; 2];
    let mut h_e_meter = [0.0; 2];

    let (z_g, gamma_e, n_s) = initialize_point_to_point(f_mhz, 0.0, n_0, pol, epsilon, sigma);

    initialize_area(
        &site_criteria,
        gamma_e,
        delta_h_meter,
        &h_meter,
        &mut h_e_meter,
        &mut d_hzn_meter,
        &mut theta_hzn,
    );

    let d_meter = d_km * 1000.0;
    let (a_ref_db, propmode) = longley_rice(
        &theta_hzn,
        f_mhz,
        z_g,
        &d_hzn_meter,
        &h_e_meter,
        gamma_e,
        n_s,
        delta_h_meter,
        &h_meter,
        d_meter,
        raw::MODE_AREA,
        &mut warnings,
    )?;

    let a_fs_db = free_space_loss(d_meter, f_mhz);

    let a_db = a_fs_db
        + variability(
            time,
            location,
            situation,
            &h_e_meter,
            delta_h_meter,
            f_mhz,
            d_meter,
            a_ref_db,
            climate,
            mdvar,
            &mut warnings,
        );

    if !a_db.is_finite() {
        return Err(ItmError::InvalidProfile);
    }

    // Save off intermediate values
    Ok(ItmOutput {
        a_db,
        warnings,
        inter_values: IntermediateValues {
            theta_hzn,
            d_hzn_meter,
            h_e_meter,
            n_s,
            delta_h_meter,
            a_ref_db,
            a_fs_db,
            d_km,
            mode: propmode,
        },
    })
}

/// `ITM_AREA_CR`: area mode, variability as confidence/reliability.
/// Returns `(A__db, warnings)`.
pub fn itm_area_cr(
    h_tx_meter: f64,
    h_rx_meter: f64,
    tx_site_criteria: i32,
    rx_site_criteria: i32,
    d_km: f64,
    delta_h_meter: f64,
    climate: i32,
    n_0: f64,
    f_mhz: f64,
    pol: i32,
    epsilon: f64,
    sigma: f64,
    mdvar: i32,
    confidence: f64,
    reliability: f64,
) -> Result<(f64, Warnings), ItmError> {
    let out = itm_area_cr_ex(
        h_tx_meter,
        h_rx_meter,
        tx_site_criteria,
        rx_site_criteria,
        d_km,
        delta_h_meter,
        climate,
        n_0,
        f_mhz,
        pol,
        epsilon,
        sigma,
        mdvar,
        confidence,
        reliability,
    )?;
    Ok((out.a_db, out.warnings))
}

/// `ITM_AREA_CR_Ex`: as [`itm_area_cr`], with intermediate values.
pub fn itm_area_cr_ex(
    h_tx_meter: f64,
    h_rx_meter: f64,
    tx_site_criteria: i32,
    rx_site_criteria: i32,
    d_km: f64,
    delta_h_meter: f64,
    climate: i32,
    n_0: f64,
    f_mhz: f64,
    pol: i32,
    epsilon: f64,
    sigma: f64,
    mdvar: i32,
    confidence: f64,
    reliability: f64,
) -> Result<ItmOutput, ItmError> {
    itm_area_tls_ex(
        h_tx_meter,
        h_rx_meter,
        tx_site_criteria,
        rx_site_criteria,
        d_km,
        delta_h_meter,
        climate,
        n_0,
        f_mhz,
        pol,
        epsilon,
        sigma,
        mdvar,
        reliability,
        50.0,
        confidence,
    )
    .map_err(convert_tls_error_to_cr)
}

// ---------------------------------------------------------------------------
// ValidateInputs.cpp

/// `ValidateInputs`: range checks on the common inputs. Sets warning flags and returns
/// the first error found, in the reference's order.
pub fn validate_inputs(
    h_tx_meter: f64,
    h_rx_meter: f64,
    climate: i32,
    time: f64,
    location: f64,
    situation: f64,
    n_0: f64,
    f_mhz: f64,
    pol: i32,
    epsilon: f64,
    sigma: f64,
    mdvar: i32,
    warnings: &mut Warnings,
) -> Result<(), ErrorCode> {
    if h_tx_meter < 1.0 || h_tx_meter > 1000.0 {
        *warnings |= Warnings::TX_TERMINAL_HEIGHT;
    }

    // Written as negated in-range tests so that NaN is rejected (in C++ a NaN passes the
    // reference's `<`/`>` tests and yields a NaN loss).
    if !(0.5..=3000.0).contains(&h_tx_meter) {
        return Err(ErrorCode::TxTerminalHeight);
    }

    if h_rx_meter < 1.0 || h_rx_meter > 1000.0 {
        *warnings |= Warnings::RX_TERMINAL_HEIGHT;
    }

    if !(0.5..=3000.0).contains(&h_rx_meter) {
        return Err(ErrorCode::RxTerminalHeight);
    }

    if !(1..=7).contains(&climate) {
        return Err(ErrorCode::InvalidRadioClimate);
    }

    if !(250.0..=400.0).contains(&n_0) {
        return Err(ErrorCode::Refractivity);
    }

    if f_mhz < 40.0 || f_mhz > 10000.0 {
        *warnings |= Warnings::FREQUENCY;
    }

    if !(20.0..=20000.0).contains(&f_mhz) {
        return Err(ErrorCode::Frequency);
    }

    if pol != POLARIZATION_HORIZONTAL && pol != POLARIZATION_VERTICAL {
        return Err(ErrorCode::Polarization);
    }

    if !(epsilon >= 1.0) {
        return Err(ErrorCode::Epsilon);
    }

    if !(sigma > 0.0) {
        return Err(ErrorCode::Sigma);
    }

    if (mdvar < 0)
        || (mdvar > 3 && mdvar < 10)
        || (mdvar > 13 && mdvar < 20)
        || (mdvar > 23 && mdvar < 30)
        || (mdvar > 33)
    {
        return Err(ErrorCode::Mdvar);
    }

    if !(situation > 0.0 && situation < 100.0) {
        return Err(ErrorCode::InvalidSituation);
    }

    if !(time > 0.0 && time < 100.0) {
        return Err(ErrorCode::InvalidTime);
    }

    if !(location > 0.0 && location < 100.0) {
        return Err(ErrorCode::InvalidLocation);
    }

    Ok(())
}

// ---------------------------------------------------------------------------
// InitializePointToPoint.cpp

/// `InitializePointToPoint`: returns `(Z_g, gamma_e, N_s)`: complex ground impedance,
/// curvature of the effective earth (1/m) and surface refractivity (N-units).
#[must_use]
pub fn initialize_point_to_point(
    f_mhz: f64,
    h_sys_meter: f64,
    n_0: f64,
    pol: i32,
    epsilon: f64,
    sigma: f64,
) -> (Complex, f64, f64) {
    // gamma_a is the curvature of the actual earth, ~1 / 6370 km
    const GAMMA_A: f64 = 157e-9;

    // scale the refractivity based on the elevation above mean sea level
    let n_s = if h_sys_meter == 0.0 {
        n_0
    } else {
        n_0 * (-h_sys_meter / 9460.0).exp() // [TN101, Eq 4.3]
    };

    // gamma_e is the curvature of the effective earth
    let gamma_e = GAMMA_A * (1.0 - 0.04665 * (n_s / 179.3).exp()); // [TN101, Eq 4.4], reworked

    // complex relative permittivity
    let ep_r = Complex::new(epsilon, 18000.0 * sigma / f_mhz);

    let mut z_g = (ep_r - Complex::new(1.0, 0.0)).sqrt(); // ground impedance (horizontal polarization)

    if pol == POLARIZATION_VERTICAL {
        // adjust for vertical polarization
        z_g = z_g / ep_r;
    }

    (z_g, gamma_e, n_s)
}

// ---------------------------------------------------------------------------
// InitializeArea.cpp

/// `InitializeArea`: effective heights, horizon distances and horizon angles for area
/// mode.
pub fn initialize_area(
    site_criteria: &[i32; 2],
    gamma_e: f64,
    delta_h_meter: f64,
    h_meter: &[f64; 2],
    h_e_meter: &mut [f64; 2],
    d_hzn_meter: &mut [f64; 2],
    theta_hzn: &mut [f64; 2],
) {
    for i in 0..2 {
        if site_criteria[i] == SITING_CRITERIA_RANDOM {
            h_e_meter[i] = h_meter[i];
        } else {
            let mut b = if site_criteria[i] == SITING_CRITERIA_CAREFUL {
                4.0
            } else {
                // SITING_CRITERIA__VERY_CAREFUL
                9.0
            };

            if h_meter[i] < 5.0 {
                b *= (0.1 * PI * h_meter[i]).sin();
            }

            // [Algorithm, Eqn 3.2]
            h_e_meter[i] = h_meter[i]
                + (1.0 + b) * (-min(20.0, 2.0 * h_meter[i] / max(1e-3, delta_h_meter))).exp();
        }

        let d_ls_meter = (2.0 * h_e_meter[i] / gamma_e).sqrt();

        // [Algorithm, Eqn 3.3]
        const H_3_METER: f64 = 5.0;
        d_hzn_meter[i] =
            d_ls_meter * (-0.07 * (delta_h_meter / max(h_e_meter[i], H_3_METER)).sqrt()).exp();

        // [Algorithm, Eqn 3.4]
        theta_hzn[i] = (0.65 * delta_h_meter * (d_ls_meter / d_hzn_meter[i] - 1.0)
            - 2.0 * h_e_meter[i])
            / d_ls_meter;
    }
}

// ---------------------------------------------------------------------------
// QuickPfl.cpp

/// `QuickPfl`: extracts path parameters from the terrain profile. Fills the horizon
/// angles, horizon distances and effective heights, and returns
/// `(delta_h__meter, d__meter)`.
pub fn quick_pfl(
    pfl: &[f64],
    gamma_e: f64,
    h_meter: &[f64; 2],
    theta_hzn: &mut [f64; 2],
    d_hzn_meter: &mut [f64; 2],
    h_e_meter: &mut [f64; 2],
) -> (f64, f64) {
    let d_meter = at(pfl, 0) * at(pfl, 1);

    let np = at(pfl, 0) as i32;

    let a_e_meter = 1.0 / gamma_e; // effective earth radius

    find_horizons(pfl, a_e_meter, h_meter, theta_hzn, d_hzn_meter);

    // "In our own work we have sometimes said that consideration of terrain elevations should begin at a point about 15 times the tower height"
    //      - [Hufford, 1982] Page 25
    let d_start_meter = min(15.0 * h_meter[0], 0.1 * d_hzn_meter[0]); // take lesser: 10% of horizon distance or 15x terminal height
    let d_end_meter = d_meter - min(15.0 * h_meter[1], 0.1 * d_hzn_meter[1]); // << ditto, but measured from the far end of the link >>

    let delta_h_meter = compute_delta_h(pfl, d_start_meter, d_end_meter);

    if d_hzn_meter[0] + d_hzn_meter[1] > 1.5 * d_meter {
        // The combined horizon distance is at least 50% larger than the total path distance
        //  -> so we are well within the line-of-sight range

        let (fit_tx, fit_rx) = linear_least_squares_fit(pfl, d_start_meter, d_end_meter);

        h_e_meter[0] = h_meter[0] + dim(at(pfl, 2), fit_tx);
        h_e_meter[1] = h_meter[1] + dim(at(pfl, np + 2), fit_rx);

        for i in 0..2 {
            d_hzn_meter[i] = (2.0 * h_e_meter[i] * a_e_meter).sqrt()
                * (-0.07 * (delta_h_meter / max(h_e_meter[i], 5.0)).sqrt()).exp();
        }

        let combined_horizons_meter = d_hzn_meter[0] + d_hzn_meter[1];
        if combined_horizons_meter <= d_meter {
            let q = (d_meter / combined_horizons_meter).powi(2);

            for i in 0..2 {
                h_e_meter[i] *= q;
                d_hzn_meter[i] = (2.0 * h_e_meter[i] * a_e_meter).sqrt()
                    * (-0.07 * (delta_h_meter / max(h_e_meter[i], 5.0)).sqrt()).exp();
            }
        }

        for i in 0..2 {
            let q = (2.0 * h_e_meter[i] * a_e_meter).sqrt();
            theta_hzn[i] =
                (0.65 * delta_h_meter * (q / d_hzn_meter[i] - 1.0) - 2.0 * h_e_meter[i]) / q;
        }
    } else {
        let (fit_tx, _dummy) = linear_least_squares_fit(pfl, d_start_meter, 0.9 * d_hzn_meter[0]);
        h_e_meter[0] = h_meter[0] + dim(at(pfl, 2), fit_tx);

        let (_dummy, fit_rx) =
            linear_least_squares_fit(pfl, d_meter - 0.9 * d_hzn_meter[1], d_end_meter);
        h_e_meter[1] = h_meter[1] + dim(at(pfl, np + 2), fit_rx);
    }

    (delta_h_meter, d_meter)
}

// ---------------------------------------------------------------------------
// FindHorizons.cpp

/// `FindHorizons`: radio horizon angle (radians) and distance (m) of each terminal.
pub fn find_horizons(
    pfl: &[f64],
    a_e_meter: f64,
    h_meter: &[f64; 2],
    theta_hzn: &mut [f64; 2],
    d_hzn_meter: &mut [f64; 2],
) {
    let np = at(pfl, 0) as i32;
    let xi = at(pfl, 1);

    let d_meter = at(pfl, 0) * at(pfl, 1);

    // compute radials (ignore radius of earth since it cancels out in the later math)
    let z_tx_meter = at(pfl, 2) + h_meter[0];
    let z_rx_meter = at(pfl, np + 2) + h_meter[1];

    // set the terminal horizon angles as if the terminals are line-of-sight
    // [TN101, Eq 6.15]
    theta_hzn[0] = (z_rx_meter - z_tx_meter) / d_meter - d_meter / (2.0 * a_e_meter);
    theta_hzn[1] = -(z_rx_meter - z_tx_meter) / d_meter - d_meter / (2.0 * a_e_meter);

    d_hzn_meter[0] = d_meter;
    d_hzn_meter[1] = d_meter;

    let mut d_tx_meter = 0.0;
    let mut d_rx_meter = d_meter;

    for i in 1..np {
        d_tx_meter += xi;
        d_rx_meter -= xi;

        let theta_tx = (at(pfl, i + 2) - z_tx_meter) / d_tx_meter - d_tx_meter / (2.0 * a_e_meter);
        let theta_rx = -(z_rx_meter - at(pfl, i + 2)) / d_rx_meter - d_rx_meter / (2.0 * a_e_meter);

        if theta_tx > theta_hzn[0] {
            theta_hzn[0] = theta_tx;
            d_hzn_meter[0] = d_tx_meter;
        }

        if theta_rx > theta_hzn[1] {
            theta_hzn[1] = theta_rx;
            d_hzn_meter[1] = d_rx_meter;
        }
    }
}

// ---------------------------------------------------------------------------
// ComputeDeltaH.cpp

/// `ComputeDeltaH`: terrain irregularity parameter delta-h (m) of the profile between
/// `d_start__meter` and `d_end__meter`.
#[must_use]
pub fn compute_delta_h(pfl: &[f64], d_start_meter: f64, d_end_meter: f64) -> f64 {
    let mut s = [0.0_f64; 247]; // Temp pfl data array

    let np = at(pfl, 0) as i32;
    let mut x_start = d_start_meter / at(pfl, 1); // index to start considering terrain points
    let mut x_end = d_end_meter / at(pfl, 1); // index to stop considering terrain points

    // if there are less than 2 terrain points, return delta_h = 0
    // (negated so that a NaN range also returns 0 instead of reading out of range)
    if !(x_end - x_start >= 2.0) {
        return 0.0;
    }

    let mut p10 = (0.1 * (x_end - x_start + 8.0)) as i32;
    p10 = p10.max(4).min(25); // 10% index

    let n = 10 * p10 - 5;
    let p90 = n - p10; // 90% index

    let np_s = f64::from(n - 1);
    s[0] = np_s;
    s[1] = 1.0;

    x_end = (x_end - x_start) / np_s;
    let mut i = x_start as i32;
    x_start -= f64::from(i) + 1.0;

    for j in 0..n {
        while x_start > 0.0 && (i + 1) < np {
            x_start -= 1.0;
            i += 1;
        }

        s[(j + 2) as usize] = at(pfl, i + 3) + (at(pfl, i + 3) - at(pfl, i + 2)) * x_start;

        x_start += x_end;
    }

    let (mut fit_y1, mut fit_y2) = linear_least_squares_fit(&s, 0.0, np_s);

    fit_y2 = (fit_y2 - fit_y1) / np_s;

    let mut diffs = [0.0_f64; 245];
    let diffs = &mut diffs[..n as usize];

    // compute the difference between fitted line and actual data
    for j in 0..n as usize {
        diffs[j] = s[j + 2] - fit_y1;

        fit_y1 += fit_y2;
    }

    // std::nth_element(..., std::greater<double>()): a full descending sort gives the
    // same order statistics.
    diffs.sort_unstable_by(|a, b| b.total_cmp(a));
    let q10 = diffs[(p10 - 1) as usize];
    let q90 = diffs[p90 as usize];

    let delta_h_d_meter = q10 - q90;

    // [ERL 79-ITS 67, Eqn 3], inverted
    delta_h_d_meter / (1.0 - 0.8 * (-(d_end_meter - d_start_meter) / 50e3).exp())
}

// ---------------------------------------------------------------------------
// LinearLeastSquaresFit.cpp

/// `LinearLeastSquaresFit`: least-squares line through the profile between `d_start`
/// and `d_end`; returns `(fit_y1, fit_y2)`, the line's heights at the two profile ends.
#[must_use]
pub fn linear_least_squares_fit(pfl: &[f64], d_start: f64, d_end: f64) -> (f64, f64) {
    let np = at(pfl, 0) as i32;

    let mut i_start = dim(d_start / at(pfl, 1), 0.0) as i32;
    let mut i_end = np - dim(f64::from(np), d_end / at(pfl, 1)) as i32;

    if i_end <= i_start {
        i_start = dim(f64::from(i_start), 1.0) as i32;
        i_end = np - dim(f64::from(np), f64::from(i_end) + 1.0) as i32;
    }

    let x_length = f64::from(i_end - i_start);

    let mut mid_shifted_index = -0.5 * x_length;
    let mid_shifted_end = f64::from(i_end) + mid_shifted_index;

    let mut sum_y = 0.5 * (at(pfl, i_start + 2) + at(pfl, i_end + 2));
    let mut scaled_sum_y = 0.5 * (at(pfl, i_start + 2) - at(pfl, i_end + 2)) * mid_shifted_index;

    let mut i = 2;
    while f64::from(i) <= x_length {
        i_start += 1;
        mid_shifted_index += 1.0;

        sum_y += at(pfl, i_start + 2);
        scaled_sum_y += at(pfl, i_start + 2) * mid_shifted_index;
        i += 1;
    }

    sum_y /= x_length;
    scaled_sum_y = scaled_sum_y * 12.0 / ((x_length * x_length + 2.0) * x_length);

    let fit_y1 = sum_y - scaled_sum_y * mid_shifted_end;
    let fit_y2 = sum_y + scaled_sum_y * (f64::from(np) - mid_shifted_end);
    (fit_y1, fit_y2)
}

// ---------------------------------------------------------------------------
// LongleyRice.cpp

/// `LongleyRice`: reference attenuation by the Longley-Rice method. Returns
/// `(A_ref__db, propmode)` and sets warning flags.
pub fn longley_rice(
    theta_hzn: &[f64; 2],
    f_mhz: f64,
    z_g: Complex,
    d_hzn_meter: &[f64; 2],
    h_e_meter: &[f64; 2],
    gamma_e: f64,
    n_s: f64,
    delta_h_meter: f64,
    h_meter: &[f64; 2],
    d_meter: f64,
    mode: i32,
    warnings: &mut Warnings,
) -> Result<(f64, PropagationMode), ErrorCode> {
    // effective earth radius
    let a_e_meter = 1.0 / gamma_e;

    let mut d_hzn_s_meter = [0.0; 2];
    // Terrestrial smooth earth horizon distance approximation
    for i in 0..2 {
        d_hzn_s_meter[i] = (2.0 * h_e_meter[i] * a_e_meter).sqrt();
    }

    // Maximum line-of-sight distance for smooth earth
    let d_sml_meter = d_hzn_s_meter[0] + d_hzn_s_meter[1];

    // Maximum line-of-sight distance for actual path
    let d_ml_meter = d_hzn_meter[0] + d_hzn_meter[1];

    // Angular distance of line-of-sight region
    let theta_los = -max(theta_hzn[0] + theta_hzn[1], -d_ml_meter / a_e_meter);

    // Check validity of small angle approximation
    if theta_hzn[0].abs() > 200e-3 {
        *warnings |= Warnings::TX_HORIZON_ANGLE;
    }
    if theta_hzn[1].abs() > 200e-3 {
        *warnings |= Warnings::RX_HORIZON_ANGLE;
    }

    // Checks that the actual horizon distance can't be less than 1/10 of the smooth earth horizon distance
    if d_hzn_meter[0] < 0.1 * d_hzn_s_meter[0] {
        *warnings |= Warnings::TX_HORIZON_DISTANCE_1;
    }
    if d_hzn_meter[1] < 0.1 * d_hzn_s_meter[1] {
        *warnings |= Warnings::RX_HORIZON_DISTANCE_1;
    }

    // Checks that the actual horizon distance can't be greater than 3 times the smooth earth horizon distance
    if d_hzn_meter[0] > 3.0 * d_hzn_s_meter[0] {
        *warnings |= Warnings::TX_HORIZON_DISTANCE_2;
    }
    if d_hzn_meter[1] > 3.0 * d_hzn_s_meter[1] {
        *warnings |= Warnings::RX_HORIZON_DISTANCE_2;
    }

    // Check the surface refractivity
    if n_s < 150.0 {
        return Err(ErrorCode::SurfaceRefractivitySmall);
    }
    if n_s > 400.0 {
        return Err(ErrorCode::SurfaceRefractivityLarge);
    }
    if n_s < 250.0 {
        // 150 <= N_s < 250
        *warnings |= Warnings::SURFACE_REFRACTIVITY;
    }

    // Check effective earth size
    if a_e_meter < 4_000_000.0 || a_e_meter > 13_333_333.0 {
        return Err(ErrorCode::EffectiveEarth);
    }

    // Check ground impedance
    if z_g.re <= z_g.im.abs() {
        return Err(ErrorCode::GroundImpedance);
    }

    // Select two distances far in the diffraction region
    let d_3_meter = max(
        d_sml_meter,
        d_ml_meter + 5.0 * (a_e_meter.powi(2) / f_mhz).powf(1.0 / 3.0),
    );
    let d_4_meter = d_3_meter + 10.0 * (a_e_meter.powi(2) / f_mhz).powf(1.0 / 3.0);

    // Compute the diffraction loss at the two distances
    let a_3_db = diffraction_loss(
        d_3_meter,
        d_hzn_meter,
        h_e_meter,
        z_g,
        a_e_meter,
        delta_h_meter,
        h_meter,
        mode,
        theta_los,
        d_sml_meter,
        f_mhz,
    );
    let a_4_db = diffraction_loss(
        d_4_meter,
        d_hzn_meter,
        h_e_meter,
        z_g,
        a_e_meter,
        delta_h_meter,
        h_meter,
        mode,
        theta_los,
        d_sml_meter,
        f_mhz,
    );

    // Compute the slope and intercept of the diffraction line
    let m_d = (a_4_db - a_3_db) / (d_4_meter - d_3_meter);
    let a_d0_db = a_3_db - m_d * d_3_meter;

    let d_min_meter = (h_e_meter[0] - h_e_meter[1]).abs() / 200e-3;

    if d_meter < d_min_meter {
        *warnings |= Warnings::PATH_DISTANCE_TOO_SMALL_1;
    }
    if d_meter < 1e3 {
        *warnings |= Warnings::PATH_DISTANCE_TOO_SMALL_2;
    }
    if d_meter > 1000e3 {
        *warnings |= Warnings::PATH_DISTANCE_TOO_BIG_1;
    }
    if d_meter > 2000e3 {
        *warnings |= Warnings::PATH_DISTANCE_TOO_BIG_2;
    }

    let mut a_ref_db;
    let propmode;

    // if the path distance is less than the maximum smooth earth line of sight distance...
    if d_meter < d_sml_meter {
        // Compute the diffraction loss at the maximum smooth earth line of sight distance
        let a_sml_db = d_sml_meter * m_d + a_d0_db;

        // [ERL 79-ITS 67, Eqn 3.16a], in meters instead of km and with MIN() part below
        let mut d_0_meter = 0.04 * f_mhz * h_e_meter[0] * h_e_meter[1];

        let d_1_meter;
        if a_d0_db >= 0.0 {
            d_0_meter = min(d_0_meter, 0.5 * d_ml_meter); // other part of [ERL 79-ITS 67, Eqn 3.16a]
            d_1_meter = d_0_meter + 0.25 * (d_ml_meter - d_0_meter); // [ERL 79-ITS 67, Eqn 3.16d]
        } else {
            d_1_meter = max(-a_d0_db / m_d, 0.25 * d_ml_meter);
        }

        let a_1_db = line_of_sight_loss(
            d_1_meter,
            h_e_meter,
            z_g,
            delta_h_meter,
            m_d,
            a_d0_db,
            d_sml_meter,
            f_mhz,
        );

        let mut flag = false;

        let mut k_hat_1_db_per_meter = 0.0;
        let mut k_hat_2_db_per_meter = 0.0;

        if d_0_meter < d_1_meter {
            let a_0_db = line_of_sight_loss(
                d_0_meter,
                h_e_meter,
                z_g,
                delta_h_meter,
                m_d,
                a_d0_db,
                d_sml_meter,
                f_mhz,
            );

            let q = (d_sml_meter / d_0_meter).ln();

            // [ERL 79-ITS 67, Eqn 3.20]
            k_hat_2_db_per_meter = max(
                0.0,
                ((d_sml_meter - d_0_meter) * (a_1_db - a_0_db)
                    - (d_1_meter - d_0_meter) * (a_sml_db - a_0_db))
                    / ((d_sml_meter - d_0_meter) * (d_1_meter / d_0_meter).ln()
                        - (d_1_meter - d_0_meter) * q),
            );

            flag = a_d0_db > 0.0 || k_hat_2_db_per_meter > 0.0;

            if flag {
                // [ERL 79-ITS 67, Eqn 3.21]
                k_hat_1_db_per_meter =
                    (a_sml_db - a_0_db - k_hat_2_db_per_meter * q) / (d_sml_meter - d_0_meter);

                if k_hat_1_db_per_meter < 0.0 {
                    k_hat_1_db_per_meter = 0.0;
                    k_hat_2_db_per_meter = dim(a_sml_db, a_0_db) / q;

                    if k_hat_2_db_per_meter == 0.0 {
                        k_hat_1_db_per_meter = m_d;
                    }
                }
            }
        }

        if !flag {
            k_hat_1_db_per_meter = dim(a_sml_db, a_1_db) / (d_sml_meter - d_1_meter);
            k_hat_2_db_per_meter = 0.0;

            if k_hat_1_db_per_meter == 0.0 {
                k_hat_1_db_per_meter = m_d;
            }
        }

        let a_o_db =
            a_sml_db - k_hat_1_db_per_meter * d_sml_meter - k_hat_2_db_per_meter * d_sml_meter.ln();

        // [ERL 79-ITS 67, Eqn 3.19]
        a_ref_db = a_o_db + k_hat_1_db_per_meter * d_meter + k_hat_2_db_per_meter * d_meter.ln();
        propmode = PropagationMode::LineOfSight;
    } else {
        // this is a trans-horizon path

        // select to points far into the troposcatter region
        let d_5_meter = d_ml_meter + 200e3;
        let d_6_meter = d_ml_meter + 400e3;

        // Compute the troposcatter loss at the two distances
        let mut h0 = -1.0;
        let a_6_db = troposcatter_loss(
            d_6_meter,
            theta_hzn,
            d_hzn_meter,
            h_e_meter,
            a_e_meter,
            n_s,
            f_mhz,
            theta_los,
            &mut h0,
        );
        let a_5_db = troposcatter_loss(
            d_5_meter,
            theta_hzn,
            d_hzn_meter,
            h_e_meter,
            a_e_meter,
            n_s,
            f_mhz,
            theta_los,
            &mut h0,
        );

        let m_s;
        let a_s0_db;
        let d_x_meter;

        // if we got a reasonable prediction value back...
        if a_5_db < 1000.0 {
            // Compute the slope of the troposcatter line
            m_s = (a_6_db - a_5_db) / 200e3;

            // Find the diffraction-troposcatter transition distance
            d_x_meter = max(
                max(
                    d_sml_meter,
                    d_ml_meter + 1.088 * (a_e_meter.powi(2) / f_mhz).powf(1.0 / 3.0) * f_mhz.ln(),
                ),
                (a_5_db - a_d0_db - m_s * d_5_meter) / (m_d - m_s),
            );

            // Compute the intercept of the troposcatter line
            a_s0_db = (m_d - m_s) * d_x_meter + a_d0_db;
        } else {
            // troposcatter gives no real results - so use diffraction line parameters for tropo line
            m_s = m_d;
            a_s0_db = a_d0_db;
            d_x_meter = 10e6;
        }

        // Determine if its diffraction or troposcatter and compute the loss
        if d_meter > d_x_meter {
            a_ref_db = m_s * d_meter + a_s0_db;
            propmode = PropagationMode::Troposcatter;
        } else {
            a_ref_db = m_d * d_meter + a_d0_db;
            propmode = PropagationMode::Diffraction;
        }
    }

    // Don't allow a negative loss
    a_ref_db = max(a_ref_db, 0.0);

    Ok((a_ref_db, propmode))
}

// ---------------------------------------------------------------------------
// FreeSpaceLoss.cpp

/// `FreeSpaceLoss`: free-space basic transmission loss, dB.
#[must_use]
pub fn free_space_loss(d_meter: f64, f_mhz: f64) -> f64 {
    32.45 + 20.0 * f_mhz.log10() + 20.0 * (d_meter / 1000.0).log10()
}

// ---------------------------------------------------------------------------
// DiffractionLoss.cpp

/// `DiffractionLoss`: diffraction loss at a distance, dB.
#[must_use]
pub fn diffraction_loss(
    d_meter: f64,
    d_hzn_meter: &[f64; 2],
    h_e_meter: &[f64; 2],
    z_g: Complex,
    a_e_meter: f64,
    delta_h_meter: f64,
    h_meter: &[f64; 2],
    mode: i32,
    theta_los: f64,
    d_sml_meter: f64,
    f_mhz: f64,
) -> f64 {
    let a_k_db = knife_edge_diffraction(d_meter, f_mhz, a_e_meter, theta_los, d_hzn_meter);

    let a_se_db = smooth_earth_diffraction(
        d_meter,
        f_mhz,
        a_e_meter,
        theta_los,
        d_hzn_meter,
        h_e_meter,
        z_g,
    );

    //////////////////
    // Terrain clutter

    // Terrain roughness term, using d_sML__meter, per [ERL 79-ITS 67, page 3-13]
    let delta_h_dsml_meter = terrain_roughness(d_sml_meter, delta_h_meter);

    let sigma_h_d_meter = sigma_h_function(delta_h_dsml_meter);

    // Clutter factor
    // [ERL 79-ITS 67, Eqn 3.38c]
    let a_fo_db = min(
        15.0,
        5.0 * (1.0 + 1e-5 * h_meter[0] * h_meter[1] * f_mhz * sigma_h_d_meter).log10(),
    );

    //////////////////////////////
    // Combined diffraction losses

    // compute the weighting factor in the following calculations

    let delta_h_d_meter = terrain_roughness(d_meter, delta_h_meter);

    let mut q = h_meter[0] * h_meter[1];
    let qk = h_e_meter[0] * h_e_meter[1] - q;

    // For low antennas with known path parameters, C ~= 10 [ERL 79-ITS 67, page 3-8]
    if mode == MODE_P2P {
        q += 10.0;
    }

    let term1 = (1.0 + qk / q).sqrt(); // square root term in [ERL 79-ITS 67, Eqn 3.23]

    let d_ml_meter = d_hzn_meter[0] + d_hzn_meter[1]; // Maximum line-of-sight distance for actual path
    q = (term1 + (-theta_los * a_e_meter + d_ml_meter) / d_meter)
        * min(delta_h_d_meter * f_mhz / 47.7, 6283.2);

    // weighting factor [ERL 17-ITS 67, Eqn 3.23]
    let w = 25.1 / (25.1 + q.sqrt());

    w * a_se_db + (1.0 - w) * a_k_db + a_fo_db
}

// ---------------------------------------------------------------------------
// KnifeEdgeDiffraction.cpp

/// `KnifeEdgeDiffraction`: double knife-edge diffraction loss, dB.
#[must_use]
pub fn knife_edge_diffraction(
    d_meter: f64,
    f_mhz: f64,
    a_e_meter: f64,
    theta_los: f64,
    d_hzn_meter: &[f64; 2],
) -> f64 {
    let d_ml_meter = d_hzn_meter[0] + d_hzn_meter[1]; // Maximum line-of-sight distance for actual path
    let theta_nlos = d_meter / a_e_meter - theta_los; // Angular distance of diffraction region [Algorithm, Eqn 4.12]

    let d_nlos_meter = d_meter - d_ml_meter; // Diffraction distance, in meters

    // 1 / (4 pi) = 0.0795775
    // [TN101, Eqn I.7]
    let v_1 = 0.0795775 * (f_mhz / 47.7) * theta_nlos.powi(2) * d_hzn_meter[0] * d_nlos_meter
        / (d_nlos_meter + d_hzn_meter[0]);
    let v_2 = 0.0795775 * (f_mhz / 47.7) * theta_nlos.powi(2) * d_hzn_meter[1] * d_nlos_meter
        / (d_nlos_meter + d_hzn_meter[1]);

    fresnel_integral(v_1) + fresnel_integral(v_2) // [TN101, Eqn I.1]
}

// ---------------------------------------------------------------------------
// FresnelIntegral.cpp

/// `FresnelIntegral`: approximation to the ideal knife-edge diffraction loss, dB, as a
/// function of v squared.
#[must_use]
pub fn fresnel_integral(v2: f64) -> f64 {
    // Note: v2  is v^2, so 5.76 is actually comparing v to 2.4

    if v2 < 5.76 {
        6.02 + 9.11 * v2.sqrt() - 1.27 * v2 // [TN101v2, Eqn III.24b] and [ERL 79-ITS 67, Eqn 3.27a & 3.27b]
    } else {
        12.953 + 10.0 * v2.log10() // [TN101v2, Eqn III.24c] and [ERL 79-ITS 67, Eqn 3.27a & 3.27b]
    }
}

// ---------------------------------------------------------------------------
// SmoothEarthDiffraction.cpp

/// `SmoothEarthDiffraction`: smooth-earth diffraction loss by the Vogler three-radii
/// method, dB.
#[must_use]
pub fn smooth_earth_diffraction(
    d_meter: f64,
    f_mhz: f64,
    a_e_meter: f64,
    theta_los: f64,
    d_hzn_meter: &[f64; 2],
    h_e_meter: &[f64; 2],
    z_g: Complex,
) -> f64 {
    let mut a_meter = [0.0; 3];
    let mut d_km = [0.0; 3];
    let mut f_x_db = [0.0; 2];
    let mut k = [0.0; 3];
    let mut b_0 = [0.0; 3];
    let mut x_km = [0.0; 3];
    let mut c_0 = [0.0; 3];

    let theta_nlos = d_meter / a_e_meter - theta_los; // [Algorithm, Eqn 4.12]
    let d_ml_meter = d_hzn_meter[0] + d_hzn_meter[1]; // Maximum line-of-sight distance for actual path

    // compute 3 radii
    a_meter[0] = (d_meter - d_ml_meter) / (d_meter / a_e_meter - theta_los); // which is a_e__meter when theta_los = d_ML__meter / a_e__meter
    a_meter[1] = 0.5 * d_hzn_meter[0].powi(2) / h_e_meter[0]; // Compute the radius of the effective earth for terminal j using[Volger 1964, Eqn 3] re - arranged
    a_meter[2] = 0.5 * d_hzn_meter[1].powi(2) / h_e_meter[1]; // Compute the radius of the effective earth for terminal j using[Volger 1964, Eqn 3] re - arranged

    d_km[0] = (a_meter[0] * theta_nlos) / 1000.0; // angular distance of the "diffraction path"
    d_km[1] = d_hzn_meter[0] / 1000.0;
    d_km[2] = d_hzn_meter[1] / 1000.0;

    for i in 0..3 {
        // C_0 is the ratio of the 4/3 earth to effective earth (technically Vogler 1964 ratio is 4/3 to effective earth k value), all raised to the (1/3) power.
        // C_0 = (4 / 3k) ^ (1 / 3) [Vogler 1964, Eqn 2]
        c_0[i] = ((4.0 / 3.0) * A_0_METER / a_meter[i]).powf(THIRD);

        // [Vogler 1964, Eqn 6a / 7a]
        k[i] = 0.017778 * c_0[i] * f_mhz.powf(-THIRD) / z_g.abs();

        // compute B_0 for each radius
        // [Vogler 1964, Fig 4]
        b_0[i] = 1.607 - k[i];
    }

    // compute x__km for each radius [Vogler 1964, Eqn 2]
    x_km[1] = b_0[1] * c_0[1].powi(2) * f_mhz.powf(THIRD) * d_km[1];
    x_km[2] = b_0[2] * c_0[2].powi(2) * f_mhz.powf(THIRD) * d_km[2];
    x_km[0] = b_0[0] * c_0[0].powi(2) * f_mhz.powf(THIRD) * d_km[0] + x_km[1] + x_km[2];

    // compute height gain functions
    f_x_db[0] = height_function(x_km[1], k[1]);
    f_x_db[1] = height_function(x_km[2], k[2]);

    // compute distance function
    let g_x_db = 0.05751 * x_km[0] - 10.0 * x_km[0].log10(); // [TN101, Eqn 8.4] & [Volger 1964, Eqn 13]

    g_x_db - f_x_db[0] - f_x_db[1] - 20.0 // [Algorithm, Eqn 4.20] & [Volger 1964]
}

/// `HeightFunction`: height-gain function F(x, K) for smooth-earth diffraction, dB.
#[must_use]
pub fn height_function(x_km: f64, k: f64) -> f64 {
    let mut result;

    if x_km < 200.0 {
        let w = -k.ln();

        if k < 1e-5 || x_km * w.powi(3) > 5495.0 {
            result = -117.0;

            if x_km > 1.0 {
                result += 17.372 * x_km.ln();
            }
        } else {
            result = 2.5e-5 * x_km.powi(2) / k - 8.686 * w - 15.0;
        }
    } else {
        result = 0.05751 * x_km - 4.343 * x_km.ln();

        if x_km < 2000.0 {
            let w = 0.0134 * x_km * (-0.005 * x_km).exp();
            result = (1.0 - w) * result + w * (17.372 * x_km.ln() - 117.0);
        }
    }

    result
}

// ---------------------------------------------------------------------------
// LineOfSightLoss.cpp

/// `LineOfSightLoss`: loss in the line-of-sight region, dB.
#[must_use]
pub fn line_of_sight_loss(
    d_meter: f64,
    h_e_meter: &[f64; 2],
    z_g: Complex,
    delta_h_meter: f64,
    m_d: f64,
    a_d0: f64,
    d_sml_meter: f64,
    f_mhz: f64,
) -> f64 {
    let delta_h_d_meter = terrain_roughness(d_meter, delta_h_meter);

    let sigma_h_d_meter = sigma_h_function(delta_h_d_meter);

    // wavenumber, k
    let wn = f_mhz / 47.7;

    // [Algorithm, Eqn 4.46]
    let sin_psi = (h_e_meter[0] + h_e_meter[1])
        / (d_meter.powi(2) + (h_e_meter[0] + h_e_meter[1]).powi(2)).sqrt();

    // [Algorithm, Eqn 4.47]
    let sin_psi_c = Complex::new(sin_psi, 0.0);
    let mut r_e = ((sin_psi_c - z_g) / (sin_psi_c + z_g))
        .scale((-min(10.0, wn * sigma_h_d_meter * sin_psi)).exp());

    // q = Magnitude of R_e', [Algorithm, Eqn 4.48]
    let q = r_e.re.powi(2) + r_e.im.powi(2);
    if q < 0.25 || q < sin_psi {
        r_e = r_e.scale((sin_psi / q).sqrt());
    }

    // phase difference between rays, [Algorithm, Eqn 4.49]
    let mut delta_phi = wn * 2.0 * h_e_meter[0] * h_e_meter[1] / d_meter;

    // [Algorithm, Eqn 4.50]
    if delta_phi > PI / 2.0 {
        delta_phi = PI - (PI / 2.0).powi(2) / delta_phi;
    }

    // Two-ray attenuation
    let rr = Complex::new(delta_phi.cos(), -delta_phi.sin()) + r_e;
    let a_t_db = -10.0 * (rr.re.powi(2) + rr.im.powi(2)).log10();

    // Extended diffraction attenuation
    let a_d_db = m_d * d_meter + a_d0;

    // weighting factor
    let w = 1.0 / (1.0 + f_mhz * delta_h_meter / max(10e3, d_sml_meter));

    w * a_t_db + (1.0 - w) * a_d_db
}

// ---------------------------------------------------------------------------
// TroposcatterLoss.cpp

/// `FFunction`: the attenuation function F(theta * d), dB.
#[must_use]
pub fn f_function(td: f64) -> f64 {
    // constants from [Algorithm, 6.9]
    const A: [f64; 3] = [133.4, 104.6, 71.8];
    const B: [f64; 3] = [0.332e-3, 0.212e-3, 0.157e-3];
    const C: [f64; 3] = [-10.0, -2.5, 5.0];

    // select the set of values to use
    let i = if td <= 10e3 {
        0 // <= 10 km
    } else if td <= 70e3 {
        1 // 10 km to 70 km
    } else {
        2 // > 70 km
    };

    A[i] + B[i] * td + C[i] * td.log10() // [Algorithm, 6.9]
}

/// `TroposcatterLoss`: troposcatter loss, dB. `h0` carries the H_0() value between the
/// two calls made by [`longley_rice`]. Returns 1001 when the function is not defined.
pub fn troposcatter_loss(
    d_meter: f64,
    theta_hzn: &[f64; 2],
    d_hzn_meter: &[f64; 2],
    h_e_meter: &[f64; 2],
    a_e_meter: f64,
    n_s: f64,
    f_mhz: f64,
    theta_los: f64,
    h0: &mut f64,
) -> f64 {
    let mut h_0;

    // wavenumber, k
    let wn = f_mhz / 47.7;

    if *h0 > 15.0 {
        // short-circuit calculations if already greater than 15 dB
        h_0 = *h0;
    } else {
        let mut ad = d_hzn_meter[0] - d_hzn_meter[1];
        let mut rr = h_e_meter[1] / h_e_meter[0];

        if ad < 0.0 {
            // ensure correct frame of reference
            ad = -ad;
            rr = 1.0 / rr;
        }

        let theta = theta_hzn[0] + theta_hzn[1] + d_meter / a_e_meter; // angular distance, in radians

        // [TN101, Eqn 9.4a]
        let r_1 = 2.0 * wn * theta * h_e_meter[0];
        let r_2 = 2.0 * wn * theta * h_e_meter[1];

        if r_1 < 0.2 && r_2 < 0.2 {
            return 1001.0; // "If both r_1 and r_2 are less than 0.2 the function A_scat is not defined (or is infinite)" [Algorithm, page 11]
        }

        let mut s = (d_meter - ad) / (d_meter + ad); // asymmetry parameter

        // "In all of this, we truncate the values of s and q at 0.1 and 10" [Algorithm, page 16]
        let q = min(max(0.1, rr / s), 10.0); // TN101, Eqn 9.5
        s = max(0.1, s); // TN101, Eqn 9.5

        let h_0_meter = (d_meter - ad) * (d_meter + ad) * theta * 0.25 / d_meter; // height of cross-over, [Algorithm, 4.66] [TN101v1, 9.3b]

        const Z_0_METER: f64 = 1.7556e3; // Scale height, [Algorithm, 4.67]
        const Z_1_METER: f64 = 8.0e3; // [Algorithm, 4.67]
        let eta_s = (h_0_meter / Z_0_METER)
            * (1.0
                + (0.031 - n_s * 2.32e-3 + n_s.powi(2) * 5.67e-6)
                    * (-min(1.7, h_0_meter / Z_1_METER).powi(6)).exp()); // Scattering efficiency factor, eta_s [TN101 Eqn 9.3a]

        let h_00 = (h0_function(r_1, eta_s) + h0_function(r_2, eta_s)) / 2.0; // First term in TN101v1, Eqn 9.5
        let delta_h_0 = min(
            h_00,
            6.0 * (0.6 - max(eta_s, 1.0).log10()) * s.log10() * q.log10(),
        );

        h_0 = h_00 + delta_h_0; // TN101, Eqn 9.5
        h_0 = max(h_0, 0.0); // "If Delta_H_0 would make H_0 negative, use H_0 = 0" [TN101v1, p9.4]

        if eta_s < 1.0 {
            // if <=1, interpolate with the special case of eta_s = 0
            let sqrt2 = 2.0_f64.sqrt();
            h_0 = eta_s * h_0
                + (1.0 - eta_s)
                    * 10.0
                    * (((1.0 + sqrt2 / r_1) * (1.0 + sqrt2 / r_2)).powi(2) * (r_1 + r_2)
                        / (r_1 + r_2 + 2.0 * sqrt2))
                        .log10();
        }

        // "If, at d_5, calculations show that H_0 will exceed 15 dB, they are replaced by the value it has at d_6" [Algorithm, page 12]
        if h_0 > 15.0 && *h0 >= 0.0 {
            h_0 = *h0;
        }
    }

    *h0 = h_0;
    let th = d_meter / a_e_meter - theta_los;

    const D_0_METER: f64 = 40e3; // [Algorithm, 6.8]
    const H_METER: f64 = 47.7; // [Algorithm, 4.63]
    f_function(th * d_meter) + 10.0 * (wn * H_METER * th.powi(4)).log10()
        - 0.1 * (n_s - 301.0) * (-th * d_meter / D_0_METER).exp()
        + h_0 // [Algorithm, 4.63]
}

// ---------------------------------------------------------------------------
// H0Function.cpp

/// `H0Curve`: curve fit helper to approximate H_0(), dB. `j` is the eta_s curve index.
#[must_use]
pub fn h0_curve(j: i32, r: f64) -> f64 {
    // values from [Algorithm, 6.13]
    const A: [f64; 5] = [25.0, 80.0, 177.0, 395.0, 705.0];
    const B: [f64; 5] = [24.0, 45.0, 68.0, 80.0, 105.0];

    10.0 * (1.0 + at(&A, j) * (1.0 / r).powi(4) + at(&B, j) * (1.0 / r).powi(2)).log10() // related to TN101v2, Eqn III.49, but from [Algorithm, 6.13]
}

/// `H0Function`: troposcatter frequency gain function H_0(), dB [TN101v1, Ch 9.2].
#[must_use]
pub fn h0_function(r: f64, eta_s: f64) -> f64 {
    let eta_s = min(max(eta_s, 1.0), 5.0); // range 1 <= eta_s <= 5

    let i = eta_s as i32; // integer part of eta_s
    let q = eta_s - f64::from(i); // decimal part of eta_s

    let mut result = h0_curve(i - 1, r);

    if q != 0.0 {
        // interpolate with next curve, if needed
        result = (1.0 - q) * result + q * h0_curve(i, r);
    }

    result
}

// ---------------------------------------------------------------------------
// InverseComplementaryCumulativeDistributionFunction.cpp

/// `InverseComplementaryCumulativeDistributionFunction`: Abramowitz & Stegun formula
/// 26.2.23 (absolute error below 4.5e-4). `q` is a fraction, 0 < q < 1.
#[must_use]
pub fn inverse_complementary_cumulative_distribution_function(q: f64) -> f64 {
    const C_0: f64 = 2.515516;
    const C_1: f64 = 0.802853;
    const C_2: f64 = 0.010328;
    const D_1: f64 = 1.432788;
    const D_2: f64 = 0.189269;
    const D_3: f64 = 0.001308;

    let mut x = q;
    if q > 0.5 {
        x = 1.0 - x;
    }

    let t_x = (-2.0 * x.ln()).sqrt();

    let zeta_x = ((C_2 * t_x + C_1) * t_x + C_0) / (((D_3 * t_x + D_2) * t_x + D_1) * t_x + 1.0);

    let mut q_q = t_x - zeta_x;

    if q > 0.5 {
        q_q = -q_q;
    }

    q_q
}

// ---------------------------------------------------------------------------
// SigmaHFunction.cpp, TerrainRoughness.cpp

/// `SigmaHFunction`: RMS deviation of terrain within the first Fresnel zone, m
/// [ERL 79-ITS 67, Eqn 3.6a].
#[must_use]
pub fn sigma_h_function(delta_h_meter: f64) -> f64 {
    0.78 * delta_h_meter * (-0.5 * delta_h_meter.powf(0.25)).exp()
}

/// `TerrainRoughness`: terrain irregularity of a path of length `d__meter`, m
/// [ERL 79-ITS 67, Eqn 3].
#[must_use]
pub fn terrain_roughness(d_meter: f64, delta_h_meter: f64) -> f64 {
    delta_h_meter * (1.0 - 0.8 * (-d_meter / 50e3).exp())
}

// ---------------------------------------------------------------------------
// Variability.cpp

/// `Curve`: helper for TN101v2 Eqn III.69 & III.70, dB.
#[must_use]
pub fn curve(c1: f64, c2: f64, x1: f64, x2: f64, x3: f64, d_e_meter: f64) -> f64 {
    (c1 + c2 / (1.0 + ((d_e_meter - x2) / x3).powi(2))) * (d_e_meter / x1).powi(2)
        / (1.0 + (d_e_meter / x1).powi(2))
}

/// `Variability`: applies time, location and situation variability to the reference
/// attenuation; returns the attenuation relative to free space, dB. `time`, `location`
/// and `situation` are percentages; `climate` must be 1 to 7 and `mdvar` valid (see
/// [`validate_inputs`]); an out-of-range climate yields NaN.
pub fn variability(
    time: f64,
    location: f64,
    situation: f64,
    h_e_meter: &[f64; 2],
    delta_h_meter: f64,
    f_mhz: f64,
    d_meter: f64,
    a_ref_db: f64,
    climate: i32,
    mdvar: i32,
    warnings: &mut Warnings,
) -> f64 {
    // Asymptotic values from TN101, Fig 10.13
    // -> approximate to TN101v2 Eqn III.69 & III.70
    // -> to describe the curves for each climate
    const ALL_YEAR: [[f64; 7]; 5] = [
        [-9.67, -0.62, 1.26, -9.21, -0.62, -0.39, 3.15],
        [12.7, 9.19, 15.5, 9.05, 9.19, 2.86, 857.9],
        [
            144.9e3, 228.9e3, 262.6e3, 84.1e3, 228.9e3, 141.7e3, 2222.0e3,
        ],
        [
            190.3e3, 205.2e3, 185.2e3, 101.1e3, 205.2e3, 315.9e3, 164.8e3,
        ],
        [133.8e3, 143.6e3, 99.8e3, 98.6e3, 143.6e3, 167.4e3, 116.3e3],
    ];

    const BSM1: [f64; 7] = [2.13, 2.66, 6.11, 1.98, 2.68, 6.86, 8.51];
    const BSM2: [f64; 7] = [159.5, 7.67, 6.65, 13.11, 7.16, 10.38, 169.8];
    const XSM1: [f64; 7] = [762.2e3, 100.4e3, 138.2e3, 139.1e3, 93.7e3, 187.8e3, 609.8e3];
    const XSM2: [f64; 7] = [
        123.6e3, 172.5e3, 242.2e3, 132.7e3, 186.8e3, 169.6e3, 119.9e3,
    ];
    const XSM3: [f64; 7] = [94.5e3, 136.4e3, 178.6e3, 193.5e3, 133.5e3, 108.9e3, 106.6e3];

    const BSP1: [f64; 7] = [2.11, 6.87, 10.08, 3.68, 4.75, 8.58, 8.43];
    const BSP2: [f64; 7] = [102.3, 15.53, 9.60, 159.3, 8.12, 13.97, 8.19];
    const XSP1: [f64; 7] = [636.9e3, 138.7e3, 165.3e3, 464.4e3, 93.2e3, 216.0e3, 136.2e3];
    const XSP2: [f64; 7] = [134.8e3, 143.7e3, 225.7e3, 93.1e3, 135.9e3, 152.0e3, 188.5e3];
    const XSP3: [f64; 7] = [95.6e3, 98.6e3, 129.7e3, 94.2e3, 113.4e3, 122.7e3, 122.9e3];

    const C_D: [f64; 7] = [1.224, 0.801, 1.380, 1.000, 1.224, 1.518, 1.518]; // [Algorithm, Table 5.1], C_d
    const Z_D: [f64; 7] = [1.282, 2.161, 1.282, 20.0, 1.282, 1.282, 1.282]; // [Algorithm, Table 5.1], z_d

    const BFM1: [f64; 7] = [1.0, 1.0, 1.0, 1.0, 0.92, 1.0, 1.0];
    const BFM2: [f64; 7] = [0.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0];
    const BFM3: [f64; 7] = [0.0, 0.0, 0.0, 0.0, 1.77, 0.0, 0.0];

    const BFP1: [f64; 7] = [1.0, 0.93, 1.0, 0.93, 0.93, 1.0, 1.0];
    const BFP2: [f64; 7] = [0.0, 0.31, 0.0, 0.19, 0.31, 0.0, 0.0];
    const BFP3: [f64; 7] = [0.0, 2.00, 0.0, 1.79, 2.00, 0.0, 0.0];

    let mut z_t = inverse_complementary_cumulative_distribution_function(time / 100.0);
    let mut z_l = inverse_complementary_cumulative_distribution_function(location / 100.0);
    let z_s = inverse_complementary_cumulative_distribution_function(situation / 100.0);

    let climate_idx = climate - 1; // 0-based indexes

    let wn = f_mhz / 47.7;

    // compute the effective distance
    let d_ex_meter = (2.0 * A_9000_METER * h_e_meter[0]).sqrt()
        + (2.0 * A_9000_METER * h_e_meter[1]).sqrt()
        + (575.7e12 / wn).powf(THIRD); // [Algorithm, Eqn 5.3]

    let d_e_meter = if d_meter < d_ex_meter {
        130e3 * d_meter / d_ex_meter
    } else {
        130e3 + d_meter - d_ex_meter
    };

    //////////////////////////////////
    // situation variability calcs

    // if mdvar >= 20, then "Direct situation variability is to be eliminated as it should when
    //                       considering interference problems.  Note that there may still be a
    //                       small residual situation variability" [Hufford, 1982]
    let mut mdvar_internal = mdvar; // Create an internal copy to modify
    let plus20 = mdvar_internal >= 20;
    if plus20 {
        mdvar_internal -= 20;
    }

    let sigma_s = if plus20 {
        0.0
    } else {
        let d_scale_meter = 100e3; // Scale distance, D = 100 km
        5.0 + 3.0 * (-d_e_meter / d_scale_meter).exp() // [Algorithm, Eqn 5.10]
    };

    //
    //////////////////////////////////

    let plus10 = mdvar_internal >= 10;
    if plus10 {
        mdvar_internal -= 10;
    }

    let v_med_db = curve(
        at(&ALL_YEAR[0], climate_idx),
        at(&ALL_YEAR[1], climate_idx),
        at(&ALL_YEAR[2], climate_idx),
        at(&ALL_YEAR[3], climate_idx),
        at(&ALL_YEAR[4], climate_idx),
        d_e_meter,
    );

    if mdvar_internal == SINGLE_MESSAGE_MODE {
        z_t = z_s;
        z_l = z_s;
    } else if mdvar_internal == ACCIDENTAL_MODE {
        z_l = z_s;
    } else if mdvar_internal == MOBILE_MODE {
        z_l = z_t;
    }
    // else using Broadcast Mode (no additional operations)

    if z_t.abs() > 3.10 || z_l.abs() > 3.10 || z_s.abs() > 3.10 {
        *warnings |= Warnings::EXTREME_VARIABILITIES;
    }

    //////////////////////////////////
    // location variability calcs

    let sigma_l = if plus10 {
        0.0
    } else {
        let delta_h_d_meter = terrain_roughness(d_meter, delta_h_meter);

        10.0 * wn * delta_h_d_meter / (wn * delta_h_d_meter + 13.0) // Context of [Algorithm, Eqn 5.9]
    };
    let y_l = sigma_l * z_l;

    //
    //////////////////////////////////

    //////////////////////////////////
    // time variability calcs

    let q = (0.133 * wn).ln();
    let g_minus = at(&BFM1, climate_idx)
        + at(&BFM2, climate_idx) / ((at(&BFM3, climate_idx) * q).powi(2) + 1.0);
    let g_plus = at(&BFP1, climate_idx)
        + at(&BFP2, climate_idx) / ((at(&BFP3, climate_idx) * q).powi(2) + 1.0);

    let sigma_t_minus = curve(
        at(&BSM1, climate_idx),
        at(&BSM2, climate_idx),
        at(&XSM1, climate_idx),
        at(&XSM2, climate_idx),
        at(&XSM3, climate_idx),
        d_e_meter,
    ) * g_minus;
    let sigma_t_plus = curve(
        at(&BSP1, climate_idx),
        at(&BSP2, climate_idx),
        at(&XSP1, climate_idx),
        at(&XSP2, climate_idx),
        at(&XSP3, climate_idx),
        d_e_meter,
    ) * g_plus;

    let sigma_td = at(&C_D, climate_idx) * sigma_t_plus;
    let tgtd = (sigma_t_plus - sigma_td) * at(&Z_D, climate_idx);

    let sigma_t = if z_t < 0.0 {
        sigma_t_minus
    } else if z_t <= at(&Z_D, climate_idx) {
        sigma_t_plus
    } else {
        sigma_td + tgtd / z_t
    };
    let y_t = sigma_t * z_t;

    //
    /////////////////////////////////

    let y_s_temp =
        sigma_s.powi(2) + y_t.powi(2) / (7.8 + z_s.powi(2)) + y_l.powi(2) / (24.0 + z_s.powi(2)); // Part of [Algorithm, Eqn 5.11]

    let y_r;
    let y_s;
    if mdvar_internal == SINGLE_MESSAGE_MODE {
        y_r = 0.0;
        y_s = (sigma_t.powi(2) + sigma_l.powi(2) + y_s_temp).sqrt() * z_s;
    } else if mdvar_internal == ACCIDENTAL_MODE {
        y_r = y_t;
        y_s = (sigma_l.powi(2) + y_s_temp).sqrt() * z_s;
    } else if mdvar_internal == MOBILE_MODE {
        y_r = (sigma_t.powi(2) + sigma_l.powi(2)).sqrt() * z_t;
        y_s = y_s_temp.sqrt() * z_s;
    } else {
        // BROADCAST_MODE
        y_r = y_t + y_l;
        y_s = y_s_temp.sqrt() * z_s;
    }

    let mut result = a_ref_db - v_med_db - y_r - y_s;

    // [Algorithm, Eqn 52]
    if result < 0.0 {
        result = result * (29.0 - result) / (29.0 - 10.0 * result);
    }

    result
}
