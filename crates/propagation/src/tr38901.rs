//! 3GPP TR 38.901 section 7.4.1 path loss (Table 7.4.1-1) and section 7.4.2 LOS
//! probability (Table 7.4.2-1) for RMa, UMa and UMi street canyon.
//!
//! The plain functions take the 2D distance in metres, the carrier frequency in Hz and
//! antenna heights above ground in metres and return median loss in dB, exactly as
//! written in the tables (which use `c = 3.0e8 m/s`). The [`Tr38901`] struct wraps them
//! as a [`PathModel`].

use serde::{Deserialize, Serialize};

use crate::{PathInput, PathModel, PathResult, PropError, Validity, free_space_loss_db, rng};

/// Speed of light as used in TR 38.901, m/s.
const C_3GPP: f64 = 3.0e8;

/// Deployment scenario.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Scenario {
    /// Rural macro.
    RMa,
    /// Urban macro (base station above rooftops).
    UMa,
    /// Urban micro, street canyon (base station below rooftops).
    UMi,
}

/// How the LOS / NLOS state of a statistical model is chosen.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LosMode {
    /// Always line of sight.
    Los,
    /// Always non line of sight.
    Nlos,
    /// Probability-weighted mean of the LOS and NLOS losses in dB:
    /// `P * PL_los + (1 - P) * PL_nlos`. A planning average, not a physical state.
    Expected,
    /// Draw the state once per link from the LOS probability, using this seed mixed with
    /// the endpoints and frequency (same link, same state).
    Sampled {
        /// Caller's seed.
        seed: u64,
    },
    /// Use terrain clearance from the attached profile (k = 4/3). Fails without a
    /// profile. Buildings are not in a terrain profile, so this is optimistic in cities.
    Terrain,
}

/// Which end of the link is the base station.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BsEnd {
    /// The transmitter.
    Tx,
    /// The receiver.
    Rx,
    /// Whichever antenna is higher above ground.
    Higher,
    /// Whichever antenna is lower above ground (aerial links: the drone is the terminal).
    Lower,
}

impl BsEnd {
    /// Returns `(h_bs, h_ut)` in metres above ground.
    pub(crate) fn heights(self, input: &PathInput) -> (f64, f64) {
        let (t, r) = (input.tx.height_agl_m, input.rx.height_agl_m);
        match self {
            BsEnd::Tx => (t, r),
            BsEnd::Rx => (r, t),
            BsEnd::Higher => (t.max(r), t.min(r)),
            BsEnd::Lower => (t.min(r), t.max(r)),
        }
    }
}

/// Resolves a [`LosMode`] to a fixed state (`Some`) or to "weighted mean" (`None`).
pub(crate) fn resolve_los(
    mode: LosMode,
    p_los: f64,
    input: &PathInput,
    model: &str,
) -> Result<Option<bool>, PropError> {
    Ok(match mode {
        LosMode::Los => Some(true),
        LosMode::Nlos => Some(false),
        LosMode::Expected => None,
        LosMode::Sampled { seed } => Some(rng::for_link(seed, input).uniform() < p_los),
        LosMode::Terrain => Some(
            input
                .terrain_los(terrain::curvature::DEFAULT_K)
                .ok_or_else(|| PropError::MissingProfile(format!("{model} (LosMode::Terrain)")))?,
        ),
    })
}

fn fc_ghz(fc_hz: f64) -> f64 {
    fc_hz / 1e9
}

// ------------------------------------------------------------------------------- RMa

/// RMa breakpoint distance `2 pi h_BS h_UT f_c / c`, metres.
pub fn rma_breakpoint_m(fc_hz: f64, h_bs_m: f64, h_ut_m: f64) -> f64 {
    2.0 * std::f64::consts::PI * h_bs_m * h_ut_m * fc_hz / C_3GPP
}

fn rma_pl1(d3d: f64, fc_hz: f64, h: f64) -> f64 {
    let h172 = h.powf(1.72);
    20.0 * (40.0 * std::f64::consts::PI * d3d * fc_ghz(fc_hz) / 3.0).log10()
        + (0.03 * h172).min(10.0) * d3d.log10()
        - (0.044 * h172).min(14.77)
        + 0.002 * h.log10() * d3d
}

/// RMa LOS path loss, dB. `h_m` is the average building height (default 5 m).
pub fn rma_los_db(d2d_m: f64, fc_hz: f64, h_bs_m: f64, h_ut_m: f64, h_m: f64) -> f64 {
    let dh = h_bs_m - h_ut_m;
    let d3d = d2d_m.hypot(dh);
    let d_bp = rma_breakpoint_m(fc_hz, h_bs_m, h_ut_m);
    if d2d_m <= d_bp || d_bp <= 0.0 {
        rma_pl1(d3d, fc_hz, h_m)
    } else {
        // Note 5 of the table: PL2 = PL1(d_BP) + 40 log10(d3D / d_BP).
        rma_pl1(d_bp, fc_hz, h_m) + 40.0 * (d3d / d_bp).log10()
    }
}

/// RMa NLOS path loss, dB: `max(PL_LOS, PL'_NLOS)`. `w_m` is the average street width
/// (default 20 m), `h_m` the average building height (default 5 m).
pub fn rma_nlos_db(d2d_m: f64, fc_hz: f64, h_bs_m: f64, h_ut_m: f64, h_m: f64, w_m: f64) -> f64 {
    let d3d = d2d_m.hypot(h_bs_m - h_ut_m);
    let pl = 161.04 - 7.1 * w_m.log10() + 7.5 * h_m.log10()
        - (24.37 - 3.7 * (h_m / h_bs_m).powi(2)) * h_bs_m.log10()
        + (43.42 - 3.1 * h_bs_m.log10()) * (d3d.log10() - 3.0)
        + 20.0 * fc_ghz(fc_hz).log10()
        - (3.2 * (11.75 * h_ut_m).log10().powi(2) - 4.97);
    pl.max(rma_los_db(d2d_m, fc_hz, h_bs_m, h_ut_m, h_m))
}

/// RMa LOS probability.
pub fn rma_los_probability(d2d_m: f64) -> f64 {
    if d2d_m <= 10.0 {
        1.0
    } else {
        (-(d2d_m - 10.0) / 1000.0).exp()
    }
}

// ------------------------------------------------------------------------ UMa and UMi

/// UMa / UMi breakpoint distance `4 h'_BS h'_UT f_c / c` with `h' = h - h_E`, metres.
/// `h_E` is 1 m (see `MODELS.md` for the UMa simplification).
pub fn urban_breakpoint_m(fc_hz: f64, h_bs_m: f64, h_ut_m: f64) -> f64 {
    const H_E: f64 = 1.0;
    4.0 * (h_bs_m - H_E).max(0.0) * (h_ut_m - H_E).max(0.0) * fc_hz / C_3GPP
}

fn urban_los(d2d: f64, fc_hz: f64, h_bs: f64, h_ut: f64, a: f64, n1: f64, k2: f64) -> f64 {
    let dh = h_bs - h_ut;
    let d3d = d2d.hypot(dh);
    let d_bp = urban_breakpoint_m(fc_hz, h_bs, h_ut);
    let f = 20.0 * fc_ghz(fc_hz).log10();
    if d2d <= d_bp {
        a + n1 * d3d.log10() + f
    } else {
        a + 40.0 * d3d.log10() + f - k2 * (d_bp * d_bp + dh * dh).log10()
    }
}

/// UMa LOS path loss, dB.
pub fn uma_los_db(d2d_m: f64, fc_hz: f64, h_bs_m: f64, h_ut_m: f64) -> f64 {
    urban_los(d2d_m, fc_hz, h_bs_m, h_ut_m, 28.0, 22.0, 9.0)
}

/// UMa NLOS path loss, dB: `max(PL_LOS, PL'_NLOS)`.
pub fn uma_nlos_db(d2d_m: f64, fc_hz: f64, h_bs_m: f64, h_ut_m: f64) -> f64 {
    let d3d = d2d_m.hypot(h_bs_m - h_ut_m);
    let pl = 13.54 + 39.08 * d3d.log10() + 20.0 * fc_ghz(fc_hz).log10() - 0.6 * (h_ut_m - 1.5);
    pl.max(uma_los_db(d2d_m, fc_hz, h_bs_m, h_ut_m))
}

/// UMa LOS probability (depends on the terminal height above 13 m).
pub fn uma_los_probability(d2d_m: f64, h_ut_m: f64) -> f64 {
    if d2d_m <= 18.0 {
        return 1.0;
    }
    let c = if h_ut_m <= 13.0 {
        0.0
    } else {
        ((h_ut_m.min(23.0) - 13.0) / 10.0).powf(1.5)
    };
    let base = 18.0 / d2d_m + (-d2d_m / 63.0).exp() * (1.0 - 18.0 / d2d_m);
    (base * (1.0 + c * 1.25 * (d2d_m / 100.0).powi(3) * (-d2d_m / 150.0).exp())).min(1.0)
}

/// UMi street-canyon LOS path loss, dB.
pub fn umi_los_db(d2d_m: f64, fc_hz: f64, h_bs_m: f64, h_ut_m: f64) -> f64 {
    urban_los(d2d_m, fc_hz, h_bs_m, h_ut_m, 32.4, 21.0, 9.5)
}

/// UMi street-canyon NLOS path loss, dB: `max(PL_LOS, PL'_NLOS)`.
pub fn umi_nlos_db(d2d_m: f64, fc_hz: f64, h_bs_m: f64, h_ut_m: f64) -> f64 {
    let d3d = d2d_m.hypot(h_bs_m - h_ut_m);
    let pl = 35.3 * d3d.log10() + 22.4 + 21.3 * fc_ghz(fc_hz).log10() - 0.3 * (h_ut_m - 1.5);
    pl.max(umi_los_db(d2d_m, fc_hz, h_bs_m, h_ut_m))
}

/// UMi street-canyon LOS probability.
pub fn umi_los_probability(d2d_m: f64) -> f64 {
    if d2d_m <= 18.0 {
        1.0
    } else {
        18.0 / d2d_m + (-d2d_m / 36.0).exp() * (1.0 - 18.0 / d2d_m)
    }
}

/// Shadow-fading standard deviation from Table 7.4.1-1, dB. `beyond_breakpoint` matters
/// only for RMa LOS (4 dB before the breakpoint, 6 dB after).
pub fn shadow_sigma_db(scenario: Scenario, los: bool, beyond_breakpoint: bool) -> f64 {
    match (scenario, los) {
        (Scenario::RMa, true) => {
            if beyond_breakpoint {
                6.0
            } else {
                4.0
            }
        }
        (Scenario::RMa, false) => 8.0,
        (Scenario::UMa, true) | (Scenario::UMi, true) => 4.0,
        (Scenario::UMa, false) => 6.0,
        (Scenario::UMi, false) => 7.82,
    }
}

/// TR 38.901 path loss as a [`PathModel`]. Returns the median (no shadow fading drawn);
/// the applicable sigma is reported in the notes.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Tr38901 {
    /// Scenario.
    pub scenario: Scenario,
    /// LOS state selection.
    pub los: LosMode,
    /// Which end is the base station.
    pub bs: BsEnd,
    /// RMa only: average building height `h`, metres (5 to 50, default 5).
    pub building_height_m: f64,
    /// RMa only: average street width `W`, metres (5 to 50, default 20).
    pub street_width_m: f64,
}

impl Tr38901 {
    /// Scenario with probability-weighted LOS, the higher antenna as base station and
    /// the default RMa building height and street width.
    pub fn new(scenario: Scenario) -> Self {
        Self {
            scenario,
            los: LosMode::Expected,
            bs: BsEnd::Higher,
            building_height_m: 5.0,
            street_width_m: 20.0,
        }
    }

    /// Sets the LOS mode.
    #[must_use]
    pub fn with_los(mut self, los: LosMode) -> Self {
        self.los = los;
        self
    }

    /// Sets which end is the base station.
    #[must_use]
    pub fn with_bs(mut self, bs: BsEnd) -> Self {
        self.bs = bs;
        self
    }

    /// `(PL_los, PL_nlos, P_los)` for this scenario.
    pub fn losses_db(&self, d2d_m: f64, fc_hz: f64, h_bs_m: f64, h_ut_m: f64) -> (f64, f64, f64) {
        match self.scenario {
            Scenario::RMa => (
                rma_los_db(d2d_m, fc_hz, h_bs_m, h_ut_m, self.building_height_m),
                rma_nlos_db(
                    d2d_m,
                    fc_hz,
                    h_bs_m,
                    h_ut_m,
                    self.building_height_m,
                    self.street_width_m,
                ),
                rma_los_probability(d2d_m),
            ),
            Scenario::UMa => (
                uma_los_db(d2d_m, fc_hz, h_bs_m, h_ut_m),
                uma_nlos_db(d2d_m, fc_hz, h_bs_m, h_ut_m),
                uma_los_probability(d2d_m, h_ut_m),
            ),
            Scenario::UMi => (
                umi_los_db(d2d_m, fc_hz, h_bs_m, h_ut_m),
                umi_nlos_db(d2d_m, fc_hz, h_bs_m, h_ut_m),
                umi_los_probability(d2d_m),
            ),
        }
    }
}

/// Builds the result shared by the two 3GPP models.
#[allow(clippy::too_many_arguments)]
pub(crate) fn finish(
    model: &str,
    label: &str,
    input: &PathInput,
    d2: f64,
    d3: f64,
    (pl_los, pl_nlos, p_los): (f64, f64, f64),
    state: Option<bool>,
    (sigma_los, sigma_nlos): (f64, f64),
) -> PathResult {
    let (loss, los, what, sigma) = match state {
        Some(true) => (pl_los, true, "LOS", sigma_los),
        Some(false) => (pl_nlos, false, "NLOS", sigma_nlos),
        None => (
            p_los * pl_los + (1.0 - p_los) * pl_nlos,
            p_los >= 0.5,
            "LOS/NLOS probability-weighted mean",
            p_los * sigma_los + (1.0 - p_los) * sigma_nlos,
        ),
    };
    let mut r = PathResult::new(d2, d3, los);
    let fspl = free_space_loss_db(d3, input.freq_hz);
    r.add("free_space", fspl);
    r.add(format!("{model}_excess"), loss - fspl);
    r.notes.push(format!(
        "{model}: {label} {what}, P(LOS) = {p_los:.3}, median loss, shadow fading sigma {sigma:.1} dB not applied"
    ));
    r
}

impl PathModel for Tr38901 {
    fn name(&self) -> &str {
        match self.scenario {
            Scenario::RMa => "tr38901_rma",
            Scenario::UMa => "tr38901_uma",
            Scenario::UMi => "tr38901_umi",
        }
    }

    fn path_loss(&self, input: &PathInput) -> Result<PathResult, PropError> {
        let (d2, d3) = input.checked_distances()?;
        let (h_bs, h_ut) = self.bs.heights(input);
        if h_bs <= 0.0 || h_ut <= 0.0 {
            return Err(PropError::InvalidInput(
                "TR 38.901 needs both antennas above the ground".into(),
            ));
        }
        // The formulas are functions of the 2D distance and the two heights above
        // ground; a 2D distance under 1 m is held at 1 m to keep the logarithms finite.
        let d2c = d2.max(1.0);
        let losses = self.losses_db(d2c, input.freq_hz, h_bs, h_ut);
        let state = resolve_los(self.los, losses.2, input, self.name())?;
        let beyond_bp =
            self.scenario == Scenario::RMa && d2c > rma_breakpoint_m(input.freq_hz, h_bs, h_ut);
        let sigmas = (
            shadow_sigma_db(self.scenario, true, beyond_bp),
            shadow_sigma_db(self.scenario, false, beyond_bp),
        );
        let mut r = finish(
            self.name(),
            &format!("{:?}", self.scenario),
            input,
            d2,
            d3,
            losses,
            state,
            sigmas,
        );
        let v = self.validity();
        v.annotate(self.name(), input.freq_hz, d2, &mut r);
        for (what, h, range) in [("h_BS", h_bs, v.bs_height_m), ("h_UT", h_ut, v.ut_height_m)] {
            if let Some((lo, hi)) = range
                && (h < lo || h > hi)
            {
                r.notes.push(format!(
                    "{}: {what} = {h:.1} m is outside the model range {lo} to {hi} m",
                    self.name()
                ));
            }
        }
        if input.profile.is_some() && self.los != LosMode::Terrain {
            r.notes.push(format!(
                "{}: statistical model, terrain profile not used for loss",
                self.name()
            ));
        }
        Ok(r)
    }

    fn validity(&self) -> Validity {
        match self.scenario {
            Scenario::RMa => Validity {
                freq_hz: (0.5e9, 30e9),
                distance_m: (10.0, 10_000.0),
                bs_height_m: Some((10.0, 150.0)),
                ut_height_m: Some((1.0, 10.0)),
                notes: "3GPP TR 38.901 Table 7.4.1-1 RMa; NLOS defined to 5 km; h 5 to 50 m, \
                        W 5 to 50 m"
                    .into(),
            },
            Scenario::UMa => Validity {
                freq_hz: (0.5e9, 100e9),
                distance_m: (10.0, 5_000.0),
                bs_height_m: Some((25.0, 25.0)),
                ut_height_m: Some((1.5, 22.5)),
                notes: "3GPP TR 38.901 Table 7.4.1-1 UMa; table assumes h_BS = 25 m; \
                        environment height h_E fixed at 1 m"
                    .into(),
            },
            Scenario::UMi => Validity {
                freq_hz: (0.5e9, 100e9),
                distance_m: (10.0, 5_000.0),
                bs_height_m: Some((10.0, 10.0)),
                ut_height_m: Some((1.5, 22.5)),
                notes: "3GPP TR 38.901 Table 7.4.1-1 UMi street canyon; table assumes \
                        h_BS = 10 m"
                    .into(),
            },
        }
    }
}
