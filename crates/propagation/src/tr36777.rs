//! 3GPP TR 36.777 Annex B: path loss (Table B-2) and LOS probability (Table B-1) for
//! aerial vehicles (UAVs) served by terrestrial base stations.
//!
//! Above a scenario-specific terminal height the report gives new formulas; below it the
//! TR 38.901 terrestrial models apply. The plain functions return `None` outside the
//! height range in which Annex B defines them; [`Tr36777`] picks the right branch.

use serde::{Deserialize, Serialize};

use crate::{
    PathInput, PathModel, PathResult, PropError, Validity, free_space_loss_db,
    tr38901::{self, BsEnd, LosMode, Scenario, resolve_los},
};

/// Aerial-vehicle scenario.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum AerialScenario {
    /// Rural macro with aerial vehicles (base station 35 m).
    RmaAv,
    /// Urban macro with aerial vehicles (base station 25 m).
    UmaAv,
    /// Urban micro with aerial vehicles (base station 10 m).
    UmiAv,
}

impl AerialScenario {
    /// The terrestrial scenario used below the aerial height range.
    pub fn terrestrial(self) -> Scenario {
        match self {
            AerialScenario::RmaAv => Scenario::RMa,
            AerialScenario::UmaAv => Scenario::UMa,
            AerialScenario::UmiAv => Scenario::UMi,
        }
    }

    /// Terminal height above which the Annex B **LOS** formulas and LOS probability
    /// apply, metres (10 for RMa-AV, 22.5 for UMa-AV and UMi-AV).
    pub fn aerial_min_height_m(self) -> f64 {
        match self {
            AerialScenario::RmaAv => 10.0,
            AerialScenario::UmaAv | AerialScenario::UmiAv => 22.5,
        }
    }

    /// Terminal height above which the LOS probability is 100 %, metres (40 for RMa-AV,
    /// 100 for UMa-AV, none below 300 for UMi-AV).
    pub fn always_los_height_m(self) -> f64 {
        match self {
            AerialScenario::RmaAv => 40.0,
            AerialScenario::UmaAv => 100.0,
            AerialScenario::UmiAv => MAX_HEIGHT_M,
        }
    }

    /// Largest 2D distance covered, metres (10 km RMa-AV, 4 km UMa-AV and UMi-AV).
    pub fn max_distance_m(self) -> f64 {
        match self {
            AerialScenario::RmaAv => 10_000.0,
            AerialScenario::UmaAv | AerialScenario::UmiAv => 4_000.0,
        }
    }
}

/// Upper limit of the terminal heights studied in TR 36.777, metres.
pub const MAX_HEIGHT_M: f64 = 300.0;

fn log_40pi_fc_3(fc_hz: f64) -> f64 {
    20.0 * (40.0 * std::f64::consts::PI * (fc_hz / 1e9) / 3.0).log10()
}

/// Annex B LOS probability for a terminal at `h_ut_m`, or `None` when the height is at
/// or below the aerial range (use TR 38.901 there). Heights above 300 m are evaluated as
/// 300 m.
pub fn av_los_probability(scenario: AerialScenario, d2d_m: f64, h_ut_m: f64) -> Option<f64> {
    if h_ut_m <= scenario.aerial_min_height_m() {
        return None;
    }
    if h_ut_m > scenario.always_los_height_m() {
        return Some(1.0);
    }
    let lh = h_ut_m.min(MAX_HEIGHT_M).log10();
    let (d1, p1) = match scenario {
        AerialScenario::RmaAv => (
            (1350.8 * lh - 1602.0).max(18.0),
            (15021.0 * lh - 16053.0).max(1000.0),
        ),
        AerialScenario::UmaAv => ((460.0 * lh - 700.0).max(18.0), 4300.0 * lh - 3800.0),
        AerialScenario::UmiAv => ((294.05 * lh - 432.94).max(18.0), 233.98 * lh - 0.95),
    };
    Some(if d2d_m <= d1 {
        1.0
    } else {
        d1 / d2d_m + (-d2d_m / p1).exp() * (1.0 - d1 / d2d_m)
    })
}

/// Annex B LOS path loss, dB, or `None` when `h_ut_m` is at or below the aerial range.
pub fn av_los_db(scenario: AerialScenario, d3d_m: f64, fc_hz: f64, h_ut_m: f64) -> Option<f64> {
    if h_ut_m <= scenario.aerial_min_height_m() {
        return None;
    }
    let lh = h_ut_m.log10();
    let ld = d3d_m.log10();
    let lf = 20.0 * (fc_hz / 1e9).log10();
    Some(match scenario {
        AerialScenario::RmaAv => (23.9 - 1.8 * lh).max(20.0) * ld + log_40pi_fc_3(fc_hz),
        AerialScenario::UmaAv => 28.0 + 22.0 * ld + lf,
        AerialScenario::UmiAv => {
            (30.9 + (22.25 - 0.5 * lh) * ld + lf).max(free_space_loss_db(d3d_m, fc_hz))
        }
    })
}

/// Annex B NLOS path loss, dB, or `None` when `h_ut_m` is at or below the height where
/// the aerial NLOS formula starts (10 m for RMa-AV and UMa-AV, 22.5 m for UMi-AV).
pub fn av_nlos_db(scenario: AerialScenario, d3d_m: f64, fc_hz: f64, h_ut_m: f64) -> Option<f64> {
    let min_h = match scenario {
        AerialScenario::RmaAv | AerialScenario::UmaAv => 10.0,
        AerialScenario::UmiAv => 22.5,
    };
    if h_ut_m <= min_h {
        return None;
    }
    let lh = h_ut_m.log10();
    let ld = d3d_m.log10();
    Some(match scenario {
        AerialScenario::RmaAv => {
            let nlos = -12.0 + (35.0 - 5.3 * lh) * ld + log_40pi_fc_3(fc_hz);
            nlos.max(av_los_db(scenario, d3d_m, fc_hz, h_ut_m)?)
        }
        AerialScenario::UmaAv => -17.5 + (46.0 - 7.0 * lh) * ld + log_40pi_fc_3(fc_hz),
        AerialScenario::UmiAv => {
            let nlos = 32.4 + (43.2 - 7.6 * lh) * ld + 20.0 * (fc_hz / 1e9).log10();
            nlos.max(av_los_db(scenario, d3d_m, fc_hz, h_ut_m)?)
        }
    })
}

/// Annex B shadow-fading standard deviation, dB, for aerial heights.
pub fn av_shadow_sigma_db(scenario: AerialScenario, los: bool, h_ut_m: f64) -> f64 {
    match (scenario, los) {
        (AerialScenario::RmaAv, true) => 4.2 * (-0.0046 * h_ut_m).exp(),
        (AerialScenario::UmaAv, true) => 4.64 * (-0.0066 * h_ut_m).exp(),
        (AerialScenario::UmiAv, true) => (5.0 * (-0.01 * h_ut_m).exp()).max(2.0),
        (AerialScenario::RmaAv, false) | (AerialScenario::UmaAv, false) => 6.0,
        (AerialScenario::UmiAv, false) => 8.0,
    }
}

/// TR 36.777 aerial-vehicle path loss as a [`PathModel`]. Median loss; the shadow-fading
/// sigma is reported in the notes.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Tr36777 {
    /// Scenario.
    pub scenario: AerialScenario,
    /// LOS state selection.
    pub los: LosMode,
    /// Which end is the base station (default: the lower antenna, so the aircraft is the
    /// terminal).
    pub bs: BsEnd,
}

impl Tr36777 {
    /// Scenario with probability-weighted LOS and the lower antenna as base station.
    pub fn new(scenario: AerialScenario) -> Self {
        Self {
            scenario,
            los: LosMode::Expected,
            bs: BsEnd::Lower,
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
}

impl PathModel for Tr36777 {
    fn name(&self) -> &str {
        match self.scenario {
            AerialScenario::RmaAv => "tr36777_rma_av",
            AerialScenario::UmaAv => "tr36777_uma_av",
            AerialScenario::UmiAv => "tr36777_umi_av",
        }
    }

    fn path_loss(&self, input: &PathInput) -> Result<PathResult, PropError> {
        let (d2, d3) = input.checked_distances()?;
        let (h_bs, h_ut) = self.bs.heights(input);
        if h_bs <= 0.0 || h_ut <= 0.0 {
            return Err(PropError::InvalidInput(
                "TR 36.777 needs both antennas above the ground".into(),
            ));
        }
        let s = self.scenario;
        let fc = input.freq_hz;
        let d2c = d2.max(1.0);
        // Slant distance from the heights above ground, as the report defines it.
        let d3c = d2c.hypot(h_bs - h_ut);
        let ground = tr38901::Tr38901::new(s.terrestrial()).losses_db(d2c, fc, h_bs, h_ut);
        let pl_los = av_los_db(s, d3c, fc, h_ut).unwrap_or(ground.0);
        let pl_nlos = av_nlos_db(s, d3c, fc, h_ut).unwrap_or(ground.1);
        let p_los = av_los_probability(s, d2c, h_ut).unwrap_or(ground.2);
        let aerial = h_ut > s.aerial_min_height_m();
        let state = resolve_los(self.los, p_los, input, self.name())?;
        let sigmas = if aerial {
            (
                av_shadow_sigma_db(s, true, h_ut),
                av_shadow_sigma_db(s, false, h_ut),
            )
        } else {
            let beyond =
                s == AerialScenario::RmaAv && d2c > tr38901::rma_breakpoint_m(fc, h_bs, h_ut);
            (
                tr38901::shadow_sigma_db(s.terrestrial(), true, beyond),
                tr38901::shadow_sigma_db(s.terrestrial(), false, beyond),
            )
        };
        let mut r = tr38901::finish(
            self.name(),
            &format!("{s:?}"),
            input,
            d2,
            d3,
            (pl_los, pl_nlos, p_los),
            state,
            sigmas,
        );
        self.validity().annotate(self.name(), fc, d2, &mut r);
        if !aerial {
            r.notes.push(format!(
                "{}: terminal at {h_ut:.1} m is at or below {} m, TR 38.901 {:?} terrestrial formulas used{}",
                self.name(),
                s.aerial_min_height_m(),
                s.terrestrial(),
                if s == AerialScenario::UmaAv && h_ut > 10.0 {
                    " for LOS (Annex B NLOS formula applies from 10 m)"
                } else {
                    ""
                }
            ));
        }
        if h_ut > MAX_HEIGHT_M {
            r.notes.push(format!(
                "{}: terminal at {h_ut:.0} m is above the 300 m studied in TR 36.777; extrapolated",
                self.name()
            ));
        }
        if state == Some(false) && h_ut > s.always_los_height_m() {
            r.notes.push(format!(
                "{}: NLOS forced above {} m, where Annex B gives 100 % LOS; NLOS formula extrapolated",
                self.name(),
                s.always_los_height_m()
            ));
        }
        Ok(r)
    }

    fn validity(&self) -> Validity {
        let (bs, notes) = match self.scenario {
            AerialScenario::RmaAv => (
                35.0,
                "3GPP TR 36.777 Annex B RMa-AV: h_UT 10 to 300 m (LOS 100 % above 40 m; NLOS \
                 formula 10 to 40 m), d2D up to 10 km, h_BS 35 m; TR 38.901 RMa at or below 10 m",
            ),
            AerialScenario::UmaAv => (
                25.0,
                "3GPP TR 36.777 Annex B UMa-AV: h_UT 22.5 to 300 m (LOS 100 % above 100 m; NLOS \
                 formula 10 to 100 m), d2D up to 4 km, h_BS 25 m; TR 38.901 UMa below",
            ),
            AerialScenario::UmiAv => (
                10.0,
                "3GPP TR 36.777 Annex B UMi-AV: h_UT 22.5 to 300 m, d2D up to 4 km, h_BS 10 m; \
                 TR 38.901 UMi street canyon at or below 22.5 m",
            ),
        };
        Validity {
            // The report's evaluations used 700 MHz and 2 GHz carriers.
            freq_hz: (0.5e9, 6e9),
            distance_m: (10.0, self.scenario.max_distance_m()),
            bs_height_m: Some((bs, bs)),
            ut_height_m: Some((1.5, MAX_HEIGHT_M)),
            notes: notes.into(),
        }
    }
}
