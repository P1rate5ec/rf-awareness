//! Free space, log-distance and two-ray models.

use crate::{PathInput, PathModel, PathResult, PropError, SPEED_OF_LIGHT_M_S, Validity, rng};

/// Free-space loss between isotropic antennas (Friis): `20 log10(4 pi d f / c)`, dB.
pub fn free_space_loss_db(distance_m: f64, freq_hz: f64) -> f64 {
    20.0 * (4.0 * std::f64::consts::PI * distance_m * freq_hz / SPEED_OF_LIGHT_M_S).log10()
}

/// Line of sight for the deterministic models: terrain clearance at k = 4/3 when a
/// profile is attached, otherwise assumed clear.
fn los(input: &PathInput) -> bool {
    input
        .terrain_los(terrain::curvature::DEFAULT_K)
        .unwrap_or(true)
}

/// Free-space (Friis) loss over the slant distance. Ignores terrain; `los` in the result
/// still reports terrain clearance when a profile is attached.
#[derive(Debug, Clone, Copy, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FreeSpace;

impl PathModel for FreeSpace {
    fn name(&self) -> &str {
        "free_space"
    }

    fn path_loss(&self, input: &PathInput) -> Result<PathResult, PropError> {
        let (d2, d3) = input.checked_distances()?;
        let mut r = PathResult::new(d2, d3, los(input));
        r.add("free_space", free_space_loss_db(d3, input.freq_hz));
        if !r.los {
            r.notes
                .push("free_space: terrain blocks the path; real loss is higher".into());
        }
        Ok(r)
    }

    fn validity(&self) -> Validity {
        Validity {
            freq_hz: (0.0, f64::MAX),
            distance_m: (0.0, f64::MAX),
            bs_height_m: None,
            ut_height_m: None,
            notes: "Friis free-space loss; far field, unobstructed path, no atmosphere".into(),
        }
    }
}

/// Log-distance model: `PL(d) = PL(d0) + 10 n log10(d / d0) + X`, with `X` an optional
/// zero-mean log-normal shadowing term in dB.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LogDistance {
    /// Path-loss exponent `n` (2 = free space; 2.7 to 3.5 urban; 4 to 6 obstructed).
    pub exponent: f64,
    /// Reference distance `d0`, metres.
    pub reference_distance_m: f64,
    /// Loss at `d0`, dB. `None` = free-space loss at `d0`.
    pub reference_loss_db: Option<f64>,
    /// Standard deviation of the shadowing term, dB. 0 = none.
    pub shadowing_sigma_db: f64,
    /// Seed for shadowing. `None` = median loss (no shadowing drawn). With a seed, each
    /// link (endpoints + frequency) gets its own fixed draw.
    pub shadowing_seed: Option<u64>,
}

impl LogDistance {
    /// Exponent `n`, reference 1 m at free-space loss, no shadowing.
    pub fn new(exponent: f64) -> Self {
        Self {
            exponent,
            reference_distance_m: 1.0,
            reference_loss_db: None,
            shadowing_sigma_db: 0.0,
            shadowing_seed: None,
        }
    }

    /// Enables seeded log-normal shadowing.
    #[must_use]
    pub fn with_shadowing(mut self, sigma_db: f64, seed: u64) -> Self {
        self.shadowing_sigma_db = sigma_db;
        self.shadowing_seed = Some(seed);
        self
    }
}

impl PathModel for LogDistance {
    fn name(&self) -> &str {
        "log_distance"
    }

    fn path_loss(&self, input: &PathInput) -> Result<PathResult, PropError> {
        let (d2, d3) = input.checked_distances()?;
        if !(self.reference_distance_m > 0.0 && self.exponent.is_finite()) {
            return Err(PropError::InvalidInput(
                "log-distance needs a positive reference distance and a finite exponent".into(),
            ));
        }
        let d0 = self.reference_distance_m;
        let mut r = PathResult::new(d2, d3, los(input));
        r.add(
            "reference",
            self.reference_loss_db
                .unwrap_or_else(|| free_space_loss_db(d0, input.freq_hz)),
        );
        r.add("distance", 10.0 * self.exponent * (d3 / d0).log10());
        if let Some(seed) = self.shadowing_seed
            && self.shadowing_sigma_db > 0.0
        {
            r.add(
                "shadowing",
                self.shadowing_sigma_db * rng::for_link(seed, input).normal(),
            );
        }
        if d3 < d0 {
            r.notes
                .push("log_distance: closer than the reference distance".into());
        }
        Ok(r)
    }

    fn validity(&self) -> Validity {
        Validity {
            freq_hz: (0.0, f64::MAX),
            distance_m: (self.reference_distance_m, f64::MAX),
            bs_height_m: None,
            ut_height_m: None,
            notes: "Empirical log-distance law; exponent and sigma must come from measurements \
                    of the environment being modelled"
                .into(),
        }
    }
}

/// How [`TwoRay`] combines the direct and ground-reflected rays.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TwoRayMode {
    /// Coherent sum of both rays (shows the interference lobes and nulls).
    #[default]
    Exact,
    /// Free space up to the crossover distance `4 pi ht hr / lambda`, then the
    /// fourth-power law `40 log10(d) - 20 log10(ht hr)`. Smooth and monotonic.
    Asymptotic,
}

/// Two-ray ground-reflection model over flat ground.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TwoRay {
    /// Ray combination.
    pub mode: TwoRayMode,
    /// Ground reflection coefficient (real). -1 is the grazing-incidence limit for both
    /// polarisations and the usual choice.
    pub reflection_coefficient: f64,
}

impl Default for TwoRay {
    fn default() -> Self {
        Self {
            mode: TwoRayMode::Exact,
            reflection_coefficient: -1.0,
        }
    }
}

impl TwoRay {
    /// Deepest null reported by the exact mode, dB below free space. A perfect null
    /// needs a perfectly flat, perfectly reflecting ground.
    pub const MAX_NULL_DB: f64 = 40.0;

    /// The asymptotic (monotonic) variant.
    pub fn asymptotic() -> Self {
        Self {
            mode: TwoRayMode::Asymptotic,
            ..Self::default()
        }
    }

    /// Crossover distance `4 pi ht hr / lambda`, metres.
    pub fn crossover_distance_m(freq_hz: f64, h_tx_m: f64, h_rx_m: f64) -> f64 {
        4.0 * std::f64::consts::PI * h_tx_m * h_rx_m * freq_hz / SPEED_OF_LIGHT_M_S
    }
}

impl PathModel for TwoRay {
    fn name(&self) -> &str {
        "two_ray"
    }

    fn path_loss(&self, input: &PathInput) -> Result<PathResult, PropError> {
        let (d2, _) = input.checked_distances()?;
        let (ht, hr) = (input.tx.height_agl_m, input.rx.height_agl_m);
        if ht <= 0.0 || hr <= 0.0 {
            return Err(PropError::InvalidInput(
                "two-ray needs both antennas above the ground".into(),
            ));
        }
        let direct = d2.hypot(ht - hr);
        let reflected = d2.hypot(ht + hr);
        let fspl = free_space_loss_db(direct, input.freq_hz);
        let mut r = PathResult::new(d2, direct, los(input));
        r.add("free_space", fspl);
        match self.mode {
            TwoRayMode::Exact => {
                // Field relative to the direct ray alone: 1 + G (d/d') exp(-j k (d' - d)).
                let phase = 2.0 * std::f64::consts::PI * input.freq_hz / SPEED_OF_LIGHT_M_S
                    * (reflected - direct);
                let g = self.reflection_coefficient * direct / reflected;
                let (re, im) = (1.0 + g * phase.cos(), -g * phase.sin());
                let gain_db = 10.0 * (re * re + im * im).log10();
                r.add("ground_reflection", (-gain_db).min(Self::MAX_NULL_DB));
            }
            TwoRayMode::Asymptotic => {
                let dc = Self::crossover_distance_m(input.freq_hz, ht, hr);
                if d2 > dc {
                    let plane_earth = 40.0 * d2.log10() - 20.0 * (ht * hr).log10();
                    r.add("ground_reflection", plane_earth - fspl);
                } else {
                    r.add("ground_reflection", 0.0);
                }
            }
        }
        if input.profile.is_some() {
            r.notes
                .push("two_ray: terrain profile ignored, flat ground assumed".into());
        }
        Ok(r)
    }

    fn validity(&self) -> Validity {
        Validity {
            freq_hz: (30e6, 30e9),
            distance_m: (1.0, 50_000.0),
            bs_height_m: None,
            ut_height_m: None,
            notes: "Flat, smooth, reflecting ground; no earth curvature, so use below the \
                    radio horizon"
                .into(),
        }
    }
}
