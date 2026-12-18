//! Terrain diffraction per Recommendation ITU-R P.526-15.

use terrain::curvature::{DEFAULT_K, earth_bulge_m};

use crate::{
    PathInput, PathModel, PathResult, Profile, PropError, SPEED_OF_LIGHT_M_S, Validity,
    free_space_loss_db,
};

/// Knife-edge diffraction loss `J(v)` in dB, P.526-15 equation (31):
/// `6.9 + 20 log10(sqrt((v - 0.1)^2 + 1) + v - 0.1)` for `v > -0.78`, otherwise 0.
pub fn knife_edge_loss_db(v: f64) -> f64 {
    if v > -0.78 {
        let t = v - 0.1;
        6.9 + 20.0 * ((t * t + 1.0).sqrt() + t).log10()
    } else {
        0.0
    }
}

/// Fresnel diffraction parameter, P.526-15 equation (26):
/// `v = h * sqrt(2 / lambda * (1/d1 + 1/d2))`, with `h` the height of the edge above the
/// straight line joining the two ends (negative when below it).
pub fn knife_edge_v(h_m: f64, d1_m: f64, d2_m: f64, freq_hz: f64) -> f64 {
    let lambda = SPEED_OF_LIGHT_M_S / freq_hz;
    h_m * (2.0 / lambda * (1.0 / d1_m + 1.0 / d2_m)).sqrt()
}

/// The profile sample with the largest diffraction parameter.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Edge {
    /// Sample index in the profile.
    pub index: usize,
    /// Distance from the transmitter, metres.
    pub distance_m: f64,
    /// Height of the terrain (plus earth bulge) above the direct ray, metres.
    pub height_above_ray_m: f64,
    /// Fresnel diffraction parameter.
    pub v: f64,
}

/// Finds the interior profile sample with the largest diffraction parameter `v`, with the
/// earth bulge for factor `k` added to the terrain. `None` when the profile has fewer
/// than 3 samples.
pub fn dominant_edge(
    profile: &Profile,
    tx_agl_m: f64,
    rx_agl_m: f64,
    freq_hz: f64,
    k: f64,
) -> Option<Edge> {
    let n = profile.len();
    let d = profile.total_distance_m();
    if n < 3 || d <= 0.0 {
        return None;
    }
    let hts = profile.elevation_m[0] + tx_agl_m;
    let hrs = profile.elevation_m[n - 1] + rx_agl_m;
    let mut best: Option<Edge> = None;
    for i in 1..n - 1 {
        let d1 = profile.distance_m[i];
        let d2 = d - d1;
        if d1 <= 0.0 || d2 <= 0.0 {
            continue;
        }
        let ray = (hts * d2 + hrs * d1) / d;
        let h = profile.elevation_m[i] + earth_bulge_m(d1, d2, k) - ray;
        let v = knife_edge_v(h, d1, d2, freq_hz);
        if best.is_none_or(|b| v > b.v) {
            best = Some(Edge {
                index: i,
                distance_m: d1,
                height_above_ray_m: h,
                v,
            });
        }
    }
    best
}

/// Bullington diffraction loss for a terrain profile, dB: P.526-15 section 4.5.1
/// (equations 60 to 70), the "Bullington part" of the delta-Bullington method. The
/// spherical-earth correction of section 4.5.2 onwards is not applied.
/// `None` when the profile has fewer than 3 samples.
pub fn bullington_loss_db(
    profile: &Profile,
    tx_agl_m: f64,
    rx_agl_m: f64,
    freq_hz: f64,
    k: f64,
) -> Option<f64> {
    let n = profile.len();
    let d = profile.total_distance_m();
    if n < 3 || d <= 0.0 {
        return None;
    }
    let lambda = SPEED_OF_LIGHT_M_S / freq_hz;
    let hts = profile.elevation_m[0] + tx_agl_m;
    let hrs = profile.elevation_m[n - 1] + rx_agl_m;
    // Interior samples as (distance from tx, distance to rx, terrain + bulge).
    let points: Vec<(f64, f64, f64)> = (1..n - 1)
        .filter_map(|i| {
            let d1 = profile.distance_m[i];
            let d2 = d - d1;
            (d1 > 0.0 && d2 > 0.0)
                .then(|| (d1, d2, profile.elevation_m[i] + earth_bulge_m(d1, d2, k)))
        })
        .collect();
    if points.is_empty() {
        return None;
    }
    let fmax = |f: &dyn Fn(&(f64, f64, f64)) -> f64| {
        points.iter().map(f).fold(f64::NEG_INFINITY, f64::max)
    };
    // Steepest slope from the transmitter to any terrain point, and the direct slope.
    let s_tim = fmax(&|&(d1, _, h)| (h - hts) / d1);
    let s_tr = (hrs - hts) / d;
    let l_uc = if s_tim < s_tr {
        // Line of sight: the point with the largest diffraction parameter.
        let v_max = fmax(&|&(d1, d2, h)| {
            (h - (hts * d2 + hrs * d1) / d) * (2.0 * d / (lambda * d1 * d2)).sqrt()
        });
        knife_edge_loss_db(v_max)
    } else {
        // Trans-horizon: the Bullington point where the two horizon rays meet.
        let s_rim = fmax(&|&(_, d2, h)| (h - hrs) / d2);
        let d_bp = (hrs - hts + s_rim * d) / (s_tim + s_rim);
        let v_b = (hts + s_tim * d_bp - (hts * (d - d_bp) + hrs * d_bp) / d)
            * (2.0 * d / (lambda * d_bp * (d - d_bp))).sqrt();
        knife_edge_loss_db(v_b)
    };
    Some(l_uc + (1.0 - (-l_uc / 6.0).exp()) * (10.0 + 0.02 * d / 1000.0))
}

/// Which P.526 construction [`TerrainDiffraction`] uses.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DiffractionMethod {
    /// One knife edge at the profile point with the largest `v` (P.526 section 4.1).
    /// Under-estimates paths with several obstacles.
    SingleKnifeEdge,
    /// Bullington construction (P.526 section 4.5.1) for any number of obstacles.
    #[default]
    Bullington,
}

/// Free-space loss plus terrain diffraction loss over the attached profile, with earth
/// curvature through the effective-earth-radius factor `k`.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TerrainDiffraction {
    /// Multiple-edge method (Bullington) or a single knife edge.
    pub method: DiffractionMethod,
    /// Effective earth radius factor (4/3 for a median standard atmosphere).
    pub k_factor: f64,
}

impl Default for TerrainDiffraction {
    fn default() -> Self {
        Self {
            method: DiffractionMethod::Bullington,
            k_factor: DEFAULT_K,
        }
    }
}

impl TerrainDiffraction {
    /// Bullington at k = 4/3.
    pub fn bullington() -> Self {
        Self::default()
    }

    /// Single dominant knife edge at k = 4/3.
    pub fn single_knife_edge() -> Self {
        Self {
            method: DiffractionMethod::SingleKnifeEdge,
            k_factor: DEFAULT_K,
        }
    }
}

impl PathModel for TerrainDiffraction {
    fn name(&self) -> &str {
        match self.method {
            DiffractionMethod::SingleKnifeEdge => "p526_knife_edge",
            DiffractionMethod::Bullington => "p526_bullington",
        }
    }

    fn path_loss(&self, input: &PathInput) -> Result<PathResult, PropError> {
        let (d2, d3) = input.checked_distances()?;
        if !(self.k_factor.is_finite() && self.k_factor > 0.0) {
            return Err(PropError::InvalidInput("k factor must be positive".into()));
        }
        let missing = || PropError::MissingProfile(self.name().to_string());
        let profile = input.profile.as_ref().ok_or_else(missing)?;
        let (ht, hr) = (input.tx.height_agl_m, input.rx.height_agl_m);
        let edge =
            dominant_edge(profile, ht, hr, input.freq_hz, self.k_factor).ok_or_else(missing)?;
        let loss = match self.method {
            DiffractionMethod::SingleKnifeEdge => knife_edge_loss_db(edge.v),
            DiffractionMethod::Bullington => {
                bullington_loss_db(profile, ht, hr, input.freq_hz, self.k_factor)
                    .ok_or_else(missing)?
            }
        };
        let mut r = PathResult::new(d2, d3, edge.height_above_ray_m < 0.0);
        r.add("free_space", free_space_loss_db(d3, input.freq_hz));
        r.add("diffraction", loss);
        r.notes.push(format!(
            "{}: dominant edge at {:.0} m, {:.1} m {} the direct ray, v = {:.2}",
            self.name(),
            edge.distance_m,
            edge.height_above_ray_m.abs(),
            if edge.height_above_ray_m >= 0.0 {
                "above"
            } else {
                "below"
            },
            edge.v
        ));
        self.validity()
            .annotate(self.name(), input.freq_hz, d2, &mut r);
        if profile.nodata_count > 0 {
            r.notes.push(format!(
                "{}: {} of {} profile samples had no terrain data and were interpolated",
                self.name(),
                profile.nodata_count,
                profile.len()
            ));
        }
        Ok(r)
    }

    fn validity(&self) -> Validity {
        Validity {
            freq_hz: (30e6, 100e9),
            distance_m: (10.0, 1_000_000.0),
            bs_height_m: None,
            ut_height_m: None,
            notes: "ITU-R P.526-15 knife-edge approximation of terrain (no clutter, no \
                    troposcatter or ducting, no rounded-obstacle or spherical-earth term)"
                .into(),
        }
    }
}
