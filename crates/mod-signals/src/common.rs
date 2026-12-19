//! Pieces shared by the module kinds: settings parsing, terrain access, the path-loss
//! model chooser, coverage grids and small formatting helpers.

use propagation::{
    AerialScenario, Endpoint, FreeSpace, PathInput, PathModel, Scenario, TerrainDiffraction,
    Tr36777, Tr38901, TwoRay,
};
use serde::Deserialize;
use serde::de::DeserializeOwned;
use serde_json::Value;
use sim_services::TerrainService;
use simkit::{FieldGrid, LatLon, Shared, SimError, Status};
use terrain::Profile;

/// Value stored in field cells that have no data.
pub(crate) const NODATA: f64 = -9999.0;
/// Speed of light, m/s.
pub(crate) const C_M_S: f64 = 299_792_458.0;

/// Deserialises a module's settings table, with a clear error.
pub(crate) fn parse<T: DeserializeOwned>(
    name: &str,
    settings: &toml::Table,
) -> Result<T, SimError> {
    settings
        .clone()
        .try_into::<T>()
        .map_err(|e| SimError::module(name, format!("bad settings: {}", e.message())))
}

/// Checks that a setting is finite and inside a range.
pub(crate) fn check(name: &str, what: &str, v: f64, lo: f64, hi: f64) -> Result<(), SimError> {
    if v.is_finite() && v >= lo && v <= hi {
        Ok(())
    } else {
        Err(SimError::module(
            name,
            format!("{what} = {v} is outside {lo} to {hi}"),
        ))
    }
}

/// A named place with an antenna.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct SiteCfg {
    pub name: String,
    pub lat: f64,
    pub lon: f64,
    /// Antenna height above ground, m.
    #[serde(default = "d_height")]
    pub height_agl_m: f64,
    /// Antenna gain towards the other end, dBi.
    #[serde(default)]
    pub gain_dbi: f64,
}

fn d_height() -> f64 {
    10.0
}

impl SiteCfg {
    pub(crate) fn validate(&self, module: &str) -> Result<(), SimError> {
        check(
            module,
            &format!("{}: lat", self.name),
            self.lat,
            -90.0,
            90.0,
        )?;
        check(
            module,
            &format!("{}: lon", self.name),
            self.lon,
            -180.0,
            180.0,
        )?;
        check(
            module,
            &format!("{}: height_agl_m", self.name),
            self.height_agl_m,
            0.0,
            10_000.0,
        )?;
        check(
            module,
            &format!("{}: gain_dbi", self.name),
            self.gain_dbi,
            -30.0,
            80.0,
        )
    }

    pub(crate) fn endpoint(&self) -> Endpoint {
        Endpoint {
            lat: self.lat,
            lon: self.lon,
            height_agl_m: self.height_agl_m,
            antenna_gain_dbi: self.gain_dbi,
        }
    }
}

/// Lower-case id fragment from a display name.
pub(crate) fn slug(s: &str) -> String {
    let mut out = String::new();
    for c in s.chars() {
        if c.is_ascii_alphanumeric() {
            out.push(c.to_ascii_lowercase());
        } else if !out.ends_with('-') && !out.is_empty() {
            out.push('-');
        }
    }
    out.trim_end_matches('-').to_owned()
}

/// A number for a panel or a prop: rounded, and never NaN or infinite.
pub(crate) fn num(v: f64, decimals: i32) -> Value {
    if v.is_finite() {
        let k = 10f64.powi(decimals);
        Value::from((v * k).round() / k)
    } else {
        Value::from("n/a")
    }
}

/// Status from a margin in dB: 10 dB or more is good, 0 to 10 is marginal.
pub(crate) fn margin_status(margin_db: f64) -> Status {
    if !margin_db.is_finite() {
        Status::Unknown
    } else if margin_db >= 10.0 {
        Status::Good
    } else if margin_db >= 0.0 {
        Status::Warn
    } else {
        Status::Bad
    }
}

/// Simulated UTC as text.
pub(crate) fn utc_text(unix_s: f64) -> String {
    if unix_s.is_finite() {
        simkit::time::format_rfc3339_utc(unix_s.floor() as i64)
    } else {
        "n/a".to_owned()
    }
}

/// A duration in plain words.
pub(crate) fn duration_text(s: f64) -> String {
    if !s.is_finite() {
        "n/a".to_owned()
    } else if s.abs() < 120.0 {
        format!("{s:.1} s")
    } else if s.abs() < 7200.0 {
        format!("{:.1} min", s / 60.0)
    } else if s.abs() < 172_800.0 {
        format!("{:.1} h", s / 3600.0)
    } else {
        format!("{:.1} d", s / 86_400.0)
    }
}

/// A data rate in plain words.
pub(crate) fn rate_text(bps: f64) -> String {
    if !bps.is_finite() {
        "n/a".to_owned()
    } else if bps >= 1e6 {
        format!("{:.2} Mbit/s", bps / 1e6)
    } else if bps >= 1e3 {
        format!("{:.1} kbit/s", bps / 1e3)
    } else {
        format!("{bps:.1} bit/s")
    }
}

/// Terrain for a module: the shared terrain service, or flat ground at sea level.
#[derive(Clone)]
pub(crate) struct Ground {
    svc: Option<TerrainService>,
}

impl Ground {
    pub(crate) fn from_shared(shared: &Shared) -> Self {
        Self {
            svc: shared.get::<TerrainService>().cloned(),
        }
    }

    pub(crate) fn has_terrain(&self) -> bool {
        self.svc.is_some()
    }

    /// One line for the panel.
    pub(crate) fn label(&self) -> String {
        match &self.svc {
            Some(s) => s.source.clone(),
            None => "flat (no terrain service in this run)".to_owned(),
        }
    }

    /// Ground height, m above mean sea level (0 without a service or without data).
    pub(crate) fn elevation_m(&self, lat: f64, lon: f64) -> f64 {
        self.lookup(lat, lon).unwrap_or(0.0)
    }

    pub(crate) fn lookup(&self, lat: f64, lon: f64) -> Option<f64> {
        match &self.svc {
            Some(s) => s.elevation.elevation_m(lat, lon).filter(|h| h.is_finite()),
            None => Some(0.0),
        }
    }

    pub(crate) fn profile(&self, a: (f64, f64), b: (f64, f64), n: usize) -> Profile {
        match &self.svc {
            Some(s) => terrain::profile(s.elevation.as_ref(), a, b, n),
            None => terrain::profile(&terrain::Flat::SEA_LEVEL, a, b, n),
        }
    }
}

/// Path-loss model chosen in settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ModelKind {
    Itm,
    Diffraction,
    FreeSpace,
    TwoRay,
    Tr38901(Scenario),
    Tr36777(AerialScenario),
}

/// Model names accepted in settings.
pub(crate) const MODEL_NAMES: &str = "itm, diffraction, free-space, two-ray, tr38901-rma, tr38901-uma, tr38901-umi, tr36777-rma-av, tr36777-uma-av, tr36777-umi-av";

impl ModelKind {
    pub(crate) fn from_name(module: &str, s: &str) -> Result<Self, SimError> {
        Ok(match s {
            "itm" => Self::Itm,
            "diffraction" => Self::Diffraction,
            "free-space" => Self::FreeSpace,
            "two-ray" => Self::TwoRay,
            "tr38901-rma" => Self::Tr38901(Scenario::RMa),
            "tr38901-uma" => Self::Tr38901(Scenario::UMa),
            "tr38901-umi" => Self::Tr38901(Scenario::UMi),
            "tr36777-rma-av" => Self::Tr36777(AerialScenario::RmaAv),
            "tr36777-uma-av" => Self::Tr36777(AerialScenario::UmaAv),
            "tr36777-umi-av" => Self::Tr36777(AerialScenario::UmiAv),
            other => {
                return Err(SimError::module(
                    module,
                    format!("unknown model `{other}`; use one of: {MODEL_NAMES}"),
                ));
            }
        })
    }

    /// What the panel calls the model.
    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::Itm => "Longley-Rice ITM (NTIA reference port), median",
            Self::Diffraction => "free space + ITU-R P.526 Bullington diffraction",
            Self::FreeSpace => "free space (no terrain, no ground)",
            Self::TwoRay => "two-ray flat ground (asymptotic)",
            Self::Tr38901(Scenario::RMa) => "3GPP TR 38.901 RMa, LOS-probability weighted",
            Self::Tr38901(Scenario::UMa) => "3GPP TR 38.901 UMa, LOS-probability weighted",
            Self::Tr38901(Scenario::UMi) => "3GPP TR 38.901 UMi, LOS-probability weighted",
            Self::Tr36777(AerialScenario::RmaAv) => "3GPP TR 36.777 RMa-AV",
            Self::Tr36777(AerialScenario::UmaAv) => "3GPP TR 36.777 UMa-AV",
            Self::Tr36777(AerialScenario::UmiAv) => "3GPP TR 36.777 UMi-AV",
        }
    }

    fn uses_profile(self) -> bool {
        matches!(self, Self::Itm | Self::Diffraction)
    }
}

/// What the terrain profile says about a path.
#[derive(Clone, Copy, Debug)]
pub(crate) struct ProfileSummary {
    /// Straight ray clears the terrain and the earth bulge (k = 4/3).
    pub los: bool,
    /// Smallest ray-minus-terrain clearance, m (negative when blocked).
    pub min_clearance_m: f64,
    /// Distance from the first site to that point, m.
    pub at_distance_m: f64,
    /// Terrain height there, m above mean sea level.
    pub obstruction_elev_m: f64,
    /// Highest terrain on the path, m above mean sea level.
    pub max_elev_m: f64,
    /// Smallest clearance as a share of the first Fresnel zone radius.
    pub min_fresnel_ratio: f64,
}

/// Result of one path evaluation.
#[derive(Clone, Debug)]
pub(crate) struct PathEval {
    pub loss_db: f64,
    pub components: Vec<(String, f64)>,
    pub distance_m: f64,
    pub delay_s: f64,
    pub notes: Vec<String>,
    pub profile: Option<ProfileSummary>,
}

fn summarise(p: &Profile, tx_agl: f64, rx_agl: f64, freq_hz: f64) -> Option<ProfileSummary> {
    let c = terrain::curvature::los_clearance(
        p,
        tx_agl,
        rx_agl,
        freq_hz,
        terrain::curvature::DEFAULT_K,
    )?;
    let i = c.min_clearance_index.min(p.len().saturating_sub(1));
    let max_elev = p.elevation_m.iter().copied().fold(f64::MIN, f64::max);
    Some(ProfileSummary {
        los: c.los,
        min_clearance_m: c.min_clearance_m,
        at_distance_m: p.distance_m.get(i).copied().unwrap_or(0.0),
        obstruction_elev_m: p.elevation_m.get(i).copied().unwrap_or(0.0),
        max_elev_m: max_elev,
        min_fresnel_ratio: c.min_fresnel_ratio,
    })
}

/// Evaluates the chosen model from `tx` to `rx`.
///
/// Models that need a terrain profile (`itm`, `diffraction`) get one from the terrain
/// service, or a flat sea-level profile without one. The other models ignore terrain;
/// the profile summary is still reported when `want_summary` is set.
pub(crate) fn evaluate(
    model: ModelKind,
    ground: &Ground,
    tx: Endpoint,
    rx: Endpoint,
    freq_hz: f64,
    profile_points: usize,
    want_summary: bool,
) -> Result<PathEval, String> {
    let a = (tx.lat, tx.lon);
    let b = (rx.lat, rx.lon);
    let need_profile = model.uses_profile() || want_summary;
    let profile = need_profile.then(|| ground.profile(a, b, profile_points.max(3)));
    let summary = profile
        .as_ref()
        .and_then(|p| summarise(p, tx.height_agl_m, rx.height_agl_m, freq_hz));
    if let (ModelKind::Itm, Some(p)) = (model, profile.as_ref()) {
        return itm_eval(p, tx, rx, freq_hz, summary);
    }
    let boxed: Box<dyn PathModel> = match model {
        ModelKind::Itm | ModelKind::Diffraction => Box::new(TerrainDiffraction::bullington()),
        ModelKind::FreeSpace => Box::new(FreeSpace),
        ModelKind::TwoRay => Box::new(TwoRay::asymptotic()),
        ModelKind::Tr38901(s) => Box::new(Tr38901::new(s)),
        ModelKind::Tr36777(s) => Box::new(Tr36777::new(s)),
    };
    let mut input = PathInput::new(tx, rx, freq_hz);
    if model.uses_profile() {
        if let Some(p) = profile {
            input = input.with_profile(p);
        }
    }
    let r = boxed.path_loss(&input).map_err(|e| e.to_string())?;
    if !r.loss_db.is_finite() {
        return Err("the model returned a non-finite loss".to_owned());
    }
    Ok(PathEval {
        loss_db: r.loss_db,
        components: r.components,
        distance_m: r.distance_m,
        delay_s: r.delay_s,
        notes: r.notes,
        profile: summary,
    })
}

fn itm_eval(
    p: &Profile,
    tx: Endpoint,
    rx: Endpoint,
    freq_hz: f64,
    summary: Option<ProfileSummary>,
) -> Result<PathEval, String> {
    let d = p.total_distance_m();
    let params = itm_ntia::CommonParams::new(tx.height_agl_m, rx.height_agl_m, freq_hz);
    let r = itm_ntia::p2p(&p.elevation_m, p.step_m(), &params).map_err(|e| format!("ITM: {e}"))?;
    if !r.loss_db.is_finite() {
        return Err("ITM returned a non-finite loss".to_owned());
    }
    // ITM picks its region from horizon distances; it is not the same test as the
    // straight-ray clearance reported from the terrain profile.
    let mut notes = vec![format!(
        "ITM region: {:?} (ITM's own choice from horizon distances)",
        r.mode
    )];
    let warnings: Vec<&str> = r.warnings.names().collect();
    if !warnings.is_empty() {
        notes.push(format!("ITM warnings: {}", warnings.join(", ")));
    }
    let n = p.len();
    let h_tx = p.elevation_m.first().copied().unwrap_or(0.0) + tx.height_agl_m;
    let h_rx = p
        .elevation_m
        .get(n.saturating_sub(1))
        .copied()
        .unwrap_or(0.0)
        + rx.height_agl_m;
    Ok(PathEval {
        loss_db: r.loss_db,
        components: vec![
            ("free_space".to_owned(), r.free_space_loss_db),
            (
                "itm_terrain_attenuation".to_owned(),
                r.loss_db - r.free_space_loss_db,
            ),
        ],
        distance_m: d,
        delay_s: d.hypot(h_tx - h_rx) / C_M_S,
        notes,
        profile: summary,
    })
}

/// Optional coverage field around a site.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct CoverageCfg {
    #[serde(default = "d_true")]
    pub enabled: bool,
    /// Half-width of the square grid, m.
    #[serde(default = "d_radius")]
    pub radius_m: f64,
    #[serde(default = "d_cells")]
    pub rows: usize,
    #[serde(default = "d_cells")]
    pub cols: usize,
    /// Height above ground of the receiver assumed in every cell, m.
    #[serde(default = "d_rx_h")]
    pub rx_height_agl_m: f64,
    /// Gain of that receiver's antenna, dBi.
    #[serde(default)]
    pub rx_gain_dbi: f64,
}

fn d_true() -> bool {
    true
}
fn d_radius() -> f64 {
    20_000.0
}
fn d_cells() -> usize {
    21
}
fn d_rx_h() -> f64 {
    2.0
}

impl CoverageCfg {
    pub(crate) fn validate(&self, module: &str) -> Result<(), SimError> {
        check(module, "coverage.radius_m", self.radius_m, 100.0, 500_000.0)?;
        check(module, "coverage.rows", self.rows as f64, 2.0, 200.0)?;
        check(module, "coverage.cols", self.cols as f64, 2.0, 200.0)?;
        check(
            module,
            "coverage.rx_height_agl_m",
            self.rx_height_agl_m,
            0.5,
            3000.0,
        )
    }
}

/// A square latitude/longitude grid centred on a point. Cell values are for the points
/// spread evenly from the south-west to the north-east corner, corners included.
pub(crate) struct Grid {
    pub sw: LatLon,
    pub ne: LatLon,
    pub rows: usize,
    pub cols: usize,
}

impl Grid {
    pub(crate) fn around(lat: f64, lon: f64, radius_m: f64, rows: usize, cols: usize) -> Self {
        let dlat = radius_m / 111_320.0;
        let dlon = radius_m / (111_320.0 * lat.to_radians().cos().abs().max(0.05));
        Self {
            sw: LatLon {
                lat: (lat - dlat).max(-89.9),
                lon: lon - dlon,
            },
            ne: LatLon {
                lat: (lat + dlat).min(89.9),
                lon: lon + dlon,
            },
            rows: rows.max(2),
            cols: cols.max(2),
        }
    }

    /// Fills the grid row-major, south to north. `f` returns `None` for no data.
    pub(crate) fn fill(
        &self,
        id: &str,
        title: &str,
        unit: &str,
        mut f: impl FnMut(f64, f64) -> Option<f64>,
    ) -> FieldGrid {
        let mut values = Vec::with_capacity(self.rows * self.cols);
        for r in 0..self.rows {
            let lat = self.sw.lat + (self.ne.lat - self.sw.lat) * r as f64 / (self.rows - 1) as f64;
            for c in 0..self.cols {
                let lon =
                    self.sw.lon + (self.ne.lon - self.sw.lon) * c as f64 / (self.cols - 1) as f64;
                values.push(f(lat, lon).filter(|v| v.is_finite()).unwrap_or(NODATA));
            }
        }
        field_from(
            id, title, unit, self.sw, self.ne, self.rows, self.cols, values,
        )
    }
}

/// Builds a field and its min and max over the cells that hold data.
#[allow(clippy::too_many_arguments)]
pub(crate) fn field_from(
    id: &str,
    title: &str,
    unit: &str,
    sw: LatLon,
    ne: LatLon,
    rows: usize,
    cols: usize,
    values: Vec<f64>,
) -> FieldGrid {
    let mut min = f64::MAX;
    let mut max = f64::MIN;
    for v in values.iter().copied().filter(|v| *v != NODATA) {
        min = min.min(v);
        max = max.max(v);
    }
    if min > max {
        min = 0.0;
        max = 0.0;
    }
    FieldGrid {
        id: id.to_owned(),
        unit: unit.to_owned(),
        title: title.to_owned(),
        sw,
        ne,
        rows,
        cols,
        min,
        max,
        values,
        nodata: NODATA,
    }
}
