//! Kind `terrain`: the elevation stack of a run, an elevation field and planning profiles.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use serde::Deserialize;
use sim_services::TerrainService;
use simkit::{
    BuildCtx, Entity, FieldGrid, FieldRef, LatLon, LinkView, LogEvent, Module, Panel, Severity,
    SimError, Status, StepCtx,
};
use terrain::{Elevation, Flat, GeoTiffDem, Layered, Synthetic, TerrariumCache, curvature};

use crate::{parse_settings, round_to};

/// The two committed terrarium tiles (zoom 11, x 574, y 745 and 746). Together they
/// cover longitude -79.102 to -78.926 and latitude about 43.71 to 43.96: Ajax, Ontario
/// and the lake shore south of it.
const FIXTURE_ZOOM: u8 = 11;
const FIXTURE_TILES: [(u32, u32, &[u8]); 2] = [
    (
        574,
        745,
        include_bytes!("../../terrain/tests/fixtures/terrarium/11/574/745.png"),
    ),
    (
        574,
        746,
        include_bytes!("../../terrain/tests/fixtures/terrarium/11/574/746.png"),
    ),
];

const NODATA: f64 = -9999.0;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "kebab-case")]
enum Fallback {
    Synthetic,
    #[default]
    Flat,
    None,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
struct BoxCfg {
    south: f64,
    west: f64,
    north: f64,
    east: f64,
}

impl Default for BoxCfg {
    fn default() -> Self {
        // Inside the committed fixture tiles (Ajax, Ontario).
        Self {
            south: 43.78,
            west: -79.10,
            north: 43.95,
            east: -78.93,
        }
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct EndCfg {
    lat: f64,
    lon: f64,
    #[serde(default)]
    label: Option<String>,
    /// Antenna height above ground, m.
    #[serde(default = "d_antenna")]
    height_m: f64,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct ProfileCfg {
    id: String,
    #[serde(default)]
    label: Option<String>,
    from: EndCfg,
    to: EndCfg,
    freq_hz: f64,
    #[serde(default)]
    samples: Option<usize>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Settings {
    #[serde(default)]
    geotiff: Vec<String>,
    #[serde(default)]
    terrarium_dir: Option<String>,
    #[serde(default)]
    terrarium_zoom: Option<u8>,
    #[serde(default = "d_true")]
    fixture: bool,
    #[serde(default)]
    fallback: Fallback,
    #[serde(default)]
    flat_height_m: f64,
    #[serde(default = "d_syn_base")]
    synthetic_base_m: f64,
    #[serde(default = "d_syn_amp")]
    synthetic_amplitude_m: f64,
    #[serde(default = "d_syn_wavelength")]
    synthetic_wavelength_m: f64,
    #[serde(default = "d_syn_octaves")]
    synthetic_octaves: u32,
    #[serde(default, rename = "box")]
    area: BoxCfg,
    #[serde(default = "d_grid")]
    rows: usize,
    #[serde(default = "d_grid")]
    cols: usize,
    #[serde(default = "d_k")]
    k_factor: f64,
    #[serde(default, rename = "profile")]
    profiles: Vec<ProfileCfg>,
}

fn d_true() -> bool {
    true
}
fn d_antenna() -> f64 {
    10.0
}
fn d_syn_base() -> f64 {
    120.0
}
fn d_syn_amp() -> f64 {
    60.0
}
fn d_syn_wavelength() -> f64 {
    8000.0
}
fn d_syn_octaves() -> u32 {
    4
}
fn d_grid() -> usize {
    96
}
fn d_k() -> f64 {
    curvature::DEFAULT_K
}

/// Terrarium tiles held in memory (the committed fixture), same lookup as
/// `terrain::TerrariumCache`: bilinear between pixel centres, nearest value where a
/// neighbour pixel is in a tile that is not present.
struct EmbeddedTiles {
    zoom: u8,
    tiles: BTreeMap<(u32, u32), Vec<f32>>,
}

impl EmbeddedTiles {
    fn fixture() -> Result<Self, String> {
        let mut tiles = BTreeMap::new();
        for (x, y, bytes) in FIXTURE_TILES {
            let heights = terrain::decode_terrarium_png(bytes)
                .map_err(|e| format!("fixture tile {FIXTURE_ZOOM}/{x}/{y}: {e}"))?;
            tiles.insert((x, y), heights);
        }
        Ok(Self {
            zoom: FIXTURE_ZOOM,
            tiles,
        })
    }

    fn pixel(&self, px: i64, py: i64) -> Option<f64> {
        let size = terrain::TILE_SIZE as i64;
        let world = size << u32::from(self.zoom);
        if py < 0 || py >= world {
            return None;
        }
        let px = px.rem_euclid(world);
        let tile = self.tiles.get(&((px / size) as u32, (py / size) as u32))?;
        let idx = (py % size) as usize * terrain::TILE_SIZE + (px % size) as usize;
        tile.get(idx).map(|&h| f64::from(h))
    }
}

impl Elevation for EmbeddedTiles {
    fn elevation_m(&self, lat: f64, lon: f64) -> Option<f64> {
        let (tx, ty) = terrain::tile_xy(lat, lon, self.zoom)?;
        let u = tx * terrain::TILE_SIZE as f64 - 0.5;
        let v = ty * terrain::TILE_SIZE as f64 - 0.5;
        let nearest = self.pixel(u.round() as i64, v.round() as i64)?;
        let (x0, y0) = (u.floor(), v.floor());
        let (fx, fy) = (u - x0, v - y0);
        let (x0, y0) = (x0 as i64, y0 as i64);
        let get = |dx: i64, dy: i64| self.pixel(x0 + dx, y0 + dy).unwrap_or(nearest);
        let top = get(0, 0) + (get(1, 0) - get(0, 0)) * fx;
        let bottom = get(0, 1) + (get(1, 1) - get(0, 1)) * fx;
        Some(top + (bottom - top) * fy)
    }
}

struct Layer {
    label: String,
    real: bool,
    source: Arc<dyn Elevation>,
}

/// Which source answered at a point.
#[derive(Debug, Clone, PartialEq)]
pub struct SourceAt {
    /// Plain-language name of the source.
    pub label: String,
    /// True for measured terrain (GeoTIFF or terrarium tiles); false for synthetic or
    /// flat fill.
    pub real: bool,
    /// Terrain height above mean sea level, m.
    pub elevation_m: f64,
}

/// The ordered elevation sources of the run, so a consumer can ask which one answers
/// at a point and whether it is real data. Inserted into `simkit::Shared` by the
/// `terrain` kind next to `sim_services::TerrainService`.
#[derive(Clone)]
pub struct TerrainSources {
    layers: Arc<Vec<Layer>>,
}

impl TerrainSources {
    /// The first source with data at the position, or `None` when no source has any.
    pub fn source_at(&self, lat: f64, lon: f64) -> Option<SourceAt> {
        self.layers.iter().find_map(|l| {
            l.source
                .elevation_m(lat, lon)
                .filter(|h| h.is_finite())
                .map(|h| SourceAt {
                    label: l.label.clone(),
                    real: l.real,
                    elevation_m: h,
                })
        })
    }

    /// True when a real-data source answers at the position.
    pub fn is_real_at(&self, lat: f64, lon: f64) -> bool {
        self.source_at(lat, lon).is_some_and(|s| s.real)
    }

    /// Names of the sources, in the order they are tried.
    pub fn labels(&self) -> Vec<String> {
        self.layers.iter().map(|l| l.label.clone()).collect()
    }

    fn layer_index_at(&self, lat: f64, lon: f64) -> Option<(usize, f64)> {
        self.layers.iter().enumerate().find_map(|(i, l)| {
            l.source
                .elevation_m(lat, lon)
                .filter(|h| h.is_finite())
                .map(|h| (i, h))
        })
    }
}

/// Highest zoom directory in a terrarium cache directory, if any.
fn detect_zoom(dir: &Path) -> Option<u8> {
    let mut best: Option<u8> = None;
    for entry in std::fs::read_dir(dir).ok()?.flatten() {
        if let Some(z) = entry
            .file_name()
            .to_str()
            .and_then(|s| s.parse::<u8>().ok())
        {
            if z <= 15 && entry.path().is_dir() {
                best = Some(best.map_or(z, |b| b.max(z)));
            }
        }
    }
    best
}

fn check_lat_lon(name: &str, what: &str, lat: f64, lon: f64) -> Result<(), SimError> {
    if lat.is_finite() && lon.is_finite() && lat.abs() <= 90.0 && lon.abs() <= 180.0 {
        Ok(())
    } else {
        Err(SimError::module(
            name,
            format!("{what}: latitude must be within -90..90 and longitude within -180..180"),
        ))
    }
}

struct TerrainModule {
    name: String,
    title: String,
    field: FieldGrid,
    entities: Vec<Entity>,
    links: Vec<LinkView>,
    panels: Vec<Panel>,
    first_events: Vec<LogEvent>,
    real_share_pct: f64,
    announced: bool,
}

pub(crate) fn build(
    name: &str,
    settings: &toml::Table,
    ctx: &mut BuildCtx<'_>,
) -> Result<Box<dyn Module>, SimError> {
    let s: Settings = parse_settings(name, settings)?;
    let b = s.area;
    check_lat_lon(name, "box south-west", b.south, b.west)?;
    check_lat_lon(name, "box north-east", b.north, b.east)?;
    if !(b.south < b.north && b.west < b.east) {
        return Err(SimError::module(
            name,
            "box: south must be below north and west below east",
        ));
    }
    if !(2..=512).contains(&s.rows) || !(2..=512).contains(&s.cols) {
        return Err(SimError::module(name, "rows and cols must be 2 to 512"));
    }
    if !(s.k_factor.is_finite() && s.k_factor > 0.0) {
        return Err(SimError::module(name, "k_factor must be positive"));
    }
    if !s.flat_height_m.is_finite()
        || !s.synthetic_base_m.is_finite()
        || !(s.synthetic_amplitude_m.is_finite() && s.synthetic_amplitude_m >= 0.0)
        || !(s.synthetic_wavelength_m.is_finite() && s.synthetic_wavelength_m > 0.0)
    {
        return Err(SimError::module(
            name,
            "flat_height_m and the synthetic_* settings must be finite (wavelength > 0, amplitude >= 0)",
        ));
    }

    let mut layers: Vec<Layer> = Vec::new();
    let mut notes: Vec<(String, String, Status)> = Vec::new();

    // 1. Local GeoTIFF files, in the order listed. A listed file that cannot be read is
    //    an error: the user asked for it by name.
    for file in &s.geotiff {
        let path = ctx.resolve(file);
        let dem = GeoTiffDem::open(&path)
            .map_err(|e| SimError::module(name, format!("geotiff {}: {e}", path.display())))?;
        let (cols, rows) = dem.dimensions();
        let short = path
            .file_name()
            .and_then(|f| f.to_str())
            .unwrap_or(file.as_str())
            .to_owned();
        layers.push(Layer {
            label: format!("GeoTIFF {short} ({cols} x {rows})"),
            real: true,
            source: Arc::new(dem),
        });
    }

    // 2. Terrarium tile cache. Read only; tiles are fetched beforehand by terrain-fetch.
    let cache_dir: Option<PathBuf> = match &s.terrarium_dir {
        Some(d) => Some(ctx.resolve(d)),
        None => ctx.cache_dir.map(|c| c.join("terrarium")),
    };
    match &cache_dir {
        Some(dir) if dir.is_dir() => match s.terrarium_zoom.or_else(|| detect_zoom(dir)) {
            Some(zoom) => {
                let cache = TerrariumCache::new(dir.clone(), zoom);
                let res = cache.resolution_m((b.south + b.north) / 2.0);
                layers.push(Layer {
                    label: format!(
                        "terrarium tile cache z{} (about {:.0} m pixels)",
                        cache.zoom(),
                        res
                    ),
                    real: true,
                    source: Arc::new(cache),
                });
            }
            None => notes.push((
                "Tile cache".to_owned(),
                "directory has no zoom folders; not used".to_owned(),
                Status::Warn,
            )),
        },
        Some(_) => notes.push((
            "Tile cache".to_owned(),
            "directory not found; not used (fetch tiles with terrain-fetch)".to_owned(),
            Status::Unknown,
        )),
        None => {}
    }

    // 3. The committed fixture tiles: a tiny offline fallback for the Ajax demo area.
    if s.fixture {
        match EmbeddedTiles::fixture() {
            Ok(t) => layers.push(Layer {
                label: format!(
                    "built-in fixture tiles z{FIXTURE_ZOOM} (Ajax area only, about 55 m pixels)"
                ),
                real: true,
                source: Arc::new(t),
            }),
            Err(e) => notes.push(("Fixture tiles".to_owned(), e, Status::Warn)),
        }
    }

    // 4. Fill for everywhere else. Not real terrain.
    match s.fallback {
        Fallback::Synthetic => layers.push(Layer {
            label: "synthetic hills (NOT real terrain)".to_owned(),
            real: false,
            source: Arc::new(Synthetic {
                seed: ctx.seed_for(name),
                base_m: s.synthetic_base_m,
                amplitude_m: s.synthetic_amplitude_m,
                wavelength_m: s.synthetic_wavelength_m,
                octaves: s.synthetic_octaves,
            }),
        }),
        Fallback::Flat => layers.push(Layer {
            label: format!("flat {:.0} m (NOT real terrain)", s.flat_height_m),
            real: false,
            source: Arc::new(Flat::new(s.flat_height_m)),
        }),
        Fallback::None => {}
    }

    let mut all = Layered::new();
    let mut real_only = Layered::new();
    for l in &layers {
        all.push(Box::new(l.source.clone()));
        if l.real {
            real_only.push(Box::new(l.source.clone()));
        }
    }
    let sources = TerrainSources {
        layers: Arc::new(layers),
    };

    // Elevation grid over the box, computed once, and who answered each cell.
    let n = s.rows * s.cols;
    let mut values = vec![NODATA; n];
    let mut per_layer = vec![0usize; sources.layers.len()];
    let (mut min, mut max) = (f64::MAX, f64::MIN);
    for r in 0..s.rows {
        let lat = b.south + (r as f64 + 0.5) / s.rows as f64 * (b.north - b.south);
        for c in 0..s.cols {
            let lon = b.west + (c as f64 + 0.5) / s.cols as f64 * (b.east - b.west);
            if let Some((i, h)) = sources.layer_index_at(lat, lon) {
                per_layer[i] += 1;
                values[r * s.cols + c] = h;
                min = min.min(h);
                max = max.max(h);
            }
        }
    }
    let answered: usize = per_layer.iter().sum();
    if answered == 0 {
        min = 0.0;
        max = 0.0;
    }
    let real_cells: usize = sources
        .layers
        .iter()
        .zip(&per_layer)
        .filter(|(l, _)| l.real)
        .map(|(_, c)| *c)
        .sum();
    let pct = |count: usize| 100.0 * count as f64 / n as f64;
    let real_share_pct = pct(real_cells);

    let top = sources
        .layers
        .iter()
        .zip(&per_layer)
        .max_by_key(|(_, c)| **c)
        .filter(|(_, c)| **c > 0);
    let (answering, answering_real) = match top {
        Some((l, _)) => (l.label.clone(), l.real),
        None => ("no source has data in the box".to_owned(), false),
    };
    let source_text = format!(
        "{answering}; real data for {:.0} % of the elevation box",
        real_share_pct
    );

    let field_id = format!("{name}/elevation");
    let field_title = if real_share_pct >= 99.95 {
        "Terrain elevation".to_owned()
    } else if real_share_pct <= 0.0 {
        "Terrain elevation (NOT real terrain)".to_owned()
    } else {
        format!(
            "Terrain elevation ({:.0} % real, rest is fill)",
            real_share_pct
        )
    };
    let field = FieldGrid {
        id: field_id,
        unit: "m".to_owned(),
        title: field_title,
        sw: LatLon {
            lat: b.south,
            lon: b.west,
        },
        ne: LatLon {
            lat: b.north,
            lon: b.east,
        },
        rows: s.rows,
        cols: s.cols,
        min,
        max,
        values,
        nodata: NODATA,
    };

    let share_status = if real_share_pct >= 99.95 {
        Status::Good
    } else if real_share_pct > 0.0 {
        Status::Warn
    } else {
        Status::Bad
    };
    let mut panel = Panel::new(name, "Terrain source")
        .row(
            "Answering source",
            answering.clone(),
            "",
            if answering_real {
                Status::Good
            } else {
                Status::Warn
            },
        )
        .row(
            "Real data share of box",
            round_to(real_share_pct, 1),
            "%",
            share_status,
        );
    for (i, (l, count)) in sources.layers.iter().zip(&per_layer).enumerate() {
        let status = match (l.real, *count) {
            (_, 0) => Status::Off,
            (true, _) => Status::Good,
            (false, _) => Status::Warn,
        };
        panel = panel.row(
            &format!("Source {}: {}", i + 1, l.label),
            round_to(pct(*count), 1),
            "% of box",
            status,
        );
    }
    if answered < n {
        panel = panel.row(
            "No data",
            round_to(pct(n - answered), 1),
            "% of box",
            Status::Warn,
        );
    }
    panel = panel
        .row(
            "Lowest point in box",
            round_to(min, 1),
            "m",
            Status::Unknown,
        )
        .row(
            "Highest point in box",
            round_to(max, 1),
            "m",
            Status::Unknown,
        );
    for (label, text, status) in &notes {
        panel = panel.row(label, text.clone(), "", *status);
    }
    let mut panels = vec![panel];

    let mut first_events = Vec::new();
    if real_share_pct < 99.95 {
        first_events.push(LogEvent {
            t_ms: 0,
            module: name.to_owned(),
            severity: Severity::Warn,
            kind: "terrain".to_owned(),
            text: format!(
                "Terrain: only {:.0} % of the elevation box has real data; the rest is fill, not real terrain. Answering source: {answering}",
                real_share_pct
            ),
            ..LogEvent::default()
        });
    }

    // Planning profiles: line of sight and Fresnel clearance over the terrain.
    let mut entities = Vec::new();
    let mut links = Vec::new();
    let mut seen_ids: Vec<&str> = Vec::new();
    for p in &s.profiles {
        if p.id.is_empty() || seen_ids.contains(&p.id.as_str()) {
            return Err(SimError::module(
                name,
                format!("profile id `{}` is empty or used twice", p.id),
            ));
        }
        seen_ids.push(&p.id);
        let what = format!("profile `{}`", p.id);
        check_lat_lon(name, &what, p.from.lat, p.from.lon)?;
        check_lat_lon(name, &what, p.to.lat, p.to.lon)?;
        let heights_ok = [p.from.height_m, p.to.height_m]
            .iter()
            .all(|h| h.is_finite() && *h >= 0.0);
        if !heights_ok || !(p.freq_hz.is_finite() && p.freq_hz > 0.0) {
            return Err(SimError::module(
                name,
                format!("{what}: antenna heights must be >= 0 m and freq_hz > 0"),
            ));
        }
        let a = (p.from.lat, p.from.lon);
        let z = (p.to.lat, p.to.lon);
        let total_m = terrain::geo::distance_m(a, z);
        if !(total_m.is_finite() && total_m >= 1.0) {
            return Err(SimError::module(
                name,
                format!("{what}: the two ends are at the same place"),
            ));
        }
        // About one sample per 30 m unless the scenario says otherwise.
        let samples = p
            .samples
            .unwrap_or((total_m / 30.0).ceil() as usize + 1)
            .clamp(16, 4096);
        let prof = terrain::profile(&all, a, z, samples);
        let real_prof = terrain::profile(&real_only, a, z, samples);
        let real_pct =
            100.0 * (samples - real_prof.nodata_count.min(samples)) as f64 / samples as f64;
        let c =
            curvature::los_clearance(&prof, p.from.height_m, p.to.height_m, p.freq_hz, s.k_factor)
                .ok_or_else(|| {
                    SimError::module(name, format!("{what}: path too short to analyse"))
                })?;

        let status = if !c.los {
            Status::Bad
        } else if c.fresnel_60_clear() {
            Status::Good
        } else {
            Status::Warn
        };
        let verdict = match status {
            Status::Bad => "blocked by terrain",
            Status::Good => "clear, 60 % of first Fresnel zone free",
            _ => "line of sight, but first Fresnel zone partly blocked",
        };
        let at = |i: usize| -> (f64, f64) {
            (
                prof.distance_m.get(i).copied().unwrap_or(0.0),
                prof.elevation_m.get(i).copied().unwrap_or(0.0),
            )
        };
        let (worst_d, worst_h) = at(c.min_clearance_index);
        let (fres_d, _) = at(c.min_fresnel_index);
        let bulge = curvature::earth_bulge_m(worst_d, total_m - worst_d, s.k_factor);
        let (peak_i, peak_h) =
            prof.elevation_m
                .iter()
                .enumerate()
                .fold(
                    (0usize, f64::MIN),
                    |acc, (i, &h)| if h > acc.1 { (i, h) } else { acc },
                );
        let (peak_d, _) = at(peak_i);
        let fresnel_pct = (c.min_fresnel_ratio * 100.0).clamp(-9999.0, 9999.0);

        let from_label = p.from.label.clone().unwrap_or_else(|| "A".to_owned());
        let to_label = p.to.label.clone().unwrap_or_else(|| "B".to_owned());
        let label = p
            .label
            .clone()
            .unwrap_or_else(|| format!("{from_label} to {to_label}"));
        let ground_a = prof.elevation_m.first().copied().unwrap_or(0.0);
        let ground_b = prof.elevation_m.last().copied().unwrap_or(0.0);
        let id_a = format!("{name}/{}/a", p.id);
        let id_b = format!("{name}/{}/b", p.id);
        for (id, end, ground, lbl) in [
            (&id_a, &p.from, ground_a, &from_label),
            (&id_b, &p.to, ground_b, &to_label),
        ] {
            entities.push(
                Entity::earth(
                    name,
                    "station",
                    id.clone(),
                    lbl.clone(),
                    end.lat,
                    end.lon,
                    round_to(ground + end.height_m, 1),
                )
                .status(status)
                .prop("ground_m", round_to(ground, 1))
                .prop("antenna_height_m", round_to(end.height_m, 1))
                .prop("profile", label.clone()),
            );
        }
        links.push(
            LinkView::new(
                name,
                "profile",
                format!("{name}/{}", p.id),
                id_a,
                id_b,
                format!("{label}: {verdict}"),
            )
            .status(status)
            .metric("distance_km", round_to(total_m / 1000.0, 3))
            .metric("freq_mhz", round_to(p.freq_hz / 1e6, 3))
            .metric("min_clearance_m", round_to(c.min_clearance_m, 1))
            .metric("min_fresnel_pct", round_to(fresnel_pct, 0))
            .metric("real_terrain_pct", round_to(real_pct, 1))
            .prop("los", c.los),
        );

        let terrain_row = if real_pct >= 99.95 {
            ("real data along the whole path".to_owned(), Status::Good)
        } else {
            (
                format!(
                    "real data for {:.0} % of the path, rest is fill (NOT real terrain)",
                    real_pct
                ),
                Status::Warn,
            )
        };
        panels.push(
            Panel::new(name, format!("Path: {label}"))
                .row("Result", verdict, "", status)
                .row(
                    "Distance",
                    round_to(total_m / 1000.0, 2),
                    "km",
                    Status::Unknown,
                )
                .row(
                    "Frequency",
                    round_to(p.freq_hz / 1e6, 1),
                    "MHz",
                    Status::Unknown,
                )
                .row(
                    "Antenna heights above ground",
                    format!("{:.0} and {:.0}", p.from.height_m, p.to.height_m),
                    "m",
                    Status::Unknown,
                )
                .row(
                    "Line of sight",
                    if c.los { "clear" } else { "blocked" },
                    "",
                    if c.los { Status::Good } else { Status::Bad },
                )
                .row(
                    "Worst clearance above terrain",
                    round_to(c.min_clearance_m, 1),
                    "m",
                    if c.min_clearance_m > 0.0 {
                        Status::Good
                    } else {
                        Status::Bad
                    },
                )
                .row(
                    "Worst Fresnel clearance",
                    round_to(fresnel_pct, 0),
                    "% of first zone radius (60 needed)",
                    status,
                )
                .row(
                    "Worst Fresnel point from start",
                    round_to(fres_d / 1000.0, 2),
                    "km",
                    Status::Unknown,
                )
                .row(
                    "Highest obstruction",
                    round_to(worst_h, 1),
                    "m above sea level",
                    Status::Unknown,
                )
                .row(
                    "Obstruction from start",
                    round_to(worst_d / 1000.0, 2),
                    "km",
                    Status::Unknown,
                )
                .row(
                    "Earth bulge there",
                    round_to(bulge, 2),
                    "m",
                    Status::Unknown,
                )
                .row(
                    "Highest ground on path",
                    format!("{:.1} m at {:.2} km", peak_h, peak_d / 1000.0),
                    "",
                    Status::Unknown,
                )
                .row("Terrain data", terrain_row.0, "", terrain_row.1)
                .row(
                    "Model",
                    format!(
                        "terrain only (no buildings or trees), {samples} samples, k = {:.2}",
                        s.k_factor
                    ),
                    "",
                    Status::Unknown,
                ),
        );
        if status != Status::Good || real_pct < 99.95 {
            let mid = terrain::geo::intermediate_point(a, z, 0.5);
            first_events.push(LogEvent {
                t_ms: 0,
                module: name.to_owned(),
                severity: Severity::Warn,
                kind: "terrain-profile".to_owned(),
                text: format!(
                    "Path {label}: {verdict}; worst clearance {:.1} m at {:.2} km; terrain data {:.0} % real",
                    c.min_clearance_m,
                    worst_d / 1000.0,
                    real_pct
                ),
                lat: Some(mid.0),
                lon: Some(mid.1),
                entity: None,
            });
        }
    }

    ctx.shared.insert(TerrainService {
        elevation: Arc::new(all),
        source: source_text,
    });
    ctx.shared.insert(sources);

    Ok(Box::new(TerrainModule {
        name: name.to_owned(),
        title: format!("Terrain ({answering})"),
        field,
        entities,
        links,
        panels,
        first_events,
        real_share_pct,
        announced: false,
    }))
}

impl Module for TerrainModule {
    fn name(&self) -> &str {
        &self.name
    }

    fn kind(&self) -> &str {
        "terrain"
    }

    fn title(&self) -> String {
        self.title.clone()
    }

    fn step(&mut self, ctx: &mut StepCtx<'_>) -> Result<(), SimError> {
        let Some(f) = ctx.frame.as_deref_mut() else {
            return Ok(());
        };
        if !self.announced {
            self.announced = true;
            for e in self.first_events.drain(..) {
                f.event(e);
            }
        }
        f.field(FieldRef {
            id: self.field.id.clone(),
            module: self.name.clone(),
            title: self.field.title.clone(),
            unit: self.field.unit.clone(),
            updated_t_ms: 0,
        });
        for e in &self.entities {
            f.entity(e.clone());
        }
        for l in &self.links {
            f.link(l.clone());
        }
        for p in &self.panels {
            f.panel(p.clone());
        }
        f.set_counter(
            &format!("{}/real_terrain_pct", self.name),
            round_to(self.real_share_pct, 1),
        );
        Ok(())
    }

    fn field(&self, id: &str) -> Option<FieldGrid> {
        (id == self.field.id).then(|| self.field.clone())
    }
}
