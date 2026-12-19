//! Cached "terrarium" elevation tiles (AWS Terrain Tiles / Mapzen encoding).
//!
//! Each tile is a 256 x 256 PNG in the Web Mercator `z/x/y` scheme where
//! `elevation_m = R * 256 + G + B / 256 - 32768`. This module only reads tiles that are
//! already on disk under `{root}/{z}/{x}/{y}.png`; downloading is the job of the
//! `terrain-fetch` binary.

use std::{
    collections::HashMap,
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
};

use crate::{Elevation, TerrainError, geotiff::bilinear};

/// Tile edge length in pixels.
pub const TILE_SIZE: usize = 256;
/// Web Mercator latitude limit, degrees.
const MAX_LAT: f64 = 85.051_128_779_806_59;
/// Highest zoom the tile set offers.
const MAX_ZOOM: u8 = 15;

/// Fractional Web Mercator tile coordinates of a position at zoom `z` (integer part is
/// the tile index, x eastward from 180 W, y southward from 85.05 N). `None` outside the
/// Web Mercator latitude range.
pub fn tile_xy(lat: f64, lon: f64, z: u8) -> Option<(f64, f64)> {
    if !(lat.is_finite() && lon.is_finite()) || lat.abs() > MAX_LAT {
        return None;
    }
    let n = f64::from(1u32 << u32::from(z.min(30)));
    let x = (lon + 180.0).rem_euclid(360.0) / 360.0 * n;
    let y = (1.0 - lat.to_radians().tan().asinh() / std::f64::consts::PI) / 2.0 * n;
    Some((x, y.clamp(0.0, n)))
}

/// Tiles `(x, y)` covering a bounding box at zoom `z`, sorted by x then y. The box must
/// not cross the antimeridian. Empty when the box is invalid.
pub fn tiles_for_bbox(south: f64, west: f64, north: f64, east: f64, z: u8) -> Vec<(u32, u32)> {
    if !(south <= north && west <= east) {
        return Vec::new();
    }
    let lat_clamp = |l: f64| l.clamp(-MAX_LAT, MAX_LAT);
    let (Some((x0, y1)), Some((x1, y0))) = (
        tile_xy(lat_clamp(south), west, z),
        tile_xy(lat_clamp(north), east, z),
    ) else {
        return Vec::new();
    };
    let max = (1u32 << u32::from(z.min(30))) - 1;
    let idx = |v: f64| (v.floor().max(0.0) as u32).min(max);
    let mut out = Vec::new();
    for x in idx(x0)..=idx(x1) {
        for y in idx(y0)..=idx(y1) {
            out.push((x, y));
        }
    }
    out
}

/// Path of a tile inside a cache directory: `{root}/{z}/{x}/{y}.png`.
pub fn tile_path(root: &Path, z: u8, x: u32, y: u32) -> PathBuf {
    root.join(z.to_string())
        .join(x.to_string())
        .join(format!("{y}.png"))
}

/// Decodes one terrarium PNG into `TILE_SIZE * TILE_SIZE` heights in metres, row-major,
/// north row first.
pub fn decode_terrarium_png(bytes: &[u8]) -> Result<Vec<f32>, TerrainError> {
    let mut decoder = png::Decoder::new(std::io::Cursor::new(bytes));
    decoder.set_transformations(png::Transformations::EXPAND | png::Transformations::STRIP_16);
    let mut reader = decoder.read_info()?;
    let size = reader
        .output_buffer_size()
        .ok_or_else(|| TerrainError::Unsupported("PNG too large".to_string()))?;
    let mut buf = vec![0u8; size];
    let info = reader.next_frame(&mut buf)?;
    if info.width as usize != TILE_SIZE || info.height as usize != TILE_SIZE {
        return Err(TerrainError::Unsupported(format!(
            "terrarium tile must be {TILE_SIZE} x {TILE_SIZE}, found {} x {}",
            info.width, info.height
        )));
    }
    let channels = match info.color_type {
        png::ColorType::Rgb => 3,
        png::ColorType::Rgba => 4,
        other => {
            return Err(TerrainError::Unsupported(format!(
                "terrarium tile must be RGB, found {other:?}"
            )));
        }
    };
    Ok(buf[..TILE_SIZE * TILE_SIZE * channels]
        .chunks_exact(channels)
        .map(|p| {
            (f64::from(p[0]) * 256.0 + f64::from(p[1]) + f64::from(p[2]) / 256.0 - 32_768.0) as f32
        })
        .collect())
}

type TileKey = (u32, u32);
type Tile = Option<Arc<Vec<f32>>>;

#[derive(Default)]
struct Loaded {
    /// `None` = looked for and not usable (missing or corrupt), so it is not retried.
    tiles: HashMap<TileKey, Tile>,
    decoded: usize,
    corrupt: usize,
}

/// Elevation from a directory of cached terrarium tiles at one zoom level.
///
/// Tiles are decoded on first use and kept in memory (at most `max_tiles`, default 256,
/// about 67 MB; when full the in-memory set is dropped and refilled on demand). A tile
/// that is missing or does not decode answers `None`, so wrap this in [`crate::Layered`]
/// with a fallback. Lookups are bilinear between pixel centres, across tile edges when
/// the neighbour tile is cached.
pub struct TerrariumCache {
    root: PathBuf,
    zoom: u8,
    max_tiles: usize,
    loaded: Mutex<Loaded>,
}

impl TerrariumCache {
    /// Uses tiles under `{root}/{zoom}/{x}/{y}.png`. Zoom is clamped to 0..=15.
    pub fn new(root: impl Into<PathBuf>, zoom: u8) -> Self {
        Self {
            root: root.into(),
            zoom: zoom.min(MAX_ZOOM),
            max_tiles: 256,
            loaded: Mutex::new(Loaded::default()),
        }
    }

    /// Sets how many decoded tiles to keep in memory (at least 4).
    #[must_use]
    pub fn with_max_tiles(mut self, max_tiles: usize) -> Self {
        self.max_tiles = max_tiles.max(4);
        self
    }

    /// Zoom level in use.
    pub fn zoom(&self) -> u8 {
        self.zoom
    }

    /// Cache directory.
    pub fn root(&self) -> &Path {
        &self.root
    }

    /// Approximate ground size of one pixel at a latitude, metres.
    pub fn resolution_m(&self, lat: f64) -> f64 {
        40_075_016.686 * lat.to_radians().cos()
            / (f64::from(1u32 << u32::from(self.zoom)) * TILE_SIZE as f64)
    }

    /// Number of tile files found on disk that failed to decode so far.
    pub fn corrupt_tiles(&self) -> usize {
        self.loaded.lock().map(|l| l.corrupt).unwrap_or(0)
    }

    fn tile(&self, key: TileKey) -> Tile {
        let mut guard = match self.loaded.lock() {
            Ok(g) => g,
            Err(poisoned) => poisoned.into_inner(),
        };
        if let Some(t) = guard.tiles.get(&key) {
            return t.clone();
        }
        if guard.decoded >= self.max_tiles {
            guard.tiles.clear();
            guard.decoded = 0;
        }
        let path = tile_path(&self.root, self.zoom, key.0, key.1);
        let tile = match std::fs::read(&path) {
            Ok(bytes) => match decode_terrarium_png(&bytes) {
                Ok(heights) => {
                    guard.decoded += 1;
                    Some(Arc::new(heights))
                }
                Err(_) => {
                    guard.corrupt += 1;
                    None
                }
            },
            Err(_) => None,
        };
        guard.tiles.insert(key, tile.clone());
        tile
    }
}

impl Elevation for TerrariumCache {
    fn elevation_m(&self, lat: f64, lon: f64) -> Option<f64> {
        let (tx, ty) = tile_xy(lat, lon, self.zoom)?;
        let size = TILE_SIZE as i64;
        let world = size << u32::from(self.zoom);
        // Continuous global pixel coordinates with pixel centres at integers.
        let u = tx * TILE_SIZE as f64 - 0.5;
        let v = (ty * TILE_SIZE as f64 - 0.5).clamp(0.0, (world - 1) as f64);
        // One lookup touches at most four tiles; hold them locally to avoid re-locking.
        let local: std::cell::RefCell<Vec<(TileKey, Tile)>> =
            std::cell::RefCell::new(Vec::with_capacity(4));
        bilinear(u, v, |px, py| {
            if py < 0 || py >= world {
                return None;
            }
            let px = px.rem_euclid(world);
            let key = ((px / size) as u32, (py / size) as u32);
            let mut local = local.borrow_mut();
            let tile = match local.iter().find(|(k, _)| *k == key) {
                Some((_, t)) => t.clone(),
                None => {
                    let t = self.tile(key);
                    local.push((key, t.clone()));
                    t
                }
            }?;
            let idx = (py % size) as usize * TILE_SIZE + (px % size) as usize;
            tile.get(idx).map(|&h| f64::from(h))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tile_indices_match_published_examples() {
        // OpenStreetMap wiki, "Slippy map tilenames": lat 51.51202, lon 0.02435 at
        // zoom 17 is tile 65544 / 43582.
        let (x, y) = tile_xy(51.51202, 0.02435, 17).unwrap();
        assert_eq!((x.floor() as u32, y.floor() as u32), (65544, 43582));
        let (x, y) = tile_xy(0.0, 0.0, 0).unwrap();
        assert!((x - 0.5).abs() < 1e-12 && (y - 0.5).abs() < 1e-12);
        // Hand calculation for Ajax, Ontario at z = 11: x = 100.97 / 360 * 2048 = 574.4,
        // y = (1 - asinh(tan 43.85 deg) / pi) / 2 * 2048 = 745.9.
        let (x, y) = tile_xy(43.85, -79.03, 11).unwrap();
        assert_eq!((x.floor() as u32, y.floor() as u32), (574, 745));
        assert!(tile_xy(86.0, 0.0, 5).is_none());
    }

    #[test]
    fn bbox_tiles() {
        let t = tiles_for_bbox(43.80, -79.10, 43.90, -78.95, 11);
        assert!(t.contains(&(574, 745)));
        assert!(t.len() <= 6);
        assert!(tiles_for_bbox(1.0, 0.0, 0.0, 1.0, 5).is_empty());
        assert_eq!(tiles_for_bbox(-80.0, -179.0, 80.0, 179.0, 1).len(), 4);
    }
}
