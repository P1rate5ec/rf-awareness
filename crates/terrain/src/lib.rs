//! Terrain elevation for the simulation platform.
//!
//! * [`Elevation`]: the one trait every elevation source implements.
//! * Sources: [`Flat`], [`Synthetic`] (seeded fractal hills), [`GeoTiffDem`] (local
//!   single-band geographic GeoTIFF), [`TerrariumCache`] (directory of cached AWS Terrain
//!   Tiles PNGs) and [`Layered`] (try sources in order).
//! * [`profile()`]: a terrain profile between two points along the great circle.
//! * [`geo`]: WGS-84 distance and bearing helpers.
//! * [`curvature`]: effective earth radius, line-of-sight clearance, Fresnel-zone radius.
//!
//! The library is offline. Only the `terrain-fetch` binary (cargo feature `fetch`, off by
//! default) touches the network, and only when a person runs it.
//!
//! Units: metres, degrees (WGS-84), heights above mean sea level unless a name says `agl`.

pub mod curvature;
pub mod geo;
mod geotiff;
mod profile;
mod synthetic;
mod terrarium;

pub use geotiff::GeoTiffDem;
pub use profile::{Profile, profile};
pub use synthetic::Synthetic;
pub use terrarium::{
    TILE_SIZE, TerrariumCache, decode_terrarium_png, tile_path, tile_xy, tiles_for_bbox,
};

use std::path::PathBuf;

/// A source of terrain elevation.
pub trait Elevation: Send + Sync {
    /// Terrain height in metres above mean sea level at a WGS-84 position in degrees.
    /// `None` means the source has no data there.
    fn elevation_m(&self, lat: f64, lon: f64) -> Option<f64>;
}

impl<T: Elevation + ?Sized> Elevation for &T {
    fn elevation_m(&self, lat: f64, lon: f64) -> Option<f64> {
        (**self).elevation_m(lat, lon)
    }
}

impl<T: Elevation + ?Sized> Elevation for Box<T> {
    fn elevation_m(&self, lat: f64, lon: f64) -> Option<f64> {
        (**self).elevation_m(lat, lon)
    }
}

impl<T: Elevation + ?Sized> Elevation for std::sync::Arc<T> {
    fn elevation_m(&self, lat: f64, lon: f64) -> Option<f64> {
        (**self).elevation_m(lat, lon)
    }
}

/// Constant elevation everywhere.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Flat {
    /// Height above mean sea level, metres.
    pub height_m: f64,
}

impl Flat {
    /// Sea level everywhere.
    pub const SEA_LEVEL: Flat = Flat { height_m: 0.0 };

    /// Flat terrain at the given height.
    pub fn new(height_m: f64) -> Self {
        Self { height_m }
    }
}

impl Elevation for Flat {
    fn elevation_m(&self, lat: f64, lon: f64) -> Option<f64> {
        (lat.is_finite() && lon.is_finite()).then_some(self.height_m)
    }
}

/// Tries each source in order and returns the first answer. Put the high-detail local
/// source first and the global fallback last.
#[derive(Default)]
pub struct Layered {
    sources: Vec<Box<dyn Elevation>>,
}

impl Layered {
    /// An empty stack (answers `None` everywhere).
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds a source after the ones already present (lower priority).
    #[must_use]
    pub fn with(mut self, source: impl Elevation + 'static) -> Self {
        self.sources.push(Box::new(source));
        self
    }

    /// Adds a boxed source after the ones already present.
    pub fn push(&mut self, source: Box<dyn Elevation>) {
        self.sources.push(source);
    }

    /// Number of sources.
    pub fn len(&self) -> usize {
        self.sources.len()
    }

    /// True when there are no sources.
    pub fn is_empty(&self) -> bool {
        self.sources.is_empty()
    }
}

impl Elevation for Layered {
    fn elevation_m(&self, lat: f64, lon: f64) -> Option<f64> {
        self.sources.iter().find_map(|s| s.elevation_m(lat, lon))
    }
}

/// Errors from loading terrain data.
#[derive(Debug, thiserror::Error)]
pub enum TerrainError {
    /// File could not be read.
    #[error("cannot read {}: {source}", path.display())]
    Io {
        /// File that failed.
        path: PathBuf,
        /// Underlying error.
        source: std::io::Error,
    },
    /// TIFF container could not be decoded.
    #[error("TIFF decode error: {0}")]
    Tiff(#[from] tiff::TiffError),
    /// PNG could not be decoded.
    #[error("PNG decode error: {0}")]
    Png(#[from] png::DecodingError),
    /// The file decoded but is not a DEM this crate supports.
    #[error("unsupported terrain data: {0}")]
    Unsupported(String),
}
