//! Local GeoTIFF digital elevation model.

use std::{fs::File, io::BufReader, path::Path};

use tiff::{
    decoder::{Decoder, DecodingResult},
    tags::Tag,
};

use crate::{Elevation, TerrainError};

/// A single-band GeoTIFF DEM in a geographic CRS (degrees), loaded fully into memory.
///
/// Supported: stripped and tiled files, any integer or float sample type the `tiff` crate
/// decodes (uncompressed, LZW, Deflate), georeferencing by `ModelPixelScale` +
/// `ModelTiepoint` (north-up), `GTRasterType` pixel-is-area (default) or pixel-is-point,
/// and the `GDAL_NODATA` tag. Not supported: projected CRSs (rejected when the
/// `GTModelType` key says so), rotated grids (`ModelTransformation`), multi-band files,
/// vertical datum conversion (heights are used as stored, normally EGM96/EGM2008
/// orthometric, which is what "above mean sea level" means here).
#[derive(Debug, Clone)]
pub struct GeoTiffDem {
    width: usize,
    height: usize,
    /// Row-major, north row first. NaN marks nodata.
    data: Vec<f32>,
    /// Longitude and latitude of the centre of pixel (0, 0).
    lon0: f64,
    lat0: f64,
    /// Degrees per pixel, both positive.
    dlon: f64,
    dlat: f64,
}

impl GeoTiffDem {
    /// Opens and decodes a GeoTIFF file.
    pub fn open(path: impl AsRef<Path>) -> Result<Self, TerrainError> {
        let path = path.as_ref();
        let file = File::open(path).map_err(|source| TerrainError::Io {
            path: path.to_path_buf(),
            source,
        })?;
        Self::from_reader(BufReader::new(file))
    }

    /// Decodes a GeoTIFF held in memory.
    pub fn from_bytes(bytes: &[u8]) -> Result<Self, TerrainError> {
        Self::from_reader(std::io::Cursor::new(bytes))
    }

    fn from_reader<R: std::io::Read + std::io::Seek>(reader: R) -> Result<Self, TerrainError> {
        let mut dec = Decoder::new(reader)?;
        let (w, h) = dec.dimensions()?;
        let (width, height) = (w as usize, h as usize);

        let spp = dec
            .find_tag_unsigned::<u16>(Tag::SamplesPerPixel)?
            .unwrap_or(1);
        if spp != 1 {
            return Err(TerrainError::Unsupported(format!(
                "expected a single-band DEM, found {spp} samples per pixel"
            )));
        }

        let scale = dec.get_tag_f64_vec(Tag::ModelPixelScaleTag).map_err(|_| {
            unsupported("no ModelPixelScale tag (rotated or non-georeferenced file)")
        })?;
        let tie = dec
            .get_tag_f64_vec(Tag::ModelTiepointTag)
            .map_err(|_| unsupported("no ModelTiepoint tag"))?;
        if scale.len() < 2 || tie.len() < 6 || scale[0] <= 0.0 || scale[1] <= 0.0 {
            return Err(unsupported("malformed ModelPixelScale / ModelTiepoint"));
        }

        // GeoKey directory: header of 4 shorts, then (key, location, count, value) rows.
        let mut pixel_is_point = false;
        if let Ok(keys) = dec.get_tag_u16_vec(Tag::GeoKeyDirectoryTag) {
            for row in keys.chunks_exact(4).skip(1) {
                match (row[0], row[1], row[3]) {
                    // GTModelTypeGeoKey: 1 projected, 2 geographic, 3 geocentric.
                    (1024, 0, 1) | (1024, 0, 3) => {
                        return Err(unsupported(
                            "projected or geocentric CRS; reproject to EPSG:4326 first",
                        ));
                    }
                    // GTRasterTypeGeoKey: 1 area, 2 point.
                    (1025, 0, 2) => pixel_is_point = true,
                    _ => {}
                }
            }
        }

        let nodata: Option<f64> = dec
            .get_tag_ascii_string(Tag::GdalNodata)
            .ok()
            .and_then(|s| s.trim().trim_end_matches('\0').trim().parse().ok());

        let mut data: Vec<f32> = match dec.read_image()? {
            DecodingResult::U8(v) => v.into_iter().map(f32::from).collect(),
            DecodingResult::I8(v) => v.into_iter().map(f32::from).collect(),
            DecodingResult::U16(v) => v.into_iter().map(f32::from).collect(),
            DecodingResult::I16(v) => v.into_iter().map(f32::from).collect(),
            DecodingResult::U32(v) => v.into_iter().map(|x| x as f32).collect(),
            DecodingResult::I32(v) => v.into_iter().map(|x| x as f32).collect(),
            DecodingResult::U64(v) => v.into_iter().map(|x| x as f32).collect(),
            DecodingResult::I64(v) => v.into_iter().map(|x| x as f32).collect(),
            DecodingResult::F32(v) => v,
            DecodingResult::F64(v) => v.into_iter().map(|x| x as f32).collect(),
            _ => return Err(unsupported("sample format not supported")),
        };
        if data.len() != width * height {
            return Err(unsupported(
                "decoded sample count does not match dimensions",
            ));
        }
        let nodata_f32 = nodata.map(|v| v as f32);
        for v in &mut data {
            // -32767 and below is the usual void marker even when the tag is missing.
            if !v.is_finite() || Some(*v) == nodata_f32 || *v <= -32_767.0 {
                *v = f32::NAN;
            }
        }

        // Tiepoint maps raster (i, j) to model (x, y). For pixel-is-area the raster point
        // is a pixel corner, so the centre of pixel (0, 0) is half a pixel further in.
        let half = if pixel_is_point { 0.0 } else { 0.5 };
        let (dlon, dlat) = (scale[0], scale[1]);
        let lon0 = tie[3] + (half - tie[0]) * dlon;
        let lat0 = tie[4] - (half - tie[1]) * dlat;
        Ok(Self {
            width,
            height,
            data,
            lon0,
            lat0,
            dlon,
            dlat,
        })
    }

    /// Raster size `(columns, rows)`.
    pub fn dimensions(&self) -> (usize, usize) {
        (self.width, self.height)
    }

    /// Covered area as `(south, west, north, east)` in degrees (outer pixel edges).
    pub fn bounds(&self) -> (f64, f64, f64, f64) {
        (
            self.lat0 - (self.height as f64 - 0.5) * self.dlat,
            self.lon0 - 0.5 * self.dlon,
            self.lat0 + 0.5 * self.dlat,
            self.lon0 + (self.width as f64 - 0.5) * self.dlon,
        )
    }
}

fn unsupported(msg: &str) -> TerrainError {
    TerrainError::Unsupported(msg.to_string())
}

impl Elevation for GeoTiffDem {
    fn elevation_m(&self, lat: f64, lon: f64) -> Option<f64> {
        if !(lat.is_finite() && lon.is_finite()) {
            return None;
        }
        // Accept longitudes given in either the -180..180 or the 0..360 convention.
        let mut u = (lon - self.lon0) / self.dlon;
        let turn = 360.0 / self.dlon;
        if u < -0.5 {
            u += turn;
        } else if u > self.width as f64 - 0.5 {
            u -= turn;
        }
        let v = (self.lat0 - lat) / self.dlat;
        let (w, h) = (self.width as f64, self.height as f64);
        if !(-0.5..=w - 0.5).contains(&u) || !(-0.5..=h - 0.5).contains(&v) {
            return None;
        }
        // Within the outer half pixel, hold the edge value.
        let u = u.clamp(0.0, w - 1.0);
        let v = v.clamp(0.0, h - 1.0);
        bilinear(u, v, |x, y| {
            if x < 0 || y < 0 || x as usize >= self.width || y as usize >= self.height {
                return None;
            }
            let s = self.data[y as usize * self.width + x as usize];
            s.is_finite().then_some(f64::from(s))
        })
    }
}

/// Bilinear interpolation at continuous pixel coordinates `(u, v)` (pixel centres at
/// integers). The nearest sample must exist; other missing neighbours are left out and
/// the weights renormalised.
pub(crate) fn bilinear(u: f64, v: f64, get: impl Fn(i64, i64) -> Option<f64>) -> Option<f64> {
    let (x0, y0) = (u.floor(), v.floor());
    let (fx, fy) = (u - x0, v - y0);
    let (x0, y0) = (x0 as i64, y0 as i64);
    let nearest = get(x0 + i64::from(fx >= 0.5), y0 + i64::from(fy >= 0.5))?;
    let corners = [
        (x0, y0, (1.0 - fx) * (1.0 - fy)),
        (x0 + 1, y0, fx * (1.0 - fy)),
        (x0, y0 + 1, (1.0 - fx) * fy),
        (x0 + 1, y0 + 1, fx * fy),
    ];
    let (mut sum, mut wsum) = (0.0, 0.0);
    for (x, y, w) in corners {
        if w > 0.0
            && let Some(s) = get(x, y)
        {
            sum += w * s;
            wsum += w;
        }
    }
    if wsum > 0.0 {
        Some(sum / wsum)
    } else {
        Some(nearest)
    }
}
