//! Integration tests for the file-backed elevation sources. Offline: they use the
//! committed fixtures under `tests/fixtures/` and files generated into a temp directory.

use std::path::{Path, PathBuf};

use terrain::{
    Elevation, Flat, GeoTiffDem, Layered, Synthetic, TILE_SIZE, TerrariumCache, profile, tile_path,
    tile_xy,
};

fn fixtures() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures")
}

fn temp_dir(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("terrain-test-{}-{name}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

// ---------------------------------------------------------------------------------------
// Minimal GeoTIFF writer (classic little-endian TIFF, uncompressed), independent of the
// `tiff` crate's encoder, so the reader is checked against the TIFF 6.0 / GeoTIFF layout
// rather than against its own library.

#[derive(Clone, Copy, PartialEq)]
enum Layout {
    Strips { rows_per_strip: u32 },
    Tiles { size: u32 },
}

#[derive(Clone, Copy, PartialEq)]
enum Sample {
    F32,
    I16,
}

struct Dem {
    width: u32,
    height: u32,
    west: f64,
    north: f64,
    deg_per_px: f64,
    pixel_is_point: bool,
    nodata: Option<&'static str>,
    layout: Layout,
    sample: Sample,
}

impl Dem {
    fn encode(&self, value: impl Fn(u32, u32) -> f64) -> Vec<u8> {
        let bps: u32 = if self.sample == Sample::F32 { 4 } else { 2 };
        let put = |out: &mut Vec<u8>, v: f64| match self.sample {
            Sample::F32 => out.extend((v as f32).to_le_bytes()),
            Sample::I16 => out.extend((v as i16).to_le_bytes()),
        };
        let mut file = vec![b'I', b'I', 42, 0, 0, 0, 0, 0];
        let mut offsets = Vec::new();
        let mut counts = Vec::new();
        match self.layout {
            Layout::Strips { rows_per_strip } => {
                let mut row = 0;
                while row < self.height {
                    let rows = rows_per_strip.min(self.height - row);
                    offsets.push(file.len() as u32);
                    for y in row..row + rows {
                        for x in 0..self.width {
                            put(&mut file, value(x, y));
                        }
                    }
                    counts.push(rows * self.width * bps);
                    row += rows;
                }
            }
            Layout::Tiles { size } => {
                for ty in 0..self.height.div_ceil(size) {
                    for tx in 0..self.width.div_ceil(size) {
                        offsets.push(file.len() as u32);
                        for y in ty * size..(ty + 1) * size {
                            for x in tx * size..(tx + 1) * size {
                                // Padding outside the image is filled with a loud value.
                                let v = if x < self.width && y < self.height {
                                    value(x, y)
                                } else {
                                    9999.0
                                };
                                put(&mut file, v);
                            }
                        }
                        counts.push(size * size * bps);
                    }
                }
            }
        }

        // (tag, type, count, payload bytes). Types: 2 ASCII, 3 SHORT, 4 LONG, 12 DOUBLE.
        let longs = |v: &[u32]| v.iter().flat_map(|x| x.to_le_bytes()).collect::<Vec<u8>>();
        let shorts = |v: &[u16]| v.iter().flat_map(|x| x.to_le_bytes()).collect::<Vec<u8>>();
        let doubles = |v: &[f64]| v.iter().flat_map(|x| x.to_le_bytes()).collect::<Vec<u8>>();
        let n = offsets.len() as u32;
        let mut tags: Vec<(u16, u16, u32, Vec<u8>)> = vec![
            (256, 4, 1, longs(&[self.width])),
            (257, 4, 1, longs(&[self.height])),
            (258, 3, 1, shorts(&[(bps * 8) as u16])),
            (259, 3, 1, shorts(&[1])),
            (262, 3, 1, shorts(&[1])),
            (277, 3, 1, shorts(&[1])),
            (
                339,
                3,
                1,
                shorts(&[if self.sample == Sample::F32 { 3 } else { 2 }]),
            ),
            (
                33550,
                12,
                3,
                doubles(&[self.deg_per_px, self.deg_per_px, 0.0]),
            ),
            (
                33922,
                12,
                6,
                doubles(&[0.0, 0.0, 0.0, self.west, self.north, 0.0]),
            ),
            (
                34735,
                3,
                12,
                // Header (version 1.1.0, 2 keys), GTModelType = geographic, GTRasterType.
                shorts(&[
                    1,
                    1,
                    0,
                    2,
                    1024,
                    0,
                    1,
                    2,
                    1025,
                    0,
                    1,
                    if self.pixel_is_point { 2 } else { 1 },
                ]),
            ),
        ];
        match self.layout {
            Layout::Strips { rows_per_strip } => {
                tags.push((273, 4, n, longs(&offsets)));
                tags.push((278, 4, 1, longs(&[rows_per_strip])));
                tags.push((279, 4, n, longs(&counts)));
            }
            Layout::Tiles { size } => {
                tags.push((322, 4, 1, longs(&[size])));
                tags.push((323, 4, 1, longs(&[size])));
                tags.push((324, 4, n, longs(&offsets)));
                tags.push((325, 4, n, longs(&counts)));
            }
        }
        if let Some(nd) = self.nodata {
            let mut s = nd.as_bytes().to_vec();
            s.push(0);
            tags.push((42113, 2, s.len() as u32, s));
        }
        tags.sort_by_key(|t| t.0);

        // Out-of-line payloads first, then the IFD.
        let mut entries = Vec::new();
        for (tag, ty, count, payload) in &tags {
            let mut field = [0u8; 4];
            if payload.len() <= 4 {
                field[..payload.len()].copy_from_slice(payload);
            } else {
                if file.len() % 2 == 1 {
                    file.push(0);
                }
                field = (file.len() as u32).to_le_bytes();
                file.extend(payload);
            }
            entries.push((*tag, *ty, *count, field));
        }
        if file.len() % 2 == 1 {
            file.push(0);
        }
        let ifd = file.len() as u32;
        file[4..8].copy_from_slice(&ifd.to_le_bytes());
        file.extend((entries.len() as u16).to_le_bytes());
        for (tag, ty, count, field) in entries {
            file.extend(tag.to_le_bytes());
            file.extend(ty.to_le_bytes());
            file.extend(count.to_le_bytes());
            file.extend(field);
        }
        file.extend(0u32.to_le_bytes());
        file
    }
}

/// Height field used by the generated DEMs: a plane in pixel coordinates, so bilinear
/// interpolation must reproduce it exactly between pixel centres.
fn plane(x: u32, y: u32) -> f64 {
    100.0 + 2.0 * f64::from(x) + 5.0 * f64::from(y)
}

fn dem(layout: Layout, sample: Sample, pixel_is_point: bool) -> Dem {
    Dem {
        width: 40,
        height: 24,
        west: -79.5,
        north: 44.0,
        deg_per_px: 0.01,
        pixel_is_point,
        nodata: Some("-9999"),
        layout,
        sample,
    }
}

#[test]
fn geotiff_stripped_and_tiled_agree_with_the_plane() {
    for layout in [
        Layout::Strips { rows_per_strip: 5 },
        Layout::Strips { rows_per_strip: 24 },
        Layout::Tiles { size: 16 },
    ] {
        for sample in [Sample::F32, Sample::I16] {
            let d = dem(layout, sample, false);
            let t = GeoTiffDem::from_bytes(&d.encode(plane)).unwrap();
            assert_eq!(t.dimensions(), (40, 24));
            let (s, w, n, e) = t.bounds();
            assert!((s - 43.76).abs() < 1e-9 && (w + 79.5).abs() < 1e-9);
            assert!((n - 44.0).abs() < 1e-9 && (e + 79.1).abs() < 1e-9);
            // Centre of pixel (10, 4): pixel-is-area puts it half a pixel in from the corner.
            let h = t
                .elevation_m(44.0 - 4.5 * 0.01, -79.5 + 10.5 * 0.01)
                .unwrap();
            assert!((h - plane(10, 4)).abs() < 1e-3, "h = {h}");
            // Between centres: x = 10.25, y = 4.75 -> 100 + 20.5 + 23.75.
            let h = t
                .elevation_m(44.0 - 5.25 * 0.01, -79.5 + 10.75 * 0.01)
                .unwrap();
            assert!((h - 144.25).abs() < 1e-3, "h = {h}");
            // Last pixel (39, 23) must come from image data, not tile padding.
            let h = t
                .elevation_m(44.0 - 23.5 * 0.01, -79.5 + 39.5 * 0.01)
                .unwrap();
            assert!((h - plane(39, 23)).abs() < 1e-3, "h = {h}");
            // Outside the extent.
            assert!(t.elevation_m(44.001, -79.3).is_none());
            assert!(t.elevation_m(43.9, -79.09).is_none());
            assert!(t.elevation_m(43.9, -79.51).is_none());
            assert!(t.elevation_m(43.759, -79.3).is_none());
            // Same place in the 0..360 longitude convention.
            assert!(t.elevation_m(43.9, 360.0 - 79.3).is_some());
        }
    }
}

#[test]
fn geotiff_pixel_is_point_shifts_by_half_a_pixel() {
    let d = dem(Layout::Strips { rows_per_strip: 8 }, Sample::F32, true);
    let t = GeoTiffDem::from_bytes(&d.encode(plane)).unwrap();
    let h = t
        .elevation_m(44.0 - 4.0 * 0.01, -79.5 + 10.0 * 0.01)
        .unwrap();
    assert!((h - plane(10, 4)).abs() < 1e-3, "h = {h}");
}

#[test]
fn geotiff_nodata_is_none_and_excluded_from_interpolation() {
    let d = dem(Layout::Tiles { size: 16 }, Sample::F32, false);
    let bytes = d.encode(|x, y| {
        if x == 20 && y == 10 {
            -9999.0
        } else {
            plane(x, y)
        }
    });
    let t = GeoTiffDem::from_bytes(&bytes).unwrap();
    // On the void pixel: no data.
    assert!(
        t.elevation_m(44.0 - 10.5 * 0.01, -79.5 + 20.5 * 0.01)
            .is_none()
    );
    // Near pixel (19, 10) but inside the cell touching the void: the void is left out,
    // so the answer stays in the range of the valid neighbours (never dragged to -9999).
    let h = t
        .elevation_m(44.0 - 10.6 * 0.01, -79.5 + 19.8 * 0.01)
        .unwrap();
    assert!((plane(19, 10)..=plane(20, 11)).contains(&h), "h = {h}");
    // A profile across the void is filled and counted.
    let p = profile(
        &t,
        (44.0 - 10.5 * 0.01, -79.45),
        (44.0 - 10.5 * 0.01, -79.15),
        31,
    );
    assert_eq!(p.nodata_count, 1);
    assert!(p.elevation_m.windows(2).all(|w| w[1] > w[0]));
}

#[test]
fn geotiff_rejects_projected_and_non_dem_files() {
    assert!(GeoTiffDem::from_bytes(b"not a tiff").is_err());
    assert!(GeoTiffDem::open(fixtures().join("missing.tif")).is_err());
    let d = dem(Layout::Strips { rows_per_strip: 8 }, Sample::F32, false);
    let mut bytes = d.encode(plane);
    // Flip GTModelType from 2 (geographic) to 1 (projected) in the GeoKey directory.
    let key = [0x00u8, 0x04, 0, 0, 1, 0, 2, 0]; // 1024, 0, 1, 2 little-endian
    let at = bytes.windows(8).position(|w| w == key).unwrap();
    bytes[at + 6] = 1;
    let err = GeoTiffDem::from_bytes(&bytes).unwrap_err();
    assert!(err.to_string().contains("projected"), "{err}");
}

/// The committed fixture was written by this same writer (see `regenerate_fixture`); it
/// proves a file on disk opens through the public `open` path.
#[test]
fn geotiff_fixture_on_disk() {
    let t = GeoTiffDem::open(fixtures().join("plane_tiled_f32.tif")).unwrap();
    let h = t
        .elevation_m(44.0 - 4.5 * 0.01, -79.5 + 10.5 * 0.01)
        .unwrap();
    assert!((h - plane(10, 4)).abs() < 1e-3);
}

#[test]
#[ignore = "writes tests/fixtures/plane_tiled_f32.tif; run by hand to regenerate"]
fn regenerate_fixture() {
    let d = dem(Layout::Tiles { size: 16 }, Sample::F32, false);
    std::fs::write(fixtures().join("plane_tiled_f32.tif"), d.encode(plane)).unwrap();
}

// ---------------------------------------------------------------------------------------
// Terrarium tiles.

/// Real tiles fetched once from AWS Terrain Tiles (zoom 11, x 574, y 745 and 746): Ajax,
/// Ontario and the Lake Ontario shore.
#[test]
fn terrarium_real_tile_ajax() {
    let cache = TerrariumCache::new(fixtures().join("terrarium"), 11);
    // Ajax sits roughly 80 to 110 m above sea level (Lake Ontario's surface is 74 to 75 m
    // per the International Great Lakes Datum; the town rises gently north of the shore).
    let town = cache.elevation_m(43.85, -79.03).unwrap();
    assert!((76.0..=130.0).contains(&town), "town = {town}");
    // Open water well offshore, in tile y = 746: the lake surface.
    let lake = cache.elevation_m(43.75, -79.00).unwrap();
    assert!((lake - 74.5).abs() < 3.0, "lake = {lake}");
    // Terrain rises inland (north) towards the Oak Ridges Moraine.
    let north = cache.elevation_m(43.95, -79.03).unwrap();
    assert!(north > town, "north = {north}, town = {town}");
    // A tile that is not cached answers None, and a layered stack falls through.
    assert!(cache.elevation_m(45.5, -75.0).is_none());
    let stack = Layered::new()
        .with(TerrariumCache::new(fixtures().join("terrarium"), 11))
        .with(Flat::new(-1.0));
    assert_eq!(stack.elevation_m(45.5, -75.0), Some(-1.0));
    assert_eq!(stack.elevation_m(43.85, -79.03), Some(town));
    assert_eq!(cache.corrupt_tiles(), 0);
    assert!((cache.resolution_m(43.85) - 55.1).abs() < 0.5);
}

fn write_tile(root: &Path, z: u8, x: u32, y: u32, height: impl Fn(usize, usize) -> f64) {
    let mut rgb = Vec::with_capacity(TILE_SIZE * TILE_SIZE * 3);
    for row in 0..TILE_SIZE {
        for col in 0..TILE_SIZE {
            // Terrarium encoding, written from its definition.
            let v = height(col, row) + 32_768.0;
            let r = (v / 256.0).floor();
            let g = (v - r * 256.0).floor();
            let b = ((v - v.floor()) * 256.0).floor();
            rgb.extend([r as u8, g as u8, b as u8]);
        }
    }
    let path = tile_path(root, z, x, y);
    std::fs::create_dir_all(path.parent().unwrap()).unwrap();
    let file = std::io::BufWriter::new(std::fs::File::create(path).unwrap());
    let mut enc = png::Encoder::new(file, TILE_SIZE as u32, TILE_SIZE as u32);
    enc.set_color(png::ColorType::Rgb);
    enc.set_depth(png::BitDepth::Eight);
    enc.write_header().unwrap().write_image_data(&rgb).unwrap();
}

#[test]
fn terrarium_encoding_and_cross_tile_interpolation() {
    let root = temp_dir("terrarium");
    let z = 10;
    // Two tiles side by side; height is a plane in global pixel x, negative on the left.
    let (x0, y0) = (300u32, 370u32);
    for dx in 0..2u32 {
        write_tile(&root, z, x0 + dx, y0, |col, _| {
            -200.25 + 0.5 * (dx as usize * TILE_SIZE + col) as f64
        });
    }
    // A broken file must read as "no data", not crash.
    let bad = tile_path(&root, z, x0 + 2, y0);
    std::fs::create_dir_all(bad.parent().unwrap()).unwrap();
    std::fs::write(&bad, b"not a png").unwrap();

    let cache = TerrariumCache::new(&root, z).with_max_tiles(4);
    // Invert tile_xy: position of global pixel coordinate (px, py) in tile units.
    let pos = |px: f64, py: f64| {
        let n = f64::from(1u32 << z);
        let lon = (f64::from(x0) + (px + 0.5) / 256.0) / n * 360.0 - 180.0;
        let yt = (f64::from(y0) + (py + 0.5) / 256.0) / n;
        let lat = (std::f64::consts::PI * (1.0 - 2.0 * yt))
            .sinh()
            .atan()
            .to_degrees();
        (lat, lon)
    };
    let check = |px: f64, want: f64| {
        let (lat, lon) = pos(px, 100.0);
        let (tx, _) = tile_xy(lat, lon, z).unwrap();
        assert!((tx - (f64::from(x0) + (px + 0.5) / 256.0)).abs() < 1e-9);
        let h = cache.elevation_m(lat, lon).unwrap();
        assert!((h - want).abs() < 1e-6, "px = {px}: h = {h}, want {want}");
    };
    check(0.0, -200.25); // negative heights and the 1/256 m fraction survive
    check(10.0, -195.25);
    check(100.5, -150.0); // bilinear between pixel centres
    check(255.5, -72.5); // across the tile boundary
    check(256.0, -72.25);
    // Left edge of the left tile: neighbour missing, value held.
    let (lat, lon) = pos(-0.4, 100.0);
    assert!((cache.elevation_m(lat, lon).unwrap() + 200.25).abs() < 1e-6);
    // Corrupt neighbour tile.
    let (lat, lon) = pos(600.0, 100.0);
    assert!(cache.elevation_m(lat, lon).is_none());
    assert_eq!(cache.corrupt_tiles(), 1);
    std::fs::remove_dir_all(&root).unwrap();
}

#[test]
fn layered_prefers_the_first_source_with_data() {
    let d = dem(Layout::Strips { rows_per_strip: 8 }, Sample::I16, false);
    let local = GeoTiffDem::from_bytes(&d.encode(plane)).unwrap();
    let global = Synthetic::new(3);
    let stack = Layered::new().with(local.clone()).with(global);
    assert_eq!(stack.len(), 2);
    assert_eq!(
        stack.elevation_m(43.9, -79.3),
        local.elevation_m(43.9, -79.3)
    );
    assert_eq!(
        stack.elevation_m(10.0, 10.0),
        global.elevation_m(10.0, 10.0)
    );
    assert!(Layered::new().elevation_m(0.0, 0.0).is_none());
    // A profile that starts inside the local DEM and leaves it has no gaps.
    let p = profile(&stack, (43.9, -79.3), (43.9, -78.5), 50);
    assert_eq!(p.nodata_count, 0);
}
