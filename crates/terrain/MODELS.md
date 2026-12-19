# terrain: models, data and checks

All heights are metres above mean sea level as stored in the source data (orthometric,
EGM96/EGM2008 for the usual DEMs). No vertical datum conversion is done. Positions are
WGS-84 degrees. The library never uses the network; only the `terrain-fetch` binary
(feature `fetch`, off by default) does, when a person runs it.

## Geodesy (`geo`)

| Function | Method | Accuracy / limits | Checked against |
|---|---|---|---|
| `distance_m`, `bearings_deg`, `initial_bearing_deg` | Vincenty inverse (1975) on the WGS-84 ellipsoid | Sub-millimetre for ordinary paths. Near-antipodal pairs, where the iteration does not converge in 200 steps, fall back to haversine on the mean radius (error up to about 0.5 %). | Flinders Peak to Buninyong, Geoscience Australia GDA Technical Manual: 54 972.271 m, 306°52′05.37″, 127°10′25.07″. Reached: 2 mm, 1e-5 degrees. Equator arc `a·Δλ` to 1 mm; WGS-84 quarter meridian 10 001 965.729 m to 1 cm. |
| `haversine_m`, `intermediate_point`, `destination` | Spherical, mean radius 6 371 008.8 m | Spherical: up to 0.3 % distance difference from the ellipsoid. Used only to place profile samples. | Self-consistency (destination, then distance, to 1 mm). |

`profile()` places samples on the **spherical** great circle and scales the distance axis
so its total equals the **Vincenty** distance. The sideways offset between the spherical
great circle and the true geodesic is far below DEM resolution for paths up to a few
thousand kilometres.

## Elevation sources

| Source | What it is | Simplifications | Checked against |
|---|---|---|---|
| `Flat` | Constant height. | None. | Trivial. |
| `Synthetic` | Seeded fractal value noise (SplitMix64 lattice hash, quintic smoothing, up to 12 octaves, each half the wavelength and amplitude). Deterministic on every platform. | Not a model of any real place. Lattice is in degrees, so cells narrow in longitude towards the poles. | Determinism, bounds (`base ± amplitude`), continuity (< 5 m per 11 m step with defaults). |
| `GeoTiffDem` | Single-band GeoTIFF in a geographic CRS, read with the `tiff` crate, held in memory as `f32`, bilinear between pixel centres. Stripped and tiled layouts; uncompressed, LZW, Deflate; integer or float samples; `ModelPixelScale` + `ModelTiepoint`; `GTRasterType` area/point; `GDAL_NODATA`, NaN and values ≤ −32767 are no-data. | Rejects projected or geocentric CRSs (`GTModelType` 1 or 3), rotated grids (`ModelTransformation` only), multi-band files. Does not read the EPSG code, so a geographic CRS other than WGS-84 (for example NAD83) is used as if it were WGS-84 (about 1 to 2 m horizontally in North America). BigTIFF and other compressions depend on the `tiff` crate. Whole raster is loaded (a 3601 × 3601 one-degree SRTM cell is 52 MB). A no-data neighbour is left out of the interpolation and the weights renormalised; if the nearest pixel is no-data the answer is `None`. | Files written by an independent minimal TIFF writer in the tests (not the `tiff` crate's encoder): a plane sampled at and between pixel centres to 1e-3 m, for 3 layouts × 2 sample types; pixel-is-point half-pixel shift; tile padding never leaks; no-data handling; projected file rejected. Not checked against a GDAL-produced file in this session. |
| `TerrariumCache` | Directory of cached AWS Terrain Tiles ("terrarium" PNG, Web Mercator `z/x/y`, 256 px): `elevation = R·256 + G + B/256 − 32768`. Bilinear between pixel centres, across tile edges when the neighbour is cached. | One zoom level per cache object. A missing or corrupt tile answers `None` (count in `corrupt_tiles()`), and that answer is remembered for the life of the object. Resolution about 55 m per pixel at zoom 11 and 27 m at zoom 12 at 44° N. Source data is a mosaic (SRTM, NED, ETOPO1 and others) with its own errors, typically several metres. Water surfaces are whatever the mosaic holds. | Encoding and cross-tile interpolation exact to 1e-6 m on tiles written from the definition; tile indices against the OpenStreetMap wiki example (51.51202, 0.02435, z17 → 65544/43582). Two real tiles (z11, x574, y745 and y746): Ajax, Ontario reads between 76 and 130 m, open Lake Ontario within 3 m of its 74.5 m surface, ground rises to the north. |
| `Layered` | First source that answers wins. | No blending at the seam between sources. | Falls through on `None`; profile across a seam has no gaps. |

## Profile and curvature

| Function | Formula | Notes | Checked against |
|---|---|---|---|
| `profile` | `n` equally spaced samples, ends included. | No-data samples are filled by linear interpolation between valid neighbours (nearest value at the ends, 0 m if the whole path is empty) and counted in `nodata_count`. Callers choose `n`; a spacing near the DEM resolution is sensible. | Axis length, gap filling, serde round trip. |
| `earth_bulge_m` | `d1·d2 / (2kR)`, R = 6 371 008.8 m | Effective-earth-radius model, default `k = 4/3` (ITU-R P.453 median). Parabolic approximation, good to well beyond 500 km. | 25 km + 25 km at k = 4/3: 36.79 m (textbook `d1·d2/(12.74k)` in km). |
| `radio_horizon_m` | `sqrt(2kRh)` | Smooth earth. | 100 m → 41.2 km (`4.12·sqrt(h)` rule). |
| `fresnel_radius_m` | `sqrt(n·λ·d1·d2/(d1+d2))` | | 10 km at 2.4 GHz mid-path: 17.67 m (`8.657·sqrt(D/f)` rule). |
| `los_clearance`, `clearance_profile_m` | Straight ray between antenna tops over terrain plus bulge; minimum clearance and minimum clearance / F1 over interior samples. | Terrain only: no buildings or trees. Sampled at profile points, so a narrow ridge between samples can be missed. | Smooth-earth LOS ends at the sum of the two radio horizons (within 2 %); single hill case by hand. |

## `terrain-fetch`

Downloads `https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{z}/{x}/{y}.png` for a
bounding box (or centre and radius) and zoom into `{out}/{z}/{x}/{y}.png`. Skips tiles
already present, validates each PNG before an atomic rename, refuses more than
`--max-tiles` (default 400). TLS through `ureq` + `rustls` with the operating-system
certificate store; honours `HTTPS_PROXY`. Attribution for the dataset:
<https://registry.opendata.aws/terrain-tiles/>.
