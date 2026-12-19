//! `terrain-fetch`: download terrarium elevation tiles into a cache directory.
//!
//! This is the only code in the crate that uses the network, it is built only with
//! `--features fetch`, and it runs only when a person starts it. Simulation runs read the
//! cache through `terrain::TerrariumCache` and never fetch.
//!
//! ```text
//! terrain-fetch --center 43.85,-79.03 --radius-km 10 --zoom 11 --out ~/sim-cache/terrarium
//! terrain-fetch --bbox 43.7,-79.3,44.0,-78.8 --zoom 12 --out DIR [--max-tiles 400]
//! ```
//!
//! Data: Mapzen / AWS Terrain Tiles (public dataset; see
//! <https://registry.opendata.aws/terrain-tiles/> for attribution requirements).

use std::{path::PathBuf, process::ExitCode, time::Duration};

use terrain::{decode_terrarium_png, tile_path, tiles_for_bbox};

const BASE_URL: &str = "https://s3.amazonaws.com/elevation-tiles-prod/terrarium";
const USAGE: &str = "usage: terrain-fetch (--bbox S,W,N,E | --center LAT,LON --radius-km R) \
--zoom Z --out DIR [--max-tiles N]";

struct Args {
    bbox: (f64, f64, f64, f64),
    zoom: u8,
    out: PathBuf,
    max_tiles: usize,
}

fn parse_list(s: &str, n: usize) -> Result<Vec<f64>, String> {
    let v: Result<Vec<f64>, _> = s.split(',').map(|p| p.trim().parse::<f64>()).collect();
    match v {
        Ok(v) if v.len() == n && v.iter().all(|x| x.is_finite()) => Ok(v),
        _ => Err(format!("expected {n} comma-separated numbers, got '{s}'")),
    }
}

fn parse_args() -> Result<Args, String> {
    let mut bbox = None;
    let mut center = None;
    let mut radius_km = None;
    let mut zoom = None;
    let mut out = None;
    let mut max_tiles = 400usize;
    let mut it = std::env::args().skip(1);
    while let Some(flag) = it.next() {
        let mut value = || it.next().ok_or_else(|| format!("{flag} needs a value"));
        match flag.as_str() {
            "--bbox" => {
                let v = parse_list(&value()?, 4)?;
                bbox = Some((v[0], v[1], v[2], v[3]));
            }
            "--center" => {
                let v = parse_list(&value()?, 2)?;
                center = Some((v[0], v[1]));
            }
            "--radius-km" => radius_km = Some(parse_list(&value()?, 1)?[0]),
            "--zoom" => zoom = Some(value()?.parse::<u8>().map_err(|e| e.to_string())?),
            "--out" => out = Some(PathBuf::from(value()?)),
            "--max-tiles" => {
                max_tiles = value()?
                    .parse()
                    .map_err(|e: std::num::ParseIntError| e.to_string())?
            }
            "-h" | "--help" => return Err(USAGE.to_string()),
            other => return Err(format!("unknown argument '{other}'\n{USAGE}")),
        }
    }
    let bbox = match (bbox, center, radius_km) {
        (Some(b), None, None) => b,
        (None, Some((lat, lon)), Some(r)) if r > 0.0 => {
            let dlat = r / 111.32;
            let dlon = r / (111.32 * lat.to_radians().cos().max(0.01));
            (lat - dlat, lon - dlon, lat + dlat, lon + dlon)
        }
        _ => {
            return Err(format!(
                "give either --bbox or --center with --radius-km\n{USAGE}"
            ));
        }
    };
    let zoom = zoom.ok_or_else(|| format!("--zoom is required\n{USAGE}"))?;
    if zoom > 15 {
        return Err("terrarium tiles stop at zoom 15".to_string());
    }
    Ok(Args {
        bbox,
        zoom,
        out: out.ok_or_else(|| format!("--out is required\n{USAGE}"))?,
        max_tiles,
    })
}

fn run() -> Result<(), String> {
    let args = parse_args()?;
    let (s, w, n, e) = args.bbox;
    let tiles = tiles_for_bbox(s, w, n, e, args.zoom);
    if tiles.is_empty() {
        return Err("bounding box is empty or invalid (south,west,north,east)".to_string());
    }
    if tiles.len() > args.max_tiles {
        return Err(format!(
            "{} tiles needed, more than --max-tiles {}; lower the zoom or raise the limit",
            tiles.len(),
            args.max_tiles
        ));
    }
    // Trust the operating system's certificate store (honours SSL_CERT_FILE), and pick
    // up HTTPS_PROXY from the environment (ureq's default).
    let agent: ureq::Agent = ureq::Agent::config_builder()
        .timeout_global(Some(Duration::from_secs(60)))
        .user_agent("terrain-fetch/0.1")
        .tls_config(
            ureq::tls::TlsConfig::builder()
                .root_certs(ureq::tls::RootCerts::PlatformVerifier)
                .build(),
        )
        .build()
        .into();

    let (mut fetched, mut skipped, mut bytes_total) = (0usize, 0usize, 0usize);
    for (x, y) in &tiles {
        let path = tile_path(&args.out, args.zoom, *x, *y);
        if path.exists() {
            skipped += 1;
            continue;
        }
        let url = format!("{BASE_URL}/{}/{x}/{y}.png", args.zoom);
        let bytes = agent
            .get(&url)
            .call()
            .map_err(|err| format!("GET {url}: {err}"))?
            .body_mut()
            .with_config()
            .limit(8 * 1024 * 1024)
            .read_to_vec()
            .map_err(|err| format!("reading {url}: {err}"))?;
        decode_terrarium_png(&bytes)
            .map_err(|err| format!("{url} is not a terrarium tile: {err}"))?;
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir).map_err(|err| format!("{}: {err}", dir.display()))?;
        }
        // Write to a temporary name first so a partial download is never read as a tile.
        let tmp = path.with_extension("png.part");
        std::fs::write(&tmp, &bytes).map_err(|err| format!("{}: {err}", tmp.display()))?;
        std::fs::rename(&tmp, &path).map_err(|err| format!("{}: {err}", path.display()))?;
        fetched += 1;
        bytes_total += bytes.len();
        println!("{}/{x}/{y}.png  {} bytes", args.zoom, bytes.len());
    }
    println!(
        "done: {fetched} fetched ({bytes_total} bytes), {skipped} already cached, in {}",
        args.out.display()
    );
    Ok(())
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(msg) => {
            eprintln!("terrain-fetch: {msg}");
            ExitCode::FAILURE
        }
    }
}
