//! Contact windows between Earth ground stations and a remote endpoint.

use crate::DeepSpaceError;
use crate::ephem::{Body, C_M_S, norm, position_m, sub};
use crate::geometry::{Endpoint, elevation_from_center, endpoint_from_center, sun_separation_deg};
use serde::{Deserialize, Serialize};

/// An Earth ground station.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Station {
    pub name: String,
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub alt_m: f64,
}

/// Three DSN-like sites: the 70 m antennas DSS-14 (Goldstone), DSS-63 (Madrid) and
/// DSS-43 (Canberra). Coordinates rounded from DSN 810-005 module 301 (geodetic; used
/// here on a spherical Earth, a difference of up to 0.2 degrees of latitude).
#[must_use]
pub fn dsn_stations() -> Vec<Station> {
    [
        ("Goldstone", 35.426, -116.890, 1002.0),
        ("Madrid", 40.431, -4.248, 865.0),
        ("Canberra", -35.402, 148.981, 689.0),
    ]
    .iter()
    .map(|&(n, lat, lon, alt)| Station {
        name: n.to_string(),
        lat_deg: lat,
        lon_deg: lon,
        alt_m: alt,
    })
    .collect()
}

/// What makes a contact possible.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ContactConfig {
    /// The far end (planet centre for an orbiter, or a surface site on Mars).
    pub remote: Endpoint,
    pub stations: Vec<Station>,
    /// Minimum elevation at the Earth station, degrees (DSN uses 6 to 10).
    pub station_mask_deg: f64,
    /// Minimum elevation of Earth at a remote surface site, degrees.
    pub remote_mask_deg: f64,
    /// Links are treated as unavailable when the Sun-Earth-probe angle is below this,
    /// degrees (missions typically stop commanding below 2 to 3 degrees at X band).
    pub min_sun_earth_probe_deg: f64,
}

/// One window during which a station can receive from the remote endpoint.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ContactWindow {
    pub station: String,
    /// Seconds after the start of the search.
    pub start_s: f64,
    pub end_s: f64,
    /// Mean one-way light time over the window, s.
    pub light_time_s: f64,
    /// Smallest Sun-Earth-probe angle during the window, degrees.
    pub min_sep_deg: f64,
}

/// Downlink contact windows from `jd_start` for `duration_s`, sampled every `step_s`.
///
/// At each reception time `t` the station must see the remote endpoint above its mask,
/// the Sun-Earth-probe angle must exceed the limit, and (for a remote surface site)
/// Earth must have been above the remote mask at emission time `t - light time`
/// (a `Center` endpoint has no horizon, so only the first two conditions apply).
/// Window edges are accurate to one step. Windows are sorted by start, then station.
pub fn contact_windows(
    cfg: &ContactConfig,
    jd_start: f64,
    duration_s: f64,
    step_s: f64,
) -> Result<Vec<ContactWindow>, DeepSpaceError> {
    if !(step_s > 0.0 && duration_s > 0.0) {
        return Err(DeepSpaceError::Invalid(
            "step_s and duration_s must be positive",
        ));
    }
    let n = (duration_s / step_s).floor() as usize;
    let remote_body = cfg.remote.body();
    let sites: Vec<Endpoint> = cfg
        .stations
        .iter()
        .map(|st| Endpoint::Surface {
            body: Body::Earth,
            lat_deg: st.lat_deg,
            lon_deg: st.lon_deg,
            alt_m: st.alt_m,
        })
        .collect();
    // Per station: (window start, smallest Sun-Earth-probe angle, light-time sum, samples).
    let mut open: Vec<Option<(f64, f64, f64, f64)>> = vec![None; cfg.stations.len()];
    let mut out = Vec::new();
    for k in 0..=n {
        let t = k as f64 * step_s;
        let jd = jd_start + t / 86_400.0;
        let earth_pos = position_m(Body::Earth, jd);
        // Light time and remote position at emission (two fixed-point rounds).
        let mut tau = norm(sub(position_m(remote_body, jd), earth_pos)) / C_M_S;
        let mut jd_emit = jd - tau / 86_400.0;
        let mut remote_center = position_m(remote_body, jd_emit);
        tau = norm(sub(remote_center, earth_pos)) / C_M_S;
        jd_emit = jd - tau / 86_400.0;
        remote_center = position_m(remote_body, jd_emit);
        let remote_pos = endpoint_from_center(&cfg.remote, remote_center, jd_emit)?;
        let sep = sun_separation_deg(earth_pos, remote_pos);
        let remote_ok = elevation_from_center(&cfg.remote, remote_center, earth_pos, jd_emit)?
            >= cfg.remote_mask_deg;
        let common = remote_ok && sep >= cfg.min_sun_earth_probe_deg;
        for (i, st) in cfg.stations.iter().enumerate() {
            let up = common
                && elevation_from_center(&sites[i], earth_pos, remote_pos, jd)?
                    >= cfg.station_mask_deg;
            let last = k == n;
            match (open[i], up) {
                (None, true) if !last => open[i] = Some((t, sep, tau, 1.0)),
                (Some((s, m, lt, c)), true) if !last => {
                    open[i] = Some((s, m.min(sep), lt + tau, c + 1.0));
                }
                (Some((s, m, lt, c)), _) => {
                    let end = if up { t } else { t - step_s };
                    out.push(ContactWindow {
                        station: st.name.clone(),
                        start_s: s,
                        end_s: end.max(s),
                        light_time_s: lt / c,
                        min_sep_deg: m,
                    });
                    open[i] = None;
                }
                _ => {}
            }
        }
    }
    out.sort_by(|a, b| {
        a.start_s
            .total_cmp(&b.start_s)
            .then_with(|| a.station.cmp(&b.station))
    });
    Ok(out)
}
