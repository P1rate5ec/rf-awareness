//! Link geometry: surface sites on rotating bodies, elevation, solar separation.

use crate::DeepSpaceError;
use crate::ephem::{Body, norm, position_m, sub};
use serde::{Deserialize, Serialize};

/// Mean obliquity of the ecliptic at J2000, degrees.
const OBLIQUITY_DEG: f64 = 23.439_291_1;

/// One end of a link.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "at", rename_all = "snake_case")]
pub enum Endpoint {
    /// The body's centre: use for an orbiter or a spacecraft near the body (the orbit
    /// itself, and occultation of an orbiter by its planet, are not modelled).
    Center { body: Body },
    /// A site on the surface of Earth or Mars. Planetocentric latitude, east longitude.
    Surface {
        body: Body,
        lat_deg: f64,
        lon_deg: f64,
        alt_m: f64,
    },
}

impl Endpoint {
    /// The body this endpoint belongs to.
    #[must_use]
    pub fn body(&self) -> Body {
        match *self {
            Self::Center { body } | Self::Surface { body, .. } => body,
        }
    }
}

/// IAU rotation model at `d` days from J2000: pole right ascension and declination
/// (ICRF, degrees) and prime meridian angle `W` (degrees).
fn rotation(body: Body, d: f64) -> Result<(f64, f64, f64), DeepSpaceError> {
    let t = d / 36_525.0;
    match body {
        // Earth: precessing pole from the IAU WGCCRE report (Archinal et al. 2011,
        // Table 1: ra = -0.641 T, dec = 90 - 0.557 T). The prime meridian follows the
        // Earth rotation angle ERA = 280.46061837504 + 360.985612288808 d (IERS
        // Conventions 2010, eq. 5.15, UT1 taken as UTC), measured from a non-precessing
        // origin, so W = ERA - 90 - ra. (The report's own W = 190.147 + 360.9856235 d
        // is 0.3 degrees off by the 2020s and is not used.) Nutation, polar motion and
        // UT1-UTC are ignored: site directions good to a few hundredths of a degree.
        Body::Earth => Ok((
            -0.641 * t,
            90.0 - 0.557 * t,
            190.460_618_375_04 + 360.985_612_288_808 * d + 0.641 * t,
        )),
        // Mars: IAU WGCCRE report (Archinal et al. 2011), secular terms.
        Body::Mars => Ok((
            317.681_43 - 0.1061 * t,
            52.886_50 - 0.0609 * t,
            176.630 + 350.891_982_26 * d,
        )),
        other => Err(DeepSpaceError::NoRotationModel(other)),
    }
}

fn equatorial_to_ecliptic(v: [f64; 3]) -> [f64; 3] {
    let (s, c) = OBLIQUITY_DEG.to_radians().sin_cos();
    [v[0], c * v[1] + s * v[2], -s * v[1] + c * v[2]]
}

/// Unit vector (ecliptic J2000) from a body's centre to a surface site at `jd`.
fn site_unit(body: Body, lat_deg: f64, lon_deg: f64, jd: f64) -> Result<[f64; 3], DeepSpaceError> {
    let (ra, dec, w) = rotation(body, jd - 2_451_545.0)?;
    let w = w.rem_euclid(360.0).to_radians();
    let (sa, ca) = ra.to_radians().sin_cos();
    let (sd, cd) = dec.to_radians().sin_cos();
    // Pole p, node n (right ascension ra + 90 on the ICRF equator), m = p x n.
    let p = [cd * ca, cd * sa, sd];
    let n = [-sa, ca, 0.0];
    let m = [-sd * ca, -sd * sa, cd];
    let (sw, cw) = w.sin_cos();
    let (sl, cl) = lat_deg.to_radians().sin_cos();
    let (so, co) = lon_deg.to_radians().sin_cos();
    let mut v = [0.0; 3];
    for k in 0..3 {
        let xb = n[k] * cw + m[k] * sw;
        let yb = -n[k] * sw + m[k] * cw;
        v[k] = cl * co * xb + cl * so * yb + sl * p[k];
    }
    Ok(equatorial_to_ecliptic(v))
}

/// Position of an endpoint given its body's centre position `center_m` at `jd`.
pub(crate) fn endpoint_from_center(
    e: &Endpoint,
    center_m: [f64; 3],
    jd: f64,
) -> Result<[f64; 3], DeepSpaceError> {
    match *e {
        Endpoint::Center { .. } => Ok(center_m),
        Endpoint::Surface {
            body,
            lat_deg,
            lon_deg,
            alt_m,
        } => {
            let u = site_unit(body, lat_deg, lon_deg, jd)?;
            let r = body.radius_m() + alt_m;
            Ok([
                center_m[0] + r * u[0],
                center_m[1] + r * u[1],
                center_m[2] + r * u[2],
            ])
        }
    }
}

/// Elevation of `target_m` at an endpoint whose body centre is at `center_m`.
pub(crate) fn elevation_from_center(
    e: &Endpoint,
    center_m: [f64; 3],
    target_m: [f64; 3],
    jd: f64,
) -> Result<f64, DeepSpaceError> {
    match *e {
        Endpoint::Center { .. } => Ok(90.0),
        Endpoint::Surface {
            body,
            lat_deg,
            lon_deg,
            ..
        } => {
            let up = site_unit(body, lat_deg, lon_deg, jd)?;
            let los = sub(target_m, endpoint_from_center(e, center_m, jd)?);
            let r = norm(los).max(1e-9);
            let s = (up[0] * los[0] + up[1] * los[1] + up[2] * los[2]) / r;
            Ok(s.clamp(-1.0, 1.0).asin().to_degrees())
        }
    }
}

/// Heliocentric ecliptic J2000 position of an endpoint at `jd`, m. Surface sites use a
/// spherical body of mean radius.
pub fn endpoint_position_m(e: &Endpoint, jd: f64) -> Result<[f64; 3], DeepSpaceError> {
    endpoint_from_center(e, position_m(e.body(), jd), jd)
}

/// Elevation (degrees) of the point `target_m` above the local horizon of a surface
/// endpoint at `jd`. For a `Center` endpoint there is no horizon: returns 90.
/// Negative elevation means the body itself blocks the path (occultation).
pub fn elevation_deg(e: &Endpoint, target_m: [f64; 3], jd: f64) -> Result<f64, DeepSpaceError> {
    elevation_from_center(e, position_m(e.body(), jd), target_m, jd)
}

/// Angle at `observer_m` between the Sun and `target_m`, degrees (for an Earth observer
/// this is the Sun-Earth-probe angle used for solar conjunction planning).
#[must_use]
pub fn sun_separation_deg(observer_m: [f64; 3], target_m: [f64; 3]) -> f64 {
    let to_sun = [-observer_m[0], -observer_m[1], -observer_m[2]];
    let to_t = sub(target_m, observer_m);
    let d = to_sun[0] * to_t[0] + to_sun[1] * to_t[1] + to_sun[2] * to_t[2];
    (d / (norm(to_sun) * norm(to_t)).max(1e-9))
        .clamp(-1.0, 1.0)
        .acos()
        .to_degrees()
}
