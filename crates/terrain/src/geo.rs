//! WGS-84 distance and bearing helpers.
//!
//! * [`distance_m`] and [`bearings_deg`] use Vincenty's inverse formula on the WGS-84
//!   ellipsoid (sub-millimetre for ordinary paths). For nearly antipodal points, where
//!   Vincenty does not converge, they fall back to the spherical haversine result on the
//!   mean earth radius (error up to about 0.5 %).
//! * [`intermediate_point`] and [`destination`] are **spherical** (great circle on the
//!   mean-radius sphere). The cross-track difference from the true geodesic is far below
//!   terrain-data resolution for paths up to a few thousand kilometres.

/// WGS-84 semi-major axis, metres.
pub const WGS84_A_M: f64 = 6_378_137.0;
/// WGS-84 flattening.
pub const WGS84_F: f64 = 1.0 / 298.257_223_563;
/// Mean earth radius (IUGG R1), metres. Used for spherical helpers and earth bulge.
pub const EARTH_RADIUS_M: f64 = 6_371_008.8;

/// Great-circle (haversine) distance on the mean-radius sphere, metres.
pub fn haversine_m(a: (f64, f64), b: (f64, f64)) -> f64 {
    EARTH_RADIUS_M * central_angle_rad(a, b)
}

/// Central angle between two points on the sphere, radians.
fn central_angle_rad(a: (f64, f64), b: (f64, f64)) -> f64 {
    let (p1, p2) = (a.0.to_radians(), b.0.to_radians());
    let dp = p2 - p1;
    let dl = (b.1 - a.1).to_radians();
    let h = (dp / 2.0).sin().powi(2) + p1.cos() * p2.cos() * (dl / 2.0).sin().powi(2);
    2.0 * h.sqrt().clamp(0.0, 1.0).asin()
}

/// Result of Vincenty's inverse problem.
struct Inverse {
    distance_m: f64,
    initial_deg: f64,
    final_deg: f64,
}

fn vincenty_inverse(a: (f64, f64), b: (f64, f64)) -> Option<Inverse> {
    let f = WGS84_F;
    let semi_b = WGS84_A_M * (1.0 - f);
    let u1 = ((1.0 - f) * a.0.to_radians().tan()).atan();
    let u2 = ((1.0 - f) * b.0.to_radians().tan()).atan();
    let l = (b.1 - a.1).to_radians();
    // Wrap the longitude difference to [-pi, pi].
    let l =
        (l + std::f64::consts::PI).rem_euclid(2.0 * std::f64::consts::PI) - std::f64::consts::PI;
    let (su1, cu1) = u1.sin_cos();
    let (su2, cu2) = u2.sin_cos();

    let mut lambda = l;
    for _ in 0..200 {
        let (sl, cl) = lambda.sin_cos();
        let sin_sigma = ((cu2 * sl).powi(2) + (cu1 * su2 - su1 * cu2 * cl).powi(2)).sqrt();
        if sin_sigma == 0.0 {
            return Some(Inverse {
                distance_m: 0.0,
                initial_deg: 0.0,
                final_deg: 0.0,
            });
        }
        let cos_sigma = su1 * su2 + cu1 * cu2 * cl;
        let sigma = sin_sigma.atan2(cos_sigma);
        let sin_alpha = cu1 * cu2 * sl / sin_sigma;
        let cos2_alpha = 1.0 - sin_alpha * sin_alpha;
        let cos_2sm = if cos2_alpha == 0.0 {
            0.0
        } else {
            cos_sigma - 2.0 * su1 * su2 / cos2_alpha
        };
        let c = f / 16.0 * cos2_alpha * (4.0 + f * (4.0 - 3.0 * cos2_alpha));
        let next = l
            + (1.0 - c)
                * f
                * sin_alpha
                * (sigma
                    + c * sin_sigma * (cos_2sm + c * cos_sigma * (-1.0 + 2.0 * cos_2sm * cos_2sm)));
        let done = (next - lambda).abs() < 1e-12;
        lambda = next;
        if done {
            let u_sq = cos2_alpha * (WGS84_A_M * WGS84_A_M - semi_b * semi_b) / (semi_b * semi_b);
            let big_a =
                1.0 + u_sq / 16384.0 * (4096.0 + u_sq * (-768.0 + u_sq * (320.0 - 175.0 * u_sq)));
            let big_b = u_sq / 1024.0 * (256.0 + u_sq * (-128.0 + u_sq * (74.0 - 47.0 * u_sq)));
            let d_sigma = big_b
                * sin_sigma
                * (cos_2sm
                    + big_b / 4.0
                        * (cos_sigma * (-1.0 + 2.0 * cos_2sm * cos_2sm)
                            - big_b / 6.0
                                * cos_2sm
                                * (-3.0 + 4.0 * sin_sigma * sin_sigma)
                                * (-3.0 + 4.0 * cos_2sm * cos_2sm)));
            let (sl, cl) = lambda.sin_cos();
            let init = (cu2 * sl).atan2(cu1 * su2 - su1 * cu2 * cl);
            let fin = (cu1 * sl).atan2(-su1 * cu2 + cu1 * su2 * cl);
            return Some(Inverse {
                distance_m: semi_b * big_a * (sigma - d_sigma),
                initial_deg: init.to_degrees().rem_euclid(360.0),
                final_deg: fin.to_degrees().rem_euclid(360.0),
            });
        }
    }
    None
}

/// Geodesic distance on the WGS-84 ellipsoid between `(lat, lon)` points in degrees,
/// metres (Vincenty inverse; haversine fallback near the antipode).
pub fn distance_m(a: (f64, f64), b: (f64, f64)) -> f64 {
    match vincenty_inverse(a, b) {
        Some(inv) => inv.distance_m,
        None => haversine_m(a, b),
    }
}

/// Initial and final bearing of the path from `a` to `b`, degrees clockwise from true
/// north in `[0, 360)` (Vincenty inverse; spherical fallback near the antipode). The final
/// bearing is the direction of travel on arrival at `b`. Both are 0 for coincident points.
pub fn bearings_deg(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    match vincenty_inverse(a, b) {
        Some(inv) => (inv.initial_deg, inv.final_deg),
        None => (
            spherical_bearing_deg(a, b),
            (spherical_bearing_deg(b, a) + 180.0).rem_euclid(360.0),
        ),
    }
}

/// Initial bearing from `a` to `b`, degrees clockwise from true north in `[0, 360)`.
pub fn initial_bearing_deg(a: (f64, f64), b: (f64, f64)) -> f64 {
    bearings_deg(a, b).0
}

fn spherical_bearing_deg(a: (f64, f64), b: (f64, f64)) -> f64 {
    let (p1, p2) = (a.0.to_radians(), b.0.to_radians());
    let dl = (b.1 - a.1).to_radians();
    let y = dl.sin() * p2.cos();
    let x = p1.cos() * p2.sin() - p1.sin() * p2.cos() * dl.cos();
    y.atan2(x).to_degrees().rem_euclid(360.0)
}

fn wrap_lon(lon: f64) -> f64 {
    (lon + 180.0).rem_euclid(360.0) - 180.0
}

/// Point a fraction `t` (0 = `a`, 1 = `b`) of the way along the spherical great circle
/// from `a` to `b`. Returns `(lat, lon)` in degrees.
pub fn intermediate_point(a: (f64, f64), b: (f64, f64), t: f64) -> (f64, f64) {
    let delta = central_angle_rad(a, b);
    if delta < 1e-12 {
        return a;
    }
    let (p1, l1) = (a.0.to_radians(), a.1.to_radians());
    let (p2, l2) = (b.0.to_radians(), b.1.to_radians());
    let sd = delta.sin();
    if sd.abs() < 1e-12 {
        // Antipodal: the great circle is not unique; interpolate linearly.
        return (a.0 + (b.0 - a.0) * t, wrap_lon(a.1 + (b.1 - a.1) * t));
    }
    let wa = ((1.0 - t) * delta).sin() / sd;
    let wb = (t * delta).sin() / sd;
    let x = wa * p1.cos() * l1.cos() + wb * p2.cos() * l2.cos();
    let y = wa * p1.cos() * l1.sin() + wb * p2.cos() * l2.sin();
    let z = wa * p1.sin() + wb * p2.sin();
    (
        z.atan2((x * x + y * y).sqrt()).to_degrees(),
        y.atan2(x).to_degrees(),
    )
}

/// Point reached from `start` after `distance_m` along the spherical great circle with
/// the given initial bearing (degrees clockwise from north). Returns `(lat, lon)`.
pub fn destination(start: (f64, f64), bearing_deg: f64, distance_m: f64) -> (f64, f64) {
    let delta = distance_m / EARTH_RADIUS_M;
    let theta = bearing_deg.to_radians();
    let (p1, l1) = (start.0.to_radians(), start.1.to_radians());
    let p2 = (p1.sin() * delta.cos() + p1.cos() * delta.sin() * theta.cos())
        .clamp(-1.0, 1.0)
        .asin();
    let l2 = l1 + (theta.sin() * delta.sin() * p1.cos()).atan2(delta.cos() - p1.sin() * p2.sin());
    (p2.to_degrees(), wrap_lon(l2.to_degrees()))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Flinders Peak - Buninyong line, the worked example in Geoscience Australia's GDA
    /// Technical Manual (GRS80 ellipsoid, which differs from WGS-84 by < 0.1 mm over this
    /// length): distance 54 972.271 m, forward azimuth 306 deg 52' 05.37", reverse
    /// azimuth 127 deg 10' 25.07".
    #[test]
    fn vincenty_flinders_buninyong() {
        let flinders = (
            -(37.0 + 57.0 / 60.0 + 3.72030 / 3600.0),
            144.0 + 25.0 / 60.0 + 29.52440 / 3600.0,
        );
        let buninyong = (
            -(37.0 + 39.0 / 60.0 + 10.15610 / 3600.0),
            143.0 + 55.0 / 60.0 + 35.38390 / 3600.0,
        );
        let d = distance_m(flinders, buninyong);
        assert!((d - 54_972.271).abs() < 0.002, "d = {d}");
        let (init, fin) = bearings_deg(flinders, buninyong);
        let want_init = 306.0 + 52.0 / 60.0 + 5.37 / 3600.0;
        // Published reverse azimuth is Buninyong -> Flinders; our final bearing is that + 180.
        let want_fin = (127.0 + 10.0 / 60.0 + 25.07 / 3600.0 + 180.0) % 360.0;
        assert!((init - want_init).abs() < 1e-5, "init = {init}");
        assert!((fin - want_fin).abs() < 1e-5, "fin = {fin}");
    }

    #[test]
    fn equator_and_meridian_closed_forms() {
        // Along the equator the geodesic is the equator: a * delta-lon.
        let d = distance_m((0.0, 10.0), (0.0, 11.0));
        assert!((d - WGS84_A_M * 1f64.to_radians()).abs() < 1e-3);
        // Quarter meridian of WGS-84: 10 001 965.729 m.
        let q = distance_m((0.0, 0.0), (90.0, 0.0));
        assert!((q - 10_001_965.729).abs() < 0.01, "q = {q}");
    }

    #[test]
    fn coincident_and_antipodal_do_not_fail() {
        assert_eq!(distance_m((43.85, -79.03), (43.85, -79.03)), 0.0);
        let d = distance_m((0.0, 0.0), (0.0, 180.0));
        assert!(d > 19.9e6 && d < 20.1e6);
    }

    #[test]
    fn destination_and_intermediate_agree() {
        let a = (43.85, -79.03);
        let b = destination(a, 60.0, 50_000.0);
        assert!((haversine_m(a, b) - 50_000.0).abs() < 1e-3);
        let mid = intermediate_point(a, b, 0.5);
        assert!((haversine_m(a, mid) - 25_000.0).abs() < 1e-3);
        assert!((haversine_m(mid, b) - 25_000.0).abs() < 1e-3);
        assert!((spherical_bearing_deg(a, b) - 60.0).abs() < 1e-9);
    }
}
