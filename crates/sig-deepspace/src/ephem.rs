//! Positions of the Sun, planets and Moon.

use serde::{Deserialize, Serialize};

/// Astronomical unit, m (IAU 2012).
pub const AU_M: f64 = 149_597_870_700.0;
/// Speed of light, m/s.
pub const C_M_S: f64 = 299_792_458.0;

/// Solar-system bodies with a position model.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Body {
    Sun,
    Mercury,
    Venus,
    Earth,
    Moon,
    Mars,
    Jupiter,
    Saturn,
    Uranus,
    Neptune,
}

impl Body {
    /// Mean radius, m (IAU 2015 nominal / NSSDC fact sheets, rounded).
    #[must_use]
    pub fn radius_m(self) -> f64 {
        match self {
            Self::Sun => 695_700e3,
            Self::Mercury => 2_439.7e3,
            Self::Venus => 6_051.8e3,
            Self::Earth => 6_371.0e3,
            Self::Moon => 1_737.4e3,
            Self::Mars => 3_389.5e3,
            Self::Jupiter => 69_911e3,
            Self::Saturn => 58_232e3,
            Self::Uranus => 25_362e3,
            Self::Neptune => 24_622e3,
        }
    }
}

/// Julian date from Unix seconds (UTC).
#[must_use]
pub fn jd_from_unix_s(unix_s: f64) -> f64 {
    unix_s / 86_400.0 + 2_440_587.5
}

/// Julian date from a Gregorian calendar date and time (UTC). Valid for years after 1582.
#[must_use]
pub fn jd_from_utc(year: i32, month: u32, day: u32, hour: u32, minute: u32, second: f64) -> f64 {
    let (y, m) = if month <= 2 {
        (f64::from(year) - 1.0, f64::from(month) + 12.0)
    } else {
        (f64::from(year), f64::from(month))
    };
    let a = (y / 100.0).floor();
    let b = 2.0 - a + (a / 4.0).floor();
    (365.25 * (y + 4716.0)).floor() + (30.6001 * (m + 1.0)).floor() + f64::from(day) + b - 1524.5
        + (f64::from(hour) + f64::from(minute) / 60.0 + second / 3600.0) / 24.0
}

/// Geocentric ecliptic position of the Moon, m: the low-precision series of the
/// *Astronomical Almanac* (section D, "Low-precision formulae for geocentric coordinates
/// of the Moon"): about 0.3 degrees in longitude, 0.2 degrees in latitude and 0.2 % in
/// distance. The series gives the ecliptic of date; the precession since J2000 (0.014
/// degrees per year) is not removed.
fn moon_geocentric_m(jd: f64) -> [f64; 3] {
    let t = (jd - 2_451_545.0) / 36_525.0;
    let s = |a: f64, b: f64| (a + b * t).to_radians().sin();
    let c = |a: f64, b: f64| (a + b * t).to_radians().cos();
    let lon = 218.32 + 481_267.881 * t + 6.29 * s(135.0, 477_198.87) - 1.27 * s(259.3, -413_335.36)
        + 0.66 * s(235.7, 890_534.22)
        + 0.21 * s(269.9, 954_397.74)
        - 0.19 * s(357.5, 35_999.05)
        - 0.11 * s(186.5, 966_404.03);
    let lat = 5.13 * s(93.3, 483_202.02) + 0.28 * s(228.2, 960_400.89)
        - 0.28 * s(318.3, 6_003.15)
        - 0.17 * s(217.6, -407_332.21);
    let parallax = 0.9508
        + 0.0518 * c(135.0, 477_198.87)
        + 0.0095 * c(259.3, -413_335.36)
        + 0.0078 * c(235.7, 890_534.22)
        + 0.0028 * c(269.9, 954_397.74);
    let r = 6_378_140.0 / parallax.to_radians().sin();
    let (lo, la) = (lon.to_radians(), lat.to_radians());
    [
        r * la.cos() * lo.cos(),
        r * la.cos() * lo.sin(),
        r * la.sin(),
    ]
}

/// Heliocentric ecliptic J2000 position of a body's centre at Julian date `jd`, metres.
///
/// Planets: VSOP87A (Bretagnon & Francou 1988) through the `vsop87` crate, full series:
/// about 1 arcsecond for Mercury to Mars and a few arcseconds for the outer planets
/// within a few thousand years of J2000. Moon: Earth plus a low-precision geocentric
/// series (about 2000 km).
#[must_use]
pub fn position_m(body: Body, jd: f64) -> [f64; 3] {
    use vsop87::vsop87a as v;
    let c = match body {
        Body::Sun => return [0.0; 3],
        Body::Mercury => v::mercury(jd),
        Body::Venus => v::venus(jd),
        Body::Earth => v::earth(jd),
        Body::Mars => v::mars(jd),
        Body::Jupiter => v::jupiter(jd),
        Body::Saturn => v::saturn(jd),
        Body::Uranus => v::uranus(jd),
        Body::Neptune => v::neptune(jd),
        Body::Moon => {
            let e = v::earth(jd);
            let m = moon_geocentric_m(jd);
            return [e.x * AU_M + m[0], e.y * AU_M + m[1], e.z * AU_M + m[2]];
        }
    };
    [c.x * AU_M, c.y * AU_M, c.z * AU_M]
}

pub(crate) fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub(crate) fn norm(a: [f64; 3]) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}

/// Geometric centre-to-centre distance at one instant, m.
#[must_use]
pub fn distance_m(a: Body, b: Body, jd: f64) -> f64 {
    norm(sub(position_m(a, jd), position_m(b, jd)))
}

/// One-way light time between two bodies' centres from the geometric distance at `jd`, s.
#[must_use]
pub fn light_time_s(a: Body, b: Body, jd: f64) -> f64 {
    distance_m(a, b, jd) / C_M_S
}

/// One-way light time for a signal *received* at `receiver` at `jd` and sent from
/// `sender` (solved by iteration, so the sender is taken where it was at emission).
#[must_use]
pub fn received_light_time_s(sender: Body, receiver: Body, jd: f64) -> f64 {
    let rx = position_m(receiver, jd);
    let mut tau = 0.0;
    for _ in 0..4 {
        tau = norm(sub(position_m(sender, jd - tau / 86_400.0), rx)) / C_M_S;
    }
    tau
}
