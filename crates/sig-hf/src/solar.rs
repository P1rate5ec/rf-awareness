//! Low-precision solar position.
//!
//! Source: The Astronomical Almanac, "Low precision formulas for the Sun's
//! coordinates" (page C5), accurate to about 0.01 degree between 1950 and 2050; the
//! Greenwich mean sidereal time expression is the Almanac's low-precision one.

use serde::{Deserialize, Serialize};

/// Where the Sun is at an instant.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SunPosition {
    /// Declination, degrees.
    pub declination_deg: f64,
    /// Right ascension, degrees (0 to 360).
    pub right_ascension_deg: f64,
    /// Greenwich mean sidereal time, degrees (0 to 360).
    pub gmst_deg: f64,
    /// Longitude where the Sun is overhead, degrees east (-180 to 180).
    pub subsolar_lon_deg: f64,
}

fn wrap360(x: f64) -> f64 {
    x.rem_euclid(360.0)
}

/// Sun position for a time given as unix seconds (UTC).
#[must_use]
pub fn sun_position(unix_s: f64) -> SunPosition {
    // Days from J2000.0 (JD 2451545.0); the unix epoch is JD 2440587.5.
    let n = unix_s / 86_400.0 + 2_440_587.5 - 2_451_545.0;
    let mean_lon = wrap360(280.460 + 0.985_647_4 * n);
    let g = wrap360(357.528 + 0.985_600_3 * n).to_radians();
    let lambda = (mean_lon + 1.915 * g.sin() + 0.020 * (2.0 * g).sin()).to_radians();
    let eps = (23.439 - 0.000_000_4 * n).to_radians();
    let ra = wrap360((eps.cos() * lambda.sin()).atan2(lambda.cos()).to_degrees());
    let dec = (eps.sin() * lambda.sin()).asin().to_degrees();
    let gmst = wrap360(15.0 * (18.697_374_558 + 24.065_709_824_419_08 * n));
    let sub = wrap360(ra - gmst + 180.0) - 180.0;
    SunPosition {
        declination_deg: dec,
        right_ascension_deg: ra,
        gmst_deg: gmst,
        subsolar_lon_deg: sub,
    }
}

/// Solar zenith angle at a place and time, degrees (0 overhead, 90 on the horizon).
/// Geometric: no refraction.
#[must_use]
pub fn solar_zenith_deg(unix_s: f64, lat_deg: f64, lon_deg: f64) -> f64 {
    let sun = sun_position(unix_s);
    let h = (lon_deg - sun.subsolar_lon_deg).to_radians();
    let (lat, dec) = (lat_deg.to_radians(), sun.declination_deg.to_radians());
    let c = lat.sin() * dec.sin() + lat.cos() * dec.cos() * h.cos();
    c.clamp(-1.0, 1.0).acos().to_degrees()
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// 2024-03-20 00:00:00 UTC.
    pub(crate) const EQUINOX_2024: f64 = 1_710_892_800.0;
    /// 2024-06-20 00:00:00 UTC.
    pub(crate) const JUNE_SOLSTICE_2024: f64 = 1_718_841_600.0;
    /// 2024-12-21 00:00:00 UTC.
    pub(crate) const DEC_SOLSTICE_2024: f64 = 1_734_739_200.0;

    /// March equinox 2024 was at 03:06 UTC on 20 March (USNO). At that instant the
    /// declination is 0. At 12:00 UTC the equation of time is about -7.4 minutes, so
    /// the Sun is overhead near 1.9 degrees east on the equator and the zenith angle
    /// at (0, 0) is about 2 degrees.
    #[test]
    fn equinox_noon_at_equator() {
        let at_equinox = sun_position(EQUINOX_2024 + 3.0 * 3600.0 + 6.0 * 60.0);
        assert!(
            at_equinox.declination_deg.abs() < 0.02,
            "{}",
            at_equinox.declination_deg
        );
        let noon = EQUINOX_2024 + 12.0 * 3600.0;
        let z = solar_zenith_deg(noon, 0.0, 0.0);
        assert!(z < 2.5, "{z}");
        let sun = sun_position(noon);
        assert!(
            (sun.subsolar_lon_deg - 1.86).abs() < 0.15,
            "{}",
            sun.subsolar_lon_deg
        );
        assert!(solar_zenith_deg(noon, sun.declination_deg, sun.subsolar_lon_deg) < 0.01);
        // Midnight on the other side of the Earth.
        assert!(solar_zenith_deg(noon, 0.0, 180.0) > 175.0);
        // Sunrise line: 90 degrees of longitude away on the equator.
        let z = solar_zenith_deg(noon, 0.0, sun.subsolar_lon_deg - 90.0);
        assert!((z - 90.0).abs() < 0.2);
    }

    /// Solstices 2024: 20 June 20:51 UTC and 21 December 09:21 UTC (USNO);
    /// declination +23.44 and -23.44 degrees.
    #[test]
    fn solstice_declination() {
        let june = sun_position(JUNE_SOLSTICE_2024 + 20.85 * 3600.0);
        assert!(
            (june.declination_deg - 23.44).abs() < 0.02,
            "{}",
            june.declination_deg
        );
        let dec = sun_position(DEC_SOLSTICE_2024 + 9.35 * 3600.0);
        assert!(
            (dec.declination_deg + 23.44).abs() < 0.02,
            "{}",
            dec.declination_deg
        );
        // Smallest zenith angle of the day at latitude 45 N in June: 45 - 23.44.
        let mut min = 180.0f64;
        for i in 0..1440 {
            min = min.min(solar_zenith_deg(
                JUNE_SOLSTICE_2024 + 60.0 * f64::from(i),
                45.0,
                10.0,
            ));
        }
        assert!((min - 21.56).abs() < 0.05, "{min}");
    }

    /// Equation of time: early November the Sun is about 16.4 minutes ahead of the
    /// mean Sun (4.1 degrees west of the mean noon meridian at 12:00 UTC); mid
    /// February about 14.2 minutes behind.
    #[test]
    fn equation_of_time() {
        // 2024-11-03 12:00 UTC = 1730635200.
        let nov = sun_position(1_730_635_200.0);
        assert!(
            (nov.subsolar_lon_deg / 15.0 * 60.0 + 16.4).abs() < 0.3,
            "{}",
            nov.subsolar_lon_deg
        );
        // 2024-02-11 12:00 UTC = 1707652800.
        let feb = sun_position(1_707_652_800.0);
        assert!(
            (feb.subsolar_lon_deg / 15.0 * 60.0 - 14.2).abs() < 0.3,
            "{}",
            feb.subsolar_lon_deg
        );
    }
}
