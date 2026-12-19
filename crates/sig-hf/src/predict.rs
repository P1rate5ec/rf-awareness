//! Point-to-point prediction, coverage grid and the 24-hour MUF/LUF curve.

use crate::geo::{
    Site, great_circle_m, hop_count, hop_geometry, intermediate_point, secant_at_height,
};
use crate::groundwave::{Ground, ground_wave_loss_db};
use crate::iono::IonoParams;
use crate::loss::{
    Layer, above_muf_loss_db, absorption_index, d_layer_absorption_db, free_space_loss_db,
};
use crate::noise::{
    Environment, atmospheric_fa_db_approx, combine_fa_db, galactic_fa_db, man_made_fa_db,
    noise_power_dbm,
};
use crate::solar::{solar_zenith_deg, sun_position};
use crate::{HfError, HopGeometry};
use serde::{Deserialize, Serialize};

/// Height used for the D-layer incidence angle in the absorption formula, m.
const ABSORPTION_HEIGHT_M: f64 = 100e3;

/// One HF circuit seen from the sending site: everything except the receiver's
/// position and the time.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct HfLink {
    /// Sending site.
    pub tx: Site,
    /// Frequency, Hz (2 MHz to 30 MHz).
    pub frequency_hz: f64,
    /// Sender power, dBm (100 W is 50 dBm).
    pub tx_power_dbm: f64,
    /// Sending antenna gain toward the path, dBi.
    pub tx_antenna_gain_dbi: f64,
    /// Receiving antenna gain toward the path, dBi.
    pub rx_antenna_gain_dbi: f64,
    /// Receiver bandwidth, Hz (3000 for SSB voice, 500 for CW).
    pub bandwidth_hz: f64,
    /// SNR the service needs in that bandwidth, dB.
    pub required_snr_db: f64,
    /// Man-made noise environment at the receiver.
    pub environment: Environment,
    /// Ground constants for the ground wave, or `None` to leave the ground wave out.
    pub ground: Option<Ground>,
    /// Ionosphere and path settings.
    pub iono: IonoParams,
}

/// How the signal travels.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Mode {
    /// Reflection from the F2 layer.
    F2,
    /// Reflection from the E layer.
    E,
    /// Ground wave.
    GroundWave,
}

/// A coarse class from the median SNR margin. This is not a statistical circuit
/// reliability like VOACAP's REL: there is no day-to-day or fading distribution.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Reliability {
    /// Frequency above the MUF of every mode (skip zone or band closed).
    Closed,
    /// Open, but the median SNR is below the required SNR.
    Poor,
    /// Margin of 0 to 10 dB: works in the median, fades out often.
    Marginal,
    /// Margin of 10 dB or more.
    Good,
}

/// Result for one receiver location and time.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Prediction {
    /// Great-circle distance, m.
    pub distance_m: f64,
    /// Mode with the highest received power.
    pub mode: Mode,
    /// Number of hops (0 for ground wave).
    pub hops: u32,
    /// Take-off angle of the chosen sky-wave mode, degrees (0 for ground wave).
    pub elevation_deg: f64,
    /// Path basic MUF: the larger of the F2 and E values, Hz.
    pub muf_hz: f64,
    /// F2-layer MUF for the path (lowest over the hops), Hz.
    pub f2_muf_hz: f64,
    /// E-layer MUF for the path, Hz.
    pub e_muf_hz: f64,
    /// Lowest foF2 over the control points, Hz.
    pub fo_f2_hz: f64,
    /// Whether the frequency is at or below the MUF of the chosen mode (always true
    /// for ground wave).
    pub open: bool,
    /// Whether the receiver is inside the sky-wave skip zone: the frequency is above
    /// the MUF for this distance although it is below the MUF for some longer hop.
    pub in_skip_zone: bool,
    /// Free-space loss along the slant path (or ground path), dB.
    pub free_space_loss_db: f64,
    /// D-layer absorption (or ground-wave excess loss), dB.
    pub absorption_db: f64,
    /// Ground reflection losses, dB.
    pub ground_reflection_loss_db: f64,
    /// Above-MUF loss, dB.
    pub above_muf_loss_db: f64,
    /// Total loss between isotropic antennas, dB.
    pub total_loss_db: f64,
    /// Median received power, dBm.
    pub rx_power_dbm: f64,
    /// External noise figure at the receiver, dB above `k T0 b`.
    pub noise_fa_db: f64,
    /// Noise power in the bandwidth, dBm.
    pub noise_dbm: f64,
    /// Median SNR in the bandwidth, dB.
    pub snr_db: f64,
    /// SNR minus the required SNR, dB.
    pub margin_db: f64,
    /// Class.
    pub reliability: Reliability,
}

/// A grid of predictions for a map layer. Rows run south to north, values row-major,
/// matching the platform's field contract.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CoverageGrid {
    /// South-west corner.
    pub sw: Site,
    /// North-east corner.
    pub ne: Site,
    /// Number of rows (latitude steps).
    pub rows: usize,
    /// Number of columns (longitude steps).
    pub cols: usize,
    /// Median SNR per cell, dB.
    pub snr_db: Vec<f64>,
    /// Whether the band is open to each cell (frequency at or below the MUF).
    pub open: Vec<bool>,
    /// Whether each cell is usable: open and SNR at or above the required SNR.
    pub usable: Vec<bool>,
}

/// One point of the daily MUF/LUF curve.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MufLufPoint {
    /// Time, unix seconds.
    pub unix_s: f64,
    /// Path basic MUF, Hz.
    pub muf_hz: f64,
    /// Lowest usable frequency for this link's power, antennas, bandwidth, noise and
    /// required SNR, Hz. `None` when no frequency from 2 MHz up to the MUF works.
    pub luf_hz: Option<f64>,
}

struct SkyMode {
    mode: Mode,
    hops: u32,
    geometry: HopGeometry,
    muf_hz: f64,
    free_space_db: f64,
    absorption_db: f64,
    reflection_db: f64,
    above_muf_db: f64,
}

impl SkyMode {
    fn total(&self) -> f64 {
        self.free_space_db + self.absorption_db + self.reflection_db + self.above_muf_db
    }
}

struct PathState {
    distance_m: f64,
    f2: SkyMode,
    e: SkyMode,
    f2_screened: bool,
    fo_f2_min_hz: f64,
}

impl HfLink {
    fn validate(&self, frequency_hz: f64) -> Result<(), HfError> {
        if !(frequency_hz.is_finite() && (2e6..=30e6).contains(&frequency_hz)) {
            return Err(HfError::Frequency(frequency_hz));
        }
        if !(self.bandwidth_hz.is_finite() && self.bandwidth_hz > 0.0) {
            return Err(HfError::Parameter("bandwidth_hz must be positive"));
        }
        let i = &self.iono;
        if !(i.f2_height_m > i.e_height_m && i.e_height_m > ABSORPTION_HEIGHT_M) {
            return Err(HfError::Parameter(
                "heights must satisfy 100 km < e_height_m < f2_height_m",
            ));
        }
        if !(0.0..45.0).contains(&i.min_elevation_deg) {
            return Err(HfError::Parameter("min_elevation_deg must be in 0..45"));
        }
        if !(i.obliquity_correction > 0.0 && i.r12 >= 0.0) {
            return Err(HfError::Parameter(
                "obliquity_correction and r12 must be positive",
            ));
        }
        Ok(())
    }

    /// Evaluate one layer's mode: equal hops, control point at the middle of each hop.
    fn sky_mode(
        &self,
        rx: Site,
        unix_s: f64,
        f_hz: f64,
        layer: Layer,
        distance_m: f64,
    ) -> (SkyMode, f64, f64) {
        let iono = &self.iono;
        let height = match layer {
            Layer::F2 => iono.f2_height_m,
            Layer::E => iono.e_height_m,
        };
        let hops = hop_count(distance_m, height, iono.min_elevation_deg);
        let geometry = hop_geometry(distance_m / f64::from(hops), height);
        let sec_d = secant_at_height(geometry.elevation_deg, ABSORPTION_HEIGHT_M);
        let sec_e = secant_at_height(geometry.elevation_deg, iono.e_height_m);
        let factor = geometry.obliquity_factor() * iono.obliquity_correction;
        let mut muf = f64::MAX;
        let mut fo_f2_min = f64::MAX;
        let mut e_cutoff: f64 = 0.0;
        let mut absorption = 0.0;
        for k in 0..hops {
            let cp = intermediate_point(self.tx, rx, (f64::from(k) + 0.5) / f64::from(hops));
            let fo_f2 = iono.fo_f2_hz(unix_s, cp.lat_deg, cp.lon_deg);
            let fo_e = iono.fo_e_hz(unix_s, cp.lat_deg, cp.lon_deg);
            fo_f2_min = fo_f2_min.min(fo_f2);
            e_cutoff = e_cutoff.max(fo_e * sec_e);
            let critical = match layer {
                Layer::F2 => fo_f2,
                Layer::E => fo_e,
            };
            muf = muf.min(critical * factor);
            let zenith = solar_zenith_deg(unix_s, cp.lat_deg, cp.lon_deg);
            let index = absorption_index(zenith, iono.r12, iono.night_absorption_floor);
            absorption += d_layer_absorption_db(f_hz, iono.gyro_hz, sec_d, index);
        }
        let mode = SkyMode {
            mode: match layer {
                Layer::F2 => Mode::F2,
                Layer::E => Mode::E,
            },
            hops,
            geometry,
            muf_hz: muf,
            free_space_db: free_space_loss_db(f_hz, geometry.slant_m * f64::from(hops)),
            absorption_db: absorption,
            reflection_db: f64::from(hops - 1) * iono.ground_reflection_loss_db,
            above_muf_db: above_muf_loss_db(f_hz, muf, layer),
        };
        (mode, e_cutoff, fo_f2_min)
    }

    fn path_state(&self, rx: Site, unix_s: f64, f_hz: f64) -> PathState {
        let distance_m = great_circle_m(self.tx, rx).max(1e3);
        let (f2, e_cutoff, fo_f2_min) = self.sky_mode(rx, unix_s, f_hz, Layer::F2, distance_m);
        let (e, _, _) = self.sky_mode(rx, unix_s, f_hz, Layer::E, distance_m);
        PathState {
            distance_m,
            // The F2 ray must first pass through the E layer: it does not when the
            // frequency is below the E-layer cutoff for the ray's angle.
            f2_screened: f_hz < e_cutoff,
            f2,
            e,
            fo_f2_min_hz: fo_f2_min,
        }
    }

    fn noise_fa_db(&self, rx: Site, unix_s: f64, f_hz: f64) -> f64 {
        let sun = sun_position(unix_s);
        let zenith = solar_zenith_deg(unix_s, rx.lat_deg, rx.lon_deg);
        combine_fa_db(&[
            man_made_fa_db(self.environment, f_hz),
            galactic_fa_db(f_hz),
            atmospheric_fa_db_approx(f_hz, rx.lat_deg, sun.declination_deg, zenith),
        ])
    }

    /// Prediction for a receiver at `rx` at time `unix_s`, at the link's frequency.
    ///
    /// # Errors
    /// When the frequency is outside 2 to 30 MHz or a parameter is out of range.
    pub fn predict(&self, rx: Site, unix_s: f64) -> Result<Prediction, HfError> {
        self.predict_at(rx, unix_s, self.frequency_hz)
    }

    /// Prediction at another frequency with the rest of the link unchanged.
    ///
    /// # Errors
    /// When the frequency is outside 2 to 30 MHz or a parameter is out of range.
    pub fn predict_at(
        &self,
        rx: Site,
        unix_s: f64,
        frequency_hz: f64,
    ) -> Result<Prediction, HfError> {
        self.validate(frequency_hz)?;
        let st = self.path_state(rx, unix_s, frequency_hz);
        // Best sky-wave mode: the lower total loss of the E mode and, unless the E
        // layer screens it, the F2 mode.
        let sky = if st.f2_screened || st.e.total() < st.f2.total() {
            &st.e
        } else {
            &st.f2
        };
        let eirp_side = self.tx_power_dbm + self.tx_antenna_gain_dbi + self.rx_antenna_gain_dbi;
        let noise_fa_db = self.noise_fa_db(rx, unix_s, frequency_hz);
        let noise_dbm = noise_power_dbm(noise_fa_db, self.bandwidth_hz);
        let sky_open = frequency_hz <= sky.muf_hz;
        let muf_hz = st.f2.muf_hz.max(st.e.muf_hz);

        let ground = self
            .ground
            .and_then(|g| ground_wave_loss_db(frequency_hz, st.distance_m, g));
        let use_ground = ground.is_some_and(|l| l < sky.total());

        let (mode, hops, elevation_deg, open, fs, absorb, refl, above, total) = match ground {
            Some(loss) if use_ground => {
                let fs = free_space_loss_db(frequency_hz, st.distance_m);
                (
                    Mode::GroundWave,
                    0,
                    0.0,
                    true,
                    fs,
                    loss - fs,
                    0.0,
                    0.0,
                    loss,
                )
            }
            _ => (
                sky.mode,
                sky.hops,
                sky.geometry.elevation_deg,
                sky_open,
                sky.free_space_db,
                sky.absorption_db,
                sky.reflection_db,
                sky.above_muf_db,
                sky.total(),
            ),
        };
        // Skip zone: closed here, yet the same layer would return this frequency over
        // a longer single hop.
        let grazing = secant_at_height(0.0, self.iono.f2_height_m) * self.iono.obliquity_correction;
        let in_skip_zone = !sky_open && sky.hops == 1 && frequency_hz <= st.fo_f2_min_hz * grazing;
        let rx_power_dbm = eirp_side - total;
        let snr_db = rx_power_dbm - noise_dbm;
        let margin_db = snr_db - self.required_snr_db;
        let reliability = if !open {
            Reliability::Closed
        } else if margin_db < 0.0 {
            Reliability::Poor
        } else if margin_db < 10.0 {
            Reliability::Marginal
        } else {
            Reliability::Good
        };
        Ok(Prediction {
            distance_m: st.distance_m,
            mode,
            hops,
            elevation_deg,
            muf_hz,
            f2_muf_hz: st.f2.muf_hz,
            e_muf_hz: st.e.muf_hz,
            fo_f2_hz: st.fo_f2_min_hz,
            open,
            in_skip_zone,
            free_space_loss_db: fs,
            absorption_db: absorb,
            ground_reflection_loss_db: refl,
            above_muf_loss_db: above,
            total_loss_db: total,
            rx_power_dbm,
            noise_fa_db,
            noise_dbm,
            snr_db,
            margin_db,
            reliability,
        })
    }

    /// Predictions on a latitude/longitude grid for a map layer. Cell centres are
    /// spread evenly from `sw` to `ne` inclusive; a grid that crosses the date line
    /// should be given with `ne.lon_deg` greater than 180.
    ///
    /// # Errors
    /// When the grid is empty or the link is not valid.
    pub fn coverage_grid(
        &self,
        sw: Site,
        ne: Site,
        rows: usize,
        cols: usize,
        unix_s: f64,
    ) -> Result<CoverageGrid, HfError> {
        if rows == 0 || cols == 0 {
            return Err(HfError::Parameter("rows and cols must be at least 1"));
        }
        let n = rows * cols;
        let mut snr_db = Vec::with_capacity(n);
        let mut open = Vec::with_capacity(n);
        let mut usable = Vec::with_capacity(n);
        let step = |lo: f64, hi: f64, i: usize, count: usize| {
            if count == 1 {
                0.5 * (lo + hi)
            } else {
                lo + (hi - lo) * i as f64 / (count - 1) as f64
            }
        };
        for r in 0..rows {
            let lat = step(sw.lat_deg, ne.lat_deg, r, rows);
            for c in 0..cols {
                let lon = step(sw.lon_deg, ne.lon_deg, c, cols);
                let p = self.predict(Site::new(lat, lon), unix_s)?;
                snr_db.push(p.snr_db);
                open.push(p.open);
                usable.push(p.open && p.margin_db >= 0.0);
            }
        }
        Ok(CoverageGrid {
            sw,
            ne,
            rows,
            cols,
            snr_db,
            open,
            usable,
        })
    }

    /// Lowest usable frequency to `rx` at `unix_s`: the lowest frequency, searched in
    /// 100 kHz steps from 2 MHz to the MUF (at most 30 MHz), at which the path is open
    /// and the median SNR meets the required SNR. The LUF depends on power, antennas,
    /// bandwidth and noise; it is a property of the link, not of the ionosphere alone.
    ///
    /// # Errors
    /// When the link is not valid.
    pub fn luf_hz(&self, rx: Site, unix_s: f64) -> Result<Option<f64>, HfError> {
        for i in 0..=280u32 {
            let f = 2e6 + 1e5 * f64::from(i);
            let p = self.predict_at(rx, unix_s, f)?;
            if p.open && p.margin_db >= 0.0 {
                return Ok(Some(f));
            }
        }
        Ok(None)
    }
}

/// MUF and LUF for the path from the link's sending site to `rx`, from `start_unix_s`
/// in steps of `step_s` for `points` points (24 hours hourly: 3600 and 25).
///
/// # Errors
/// When the link is not valid or the step is not positive.
pub fn muf_luf_curve(
    link: &HfLink,
    rx: Site,
    start_unix_s: f64,
    step_s: f64,
    points: usize,
) -> Result<Vec<MufLufPoint>, HfError> {
    if !(step_s.is_finite() && step_s > 0.0) {
        return Err(HfError::Parameter("step_s must be positive"));
    }
    let mut out = Vec::with_capacity(points);
    for i in 0..points {
        let t = start_unix_s + step_s * i as f64;
        // The MUF does not depend on the frequency asked for; 10 MHz is a placeholder.
        let p = link.predict_at(rx, t, 10e6)?;
        out.push(MufLufPoint {
            unix_s: t,
            muf_hz: p.muf_hz,
            luf_hz: link.luf_hz(rx, t)?,
        });
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geo::skip_distance_m;
    use crate::solar::tests::EQUINOX_2024;

    /// Ottawa-like site.
    const TX: Site = Site {
        lat_deg: 45.4,
        lon_deg: -75.7,
    };
    /// About 1150 km south-west (Chicago-like).
    const RX_MID: Site = Site {
        lat_deg: 41.9,
        lon_deg: -87.6,
    };
    /// About 2870 km west (Calgary-like).
    const RX_FAR: Site = Site {
        lat_deg: 51.0,
        lon_deg: -114.1,
    };
    /// Local noon and midnight near longitude -82 (UTC-5.5 h).
    const NOON: f64 = EQUINOX_2024 + 17.5 * 3600.0;
    const MIDNIGHT: f64 = EQUINOX_2024 + 5.5 * 3600.0;

    fn link(f_hz: f64) -> HfLink {
        HfLink {
            tx: TX,
            frequency_hz: f_hz,
            tx_power_dbm: 50.0,
            tx_antenna_gain_dbi: 2.0,
            rx_antenna_gain_dbi: 2.0,
            bandwidth_hz: 3000.0,
            required_snr_db: 10.0,
            environment: Environment::Residential,
            ground: None,
            iono: IonoParams {
                r12: 100.0,
                ..IonoParams::default()
            },
        }
    }

    /// The MUF follows the secant law: with a measured foF2 of 7 MHz and a 300 km
    /// mirror, a 2500 km hop has sec(phi) = 3.11 (hand: theta = 0.19620 rad,
    /// elevation 7.53 deg, sin(phi) = 0.9468), so the MUF is 21.7 MHz.
    #[test]
    fn muf_is_fo_f2_times_secant() {
        let mut l = link(14e6);
        l.iono.fo_f2_override_hz = Some(7e6);
        l.iono.fo_e_override_hz = Some(1e6);
        // Due north along a meridian: 22.483 degrees of latitude is 2500 km.
        let rx = Site::new(TX.lat_deg - 22.483, TX.lon_deg);
        let p = l.predict(rx, NOON).unwrap();
        assert!((p.distance_m - 2500e3).abs() < 500.0);
        assert_eq!((p.mode, p.hops), (Mode::F2, 1));
        assert!((p.elevation_deg - 7.53).abs() < 0.05, "{}", p.elevation_deg);
        assert!((p.f2_muf_hz / 1e6 - 21.75).abs() < 0.1, "{}", p.f2_muf_hz);
        assert!(p.open && !p.in_skip_zone);
    }

    /// Above foF2 there is a skip zone: 14 MHz with foF2 = 7 MHz is closed out to the
    /// skip distance (about 1000 km) and open beyond it; below foF2 there is none.
    #[test]
    fn skip_zone_exists_above_fo_f2() {
        let mut l = link(14e6);
        l.iono.fo_f2_override_hz = Some(7e6);
        l.iono.fo_e_override_hz = Some(1e6);
        let skip = skip_distance_m(14e6, 7e6, 300e3).unwrap();
        let at = |d_m: f64, l: &HfLink| {
            let rx = Site::new(TX.lat_deg - d_m / 111_194.9, TX.lon_deg);
            l.predict(rx, MIDNIGHT).unwrap()
        };
        for d in [100e3, 400e3, skip - 30e3] {
            let p = at(d, &l);
            assert!(!p.open && p.in_skip_zone, "{d}");
            assert_eq!(p.reliability, Reliability::Closed);
            assert!(p.above_muf_loss_db > 5.0);
        }
        for d in [skip + 30e3, 1500e3, 2500e3] {
            let p = at(d, &l);
            assert!(p.open && !p.in_skip_zone, "{d}");
            assert_eq!(p.above_muf_loss_db, 0.0);
        }
        // Signal is much stronger just outside the skip zone than just inside.
        assert!(at(skip + 30e3, &l).snr_db > at(skip - 200e3, &l).snr_db + 15.0);
        // 5 MHz is below foF2: open at every distance, including overhead (NVIS).
        let low = HfLink {
            frequency_hz: 5e6,
            ..l
        };
        for d in [50e3, 300e3, 900e3] {
            let p = at(d, &low);
            assert!(p.open && !p.in_skip_zone, "{d}");
        }
        // 28 MHz is above 3.37 * foF2: closed everywhere and not a skip zone.
        let high = HfLink {
            frequency_hz: 28e6,
            ..l
        };
        let p = at(2500e3, &high);
        assert!(!p.open && !p.in_skip_zone);
    }

    /// Day against night with the built-in climatology at R12 = 100: the MUF is
    /// higher by day; 3.5 MHz is absorbed by day and good at night; 21 MHz over a
    /// long hop is open by day and closed at night.
    #[test]
    fn day_and_night() {
        let l80 = link(3.5e6);
        let day = l80.predict(RX_MID, NOON).unwrap();
        let night = l80.predict(RX_MID, MIDNIGHT).unwrap();
        assert!(
            day.muf_hz > 1.5 * night.muf_hz,
            "{} {}",
            day.muf_hz,
            night.muf_hz
        );
        assert!(day.absorption_db > night.absorption_db + 25.0);
        assert!(
            night.snr_db > day.snr_db + 20.0,
            "{} {}",
            night.snr_db,
            day.snr_db
        );
        assert!(night.open);
        assert_eq!(night.reliability, Reliability::Good);
        assert!(day.margin_db < 0.0, "{}", day.margin_db);

        let l15 = link(21e6);
        let day = l15.predict(RX_FAR, NOON + 3600.0).unwrap();
        let night = l15.predict(RX_FAR, MIDNIGHT + 3600.0).unwrap();
        assert!(day.open, "day MUF {}", day.muf_hz);
        assert_eq!(day.reliability, Reliability::Good);
        assert!(!night.open, "night MUF {}", night.muf_hz);
        assert_eq!(night.reliability, Reliability::Closed);
    }

    /// The 24-hour curve: MUF peaks in local daytime, and the LUF is higher by day
    /// than at night (absorption) and never above the MUF.
    #[test]
    fn muf_luf_curve_shape() {
        let l = link(7e6);
        let curve = muf_luf_curve(&l, RX_MID, EQUINOX_2024, 3600.0, 25).unwrap();
        assert_eq!(curve.len(), 25);
        let at = |h: usize| curve[h];
        let (noon, midnight) = (at(18), at(6));
        assert!(noon.muf_hz > midnight.muf_hz);
        let max = curve.iter().map(|p| p.muf_hz).fold(0.0, f64::max);
        let peak_hour = curve.iter().position(|p| p.muf_hz == max).unwrap();
        assert!((15..=23).contains(&peak_hour), "{peak_hour}");
        let (ln, lm) = (noon.luf_hz.unwrap(), midnight.luf_hz.unwrap());
        assert!(ln > lm + 2e6, "{ln} {lm}");
        for p in &curve {
            if let Some(luf) = p.luf_hz {
                assert!(luf <= p.muf_hz + 1e5);
            }
        }
    }

    /// The coverage grid shows the skip zone as a closed patch around the sender with
    /// open cells beyond it.
    #[test]
    fn coverage_grid_shows_skip_zone() {
        let mut l = link(14e6);
        l.iono.fo_f2_override_hz = Some(7e6);
        l.iono.fo_e_override_hz = Some(1e6);
        let sw = Site::new(TX.lat_deg - 25.0, TX.lon_deg - 35.0);
        let ne = Site::new(TX.lat_deg + 25.0, TX.lon_deg + 35.0);
        let g = l.coverage_grid(sw, ne, 21, 21, MIDNIGHT).unwrap();
        assert_eq!(g.snr_db.len(), 441);
        let centre = 10 * 21 + 10;
        assert!(!g.open[centre]);
        // South edge, centre column: 25 degrees = 2780 km away, open.
        assert!(g.open[10]);
        assert!(g.usable[10]);
        let open = g.open.iter().filter(|o| **o).count();
        assert!(open > 100 && open < 420, "{open}");
        // Same answer as a direct call, and deterministic.
        let direct = l
            .predict(Site::new(sw.lat_deg, TX.lon_deg), MIDNIGHT)
            .unwrap();
        assert_eq!(g.snr_db[10], direct.snr_db);
        assert_eq!(g, l.coverage_grid(sw, ne, 21, 21, MIDNIGHT).unwrap());
        assert!(l.coverage_grid(sw, ne, 0, 3, MIDNIGHT).is_err());
    }

    /// Multi-hop paths: hop count grows with distance, each extra hop costs a ground
    /// reflection, and the E layer carries short daytime paths on low bands.
    #[test]
    fn hops_and_modes() {
        let mut l = link(10e6);
        l.iono.fo_f2_override_hz = Some(9e6);
        l.iono.fo_e_override_hz = Some(1e6);
        let rx = |deg: f64| Site::new(TX.lat_deg - deg, TX.lon_deg);
        let one = l.predict(rx(20.0), MIDNIGHT).unwrap();
        let three = l.predict(rx(80.0), MIDNIGHT).unwrap();
        assert_eq!((one.hops, three.hops), (1, 3));
        assert_eq!(three.ground_reflection_loss_db, 4.0);
        assert!(three.total_loss_db > one.total_loss_db);
        // Strong E layer (foE 3.8 MHz): a 5 MHz ray at a low angle cannot reach F2.
        l.iono.fo_e_override_hz = Some(3.8e6);
        let p = l.predict_at(rx(12.0), NOON, 5e6).unwrap();
        assert_eq!(p.mode, Mode::E);
        assert!(p.open);
    }

    /// Ground wave fills in the skip zone at short range when ground constants are
    /// given, and is absent otherwise.
    #[test]
    fn ground_wave_at_short_range() {
        let mut l = link(14e6);
        l.iono.fo_f2_override_hz = Some(7e6);
        l.iono.fo_e_override_hz = Some(1e6);
        let rx = Site::new(TX.lat_deg - 0.09, TX.lon_deg); // 10 km
        let sky_only = l.predict(rx, MIDNIGHT).unwrap();
        assert!(!sky_only.open);
        l.ground = Some(Ground::SEA);
        let with_ground = l.predict(rx, MIDNIGHT).unwrap();
        assert_eq!(with_ground.mode, Mode::GroundWave);
        assert!(with_ground.open && with_ground.snr_db > sky_only.snr_db + 20.0);
        assert_eq!(with_ground.reliability, Reliability::Good);
        // Beyond the flat-Earth limit the ground wave is not offered.
        let far = l
            .predict(Site::new(TX.lat_deg - 2.0, TX.lon_deg), MIDNIGHT)
            .unwrap();
        assert_ne!(far.mode, Mode::GroundWave);
    }

    #[test]
    fn rejects_bad_input_and_serialises() {
        assert!(link(1e6).predict(RX_MID, NOON).is_err());
        assert!(link(31e6).predict(RX_MID, NOON).is_err());
        let mut l = link(7e6);
        l.bandwidth_hz = 0.0;
        assert!(l.predict(RX_MID, NOON).is_err());
        let p = link(7e6).predict(RX_MID, NOON).unwrap();
        let back: Prediction = serde_json::from_str(&serde_json::to_string(&p).unwrap()).unwrap();
        assert!((back.snr_db - p.snr_db).abs() < 1e-9 && back.mode == p.mode);
        // Same place as the sender: no panic, finite numbers.
        let here = link(7e6).predict(TX, NOON).unwrap();
        assert!(here.snr_db.is_finite());
    }
}
