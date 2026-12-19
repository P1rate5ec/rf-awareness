//! Path losses: free space, D-layer absorption and the loss above the MUF.

/// Free-space loss over a path of `distance_m`, dB:
/// `32.45 + 20 log10(f / MHz) + 20 log10(d / km)`.
#[must_use]
pub fn free_space_loss_db(frequency_hz: f64, distance_m: f64) -> f64 {
    32.45 + 20.0 * (frequency_hz / 1e6).log10() + 20.0 * (distance_m.max(1.0) / 1e3).log10()
}

/// Absorption index `I = (1 + 0.0037 R12) cos(0.881 chi)^1.3`, with a night-time floor.
///
/// Source: Lucas and Haydon, "Predicting statistical performance indexes for high
/// frequency ionospheric telecommunications systems", ESSA Technical Report IER
/// 1-ITSA 1, 1966, as used in IONCAP and reproduced in Davies, "Ionospheric Radio"
/// (1990), chapter 7. `cos(0.881 chi)` stays positive to a zenith angle of 102
/// degrees, which carries the absorption smoothly through twilight.
#[must_use]
pub fn absorption_index(zenith_deg: f64, r12: f64, night_floor: f64) -> f64 {
    let c = (0.881 * zenith_deg.clamp(0.0, 180.0)).to_radians().cos();
    let day = if c > 0.0 && zenith_deg < 102.2 {
        (1.0 + 0.0037 * r12) * c.powf(1.3)
    } else {
        0.0
    };
    day.max(night_floor)
}

/// Non-deviative D-layer absorption for one hop, dB:
///
/// `L = 677.2 * sec(phi_D) * I / ((f + f_H)^1.98 + 10.2)`
///
/// with `f` and the gyrofrequency `f_H` in MHz, `phi_D` the angle of incidence at
/// 100 km and `I` the absorption index (Lucas and Haydon 1966; see
/// [`absorption_index`]). This is the older ITS/IONCAP form, not the ITU-R P.533
/// procedure and not George and Bradley's.
#[must_use]
pub fn d_layer_absorption_db(
    frequency_hz: f64,
    gyro_hz: f64,
    secant_at_100km: f64,
    index: f64,
) -> f64 {
    let f = (frequency_hz + gyro_hz) / 1e6;
    677.2 * secant_at_100km * index / (f.powf(1.98) + 10.2)
}

/// Which layer a mode uses, for the above-MUF loss.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Layer {
    /// E layer.
    E,
    /// F2 layer.
    F2,
}

/// Extra loss when the frequency is above the basic MUF of the mode, dB.
///
/// ITU-R P.533 form: F2 modes `36 sqrt(f / fb - 1) + 5` dB, at most 62 dB; E modes
/// `130 (f / fb - 1)^2` dB, at most 81 dB. Zero at or below the MUF. The constants
/// were entered from the Recommendation as remembered and are listed in `MODELS.md`
/// as not re-checked against the current text.
#[must_use]
pub fn above_muf_loss_db(frequency_hz: f64, basic_muf_hz: f64, layer: Layer) -> f64 {
    if basic_muf_hz <= 0.0 {
        return match layer {
            Layer::E => 81.0,
            Layer::F2 => 62.0,
        };
    }
    let x = frequency_hz / basic_muf_hz - 1.0;
    if x <= 0.0 {
        return 0.0;
    }
    match layer {
        Layer::E => (130.0 * x * x).min(81.0),
        Layer::F2 => (36.0 * x.sqrt() + 5.0).min(62.0),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn free_space_values() {
        // 10 MHz over 1000 km: 32.45 + 20 + 60 = 112.45 dB.
        assert!((free_space_loss_db(10e6, 1000e3) - 112.45).abs() < 1e-9);
    }

    /// Hand values of the Lucas and Haydon formula. Overhead Sun, R12 = 100:
    /// I = 1.37. With sec(phi_D) = 5.1 (5 degree take-off) and f_H = 1.3 MHz:
    /// 7 MHz: 677.2 * 5.1 * 1.37 / (8.3^1.98 + 10.2) = 4731.6 / 76.24 = 62.1 dB;
    /// 14 MHz: 4731.6 / (15.3^1.98 + 10.2) = 4731.6 / 231.9 = 20.4 dB.
    #[test]
    fn absorption_hand_values() {
        let i = absorption_index(0.0, 100.0, 0.1);
        assert!((i - 1.37).abs() < 1e-9);
        let l7 = d_layer_absorption_db(7e6, 1.3e6, 5.1, i);
        let l14 = d_layer_absorption_db(14e6, 1.3e6, 5.1, i);
        assert!((l7 - 62.1).abs() < 0.3, "{l7}");
        assert!((l14 - 20.4).abs() < 0.2, "{l14}");
        // Roughly inverse-square in frequency well above the gyrofrequency.
        let l28 = d_layer_absorption_db(28e6, 1.3e6, 5.1, i);
        assert!((l14 / l28 - 3.6).abs() < 0.3);
    }

    #[test]
    fn absorption_index_day_and_night() {
        assert!(absorption_index(60.0, 0.0, 0.1) > 0.4);
        assert!(absorption_index(30.0, 100.0, 0.1) > absorption_index(30.0, 0.0, 0.1));
        assert_eq!(absorption_index(110.0, 100.0, 0.1), 0.1);
        assert_eq!(absorption_index(170.0, 100.0, 0.1), 0.1);
        // Monotonic through twilight.
        let mut last = f64::MAX;
        for z in 0..=180 {
            let i = absorption_index(f64::from(z), 50.0, 0.1);
            assert!(i <= last + 1e-12);
            last = i;
        }
    }

    #[test]
    fn above_muf() {
        assert_eq!(above_muf_loss_db(10e6, 12e6, Layer::F2), 0.0);
        // f / fb = 1.25: 36 * 0.5 + 5 = 23 dB (F2); 130 * 0.0625 = 8.1 dB (E).
        assert!((above_muf_loss_db(15e6, 12e6, Layer::F2) - 23.0).abs() < 1e-9);
        assert!((above_muf_loss_db(15e6, 12e6, Layer::E) - 8.125).abs() < 1e-9);
        assert_eq!(above_muf_loss_db(60e6, 12e6, Layer::F2), 62.0);
        assert_eq!(above_muf_loss_db(60e6, 12e6, Layer::E), 81.0);
    }
}
