//! Packet error rate versus SNR. An approximation, not a bit-exact modem model.
//!
//! Bit error rate uses the closed form of Elshabrawy and Robert, "Closed-Form
//! Approximation of LoRa Modulation BER Performance", IEEE Communications Letters
//! 22(9), 2018, for an AWGN channel:
//!
//! `Pb ~= 0.5 * Q( sqrt(snr * 2^(SF+1)) - sqrt(1.386 * SF + 1.154) )`
//!
//! with `snr` the linear SNR in the LoRa bandwidth. The packet error rate then treats
//! bit errors as independent: with CR 4/5 and 4/6 (error detection only) every coded
//! bit must be right; with CR 4/7 and 4/8 (Hamming, one correctable bit per codeword)
//! a codeword fails when two or more of its bits are wrong. Interleaving, Gray
//! mapping, the header, synchronisation loss and fading are not modelled, so treat
//! the curve as a smooth waterfall placed near the datasheet SNR limit, not as a
//! measured one.

use crate::{CodingRate, LoraError, LoraParams};

/// Complementary error function (Numerical Recipes `erfcc`, fractional error below
/// 1.2e-7 everywhere).
#[must_use]
pub fn erfc(x: f64) -> f64 {
    let z = x.abs();
    let t = 1.0 / (1.0 + 0.5 * z);
    let poly = -z * z - 1.265_512_23
        + t * (1.000_023_68
            + t * (0.374_091_96
                + t * (0.096_784_18
                    + t * (-0.186_288_06
                        + t * (0.278_868_07
                            + t * (-1.135_203_98
                                + t * (1.488_515_87 + t * (-0.822_152_23 + t * 0.170_872_77))))))));
    let ans = t * poly.exp();
    if x >= 0.0 { ans } else { 2.0 - ans }
}

/// Gaussian tail probability `Q(x)`.
#[must_use]
pub fn q_function(x: f64) -> f64 {
    0.5 * erfc(x / std::f64::consts::SQRT_2)
}

/// Bit error rate at an SNR (dB, in the LoRa bandwidth) on an AWGN channel.
///
/// # Errors
/// When the spreading factor is outside 5 to 12.
pub fn bit_error_rate(sf: u8, snr_db: f64) -> Result<f64, LoraError> {
    if !(5..=12).contains(&sf) {
        return Err(LoraError::SpreadingFactor(sf));
    }
    let snr = 10f64.powf(snr_db / 10.0);
    let sf_f = f64::from(sf);
    let arg = (snr * 2f64.powf(sf_f + 1.0)).sqrt() - (1.386 * sf_f + 1.154).sqrt();
    Ok((0.5 * q_function(arg)).clamp(0.0, 0.5))
}

/// Packet error rate for a payload of `payload_len` bytes at an SNR, dB.
///
/// # Errors
/// When the parameters are not valid or the payload is longer than 255 bytes.
pub fn packet_error_rate(
    params: &LoraParams,
    payload_len: usize,
    snr_db: f64,
) -> Result<f64, LoraError> {
    params.validate()?;
    if payload_len > 255 {
        return Err(LoraError::Payload(payload_len));
    }
    let p = bit_error_rate(params.sf, snr_db)?;
    let info_bits = 8 * payload_len + if params.crc { 16 } else { 0 };
    let codewords = (info_bits as f64 / 4.0).ceil();
    let n = 4.0 + f64::from(params.coding_rate.index());
    let codeword_ok = match params.coding_rate {
        CodingRate::Cr4_5 | CodingRate::Cr4_6 => (1.0 - p).powf(n),
        CodingRate::Cr4_7 | CodingRate::Cr4_8 => {
            (1.0 - p).powf(n) + n * p * (1.0 - p).powf(n - 1.0)
        }
    };
    Ok((1.0 - codeword_ok.powf(codewords)).clamp(0.0, 1.0))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::demod_snr_limit_db;

    /// Standard normal tail values (any statistics table): Q(0) = 0.5,
    /// Q(1) = 0.158655, Q(3) = 1.3499e-3, Q(5) = 2.8665e-7.
    #[test]
    fn q_function_values() {
        assert!((q_function(0.0) - 0.5).abs() < 1e-7);
        assert!((q_function(1.0) - 0.158_655).abs() < 1e-6);
        assert!((q_function(3.0) / 1.3499e-3 - 1.0).abs() < 1e-3);
        assert!((q_function(5.0) / 2.8665e-7 - 1.0).abs() < 1e-3);
        assert!((q_function(-1.0) - 0.841_345).abs() < 1e-6);
    }

    /// Hand evaluation of the closed form for SF7 at -7.5 dB: snr = 0.17783,
    /// sqrt(0.17783 * 256) = 6.7472, sqrt(10.856) = 3.2948, Q(3.4524) = 2.78e-4,
    /// Pb = 1.39e-4.
    #[test]
    fn ber_hand_value() {
        let b = bit_error_rate(7, -7.5).unwrap();
        assert!((b / 1.39e-4 - 1.0).abs() < 0.02, "{b}");
    }

    /// The waterfall sits around the datasheet limit: for a 20-byte packet the error
    /// rate is below 10 % at the limit, near 1 some 4 dB below it and negligible
    /// 3 dB above it, for every spreading factor.
    #[test]
    fn waterfall_is_near_the_snr_limit() {
        for sf in 5..=12u8 {
            let p = LoraParams::lorawan_uplink(sf, 125e3);
            let lim = demod_snr_limit_db(sf).unwrap();
            let at = packet_error_rate(&p, 20, lim).unwrap();
            let below = packet_error_rate(&p, 20, lim - 4.0).unwrap();
            let above = packet_error_rate(&p, 20, lim + 3.0).unwrap();
            assert!(at < 0.10, "SF{sf} at limit {at}");
            assert!(below > 0.9, "SF{sf} below {below}");
            assert!(above < 1e-4, "SF{sf} above {above}");
        }
    }

    #[test]
    fn monotonic_and_coding_helps() {
        let p = LoraParams::lorawan_uplink(9, 125e3);
        let mut last = 1.0;
        for i in 0..80 {
            let snr = -25.0 + 0.25 * f64::from(i);
            let per = packet_error_rate(&p, 30, snr).unwrap();
            assert!(per <= last + 1e-12);
            last = per;
        }
        let strong = LoraParams {
            coding_rate: CodingRate::Cr4_8,
            ..p
        };
        assert!(
            packet_error_rate(&strong, 30, -14.0).unwrap()
                < packet_error_rate(&p, 30, -14.0).unwrap()
        );
        assert!(
            packet_error_rate(&p, 50, -13.5).unwrap() > packet_error_rate(&p, 10, -13.5).unwrap()
        );
    }
}
