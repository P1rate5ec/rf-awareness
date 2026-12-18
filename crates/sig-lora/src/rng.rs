//! A tiny seeded generator (SplitMix64) so runs are repeatable byte for byte.

use serde::{Deserialize, Serialize};

/// SplitMix64 (Steele, Lea and Flood 2014; public-domain reference by S. Vigna).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SplitMix64 {
    state: u64,
}

impl SplitMix64 {
    /// New generator from a seed.
    #[must_use]
    pub fn new(seed: u64) -> Self {
        Self { state: seed }
    }

    /// Next 64 random bits.
    pub fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform in `[0, 1)` with 53 bits.
    pub fn next_f64(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    /// Exponential variate with the given mean.
    pub fn next_exp(&mut self, mean: f64) -> f64 {
        // 1 - u is in (0, 1], so the logarithm is finite.
        -mean * (1.0 - self.next_f64()).ln()
    }

    /// Uniform integer in `0..n` (`n` of 0 gives 0). The modulo bias is below 2^-32
    /// for the small `n` used here.
    pub fn next_below(&mut self, n: u32) -> u32 {
        if n == 0 {
            0
        } else {
            (self.next_u64() % u64::from(n)) as u32
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reference_sequence() {
        // First outputs for seed 1234567 from Vigna's splitmix64.c reference.
        let mut r = SplitMix64::new(1_234_567);
        assert_eq!(r.next_u64(), 6_457_827_717_110_365_317);
        assert_eq!(r.next_u64(), 3_203_168_211_198_807_973);
    }

    #[test]
    fn uniform_and_exponential_means() {
        let mut r = SplitMix64::new(7);
        let n = 200_000;
        let mut su = 0.0;
        let mut se = 0.0;
        for _ in 0..n {
            su += r.next_f64();
            se += r.next_exp(3.0);
        }
        assert!((su / f64::from(n) - 0.5).abs() < 0.005);
        assert!((se / f64::from(n) - 3.0).abs() < 0.03);
    }
}
