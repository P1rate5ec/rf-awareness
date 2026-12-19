//! Tiny deterministic random numbers (SplitMix64), local to this crate.

pub(crate) struct SplitMix64(pub u64);

impl SplitMix64 {
    pub(crate) fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform in the open interval (0, 1).
    pub(crate) fn uniform(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }

    /// Standard normal (Box-Muller).
    pub(crate) fn normal(&mut self) -> f64 {
        let (u1, u2) = (self.uniform(), self.uniform());
        (-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()
    }
}

/// Generator for one link: the caller's seed mixed with the path's endpoints and
/// frequency, so the same link always draws the same values and different links differ.
pub(crate) fn for_link(seed: u64, input: &crate::PathInput) -> SplitMix64 {
    let mut g = SplitMix64(seed);
    for v in [
        input.tx.lat,
        input.tx.lon,
        input.tx.height_agl_m,
        input.rx.lat,
        input.rx.lon,
        input.rx.height_agl_m,
        input.freq_hz,
    ] {
        g.0 ^= v.to_bits();
        g.next_u64();
    }
    g
}
