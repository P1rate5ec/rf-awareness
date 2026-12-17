//! Deterministic synthetic IQ for tests, examples and benchmarks.
//!
//! Everything here builds sample vectors in memory. Nothing is ever written to a
//! radio device (R4). Signals are generic shapes (tones, band-limited OFDM-like noise,
//! continuous-phase FSK) with no meaningful content.
//!
//! SNR convention: "in-band SNR" = signal power / noise power inside the signal's
//! occupied bandwidth, where the noise is white with total power `noise_power` over
//! the full sample rate.

use std::f64::consts::PI;

use num_complex::Complex32;
use rustfft::FftPlanner;

/// Small deterministic PRNG (xoshiro256** seeded via splitmix64). Not cryptographic.
#[derive(Clone, Debug)]
pub struct Rng {
    s: [u64; 4],
    spare: Option<f64>,
}

impl Rng {
    pub fn new(seed: u64) -> Self {
        let mut z = seed;
        let mut next = || {
            z = z.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut x = z;
            x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            x ^ (x >> 31)
        };
        Self {
            s: [next(), next(), next(), next()],
            spare: None,
        }
    }

    pub fn next_u64(&mut self) -> u64 {
        let r = self.s[1].wrapping_mul(5).rotate_left(7).wrapping_mul(9);
        let t = self.s[1] << 17;
        self.s[2] ^= self.s[0];
        self.s[3] ^= self.s[1];
        self.s[1] ^= self.s[2];
        self.s[0] ^= self.s[3];
        self.s[2] ^= t;
        self.s[3] = self.s[3].rotate_left(45);
        r
    }

    /// Uniform in `[0, 1)`.
    pub fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    /// Uniform integer in `0..n`.
    pub fn below(&mut self, n: usize) -> usize {
        (self.uniform() * n as f64) as usize % n.max(1)
    }

    /// Standard normal (Box-Muller).
    pub fn gauss(&mut self) -> f64 {
        if let Some(v) = self.spare.take() {
            return v;
        }
        let u1 = self.uniform().max(1e-300);
        let u2 = self.uniform();
        let r = (-2.0 * u1.ln()).sqrt();
        self.spare = Some(r * (2.0 * PI * u2).sin());
        r * (2.0 * PI * u2).cos()
    }

    /// Complex white Gaussian noise with total power `power` (linear, 1.0 = 0 dBFS).
    pub fn noise(&mut self, n: usize, power: f32) -> Vec<Complex32> {
        let s = (power as f64 / 2.0).sqrt();
        (0..n)
            .map(|_| Complex32::new((self.gauss() * s) as f32, (self.gauss() * s) as f32))
            .collect()
    }
}

/// Complex tone `amp * exp(j(2 pi f t + phase))`.
pub fn tone(n: usize, fs: f64, f_hz: f64, amp: f32, phase: f64) -> Vec<Complex32> {
    (0..n)
        .map(|i| {
            let ph = 2.0 * PI * f_hz * i as f64 / fs + phase;
            Complex32::new(
                (ph.cos() * amp as f64) as f32,
                (ph.sin() * amp as f64) as f32,
            )
        })
        .collect()
}

/// Signal power giving `snr_db` in-band SNR over bandwidth `bw_hz`.
pub fn power_for_snr(noise_power: f32, fs: f64, bw_hz: f64, snr_db: f32) -> f32 {
    let in_band_noise = noise_power as f64 * (bw_hz / fs).min(1.0);
    (in_band_noise * 10f64.powf(snr_db as f64 / 10.0)) as f32
}

/// A synthetic capture: white noise plus added signals.
pub struct Scene {
    pub fs: f64,
    pub noise_power: f32,
    samples: Vec<Complex32>,
    rng: Rng,
}

impl Scene {
    /// `n` samples of white noise at `noise_dbfs` total power.
    pub fn new(fs: f64, n: usize, noise_dbfs: f32, seed: u64) -> Self {
        let mut rng = Rng::new(seed);
        let noise_power = crate::db_to_lin(noise_dbfs);
        let samples = rng.noise(n, noise_power);
        Self {
            fs,
            noise_power,
            samples,
            rng,
        }
    }

    pub fn len(&self) -> usize {
        self.samples.len()
    }
    pub fn is_empty(&self) -> bool {
        self.samples.is_empty()
    }
    pub fn samples(&self) -> &[Complex32] {
        &self.samples
    }
    pub fn into_samples(self) -> Vec<Complex32> {
        self.samples
    }
    pub fn rng(&mut self) -> &mut Rng {
        &mut self.rng
    }
    /// Seconds to samples.
    pub fn at(&self, t_s: f64) -> usize {
        (t_s * self.fs).round() as usize
    }

    fn add(&mut self, start: usize, sig: &[Complex32]) {
        for (d, s) in self.samples.iter_mut().skip(start).zip(sig) {
            *d += *s;
        }
    }

    /// Adds a tone at baseband offset `offset_hz` with power `power_dbfs`.
    pub fn add_tone(&mut self, start: usize, len: usize, offset_hz: f64, power_dbfs: f32) {
        let amp = crate::db_to_lin(power_dbfs).sqrt();
        let ph = self.rng.uniform() * 2.0 * PI;
        let sig = tone(len, self.fs, offset_hz, amp, ph);
        self.add(start, &sig);
    }

    /// Adds an OFDM-like burst: flat-spectrum band-limited Gaussian "symbols" of 1024
    /// samples with a 1/8 cyclic prefix, occupying `bw_hz` around `offset_hz`, at
    /// `snr_db` in-band SNR.
    pub fn add_ofdm(&mut self, start: usize, len: usize, offset_hz: f64, bw_hz: f64, snr_db: f32) {
        let power = power_for_snr(self.noise_power, self.fs, bw_hz, snr_db);
        let sig = ofdm_like(&mut self.rng, len, self.fs, offset_hz, bw_hz, power);
        self.add(start, &sig);
    }

    /// Adds a continuous-phase 2-FSK burst (constant envelope) with bit rate
    /// `bit_rate` and deviation `dev_hz` at `snr_db` in-band SNR, where the occupied
    /// bandwidth is taken as Carson's `2 (dev + bit_rate)`.
    pub fn add_fsk(
        &mut self,
        start: usize,
        len: usize,
        offset_hz: f64,
        bit_rate: f64,
        dev_hz: f64,
        snr_db: f32,
    ) {
        let bw = 2.0 * (dev_hz + bit_rate);
        let power = power_for_snr(self.noise_power, self.fs, bw, snr_db);
        let amp = (power as f64).sqrt();
        let spb = (self.fs / bit_rate).max(1.0);
        let mut ph = self.rng.uniform() * 2.0 * PI;
        let mut bit = 1.0;
        let mut next_bit_at = 0.0;
        let mut sig = Vec::with_capacity(len);
        for i in 0..len {
            if i as f64 >= next_bit_at {
                bit = if self.rng.uniform() < 0.5 { -1.0 } else { 1.0 };
                next_bit_at += spb;
            }
            ph += 2.0 * PI * (offset_hz + bit * dev_hz) / self.fs;
            sig.push(Complex32::new(
                (amp * ph.cos()) as f32,
                (amp * ph.sin()) as f32,
            ));
        }
        self.add(start, &sig);
    }

    /// Adds extra white noise of `power_dbfs` total power (wideband noise-floor rise).
    pub fn add_noise(&mut self, start: usize, len: usize, power_dbfs: f32) {
        let sig = self.rng.noise(len, crate::db_to_lin(power_dbfs));
        self.add(start, &sig);
    }

    /// Adds an FHSS-like sequence of FSK bursts: `n_hops` dwells of `dwell_s` seconds
    /// (each followed by `gap_s` of silence) starting at `t0_s`, each on a channel
    /// drawn from `channels_hz` (baseband offsets) in a pseudo-random order that never
    /// repeats the previous channel. Returns `(start_sample, len, offset_hz)` per hop.
    #[allow(clippy::too_many_arguments)]
    pub fn add_fhss(
        &mut self,
        t0_s: f64,
        n_hops: usize,
        dwell_s: f64,
        gap_s: f64,
        channels_hz: &[f64],
        bit_rate: f64,
        dev_hz: f64,
        snr_db: f32,
    ) -> Vec<(usize, usize, f64)> {
        let mut out = Vec::with_capacity(n_hops);
        let mut prev = usize::MAX;
        for h in 0..n_hops {
            let mut c = self.rng.below(channels_hz.len());
            if channels_hz.len() > 1 && c == prev {
                c = (c + 1) % channels_hz.len();
            }
            prev = c;
            let start = self.at(t0_s + h as f64 * (dwell_s + gap_s));
            let len = self.at(dwell_s);
            if start + len > self.len() {
                break;
            }
            self.add_fsk(start, len, channels_hz[c], bit_rate, dev_hz, snr_db);
            out.push((start, len, channels_hz[c]));
        }
        out
    }
}

/// OFDM-like band-limited signal with total power `power`.
pub fn ofdm_like(
    rng: &mut Rng,
    len: usize,
    fs: f64,
    offset_hz: f64,
    bw_hz: f64,
    power: f32,
) -> Vec<Complex32> {
    const N: usize = 1024;
    const CP: usize = N / 8;
    let mut planner = FftPlanner::<f32>::new();
    let ifft = planner.plan_fft_inverse(N);
    let used: Vec<usize> = (0..N)
        .filter(|&k| {
            let f = if k < N / 2 {
                k as f64
            } else {
                k as f64 - N as f64
            } * fs
                / N as f64;
            (f - offset_hz).abs() <= bw_hz / 2.0
        })
        .collect();
    let mut out = Vec::with_capacity(len + N + CP);
    if used.is_empty() {
        return vec![Complex32::default(); len];
    }
    // Unnormalised IFFT: per-sample power = sum of |X[k]|^2 over used carriers, so each
    // carrier gets `power / m`.
    let scale = ((power as f64) / used.len() as f64).sqrt() as f32;
    let mut buf = vec![Complex32::default(); N];
    while out.len() < len {
        buf.iter_mut().for_each(|b| *b = Complex32::default());
        for &k in &used {
            // QPSK symbol, unit power.
            let re = if rng.uniform() < 0.5 { -1.0 } else { 1.0 };
            let im = if rng.uniform() < 0.5 { -1.0 } else { 1.0 };
            buf[k] = Complex32::new(re, im) * (core::f32::consts::FRAC_1_SQRT_2 * scale);
        }
        ifft.process(&mut buf);
        out.extend_from_slice(&buf[N - CP..]);
        out.extend_from_slice(&buf);
    }
    out.truncate(len);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn power(x: &[Complex32]) -> f64 {
        x.iter().map(|c| c.norm_sqr() as f64).sum::<f64>() / x.len() as f64
    }

    #[test]
    fn rng_is_deterministic_and_noise_has_power() {
        let mut a = Rng::new(42);
        let mut b = Rng::new(42);
        assert_eq!(a.next_u64(), b.next_u64());
        let n = a.noise(100_000, 0.5);
        assert!((power(&n) - 0.5).abs() < 0.01);
    }

    #[test]
    fn ofdm_power_and_fsk_power() {
        let mut rng = Rng::new(1);
        let x = ofdm_like(&mut rng, 50_000, 20e6, 1e6, 10e6, 0.25);
        assert!((power(&x) - 0.25).abs() < 0.02, "{}", power(&x));
        let mut s = Scene::new(1e6, 10_000, -100.0, 2);
        s.add_fsk(0, 10_000, 0.0, 50e3, 50e3, 60.0);
        let expect = power_for_snr(s.noise_power, 1e6, 200e3, 60.0) as f64;
        assert!((power(s.samples()) / expect - 1.0).abs() < 0.01);
    }
}
