//! Windowed FFT, streaming STFT, Welch PSD in dBFS, `fftshift` and frequency axes.
//!
//! All spectra here are fft-shifted: bin 0 is the most negative frequency, bin `n/2`
//! is DC (the centre frequency), bin `n-1` the most positive.

use std::sync::Arc;

use num_complex::Complex32;
use rustfft::{Fft, FftPlanner};

use crate::iq::IqBlock;
use crate::lin_to_db;
use crate::window::{WindowKind, enbw_bins, sums};

/// Rotates a natural-order FFT output so DC is at index `n/2` (numpy `fftshift`).
pub fn fftshift<T>(x: &mut [T]) {
    let n = x.len();
    x.rotate_right(n / 2);
}

/// Inverse of [`fftshift`] (numpy `ifftshift`).
pub fn ifftshift<T>(x: &mut [T]) {
    let n = x.len();
    x.rotate_left(n / 2);
}

/// Frequency axis of an fft-shifted spectrum.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FreqAxis {
    pub center_hz: u64,
    pub sample_rate: f64,
    /// Number of bins.
    pub n: usize,
}

impl FreqAxis {
    pub fn new(center_hz: u64, sample_rate: f64, n: usize) -> Self {
        Self {
            center_hz,
            sample_rate,
            n,
        }
    }
    /// Bin spacing in Hz.
    pub fn bin_hz(&self) -> f64 {
        self.sample_rate / self.n as f64
    }
    /// Baseband offset (Hz) of a (possibly fractional) shifted bin index.
    pub fn offset_hz(&self, bin: f64) -> f64 {
        (bin - (self.n / 2) as f64) * self.bin_hz()
    }
    /// Absolute frequency (Hz) of a (possibly fractional) shifted bin index.
    pub fn freq_hz(&self, bin: f64) -> f64 {
        self.center_hz as f64 + self.offset_hz(bin)
    }
    /// Nearest shifted bin for an absolute frequency, `None` if outside the span.
    pub fn bin_of(&self, hz: f64) -> Option<usize> {
        let b = ((hz - self.center_hz as f64) / self.bin_hz() + (self.n / 2) as f64).round();
        (b >= 0.0 && b < self.n as f64).then_some(b as usize)
    }
    /// Shifted bin range `[lo, hi)` covering absolute `[lo_hz, hi_hz)`, clipped to the
    /// span. Empty range if no overlap.
    pub fn bin_range(&self, lo_hz: f64, hi_hz: f64) -> core::ops::Range<usize> {
        let to_bin = |hz: f64| (hz - self.center_hz as f64) / self.bin_hz() + (self.n / 2) as f64;
        let lo = to_bin(lo_hz).ceil().clamp(0.0, self.n as f64) as usize;
        let hi = to_bin(hi_hz).ceil().clamp(0.0, self.n as f64) as usize;
        lo..hi.max(lo)
    }
    /// All bin frequencies (absolute Hz), length `n`.
    pub fn frequencies(&self) -> Vec<f64> {
        (0..self.n).map(|k| self.freq_hz(k as f64)).collect()
    }
}

/// Windowed FFT producing a normalised, fft-shifted power spectrum.
///
/// Normalisation: `P[k] = |X[k]|^2 / (sum w)^2`, so a complex tone of amplitude `A`
/// centred on a bin reads `A^2` (0 dBFS for `A = 1`), and white noise of total power
/// `s^2` reads `s^2 * enbw / n` per bin.
pub struct SpectrumAnalyzer {
    n: usize,
    window: Vec<f32>,
    fft: Arc<dyn Fft<f32>>,
    buf: Vec<Complex32>,
    scratch: Vec<Complex32>,
    norm: f32,
    enbw: f32,
}

impl SpectrumAnalyzer {
    pub fn new(n: usize, kind: WindowKind) -> Self {
        assert!(n >= 8, "FFT length must be >= 8");
        let window = kind.coefficients(n);
        let (s1, _) = sums(&window);
        let fft = FftPlanner::<f32>::new().plan_fft_forward(n);
        let scratch = vec![Complex32::default(); fft.get_inplace_scratch_len()];
        let enbw = enbw_bins(&window) as f32;
        Self {
            n,
            window,
            fft,
            buf: vec![Complex32::default(); n],
            scratch,
            norm: (1.0 / (s1 * s1)) as f32,
            enbw,
        }
    }

    pub fn len(&self) -> usize {
        self.n
    }
    pub fn is_empty(&self) -> bool {
        self.n == 0
    }
    /// Equivalent noise bandwidth of the window, in bins.
    pub fn enbw_bins(&self) -> f32 {
        self.enbw
    }

    fn transform(&mut self, x: &[Complex32]) {
        assert_eq!(x.len(), self.n, "input length must equal FFT length");
        for ((b, &s), &w) in self.buf.iter_mut().zip(x).zip(&self.window) {
            *b = s * w;
        }
        self.fft
            .process_with_scratch(&mut self.buf, &mut self.scratch);
    }

    /// Writes the shifted, normalised linear power spectrum of `x` into `out`.
    pub fn power_into(&mut self, x: &[Complex32], out: &mut [f32]) {
        self.transform(x);
        let h = self.n / 2;
        let n = self.n;
        for (k, o) in out.iter_mut().enumerate().take(n) {
            *o = self.buf[(k + n - h) % n].norm_sqr() * self.norm;
        }
    }

    /// Adds the shifted, normalised linear power spectrum of `x` into `acc`.
    pub fn accumulate(&mut self, x: &[Complex32], acc: &mut [f32]) {
        self.transform(x);
        let h = self.n / 2;
        let n = self.n;
        // Split into two contiguous runs to avoid a modulo per bin.
        let (lo, hi) = self.buf.split_at(n - h);
        for (a, b) in acc[..h].iter_mut().zip(hi) {
            *a += b.norm_sqr() * self.norm;
        }
        for (a, b) in acc[h..].iter_mut().zip(lo) {
            *a += b.norm_sqr() * self.norm;
        }
    }

    /// One-shot power spectrum in dBFS of exactly `n` samples.
    pub fn spectrum_db(&mut self, x: &[Complex32]) -> Vec<f32> {
        let mut out = vec![0.0; self.n];
        self.power_into(x, &mut out);
        out.iter_mut().for_each(|v| *v = lin_to_db(*v));
        out
    }
}

/// What happened to stream continuity when a block was pushed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Continuity {
    /// First block, or contiguous with the previous one.
    Continuous,
    /// Same tuning, but a timestamp gap (dropped samples): partial frame discarded.
    Gap,
    /// Centre frequency or sample rate changed: all state should be reset.
    Retuned,
}

/// Streaming short-time Fourier transform over a sequence of [`IqBlock`]s with a fixed
/// hop. Carries leftover samples between blocks and timestamps each frame by its first
/// sample.
pub struct Stft {
    analyzer: SpectrumAnalyzer,
    hop: usize,
    pending: Vec<Complex32>,
    pending_t0_ns: f64,
    tuning: Option<(u64, f64)>,
    expected_next_ns: Option<f64>,
    frame: Vec<f32>,
}

impl Stft {
    /// `hop` = samples between frame starts (`n/2` for 50 % overlap).
    pub fn new(n: usize, hop: usize, window: WindowKind) -> Self {
        assert!(hop >= 1 && hop <= n, "hop must be in 1..=n");
        Self {
            analyzer: SpectrumAnalyzer::new(n, window),
            hop,
            pending: Vec::with_capacity(4 * n),
            pending_t0_ns: 0.0,
            tuning: None,
            expected_next_ns: None,
            frame: vec![0.0; n],
        }
    }

    pub fn fft_len(&self) -> usize {
        self.analyzer.len()
    }
    pub fn hop(&self) -> usize {
        self.hop
    }
    pub fn enbw_bins(&self) -> f32 {
        self.analyzer.enbw_bins()
    }

    /// How `block` relates to the stream so far, without consuming it. Callers that keep
    /// their own per-frame state should check this before [`Stft::push`] and reset that
    /// state when the answer is not [`Continuity::Continuous`].
    pub fn continuity(&self, block: &IqBlock) -> Continuity {
        let tuning = (block.center_hz, block.sample_rate);
        if self.tuning.is_some_and(|t| t != tuning) {
            return Continuity::Retuned;
        }
        if let Some(exp) = self.expected_next_ns {
            let tol = (2.0e9 / block.sample_rate).max(1_000.0);
            if (block.t0_ns as f64 - exp).abs() > tol {
                return Continuity::Gap;
            }
        }
        Continuity::Continuous
    }

    /// Pushes a block and calls `f(frame_t0_ns, power)` for every complete frame. The
    /// power slice is linear, normalised and fft-shifted (see [`SpectrumAnalyzer`]).
    pub fn push<F: FnMut(u64, &[f32])>(&mut self, block: &IqBlock, mut f: F) -> Continuity {
        let fs = block.sample_rate;
        let cont = self.continuity(block);
        match cont {
            Continuity::Retuned => {
                self.pending.clear();
                self.expected_next_ns = None;
            }
            Continuity::Gap => self.pending.clear(),
            Continuity::Continuous => {}
        }
        self.tuning = Some((block.center_hz, fs));
        if self.pending.is_empty() {
            self.pending_t0_ns = block.t0_ns as f64;
        }
        self.pending.extend_from_slice(&block.samples);
        self.expected_next_ns = Some(block.t0_ns as f64 + block.samples.len() as f64 * 1e9 / fs);

        let n = self.analyzer.len();
        let ns_per_sample = 1e9 / fs;
        let mut start = 0;
        while start + n <= self.pending.len() {
            let t = self.pending_t0_ns + start as f64 * ns_per_sample;
            self.analyzer
                .power_into(&self.pending[start..start + n], &mut self.frame);
            f(t.round() as u64, &self.frame);
            start += self.hop;
        }
        if start > 0 {
            self.pending.drain(..start.min(self.pending.len()));
            self.pending_t0_ns += start as f64 * ns_per_sample;
        }
        cont
    }

    /// Drops buffered samples (e.g. after a retune).
    pub fn reset(&mut self) {
        self.pending.clear();
        self.tuning = None;
        self.expected_next_ns = None;
    }
}

/// A power spectral density estimate (fft-shifted, dBFS per bin).
#[derive(Clone, Debug, PartialEq)]
pub struct Psd {
    pub center_hz: u64,
    pub sample_rate: f64,
    /// Time of the first sample that contributed.
    pub t0_ns: u64,
    /// Time span covered by the contributing frames.
    pub duration_ns: u64,
    /// Number of FFT frames averaged.
    pub n_avg: u32,
    /// Power per bin in dBFS (see [`SpectrumAnalyzer`] for normalisation).
    pub db: Vec<f32>,
}

impl Psd {
    pub fn axis(&self) -> FreqAxis {
        FreqAxis::new(self.center_hz, self.sample_rate, self.db.len())
    }
    pub fn bin_hz(&self) -> f64 {
        self.sample_rate / self.db.len() as f64
    }
}

/// Streaming Welch PSD: averages `avg` consecutive (overlapping) windowed FFT frames.
pub struct Welch {
    stft: Stft,
    avg: usize,
    acc: Vec<f32>,
    count: usize,
    acc_t0: u64,
}

impl Welch {
    /// `n`-point FFT, `hop` samples between frames, `avg` frames per output PSD.
    pub fn new(n: usize, hop: usize, avg: usize, window: WindowKind) -> Self {
        Self {
            stft: Stft::new(n, hop, window),
            avg: avg.max(1),
            acc: vec![0.0; n],
            count: 0,
            acc_t0: 0,
        }
    }

    /// Pushes a block; returns every PSD completed by it.
    pub fn push(&mut self, block: &IqBlock) -> Vec<Psd> {
        let mut out = Vec::new();
        let n = self.stft.fft_len();
        let span_ns =
            (((self.avg - 1) * self.stft.hop() + n) as f64 * 1e9 / block.sample_rate) as u64;
        if self.stft.continuity(block) != Continuity::Continuous {
            self.acc.iter_mut().for_each(|a| *a = 0.0);
            self.count = 0;
        }
        let (avg, acc, count, acc_t0) =
            (self.avg, &mut self.acc, &mut self.count, &mut self.acc_t0);
        self.stft.push(block, |t, p| {
            if *count == 0 {
                *acc_t0 = t;
            }
            for (a, &v) in acc.iter_mut().zip(p) {
                *a += v;
            }
            *count += 1;
            if *count == avg {
                let inv = 1.0 / avg as f32;
                out.push(Psd {
                    center_hz: block.center_hz,
                    sample_rate: block.sample_rate,
                    t0_ns: *acc_t0,
                    duration_ns: span_ns,
                    n_avg: avg as u32,
                    db: acc.iter().map(|&a| lin_to_db(a * inv)).collect(),
                });
                acc.iter_mut().for_each(|a| *a = 0.0);
                *count = 0;
            }
        });
        out
    }
}

/// One-shot Welch PSD (dBFS, fft-shifted) of a sample slice. Returns `None` if the
/// slice is shorter than `n`.
pub fn welch_psd_db(x: &[Complex32], n: usize, hop: usize, window: WindowKind) -> Option<Vec<f32>> {
    if x.len() < n {
        return None;
    }
    let mut an = SpectrumAnalyzer::new(n, window);
    let mut acc = vec![0.0f32; n];
    let mut count = 0usize;
    let mut s = 0;
    while s + n <= x.len() {
        an.accumulate(&x[s..s + n], &mut acc);
        count += 1;
        s += hop.max(1);
    }
    Some(acc.iter().map(|&a| lin_to_db(a / count as f32)).collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::synth::{Rng, tone};

    #[test]
    fn fftshift_even_odd() {
        let mut a = [0, 1, 2, 3, -4, -3, -2, -1];
        fftshift(&mut a);
        assert_eq!(a, [-4, -3, -2, -1, 0, 1, 2, 3]);
        ifftshift(&mut a);
        assert_eq!(a, [0, 1, 2, 3, -4, -3, -2, -1]);
        let mut b = [0, 1, 2, -2, -1];
        fftshift(&mut b);
        assert_eq!(b, [-2, -1, 0, 1, 2]);
        ifftshift(&mut b);
        assert_eq!(b, [0, 1, 2, -2, -1]);
    }

    #[test]
    fn axis_helpers() {
        let ax = FreqAxis::new(915_000_000, 2.4e6, 1024);
        assert_eq!(ax.freq_hz(512.0), 915e6);
        assert!((ax.freq_hz(0.0) - (915e6 - 1.2e6)).abs() < 1e-3);
        assert_eq!(ax.bin_of(915e6), Some(512));
        assert_eq!(ax.bin_of(915e6 + 2.0e6), None);
        let r = ax.bin_range(914.5e6, 915.5e6);
        assert!(r.start < 512 && r.end > 512);
        assert!(ax.bin_range(920e6, 921e6).is_empty());
        assert_eq!(ax.frequencies().len(), 1024);
    }

    #[test]
    fn tone_reads_zero_dbfs_in_its_bin() {
        let n = 1024;
        let fs = 1.024e6;
        for kind in [
            WindowKind::Hann,
            WindowKind::BlackmanHarris,
            WindowKind::Rect,
        ] {
            let x = tone(n, fs, 100.0 * fs / n as f64, 1.0, 0.3);
            let mut an = SpectrumAnalyzer::new(n, kind);
            let db = an.spectrum_db(&x);
            let peak = db
                .iter()
                .cloned()
                .enumerate()
                .max_by(|a, b| a.1.total_cmp(&b.1))
                .unwrap();
            assert_eq!(peak.0, n / 2 + 100, "{kind:?}");
            assert!(peak.1.abs() < 0.01, "{kind:?} peak {}", peak.1);
        }
    }

    #[test]
    fn noise_level_matches_enbw() {
        let n = 512;
        let mut rng = Rng::new(7);
        let x = rng.noise(n * 200, 1.0);
        let db = welch_psd_db(&x, n, n / 2, WindowKind::Hann).unwrap();
        let mean_lin: f32 = db.iter().map(|d| crate::db_to_lin(*d)).sum::<f32>() / n as f32;
        let expect = 1.5 / n as f32;
        assert!((crate::lin_to_db(mean_lin) - crate::lin_to_db(expect)).abs() < 0.3);
    }

    #[test]
    fn stft_streams_across_blocks_with_timestamps() {
        let mut rng = Rng::new(1);
        let x = rng.noise(10_000, 1.0);
        let blocks = IqBlock::chunked(100_000_000, 1e6, 5_000, &x, 333);
        let mut st = Stft::new(256, 128, WindowKind::Hann);
        let mut ts = Vec::new();
        for b in &blocks {
            assert_eq!(st.push(b, |t, _| ts.push(t)), Continuity::Continuous);
        }
        assert_eq!(ts.len(), (10_000 - 256) / 128 + 1);
        for (i, t) in ts.iter().enumerate() {
            assert_eq!(*t, 5_000 + (i as u64) * 128_000);
        }
        // Retune resets.
        let mut b = blocks[0].clone();
        b.center_hz += 1;
        assert_eq!(st.push(&b, |_, _| {}), Continuity::Retuned);
        let mut b2 = b.clone();
        b2.t0_ns += 10_000_000;
        assert_eq!(st.push(&b2, |_, _| {}), Continuity::Gap);
    }

    #[test]
    fn welch_streaming_emits_expected_count() {
        let mut rng = Rng::new(3);
        let x = rng.noise(64 * 1024, 0.01);
        let mut w = Welch::new(512, 256, 8, WindowKind::Hann);
        let mut psds = Vec::new();
        for b in IqBlock::chunked(0, 1e6, 0, &x, 4096) {
            psds.extend(w.push(&b));
        }
        let frames = (64 * 1024 - 512) / 256 + 1;
        assert_eq!(psds.len(), frames / 8);
        assert_eq!(psds[1].t0_ns, (8 * 256) as u64 * 1000);
        assert_eq!(psds[0].n_avg, 8);
    }
}
