//! Deterministic synthetic IQ scenarios for Phase 0 (zero hardware).
//!
//! A [`SyntheticSource`] sums a complex AWGN floor and a list of
//! [`Component`]s:
//!
//! * [`Component::Cw`]: a continuous-wave tone.
//! * [`Component::Ofdm`]: OFDM-like wideband bursts (QPSK subcarriers, cyclic
//!   prefix), e.g. 10 or 20 MHz occupied, with configurable period and duty.
//! * [`Component::Fhss`]: FHSS-like narrow bursts (continuous-phase 2-FSK)
//!   hopping over a hop set with a fixed dwell.
//! * [`Component::FloorRise`]: a GNSS-L1-style noise-floor rise (extra
//!   wideband noise for a time window); the kind of anomaly the hub flags as
//!   possible interference. Receive-side test data only.
//!
//! **SNR convention.** Every `snr_db` is *full-band*: signal power (while the
//! signal is on) divided by the AWGN floor power over the whole sample-rate
//! bandwidth. The in-band SNR of a signal occupying `B` Hz is higher by
//! `10*log10(sample_rate / B)`; see [`SyntheticConfig::in_band_snr_db`].
//!
//! **Determinism.** Output depends only on the config (including `seed`), not
//! on block sizes or crate versions: the PRNG (xoshiro256++ fed by SplitMix64)
//! and the Gaussian transform are implemented here. Output is bit-identical on
//! a given platform; across platforms it can differ in the last ulp because
//! `ln`/`cos`/`sin` come from the system libm.
//!
//! **R4.** Synthetic IQ is returned in memory or written to files by
//! [`crate::sigmf::SigmfWriter`]; nothing here can reach a radio.

use std::f64::consts::TAU;
use std::sync::Arc;

use num_complex::{Complex, Complex32};
use rustfft::{Fft, FftPlanner};

use crate::error::{Result, SourceError};
use crate::sigmf::Annotation;
use crate::{IqBlock, IqSource, SourceInfo, SourceKind, sample_offset_ns};

// ------------------------------------------------------------------ PRNG

/// SplitMix64, used to derive seeds.
fn splitmix64(x: &mut u64) -> u64 {
    *x = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    let mut z = *x;
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// xoshiro256++ with a cached Gaussian.
#[derive(Debug, Clone)]
struct Rng {
    s: [u64; 4],
}

impl Rng {
    fn new(seed: u64, stream: u64) -> Self {
        let mut x = seed ^ stream.wrapping_mul(0xD1B5_4A32_D192_ED03);
        Self {
            s: [
                splitmix64(&mut x),
                splitmix64(&mut x),
                splitmix64(&mut x),
                splitmix64(&mut x),
            ],
        }
    }

    fn next_u64(&mut self) -> u64 {
        let s = &mut self.s;
        let result = s[0].wrapping_add(s[3]).rotate_left(23).wrapping_add(s[0]);
        let t = s[1] << 17;
        s[2] ^= s[0];
        s[3] ^= s[1];
        s[1] ^= s[2];
        s[0] ^= s[3];
        s[2] ^= t;
        s[3] = s[3].rotate_left(45);
        result
    }

    /// Uniform in (0, 1].
    fn unit(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64 + 1.0) * (1.0 / (1u64 << 53) as f64)
    }

    fn below(&mut self, n: usize) -> usize {
        (self.next_u64() % n as u64) as usize
    }

    /// Circular complex Gaussian with E|z|^2 = 1 (Box-Muller).
    fn cgauss(&mut self) -> Complex<f64> {
        let r = (-self.unit().ln()).sqrt();
        let th = TAU * self.unit();
        Complex::new(r * th.cos(), r * th.sin())
    }
}

fn db_to_lin(db: f64) -> f64 {
    10f64.powf(db / 10.0)
}

// ---------------------------------------------------------------- config

/// OFDM-like burst parameters.
#[derive(Debug, Clone, PartialEq)]
pub struct Ofdm {
    /// Centre of the occupied band relative to the source centre, Hz.
    pub offset_hz: f64,
    /// Occupied bandwidth, Hz (e.g. 10e6 or 20e6).
    pub occupied_bw_hz: f64,
    /// Full-band SNR while the burst is on, dB.
    pub snr_db: f64,
    /// Burst repetition period, seconds.
    pub period_s: f64,
    /// Fraction of each period the burst is on, (0, 1].
    pub duty: f64,
    /// Time of the first burst, seconds from stream start.
    pub start_s: f64,
}

/// FHSS-like hopping burst parameters.
#[derive(Debug, Clone, PartialEq)]
pub struct Fhss {
    /// Hop centre frequencies relative to the source centre, Hz.
    pub hop_set_hz: Vec<f64>,
    /// Dwell per hop, seconds.
    pub dwell_s: f64,
    /// Fraction of each dwell the burst is on, (0, 1].
    pub duty: f64,
    /// Approximate occupied bandwidth of each burst, Hz.
    pub burst_bw_hz: f64,
    /// Full-band SNR while a burst is on, dB.
    pub snr_db: f64,
}

/// Noise-floor rise (GNSS-L1-style anomaly).
#[derive(Debug, Clone, PartialEq)]
pub struct FloorRise {
    pub start_s: f64,
    pub duration_s: f64,
    /// Rise of the total noise floor during the window, dB (> 0).
    pub rise_db: f64,
}

/// One signal added on top of the AWGN floor.
#[derive(Debug, Clone, PartialEq)]
pub enum Component {
    /// Continuous tone at `offset_hz` from centre, full-band SNR `snr_db`.
    Cw {
        offset_hz: f64,
        snr_db: f64,
    },
    Ofdm(Ofdm),
    Fhss(Fhss),
    FloorRise(FloorRise),
}

impl Component {
    /// OFDM-like bursts with `occupied_bw_hz` (10e6 / 20e6) at `offset_hz`.
    pub fn ofdm(
        offset_hz: f64,
        occupied_bw_hz: f64,
        snr_db: f64,
        period_s: f64,
        duty: f64,
    ) -> Self {
        Component::Ofdm(Ofdm {
            offset_hz,
            occupied_bw_hz,
            snr_db,
            period_s,
            duty,
            start_s: 0.0,
        })
    }

    /// FHSS-like bursts over `n_hops` channels spaced `spacing_hz`, centred on 0.
    pub fn fhss_uniform(
        n_hops: usize,
        spacing_hz: f64,
        dwell_s: f64,
        burst_bw_hz: f64,
        snr_db: f64,
    ) -> Self {
        let mid = (n_hops as f64 - 1.0) / 2.0;
        Component::Fhss(Fhss {
            hop_set_hz: (0..n_hops).map(|i| (i as f64 - mid) * spacing_hz).collect(),
            dwell_s,
            duty: 0.8,
            burst_bw_hz,
            snr_db,
        })
    }

    /// Occupied bandwidth, Hz (CW: one sample-rate bin is not meaningful, returns 0).
    pub fn bandwidth_hz(&self, sample_rate: f64) -> f64 {
        match self {
            Component::Cw { .. } => 0.0,
            Component::Ofdm(o) => o.occupied_bw_hz,
            Component::Fhss(f) => f.burst_bw_hz,
            Component::FloorRise(_) => sample_rate,
        }
    }
}

/// A complete synthetic scenario.
#[derive(Debug, Clone, PartialEq)]
pub struct SyntheticConfig {
    pub seed: u64,
    pub center_hz: u64,
    pub sample_rate: f64,
    /// AWGN floor power, dB relative to full scale (|x| = 1). Default -30.
    pub noise_floor_dbfs: f64,
    /// Time of sample 0, Unix nanoseconds.
    pub t0_ns: u64,
    /// Total length in samples; `None` = endless.
    pub length: Option<u64>,
    pub components: Vec<Component>,
}

impl SyntheticConfig {
    /// AWGN-only scenario.
    pub fn new(seed: u64, center_hz: u64, sample_rate: f64) -> Self {
        Self {
            seed,
            center_hz,
            sample_rate,
            noise_floor_dbfs: -30.0,
            t0_ns: 0,
            length: None,
            components: Vec::new(),
        }
    }

    pub fn with(mut self, c: Component) -> Self {
        self.components.push(c);
        self
    }

    pub fn with_length(mut self, n: u64) -> Self {
        self.length = Some(n);
        self
    }

    /// Linear noise power.
    pub fn noise_power(&self) -> f64 {
        db_to_lin(self.noise_floor_dbfs)
    }

    /// In-band SNR of component `i` (full-band SNR + 10 log10(fs / B)).
    /// `None` for CW and floor-rise components.
    pub fn in_band_snr_db(&self, i: usize) -> Option<f64> {
        match self.components.get(i)? {
            Component::Ofdm(o) => {
                Some(o.snr_db + 10.0 * (self.sample_rate / o.occupied_bw_hz).log10())
            }
            Component::Fhss(f) => {
                Some(f.snr_db + 10.0 * (self.sample_rate / f.burst_bw_hz).log10())
            }
            _ => None,
        }
    }

    fn validate(&self) -> Result<()> {
        let fs = self.sample_rate;
        let bad = |m: String| Err(SourceError::Config(m));
        if !(fs.is_finite() && fs > 0.0) {
            return bad(format!("invalid sample rate {fs}"));
        }
        if !self.noise_floor_dbfs.is_finite() {
            return bad("noise_floor_dbfs must be finite".into());
        }
        let nyq = fs / 2.0;
        let pos = |x: f64| x.is_finite() && x > 0.0;
        let duty_ok = |d: f64| d.is_finite() && d > 0.0 && d <= 1.0;
        for (i, c) in self.components.iter().enumerate() {
            match c {
                Component::Cw { offset_hz, snr_db } => {
                    if !(offset_hz.abs() < nyq && snr_db.is_finite()) {
                        return bad(format!("component {i}: CW offset must be within +/-fs/2"));
                    }
                }
                Component::Ofdm(o) => {
                    if !(pos(o.occupied_bw_hz)
                        && pos(o.period_s)
                        && duty_ok(o.duty)
                        && o.start_s >= 0.0
                        && o.snr_db.is_finite())
                    {
                        return bad(format!("component {i}: invalid OFDM parameters"));
                    }
                    if o.offset_hz.abs() + o.occupied_bw_hz / 2.0 > nyq {
                        // TODO(phase1): allow partial visibility of wide signals in narrow captures.
                        return bad(format!(
                            "component {i}: OFDM band exceeds the sampled bandwidth"
                        ));
                    }
                }
                Component::Fhss(f) => {
                    if f.hop_set_hz.is_empty()
                        || !(pos(f.dwell_s)
                            && pos(f.burst_bw_hz)
                            && duty_ok(f.duty)
                            && f.snr_db.is_finite())
                    {
                        return bad(format!("component {i}: invalid FHSS parameters"));
                    }
                    if f.hop_set_hz
                        .iter()
                        .any(|h| h.abs() + f.burst_bw_hz / 2.0 > nyq)
                    {
                        return bad(format!(
                            "component {i}: FHSS hop outside the sampled bandwidth"
                        ));
                    }
                    if (f.dwell_s * fs).round() < 1.0 {
                        return bad(format!("component {i}: FHSS dwell shorter than a sample"));
                    }
                }
                Component::FloorRise(r) => {
                    if !(r.start_s >= 0.0 && pos(r.duration_s) && pos(r.rise_db)) {
                        return bad(format!("component {i}: invalid floor-rise parameters"));
                    }
                }
            }
        }
        Ok(())
    }
}

/// Ground-truth interval of one emission.
#[derive(Debug, Clone, PartialEq)]
pub struct TruthEvent {
    /// Index into `SyntheticConfig::components`.
    pub component: usize,
    pub kind: &'static str,
    pub sample_start: u64,
    pub sample_count: u64,
    /// Absolute RF edges, Hz.
    pub f_lo_hz: f64,
    pub f_hi_hz: f64,
}

impl TruthEvent {
    /// As a SigMF annotation (for labelled synthetic recordings).
    pub fn to_annotation(&self) -> Annotation {
        Annotation {
            sample_start: self.sample_start,
            sample_count: Some(self.sample_count),
            freq_lower_edge: Some(self.f_lo_hz),
            freq_upper_edge: Some(self.f_hi_hz),
            label: Some(self.kind.into()),
            generator: Some("sdr-source synthetic".into()),
            ..Annotation::default()
        }
    }
}

// ----------------------------------------------------------------- state

const OFDM_N: usize = 1024;
const OFDM_CP: usize = OFDM_N / 8;

fn secs_to_samples(s: f64, fs: f64) -> u64 {
    (s * fs).round().max(0.0) as u64
}

struct BurstClock {
    start: u64,
    period: u64,
    on: u64,
}

impl BurstClock {
    /// Position inside the current on-period, if on.
    fn on_pos(&self, idx: u64) -> Option<u64> {
        if idx < self.start {
            return None;
        }
        let p = (idx - self.start) % self.period;
        (p < self.on).then_some(p)
    }
}

enum State {
    Cw {
        amp: f64,
        cycles_per_sample: f64,
    },
    Ofdm {
        amp: f64,
        clock: BurstClock,
        first_bin: i64,
        n_bins: usize,
        fft: Arc<dyn Fft<f64>>,
        rng: Rng,
        symbol: Vec<Complex<f64>>,
    },
    Fhss {
        amp: f64,
        dwell: u64,
        on: u64,
        hops: Vec<f64>,
        hop_rng: Rng,
        bit_rng: Rng,
        cur_dwell: Option<u64>,
        cur_hop: f64,
        samples_per_symbol: f64,
        dev_hz: f64,
        bit: f64,
        phase: f64,
    },
    FloorRise {
        start: u64,
        end: u64,
        extra_std: f64,
        rng: Rng,
    },
}

/// Deterministic synthetic IQ source.
pub struct SyntheticSource {
    cfg: SyntheticConfig,
    noise_rng: Rng,
    noise_std: f64,
    states: Vec<State>,
    pos: u64,
}

impl std::fmt::Debug for SyntheticSource {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SyntheticSource")
            .field("cfg", &self.cfg)
            .field("pos", &self.pos)
            .finish_non_exhaustive()
    }
}

impl SyntheticSource {
    pub fn new(cfg: SyntheticConfig) -> Result<Self> {
        cfg.validate()?;
        let fs = cfg.sample_rate;
        let pn = cfg.noise_power();
        let mut planner = FftPlanner::<f64>::new();
        let states = cfg
            .components
            .iter()
            .enumerate()
            .map(|(i, c)| {
                let stream = 1 + 2 * i as u64;
                match c {
                    Component::Cw { offset_hz, snr_db } => State::Cw {
                        amp: (pn * db_to_lin(*snr_db)).sqrt(),
                        cycles_per_sample: offset_hz / fs,
                    },
                    Component::Ofdm(o) => {
                        let df = fs / OFDM_N as f64;
                        let n_bins = ((o.occupied_bw_hz / df).round() as usize).clamp(1, OFDM_N);
                        let centre_bin = (o.offset_hz / df).round() as i64;
                        let period = secs_to_samples(o.period_s, fs).max(1);
                        State::Ofdm {
                            // IFFT of n_bins unit-magnitude bins has mean power n_bins.
                            amp: (pn * db_to_lin(o.snr_db) / n_bins as f64).sqrt(),
                            clock: BurstClock {
                                start: secs_to_samples(o.start_s, fs),
                                period,
                                on: ((o.duty * period as f64).round() as u64).clamp(1, period),
                            },
                            first_bin: centre_bin - (n_bins as i64) / 2,
                            n_bins,
                            fft: planner.plan_fft_inverse(OFDM_N),
                            rng: Rng::new(cfg.seed, stream),
                            symbol: vec![Complex::new(0.0, 0.0); OFDM_N + OFDM_CP],
                        }
                    }
                    Component::Fhss(f) => {
                        let dwell = secs_to_samples(f.dwell_s, fs).max(1);
                        let symbol_rate = f.burst_bw_hz / 2.0;
                        State::Fhss {
                            amp: (pn * db_to_lin(f.snr_db)).sqrt(),
                            dwell,
                            on: ((f.duty * dwell as f64).round() as u64).clamp(1, dwell),
                            hops: f.hop_set_hz.clone(),
                            hop_rng: Rng::new(cfg.seed, stream),
                            bit_rng: Rng::new(cfg.seed, stream + 1),
                            cur_dwell: None,
                            cur_hop: 0.0,
                            samples_per_symbol: fs / symbol_rate,
                            dev_hz: symbol_rate / 2.0,
                            bit: 1.0,
                            phase: 0.0,
                        }
                    }
                    Component::FloorRise(r) => {
                        let start = secs_to_samples(r.start_s, fs);
                        State::FloorRise {
                            start,
                            end: start + secs_to_samples(r.duration_s, fs),
                            extra_std: (pn * (db_to_lin(r.rise_db) - 1.0)).sqrt(),
                            rng: Rng::new(cfg.seed, stream),
                        }
                    }
                }
            })
            .collect();
        Ok(Self {
            noise_rng: Rng::new(cfg.seed, 0),
            noise_std: pn.sqrt(),
            states,
            pos: 0,
            cfg,
        })
    }

    pub fn config(&self) -> &SyntheticConfig {
        &self.cfg
    }

    /// Ground-truth emissions in samples `[0, n_samples)`. CW components
    /// produce one event spanning the whole range.
    pub fn ground_truth(&self, n_samples: u64) -> Vec<TruthEvent> {
        let cfg = &self.cfg;
        let fs = cfg.sample_rate;
        let fc = cfg.center_hz as f64;
        let mut out = Vec::new();
        for (i, (c, st)) in cfg.components.iter().zip(&self.states).enumerate() {
            match (c, st) {
                (Component::Cw { offset_hz, .. }, _) => out.push(TruthEvent {
                    component: i,
                    kind: "cw",
                    sample_start: 0,
                    sample_count: n_samples,
                    f_lo_hz: fc + offset_hz,
                    f_hi_hz: fc + offset_hz,
                }),
                (Component::Ofdm(o), State::Ofdm { clock, .. }) => {
                    let mut s = clock.start;
                    while s < n_samples {
                        out.push(TruthEvent {
                            component: i,
                            kind: "ofdm",
                            sample_start: s,
                            sample_count: clock.on.min(n_samples - s),
                            f_lo_hz: fc + o.offset_hz - o.occupied_bw_hz / 2.0,
                            f_hi_hz: fc + o.offset_hz + o.occupied_bw_hz / 2.0,
                        });
                        s += clock.period;
                    }
                }
                (Component::Fhss(f), State::Fhss { dwell, on, .. }) => {
                    // Replay the hop sequence with a fresh RNG.
                    let mut rng = Rng::new(cfg.seed, 1 + 2 * i as u64);
                    let mut s = 0;
                    while s < n_samples {
                        let h = f.hop_set_hz[rng.below(f.hop_set_hz.len())];
                        out.push(TruthEvent {
                            component: i,
                            kind: "fhss",
                            sample_start: s,
                            sample_count: (*on).min(n_samples - s),
                            f_lo_hz: fc + h - f.burst_bw_hz / 2.0,
                            f_hi_hz: fc + h + f.burst_bw_hz / 2.0,
                        });
                        s += dwell;
                    }
                }
                (Component::FloorRise(_), State::FloorRise { start, end, .. }) => {
                    if *start < n_samples {
                        out.push(TruthEvent {
                            component: i,
                            kind: "floor_rise",
                            sample_start: *start,
                            sample_count: (*end).min(n_samples) - start,
                            f_lo_hz: fc - fs / 2.0,
                            f_hi_hz: fc + fs / 2.0,
                        });
                    }
                }
                _ => unreachable!("state built from the same component"),
            }
        }
        out.sort_by_key(|e| (e.sample_start, e.component));
        out
    }

    /// Generate samples `[pos, pos + n)` into `out` (f64 accumulator).
    fn generate(&mut self, n: usize) -> Vec<Complex<f64>> {
        let mut acc: Vec<Complex<f64>> = (0..n)
            .map(|_| self.noise_rng.cgauss() * self.noise_std)
            .collect();
        let pos0 = self.pos;
        for st in &mut self.states {
            match st {
                State::Cw {
                    amp,
                    cycles_per_sample,
                } => {
                    for (k, a) in acc.iter_mut().enumerate() {
                        let idx = pos0 + k as u64;
                        // frac() keeps the phase argument small and exact over long runs.
                        let ph = TAU * (*cycles_per_sample * idx as f64).fract();
                        *a += Complex::from_polar(*amp, ph);
                    }
                }
                State::Ofdm {
                    amp,
                    clock,
                    first_bin,
                    n_bins,
                    fft,
                    rng,
                    symbol,
                } => {
                    let sym_len = (OFDM_N + OFDM_CP) as u64;
                    for (k, a) in acc.iter_mut().enumerate() {
                        let Some(p) = clock.on_pos(pos0 + k as u64) else {
                            continue;
                        };
                        let sp = (p % sym_len) as usize;
                        if sp == 0 {
                            new_ofdm_symbol(symbol, fft.as_ref(), *first_bin, *n_bins, rng);
                        }
                        *a += symbol[sp] * *amp;
                    }
                }
                State::Fhss {
                    amp,
                    dwell,
                    on,
                    hops,
                    hop_rng,
                    bit_rng,
                    cur_dwell,
                    cur_hop,
                    samples_per_symbol,
                    dev_hz,
                    bit,
                    phase,
                } => {
                    let fs = self.cfg.sample_rate;
                    for (k, a) in acc.iter_mut().enumerate() {
                        let idx = pos0 + k as u64;
                        let d = idx / *dwell;
                        if *cur_dwell != Some(d) {
                            *cur_dwell = Some(d);
                            *cur_hop = hops[hop_rng.below(hops.len())];
                            *phase = 0.0;
                        }
                        let p = idx % *dwell;
                        if p >= *on {
                            continue;
                        }
                        // New symbol whenever p crosses a symbol boundary.
                        let sym = (p as f64 / *samples_per_symbol).floor();
                        let prev = if p == 0 {
                            -1.0
                        } else {
                            ((p - 1) as f64 / *samples_per_symbol).floor()
                        };
                        if sym != prev {
                            *bit = if bit_rng.next_u64() & 1 == 0 {
                                -1.0
                            } else {
                                1.0
                            };
                        }
                        *a += Complex::from_polar(*amp, *phase);
                        let f_inst = *cur_hop + *bit * *dev_hz;
                        *phase = (*phase + TAU * f_inst / fs).rem_euclid(TAU);
                    }
                }
                State::FloorRise {
                    start,
                    end,
                    extra_std,
                    rng,
                } => {
                    for (k, a) in acc.iter_mut().enumerate() {
                        let idx = pos0 + k as u64;
                        if idx >= *start && idx < *end {
                            *a += rng.cgauss() * *extra_std;
                        }
                    }
                }
            }
        }
        acc
    }
}

fn new_ofdm_symbol(
    symbol: &mut [Complex<f64>],
    fft: &dyn Fft<f64>,
    first_bin: i64,
    n_bins: usize,
    rng: &mut Rng,
) {
    let (cp, body) = symbol.split_at_mut(OFDM_CP);
    body.iter_mut().for_each(|x| *x = Complex::new(0.0, 0.0));
    let s = std::f64::consts::FRAC_1_SQRT_2;
    for j in 0..n_bins {
        let bin = (first_bin + j as i64).rem_euclid(OFDM_N as i64) as usize;
        let r = rng.next_u64();
        let re = if r & 1 == 0 { s } else { -s };
        let im = if r & 2 == 0 { s } else { -s };
        body[bin] = Complex::new(re, im);
    }
    fft.process(body);
    cp.copy_from_slice(&body[OFDM_N - OFDM_CP..]);
}

impl IqSource for SyntheticSource {
    fn info(&self) -> SourceInfo {
        SourceInfo {
            kind: SourceKind::Synthetic,
            center_hz: self.cfg.center_hz,
            sample_rate: self.cfg.sample_rate,
            datatype: None,
            total_samples: self.cfg.length,
            description: format!(
                "synthetic seed={} components={}",
                self.cfg.seed,
                self.cfg.components.len()
            ),
        }
    }

    fn next_block(&mut self, n: usize) -> Result<Option<IqBlock>> {
        let n = match self.cfg.length {
            Some(len) => (n as u64).min(len.saturating_sub(self.pos)) as usize,
            None => n,
        };
        if n == 0 {
            return Ok(None);
        }
        let t0_ns = self.cfg.t0_ns + sample_offset_ns(self.pos, self.cfg.sample_rate);
        let samples = self
            .generate(n)
            .into_iter()
            .map(|c| Complex32::new(c.re as f32, c.im as f32))
            .collect();
        self.pos += n as u64;
        Ok(Some(IqBlock {
            center_hz: self.cfg.center_hz,
            sample_rate: self.cfg.sample_rate,
            t0_ns,
            samples,
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const GOLDEN_U64: [u64; 3] = [
        15_021_278_609_987_233_951,
        5_881_210_131_331_364_753,
        18_149_643_915_985_481_100,
    ];

    #[test]
    fn rng_is_stable() {
        // Golden values: the integer stream must never change between versions.
        let mut r = Rng::new(42, 0);
        let v: Vec<u64> = (0..3).map(|_| r.next_u64()).collect();
        assert_eq!(v, GOLDEN_U64);
        let mut r2 = Rng::new(42, 0);
        assert_eq!(v, (0..3).map(|_| r2.next_u64()).collect::<Vec<_>>());
        assert_ne!(Rng::new(42, 1).next_u64(), v[0]);
        let mut r = Rng::new(7, 0);
        let n = 200_000;
        let p: f64 = (0..n).map(|_| r.cgauss().norm_sqr()).sum::<f64>() / n as f64;
        assert!((p - 1.0).abs() < 0.01, "gaussian power {p}");
    }

    #[test]
    fn invalid_configs_rejected() {
        let base = SyntheticConfig::new(1, 915_000_000, 2.4e6);
        assert!(
            SyntheticSource::new(
                base.clone()
                    .with(Component::ofdm(0.0, 20e6, 10.0, 1e-3, 0.5))
            )
            .is_err()
        );
        assert!(
            SyntheticSource::new(base.clone().with(Component::Cw {
                offset_hz: 2e6,
                snr_db: 0.0
            }))
            .is_err()
        );
        assert!(
            SyntheticSource::new(
                base.clone()
                    .with(Component::ofdm(0.0, 1e6, 10.0, 1e-3, 0.0))
            )
            .is_err()
        );
        assert!(SyntheticSource::new(SyntheticConfig::new(1, 1, 0.0)).is_err());
    }

    #[test]
    fn length_and_timestamps() {
        let mut cfg = SyntheticConfig::new(1, 915_000_000, 1e6).with_length(2500);
        cfg.t0_ns = 5;
        let mut s = SyntheticSource::new(cfg).unwrap();
        let a = s.next_block(1000).unwrap().unwrap();
        let b = s.next_block(1000).unwrap().unwrap();
        let c = s.next_block(1000).unwrap().unwrap();
        assert_eq!((a.t0_ns, b.t0_ns, c.t0_ns), (5, 1_000_005, 2_000_005));
        assert_eq!(c.samples.len(), 500);
        assert!(s.next_block(1000).unwrap().is_none());
    }
}
