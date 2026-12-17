//! The full spectrum pipeline: IQ blocks in, PSDs / waterfall rows / spectral peaks /
//! bursts with hop statistics / floor-rise edges out.
//!
//! ```text
//! IqBlock -> Stft (window, FFT, |X|^2, fftshift)
//!   +-> short frames (burst_avg FFTs) -> spectrogram history
//!   |                                 -> BurstSegmenter(floor) -> HopEstimator -> DetectedBurst
//!   +-> Welch PSD (psd_avg FFTs) -> CA-CFAR(floor) peaks
//!                                -> FloorRiseDetector per band
//!                                -> WaterfallDecimator
//!   short frames -> low-percentile snapshot every floor_update_ns -> NoiseFloorTracker
//! ```
//!
//! A change of centre frequency or sample rate closes all open bursts and resets all
//! state. A timestamp gap closes open bursts and drops partial frames but keeps the
//! noise floor.

use crate::burst::{Burst, BurstConfig, BurstSegmenter};
use crate::cfar::{CaCfar, CfarConfig, SpectralPeak};
use crate::floor::{
    FloorRiseConfig, FloorRiseDetector, FloorRiseEdge, NoiseFloorConfig, NoiseFloorTracker,
};
use crate::hop::{HopConfig, HopEstimator, HopStats};
use crate::iq::IqBlock;
use crate::lin_to_db;
use crate::spectrogram::{Spectrogram, SpectrogramHistory};
use crate::spectrum::{Continuity, FreqAxis, Psd, Stft};
use crate::waterfall::{WaterfallConfig, WaterfallDecimator, WaterfallRow};
use crate::window::WindowKind;
use rfn_types::Band;

/// Pipeline configuration. Defaults suit an RTL-SDR at 2.4 MS/s (4.7 kHz bins,
/// ~0.43 ms burst time resolution, ~14 ms PSDs, 30 s floor window).
#[derive(Clone, Debug, PartialEq)]
pub struct PipelineConfig {
    pub fft_len: usize,
    /// Samples between FFT frames (`fft_len / 2` = 50 % overlap).
    pub hop: usize,
    pub window: WindowKind,
    /// FFT frames averaged per short frame (burst segmentation time resolution).
    pub burst_avg: usize,
    /// FFT frames averaged per output PSD.
    pub psd_avg: usize,
    /// Per-bin floor history (median over `history` snapshots by default).
    pub floor: NoiseFloorConfig,
    /// Interval between noise-floor snapshots.
    pub floor_update_ns: u64,
    /// Each snapshot is this low percentile (per bin) of the short frames seen in the
    /// interval, bias-corrected to the mean noise level. 0.1 tolerates channel duty
    /// cycles up to roughly 85 %.
    pub floor_snapshot_percentile: f32,
    /// Max short frames kept per snapshot interval (frames are strided to fit).
    pub floor_snapshot_rows: usize,
    /// Keep bins occupied by an open burst out of the floor history.
    pub mask_active_bins: bool,
    /// CA-CFAR on each PSD; `None` disables peak output.
    pub cfar: Option<CfarConfig>,
    pub burst: BurstConfig,
    pub hop_est: HopConfig,
    /// Waterfall rows; `None` disables.
    pub waterfall: Option<WaterfallConfig>,
    /// Floor-rise detectors (bands outside the tuned span are skipped).
    pub floor_rise: Vec<FloorRiseConfig>,
    /// History kept for per-burst spectrogram patches; 0 disables patches.
    pub patch_history_ns: u64,
    /// Emit every PSD in the output (the waterfall is usually enough downstream).
    pub emit_psd: bool,
}

impl Default for PipelineConfig {
    fn default() -> Self {
        Self {
            fft_len: 512,
            hop: 256,
            window: WindowKind::Hann,
            burst_avg: 4,
            psd_avg: 128,
            floor: NoiseFloorConfig::default(),
            floor_update_ns: 250_000_000,
            floor_snapshot_percentile: 0.1,
            floor_snapshot_rows: 256,
            mask_active_bins: true,
            cfar: Some(CfarConfig::default()),
            burst: BurstConfig::default(),
            hop_est: HopConfig::default(),
            waterfall: Some(WaterfallConfig::default()),
            floor_rise: [Band::Ism900, Band::GnssL1, Band::Ism2400, Band::Ism5800]
                .into_iter()
                .filter_map(FloorRiseConfig::for_band)
                .collect(),
            patch_history_ns: 500_000_000,
            emit_psd: true,
        }
    }
}

/// A PSD with the CFAR peaks found in it.
#[derive(Clone, Debug, PartialEq)]
pub struct PsdFrame {
    pub psd: Psd,
    pub peaks: Vec<SpectralPeak>,
}

/// A burst with its hop-family statistics and spectrogram patch.
#[derive(Clone, Debug, PartialEq)]
pub struct DetectedBurst {
    pub burst: Burst,
    pub hop: HopStats,
    pub patch: Spectrogram,
}

/// Everything produced while processing one block.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PipelineOutput {
    pub psd: Vec<PsdFrame>,
    pub waterfall: Vec<WaterfallRow>,
    pub bursts: Vec<DetectedBurst>,
    pub floor_rises: Vec<FloorRiseEdge>,
}

impl PipelineOutput {
    pub fn extend(&mut self, o: PipelineOutput) {
        self.psd.extend(o.psd);
        self.waterfall.extend(o.waterfall);
        self.bursts.extend(o.bursts);
        self.floor_rises.extend(o.floor_rises);
    }
}

/// Short frames used for the very first floor snapshot (~55 ms at 2.4 MS/s with the
/// defaults); fewer makes the initial floor noisy and raises early false alarms.
const FIRST_SNAPSHOT_ROWS: usize = 128;

struct Acc {
    sum: Vec<f32>,
    n: usize,
    t0: u64,
}

impl Acc {
    fn new(n: usize) -> Self {
        Self {
            sum: vec![0.0; n],
            n: 0,
            t0: 0,
        }
    }
    fn add(&mut self, t: u64, p: &[f32]) {
        if self.n == 0 {
            self.t0 = t;
        }
        for (a, &v) in self.sum.iter_mut().zip(p) {
            *a += v;
        }
        self.n += 1;
    }
    /// Converts the sum to a mean in place and returns it; call `clear` after use.
    fn mean(&mut self) -> &[f32] {
        let inv = 1.0 / self.n.max(1) as f32;
        self.sum.iter_mut().for_each(|a| *a *= inv);
        &self.sum
    }
    fn clear(&mut self) {
        self.sum.iter_mut().for_each(|a| *a = 0.0);
        self.n = 0;
    }
}

struct State {
    axis: FreqAxis,
    short: Acc,
    long: Acc,
    snap: Vec<f32>,
    snap_rows: usize,
    snap_t0: Option<u64>,
    snap_stride: usize,
    snap_phase: usize,
    snap_col: Vec<f32>,
    /// Linear factor mapping the snapshot percentile of pure noise to its mean.
    snap_bias: f32,
    short_span_ns: u64,
    psd_span_ns: u64,
    tracker: NoiseFloorTracker,
    segmenter: BurstSegmenter,
    hop: HopEstimator,
    history: Option<SpectrogramHistory>,
    cfar: Option<CaCfar>,
    waterfall: Option<WaterfallDecimator>,
    rises: Vec<FloorRiseDetector>,
}

impl State {
    fn new(cfg: &PipelineConfig, block: &IqBlock, enbw: f32) -> Self {
        let n = cfg.fft_len;
        let axis = FreqAxis::new(block.center_hz, block.sample_rate, n);
        let ns = |samples: usize| (samples as f64 * 1e9 / block.sample_rate).round() as u64;
        let short_step = ns(cfg.burst_avg * cfg.hop).max(1);
        Self {
            axis,
            short: Acc::new(n),
            long: Acc::new(n),
            snap: vec![0.0; cfg.floor_snapshot_rows.max(8) * n],
            snap_rows: 0,
            snap_t0: None,
            snap_stride: {
                let frames = (cfg.floor_update_ns as f64 / short_step as f64).ceil() as usize;
                frames.div_ceil(cfg.floor_snapshot_rows.max(8)).max(1)
            },
            snap_phase: 0,
            snap_col: Vec::with_capacity(cfg.floor_snapshot_rows.max(8)),
            snap_bias: percentile_bias(cfg),
            short_span_ns: ns((cfg.burst_avg - 1) * cfg.hop + n),
            psd_span_ns: ns((cfg.psd_avg - 1) * cfg.hop + n),
            tracker: NoiseFloorTracker::new(n, cfg.floor.clone()),
            segmenter: BurstSegmenter::new(axis, enbw, cfg.burst.clone()),
            hop: HopEstimator::new(cfg.hop_est.clone()),
            history: (cfg.patch_history_ns > 0).then(|| {
                SpectrogramHistory::new(axis, (cfg.patch_history_ns / short_step) as usize + 1)
            }),
            cfar: cfg.cfar.clone().map(CaCfar::new),
            waterfall: cfg.waterfall.clone().map(WaterfallDecimator::new),
            rises: cfg
                .floor_rise
                .iter()
                .cloned()
                .map(FloorRiseDetector::new)
                .collect(),
        }
    }

    fn finish_bursts(&mut self, bursts: Vec<Burst>, out: &mut PipelineOutput) {
        for b in bursts {
            let hop = self.hop.observe(&b);
            let patch = match &self.history {
                Some(h) => h.patch_for(&b, self.short_span_ns, self.tracker.floor_db()),
                None => Spectrogram::default(),
            };
            out.bursts.push(DetectedBurst {
                burst: b,
                hop,
                patch,
            });
        }
    }

    /// Stores the current short frame (strided) for the floor snapshot and takes the
    /// snapshot when the interval is over (or early, to get a first floor quickly).
    fn add_snapshot_row(&mut self, cfg: &PipelineConfig, t0: u64) {
        let n = self.axis.n;
        let cap = self.snap.len() / n;
        self.snap_phase += 1;
        // Until the first floor exists, keep every frame so it arrives quickly.
        let stride = if self.tracker.is_ready() {
            self.snap_stride
        } else {
            1
        };
        if self.snap_phase >= stride && self.snap_rows < cap {
            self.snap_phase = 0;
            let r = self.snap_rows;
            self.snap[r * n..(r + 1) * n].copy_from_slice(&self.short.sum);
            self.snap_rows += 1;
        }
        let start = *self.snap_t0.get_or_insert(t0);
        let due = t0.saturating_sub(start) >= cfg.floor_update_ns
            || (!self.tracker.is_ready() && self.snap_rows >= FIRST_SNAPSHOT_ROWS.min(cap));
        if !due || self.snap_rows < 8 {
            return;
        }
        let rows = self.snap_rows;
        let idx =
            ((rows - 1) as f32 * cfg.floor_snapshot_percentile.clamp(0.0, 1.0)).round() as usize;
        let mut snap_db = vec![0.0f32; n];
        for (k, out) in snap_db.iter_mut().enumerate() {
            self.snap_col.clear();
            self.snap_col
                .extend((0..rows).map(|r| self.snap[r * n + k]));
            let (_, v, _) = self.snap_col.select_nth_unstable_by(idx, f32::total_cmp);
            *out = lin_to_db(*v * self.snap_bias);
        }
        let mask = cfg.mask_active_bins.then(|| self.segmenter.active_mask());
        self.tracker.update_masked(&snap_db, mask);
        self.segmenter.set_floor(self.tracker.floor_db());
        self.snap_rows = 0;
        self.snap_t0 = None;
    }

    fn frame(&mut self, cfg: &PipelineConfig, t: u64, p: &[f32], out: &mut PipelineOutput) {
        self.short.add(t, p);
        if self.short.n >= cfg.burst_avg {
            let t0 = self.short.t0;
            let span = self.short_span_ns;
            let lin = self.short.mean();
            if let Some(h) = &mut self.history {
                h.push_lin(t0, lin);
            }
            let closed = if self.segmenter.has_floor() {
                self.segmenter.push(t0, span, lin)
            } else {
                Vec::new()
            };
            self.add_snapshot_row(cfg, t0);
            self.short.clear();
            self.finish_bursts(closed, out);
        }

        self.long.add(t, p);
        if self.long.n >= cfg.psd_avg {
            let t0 = self.long.t0;
            let lin = self.long.mean();
            let psd = Psd {
                center_hz: self.axis.center_hz,
                sample_rate: self.axis.sample_rate,
                t0_ns: t0,
                duration_ns: self.psd_span_ns,
                n_avg: cfg.psd_avg as u32,
                db: lin.iter().map(|&v| lin_to_db(v)).collect(),
            };
            self.long.clear();

            let peaks = match &mut self.cfar {
                Some(c) => c.detect(&psd, Some(self.tracker.floor_db())),
                None => Vec::new(),
            };
            for r in &mut self.rises {
                out.floor_rises.extend(r.update(&psd));
            }
            if let Some(w) = &mut self.waterfall {
                out.waterfall.extend(w.push(&psd));
            }
            if cfg.emit_psd {
                out.psd.push(PsdFrame { psd, peaks });
            }
        }
    }
}

/// Ratio `mean / percentile` of short-frame noise power for this configuration,
/// measured once on synthetic white noise (accounts for window, overlap and
/// averaging, which make the exact distribution awkward to derive).
pub fn percentile_bias(cfg: &PipelineConfig) -> f32 {
    use crate::synth::Rng;
    let n = cfg.fft_len;
    let frames = (40_000 / n).max(64); // ~40k pooled values
    let samples = (frames * cfg.burst_avg) * cfg.hop + n;
    let x = Rng::new(0x5eed).noise(samples, 1.0);
    let block = IqBlock {
        center_hz: 0,
        sample_rate: 1.0e6,
        t0_ns: 0,
        samples: x,
    };
    let mut stft = Stft::new(n, cfg.hop, cfg.window);
    let mut acc = Acc::new(n);
    let mut vals: Vec<f32> = Vec::with_capacity(frames * n);
    stft.push(&block, |t, p| {
        acc.add(t, p);
        if acc.n >= cfg.burst_avg {
            vals.extend_from_slice(acc.mean());
            acc.clear();
        }
    });
    if vals.is_empty() {
        return 1.0;
    }
    let mean = vals.iter().map(|&v| v as f64).sum::<f64>() / vals.len() as f64;
    let idx =
        ((vals.len() - 1) as f32 * cfg.floor_snapshot_percentile.clamp(0.0, 1.0)).round() as usize;
    let (_, p, _) = vals.select_nth_unstable_by(idx, f32::total_cmp);
    if *p > 0.0 {
        (mean / *p as f64) as f32
    } else {
        1.0
    }
}

/// Streaming spectrum pipeline for one receiver.
pub struct SpectrumPipeline {
    cfg: PipelineConfig,
    stft: Stft,
    state: Option<State>,
}

impl SpectrumPipeline {
    pub fn new(cfg: PipelineConfig) -> Self {
        assert!(
            cfg.burst_avg >= 1 && cfg.psd_avg >= 1,
            "averaging counts must be >= 1"
        );
        let stft = Stft::new(cfg.fft_len, cfg.hop, cfg.window);
        Self {
            cfg,
            stft,
            state: None,
        }
    }

    pub fn config(&self) -> &PipelineConfig {
        &self.cfg
    }

    /// Current per-bin noise floor (dBFS per bin), if any.
    pub fn floor_db(&self) -> Option<&[f32]> {
        self.state
            .as_ref()
            .filter(|s| s.tracker.is_ready())
            .map(|s| s.tracker.floor_db())
    }

    /// Frequency axis of the current tuning.
    pub fn axis(&self) -> Option<FreqAxis> {
        self.state.as_ref().map(|s| s.axis)
    }

    /// Floor-rise detectors (for inspection).
    pub fn floor_rise_detectors(&self) -> &[FloorRiseDetector] {
        self.state.as_ref().map_or(&[], |s| &s.rises)
    }

    /// Processes one block.
    pub fn process(&mut self, block: &IqBlock) -> PipelineOutput {
        let mut out = PipelineOutput::default();
        match self.stft.continuity(block) {
            Continuity::Retuned => {
                out.extend(self.flush());
                self.state = None;
            }
            Continuity::Gap => {
                if let Some(s) = &mut self.state {
                    let closed = s.segmenter.flush();
                    s.finish_bursts(closed, &mut out);
                    s.short.clear();
                    s.long.clear();
                }
            }
            Continuity::Continuous => {}
        }
        let enbw = self.stft.enbw_bins();
        let state = self
            .state
            .get_or_insert_with(|| State::new(&self.cfg, block, enbw));
        let cfg = &self.cfg;
        self.stft
            .push(block, |t, p| state.frame(cfg, t, p, &mut out));
        out
    }

    /// Closes all open bursts (end of stream).
    pub fn flush(&mut self) -> PipelineOutput {
        let mut out = PipelineOutput::default();
        if let Some(s) = &mut self.state {
            let closed = s.segmenter.flush();
            s.finish_bursts(closed, &mut out);
        }
        out
    }
}
