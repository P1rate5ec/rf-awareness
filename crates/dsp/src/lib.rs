//! Receive-only SDR spectrum pipeline (plan section 4.2).
//!
//! Input is a stream of [`IqBlock`]s (complex baseband samples with a known centre
//! frequency, sample rate and timestamp). Output is metadata only (R1/R7): power
//! spectra, waterfall rows, spectral peaks, bursts (time, frequency, bandwidth, power,
//! SNR), hop statistics and noise-floor-rise indications. Nothing here demodulates
//! content and nothing here can transmit (R4): the [`synth`] module builds test IQ in
//! memory only.
//!
//! Building blocks (usable on their own):
//! - [`window`]: Hann / Blackman-Harris windows.
//! - [`spectrum`]: windowed FFT ([`SpectrumAnalyzer`]), streaming STFT, Welch PSD in
//!   dBFS, `fftshift`, frequency axis helpers.
//! - [`waterfall`]: decimated waterfall rows for the `psd` stream.
//! - [`floor`]: per-bin noise-floor tracker (robust percentile + slow EMA) and the
//!   per-band [`FloorRiseDetector`].
//! - [`cfar`]: CA-CFAR detector over frequency bins.
//! - [`burst`]: time segmentation of channel energy into bursts (hysteresis, minimum
//!   duration).
//! - [`hop`]: hop-pattern estimator over a window of bursts.
//! - [`spectrogram`]: recent-frame history and per-burst spectrogram patches.
//! - [`pipeline`]: [`SpectrumPipeline`], which wires everything together.
//!
//! dBFS convention: a complex tone of amplitude 1.0 reads 0 dBFS in its peak bin
//! (window coherent gain removed). Integrated in-band powers (burst power) divide by the
//! window's equivalent noise bandwidth so that broadband signals also read their true
//! total power.

pub mod band;
pub mod burst;
pub mod cfar;
pub mod floor;
pub mod hop;
pub mod iq;
pub mod pipeline;
pub mod spectrogram;
pub mod spectrum;
pub mod synth;
pub mod waterfall;
pub mod window;

pub use band::band_of;
pub use burst::{Burst, BurstConfig, BurstSegmenter};
pub use cfar::{CaCfar, CfarConfig, SpectralPeak};
pub use floor::{
    FloorRiseConfig, FloorRiseDetector, FloorRiseEdge, NoiseFloorConfig, NoiseFloorTracker,
};
pub use hop::{BurstSummary, HopConfig, HopEstimator, HopStats};
pub use iq::IqBlock;
pub use num_complex::Complex32;
pub use pipeline::{DetectedBurst, PipelineConfig, PipelineOutput, PsdFrame, SpectrumPipeline};
pub use spectrogram::{Spectrogram, SpectrogramHistory};
pub use spectrum::{FreqAxis, Psd, SpectrumAnalyzer, Stft, Welch};
pub use waterfall::{WaterfallConfig, WaterfallDecimator, WaterfallRow};
pub use window::WindowKind;

/// Converts linear power to dB, clamping at -300 dB so log of zero stays finite.
#[inline]
pub fn lin_to_db(p: f32) -> f32 {
    10.0 * p.max(1e-30).log10()
}

/// Converts dB to linear power.
#[inline]
pub fn db_to_lin(db: f32) -> f32 {
    10f32.powf(db / 10.0)
}

/// dB value (e.g. dBFS) to the wire's tenth-of-dB integer convention, saturating.
#[inline]
pub fn db_to_cdb(db: f32) -> i16 {
    let v = (db * 10.0).round();
    if v.is_nan() {
        0
    } else {
        v.clamp(i16::MIN as f32, i16::MAX as f32) as i16
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn db_roundtrip() {
        for db in [-120.0f32, -30.5, 0.0, 12.25] {
            assert!((lin_to_db(db_to_lin(db)) - db).abs() < 1e-3);
        }
        assert!(lin_to_db(0.0).is_finite());
        assert_eq!(db_to_cdb(-90.04), -900);
        assert_eq!(db_to_cdb(1e9), i16::MAX);
        assert_eq!(db_to_cdb(f32::NAN), 0);
    }
}
