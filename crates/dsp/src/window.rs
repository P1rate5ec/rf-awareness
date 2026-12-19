//! FFT window functions.

/// Supported windows.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum WindowKind {
    /// Hann: good general choice, -31 dB first sidelobe, ENBW 1.5 bins.
    #[default]
    Hann,
    /// 4-term Blackman-Harris: -92 dB sidelobes, ENBW ~2.0 bins. Use when strong and
    /// weak signals share a span.
    BlackmanHarris,
    /// Rectangular (no window). Mainly for tests.
    Rect,
}

impl WindowKind {
    /// Periodic (DFT-even) window coefficients of length `n`.
    pub fn coefficients(self, n: usize) -> Vec<f32> {
        let nf = n as f64;
        (0..n)
            .map(|i| {
                let x = 2.0 * core::f64::consts::PI * i as f64 / nf;
                let w = match self {
                    WindowKind::Hann => 0.5 - 0.5 * x.cos(),
                    WindowKind::BlackmanHarris => {
                        0.35875 - 0.48829 * x.cos() + 0.14128 * (2.0 * x).cos()
                            - 0.01168 * (3.0 * x).cos()
                    }
                    WindowKind::Rect => 1.0,
                };
                w as f32
            })
            .collect()
    }
}

/// Coherent gain `sum(w)` and power sum `sum(w^2)` of a window.
pub fn sums(w: &[f32]) -> (f64, f64) {
    w.iter().fold((0.0, 0.0), |(s1, s2), &x| {
        (s1 + x as f64, s2 + (x as f64) * (x as f64))
    })
}

/// Equivalent noise bandwidth in bins: `n * sum(w^2) / sum(w)^2`.
pub fn enbw_bins(w: &[f32]) -> f64 {
    let (s1, s2) = sums(w);
    w.len() as f64 * s2 / (s1 * s1)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn enbw_known_values() {
        assert!((enbw_bins(&WindowKind::Hann.coefficients(1024)) - 1.5).abs() < 1e-3);
        assert!((enbw_bins(&WindowKind::BlackmanHarris.coefficients(1024)) - 2.004).abs() < 1e-2);
        assert!((enbw_bins(&WindowKind::Rect.coefficients(64)) - 1.0).abs() < 1e-9);
    }
}
