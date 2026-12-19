//! R7: raw IQ is research data, not product data.
//!
//! Raw IQ from a real receiver can contain other people's communications even
//! if it is never demodulated. Writing it to disk is therefore restricted to
//! the drone ISM bands and GNSS L1 noise monitoring, and every capture expires
//! after 72 hours.
//!
//! The only way to obtain a [`CapturePermit`] is [`CapturePolicy::check`], and
//! [`crate::sigmf::SigmfWriter::create_capture`] requires one. The allowed band
//! list is fixed in code on purpose: there is no API to widen it.
//!
//! The check is on the whole captured span (`centre ± sample_rate / 2`), not
//! just the centre, because every sample in the span lands on disk.

use std::time::Duration;

/// Retention of raw IQ captures (R5/R7).
pub const CAPTURE_RETENTION: Duration = Duration::from_secs(72 * 3600);

/// GNSS L1 centre frequency, Hz.
pub const GNSS_L1_HZ: u64 = 1_575_420_000;

/// An inclusive frequency range in Hz.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AllowedBand {
    pub name: &'static str,
    pub lo_hz: u64,
    pub hi_hz: u64,
}

/// R7 bands where raw IQ capture to disk is allowed.
pub const R7_BANDS: [AllowedBand; 4] = [
    AllowedBand {
        name: "ISM 902-928 MHz",
        lo_hz: 902_000_000,
        hi_hz: 928_000_000,
    },
    AllowedBand {
        name: "ISM 2400-2483.5 MHz",
        lo_hz: 2_400_000_000,
        hi_hz: 2_483_500_000,
    },
    AllowedBand {
        name: "ISM 5725-5850 MHz",
        lo_hz: 5_725_000_000,
        hi_hz: 5_850_000_000,
    },
    AllowedBand {
        name: "GNSS L1 1575.42 MHz +/-10 MHz",
        lo_hz: GNSS_L1_HZ - 10_000_000,
        hi_hz: GNSS_L1_HZ + 10_000_000,
    },
];

/// Why a capture was refused.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum PolicyError {
    #[error(
        "R7: raw IQ capture of {lo_hz}-{hi_hz} Hz is outside the allowed bands (902-928 MHz, 2400-2483.5 MHz, 5725-5850 MHz, GNSS L1 +/-10 MHz)"
    )]
    OutsideAllowedBands { lo_hz: u64, hi_hz: u64 },
    #[error("R7: invalid sample rate {0} for a capture")]
    BadSampleRate(f64),
}

/// Proof that a capture at a given centre/rate passed the R7 check.
/// Cannot be constructed outside this module.
#[derive(Debug, Clone, PartialEq)]
pub struct CapturePermit {
    center_hz: u64,
    sample_rate: f64,
    band: &'static str,
    expires_ns: u64,
}

impl CapturePermit {
    pub fn center_hz(&self) -> u64 {
        self.center_hz
    }
    pub fn sample_rate(&self) -> f64 {
        self.sample_rate
    }
    /// Name of the allowed band the capture falls in.
    pub fn band(&self) -> &'static str {
        self.band
    }
    /// Expiry, Unix nanoseconds (creation time + 72 h).
    pub fn expires_ns(&self) -> u64 {
        self.expires_ns
    }
}

/// The R7 capture policy. Fixed band list; no way to widen it.
#[derive(Debug, Clone, Copy, Default)]
pub struct CapturePolicy {
    _private: (),
}

impl CapturePolicy {
    /// The R7 policy.
    pub const fn r7() -> Self {
        Self { _private: () }
    }

    /// The bands this policy allows.
    pub fn allowed_bands(&self) -> &'static [AllowedBand] {
        &R7_BANDS
    }

    /// Check a capture of `sample_rate` samples/s centred on `center_hz`,
    /// starting at `now_ns` (Unix nanoseconds). The whole span must fit inside
    /// one allowed band.
    pub fn check(
        &self,
        center_hz: u64,
        sample_rate: f64,
        now_ns: u64,
    ) -> Result<CapturePermit, PolicyError> {
        if !(sample_rate.is_finite() && sample_rate > 0.0) {
            return Err(PolicyError::BadSampleRate(sample_rate));
        }
        let half = (sample_rate / 2.0).ceil() as u64;
        let lo_hz = center_hz.saturating_sub(half);
        let hi_hz = center_hz.saturating_add(half);
        let band = R7_BANDS
            .iter()
            .find(|b| lo_hz >= b.lo_hz && hi_hz <= b.hi_hz)
            .ok_or(PolicyError::OutsideAllowedBands { lo_hz, hi_hz })?;
        Ok(CapturePermit {
            center_hz,
            sample_rate,
            band: band.name,
            expires_ns: now_ns.saturating_add(CAPTURE_RETENTION.as_nanos() as u64),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const NOW: u64 = 1_797_500_000_000_000_000;

    #[test]
    fn refuses_450_mhz_ptt_band() {
        let p = CapturePolicy::r7();
        let err = p.check(450_000_000, 2_400_000.0, NOW).unwrap_err();
        assert!(matches!(err, PolicyError::OutsideAllowedBands { .. }));
        // Even a very narrow capture at 450 MHz is refused.
        assert!(p.check(450_000_000, 1_000.0, NOW).is_err());
    }

    #[test]
    fn allows_drone_bands_and_gnss() {
        let p = CapturePolicy::r7();
        for (f, fs) in [
            (915_000_000u64, 2_400_000.0),
            (2_440_000_000, 20_000_000.0),
            (5_787_500_000, 20_000_000.0),
            (GNSS_L1_HZ, 2_048_000.0),
            (GNSS_L1_HZ, 20_000_000.0),
        ] {
            let permit = p.check(f, fs, NOW).unwrap();
            assert_eq!(permit.center_hz(), f);
            assert_eq!(permit.expires_ns() - NOW, 72 * 3600 * 1_000_000_000);
        }
    }

    #[test]
    fn span_must_fit_inside_band() {
        let p = CapturePolicy::r7();
        // Centre in band, but span spills below 902 MHz.
        assert!(p.check(903_000_000, 2_400_000.0, NOW).is_err());
        // Exactly at the edges is fine.
        assert!(p.check(903_200_000, 2_400_000.0, NOW).is_ok());
        assert!(p.check(2_473_500_000, 20_000_000.0, NOW).is_ok());
        assert!(p.check(2_473_500_001, 20_000_000.0, NOW).is_err());
        // GNSS L1 wider than +/-10 MHz is refused.
        assert!(p.check(GNSS_L1_HZ, 20_000_002.0, NOW).is_err());
        // Between bands.
        assert!(p.check(1_090_000_000, 2_000_000.0, NOW).is_err());
        assert!(p.check(1_227_600_000, 2_000_000.0, NOW).is_err());
    }

    #[test]
    fn bad_rates_refused() {
        let p = CapturePolicy::r7();
        for fs in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(matches!(
                p.check(915_000_000, fs, NOW),
                Err(PolicyError::BadSampleRate(_))
            ));
        }
    }
}
