//! Live SoapySDR receive (feature `soapy`). No hardware in CI: only checks
//! that a missing device is reported as an error, not a panic.
#![cfg(feature = "soapy")]

use sdr_source::SourceError;
use sdr_source::soapy::{SoapyRxConfig, SoapyRxSource};

#[test]
fn missing_device_is_an_error() {
    let cfg = SoapyRxConfig::new("driver=rfn_no_such_driver", 915_000_000, 2_400_000.0);
    match SoapyRxSource::open(cfg) {
        Err(SourceError::Device(_)) => {}
        other => panic!("expected device error, got {other:?}"),
    }
}

#[test]
fn bad_rate_rejected_before_touching_hardware() {
    let cfg = SoapyRxConfig::new("driver=rtlsdr", 915_000_000, 0.0);
    assert!(matches!(
        SoapyRxSource::open(cfg),
        Err(SourceError::Config(_))
    ));
}
