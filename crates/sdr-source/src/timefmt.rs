//! ISO-8601 / RFC 3339 helpers for SigMF `core:datetime` and `rfn:expires`.

use time::OffsetDateTime;
use time::format_description::well_known::Rfc3339;

use crate::error::{Result, SourceError};

/// Format Unix nanoseconds as RFC 3339 UTC (`2026-12-17T10:00:00.5Z`).
pub(crate) fn format_ns(ns: u64) -> String {
    let dt = OffsetDateTime::from_unix_timestamp_nanos(i128::from(ns))
        .expect("u64 nanoseconds always within OffsetDateTime range");
    dt.format(&Rfc3339)
        .expect("RFC 3339 formatting of a UTC time cannot fail")
}

/// Parse an RFC 3339 timestamp into Unix nanoseconds (pre-1970 is an error).
pub(crate) fn parse_ns(s: &str) -> Result<u64> {
    let dt = OffsetDateTime::parse(s, &Rfc3339)
        .map_err(|e| SourceError::Format(format!("bad datetime {s:?}: {e}")))?;
    u64::try_from(dt.unix_timestamp_nanos())
        .map_err(|_| SourceError::Format(format!("datetime {s:?} before 1970")))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip() {
        for ns in [0u64, 1_797_500_000_123_456_789, 1_797_500_000_000_000_000] {
            assert_eq!(parse_ns(&format_ns(ns)).unwrap(), ns);
        }
        assert_eq!(format_ns(0), "1970-01-01T00:00:00Z");
        assert_eq!(
            parse_ns("2026-12-17T00:00:00+01:00").unwrap(),
            parse_ns("2026-12-16T23:00:00Z").unwrap()
        );
        assert!(parse_ns("yesterday").is_err());
    }
}
