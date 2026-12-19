//! Wording, escaping and number formatting shared by the HTML and the summary.

use link_health::{band_label, cause_label, subject_label};
use rfn_types::{Band, HealthSubject, LinkCause, LinkState};

/// Escape text for HTML element content and attribute values.
pub fn esc(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&#39;"),
            _ => out.push(c),
        }
    }
    out
}

/// "48 s", "2 min 05 s".
pub fn duration(s: f64) -> String {
    let s = s.max(0.0).round() as u64;
    if s < 60 {
        format!("{s} s")
    } else {
        format!("{} min {:02} s", s / 60, s % 60)
    }
}

/// "2.4 GHz control link", "GNSS reception".
pub fn subject_phrase(subject: HealthSubject, band: Band) -> String {
    match subject {
        HealthSubject::Gnss => subject_label(subject).to_string(),
        HealthSubject::Link(_) => format!("{} {}", band_label(band), subject_label(subject)),
    }
}

/// "likely cause wideband noise, confidence 0.8" (R14 wording).
pub fn cause_phrase(cause: LinkCause, confidence: f64) -> String {
    match cause {
        LinkCause::None => "no cause to attribute".to_string(),
        LinkCause::Unknown => "likely cause not determined".to_string(),
        c => format!(
            "likely cause {}, confidence {confidence:.1}",
            cause_label(c)
        ),
    }
}

pub fn state_label(s: LinkState) -> &'static str {
    match s {
        LinkState::Good => "Good",
        LinkState::Degraded => "Degraded",
        LinkState::Critical => "Critical",
        LinkState::Lost => "Lost",
    }
}

/// Factual, modest "what to change" suggestions per likely cause.
pub fn suggestions(cause: LinkCause) -> &'static [&'static str] {
    match cause {
        LinkCause::None => &[],
        LinkCause::Unknown => &[
            "The evidence did not single out a cause. Repeat the flight with a sensor node \
             near the flight area and a higher telemetry logging rate.",
            "Compare with a flight at the same place at another time of day.",
        ],
        LinkCause::RangeOrAntenna => &[
            "Range limit: plan missions inside the distance at which the score stayed Good \
             in this flight, or add margin before going further.",
            "Antenna placement: check antenna orientation and polarisation on both ends, \
             keep the vehicle antenna clear of carbon fibre, batteries and the airframe, \
             and check cables and connectors.",
            "Keep a clear line of sight to the ground station; raise the ground antenna or \
             use a directional one.",
            "A slower packet rate (more sensitive mode) or a lower band gives more margin. \
             Raise transmit power only within what the radio's certification allows.",
        ],
        LinkCause::CoChannelTraffic => &[
            "Channel plan: keep the link away from the busy Wi-Fi channel named in the \
             evidence, where the radio allows a channel or sub-band choice.",
            "Band choice: move control or video to a band with less local traffic \
             (for example 900 MHz control beside 5.8 GHz video).",
            "Switch off or move your own Wi-Fi equipment at the site (hotspots, cameras, \
             ground-station laptops) and compare.",
        ],
        LinkCause::WidebandNoise => &[
            "Band choice: wideband noise covers the whole band, so changing channel inside \
             the band is unlikely to help. A second link in another band is the usual \
             fallback.",
            "Margin: the link held longer where the signal was stronger. Shorter range or a \
             better ground antenna gives more margin against a raised noise level.",
            "Look for the source near the place shown in the site sketch, including your \
             own equipment (video transmitters, power converters).",
        ],
        LinkCause::NarrowbandInterferer => &[
            "Channel plan: leave the affected frequency out of the hop set or the channel \
             list, if the radio allows it.",
            "A fixed-frequency link (video, telemetry) should move away from the frequency \
             named in the evidence.",
            "Check your own equipment first: a narrow steady signal is often a nearby \
             transmitter or a harmonic of one.",
        ],
        LinkCause::SweptInterferer => &[
            "Channel plan: a swept signal crosses every channel of the band in turn, so \
             leaving out channels will not avoid it.",
            "Band choice: a second link in another band is the usual fallback; more signal \
             margin shortens each hit.",
            "Note the time and place; a swept signal that returns is worth reporting to \
             the site owner or the spectrum regulator.",
        ],
        LinkCause::PulsedInterferer => &[
            "A faster packet rate with shorter packets, or a mode with error correction, \
             can fit between pulses. Test both against this report.",
            "Band choice: check whether the pulses are present in your other band.",
            "Regular pulses often come from equipment with a duty cycle (radar, telemetry \
             beacons, switching loads). The period in the evidence helps to identify it.",
        ],
        LinkCause::GnssDegradation => &[
            "Antenna placement: move the GNSS antenna away from on-board emitters (video \
             transmitter, companion computer, USB 3 cables) and give it a ground plane. \
             Check whether the indicators also rise on the bench with those switched on.",
            "A multi-band, multi-constellation receiver is less exposed to interference in \
             one band.",
            "Plan what the vehicle does without GNSS (failsafe and navigation settings) \
             for the places shown in the site sketch.",
            "Interference to GNSS that returns at the same place can be reported to the \
             spectrum regulator.",
        ],
    }
}

/// Days since 1970-01-01 to (year, month, day). Proleptic Gregorian calendar; the
/// algorithm is Howard Hinnant's `civil_from_days`.
fn civil_from_days(z: i64) -> (i64, u32, u32) {
    let z = z + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    (yoe + era * 400 + i64::from(m <= 2), m, d)
}

/// "2027-01-15 14:02:03 UTC" from Unix nanoseconds.
pub fn utc(unix_ns: u64) -> String {
    let s = unix_ns / 1_000_000_000;
    let (y, m, d) = civil_from_days((s / 86_400) as i64);
    let r = s % 86_400;
    format!(
        "{y:04}-{m:02}-{d:02} {:02}:{:02}:{:02} UTC",
        r / 3600,
        (r / 60) % 60,
        r % 60
    )
}

/// "mm:ss" for a time offset in seconds.
pub fn clock(offset_s: f64) -> String {
    let s = offset_s.max(0.0).round() as u64;
    format!("{}:{:02}", s / 60, s % 60)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn utc_reference_values() {
        assert_eq!(utc(0), "1970-01-01 00:00:00 UTC");
        // 1 800 000 000 s is 2027-01-15 08:00:00 UTC (Unix time, no leap seconds).
        assert_eq!(
            utc(1_800_000_000 * 1_000_000_000),
            "2027-01-15 08:00:00 UTC"
        );
        // Leap day: 951 782 400 s is 2000-02-29 00:00:00 UTC.
        assert_eq!(utc(951_782_400 * 1_000_000_000), "2000-02-29 00:00:00 UTC");
    }

    #[test]
    fn escaping() {
        assert_eq!(
            esc(r#"<a href="x">&'</a>"#),
            "&lt;a href=&quot;x&quot;&gt;&amp;&#39;&lt;/a&gt;"
        );
    }

    #[test]
    fn wording_follows_r9_and_r14() {
        for c in link_health::ALL_CAUSES {
            let all = suggestions(c).join(" ").to_lowercase() + &cause_phrase(c, 0.8);
            for banned in ["guarantee", "certain", "proof", "immune"] {
                assert!(!all.contains(banned), "{c:?}: {banned}");
            }
        }
        assert_eq!(
            cause_phrase(LinkCause::WidebandNoise, 0.83),
            "likely cause wideband noise, confidence 0.8"
        );
        assert_eq!(duration(48.2), "48 s");
        assert_eq!(duration(125.0), "2 min 05 s");
    }
}
