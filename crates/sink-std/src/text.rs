//! Cleaning of free text before it goes into an output message.
//!
//! The XML writer in `cottak` escapes `& < > "` and line breaks in attributes, but it
//! *refuses* an event that holds a character XML 1.0 cannot carry (NUL, most C0
//! controls, lone surrogates cannot occur in Rust, U+FFFE/U+FFFF). Remote ID UAS IDs,
//! vehicle names and alert text can contain anything, so every free-text value is
//! cleaned here first: characters outside the XML 1.0 `Char` production are dropped,
//! other control characters become spaces, and the length is capped.

/// Most characters kept in a callsign or identifier.
pub const MAX_SHORT: usize = 64;
/// Most characters kept in remarks / descriptions.
pub const MAX_LONG: usize = 1024;

/// `true` for characters allowed by the XML 1.0 `Char` production.
pub fn is_xml_char(c: char) -> bool {
    matches!(c, '\t' | '\n' | '\r' | '\u{20}'..='\u{D7FF}' | '\u{E000}'..='\u{FFFD}' | '\u{10000}'..='\u{10FFFF}')
}

/// Clean free text: drop non-XML characters, turn other controls into spaces, cap at
/// `max` characters.
pub fn clean(s: &str, max: usize) -> String {
    s.chars()
        .filter(|&c| is_xml_char(c))
        .map(|c| if c.is_control() { ' ' } else { c })
        .take(max)
        .collect()
}

/// Clean text for use inside a CoT `uid`: only `[A-Za-z0-9._:-]`, other characters
/// become `_`. Keeps UIDs safe for every TAK client and for file names.
pub fn uid_part(s: &str) -> String {
    let out: String = s
        .chars()
        .take(MAX_SHORT)
        .map(|c| {
            if c.is_ascii_alphanumeric() || matches!(c, '.' | '_' | ':' | '-') {
                c
            } else {
                '_'
            }
        })
        .collect();
    if out.is_empty() { "_".to_owned() } else { out }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clean_drops_non_xml_and_caps() {
        assert_eq!(clean("a\u{0}b\u{1}c\u{FFFE}d", 10), "abcd");
        assert_eq!(clean("x\ty\nz", 10), "x y z");
        assert_eq!(clean("abcdef", 3), "abc");
        assert_eq!(
            clean("<&>\"'", 10),
            "<&>\"'",
            "escaping is the writer's job"
        );
    }

    #[test]
    fn uid_part_is_conservative() {
        assert_eq!(uid_part("SIM RID/0\"<x>"), "SIM_RID_0__x_");
        assert_eq!(uid_part(""), "_");
    }
}
