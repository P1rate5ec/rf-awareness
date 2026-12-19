//! R9 (honest claims): the words in `compliance/banned-words.toml` must not appear in
//! docs, web UI copy, crate READMEs, or Rust string literals and doc comments.
//!
//! Matching is case-insensitive and by substring, so inflections are caught too. A `-`
//! inside a configured word also matches a space, an underscore or nothing. The
//! configuration and the xtask test fixtures are excluded (they must name the words).

use std::path::Path;
use std::str::FromStr;

use anyhow::Context;
use proc_macro2::{TokenStream, TokenTree};
use regex::Regex;

use crate::Violation;
use crate::config::BannedWordsConfig;
use crate::walk::{files, line_of};

/// Largest text file scanned; bigger files (data, bundles) are skipped.
const MAX_TEXT_BYTES: u64 = 4 * 1024 * 1024;

/// Compiled matcher for the banned word list.
pub struct Matcher {
    re: Regex,
}

impl Matcher {
    pub fn new(words: &[String]) -> anyhow::Result<Self> {
        let alts: Vec<String> = words
            .iter()
            .map(|w| {
                w.split('-')
                    .map(regex::escape)
                    .collect::<Vec<_>>()
                    .join(r"[-\s_]?")
            })
            .collect();
        let re = Regex::new(&format!("(?i)(?:{})", alts.join("|")))
            .context("building banned-word regex")?;
        Ok(Self { re })
    }

    /// The first banned word in `text`, as written.
    pub fn find<'t>(&self, text: &'t str) -> Option<&'t str> {
        self.re.find(text).map(|m| m.as_str())
    }
}

/// Run the check.
pub fn check(root: &Path, cfg: &BannedWordsConfig) -> anyhow::Result<Vec<Violation>> {
    let m = Matcher::new(&cfg.words)?;
    let mut out = Vec::new();
    for f in files(root, &cfg.text, &cfg.exclude)? {
        if std::fs::metadata(&f.abs)
            .map(|md| md.len() > MAX_TEXT_BYTES)
            .unwrap_or(true)
        {
            continue;
        }
        let Ok(text) = std::fs::read_to_string(&f.abs) else {
            continue; // binary file (image, font)
        };
        out.extend(scan_text(&f.rel, &text, &m));
    }
    for f in files(root, &cfg.rust, &cfg.exclude)? {
        let src = std::fs::read_to_string(&f.abs).with_context(|| format!("reading {}", f.rel))?;
        match scan_rust(&f.rel, &src, &m) {
            Ok(v) => out.extend(v),
            Err(e) => out.push(Violation::new(
                "R9",
                &f.rel,
                None,
                format!("cannot tokenise: {e}"),
            )),
        }
    }
    Ok(out)
}

fn violation(rel: &str, line: Option<usize>, word: &str, what: &str) -> Violation {
    Violation::new(
        "R9",
        rel,
        line,
        format!(
            "banned word `{word}` in {what}; say \"detection\" / \"jam-resilient\" (see docs/design-rules.md)"
        ),
    )
}

/// Scan a text file line by line.
pub fn scan_text(rel: &str, text: &str, m: &Matcher) -> Vec<Violation> {
    text.lines()
        .enumerate()
        .filter_map(|(i, l)| m.find(l).map(|w| violation(rel, Some(i + 1), w, "text")))
        .collect()
}

/// Scan the string literals (including doc comments) of a Rust file.
pub fn scan_rust(
    rel: &str,
    src: &str,
    m: &Matcher,
) -> Result<Vec<Violation>, proc_macro2::LexError> {
    let ts = TokenStream::from_str(src)?;
    let mut out = Vec::new();
    walk(rel, ts, m, &mut out);
    Ok(out)
}

fn walk(rel: &str, ts: TokenStream, m: &Matcher, out: &mut Vec<Violation>) {
    for tt in ts {
        match tt {
            TokenTree::Literal(l) => {
                let s = l.to_string();
                // String-like literals: "..", r".." / r#".."#, b"..", br"..", c"..".
                let is_str = s.starts_with('"')
                    || s.starts_with('r')
                    || s.starts_with('b')
                    || s.starts_with('c');
                if is_str && let Some(w) = m.find(&s) {
                    out.push(violation(
                        rel,
                        line_of(l.span()),
                        w,
                        "a string literal or doc comment",
                    ));
                }
            }
            TokenTree::Group(g) => walk(rel, g.stream(), m, out),
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testutil::{fixture, real_config};

    fn matcher() -> Matcher {
        Matcher::new(&real_config().banned_words.words).unwrap()
    }

    #[test]
    fn honest_wording_passes() {
        let m = matcher();
        for ok in [
            "jam-resilient uplink",
            "drone detection",
            "jamming detection via noise-floor rise",
            "feature",
        ] {
            assert!(m.find(ok).is_none(), "{ok}");
        }
    }

    #[test]
    fn config_lists_the_rule_words() {
        // Checked by count and shape only: this file is scanned by R9 itself.
        let w = real_config().banned_words.words;
        assert!(w.len() >= 5);
        assert!(w.iter().any(|w| w.contains('-')));
    }

    #[test]
    fn rust_code_identifiers_and_plain_comments_are_not_strings() {
        let m = matcher();
        let src = "fn ok() { let x = \"detection only\"; }";
        assert!(scan_rust("a.rs", src, &m).unwrap().is_empty());
    }

    #[test]
    fn clean_fixture_passes() {
        let v = check(&fixture("clean"), &real_config().banned_words).unwrap();
        assert!(v.is_empty(), "{v:#?}");
    }

    #[test]
    fn fail_fixture_reports_each_place() {
        let v = check(&fixture("r9-fail"), &real_config().banned_words).unwrap();
        let at: Vec<String> = v
            .iter()
            .map(|v| format!("{}:{}", v.path, v.line.unwrap()))
            .collect();
        assert_eq!(
            at,
            [
                "README.md:3",
                "crates/demo/README.md:3",
                "docs/pitch.md:5",
                "docs/pitch.md:7",
                "web/src/banner.ts:2",
                "crates/demo/src/lib.rs:1",
                "crates/demo/src/lib.rs:4",
                "crates/demo/src/lib.rs:6",
            ],
            "{v:#?}"
        );
    }
}
