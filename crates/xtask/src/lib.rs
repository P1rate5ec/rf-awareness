//! `cargo xtask compliance`: the design rules of docs/design-rules.md as CI checks.
//!
//! Each check takes a repository root and its configuration (from `compliance/`) and
//! returns a list of [`Violation`]s. An empty list means the rule holds.
//!
//! | Check | Rule | Module |
//! |---|---|---|
//! | Byte-buffer fields in wire types | R1 | [`r1_fields`] |
//! | Banned crates in lockfiles and manifests | R1, R4, R8 | [`banned_crates`] |
//! | `proprietary-droneid` not on by default | R3 | [`r3_features`] |
//! | SDR transmit APIs in source and binaries | R4 | [`r4_tx`] |
//! | Banned words in docs, UI and strings | R9 | [`r9_words`] |

pub mod banned_crates;
pub mod config;
pub mod r1_fields;
pub mod r3_features;
pub mod r4_tx;
pub mod r9_words;
pub mod walk;

use std::fmt;
use std::path::{Path, PathBuf};

pub use config::Config;

/// One broken rule, with where it was found.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Violation {
    /// Rule id, e.g. `R1`.
    pub rule: String,
    /// Path relative to the repository root (or as given, for binaries).
    pub path: String,
    /// 1-based line, when known.
    pub line: Option<usize>,
    pub message: String,
}

impl Violation {
    pub fn new(
        rule: &str,
        path: impl Into<String>,
        line: Option<usize>,
        message: impl Into<String>,
    ) -> Self {
        Self {
            rule: rule.to_string(),
            path: path.into(),
            line,
            message: message.into(),
        }
    }
}

impl fmt::Display for Violation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.line {
            Some(l) => write!(f, "[{}] {}:{}: {}", self.rule, self.path, l, self.message),
            None => write!(f, "[{}] {}: {}", self.rule, self.path, self.message),
        }
    }
}

/// Which checks to run.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Check {
    /// R1: byte-buffer fields in wire types.
    R1Fields,
    /// R1/R4/R8: banned crates.
    BannedCrates,
    /// R3: proprietary DroneID feature not default.
    R3Features,
    /// R4: transmit APIs in source.
    R4Source,
    /// R9: banned words.
    R9Words,
}

impl Check {
    pub const ALL: [Check; 5] = [
        Check::R1Fields,
        Check::BannedCrates,
        Check::R3Features,
        Check::R4Source,
        Check::R9Words,
    ];

    /// Parse a `--only` token (`r1`, `r3`, `r4`, `r8`/`crates`, `r9`).
    pub fn parse(s: &str) -> Option<Check> {
        match s.to_ascii_lowercase().as_str() {
            "r1" | "fields" => Some(Check::R1Fields),
            "r8" | "crates" | "banned-crates" => Some(Check::BannedCrates),
            "r3" | "features" => Some(Check::R3Features),
            "r4" | "tx" => Some(Check::R4Source),
            "r9" | "words" => Some(Check::R9Words),
            _ => None,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Check::R1Fields => "R1 byte-buffer fields in rfn-types",
            Check::BannedCrates => "R1/R4/R8 banned crates",
            Check::R3Features => "R3 proprietary-droneid off by default",
            Check::R4Source => "R4 no SDR transmit APIs in source",
            Check::R9Words => "R9 banned words",
        }
    }
}

/// Run one check on a repository root.
pub fn run_check(check: Check, root: &Path, cfg: &Config) -> anyhow::Result<Vec<Violation>> {
    match check {
        Check::R1Fields => r1_fields::check(root, &cfg.allowlist),
        Check::BannedCrates => banned_crates::check(root, &cfg.banned_crates),
        Check::R3Features => r3_features::check(root, &cfg.features),
        Check::R4Source => r4_tx::check_source(root, &cfg.tx_apis),
        Check::R9Words => r9_words::check(root, &cfg.banned_words),
    }
}

/// Run the given checks plus the binary symbol check on each binary.
pub fn run_all(
    root: &Path,
    cfg: &Config,
    checks: &[Check],
    binaries: &[PathBuf],
) -> anyhow::Result<Vec<(String, Vec<Violation>)>> {
    let mut out = Vec::new();
    for &c in checks {
        out.push((c.name().to_string(), run_check(c, root, cfg)?));
    }
    for b in binaries {
        out.push((
            format!("R4 transmit symbols in {}", b.display()),
            r4_tx::check_binary(b, &cfg.tx_apis)?,
        ));
    }
    Ok(out)
}

/// Repository root for the real tree: two levels above this crate.
pub fn default_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()
        .unwrap_or_else(|_| PathBuf::from("."))
}

#[cfg(test)]
pub(crate) mod testutil {
    use super::*;

    /// The real `compliance/` configuration of this repository.
    pub fn real_config() -> Config {
        Config::load(&default_root().join("compliance")).expect("compliance/ config loads")
    }

    /// Root of a fixture tree under `crates/xtask/fixtures/`.
    pub fn fixture(name: &str) -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("fixtures")
            .join(name)
    }
}
