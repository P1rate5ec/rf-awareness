//! Configuration files under `compliance/`.

use std::path::Path;

use anyhow::Context;
use serde::Deserialize;

/// All compliance configuration.
#[derive(Clone, Debug)]
pub struct Config {
    pub allowlist: AllowlistConfig,
    pub banned_crates: BannedCratesConfig,
    pub features: FeaturesConfig,
    pub tx_apis: TxApisConfig,
    pub banned_words: BannedWordsConfig,
}

impl Config {
    /// Load every file from a `compliance/` directory.
    pub fn load(dir: &Path) -> anyhow::Result<Self> {
        Ok(Self {
            allowlist: load(dir, "allowlist.toml")?,
            banned_crates: load(dir, "banned-crates.toml")?,
            features: load(dir, "features.toml")?,
            tx_apis: load(dir, "tx-apis.toml")?,
            banned_words: load(dir, "banned-words.toml")?,
        })
    }
}

fn load<T: for<'de> Deserialize<'de>>(dir: &Path, name: &str) -> anyhow::Result<T> {
    let p = dir.join(name);
    let s = std::fs::read_to_string(&p).with_context(|| format!("reading {}", p.display()))?;
    toml::from_str(&s).with_context(|| format!("parsing {}", p.display()))
}

/// `compliance/allowlist.toml` (R1).
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AllowlistConfig {
    /// Globs (relative to the root) of the wire-type sources to check.
    pub scan: Vec<String>,
    #[serde(default)]
    pub exclude: Vec<String>,
    /// Allowed byte-buffer fields.
    #[serde(default, rename = "field")]
    pub fields: Vec<AllowedField>,
}

/// One allowed byte-buffer field: `Type.field`, `Type.0` or `Enum::Variant.field`.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AllowedField {
    pub path: String,
    pub reason: String,
}

/// `compliance/banned-crates.toml` (R1, R4, R8).
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BannedCratesConfig {
    /// Globs of lockfiles to read.
    pub lockfiles: Vec<String>,
    /// Globs of manifests whose dependency tables are read.
    pub manifests: Vec<String>,
    #[serde(default)]
    pub exclude: Vec<String>,
    #[serde(default, rename = "crate")]
    pub crates: Vec<BannedCrate>,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BannedCrate {
    pub name: String,
    /// Rule id this ban enforces (R1, R4 or R8).
    pub rule: String,
    pub reason: String,
}

/// `compliance/features.toml` (R3).
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FeaturesConfig {
    /// Features that must never be enabled by default, nor enabled on a dependency.
    pub off_by_default: Vec<String>,
    pub manifests: Vec<String>,
    #[serde(default)]
    pub exclude: Vec<String>,
}

/// `compliance/tx-apis.toml` (R4).
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TxApisConfig {
    pub scan: Vec<String>,
    #[serde(default)]
    pub exclude: Vec<String>,
    /// Identifiers banned in source: exact match, or the name followed by `_`.
    pub identifiers: Vec<String>,
    /// Substrings banned in (demangled) binary symbol names.
    pub symbols: Vec<String>,
    #[serde(default, rename = "allow")]
    pub allow: Vec<AllowedPath>,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AllowedPath {
    /// Glob relative to the root.
    pub path: String,
    pub reason: String,
}

/// `compliance/banned-words.toml` (R9).
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BannedWordsConfig {
    /// Words; matched case-insensitively as substrings. A `-` in a word also matches a
    /// space, an underscore or nothing.
    pub words: Vec<String>,
    /// Globs of text files (docs, UI) scanned line by line.
    pub text: Vec<String>,
    /// Globs of Rust files whose string literals and doc comments are scanned.
    pub rust: Vec<String>,
    #[serde(default)]
    pub exclude: Vec<String>,
}
