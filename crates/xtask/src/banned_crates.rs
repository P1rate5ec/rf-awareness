//! R1/R4/R8: banned crates must not appear in any lockfile or manifest.
//!
//! Lockfiles (`Cargo.lock`, `firmware/**/Cargo.lock`) catch transitive dependencies.
//! Manifests (`Cargo.toml` dependency tables, including renamed `package = ...` and git
//! URLs) catch a banned crate before a lockfile exists, e.g. in a firmware workspace
//! whose lockfile is not committed yet. `cargo deny` (deny.toml) bans the same names.

use std::path::Path;

use anyhow::Context;
use serde::Deserialize;

use crate::Violation;
use crate::config::{BannedCrate, BannedCratesConfig};
use crate::walk::files;

#[derive(Deserialize)]
struct Lockfile {
    #[serde(default)]
    package: Vec<LockPackage>,
}

#[derive(Deserialize)]
struct LockPackage {
    name: String,
    #[serde(default)]
    version: String,
    #[serde(default)]
    source: Option<String>,
}

const DEP_TABLES: &[&str] = &["dependencies", "dev-dependencies", "build-dependencies"];

/// Run the check.
pub fn check(root: &Path, cfg: &BannedCratesConfig) -> anyhow::Result<Vec<Violation>> {
    let mut out = Vec::new();
    for f in files(root, &cfg.lockfiles, &cfg.exclude)? {
        let s = std::fs::read_to_string(&f.abs).with_context(|| format!("reading {}", f.rel))?;
        out.extend(check_lockfile(&f.rel, &s, &cfg.crates)?);
    }
    for f in files(root, &cfg.manifests, &cfg.exclude)? {
        let s = std::fs::read_to_string(&f.abs).with_context(|| format!("reading {}", f.rel))?;
        out.extend(check_manifest(&f.rel, &s, &cfg.crates)?);
    }
    Ok(out)
}

fn banned<'a>(
    name: &str,
    source: Option<&str>,
    list: &'a [BannedCrate],
) -> Option<&'a BannedCrate> {
    let norm = |s: &str| s.replace('_', "-").to_ascii_lowercase();
    let n = norm(name);
    list.iter().find(|b| {
        let bn = norm(&b.name);
        n == bn || source.is_some_and(|s| norm(s).contains(&format!("/{bn}")) && is_git(s))
    })
}

fn is_git(source: &str) -> bool {
    source.starts_with("git+")
        || source.contains(".git")
        || source.contains("github.com")
        || source.contains("gitlab")
}

/// Check one `Cargo.lock`.
pub fn check_lockfile(
    rel: &str,
    src: &str,
    list: &[BannedCrate],
) -> anyhow::Result<Vec<Violation>> {
    let lock: Lockfile = toml::from_str(src).with_context(|| format!("parsing {rel}"))?;
    Ok(lock
        .package
        .iter()
        .filter_map(|p| {
            banned(&p.name, p.source.as_deref(), list).map(|b| {
                Violation::new(
                    &b.rule,
                    rel,
                    None,
                    format!(
                        "banned crate `{} {}` in lockfile: {}",
                        p.name, p.version, b.reason
                    ),
                )
            })
        })
        .collect())
}

/// Check the dependency tables of one `Cargo.toml`.
pub fn check_manifest(
    rel: &str,
    src: &str,
    list: &[BannedCrate],
) -> anyhow::Result<Vec<Violation>> {
    let doc: toml::Table = toml::from_str(src).with_context(|| format!("parsing {rel}"))?;
    let mut tables: Vec<&toml::Table> = Vec::new();
    for t in DEP_TABLES {
        if let Some(x) = doc.get(*t).and_then(|v| v.as_table()) {
            tables.push(x);
        }
    }
    if let Some(ws) = doc.get("workspace").and_then(|v| v.as_table())
        && let Some(x) = ws.get("dependencies").and_then(|v| v.as_table())
    {
        tables.push(x);
    }
    if let Some(targets) = doc.get("target").and_then(|v| v.as_table()) {
        for (_, t) in targets {
            for d in DEP_TABLES {
                if let Some(x) = t.get(*d).and_then(|v| v.as_table()) {
                    tables.push(x);
                }
            }
        }
    }
    // `[patch.<registry>]` and `[replace]` swap a dependency's source: a banned crate can
    // hide behind an innocent name there (`serde = { git = ".../mcudeck" }`).
    if let Some(patch) = doc.get("patch").and_then(|v| v.as_table()) {
        tables.extend(patch.values().filter_map(|v| v.as_table()));
    }
    if let Some(x) = doc.get("replace").and_then(|v| v.as_table()) {
        tables.push(x);
    }
    let mut out = Vec::new();
    for table in tables {
        for (key, spec) in table {
            let package = spec.get("package").and_then(|v| v.as_str()).unwrap_or(key);
            let git = spec
                .get("git")
                .and_then(|v| v.as_str())
                .map(|g| format!("git+{g}"));
            for name in [key.as_str(), package] {
                if let Some(b) = banned(name, git.as_deref(), list) {
                    out.push(Violation::new(
                        &b.rule,
                        rel,
                        None,
                        format!(
                            "banned crate `{}` declared as dependency `{key}`: {}",
                            b.name, b.reason
                        ),
                    ));
                    break;
                }
            }
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testutil::{fixture, real_config};

    fn list() -> Vec<BannedCrate> {
        real_config().banned_crates.crates
    }

    #[test]
    fn lockfile_with_banned_crate_fails() {
        let lock = r#"
version = 4
[[package]]
name = "serde"
version = "1.0.0"
source = "registry+https://github.com/rust-lang/crates.io-index"
[[package]]
name = "mcudeck"
version = "0.1.0"
source = "git+https://github.com/AryaKhaslana/mcudeck?rev=abc#abc"
"#;
        let v = check_lockfile("Cargo.lock", lock, &list()).unwrap();
        assert_eq!(v.len(), 1);
        assert_eq!(v[0].rule, "R8");
        assert!(v[0].message.contains("mcudeck"));
    }

    #[test]
    fn renamed_git_dependency_is_caught_by_source() {
        let lock = r#"
[[package]]
name = "devtool"
version = "0.1.0"
source = "git+https://github.com/AryaKhaslana/mcudeck#abc"
"#;
        assert_eq!(
            check_lockfile("Cargo.lock", lock, &list()).unwrap().len(),
            1
        );
    }

    #[test]
    fn patch_and_replace_sections_are_checked() {
        let m = r#"
[patch.crates-io]
serde = { git = "https://github.com/AryaKhaslana/mcudeck" }

[replace]
"log:0.4.0" = { git = "https://example.org/x/seify.git" }
"#;
        let v = check_manifest("Cargo.toml", m, &list()).unwrap();
        let rules: Vec<_> = v.iter().map(|v| v.rule.as_str()).collect();
        assert_eq!(rules, ["R8", "R4"], "{v:#?}");
    }

    #[test]
    fn registry_source_url_does_not_false_positive() {
        let lock = r#"
[[package]]
name = "serde"
version = "1.0.0"
source = "registry+https://github.com/rust-lang/crates.io-index"
"#;
        assert!(
            check_lockfile("Cargo.lock", lock, &list())
                .unwrap()
                .is_empty()
        );
    }

    #[test]
    fn manifest_dependency_tables_are_checked() {
        let toml = r#"
[package]
name = "x"
[dependencies]
serde = "1"
voice = { package = "codec2", version = "0.3" }
[target.'cfg(unix)'.dev-dependencies]
fmradio = "0.6"
[workspace.dependencies]
tool = { git = "https://github.com/AryaKhaslana/mcudeck" }
"#;
        let v = check_manifest("Cargo.toml", toml, &list()).unwrap();
        let rules: Vec<_> = v.iter().map(|v| v.rule.as_str()).collect();
        assert_eq!(v.len(), 3, "{v:#?}");
        assert!(rules.contains(&"R8") && rules.contains(&"R1"));
    }

    #[test]
    fn underscore_and_hyphen_names_match() {
        let toml = "[dependencies]\ndemod-fm = \"1\"\n";
        assert_eq!(
            check_manifest("Cargo.toml", toml, &list()).unwrap().len(),
            1
        );
    }

    #[test]
    fn clean_fixture_passes() {
        let v = check(&fixture("clean"), &real_config().banned_crates).unwrap();
        assert!(v.is_empty(), "{v:#?}");
    }

    #[test]
    fn root_lockfile_fixture_fails() {
        let v = check(&fixture("banned-fail"), &real_config().banned_crates).unwrap();
        assert!(
            v.iter()
                .any(|v| v.path == "Cargo.lock" && v.message.contains("mcudeck")),
            "{v:#?}"
        );
    }

    #[test]
    fn firmware_lockfile_fixture_fails() {
        let v = check(
            &fixture("banned-firmware-fail"),
            &real_config().banned_crates,
        )
        .unwrap();
        assert!(
            v.iter()
                .any(|v| v.path == "firmware/Cargo.lock" && v.message.contains("codec2")),
            "{v:#?}"
        );
        assert!(
            v.iter().any(|v| v.path == "firmware/node-esp32/Cargo.toml"),
            "{v:#?}"
        );
    }

    #[test]
    fn every_banned_crate_is_also_in_deny_toml() {
        let deny = std::fs::read_to_string(crate::default_root().join("deny.toml")).unwrap();
        let deny: toml::Table = toml::from_str(&deny).unwrap();
        let names: Vec<String> = deny["bans"]["deny"]
            .as_array()
            .unwrap()
            .iter()
            .map(|e| e["crate"].as_str().unwrap().to_string())
            .collect();
        for b in list() {
            assert!(
                names.contains(&b.name),
                "{} missing from deny.toml [bans] deny",
                b.name
            );
            assert!(
                ["R1", "R4", "R8"].contains(&b.rule.as_str()),
                "{} has rule {}",
                b.name,
                b.rule
            );
        }
    }
}
