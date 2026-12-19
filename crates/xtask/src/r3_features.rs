//! R3: proprietary DroneID decoding stays behind the `proprietary-droneid` cargo feature,
//! which must never be on by default.
//!
//! For every manifest this fails if a listed feature is reachable from `default`
//! (directly, through other features, or as `dep/feature` / `dep?/feature`), or if any
//! non-optional dependency declaration turns it on with `features = [...]`.

use std::collections::BTreeSet;
use std::path::Path;

use anyhow::Context;

use crate::Violation;
use crate::config::FeaturesConfig;
use crate::walk::files;

const DEP_TABLES: &[&str] = &["dependencies", "dev-dependencies", "build-dependencies"];

/// Run the check.
pub fn check(root: &Path, cfg: &FeaturesConfig) -> anyhow::Result<Vec<Violation>> {
    let mut out = Vec::new();
    for f in files(root, &cfg.manifests, &cfg.exclude)? {
        let s = std::fs::read_to_string(&f.abs).with_context(|| format!("reading {}", f.rel))?;
        out.extend(check_manifest(&f.rel, &s, &cfg.off_by_default)?);
    }
    Ok(out)
}

fn names_feature(entry: &str, banned: &str) -> bool {
    // `feat`, `dep/feat`, `dep?/feat`
    entry == banned || entry.rsplit_once('/').is_some_and(|(_, f)| f == banned)
}

/// Every dependency table of a manifest (plain, dev, build, workspace, per target).
fn dep_tables(doc: &toml::Table) -> Vec<&toml::Table> {
    let mut tables: Vec<&toml::Table> = Vec::new();
    for t in DEP_TABLES {
        if let Some(x) = doc.get(*t).and_then(|v| v.as_table()) {
            tables.push(x);
        }
    }
    if let Some(x) = doc
        .get("workspace")
        .and_then(|w| w.get("dependencies"))
        .and_then(|v| v.as_table())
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
    tables
}

/// Check one manifest.
pub fn check_manifest(rel: &str, src: &str, banned: &[String]) -> anyhow::Result<Vec<Violation>> {
    let doc: toml::Table = toml::from_str(src).with_context(|| format!("parsing {rel}"))?;
    let mut out = Vec::new();
    let features = doc.get("features").and_then(|f| f.as_table());

    // Optional dependencies declared with a listed feature: fine on their own, but not if
    // `default` switches the dependency on (`dep:x`, the implicit feature `x`, or `x/f`).
    let mut optional_banned: Vec<(String, String)> = Vec::new();
    for table in dep_tables(&doc) {
        for (dep, spec) in table {
            if !spec
                .get("optional")
                .and_then(|v| v.as_bool())
                .unwrap_or(false)
            {
                continue;
            }
            for e in spec
                .get("features")
                .and_then(|v| v.as_array())
                .into_iter()
                .flatten()
                .filter_map(|v| v.as_str())
            {
                if let Some(b) = banned.iter().find(|b| names_feature(e, b)) {
                    optional_banned.push((dep.clone(), b.clone()));
                }
            }
        }
    }
    let activates = |entry: &str, dep: &str| {
        entry == dep
            || entry.strip_prefix("dep:") == Some(dep)
            // `x/f` enables x; `x?/f` does not.
            || entry.split_once('/').is_some_and(|(d, _)| d == dep)
    };

    // Closure of `default` over this manifest's own features.
    if let Some(features) = features {
        let mut seen = BTreeSet::new();
        let mut stack = vec!["default".to_string()];
        while let Some(f) = stack.pop() {
            if !seen.insert(f.clone()) {
                continue;
            }
            for e in features
                .get(&f)
                .and_then(|v| v.as_array())
                .into_iter()
                .flatten()
                .filter_map(|v| v.as_str())
            {
                if let Some(b) = banned.iter().find(|b| names_feature(e, b)) {
                    let via = if f == "default" {
                        String::new()
                    } else {
                        format!(" (via feature `{f}`)")
                    };
                    out.push(Violation::new(
                        "R3",
                        rel,
                        None,
                        format!("`{b}` is enabled by default{via}; it must stay opt-in until counsel signs off"),
                    ));
                }
                for (dep, b) in &optional_banned {
                    if activates(e, dep) {
                        out.push(Violation::new(
                            "R3",
                            rel,
                            None,
                            format!(
                                "`{b}` is enabled by default through optional dependency `{dep}` (feature `{f}`); it must stay opt-in"
                            ),
                        ));
                    }
                }
                if !e.contains('/') && !e.starts_with("dep:") {
                    stack.push(e.to_string());
                }
            }
        }
    }

    // Dependencies that switch the feature on for a dependency.
    for table in dep_tables(&doc) {
        for (dep, spec) in table {
            let optional = spec
                .get("optional")
                .and_then(|v| v.as_bool())
                .unwrap_or(false);
            if optional {
                continue; // only on if a feature enables it; the closure above covers that.
            }
            let feats = spec
                .get("features")
                .and_then(|v| v.as_array())
                .into_iter()
                .flatten()
                .filter_map(|v| v.as_str());
            for e in feats {
                if let Some(b) = banned.iter().find(|b| names_feature(e, b)) {
                    out.push(Violation::new(
                        "R3",
                        rel,
                        None,
                        format!(
                            "dependency `{dep}` is declared with feature `{b}`; it must stay opt-in"
                        ),
                    ));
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

    fn banned() -> Vec<String> {
        vec!["proprietary-droneid".to_string()]
    }

    #[test]
    fn opt_in_feature_passes() {
        let t = "[features]\ndefault = [\"std\"]\nstd = []\nproprietary-droneid = []\n";
        assert!(
            check_manifest("Cargo.toml", t, &banned())
                .unwrap()
                .is_empty()
        );
    }

    #[test]
    fn direct_default_fails() {
        let t = "[features]\ndefault = [\"proprietary-droneid\"]\nproprietary-droneid = []\n";
        assert_eq!(check_manifest("Cargo.toml", t, &banned()).unwrap().len(), 1);
    }

    #[test]
    fn transitive_and_dep_slash_default_fail() {
        let t = "[features]\ndefault = [\"full\"]\nfull = [\"extra\", \"rid-codec?/proprietary-droneid\"]\nextra = []\n";
        let v = check_manifest("Cargo.toml", t, &banned()).unwrap();
        assert_eq!(v.len(), 1);
        assert!(v[0].message.contains("via feature `full`"));
    }

    #[test]
    fn feature_cycles_terminate() {
        let t = "[features]\ndefault = [\"a\"]\na = [\"b\"]\nb = [\"a\"]\n";
        assert!(
            check_manifest("Cargo.toml", t, &banned())
                .unwrap()
                .is_empty()
        );
    }

    #[test]
    fn dependency_enabling_feature_fails_unless_optional() {
        let t = r#"
[dependencies]
rid-codec = { path = "../rid-codec", features = ["proprietary-droneid"] }
other = { path = "../other", optional = true, features = ["proprietary-droneid"] }
"#;
        let v = check_manifest("Cargo.toml", t, &banned()).unwrap();
        assert_eq!(v.len(), 1);
        assert!(v[0].message.contains("rid-codec"));
    }

    #[test]
    fn optional_dependency_switched_on_by_default_fails() {
        // Each of these turns on `decoder`, which carries the feature, from `default`.
        for default in [r#"["dep:decoder"]"#, r#"["decoder"]"#, r#"["full"]"#] {
            let t = format!(
                r#"
[features]
default = {default}
full = ["decoder/std"]

[dependencies]
decoder = {{ path = "../decoder", optional = true, features = ["proprietary-droneid"] }}
"#
            );
            let v = check_manifest("Cargo.toml", &t, &banned()).unwrap();
            assert_eq!(v.len(), 1, "{default}: {v:#?}");
            assert!(v[0].message.contains("optional dependency `decoder`"));
        }
        // `decoder?/std` does not enable the dependency.
        let t = r#"
[features]
default = ["decoder?/std"]

[dependencies]
decoder = { path = "../decoder", optional = true, features = ["proprietary-droneid"] }
"#;
        assert!(
            check_manifest("Cargo.toml", t, &banned())
                .unwrap()
                .is_empty()
        );
    }

    #[test]
    fn fixtures() {
        let cfg = real_config().features;
        assert!(check(&fixture("clean"), &cfg).unwrap().is_empty());
        let v = check(&fixture("r3-fail"), &cfg).unwrap();
        let paths: Vec<_> = v.iter().map(|v| v.path.as_str()).collect();
        assert_eq!(
            paths,
            ["crates/hub/Cargo.toml", "crates/rid-codec/Cargo.toml"],
            "{v:#?}"
        );
    }
}
