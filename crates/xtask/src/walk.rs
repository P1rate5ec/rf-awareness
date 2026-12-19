//! File discovery: include/exclude globs relative to the repository root.

use std::path::{Path, PathBuf};

use anyhow::Context;
use globset::{Glob, GlobBuilder, GlobSet, GlobSetBuilder};

/// Directories never descended into.
const SKIP_DIRS: &[&str] = &[".git", ".venv"];

/// Skip a directory? `target` only when it is a Cargo build directory (`CACHEDIR.TAG`),
/// `dist` / `node_modules` only next to a `package.json`. A source module that happens to
/// be called `target` or `dist` (`src/dist/mod.rs`) is still scanned: skipping by name
/// alone let any code placed there bypass R1/R4/R9.
fn skip_dir(path: &Path, name: &str) -> bool {
    match name {
        n if SKIP_DIRS.contains(&n) => true,
        "target" => path.join("CACHEDIR.TAG").is_file(),
        "dist" | "node_modules" => path
            .parent()
            .is_some_and(|p| p.join("package.json").is_file()),
        _ => false,
    }
}

/// Build a glob set where `*` does not cross `/` and `**` does.
pub fn globset(patterns: &[String]) -> anyhow::Result<GlobSet> {
    let mut b = GlobSetBuilder::new();
    for p in patterns {
        b.add(glob(p)?);
    }
    b.build().context("building glob set")
}

fn glob(p: &str) -> anyhow::Result<Glob> {
    GlobBuilder::new(p)
        .literal_separator(true)
        .build()
        .with_context(|| format!("bad glob `{p}`"))
}

/// A file found under the root.
#[derive(Clone, Debug)]
pub struct Found {
    pub abs: PathBuf,
    /// Relative path with `/` separators.
    pub rel: String,
}

/// All files under `root` matching `include` and not matching `exclude`, sorted.
pub fn files(root: &Path, include: &[String], exclude: &[String]) -> anyhow::Result<Vec<Found>> {
    let inc = globset(include)?;
    let exc = globset(exclude)?;
    let mut out = Vec::new();
    let walker = walkdir::WalkDir::new(root)
        .follow_links(false)
        .into_iter()
        .filter_entry(|e| {
            e.depth() == 0
                || !(e.file_type().is_dir()
                    && skip_dir(e.path(), e.file_name().to_string_lossy().as_ref()))
        });
    for e in walker {
        let e = e.with_context(|| format!("walking {}", root.display()))?;
        if !e.file_type().is_file() {
            continue;
        }
        let rel = rel_path(root, e.path());
        if inc.is_match(&rel) && !exc.is_match(&rel) {
            out.push(Found {
                abs: e.path().to_path_buf(),
                rel,
            });
        }
    }
    out.sort_by(|a, b| a.rel.cmp(&b.rel));
    Ok(out)
}

/// `path` relative to `root`, with `/` separators.
pub fn rel_path(root: &Path, path: &Path) -> String {
    let r = path.strip_prefix(root).unwrap_or(path);
    r.components()
        .map(|c| c.as_os_str().to_string_lossy())
        .collect::<Vec<_>>()
        .join("/")
}

/// 1-based line of a proc-macro2 span (needs the `span-locations` feature).
pub fn line_of(span: proc_macro2::Span) -> Option<usize> {
    let l = span.start().line;
    (l > 0).then_some(l)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn star_does_not_cross_slash() {
        let g = globset(&["crates/*/README.md".to_string()]).unwrap();
        assert!(g.is_match("crates/dsp/README.md"));
        assert!(!g.is_match("crates/dsp/sub/README.md"));
        let g = globset(&["crates/**/README.md".to_string()]).unwrap();
        assert!(g.is_match("crates/dsp/sub/README.md"));
        assert!(g.is_match("crates/README.md"));
    }

    #[test]
    fn skips_target_dirs() {
        let d = tempfile::tempdir().unwrap();
        std::fs::create_dir_all(d.path().join("target/x")).unwrap();
        std::fs::write(d.path().join("target/CACHEDIR.TAG"), "").unwrap();
        std::fs::create_dir_all(d.path().join("src")).unwrap();
        std::fs::write(d.path().join("target/x/a.rs"), "").unwrap();
        std::fs::write(d.path().join("src/b.rs"), "").unwrap();
        let f = files(d.path(), &["**/*.rs".into()], &[]).unwrap();
        let rels: Vec<_> = f.iter().map(|f| f.rel.as_str()).collect();
        assert_eq!(rels, ["src/b.rs"]);
    }

    #[test]
    fn source_modules_named_like_build_dirs_are_scanned() {
        let d = tempfile::tempdir().unwrap();
        for dir in ["src/dist", "src/target", "src/node_modules", "web/dist"] {
            std::fs::create_dir_all(d.path().join(dir)).unwrap();
            std::fs::write(d.path().join(dir).join("m.rs"), "").unwrap();
        }
        std::fs::write(d.path().join("web/package.json"), "{}").unwrap();
        let f = files(d.path(), &["**/*.rs".into()], &[]).unwrap();
        let rels: Vec<_> = f.iter().map(|f| f.rel.as_str()).collect();
        assert_eq!(
            rels,
            ["src/dist/m.rs", "src/node_modules/m.rs", "src/target/m.rs"]
        );
    }
}
