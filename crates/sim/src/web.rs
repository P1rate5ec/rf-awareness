//! The dashboard files: compiled into the binary, or read from a directory.

use std::borrow::Cow;
use std::path::{Component, Path, PathBuf};

use include_dir::{Dir, include_dir};

static EMBEDDED: Dir<'static> = include_dir!("$CARGO_MANIFEST_DIR/../../web");

/// Where dashboard files come from.
#[derive(Clone, Debug)]
pub enum WebAssets {
    /// The copy of `web/` compiled into the binary.
    Embedded,
    /// A directory on disk (`--web DIR`), read on every request.
    Disk(PathBuf),
}

impl WebAssets {
    pub fn new(dir: Option<PathBuf>) -> Self {
        match dir {
            Some(d) => WebAssets::Disk(d),
            None => WebAssets::Embedded,
        }
    }

    /// The file at a relative path with `/` separators. Paths that try to leave the
    /// root are refused.
    pub fn get(&self, rel: &str) -> Option<Cow<'static, [u8]>> {
        let path = Path::new(rel);
        if rel.is_empty()
            || rel.contains('\\')
            || !path.components().all(|c| matches!(c, Component::Normal(_)))
        {
            return None;
        }
        match self {
            WebAssets::Embedded => EMBEDDED.get_file(rel).map(|f| Cow::Borrowed(f.contents())),
            WebAssets::Disk(root) => {
                let full = root.join(path);
                if !full.is_file() {
                    return None;
                }
                std::fs::read(full).ok().map(Cow::Owned)
            }
        }
    }

    /// A file as text.
    pub fn text(&self, rel: &str) -> Option<String> {
        self.get(rel)
            .and_then(|b| String::from_utf8(b.into_owned()).ok())
    }

    /// Every file, as sorted relative paths with `/`.
    pub fn list(&self) -> Vec<String> {
        let mut out = Vec::new();
        match self {
            WebAssets::Embedded => list_embedded(&EMBEDDED, &mut out),
            WebAssets::Disk(root) => list_disk(root, root, &mut out),
        }
        out.sort();
        out
    }
}

fn list_embedded(dir: &Dir<'_>, out: &mut Vec<String>) {
    for f in dir.files() {
        out.push(f.path().to_string_lossy().replace('\\', "/"));
    }
    for d in dir.dirs() {
        list_embedded(d, out);
    }
}

fn list_disk(root: &Path, dir: &Path, out: &mut Vec<String>) {
    let Ok(rd) = std::fs::read_dir(dir) else {
        return;
    };
    for e in rd.filter_map(Result::ok) {
        let p = e.path();
        if p.is_dir() {
            list_disk(root, &p, out);
        } else if let Ok(rel) = p.strip_prefix(root) {
            out.push(rel.to_string_lossy().replace('\\', "/"));
        }
    }
}

/// Content type by file extension.
pub fn content_type(path: &str) -> &'static str {
    match path.rsplit('.').next().unwrap_or("") {
        "html" => "text/html; charset=utf-8",
        "js" | "mjs" => "text/javascript; charset=utf-8",
        "css" => "text/css; charset=utf-8",
        "json" => "application/json",
        "geojson" => "application/geo+json",
        "jsonl" => "application/x-ndjson",
        "svg" => "image/svg+xml",
        "png" => "image/png",
        "ico" => "image/x-icon",
        "md" | "txt" => "text/plain; charset=utf-8",
        _ => "application/octet-stream",
    }
}
