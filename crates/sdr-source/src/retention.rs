//! R7 retention: delete raw IQ captures whose `rfn:expires` deadline has passed.
//!
//! [`crate::sigmf::SigmfWriter::create_capture`] stamps every real capture with
//! `rfn:expires` (created + 72 h). [`purge_expired`] is the job that enforces that
//! deadline: it scans one directory for `.sigmf-meta` files and deletes each expired
//! recording (data file first, then metadata, so an interrupted run leaves the
//! metadata and its deadline behind for the next run).
//!
//! Kept on purpose:
//! * recordings labelled `own-drone` or `public-dataset` (`rfn:label`), as design
//!   rule R7 allows;
//! * recordings without `rfn:expires` (synthetic or lab files);
//! * files whose metadata cannot be read or parsed. They are reported in
//!   [`PurgeReport::errors`] so an operator looks at them; deleting files we cannot
//!   read would be guessing.
//!
//! The caller decides how often to run it (for example hourly from the hub's
//! retention loop). This module never runs on its own.

use std::path::{Path, PathBuf};

use crate::sigmf::{SigmfMeta, sigmf_paths};

/// `rfn:label` values that exempt a capture from the 72 h deletion (R7).
pub const KEEP_LABELS: [&str; 2] = ["own-drone", "public-dataset"];

/// What one [`purge_expired`] run did.
#[derive(Debug, Default, Clone, PartialEq)]
pub struct PurgeReport {
    /// Metadata paths of recordings that were deleted.
    pub deleted: Vec<PathBuf>,
    /// Expired recordings kept because of an exempt label.
    pub kept_labelled: Vec<PathBuf>,
    /// Metadata files that could not be read, parsed or deleted, with the reason.
    pub errors: Vec<(PathBuf, String)>,
}

/// Deletes every expired, unlabelled SigMF recording directly inside `dir`
/// (not recursive). `now_ns` is Unix nanoseconds.
///
/// Returns `Err` only if `dir` itself cannot be listed; per-file problems go to
/// [`PurgeReport::errors`].
pub fn purge_expired(dir: impl AsRef<Path>, now_ns: u64) -> std::io::Result<PurgeReport> {
    let mut report = PurgeReport::default();
    let mut metas: Vec<PathBuf> = std::fs::read_dir(dir)?
        .filter_map(|e| e.ok())
        .map(|e| e.path())
        .filter(|p| {
            p.is_file()
                && p.file_name()
                    .and_then(|n| n.to_str())
                    .is_some_and(|n| n.ends_with(".sigmf-meta"))
        })
        .collect();
    metas.sort();
    for meta_path in metas {
        let meta = match SigmfMeta::read(&meta_path) {
            Ok(m) => m,
            Err(e) => {
                report.errors.push((meta_path, e.to_string()));
                continue;
            }
        };
        let expired = match meta.is_expired(now_ns) {
            Ok(x) => x,
            Err(e) => {
                report.errors.push((meta_path, e.to_string()));
                continue;
            }
        };
        if !expired {
            continue;
        }
        if meta
            .global
            .rfn_label
            .as_deref()
            .is_some_and(|l| KEEP_LABELS.contains(&l))
        {
            report.kept_labelled.push(meta_path);
            continue;
        }
        let (_, data_path) = sigmf_paths(&meta_path);
        match remove_if_present(&data_path).and_then(|()| remove_if_present(&meta_path)) {
            Ok(()) => report.deleted.push(meta_path),
            Err(e) => report.errors.push((meta_path, e.to_string())),
        }
    }
    Ok(report)
}

fn remove_if_present(p: &Path) -> std::io::Result<()> {
    match std::fs::remove_file(p) {
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
        r => r,
    }
}
