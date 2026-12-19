//! Error type for all sources.

use crate::policy::PolicyError;

/// Errors from IQ sources, readers and writers.
#[derive(Debug, thiserror::Error)]
pub enum SourceError {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("SigMF metadata JSON error: {0}")]
    Json(#[from] serde_json::Error),
    #[error("invalid format: {0}")]
    Format(String),
    #[error("invalid configuration: {0}")]
    Config(String),
    #[error("capture refused by policy: {0}")]
    Policy(#[from] PolicyError),
    #[error("SDR device error: {0}")]
    Device(String),
}

pub type Result<T> = std::result::Result<T, SourceError>;
