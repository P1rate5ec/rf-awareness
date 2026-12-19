//! Static bearer-token auth and roles (Phase 0-1).

use axum::extract::FromRequestParts;
use axum::http::header::AUTHORIZATION;
use axum::http::request::Parts;
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

use crate::AppState;
use crate::config::TokenConfig;
use crate::error::ApiError;

/// Access roles. `viewer` sees a redacted live view, `operator` sees all non-personal
/// data, `investigator` may also read personal info (audited), `admin` manages the
/// system and verifies the audit chain. Personal info is investigator-only, by design
/// not available to admin (separation of duties).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Role {
    Viewer,
    Operator,
    Investigator,
    Admin,
}

/// An authenticated caller.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Principal {
    /// Token holder name, used as the audit-log actor.
    pub name: String,
    pub role: Role,
}

impl Principal {
    /// Viewers get the redacted view of events and alerts.
    pub fn is_redacted(&self) -> bool {
        self.role == Role::Viewer
    }
    pub fn require_exact(&self, role: Role) -> Result<(), ApiError> {
        if self.role == role {
            Ok(())
        } else {
            Err(ApiError::forbidden())
        }
    }
}

/// Token table. Holds only SHA-256 digests of the tokens.
pub struct Auth {
    entries: Vec<([u8; 32], Principal)>,
}

fn digest(s: &str) -> [u8; 32] {
    Sha256::digest(s.as_bytes()).into()
}

fn ct_eq(a: &[u8; 32], b: &[u8; 32]) -> bool {
    a.iter().zip(b).fold(0u8, |acc, (x, y)| acc | (x ^ y)) == 0
}

impl Auth {
    pub fn new(tokens: &[TokenConfig]) -> Self {
        Self {
            entries: tokens
                .iter()
                .map(|t| {
                    (
                        digest(&t.token),
                        Principal {
                            name: t.name.clone(),
                            role: t.role,
                        },
                    )
                })
                .collect(),
        }
    }

    /// Look up a presented token. Compares digests in constant time and checks every entry.
    pub fn authenticate(&self, token: &str) -> Option<Principal> {
        let d = digest(token);
        let mut found = None;
        for (h, p) in &self.entries {
            if ct_eq(h, &d) {
                found = Some(p.clone());
            }
        }
        found
    }

    /// Principal from an `Authorization: Bearer <token>` header value.
    pub fn from_header(&self, value: Option<&str>) -> Option<Principal> {
        let v = value?;
        let token = v
            .strip_prefix("Bearer ")
            .or_else(|| v.strip_prefix("bearer "))?;
        self.authenticate(token.trim())
    }
}

impl FromRequestParts<AppState> for Principal {
    type Rejection = ApiError;

    async fn from_request_parts(
        parts: &mut Parts,
        state: &AppState,
    ) -> Result<Self, Self::Rejection> {
        let h = parts
            .headers
            .get(AUTHORIZATION)
            .and_then(|v| v.to_str().ok());
        state.auth.from_header(h).ok_or_else(ApiError::unauthorized)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tok(name: &str, token: &str, role: Role) -> TokenConfig {
        TokenConfig {
            name: name.into(),
            token: token.into(),
            role,
        }
    }

    #[test]
    fn authenticates_only_known_tokens() {
        let a = Auth::new(&[
            tok("v", "viewer-token-123456", Role::Viewer),
            tok("x", "admin-token-1234567", Role::Admin),
        ]);
        assert_eq!(
            a.authenticate("admin-token-1234567").unwrap().role,
            Role::Admin
        );
        assert!(a.authenticate("admin-token-1234568").is_none());
        assert!(
            a.from_header(Some("Bearer viewer-token-123456"))
                .unwrap()
                .is_redacted()
        );
        assert!(a.from_header(Some("Basic viewer-token-123456")).is_none());
        assert!(a.from_header(None).is_none());
    }
}
