//! Role-based redaction of personal information (design rule R5).
//!
//! **This module is the only place in `fusion` (and in `alerts`, which reuses it) that
//! calls [`PersonalInfo::expose`].** Everything that leaves the fusion engine towards an
//! API, a WebSocket, an export or an alert sink must go through [`redact_for_role`] or
//! [`redact_operator`]:
//!
//! - [`Role::Investigator`]: exact operator ID and operator/controller location.
//! - any other role: operator ID withheld, location snapped to a ~100 m grid with the
//!   altitude dropped.
//!
//! The functions return [`Redacted::personal_info_exposed`]; when it is `true` the caller
//! (the server) must write an audit-log row before using the result (R5: "every read of
//! a `PersonalInfo` field creates an audit row"). `fusion` has no database, so it cannot
//! write that row itself.

use crate::geo::{lat_deg, lon_deg};
use crate::{OperatorInfo, Track};
use rfn_types::GeoPoint;
use serde::{Deserialize, Serialize};

/// Viewer role, as far as personal information is concerned.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Role {
    /// Read-only dashboard / wallboard.
    Viewer,
    /// Site operator / security guard.
    Operator,
    /// Site administrator (configuration; no extra access to personal information).
    Admin,
    /// Holds the `investigator` role: may see exact operator ID and location.
    Investigator,
}

impl Role {
    /// Whether this role may see personal information unredacted.
    pub fn sees_personal_info(self) -> bool {
        matches!(self, Role::Investigator)
    }
}

/// Grid size used for non-investigator operator locations.
pub const OPERATOR_GRID_M: f64 = 100.0;
const M_PER_DEG_LAT: f64 = 111_320.0;

/// How precise an exported operator location is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LocationPrecision {
    Exact,
    Rounded100m,
}

/// Operator information as a given role may see it. Safe to serialise.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct OperatorView {
    /// Operator ID; `None` when withheld for this role (or not broadcast).
    pub operator_id: Option<String>,
    /// `true` when an operator ID exists but was withheld for this role.
    pub operator_id_withheld: bool,
    pub position: Option<GeoPoint>,
    pub position_precision: LocationPrecision,
}

/// A track with personal information resolved for one role. Safe to serialise.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct RedactedTrack {
    #[serde(flatten)]
    pub track: Track,
    pub operator: Option<OperatorView>,
}

/// Result of a redaction plus whether personal information was revealed (audit trigger).
#[derive(Clone, Debug, PartialEq)]
pub struct Redacted<T> {
    pub value: T,
    /// `true` if exact personal information is in `value`: caller must audit-log this read.
    pub personal_info_exposed: bool,
}

/// Snap a point to a ~100 m grid (cell centre) and drop the altitude.
///
/// Latitude steps are 100 m; longitude steps are 100 m at the snapped latitude, so the
/// worst-case horizontal error is half a cell diagonal (~71 m).
pub fn round_to_grid(p: &GeoPoint) -> GeoPoint {
    let lat_step = OPERATOR_GRID_M / M_PER_DEG_LAT;
    let lat = ((lat_deg(p) / lat_step).floor() + 0.5) * lat_step;
    let lon_step = OPERATOR_GRID_M / (M_PER_DEG_LAT * lat.to_radians().cos().max(1e-6));
    let lon = ((lon_deg(p) / lon_step).floor() + 0.5) * lon_step;
    crate::geo::geo_point(lat, lon, None)
}

/// Resolve operator info for `role`. The single place `PersonalInfo::expose` is called.
pub fn redact_operator(op: &OperatorInfo, role: Role) -> Redacted<OperatorView> {
    let exact = role.sees_personal_info();
    // R5: the only `expose()` calls in the crate. Keep it that way.
    let id = op
        .operator_id
        .as_ref()
        .map(|p| p.expose().as_str().to_owned());
    let pos = op.position.as_ref().map(|p| *p.expose());
    let value = if exact {
        OperatorView {
            operator_id: id.clone(),
            operator_id_withheld: false,
            position: pos,
            position_precision: LocationPrecision::Exact,
        }
    } else {
        OperatorView {
            operator_id: None,
            operator_id_withheld: id.is_some(),
            position: pos.as_ref().map(round_to_grid),
            position_precision: LocationPrecision::Rounded100m,
        }
    };
    Redacted {
        value,
        personal_info_exposed: exact && (id.is_some() || pos.is_some()),
    }
}

/// Produce a serialisable view of `track` for `role`.
pub fn redact_for_role(track: &Track, role: Role) -> Redacted<RedactedTrack> {
    let (operator, exposed) = match &track.operator {
        Some(op) => {
            let r = redact_operator(op, role);
            (Some(r.value), r.personal_info_exposed)
        }
        None => (None, false),
    };
    Redacted {
        value: RedactedTrack {
            track: track.clone(),
            operator,
        },
        personal_info_exposed: exposed,
    }
}
