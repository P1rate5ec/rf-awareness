//! Polygon geofences.
//!
//! Vertices are projected into a local ENU frame anchored at the first vertex (exact
//! for site-sized zones) and tested with even-odd ray casting. Points on an edge or a
//! vertex (within [`EDGE_TOLERANCE_M`]) count as **inside**: for a security alert a
//! drone on the fence line is in the zone.

use fusion::geo::{LocalFrame, geo_point};
use rfn_types::GeoPoint;

/// Distance from an edge that still counts as on the edge (inside), metres.
pub const EDGE_TOLERANCE_M: f64 = 0.5;

#[derive(Clone, Debug)]
pub struct Polygon {
    frame: LocalFrame,
    verts: Vec<(f64, f64)>,
}

impl Polygon {
    /// Build from `[lat, lon]` degree pairs. A repeated closing vertex is ignored.
    /// Returns `None` for fewer than 3 distinct vertices or out-of-range coordinates.
    pub fn new(latlon: &[[f64; 2]]) -> Option<Self> {
        if latlon.iter().any(|[la, lo]| {
            !la.is_finite() || !lo.is_finite() || la.abs() > 90.0 || lo.abs() > 180.0
        }) {
            return None;
        }
        let mut pts: Vec<[f64; 2]> = latlon.to_vec();
        pts.dedup();
        if pts.len() > 1 && pts.first() == pts.last() {
            pts.pop();
        }
        if pts.len() < 3 {
            return None;
        }
        let frame = LocalFrame::new(geo_point(pts[0][0], pts[0][1], None));
        let verts: Vec<(f64, f64)> = pts
            .iter()
            .map(|[la, lo]| {
                let p = frame.to_enu(&geo_point(*la, *lo, None));
                (p.e, p.n)
            })
            .collect();
        // Reject zero-area (collinear) polygons; < 1 m^2 is meaningless for a zone.
        let area2: f64 = (0..verts.len())
            .map(|i| {
                let (a, b) = (verts[i], verts[(i + 1) % verts.len()]);
                a.0 * b.1 - b.0 * a.1
            })
            .sum();
        if area2.abs() < 2.0 {
            return None;
        }
        Some(Self { frame, verts })
    }

    /// Whether `p` (altitude ignored) is inside or on the boundary.
    pub fn contains(&self, p: &GeoPoint) -> bool {
        let q = self.frame.to_enu(&GeoPoint { alt_dm: None, ..*p });
        let (x, y) = (q.e, q.n);
        let n = self.verts.len();
        let mut inside = false;
        for i in 0..n {
            let (a, b) = (self.verts[i], self.verts[(i + 1) % n]);
            if seg_dist(x, y, a, b) <= EDGE_TOLERANCE_M {
                return true;
            }
            if (a.1 > y) != (b.1 > y) {
                let xi = a.0 + (y - a.1) * (b.0 - a.0) / (b.1 - a.1);
                if x < xi {
                    inside = !inside;
                }
            }
        }
        inside
    }
}

fn seg_dist(x: f64, y: f64, a: (f64, f64), b: (f64, f64)) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let len2 = dx * dx + dy * dy;
    let t = if len2 == 0.0 {
        0.0
    } else {
        (((x - a.0) * dx + (y - a.1) * dy) / len2).clamp(0.0, 1.0)
    };
    (x - (a.0 + t * dx)).hypot(y - (a.1 + t * dy))
}
