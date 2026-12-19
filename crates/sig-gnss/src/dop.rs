//! Dilution of precision from satellite azimuth/elevation.

use crate::GnssError;
use serde::{Deserialize, Serialize};

/// Dilution of precision factors (dimensionless).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Dop {
    pub gdop: f64,
    pub pdop: f64,
    pub hdop: f64,
    pub vdop: f64,
    pub tdop: f64,
}

/// Invert a symmetric positive-definite 4x4 matrix by Gauss-Jordan with partial pivoting.
fn invert4(mut a: [[f64; 4]; 4]) -> Option<[[f64; 4]; 4]> {
    let mut inv = [[0.0; 4]; 4];
    for (i, row) in inv.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    for col in 0..4 {
        let mut piv = col;
        for r in col + 1..4 {
            if a[r][col].abs() > a[piv][col].abs() {
                piv = r;
            }
        }
        if a[piv][col].abs() < 1e-10 {
            return None;
        }
        a.swap(col, piv);
        inv.swap(col, piv);
        let p = a[col][col];
        for j in 0..4 {
            a[col][j] /= p;
            inv[col][j] /= p;
        }
        for r in 0..4 {
            if r != col {
                let f = a[r][col];
                for j in 0..4 {
                    a[r][j] -= f * a[col][j];
                    inv[r][j] -= f * inv[col][j];
                }
            }
        }
    }
    Some(inv)
}

/// DOP from `(azimuth_deg, elevation_deg)` of each satellite used in the solution.
///
/// Standard single-constellation model: geometry matrix rows `[e, n, u, 1]` (unit
/// line-of-sight in east/north/up and the clock term), `Q = (G^T G)^-1`,
/// `HDOP = sqrt(Qee+Qnn)`, `VDOP = sqrt(Quu)`, `TDOP = sqrt(Qtt)`,
/// `PDOP = sqrt(Qee+Qnn+Quu)`, `GDOP = sqrt(trace Q)` (Kaplan & Hegarty, "Understanding
/// GPS", 2nd ed., section 7.3.1). All satellites weighted equally.
pub fn dop_from_az_el(sats: &[(f64, f64)]) -> Result<Dop, GnssError> {
    if sats.len() < 4 {
        return Err(GnssError::TooFewSatellites(sats.len()));
    }
    let mut gtg = [[0.0; 4]; 4];
    for &(az, el) in sats {
        let (sa, ca) = az.to_radians().sin_cos();
        let (se, ce) = el.to_radians().sin_cos();
        let row = [ce * sa, ce * ca, se, 1.0];
        for i in 0..4 {
            for j in 0..4 {
                gtg[i][j] += row[i] * row[j];
            }
        }
    }
    let q = invert4(gtg).ok_or(GnssError::SingularGeometry)?;
    let (qe, qn, qu, qt) = (q[0][0], q[1][1], q[2][2], q[3][3]);
    if !(qe > 0.0 && qn > 0.0 && qu > 0.0 && qt > 0.0)
        || !(qe + qn + qu + qt).is_finite()
        || (qe + qn + qu + qt) > 1e8
    {
        return Err(GnssError::SingularGeometry);
    }
    Ok(Dop {
        gdop: (qe + qn + qu + qt).sqrt(),
        pdop: (qe + qn + qu).sqrt(),
        hdop: (qe + qn).sqrt(),
        vdop: qu.sqrt(),
        tdop: qt.sqrt(),
    })
}
