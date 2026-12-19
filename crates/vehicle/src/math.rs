//! Elementary functions from the pure-Rust `libm`, so results do not depend on the
//! platform's C library. `sqrt` is correctly rounded everywhere, so `f64::sqrt` is used.

pub(crate) fn sin(x: f64) -> f64 {
    libm::sin(x)
}
pub(crate) fn cos(x: f64) -> f64 {
    libm::cos(x)
}
pub(crate) fn atan(x: f64) -> f64 {
    libm::atan(x)
}
pub(crate) fn atan2(y: f64, x: f64) -> f64 {
    libm::atan2(y, x)
}
pub(crate) fn asin(x: f64) -> f64 {
    libm::asin(x.clamp(-1.0, 1.0))
}
pub(crate) fn tan(x: f64) -> f64 {
    libm::tan(x)
}
pub(crate) fn exp(x: f64) -> f64 {
    libm::exp(x)
}
pub(crate) fn ln(x: f64) -> f64 {
    libm::log(x)
}
pub(crate) fn hypot2(x: f64, y: f64) -> f64 {
    (x * x + y * y).sqrt()
}

pub(crate) const DEG: f64 = core::f64::consts::PI / 180.0;

/// Wrap an angle in radians to (-pi, pi].
pub(crate) fn wrap_pi(a: f64) -> f64 {
    let two_pi = 2.0 * core::f64::consts::PI;
    let mut x = a % two_pi;
    if x > core::f64::consts::PI {
        x -= two_pi;
    } else if x <= -core::f64::consts::PI {
        x += two_pi;
    }
    x
}

/// Heading in degrees 0..360 from a heading in radians.
pub(crate) fn heading_deg(rad: f64) -> f64 {
    let d = (rad / DEG) % 360.0;
    if d < 0.0 { d + 360.0 } else { d }
}

/// Square-root controller: linear near zero error, constant deceleration `a` far away.
/// Returns the speed to command for a remaining distance `err >= 0`.
pub(crate) fn sqrt_controller(err: f64, kp: f64, a: f64) -> f64 {
    let lin = a / (kp * kp);
    if err <= lin {
        kp * err
    } else {
        (2.0 * a * (err - 0.5 * lin)).sqrt()
    }
}
