//! Normal angles of a profile contour from the points alone (PROF format 2),
//! line by line after the original program.
//!
//! The angle of a point is the angle of the contour normal as in the format
//! 3 cards: `atan2(dx, -dy)` of the chord. For every inner point i a slope
//! parameter w_i = tan(angle between tangent and chord i-1 -> i) is
//! determined:
//! 1. start value from the kink angle psi_i between the neighbouring chords,
//!    shared in proportion to the chord lengths:
//!    w_i = tan(-psi_i L_{i-1} / (L_{i-1} + L_i)).
//! 2. Newton-like iteration on curvature continuity of the circular-arc
//!    approximation (at most [`MAX_PASSES`] passes, stop at
//!    max |correction| <= `sec_prof_angle_tol`). End conditions: the left
//!    neighbour value of the first inner point is w_2/2, the right one of
//!    the last inner point half the rotated value.
//! 3. angle = chord normal - atan(w_i); end points from w_2/2 or the rotated
//!    value of the last inner point respectively.

use crate::params::NumParams;

/// Maximum number of iteration passes [-] (the pass counter is incremented
/// before every pass; the loop stops once it reaches 16). Value of the
/// original program; the
/// iteration normally converges to `sec_prof_angle_tol` well before. Fewer
/// passes -> unconverged angles on strongly curved noses; more -> only
/// slower on non-converging input.
pub const MAX_PASSES: usize = 16;
/// Coefficient [-] of the squared slope terms in the Newton denominator
/// (3 w^2 - w w_n + 1, derivative of the w (w^2 + 1) curvature term);
/// constant 3 of the original program. Method constant, not a tuning value.
const SLOPE_COEF: f64 = 3.0;

/// Normal angles [rad] of the points 1..n (index 0 unused) from x[1..n],
/// y[1..n] (any length unit, e.g. % of the chord).
pub fn normal_angles(x: &[f64], y: &[f64], n: usize, num: &NumParams) -> Vec<f64> {
    // slope parameters w_i, finally overwritten with the angles
    let mut w = vec![0.0f64; n + 1];
    if n < 2 {
        return w;
    }
    // chords j = 1..n-1 (point j -> j+1): length L; kink at point j (j >= 2):
    // C = d_{j-1} . d_j, S = d_{j-1} x d_j
    let mut chord_len = vec![0.0f64; n + 1];
    let mut kink_cos = vec![0.0f64; n + 1];
    let mut kink_sin = vec![0.0f64; n + 1];
    let (mut prev_len, mut prev_dx, mut prev_dy) = (0.0f64, 0.0f64, 0.0f64);
    for i in 2..=n {
        let j = i - 1;
        let dx = x[i] - x[j];
        let dy = y[i] - y[j];
        let len = (dx * dx + dy * dy).sqrt();
        chord_len[j] = len;
        if j != 1 {
            kink_cos[j] = prev_dx * dx + prev_dy * dy;
            kink_sin[j] = prev_dx * dy - prev_dy * dx;
            let phi = -((prev_len / (prev_len + len)) * kink_sin[j].atan2(kink_cos[j]));
            w[j] = phi.sin() / phi.cos();
        }
        prev_len = len;
        prev_dx = dx;
        prev_dy = dy;
    }
    // iteration
    w[n] = 0.0;
    let mut w_left: f64; // rotated value of the left neighbour
    let mut pass = 0usize;
    loop {
        pass += 1;
        let mut max_correction = 0.0f64;
        let mut len_left = chord_len[1];
        let mut wi = if n >= 3 { w[2] } else { 0.0 };
        w_left = wi * 0.5;
        for i in 2..n {
            let (ci, si) = (kink_cos[i], kink_sin[i]);
            // slope right of point i relative to the chord i -> i+1
            let slope_right = (ci * wi + si) / (si * wi - ci);
            let len_right = chord_len[i];
            let w_right = if i == n - 1 {
                slope_right * 0.5
            } else {
                w[i + 1]
            };
            let wi_sq = wi * wi;
            let slope_right_sq = slope_right * slope_right;
            let numerator = (slope_right * 2.0 - w_right) * (slope_right_sq + 1.0) * len_left
                - (wi * 2.0 - w_left) * (wi_sq + 1.0) * len_right;
            let mut denominator = len_right + len_left;
            if wi_sq + slope_right_sq >= num.profile_angle_switch {
                denominator = ((slope_right_sq * SLOPE_COEF - slope_right * w_right + 1.0)
                    * (ci - slope_right * si)
                    * len_left)
                    / (ci - wi * si)
                    + (wi_sq * SLOPE_COEF - wi * w_left + 1.0) * len_right;
            }
            let correction = numerator * 0.5 / denominator;
            max_correction = max_correction.max(correction.abs());
            wi += correction;
            w[i] = wi;
            len_left = len_right;
            w_left = (ci * wi + si) / (si * wi - ci);
            wi = w_right;
        }
        if !(max_correction > num.profile_angle_tolerance && pass < MAX_PASSES) {
            break;
        }
    }
    // angles
    let mut chord_normal = 0.0f64;
    for i in 2..=n {
        let dx = x[i] - x[i - 1];
        let dy = y[i] - y[i - 1];
        chord_normal = dx.atan2(-dy);
        if i == 2 {
            w[1] = (w[2] * 0.5).atan() + chord_normal;
        }
        w[i] = chord_normal - w[i].atan();
    }
    w[n] = chord_normal - (w_left * 0.5).atan();
    w
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Tolerance [-] of |sin(angle error)| on a 41-point circle: the
    /// circular-arc scheme is exact for a circle only up to the iteration
    /// stop `sec_prof_angle_tol` and the end conditions, so 1e-4 rad is
    /// loose enough for that and tight enough to catch a wrong sign or a
    /// half-chord offset (~0.08 rad).
    const CIRCLE_ANGLE_TOL: f64 = 1e-4;

    /// Circle (radius 1, counter-clockwise from (1,0)): the normal angles of
    /// the inner points must hit the radial direction.
    #[test]
    fn circle_normals() {
        let point_count = 41;
        let mut x = vec![0.0; point_count + 1];
        let mut y = vec![0.0; point_count + 1];
        for i in 1..=point_count {
            let angle = 2.0 * std::f64::consts::PI * (i - 1) as f64 / (point_count - 1) as f64;
            x[i] = angle.cos();
            y[i] = angle.sin();
        }
        let angles = normal_angles(&x, &y, point_count, &NumParams::default());
        // ends: boundary condition w_2/2 or half value -> only the interior
        for i in 10..point_count - 9 {
            // counter-clockwise contour: atan2(dx, -dy) = outward direction
            let angle = 2.0 * std::f64::consts::PI * (i - 1) as f64 / (point_count - 1) as f64;
            let error = (angles[i] - angle).sin().abs();
            assert!(
                error < CIRCLE_ANGLE_TOL,
                "point {i}: {} vs {angle}",
                angles[i]
            );
        }
    }
}
