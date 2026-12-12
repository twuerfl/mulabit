//! cores -- numerical kernels of the aero part: Multhopp lifting line with
//! sweep correction, chord interpolation and quadratic circulation
//! interpolation. Section loads are integrated in
//! [`crate::aero::wing_loads::strip`]; laminate homogenisation and section
//! properties live in [`crate::section`].
//! Status: [V] verified, [R] reconstructed.
//!
//! The wing state (geometry + Multhopp parameters) lives in [`Wing`].
//! Indices are 0-based.

use crate::consts::{DEG_TO_RAD, MULTHOPP_M, PI};
use crate::section::station_input::Planform;

/// Maximum number of tabulated points (y, value pairs) of a planform or
/// centre-of-gravity line table (UMR/LADA sets hold `2 *` this many words).
/// Array size of the original (60 pairs = 120 words per set); words beyond
/// it are not read. Raising it only allows longer tables, it does not
/// change results of decks within the limit.
pub const MAX_TABLE_POINTS: usize = 60;

/// Wing / Multhopp state.
/// Filled exclusively from the cards (UMR: planform + half span; MLTH: lift
/// slope, neutral point, sweep).
#[derive(Clone, Debug, Default)]
pub struct Wing {
    /// [V] half span b/2 [m]
    pub half_span_m: f64,
    /// lift slope dca/dalpha [1/rad] of the unswept profile (MLTH: 2 * word 1)
    pub lift_slope_per_rad: f64,
    /// sweep angle [deg] (MLTH set 2, column 21; 0 = unswept). Acts on the
    /// local lift slope via [`Wing::lift_slope_at`].
    pub sweep_deg: f64,
    /// profile neutral point xi_NP [fraction of chord]: MLTH word 2, without
    /// that word `ModelParams::neutral_point_chord_fraction` (every MLTH card sets it anew)
    pub neutral_point_chord_frac: f64,
    /// planform (UMR sets 1/2 incl. tip ellipse), the same function as in the
    /// cross-section part
    pub planform: Planform,
}

impl Wing {
    /// Chord c(y) [m] at span station y [m] [V]: the planform function (pair
    /// interpolation + tip ellipse). Used in the Multhopp matrix (chord at
    /// the Multhopp stations) and in the strip interpolation.
    pub fn chord_at(&self, y: f64) -> f64 {
        self.planform.chord_at(y).0
    }

    /// Local lift slope dca/dalpha [1/rad] at station eta = |y|/b2 including
    /// the sweep correction ([`sweep_slope`]); unswept = `lift_slope_per_rad`.
    pub fn lift_slope_at(&self, eta: f64) -> f64 {
        if self.sweep_deg == 0.0 {
            self.lift_slope_per_rad
        } else {
            sweep_slope(self.lift_slope_per_rad, self.sweep_deg, eta)
        }
    }

    /// kappa_n = a0(eta) c(y) / (2B) at station y (Multhopp diagonal), with
    /// B = 2 b2 the full span.
    pub fn kappa_at(&self, y: f64) -> f64 {
        let y = y.abs();
        self.lift_slope_at(y / self.half_span_m) * self.chord_at(y) / (4.0 * self.half_span_m)
    }

    /// Multhopp lifting-line solution for an arbitrary alpha distribution
    /// [V].
    ///
    /// M = 31, theta_n = n pi/32; b_nn = (M+1)/(4 sin theta_n), b_nv for
    /// (n-v) odd; kappa_n = a0 c_n/(2B), a0 = dca/dalpha (with sweep
    /// correction):
    ///
    /// ```text
    /// [1/kappa_n + b_nn] gamma_n - SUM_v b_nv gamma_v = alpha_n
    /// ```
    ///
    /// `alpha_rad` [rad] per station n = 1..31; returns the dimensionless
    /// circulation gamma at all 31 stations.
    pub fn solve_lifting_line(&self, alpha_rad: &[f64; 31]) -> [f64; 31] {
        const M: usize = MULTHOPP_M;
        const MP1: usize = MULTHOPP_M + 1;
        let mut theta = [0.0f64; M];
        let mut cos_theta = [0.0f64; M];
        let mut sin_theta = [0.0f64; M];
        let mut kappa = [0.0f64; M];
        let mut matrix = [0.0f64; M * M];
        let mut gamma = [0.0f64; M];
        let half_span = self.half_span_m;
        let span = 2.0 * half_span; // full span B
        for i in 0..M {
            theta[i] = ((i + 1) as f64) * PI / (MP1 as f64);
            cos_theta[i] = theta[i].cos();
            sin_theta[i] = theta[i].sin();
            // diagonal term with the swept local lift slope
            kappa[i] = self.lift_slope_at(cos_theta[i].abs())
                * self.chord_at(cos_theta[i].abs() * half_span)
                / (2.0 * span);
        }
        for i in 0..M {
            for j in 0..M {
                matrix[i * M + j] = if i == j {
                    1.0 / kappa[i] + (MP1 as f64) / (4.0 * sin_theta[i])
                } else if (i as isize - j as isize) % 2 != 0 {
                    let cos_diff = cos_theta[i] - cos_theta[j];
                    -(sin_theta[j] / ((MP1 as f64) * (cos_diff * cos_diff)))
                } else {
                    0.0
                };
            }
            gamma[i] = alpha_rad[i];
        }
        gauss(&mut matrix, &mut gamma, M, M);
        gamma
    }
}

/// Coefficients 1/3 and 1/5 of the series k(phi) = 1 + phi^2/3 + phi^4/5 in
/// the sweep correction of the lift slope [-]. Method constants of the
/// original's sweep correction (the
/// original stores them in single precision, the port uses the exact
/// fractions). Not tuning values: they define the Kuechemann-type
/// approximation, a change alters every swept-wing result.
pub const SWEEP_SERIES: [f64; 2] = [1.0 / 3.0, 0.2];

/// Sweep correction of the lift slope (called per Multhopp station
/// n = 1..16, only for a non-zero sweep angle). Kuechemann-type centre
/// effect:
///
/// ```text
/// phi = sweep angle [rad],  k = 1 + phi^2/3 + phi^4/5
/// t   = 2 pi eta k,         lambda = sqrt(1 + t^2) - t
/// n   = 1/2 - lambda phi/pi
/// a0(eta) = a0 cos(phi) 2n / sin(pi n)
/// ```
///
/// with eta = cos theta_n = |y|/b2 (relative to the span, not the chord). At
/// the root n = 1/2 - phi/pi (Kuechemann), outboard n -> 1/2,
/// a0 -> a0 cos phi. The original works with c = a0/2; the factor is the same.
pub fn sweep_slope(a0: f64, sweep_deg: f64, eta: f64) -> f64 {
    let phi = sweep_deg * DEG_TO_RAD;
    let p2 = phi * phi;
    let k = (p2 * SWEEP_SERIES[1] + SWEEP_SERIES[0]) * p2 + 1.0;
    let t = k * eta * PI * 2.0;
    let lambda = (t * t + 1.0).sqrt() - t;
    let n = 0.5 - lambda * phi / PI;
    a0 * phi.cos() * n * 2.0 / (n * PI).sin()
}

/// Gaussian elimination with partial pivoting: solves M x = b in place (x is
/// returned in `rhs`). Helper of the Multhopp solver. `matrix` row-major:
/// M(i,j) = matrix[i*row_stride + j] (0-based).
pub(crate) fn gauss(matrix: &mut [f64], rhs: &mut [f64], n: usize, row_stride: usize) {
    let ix = |i: usize, j: usize| i * row_stride + j;
    for k in 0..n.saturating_sub(1) {
        let mut pivot_abs = matrix[ix(k, k)].abs();
        let mut pivot_row = k;
        for i in k + 1..n {
            if matrix[ix(i, k)].abs() > pivot_abs {
                pivot_abs = matrix[ix(i, k)].abs();
                pivot_row = i;
            }
        }
        if pivot_row != k {
            for j in k..n {
                matrix.swap(ix(k, j), ix(pivot_row, j));
            }
            rhs.swap(k, pivot_row);
        }
        for i in k + 1..n {
            let factor = matrix[ix(i, k)] / matrix[ix(k, k)];
            for j in k..n {
                matrix[ix(i, j)] = matrix[ix(i, j)] - factor * matrix[ix(k, j)];
            }
            rhs[i] = rhs[i] - factor * rhs[k];
        }
    }
    for i in (0..n).rev() {
        let mut sum = rhs[i];
        for j in i + 1..n {
            sum = sum - matrix[ix(i, j)] * rhs[j];
        }
        rhs[i] = sum / matrix[ix(i, i)];
    }
}

/// QUADRATIC (3-point parabola) interpolation of the circulation over the
/// theta index fi = theta*32/pi (exact rebuild of the
/// original's routine):
///
/// ```text
/// out = t[i] + 0.5*frac*((t[i+1]+t[i-1]-2t[i])*frac + (t[i+1]-t[i-1]))
/// ```
///
/// with i = int(fi) clamped to [1,15], frac = fi-i, t = `circulation`,
/// where `circulation[k+1]` = gamma at Multhopp index k.
pub fn interpolate_circulation(theta: f64, circulation: &[f64; 17]) -> f64 {
    let fi = theta * ((MULTHOPP_M + 1) as f64) / PI;
    let mut i = fi as i64; // truncation as in the original
    if i < 1 {
        i = 1;
    }
    if i > 15 {
        i = 15;
    }
    let frac = fi - (i as f64);
    let iu = i as usize;
    let ta = circulation[iu - 1]; // t(i-1)
    let tb = circulation[iu]; // t(i)
    let tc = circulation[iu + 1]; // t(i+1)
    tb + 0.5 * frac * ((tc + ta - 2.0 * tb) * frac + (tc - ta))
}
