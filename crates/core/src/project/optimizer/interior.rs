//! Primal-dual interior-point solution of the convex, separable subproblem
//! of one MMA step:
//!
//! ```text
//! min  phi_0(x) + sum_i (c y_i + y_i^2 / 2)
//! s.t. phi_i(x) - y_i <= 0,  y >= 0,  alpha <= x <= beta
//! phi_i(x) = sum_j p_ij / (U_j - x_j) + q_ij / (x_j - L_j) + a_ij x_j - b_i
//! ```
//!
//! Method: S. J. Wright, Primal-Dual Interior-Point Methods, SIAM 1997;
//! for MMA: K. Svanberg, Structural Optimization 24 (2002), written from the
//! equations. It replaces the dual Newton method of the copied MMA, which
//! does not converge when many linear rows hold with equality (the taper
//! rules of the spar caps): its step violated its own linear model.

use super::mma::cholesky_solve;

/// First and last barrier parameter [objective units]. The last one bounds
/// the error of the objective to about this times the number of
/// constraints.
const BARRIER_START: f64 = 1.0;
const BARRIER_END: f64 = 1.0e-9;
/// Reduction of the barrier parameter per stage [-].
const BARRIER_REDUCTION: f64 = 0.1;
/// Newton steps per stage [-].
const MAX_NEWTON: usize = 60;
/// Part of the way to the nearest bound one step may go [-].
const TO_BOUNDARY: f64 = 0.99;
/// Variables with less room between their step bounds stay where they are.
const MIN_ROOM: f64 = 1.0e-9;

/// The subproblem; index 0 of `p`, `q` is the objective, the linear terms
/// `a` and the constants `b` belong to the constraints.
pub(super) struct Subproblem<'a> {
    pub p: &'a [Vec<f64>],
    pub q: &'a [Vec<f64>],
    pub a: &'a [Vec<f64>],
    pub b: &'a [f64],
    pub low: &'a [f64],
    pub upp: &'a [f64],
    pub alpha: &'a [f64],
    pub beta: &'a [f64],
    /// Price of the elastic variables.
    pub c: f64,
}

/// Iterate: design, elastic variables, slacks and the multipliers of the
/// constraints, of y >= 0 and of the step bounds.
#[derive(Clone)]
struct Point {
    x: Vec<f64>,
    y: Vec<f64>,
    s: Vec<f64>,
    lam: Vec<f64>,
    nu: Vec<f64>,
    xi: Vec<f64>,
    eta: Vec<f64>,
}

/// Values and derivatives at a design.
struct Local {
    /// Gradient of the objective, constraints and their Jacobian.
    gradient: Vec<f64>,
    g: Vec<f64>,
    jacobian: Vec<Vec<f64>>,
}

impl Subproblem<'_> {
    fn local(&self, x: &[f64]) -> Local {
        let n = x.len();
        let up: Vec<f64> = (0..n).map(|j| 1.0 / (self.upp[j] - x[j])).collect();
        let lo: Vec<f64> = (0..n).map(|j| 1.0 / (x[j] - self.low[j])).collect();
        let slope =
            |i: usize, j: usize| self.p[i][j] * up[j] * up[j] - self.q[i][j] * lo[j] * lo[j];
        let m = self.b.len();
        Local {
            gradient: (0..n).map(|j| slope(0, j)).collect(),
            g: (0..m)
                .map(|i| {
                    let terms = (0..n).map(|j| {
                        self.p[i + 1][j] * up[j] + self.q[i + 1][j] * lo[j] + self.a[i][j] * x[j]
                    });
                    terms.sum::<f64>() - self.b[i]
                })
                .collect(),
            jacobian: (0..m)
                .map(|i| (0..n).map(|j| slope(i + 1, j) + self.a[i][j]).collect())
                .collect(),
        }
    }

    /// Diagonal second derivative of the Lagrangian.
    fn curvature(&self, x: &[f64], lam: &[f64], j: usize) -> f64 {
        let (mut p, mut q) = (self.p[0][j], self.q[0][j]);
        for (i, l) in lam.iter().enumerate() {
            p += l * self.p[i + 1][j];
            q += l * self.q[i + 1][j];
        }
        2.0 * p / (self.upp[j] - x[j]).powi(3) + 2.0 * q / (x[j] - self.low[j]).powi(3)
    }

    /// Largest residual of the optimality conditions with barrier `mu`.
    fn residual(&self, z: &Point, free: &[usize], mu: f64) -> f64 {
        let at = self.local(&z.x);
        let mut worst: f64 = 0.0;
        for &j in free {
            let pull: f64 = (0..z.lam.len()).map(|i| z.lam[i] * at.jacobian[i][j]).sum();
            let stationary = at.gradient[j] + pull - z.xi[j] + z.eta[j];
            worst = worst
                .max(stationary.abs())
                .max((z.xi[j] * (z.x[j] - self.alpha[j]) - mu).abs())
                .max((z.eta[j] * (self.beta[j] - z.x[j]) - mu).abs());
        }
        for i in 0..z.lam.len() {
            worst = worst
                .max((self.c + z.y[i] - z.lam[i] - z.nu[i]).abs())
                .max((at.g[i] - z.y[i] + z.s[i]).abs())
                .max((z.lam[i] * z.s[i] - mu).abs())
                .max((z.nu[i] * z.y[i] - mu).abs());
        }
        worst
    }

    /// Newton direction of the perturbed optimality conditions, reduced to
    /// the design variables.
    fn direction(&self, z: &Point, free: &[usize], mu: f64) -> Option<Point> {
        let (n, m) = (z.x.len(), z.lam.len());
        let at = self.local(&z.x);
        let ry: Vec<f64> = (0..m)
            .map(|i| self.c + z.y[i] - z.lam[i] - mu / z.y[i])
            .collect();
        let dy: Vec<f64> = (0..m).map(|i| 1.0 + z.nu[i] / z.y[i]).collect();
        let weight: Vec<f64> = (0..m)
            .map(|i| 1.0 / (1.0 / dy[i] + z.s[i] / z.lam[i]))
            .collect();
        let rest: Vec<f64> = (0..m)
            .map(|i| at.g[i] - z.y[i] + ry[i] / dy[i] + mu / z.lam[i])
            .collect();
        let mut matrix = vec![vec![0.0; free.len()]; free.len()];
        let mut rhs = vec![0.0; free.len()];
        for (k, &j) in free.iter().enumerate() {
            let (down, up) = (z.x[j] - self.alpha[j], self.beta[j] - z.x[j]);
            let mut r = at.gradient[j] - mu / down + mu / up;
            for i in 0..m {
                r += at.jacobian[i][j] * (z.lam[i] + weight[i] * rest[i]);
            }
            rhs[k] = -r;
            for (l, &h) in free.iter().enumerate().take(k + 1) {
                let value: f64 = (0..m)
                    .map(|i| at.jacobian[i][j] * weight[i] * at.jacobian[i][h])
                    .sum();
                matrix[k][l] = value;
                matrix[l][k] = value;
            }
            matrix[k][k] += self.curvature(&z.x, &z.lam, j) + z.xi[j] / down + z.eta[j] / up;
        }
        let step = cholesky_solve(&matrix, &rhs)?;
        let mut d = Point {
            x: vec![0.0; n],
            y: vec![0.0; m],
            s: vec![0.0; m],
            lam: vec![0.0; m],
            nu: vec![0.0; m],
            xi: vec![0.0; n],
            eta: vec![0.0; n],
        };
        for (k, &j) in free.iter().enumerate() {
            d.x[j] = step[k];
            let (down, up) = (z.x[j] - self.alpha[j], self.beta[j] - z.x[j]);
            d.xi[j] = (mu - z.xi[j] * step[k]) / down - z.xi[j];
            d.eta[j] = (mu + z.eta[j] * step[k]) / up - z.eta[j];
        }
        for i in 0..m {
            let along: f64 = free.iter().map(|&j| at.jacobian[i][j] * d.x[j]).sum();
            d.lam[i] = weight[i] * (along + rest[i]);
            d.y[i] = (d.lam[i] - ry[i]) / dy[i];
            d.s[i] = (mu - z.s[i] * d.lam[i]) / z.lam[i] - z.s[i];
            d.nu[i] = (mu - z.nu[i] * d.y[i]) / z.y[i] - z.nu[i];
        }
        Some(d)
    }

    /// The minimizer x.
    pub(super) fn solve(&self) -> Vec<f64> {
        let (n, m) = (self.alpha.len(), self.b.len());
        let free: Vec<usize> = (0..n)
            .filter(|&j| self.beta[j] - self.alpha[j] > MIN_ROOM)
            .collect();
        let x: Vec<f64> = (0..n)
            .map(|j| 0.5 * (self.alpha[j] + self.beta[j]))
            .collect();
        let bound =
            |j: usize| (1.0 / (0.5 * (self.beta[j] - self.alpha[j])).max(MIN_ROOM)).max(1.0);
        let mut z = Point {
            xi: (0..n).map(bound).collect(),
            eta: (0..n).map(bound).collect(),
            x,
            y: vec![1.0; m],
            s: vec![1.0; m],
            lam: vec![1.0; m],
            nu: vec![(0.5 * self.c).max(1.0); m],
        };
        let mut mu = BARRIER_START;
        while mu > BARRIER_END {
            let mut residual = self.residual(&z, &free, mu);
            for _ in 0..MAX_NEWTON {
                if residual < 0.9 * mu {
                    break;
                }
                let Some(d) = self.direction(&z, &free, mu) else {
                    return z.x;
                };
                let mut t = self.longest(&z, &d, &free);
                let mut accepted = false;
                for _ in 0..50 {
                    let next = moved(&z, &d, t);
                    let r = self.residual(&next, &free, mu);
                    if r < residual {
                        (z, residual, accepted) = (next, r, true);
                        break;
                    }
                    t *= 0.5;
                }
                if !accepted {
                    break;
                }
            }
            mu *= BARRIER_REDUCTION;
        }
        z.x
    }

    /// Longest step (at most 1) that keeps every bounded quantity positive.
    fn longest(&self, z: &Point, d: &Point, free: &[usize]) -> f64 {
        let mut t: f64 = 1.0;
        let mut limit = |value: f64, change: f64| {
            if change < 0.0 {
                t = t.min(-TO_BOUNDARY * value / change);
            }
        };
        for &j in free {
            limit(z.x[j] - self.alpha[j], d.x[j]);
            limit(self.beta[j] - z.x[j], -d.x[j]);
            limit(z.xi[j], d.xi[j]);
            limit(z.eta[j], d.eta[j]);
        }
        for i in 0..z.lam.len() {
            limit(z.y[i], d.y[i]);
            limit(z.s[i], d.s[i]);
            limit(z.lam[i], d.lam[i]);
            limit(z.nu[i], d.nu[i]);
        }
        t
    }
}

fn moved(z: &Point, d: &Point, t: f64) -> Point {
    let add = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(a, b)| a + t * b).collect();
    Point {
        x: add(&z.x, &d.x),
        y: add(&z.y, &d.y),
        s: add(&z.s, &d.s),
        lam: add(&z.lam, &d.lam),
        nu: add(&z.nu, &d.nu),
        xi: add(&z.xi, &d.xi),
        eta: add(&z.eta, &d.eta),
    }
}

#[cfg(test)]
mod tests {
    use super::super::step::{self, StepInput};
    use crate::project::model::SubproblemMethod;

    /// Twenty stations of a taper, all equal, every rule "not thicker
    /// outboard" holding with equality, and a strength constraint on their
    /// sum: the step goes to the lightest design of the linear model. The
    /// dual method stood still here.
    #[test]
    fn step_with_every_taper_rule_active_reaches_the_bound() {
        const N: usize = 20;
        let row = |i: usize| {
            let mut a = vec![0.0; N];
            (a[i], a[i + 1]) = (1.0, -1.0);
            (a, 0.0)
        };
        let rows: Vec<_> = (0..N - 1).map(row).collect();
        // g = 0.4 + 0.02 sum (x - 3) >= 0: the sum may drop from 60 to 40
        let mut method = step::method(SubproblemMethod::InteriorPoint, Default::default());
        let mut next = vec![3.0; N];
        for _ in 0..6 {
            let g = 0.4 + 0.02 * next.iter().map(|x| x - 3.0).sum::<f64>();
            next = method.step(&StepInput {
                x: &next,
                lower: &[1.0; N],
                upper: &[20.0; N],
                move_limit: &[1.5; N],
                objective_gradient: &[0.1; N],
                responses: &[(g, vec![0.02; N])],
                linear_rows: &rows,
                penalty: 1000.0,
            });
        }
        let sum: f64 = next.iter().sum();
        assert!((sum - 40.0).abs() < 0.01, "{next:?}");
        assert!(next.windows(2).all(|w| w[0] >= w[1] - 1.0e-6), "{next:?}");
    }
}
