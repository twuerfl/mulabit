// SPDX-License-Identifier: MIT OR Apache-2.0
// Copied from rust-fea (https://github.com/twuerfl/rust-fea, private), file
// crates/fea-opt/src/mma.rs at commit bf49d5aa98bd001afb49e71531eab4009ae1b53e, unchanged
// except this provenance note, the doc paths below and the option `interior_point` (the
// subproblem solved by `interior.rs` of MULABIT). Copied instead of a git dependency:
// the fea-opt crate pulls in the Nastran bulk-data stack (fea-core, fea-bulk, fea-cards,
// fea-bulk-derive, fea-model, fea-linalg; about 50 000 lines, proc macros, `inventory`),
// while this file needs only serde. Fixes belong into rust-fea first.
//! The method of moving asymptotes (MMA) and its globally convergent variant (GCMMA), written from
//! the publications (rust-fea `docs/repo/DEPENDENCIES.md`, "Optimizer"):
//!
//! * K. Svanberg, The method of moving asymptotes - a new method for structural optimization,
//!   Int. J. Numer. Meth. Engng 24 (1987) 359-373,
//! * K. Svanberg, A class of globally convergent optimization methods based on conservative convex
//!   separable approximations, SIAM J. Optim. 12 (2002) 555-573.
//!
//! The problem is `min f0(x)` s.t. `f_i(x) <= 0`, `xmin <= x <= xmax`. Every step replaces the
//! functions by `f~_i(x) = r_i + sum_j p_ij / (U_j - x_j) + q_ij / (x_j - L_j)` (convex, separable,
//! `L_j < x_j < U_j`) and solves the subproblem with elastic variables `y_i >= 0`
//! (`min f~_0 + sum c y + y^2 / 2`, `f~_i - y_i <= 0`) through its dual: for multipliers
//! `lambda >= 0` the primal minimizer is explicit per variable, and the concave dual function is
//! maximized by a projected Newton method on the `m x m` Hessian (cost `O(n m + m^3)` per
//! iteration).
//!
//! Exact linear constraints `a_k . x <= d_k` ([`LinearRows`], the property move limits and side
//! limits of the design task) enter the subproblem as they are, not approximated: they get their own
//! multipliers `mu_k` in the dual (elastic like the others). The primal minimizer of a variable
//! that a row touches is then no longer explicit; it is the root of the monotone derivative
//! `P/(U - x)^2 - Q/(x - L)^2 + sum_k mu_k a_kj` in the step bounds (safeguarded Newton). Without
//! rows the method is the one above, operation for operation.
//!
//! The step is a function of the data of the cycle and of the serializable [`MmaState`]; nothing
//! depends on time, thread count or hash order, so a restart from the state reproduces the run
//! bit for bit.

// the kernels mirror the formulas of the publications (index notation)
#![allow(clippy::needless_range_loop)]

use super::interior::Subproblem;
use serde::{Deserialize, Serialize};

/// Function values and gradients at a design (`f[0]` objective, `f[1..]` constraints).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Eval {
    pub x: Vec<f64>,
    pub f: Vec<f64>,
    /// `df[i][j] = d f_i / d x_j`.
    pub df: Vec<Vec<f64>>,
}

/// Exact linear constraints `a[k] . x <= b[k]` of the subproblem (rows over the variables of
/// [`Eval::x`]); empty: none.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct LinearRows {
    pub a: Vec<Vec<f64>>,
    pub b: Vec<f64>,
}

impl LinearRows {
    pub fn is_empty(&self) -> bool {
        self.b.is_empty()
    }

    /// Add the row `a . x <= b`.
    pub fn push(&mut self, a: Vec<f64>, b: f64) {
        self.a.push(a);
        self.b.push(b);
    }
}

/// Settings of the method (fractions of the variable range where not noted).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MmaOptions {
    /// Penalty `c_i` of the elastic variables.
    pub c: f64,
    /// Initial asymptote distance (fraction of the range).
    pub asyinit: f64,
    pub asyincr: f64,
    pub asydecr: f64,
    /// Distance of the step bounds from the asymptotes.
    pub albefa: f64,
    /// Regularization of the approximation (`MMA`; GCMMA uses `rho_i`).
    pub raa0: f64,
    /// `true`: GCMMA (conservative approximations, inner iterations).
    pub conservative: bool,
    /// `true`: the subproblem is solved by the interior-point method of
    /// MULABIT ([`super::interior`]) instead of the dual Newton method.
    #[serde(default)]
    pub interior_point: bool,
}

impl Default for MmaOptions {
    fn default() -> Self {
        MmaOptions {
            c: 1000.0,
            asyinit: 0.5,
            asyincr: 1.2,
            asydecr: 0.7,
            albefa: 0.1,
            raa0: 1.0e-5,
            conservative: false,
            interior_point: false,
        }
    }
}

/// Everything the method remembers between the cycles.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct MmaState {
    /// Outer iterations done (a step from a new outer point counts one).
    pub iter: usize,
    pub xold1: Vec<f64>,
    pub xold2: Vec<f64>,
    pub low: Vec<f64>,
    pub upp: Vec<f64>,
    /// GCMMA: the outer iterate whose approximation is being made conservative.
    pub outer: Option<Outer>,
    /// Inner iterations of the current outer iteration.
    pub inner: usize,
}

/// The outer point of a GCMMA iteration with its approximation parameters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Outer {
    pub eval: Eval,
    pub rho: Vec<f64>,
    pub low: Vec<f64>,
    pub upp: Vec<f64>,
    pub alpha: Vec<f64>,
    pub beta: Vec<f64>,
    /// The candidate of the last subproblem (what the next evaluation is of).
    pub xhat: Vec<f64>,
    /// Effective ranges of the variables (see `effective_range`); empty: from the bounds.
    #[serde(default)]
    pub range: Vec<f64>,
    /// The exact linear rows of the outer iteration.
    #[serde(default)]
    pub lin: LinearRows,
}

/// A bound range more than this many variable scales wide counts as unbounded.
const UNBOUNDED_SCALES: f64 = 1.0e4;
/// Effective range of an unbounded variable, in variable scales.
const EFFECTIVE_SCALES: f64 = 1.0;

/// The range that sets asymptote distances and the regularisation of one variable. For bounds that
/// are nearly absent (range far beyond the variable's scale `max(|x|, move limit)`) the true range
/// would put the asymptotes so far away that the approximation turns linear and the iteration
/// oscillates; an effective range of a few scales is used instead. Bounded variables keep their range.
fn effective_range(x: f64, xmin: f64, xmax: f64, step: f64) -> f64 {
    let r = (xmax - xmin).max(1e-300);
    let scale = x.abs().max(step.abs()).max(1e-12);
    if r > UNBOUNDED_SCALES * scale {
        EFFECTIVE_SCALES * scale
    } else {
        r
    }
}

/// Maximum inner iterations of GCMMA before the candidate is taken as it is.
const MAX_INNER: usize = 15;

/// The coefficients of the approximation of function `i` around `eval.x`.
fn coefficients(
    df: &[f64],
    x: &[f64],
    low: &[f64],
    upp: &[f64],
    range: &[f64],
    rho: f64,
) -> (Vec<f64>, Vec<f64>) {
    let n = x.len();
    let (mut p, mut q) = (vec![0.0; n], vec![0.0; n]);
    for j in 0..n {
        let (pos, neg) = (df[j].max(0.0), (-df[j]).max(0.0));
        let reg = rho / range[j];
        p[j] = (upp[j] - x[j]).powi(2) * (1.001 * pos + 0.001 * neg + reg);
        q[j] = (x[j] - low[j]).powi(2) * (0.001 * pos + 1.001 * neg + reg);
    }
    (p, q)
}

/// Value of the separable part `sum p/(U - x) + q/(x - L)`.
fn separable(p: &[f64], q: &[f64], x: &[f64], low: &[f64], upp: &[f64]) -> f64 {
    (0..x.len())
        .map(|j| p[j] / (upp[j] - x[j]) + q[j] / (x[j] - low[j]))
        .sum()
}

struct Sub<'a> {
    /// `p[i][j]`, `q[i][j]` for `i = 0` (objective) and the constraints.
    p: &'a [Vec<f64>],
    q: &'a [Vec<f64>],
    b: &'a [f64],
    low: &'a [f64],
    upp: &'a [f64],
    alpha: &'a [f64],
    beta: &'a [f64],
    c: f64,
    /// The exact linear rows (multipliers after those of the approximated constraints).
    lin: &'a LinearRows,
}

impl Sub<'_> {
    /// Approximated constraints.
    fn m(&self) -> usize {
        self.p.len() - 1
    }

    /// All multipliers: the approximated constraints, then the linear rows.
    fn total(&self) -> usize {
        self.m() + self.lin.b.len()
    }

    /// `P_j`, `Q_j` of the Lagrangian for the multipliers `lam`.
    fn pq(&self, lam: &[f64], j: usize) -> (f64, f64) {
        let (mut pj, mut qj) = (self.p[0][j], self.q[0][j]);
        for (i, l) in lam[..self.m()].iter().enumerate() {
            pj += l * self.p[i + 1][j];
            qj += l * self.q[i + 1][j];
        }
        (pj, qj)
    }

    /// The linear term `sum_k mu_k a_kj` of the Lagrangian in variable `j`.
    fn shift(&self, lam: &[f64], j: usize) -> f64 {
        let mut s = 0.0;
        for (row, mu) in self.lin.a.iter().zip(&lam[self.m()..]) {
            s += mu * row[j];
        }
        s
    }

    /// Primal minimizer for the multipliers `lam`.
    fn primal(&self, lam: &[f64]) -> Vec<f64> {
        let n = self.low.len();
        (0..n)
            .map(|j| {
                let (pj, qj) = self.pq(lam, j);
                let (s, t) = (pj.max(1e-300).sqrt(), qj.max(1e-300).sqrt());
                let x = (self.low[j] * s + self.upp[j] * t) / (s + t);
                let x = x.clamp(self.alpha[j], self.beta[j]);
                let sh = if self.lin.is_empty() {
                    0.0
                } else {
                    self.shift(lam, j)
                };
                if sh == 0.0 {
                    x
                } else {
                    self.root(j, pj, qj, sh, x)
                }
            })
            .collect()
    }

    /// Minimizer of `P/(U - x) + Q/(x - L) + sh x` over `[alpha_j, beta_j]`: the root of the
    /// increasing derivative by Newton steps kept inside a shrinking bracket (bisection when a
    /// step leaves it); `x0` is the start.
    fn root(&self, j: usize, pj: f64, qj: f64, sh: f64, x0: f64) -> f64 {
        let (u, l) = (self.upp[j], self.low[j]);
        let dphi = |x: f64| pj / (u - x).powi(2) - qj / (x - l).powi(2) + sh;
        let (mut lo, mut hi) = (self.alpha[j], self.beta[j]);
        if dphi(lo) >= 0.0 {
            return lo;
        }
        if dphi(hi) <= 0.0 {
            return hi;
        }
        let tol = 1.0e-14 * (hi - lo);
        let mut x = x0.clamp(lo, hi);
        for _ in 0..200 {
            let f = dphi(x);
            if f == 0.0 {
                return x;
            }
            if f > 0.0 {
                hi = x;
            } else {
                lo = x;
            }
            let curv = 2.0 * pj / (u - x).powi(3) + 2.0 * qj / (x - l).powi(3);
            let mut xn = x - f / curv;
            if !(xn > lo && xn < hi) {
                xn = 0.5 * (lo + hi);
            }
            let done = (xn - x).abs() <= tol || hi - lo <= tol;
            x = xn;
            if done {
                break;
            }
        }
        x
    }

    fn y(&self, lam: &[f64]) -> Vec<f64> {
        lam.iter().map(|l| (l - self.c).max(0.0)).collect()
    }

    /// Dual function and its gradient.
    fn dual(&self, lam: &[f64]) -> (f64, Vec<f64>, Vec<f64>) {
        let x = self.primal(lam);
        let y = self.y(lam);
        let m = self.m();
        let mut w = separable(&self.p[0], &self.q[0], &x, self.low, self.upp);
        let mut g = vec![0.0; lam.len()];
        for i in 0..m {
            let s = separable(&self.p[i + 1], &self.q[i + 1], &x, self.low, self.upp);
            g[i] = s - self.b[i] - y[i];
            w += lam[i] * (s - self.b[i] - y[i]);
            w += self.c * y[i] + 0.5 * y[i] * y[i];
        }
        for (k, (row, d)) in self.lin.a.iter().zip(&self.lin.b).enumerate() {
            let i = m + k;
            let s: f64 = row.iter().zip(&x).map(|(a, x)| a * x).sum();
            g[i] = s - d - y[i];
            w += lam[i] * g[i];
            w += self.c * y[i] + 0.5 * y[i] * y[i];
        }
        (w, g, x)
    }

    /// Hessian of the dual function (symmetric, negative semidefinite).
    fn hessian(&self, lam: &[f64], x: &[f64]) -> Vec<Vec<f64>> {
        let (n, m, mt) = (self.low.len(), self.m(), self.total());
        // dx_j / dlam_k for the variables inside the step bounds
        let mut dx = vec![vec![0.0; mt]; n];
        let mut a = vec![vec![0.0; n]; mt];
        for j in 0..n {
            let (pj, qj) = self.pq(lam, j);
            let (s, t) = (pj.max(1e-300).sqrt(), qj.max(1e-300).sqrt());
            let free = x[j] > self.alpha[j] && x[j] < self.beta[j];
            let (u, l0) = (self.upp[j], self.low[j]);
            for i in 0..m {
                a[i][j] =
                    self.p[i + 1][j] / (u - x[j]).powi(2) - self.q[i + 1][j] / (x[j] - l0).powi(2);
            }
            for (k, row) in self.lin.a.iter().enumerate() {
                a[m + k][j] = row[j];
            }
            if !free {
                continue;
            }
            if self.lin.is_empty() {
                let den = (s + t) * (s + t);
                let dxdp = t * (l0 - u) / (2.0 * s * den);
                let dxdq = s * (u - l0) / (2.0 * t * den);
                for k in 0..m {
                    dx[j][k] = dxdp * self.p[k + 1][j] + dxdq * self.q[k + 1][j];
                }
            } else {
                // implicit derivative of the stationarity condition of variable j
                let curv = 2.0 * pj / (u - x[j]).powi(3) + 2.0 * qj / (x[j] - l0).powi(3);
                for k in 0..mt {
                    dx[j][k] = -a[k][j] / curv;
                }
            }
        }
        let m = mt;
        let mut h = vec![vec![0.0; m]; m];
        for i in 0..m {
            for k in 0..m {
                h[i][k] = (0..n).map(|j| a[i][j] * dx[j][k]).sum();
            }
        }
        for i in 0..m {
            for k in 0..i {
                let v = 0.5 * (h[i][k] + h[k][i]);
                h[i][k] = v;
                h[k][i] = v;
            }
            if lam[i] > self.c {
                h[i][i] -= 1.0;
            }
        }
        h
    }

    /// Maximize the dual function over `lam >= 0`: projected Newton with active set and line
    /// search. Returns the primal solution.
    fn solve(&self, lam0: Vec<f64>) -> (Vec<f64>, Vec<f64>) {
        let m = self.total();
        let mut lam = lam0;
        for _ in 0..200 {
            let (w, g, x) = self.dual(&lam);
            let free: Vec<usize> = (0..m).filter(|&i| lam[i] > 0.0 || g[i] > 0.0).collect();
            let gnorm = free.iter().map(|&i| g[i].abs()).fold(0.0, f64::max);
            if gnorm < 1.0e-10 {
                return (x, lam);
            }
            let h = self.hessian(&lam, &x);
            // (-H + mu I) d = g on the free set
            let mut mu = 1.0e-10
                * (1.0
                    + h.iter()
                        .map(|r| r.iter().map(|v| v.abs()).fold(0.0, f64::max))
                        .fold(0.0, f64::max));
            let d = loop {
                let a: Vec<Vec<f64>> = free
                    .iter()
                    .map(|&i| {
                        free.iter()
                            .map(|&k| -h[i][k] + if i == k { mu } else { 0.0 })
                            .collect()
                    })
                    .collect();
                let rhs: Vec<f64> = free.iter().map(|&i| g[i]).collect();
                if let Some(d) = cholesky_solve(&a, &rhs) {
                    break d;
                }
                mu *= 10.0;
                if mu > 1.0e12 {
                    break rhs.iter().map(|v| v / 1.0e12).collect();
                }
            };
            let mut t = 1.0;
            let mut moved = false;
            for _ in 0..40 {
                let mut cand = lam.clone();
                for (k, &i) in free.iter().enumerate() {
                    cand[i] = (lam[i] + t * d[k]).max(0.0);
                }
                let (wn, _, _) = self.dual(&cand);
                if wn >= w {
                    moved = wn > w || cand != lam;
                    lam = cand;
                    break;
                }
                t *= 0.5;
            }
            if !moved {
                // no improvement: a step along the gradient
                let mut t = 1.0 / (1.0 + gnorm);
                for _ in 0..40 {
                    let mut cand = lam.clone();
                    for &i in &free {
                        cand[i] = (lam[i] + t * g[i]).max(0.0);
                    }
                    let (wn, _, _) = self.dual(&cand);
                    if wn > w {
                        lam = cand;
                        moved = true;
                        break;
                    }
                    t *= 0.5;
                }
                if !moved {
                    return (x, lam);
                }
            }
        }
        let (_, _, x) = self.dual(&lam);
        (x, lam)
    }
}

/// Solve `A x = b` for a symmetric positive definite `A` (Cholesky); `None` if it is not.
pub(crate) fn cholesky_solve(a: &[Vec<f64>], b: &[f64]) -> Option<Vec<f64>> {
    let n = b.len();
    let mut l = vec![vec![0.0; n]; n];
    for i in 0..n {
        for j in 0..=i {
            let mut s = a[i][j];
            for k in 0..j {
                s -= l[i][k] * l[j][k];
            }
            if i == j {
                if s <= 0.0 || !s.is_finite() {
                    return None;
                }
                l[i][i] = s.sqrt();
            } else {
                l[i][j] = s / l[j][j];
            }
        }
    }
    let mut z = vec![0.0; n];
    for i in 0..n {
        let s: f64 = (0..i).map(|k| l[i][k] * z[k]).sum();
        z[i] = (b[i] - s) / l[i][i];
    }
    let mut x = vec![0.0; n];
    for i in (0..n).rev() {
        let s: f64 = (i + 1..n).map(|k| l[k][i] * x[k]).sum();
        x[i] = (z[i] - s) / l[i][i];
    }
    Some(x)
}

/// Asymptotes and step bounds around `x` for the outer iteration `iter` (1 based).
#[allow(clippy::too_many_arguments)]
fn asymptotes(
    st: &MmaState,
    x: &[f64],
    xmin: &[f64],
    xmax: &[f64],
    step: &[f64],
    range: &[f64],
    o: &MmaOptions,
) -> (Vec<f64>, Vec<f64>, Vec<f64>, Vec<f64>) {
    let n = x.len();
    let (mut low, mut upp) = (vec![0.0; n], vec![0.0; n]);
    for j in 0..n {
        let r = range[j];
        if st.iter < 2 || st.xold2.len() != n || st.low.len() != n {
            low[j] = x[j] - o.asyinit * r;
            upp[j] = x[j] + o.asyinit * r;
        } else {
            let z = (x[j] - st.xold1[j]) * (st.xold1[j] - st.xold2[j]);
            let gamma = if z < 0.0 {
                o.asydecr
            } else if z > 0.0 {
                o.asyincr
            } else {
                1.0
            };
            low[j] = x[j] - gamma * (st.xold1[j] - st.low[j]);
            upp[j] = x[j] + gamma * (st.upp[j] - st.xold1[j]);
            low[j] = low[j].clamp(x[j] - 10.0 * r, x[j] - 0.01 * r);
            upp[j] = upp[j].clamp(x[j] + 0.01 * r, x[j] + 10.0 * r);
        }
    }
    let alpha: Vec<f64> = (0..n)
        .map(|j| {
            xmin[j]
                .max(low[j] + o.albefa * (x[j] - low[j]))
                .max(x[j] - step[j])
        })
        .collect();
    let beta: Vec<f64> = (0..n)
        .map(|j| {
            xmax[j]
                .min(upp[j] - o.albefa * (upp[j] - x[j]))
                .min(x[j] + step[j])
        })
        .collect();
    (low, upp, alpha, beta)
}

/// Solve the subproblem of the approximation with the given `rho` (per function).
#[allow(clippy::too_many_arguments)]
fn subproblem(
    ev: &Eval,
    lin: &LinearRows,
    low: &[f64],
    upp: &[f64],
    alpha: &[f64],
    beta: &[f64],
    range: &[f64],
    rho: &[f64],
    c: f64,
    interior_point: bool,
) -> Vec<f64> {
    let m = ev.f.len() - 1;
    let mut p = Vec::with_capacity(m + 1);
    let mut q = Vec::with_capacity(m + 1);
    let mut b = Vec::with_capacity(m);
    for i in 0..=m {
        let (pi, qi) = coefficients(&ev.df[i], &ev.x, low, upp, range, rho[i]);
        if i > 0 {
            let r = ev.f[i] - separable(&pi, &qi, &ev.x, low, upp);
            b.push(-r);
        }
        p.push(pi);
        q.push(qi);
    }
    if interior_point {
        // the linear rows as constraints without curvature
        let n = ev.x.len();
        let mut a = vec![vec![0.0; n]; m];
        for (row, limit) in lin.a.iter().zip(&lin.b) {
            p.push(vec![0.0; n]);
            q.push(vec![0.0; n]);
            a.push(row.clone());
            b.push(*limit);
        }
        return Subproblem {
            p: &p,
            q: &q,
            a: &a,
            b: &b,
            low,
            upp,
            alpha,
            beta,
            c,
        }
        .solve();
    }
    let sub = Sub {
        p: &p,
        q: &q,
        b: &b,
        low,
        upp,
        alpha,
        beta,
        c,
        lin,
    };
    let (x, _) = sub.solve(vec![0.0; m + lin.b.len()]);
    if lin.is_empty() {
        x
    } else {
        hold_rows(lin, &ev.x, onto_rows(lin, &ev.x, x, alpha, beta))
    }
}

/// A row violated by less than this after the dual solve is taken as met.
const ROW_SLACK: f64 = 1.0e-9;

/// Most passes over the rows in [`onto_rows`] [-]: a chain of 20 ply drops, all of them at their
/// limit, needs some thousand for the last three digits; a pass costs far less than an evaluation.
const ROW_PASSES: usize = 5000;

/// `x` moved onto the linear rows that hold at `x0` and that it violates: projections on one row
/// after the other, within the step bounds (they converge, `x0` fulfils all of these rows).
/// Without it a rounding error on a row that is at its limit at `x0` shortens the step to zero in
/// [`hold_rows`], and the search takes the design for an optimum.
fn onto_rows(
    lin: &LinearRows,
    x0: &[f64],
    mut x: Vec<f64>,
    alpha: &[f64],
    beta: &[f64],
) -> Vec<f64> {
    let dot = |a: &[f64], x: &[f64]| -> f64 { a.iter().zip(x).map(|(a, x)| a * x).sum() };
    let rows: Vec<(&Vec<f64>, f64, f64)> = lin
        .a
        .iter()
        .zip(&lin.b)
        .filter(|(a, b)| dot(a, x0) <= **b)
        .map(|(a, b)| (a, *b, dot(a, a)))
        .filter(|(_, _, square)| *square > 0.0)
        .collect();
    for _ in 0..ROW_PASSES {
        let mut met = true;
        for (a, b, square) in &rows {
            let excess = dot(a, &x) - b;
            if excess > 0.5 * ROW_SLACK {
                met = false;
                for (j, a) in a.iter().enumerate() {
                    if *a != 0.0 {
                        x[j] = (x[j] - excess * a / square).clamp(alpha[j], beta[j]);
                    }
                }
            }
        }
        if met {
            break;
        }
    }
    x
}

/// The step from `x0` to `x` shortened so that every linear row that holds at `x0` holds at the
/// result (the dual solve can leave a row violated by more than its tolerance; a side limit of a
/// property must not be crossed by that). Rows already violated at `x0`, and violations below
/// [`ROW_SLACK`] (rows are scaled to the move limit), do not shorten it.
fn hold_rows(lin: &LinearRows, x0: &[f64], x: Vec<f64>) -> Vec<f64> {
    let mut t: f64 = 1.0;
    for (a, b) in lin.a.iter().zip(&lin.b) {
        let r0: f64 = a.iter().zip(x0).map(|(a, x)| a * x).sum();
        let r1: f64 = a.iter().zip(&x).map(|(a, x)| a * x).sum();
        if r0 <= *b && r1 > *b + ROW_SLACK {
            t = t.min((b - r0) / (r1 - r0));
        }
    }
    if t >= 1.0 {
        return x;
    }
    x0.iter().zip(&x).map(|(a, b)| a + t * (b - a)).collect()
}

/// The conservativeness test of GCMMA at `xhat`: the approximation must not be below the function
/// (`f~_i(xhat) >= f_i(xhat)`); returns the new `rho` or `None` when all are conservative.
fn raise_rho(outer: &Outer, fhat: &[f64], range: &[f64]) -> Option<Vec<f64>> {
    let (ev, xh) = (&outer.eval, &outer.xhat);
    let n = xh.len();
    let mut out = outer.rho.clone();
    let mut any = false;
    // d(x) = sum (U - L)(xhat - x)^2 / ((U - xhat)(xhat - L)(xmax - xmin))
    let d: f64 = (0..n)
        .map(|j| {
            (outer.upp[j] - outer.low[j]) * (xh[j] - ev.x[j]).powi(2)
                / ((outer.upp[j] - xh[j]) * (xh[j] - outer.low[j]) * range[j])
        })
        .sum();
    for i in 0..ev.f.len() {
        let (p, q) = coefficients(
            &ev.df[i],
            &ev.x,
            &outer.low,
            &outer.upp,
            range,
            outer.rho[i],
        );
        let r = ev.f[i] - separable(&p, &q, &ev.x, &outer.low, &outer.upp);
        let approx = r + separable(&p, &q, xh, &outer.low, &outer.upp);
        if approx < fhat[i] - 1.0e-12 * (1.0 + fhat[i].abs()) {
            any = true;
            let delta = if d > 0.0 { (fhat[i] - approx) / d } else { 0.0 };
            out[i] = (1.1 * (out[i] + delta)).min(10.0 * out[i]);
        }
    }
    any.then_some(out)
}

/// GCMMA: the function values `fhat` are those of the candidate of the running inner iteration
/// (`MmaState::outer`). When some approximation is not conservative at the candidate, `rho` is
/// raised and the new candidate is returned (to be evaluated); otherwise the candidate is
/// accepted as the new outer point (`None`: continue with [`mma_step`] from its evaluation).
pub fn conservative_check(
    st: &mut MmaState,
    fhat: &[f64],
    xmin: &[f64],
    xmax: &[f64],
    o: &MmaOptions,
) -> Option<Vec<f64>> {
    let outer = st.outer.clone()?;
    let range: Vec<f64> = if outer.range.len() == xmin.len() {
        outer.range.clone()
    } else {
        (0..xmin.len())
            .map(|j| (xmax[j] - xmin[j]).max(1e-300))
            .collect()
    };
    if st.inner < MAX_INNER {
        if let Some(rho) = raise_rho(&outer, fhat, &range) {
            st.inner += 1;
            let xhat = subproblem(
                &outer.eval,
                &outer.lin,
                &outer.low,
                &outer.upp,
                &outer.alpha,
                &outer.beta,
                &range,
                &rho,
                o.c,
                o.interior_point,
            );
            st.outer = Some(Outer {
                rho,
                xhat: xhat.clone(),
                ..outer
            });
            return Some(xhat);
        }
    }
    st.xold2 = std::mem::take(&mut st.xold1);
    st.xold1 = outer.eval.x;
    st.low = outer.low;
    st.upp = outer.upp;
    st.iter += 1;
    st.outer = None;
    None
}

/// One outer step of MMA / GCMMA from the evaluation `ev` of a new design point (the initial
/// design for the first call). Returns the next design to evaluate. `step` is the largest change
/// per variable in this step (move limit); `lin` are exact linear constraints of the step. For
/// GCMMA the candidate returned is checked by [`conservative_check`] when its evaluation is known.
pub fn mma_step(
    st: &mut MmaState,
    ev: &Eval,
    lin: &LinearRows,
    xmin: &[f64],
    xmax: &[f64],
    step: &[f64],
    o: &MmaOptions,
) -> Vec<f64> {
    let n = ev.x.len();
    let m = ev.f.len() - 1;
    let range: Vec<f64> = (0..n)
        .map(|j| effective_range(ev.x[j], xmin[j], xmax[j], step[j]))
        .collect();
    let outer_x = ev.x.clone();
    let (low, upp, alpha, beta) = asymptotes(st, &outer_x, xmin, xmax, step, &range, o);
    let rho: Vec<f64> = if o.conservative {
        (0..=m)
            .map(|i| {
                let s: f64 = (0..n).map(|j| ev.df[i][j].abs() * range[j]).sum();
                (0.1 * s / n as f64).max(1.0e-6)
            })
            .collect()
    } else {
        vec![o.raa0; m + 1]
    };
    let xnew = subproblem(
        ev,
        lin,
        &low,
        &upp,
        &alpha,
        &beta,
        &range,
        &rho,
        o.c,
        o.interior_point,
    );
    if o.conservative {
        st.inner = 0;
        st.outer = Some(Outer {
            eval: ev.clone(),
            rho,
            low,
            upp,
            alpha,
            beta,
            xhat: xnew.clone(),
            range,
            lin: lin.clone(),
        });
    } else {
        st.xold2 = std::mem::take(&mut st.xold1);
        st.xold1 = outer_x;
        st.low = low;
        st.upp = upp;
        st.iter += 1;
    }
    xnew
}

#[cfg(test)]
#[allow(clippy::unwrap_used, reason = "test module")]
mod tests {
    use super::*;

    const NONE: LinearRows = LinearRows {
        a: Vec::new(),
        b: Vec::new(),
    };

    /// Svanberg's / Fleury's five-segment cantilever: min 0.0624 sum x, sum c/x^3 <= 1.
    fn beam(x: &[f64]) -> Eval {
        const C: [f64; 5] = [61.0, 37.0, 19.0, 7.0, 1.0];
        let g: f64 = (0..5).map(|j| C[j] / x[j].powi(3)).sum::<f64>() - 1.0;
        Eval {
            x: x.to_vec(),
            f: vec![0.0624 * x.iter().sum::<f64>(), g],
            df: vec![
                vec![0.0624; 5],
                (0..5).map(|j| -3.0 * C[j] / x[j].powi(4)).collect(),
            ],
        }
    }

    fn run(conservative: bool) -> (Vec<f64>, usize) {
        let (xmin, xmax) = (vec![1.0; 5], vec![10.0; 5]);
        let step = vec![3.0; 5];
        let o = MmaOptions {
            conservative,
            ..MmaOptions::default()
        };
        let mut st = MmaState::default();
        let mut x = vec![5.0; 5];
        let mut evals = 0;
        for _ in 0..200 {
            let ev = beam(&x);
            evals += 1;
            let xn = if conservative && st.outer.is_some() {
                match conservative_check(&mut st, &ev.f, &xmin, &xmax, &o) {
                    Some(xh) => xh,
                    None => mma_step(&mut st, &ev, &NONE, &xmin, &xmax, &step, &o),
                }
            } else {
                mma_step(&mut st, &ev, &NONE, &xmin, &xmax, &step, &o)
            };
            let d = x
                .iter()
                .zip(&xn)
                .map(|(a, b)| (a - b).abs())
                .fold(0.0, f64::max);
            x = xn;
            if d < 1e-9 {
                break;
            }
        }
        (x, evals)
    }

    /// Least-squares fit y = a * exp(-b t) + c with unbounded variables (bounds +-1e20).
    fn fit(x: &[f64]) -> Eval {
        let t = [0.0, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0];
        let y: Vec<f64> = t.iter().map(|t| 3.0 * (-0.8f64 * t).exp() + 1.0).collect();
        let (mut f, mut df) = (0.0, vec![0.0; 3]);
        for (t, y) in t.iter().zip(&y) {
            let e = (-x[1] * t).exp();
            let r = x[0] * e + x[2] - y;
            f += r * r;
            df[0] += 2.0 * r * e;
            df[1] -= 2.0 * r * x[0] * t * e;
            df[2] += 2.0 * r;
        }
        Eval {
            x: x.to_vec(),
            f: vec![f, -1.0],
            df: vec![df, vec![0.0; 3]],
        }
    }

    #[test]
    fn unbounded_variables_converge() {
        let (xmin, xmax) = (vec![-1e20; 3], vec![1e20; 3]);
        let mut x = vec![2.0, 0.5, 0.5];
        let o = MmaOptions::default();
        let mut st = MmaState::default();
        for _ in 0..150 {
            let ev = fit(&x);
            let step: Vec<f64> = x.iter().map(|v| 0.3 * v.abs().max(0.05)).collect();
            x = mma_step(&mut st, &ev, &NONE, &xmin, &xmax, &step, &o);
        }
        let f = fit(&x).f[0];
        // from 20.3 at the start; with the true range of 2e20 the iteration keeps oscillating around 1
        assert!(f < 0.15, "objective {f} at {x:?}");
    }

    #[test]
    fn mma_finds_the_cantilever_optimum() {
        let (x, _) = run(false);
        let e = beam(&x);
        // exact optimum: x_i = (3 lambda c_i)^(1/4), f = 0.0624 S^(4/3), S = sum c_i^(1/4)
        let s: f64 = [61.0f64, 37.0, 19.0, 7.0, 1.0]
            .iter()
            .map(|c| c.powf(0.25))
            .sum();
        let fopt = 0.0624 * s.powf(4.0 / 3.0);
        assert!((fopt - 1.33996).abs() < 2e-5, "{fopt}");
        assert!((e.f[0] - fopt).abs() < 1e-6, "{} vs {fopt}", e.f[0]);
        assert!(e.f[1].abs() < 1e-6);
    }

    #[test]
    fn gcmma_finds_the_cantilever_optimum() {
        let (x, _) = run(true);
        let e = beam(&x);
        let s: f64 = [61.0f64, 37.0, 19.0, 7.0, 1.0]
            .iter()
            .map(|c| c.powf(0.25))
            .sum();
        assert!((e.f[0] - 0.0624 * s.powf(4.0 / 3.0)).abs() < 1e-6);
        assert!(e.f[1] < 1e-6);
    }

    /// The cantilever with the exact row `x1 + x2 <= 10` (active: the free optimum has
    /// `x1 + x2 = 11.3`) against the same row entered as an approximated constraint; the
    /// problem is convex, both reach its optimum. The exact row holds in every step.
    #[test]
    fn exact_linear_rows_reach_the_optimum_of_the_approximated_row() {
        let (xmin, xmax, step) = (vec![1.0; 5], vec![10.0; 5], vec![3.0; 5]);
        let o = MmaOptions::default();
        let row = LinearRows {
            a: vec![vec![0.1, 0.1, 0.0, 0.0, 0.0]],
            b: vec![1.0],
        };
        let (mut sa, mut sb) = (MmaState::default(), MmaState::default());
        let (mut xa, mut xb) = (vec![5.0; 5], vec![5.0; 5]);
        for _ in 0..300 {
            xa = mma_step(&mut sa, &beam(&xa), &row, &xmin, &xmax, &step, &o);
            assert!(0.1 * (xa[0] + xa[1]) <= 1.0 + 1e-9, "{xa:?}");
            let mut ev = beam(&xb);
            ev.f.push(0.1 * (xb[0] + xb[1]) - 1.0);
            ev.df.push(vec![0.1, 0.1, 0.0, 0.0, 0.0]);
            xb = mma_step(&mut sb, &ev, &NONE, &xmin, &xmax, &step, &o);
        }
        let (fa, fb) = (beam(&xa), beam(&xb));
        assert!((fa.f[0] - fb.f[0]).abs() < 1e-6 * fb.f[0], "{xa:?} {xb:?}");
        assert!(
            fa.f[1] < 1e-6 && (xa[0] + xa[1] - 10.0).abs() < 1e-6,
            "{xa:?}"
        );
        for j in 0..5 {
            assert!((xa[j] - xb[j]).abs() < 1e-4, "{xa:?} {xb:?}");
        }
    }

    #[test]
    fn the_step_is_reproducible_from_the_state() {
        let (xmin, xmax, step) = (vec![1.0; 5], vec![10.0; 5], vec![3.0; 5]);
        let o = MmaOptions::default();
        let mut st = MmaState::default();
        let mut x = vec![5.0; 5];
        for _ in 0..3 {
            x = mma_step(&mut st, &beam(&x), &NONE, &xmin, &xmax, &step, &o);
        }
        let json = serde_json::to_string(&st).unwrap();
        let mut a = st.clone();
        let mut b: MmaState = serde_json::from_str(&json).unwrap();
        let (xa, xb) = (
            mma_step(&mut a, &beam(&x), &NONE, &xmin, &xmax, &step, &o),
            mma_step(&mut b, &beam(&x), &NONE, &xmin, &xmax, &step, &o),
        );
        assert_eq!(xa, xb);
    }
}
