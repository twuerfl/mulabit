//! Dense symmetric linear algebra of the Ritz buckling problem, on the
//! rust-fea linear-algebra backend (`fea-linalg`, faer kernels; one eigen
//! solver for the whole program, docs/BUCKLING.md): Cholesky
//! factorization, the reduction of the generalized problem
//! (K + lambda G) q = 0 (K symmetric positive definite) to a standard
//! symmetric one and its smallest eigenvalue.
//!
//! The reduction: with K = L L^T, A = L^-1 G L^-T is symmetric and has the
//! eigenvalues mu of G q = mu K q. A load factor lambda with
//! (K + lambda G) q = 0 is lambda = -1/mu, so the critical (smallest
//! positive) lambda belongs to the most negative mu. Reference: G. H.
//! Golub, C. F. Van Loan, *Matrix Computations*, 4th ed., Johns Hopkins
//! 2013, §8.7.2 (symmetric-definite reduction).

use fea_linalg::{default_backend, Backend, DenseMatrix};
use std::sync::Arc;

// The faer backend registers itself at link time; referencing the crate
// makes sure it is linked into every program that uses the core.
use fea_linalg_faer as _;

/// Dense square matrix (column major, `m[(i, j)]`).
pub type Matrix = DenseMatrix<f64>;

/// The linked numerical backend. Its absence is a build error (the faer
/// backend is a dependency of this crate), so a failure here is a defect.
fn backend() -> Arc<dyn Backend> {
    default_backend().expect("fea-linalg-faer backend is linked into mulabit-core")
}

/// Square zero matrix of order n.
pub fn zeros(n: usize) -> Matrix {
    Matrix::zeros(n, n)
}

/// Largest |a_ij|.
pub fn max_abs(a: &Matrix) -> f64 {
    a.as_slice().iter().fold(0.0_f64, |m, v| m.max(v.abs()))
}

/// A pivot of the Cholesky factorization at or below this fraction of the
/// largest diagonal term counts as zero [-]: the matrix is not positive
/// definite (a mechanism of the Ritz model, e.g. a stack without bending
/// stiffness). Chosen by the port: well-posed Ritz stiffness matrices have
/// condition numbers below 1e10, so their pivots stay far above it;
/// smaller values would accept matrices that are singular up to rounding
/// (the backend's factorization itself only rejects pivots <= 0).
pub const CHOLESKY_PIVOT_RELATIVE: f64 = 1e-13;

/// Cholesky factor L (lower triangle) of a symmetric positive definite
/// matrix; None if it is not positive definite or a squared pivot is at or
/// below [`CHOLESKY_PIVOT_RELATIVE`] of the largest diagonal term.
pub fn cholesky(k: &Matrix) -> Option<Matrix> {
    let n = k.nrows();
    let largest_diagonal = (0..n).fold(0.0_f64, |m, i| m.max(k[(i, i)].abs()));
    if largest_diagonal <= 0.0 || !largest_diagonal.is_finite() {
        return None;
    }
    if k.as_slice().iter().any(|v| !v.is_finite()) {
        return None;
    }
    let l = backend().cholesky_lower(k).ok()??;
    // also rejects NaN pivots
    (0..n)
        .all(|j| {
            let pivot_squared = l[(j, j)] * l[(j, j)];
            pivot_squared > CHOLESKY_PIVOT_RELATIVE * largest_diagonal
        })
        .then_some(l)
}

/// L^-1 B for a lower-triangular L (forward substitution).
pub fn forward_substitute(l: &Matrix, b: &Matrix) -> Matrix {
    backend()
        .solve_lower(l, b, false)
        .expect("triangular solve of matching dimensions")
}

/// L^-T B for a lower-triangular L (back substitution with L^T).
pub fn backward_substitute(l: &Matrix, b: &Matrix) -> Matrix {
    backend()
        .solve_lower(l, b, true)
        .expect("triangular solve of matching dimensions")
}

/// Eigenvalues and orthonormal eigenvectors (columns) of a dense
/// symmetric matrix; None for an empty matrix or a failed decomposition.
pub fn symmetric_eigen(a: &Matrix) -> Option<(Vec<f64>, Matrix)> {
    if a.nrows() == 0 {
        return None;
    }
    backend().sym_eigen(a).ok()
}

/// A = L^-1 G L^-T for a symmetric G (symmetrized against rounding).
pub fn reduce(l: &Matrix, g: &Matrix) -> Matrix {
    let x = forward_substitute(l, g); // L^-1 G
    let a = forward_substitute(l, &x.transpose()); // L^-1 G^T L^-T
    let n = a.nrows();
    Matrix::from_fn(n, n, |i, j| 0.5 * (a[(i, j)] + a[(j, i)]))
}

/// Eigenvalues of a dense symmetric matrix (lower triangle), without the
/// eigenvectors the backend's decomposition always computes; the same faer
/// routine. Non-decreasing; None: not converged (non-finite entries).
fn symmetric_eigenvalues(a: &Matrix) -> Option<Vec<f64>> {
    let n = a.nrows();
    faer::MatRef::from_column_major_slice(a.as_slice(), n, n)
        .self_adjoint_eigenvalues(faer::Side::Lower)
        .ok()
}

/// Smallest eigenvalue of a dense symmetric matrix (the
/// symmetric eigen decomposition); NaN for an empty matrix or a failed
/// decomposition (non-finite entries), which the callers treat as "no
/// buckling" (every comparison with NaN is false).
pub fn smallest_symmetric_eigenvalue(a: &Matrix) -> f64 {
    if a.nrows() == 0 {
        return f64::NAN;
    }
    symmetric_eigenvalues(a).map_or(f64::NAN, |values| {
        values.into_iter().fold(f64::INFINITY, f64::min)
    })
}

/// Smallest and largest eigenvalue of a dense symmetric matrix (one
/// decomposition); NaN as [`smallest_symmetric_eigenvalue`].
pub fn extreme_symmetric_eigenvalues(a: &Matrix) -> (f64, f64) {
    if a.nrows() == 0 {
        return (f64::NAN, f64::NAN);
    }
    symmetric_eigenvalues(a).map_or((f64::NAN, f64::NAN), |values| {
        values
            .into_iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), v| {
                (low.min(v), high.max(v))
            })
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tolerance::FLOAT_EXACT;

    fn matrix(rows: &[&[f64]]) -> Matrix {
        let n = rows.len();
        Matrix::from_fn(n, n, |i, j| rows[i][j])
    }

    #[test]
    fn cholesky_reproduces_the_matrix() {
        let k = matrix(&[&[4.0, 2.0, 0.4], &[2.0, 5.0, 1.0], &[0.4, 1.0, 3.0]]);
        let l = cholesky(&k).unwrap();
        for i in 0..3 {
            for j in 0..3 {
                let sum: f64 = (0..3).map(|p| l[(i, p)] * l[(j, p)]).sum();
                assert!((sum - k[(i, j)]).abs() < FLOAT_EXACT);
            }
        }
        assert!(cholesky(&matrix(&[&[1.0, 2.0], &[2.0, 1.0]])).is_none());
        // singular up to rounding: rejected by the relative pivot bound
        assert!(cholesky(&matrix(&[&[1.0, 1.0], &[1.0, 1.0 + 1e-15]])).is_none());
    }

    #[test]
    fn smallest_eigenvalue_of_known_matrices() {
        // eigenvalues of the 1D Laplacian tridiag(-1, 2, -1) of order n:
        // 2 - 2 cos(k pi/(n+1))
        let n = 12;
        let a = Matrix::from_fn(n, n, |i, j| match i.abs_diff(j) {
            0 => 2.0,
            1 => -1.0,
            _ => 0.0,
        });
        let expected = 2.0 - 2.0 * (std::f64::consts::PI / (n as f64 + 1.0)).cos();
        assert!((smallest_symmetric_eigenvalue(&a) - expected).abs() < FLOAT_EXACT);
        // dense: a rotated diagonal matrix diag(-3, 1, 5)
        let (c, s) = (0.6_f64, 0.8_f64);
        let q = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]];
        let q2 = [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]];
        let mut rot = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                rot[i][j] = (0..3).map(|p| q[i][p] * q2[p][j]).sum();
            }
        }
        let values = [-3.0, 1.0, 5.0];
        let dense = Matrix::from_fn(3, 3, |i, j| {
            (0..3).map(|p| rot[i][p] * values[p] * rot[j][p]).sum()
        });
        assert!((smallest_symmetric_eigenvalue(&dense) + 3.0).abs() < FLOAT_EXACT);
    }

    #[test]
    fn generalized_reduction() {
        // K = diag(2, 8), G = diag(-1, -1): mu = -1/2, -1/8 -> smallest -0.5
        let k = matrix(&[&[2.0, 0.0], &[0.0, 8.0]]);
        let g = matrix(&[&[-1.0, 0.0], &[0.0, -1.0]]);
        let l = cholesky(&k).unwrap();
        let a = reduce(&l, &g);
        assert!((smallest_symmetric_eigenvalue(&a) + 0.5).abs() < FLOAT_EXACT);
    }
}
