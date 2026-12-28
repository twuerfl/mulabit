//! Buckling of skin and web panels (ROADMAP step 4): Rayleigh-Ritz double
//! series for flat and curved (shallow-shell), anisotropic, unsymmetric
//! and sandwich panels under combined N_x, N_y, N_xy, plus the closed-form
//! sandwich face checks. Theory, assumptions, criteria and the validation
//! table: docs/BUCKLING.md.
//!
//!  * [`eigen`]    -- Cholesky, symmetric-definite reduction, smallest
//!    eigenvalue on the rust-fea linear-algebra backend (fea-linalg/faer)
//!  * [`basis`]    -- trial functions (sine, cosine, clamped beam,
//!    periodic) and quadrature
//!  * [`ritz`]     -- energy assembly, condensation, critical load factor,
//!    finite and infinitely long panels
//!  * [`local_wave`] -- value from below where the series converges slowly
//!  * [`sandwich`] -- core shear stiffness, wrinkling, dimpling
//!  * [`imperfection`] -- SP-8007 knock-down of curved panels in
//!    compression
//!  * [`foundation`] -- column on an elastic foundation (spar-cap
//!    crippling)
//!
//! The project evaluation (panels from the cross sections, load cases,
//! criteria) is [`crate::project::buckling`].

pub mod basis;
pub mod eigen;
pub mod foundation;
pub mod imperfection;
pub mod local_wave;
pub mod ritz;
pub mod sandwich;
#[cfg(test)]
mod validation;

use crate::laminate::Abd;
use ritz::PanelStiffness;

/// Panel stiffness of a CLT stack (classical plate; set
/// `transverse_shear` for a sandwich).
pub fn stiffness_from_abd(abd: &Abd, transverse_shear: Option<[f64; 3]>) -> PanelStiffness {
    PanelStiffness {
        a: abd.a,
        b: abd.b,
        d: abd.d,
        transverse_shear,
    }
}

/// Reduced bending stiffness D* = D - B A^-1 B [N mm] of an unsymmetric
/// stack: the bending stiffness when the in-plane forces of the buckle
/// are free to vanish (J. M. Whitney, *Structural Analysis of Laminated
/// Anisotropic Plates*, Technomic 1987, "reduced bending
/// stiffness"; Ashton 1969). A lower bound of the coupled solution; the
/// Ritz model itself keeps u, v and the full B (docs/BUCKLING.md).
pub fn reduced_bending_stiffness(abd: &Abd) -> Option<crate::laminate::Matrix3> {
    let a_inv = crate::laminate::invert3(&abd.a)?;
    let mut d = abd.d;
    for i in 0..3 {
        for j in 0..3 {
            let mut sum = 0.0;
            for p in 0..3 {
                for q in 0..3 {
                    sum += abd.b[i][p] * a_inv[p][q] * abd.b[q][j];
                }
            }
            d[i][j] -= sum;
        }
    }
    Some(d)
}
