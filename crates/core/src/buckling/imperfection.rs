//! Imperfection knock-down of curved panels under axial compression and
//! shear.
//!
//! The Ritz model gives the classical (bifurcation) load of a perfect
//! shallow shell. Thin curved shells under axial compression buckle far
//! below it in tests because of their imperfection sensitivity. NASA
//! SP-8007 (*Buckling of Thin-Walled Circular Cylinders*, 1965, rev. 1968;
//! also the 2020 revision, NASA/SP-8007-2020/REV 2, which keeps the
//! formula as the conservative baseline) gives the lower-bound correlation
//! factor
//!
//!   gamma = 1 - 0.901 (1 - e^-phi),  phi = (1/16) sqrt(R/t)
//!
//! for isotropic cylinders and, for orthotropic and sandwich walls, the
//! same with phi = (1/29.8) sqrt(R / (D_x D_y / (E_x E_y))^(1/4)), where
//! D_x, D_y are the bending and E_x, E_y the extensional stiffnesses per
//! unit width (here D11, D22 and A11, A22 of the stack; for an isotropic
//! wall (D/A)^(1/2) = t/sqrt(12), which reproduces the 1/16 form).
//!
//! As recommended for curved panels (SP-8007; E. F. Bruhn, *Analysis and
//! Design of Flight Vehicle Structures*, 1973, C9), the factor applies to
//! the curvature contribution only: lambda = lambda_flat + gamma
//! (lambda_curved - lambda_flat), so a flat panel is unchanged and a
//! strongly curved one tends to gamma times the cylinder value. Applied
//! to load cases with axial compression in the panel. Load cases without
//! axial compression that load the panel in shear get the SP-8007 factor
//! of cylinders in torsion, 0.67 ([`SP8007_TORSION_FACTOR`]), on the same
//! curvature term ([`load_case_factor`], docs/BUCKLING.md).

/// Amplitude of the SP-8007 correlation, gamma = 1 - A (1 - e^-phi) [-]
/// (NASA SP-8007, eq. for axially compressed cylinders). gamma tends to
/// 1 - A = 0.099 for very thin shells. Fixed by the source.
pub const SP8007_AMPLITUDE: f64 = 0.901;

/// Divisor of the orthotropic SP-8007 parameter, phi = sqrt(R / t_eq) / D
/// with t_eq = (D11 D22 / (A11 A22))^(1/4) [-] (NASA SP-8007, orthotropic
/// and sandwich cylinders; equals the isotropic 1/16 sqrt(R/t) since
/// 29.8 / 12^(1/4) = 16.01). Fixed by the source.
pub const SP8007_ORTHOTROPIC_DIVISOR: f64 = 29.8;

/// SP-8007 correlation factor of cylinders in torsion [-] (NASA SP-8007,
/// "Torsion": gamma = 0.67 for isotropic, orthotropic and sandwich
/// cylinders, independent of R/t). Applied to the curvature gain of a
/// curved panel under shear without axial compression. Fixed by the
/// source; 1 would keep the classical shear value.
pub const SP8007_TORSION_FACTOR: f64 = 0.67;

/// Knock-down factor of one load case of a curved panel: the axial gamma
/// (`axial`, from [`knock_down_factor`]) when the case puts the panel in
/// axial compression, otherwise [`SP8007_TORSION_FACTOR`] when it loads
/// the panel in shear; None: neither (tension only), or compression with
/// a non-evaluable axial gamma. Combined compression and shear take the
/// axial factor (the SP-8007 interaction of separately knocked-down
/// allowables is not modelled).
pub fn load_case_factor(axial: Option<f64>, compression: bool, shear: bool) -> Option<f64> {
    if compression {
        axial
    } else if shear {
        Some(SP8007_TORSION_FACTOR)
    } else {
        None
    }
}

/// SP-8007 knock-down factor gamma (0.099 .. 1) of a curved wall of
/// radius `radius_mm` with the extensional stiffnesses `a11`, `a22`
/// [N/mm] and bending stiffnesses `d11`, `d22` [N mm]. None if a
/// stiffness or the radius is not positive (not evaluable).
pub fn knock_down_factor(radius_mm: f64, a11: f64, a22: f64, d11: f64, d22: f64) -> Option<f64> {
    let ratio = d11 * d22 / (a11 * a22);
    if !(radius_mm > 0.0 && ratio > 0.0 && ratio.is_finite()) {
        return None;
    }
    let equivalent_thickness_mm = ratio.powf(0.25);
    let phi = (radius_mm / equivalent_thickness_mm).sqrt() / SP8007_ORTHOTROPIC_DIVISOR;
    Some(1.0 - SP8007_AMPLITUDE * (1.0 - (-phi).exp()))
}

/// Knocked-down critical factor: the curvature gain over the flat panel
/// is reduced by gamma; a curved value at or below the flat one (no gain
/// from the curvature) stays unchanged.
pub fn knocked_down(flat: f64, curved: f64, gamma: f64) -> f64 {
    if curved > flat {
        flat + gamma * (curved - flat)
    } else {
        curved
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tolerance::FLOAT_EXACT;

    /// The orthotropic form against the isotropic 1/16 form [-]: the
    /// source's divisors 29.8 and 16 differ by 29.8/12^(1/4)/16 - 1 =
    /// 8e-4, which changes gamma by less than 2e-3.
    const DIVISOR_ROUNDING: f64 = 2e-3;

    /// Reading of the SP-8007 design curve (fig. 3) [-].
    const CURVE_READING: f64 = 5e-3;

    /// Isotropic wall: E t and E t^3/12 (the factor 1/(1 - nu^2) cancels).
    fn isotropic(radius_over_thickness: f64) -> f64 {
        let (e, t) = (70_000.0, 1.0);
        let a = e * t;
        let d = e * t * t * t / 12.0;
        knock_down_factor(radius_over_thickness * t, a, a, d, d).unwrap()
    }

    /// The orthotropic form reproduces the isotropic SP-8007 formula
    /// gamma = 1 - 0.901 (1 - exp(-sqrt(R/t)/16)) within the rounding of
    /// the source's divisors (29.8 / 12^(1/4) = 16.013).
    #[test]
    fn isotropic_values_of_sp8007() {
        for r_over_t in [50.0_f64, 100.0, 500.0, 1500.0] {
            let reference = 1.0 - 0.901 * (1.0 - (-(r_over_t).sqrt() / 16.0).exp());
            let gamma = isotropic(r_over_t);
            assert!(
                (gamma - reference).abs() < 2e-3,
                "{r_over_t}: {gamma} vs {reference}"
            );
        }
        // SP-8007 fig. 3 (design curve): gamma(R/t = 100) = 0.58
        assert!((isotropic(100.0) - 0.58).abs() < CURVE_READING);
        // limits: thick wall -> 1, very thin -> 1 - 0.901
        assert!(isotropic(1e-6) > 1.0 - DIVISOR_ROUNDING);
        assert!((isotropic(1e9) - (1.0 - SP8007_AMPLITUDE)).abs() < DIVISOR_ROUNDING);
    }

    #[test]
    fn degenerate_inputs_are_not_evaluated() {
        assert_eq!(knock_down_factor(0.0, 1.0, 1.0, 1.0, 1.0), None);
        assert_eq!(knock_down_factor(100.0, 0.0, 1.0, 1.0, 1.0), None);
        assert_eq!(knock_down_factor(100.0, 1.0, 1.0, 0.0, 1.0), None);
    }

    #[test]
    fn factor_by_load_case() {
        // compression: the axial gamma, with or without shear
        assert_eq!(load_case_factor(Some(0.5), true, false), Some(0.5));
        assert_eq!(load_case_factor(Some(0.5), true, true), Some(0.5));
        assert_eq!(load_case_factor(None, true, true), None);
        // shear without compression: SP-8007 torsion, 0.67
        assert_eq!(load_case_factor(Some(0.5), false, true), Some(0.67));
        assert_eq!(load_case_factor(None, false, true), Some(0.67));
        // tension only: nothing to knock down
        assert_eq!(load_case_factor(Some(0.5), false, false), None);
        // the shear formula: lambda = flat + 0.67 (curved - flat)
        let knocked = knocked_down(2.0, 5.0, SP8007_TORSION_FACTOR);
        assert!((knocked - (2.0 + 0.67 * 3.0)).abs() < FLOAT_EXACT);
    }

    #[test]
    fn only_the_curvature_gain_is_reduced() {
        assert!((knocked_down(2.0, 6.0, 0.5) - 4.0).abs() < FLOAT_EXACT);
        assert_eq!(knocked_down(2.0, 1.5, 0.5), 1.5);
        assert_eq!(knocked_down(2.0, 6.0, 1.0), 6.0);
    }
}
