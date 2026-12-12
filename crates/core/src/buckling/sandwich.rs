//! Sandwich: transverse shear stiffness of the core and the local face
//! instabilities (closed forms).
//!
//! * Shear stiffness per unit width (Allen): S = G_c d^2 / c, d = distance
//!   between the face centroids, c = core thickness (H. G. Allen,
//!   *Analysis and Design of Structural Sandwich Panels*, Pergamon 1969,
//!   ch. 2). It enters the Ritz energy as A55 = G_xz d^2/c,
//!   A44 = G_yz d^2/c; for short waves the plate load tends to S (shear
//!   crimping).
//! * Face wrinkling (Hoff & Mautner, J. Aero. Sci. 12, 1945):
//!   sigma_wr = Q (E_f E_c G_c)^(1/3) with the design coefficient Q = 0.5
//!   (theory 0.91; 0.5 covers the scatter of the tests, as recommended in
//!   Hexcel, *HexWeb Honeycomb Sandwich Design Technology*, AGU 075b,
//!   2000).
//! * Intracell dimpling of honeycomb faces (Norris/Kuenzi, FPL report 1817,
//!   1950; Hexcel AGU 075b): sigma_d = 2 E_f/(1 - nu_f^2) (t_f/s)^2, s =
//!   cell size (diameter of the inscribed circle).
//!
//! Both local checks use the largest principal compressive stress of the
//! face (membrane share of the face from its A matrix), so shear and
//! biaxial loads are included.

/// Design coefficient Q of the Hoff-Mautner wrinkling formula [-]
/// (theoretical 0.91, design 0.5; Hoff & Mautner 1945, Hexcel AGU 075b).
/// Larger values are unconservative against the test scatter.
pub const WRINKLING_COEFFICIENT: f64 = 0.5;

/// Factor of the dimpling formula sigma_d = K E_f/(1 - nu^2) (t_f/s)^2 [-]
/// (K = 2, Norris/Kuenzi FPL 1817 and Hexcel AGU 075b).
pub const DIMPLING_COEFFICIENT: f64 = 2.0;

/// Poisson's ratio of a foam core for E_c = 2 (1 + nu) G_c when no
/// through-thickness modulus is given [-]: 1/3 for open and closed cell
/// foams (L. J. Gibson, M. F. Ashby, *Cellular Solids*, 2nd ed., Cambridge
/// 1997, §5.3). Honeycombs need the entered E_z.
pub const FOAM_POISSON: f64 = 1.0 / 3.0;

/// Transverse shear stiffness S = G d^2 / c [N/mm] (G [MPa], d and c [mm]).
pub fn shear_stiffness(shear_modulus_mpa: f64, face_distance_mm: f64, core_mm: f64) -> f64 {
    if core_mm <= 0.0 {
        return 0.0;
    }
    shear_modulus_mpa * face_distance_mm * face_distance_mm / core_mm
}

/// Directional derivative of [`shear_stiffness`] for the changes `dd` of
/// the face distance and `dc` of the core thickness [mm per unit of the
/// parameter]: dS = G (2 d dd / c - d^2 dc / c^2).
pub fn shear_stiffness_derivative(
    shear_modulus_mpa: f64,
    face_distance_mm: f64,
    core_mm: f64,
    dd: f64,
    dc: f64,
) -> f64 {
    if core_mm <= 0.0 {
        return 0.0;
    }
    let d = face_distance_mm;
    shear_modulus_mpa * (2.0 * d * dd / core_mm - d * d * dc / (core_mm * core_mm))
}

/// Hoff-Mautner wrinkling stress [MPa].
pub fn wrinkling_stress(face_modulus_mpa: f64, core_modulus_mpa: f64, core_shear_mpa: f64) -> f64 {
    WRINKLING_COEFFICIENT * (face_modulus_mpa * core_modulus_mpa * core_shear_mpa).cbrt()
}

/// Intracell dimpling stress [MPa].
pub fn dimpling_stress(
    face_modulus_mpa: f64,
    face_poisson: f64,
    face_thickness_mm: f64,
    cell_size_mm: f64,
) -> f64 {
    DIMPLING_COEFFICIENT * face_modulus_mpa / (1.0 - face_poisson * face_poisson)
        * (face_thickness_mm / cell_size_mm).powi(2)
}

/// Largest principal compressive stress (as a positive number) of a plane
/// stress state [MPa]; 0 if both principal stresses are tensile.
pub fn principal_compression(sx: f64, sy: f64, txy: f64) -> f64 {
    let mean = 0.5 * (sx + sy);
    let radius = (0.25 * (sx - sy) * (sx - sy) + txy * txy).sqrt();
    (-(mean - radius)).max(0.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tolerance::{FLOAT_EXACT, ROUNDING_NOISE};

    #[test]
    fn closed_forms() {
        // Hoff-Mautner: 0.5 (70000 * 100 * 40)^(1/3) = 0.5 * 3036.6
        let s = wrinkling_stress(70_000.0, 100.0, 40.0);
        assert!((s - 0.5 * (2.8e8_f64).cbrt()).abs() < ROUNDING_NOISE);
        // dimpling: 2 * 70000/(1 - 0.09) * (0.5/4.8)^2
        let d = dimpling_stress(70_000.0, 0.3, 0.5, 4.8);
        assert!((d - 2.0 * 70_000.0 / 0.91 * (0.5_f64 / 4.8).powi(2)).abs() < ROUNDING_NOISE);
        // pure shear tau: principal compression = tau
        assert!((principal_compression(0.0, 0.0, 30.0) - 30.0).abs() < FLOAT_EXACT);
        assert_eq!(principal_compression(10.0, 5.0, 0.0), 0.0);
        assert!((principal_compression(-40.0, 0.0, 0.0) - 40.0).abs() < FLOAT_EXACT);
        assert!((shear_stiffness(30.0, 10.0, 9.0) - 30.0 * 100.0 / 9.0).abs() < FLOAT_EXACT);
    }
}

#[cfg(test)]
mod derivative_tests {
    #[test]
    fn shear_stiffness_derivative_matches_central_differences() {
        let (g, d, c, dd, dc) = (40.0, 9.0, 8.0, 0.6, 1.0);
        let h = 1e-5;
        let at = |s: f64| super::shear_stiffness(g, d + s * dd, c + s * dc);
        let fd = (at(h) - at(-h)) / (2.0 * h);
        let analytic = super::shear_stiffness_derivative(g, d, c, dd, dc);
        assert!(
            (analytic - fd).abs() <= 1e-8 * fd.abs(),
            "{analytic} vs {fd}"
        );
    }
}
