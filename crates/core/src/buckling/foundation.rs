//! Column on an elastic (Winkler) foundation: crippling of a spar cap
//! that is bedded on the web.
//!
//! A cap strip of bending stiffness EI (out of the skin plane) under the
//! axial compressive force P, supported continuously by springs of
//! modulus k [N/mm per mm length], buckles at (M. Hetényi, *Beams on
//! Elastic Foundation*, 1946; S. P. Timoshenko, J. M. Gere, *Theory of
//! Elastic Stability*, 2nd ed. 1961, §2.10):
//!
//! * infinitely long: P_cr = 2 sqrt(k EI), half-wavelength
//!   l = pi (EI/k)^(1/4);
//! * length L between pinned supports (ribs): P_cr = min over m of
//!   EI (m pi/L)^2 + k (L/(m pi))^2 (m half-waves); without foundation
//!   the Euler load pi^2 EI/L^2.
//!
//! The finite value is never below the infinite one and approaches it for
//! L >> l, so the bedding makes the rib spacing nearly irrelevant
//! (docs/BUCKLING.md "Spar-cap crippling").

use crate::consts::PI;

/// Critical force [N] and half-wavelength [mm] of an infinitely long
/// column (EI [N mm^2]) on a Winkler foundation k [N/mm^2]; None without
/// foundation or stiffness (no finite critical load).
pub fn infinite(ei_n_mm2: f64, k_n_per_mm2: f64) -> Option<(f64, f64)> {
    (ei_n_mm2 > 0.0 && k_n_per_mm2 > 0.0).then(|| {
        (
            2.0 * (k_n_per_mm2 * ei_n_mm2).sqrt(),
            PI * (ei_n_mm2 / k_n_per_mm2).powf(0.25),
        )
    })
}

/// Critical force [N] and half-wavelength L/m [mm] of a column of length
/// L [mm] with pinned ends on a Winkler foundation k >= 0 [N/mm^2]. None
/// for EI <= 0 or L <= 0.
pub fn pinned(ei_n_mm2: f64, k_n_per_mm2: f64, length_mm: f64) -> Option<(f64, f64)> {
    if !(ei_n_mm2 > 0.0 && length_mm > 0.0 && k_n_per_mm2 >= 0.0) {
        return None;
    }
    let load = |m: f64| {
        let wave = m * PI / length_mm;
        ei_n_mm2 * wave * wave + k_n_per_mm2 / (wave * wave)
    };
    // the continuous optimum m* = (L/pi) (k/EI)^(1/4); the integer optimum
    // is its floor or ceiling (the load is convex in m^2)
    let optimum = length_mm / PI * (k_n_per_mm2 / ei_n_mm2).powf(0.25);
    let below = optimum.floor().max(1.0);
    let above = optimum.ceil().max(1.0);
    let m = if load(below) <= load(above) {
        below
    } else {
        above
    };
    Some((load(m), length_mm / m))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tolerance::FLOAT_EXACT;

    /// Bending stiffness of the test column [N mm^2] (a 2 mm x 50 mm UD
    /// carbon cap).
    const EI: f64 = 4.0e6;

    /// Without foundation the pinned column is the Euler column.
    #[test]
    fn euler_without_foundation() {
        let (p, wave) = pinned(EI, 0.0, 500.0).unwrap();
        assert!((p / (PI * PI * EI / 500.0_f64.powi(2)) - 1.0).abs() < FLOAT_EXACT);
        assert_eq!(wave, 500.0);
        assert_eq!(infinite(EI, 0.0), None);
    }

    /// Infinite column: P = 2 sqrt(k EI), l = pi (EI/k)^(1/4)
    /// (Timoshenko & Gere §2.10).
    #[test]
    fn infinite_column_closed_form() {
        let k = 300.0;
        let (p, wave) = infinite(EI, k).unwrap();
        assert!((p - 2.0 * (k * EI).sqrt()).abs() < FLOAT_EXACT * p);
        assert!((wave - PI * (EI / k).powf(0.25)).abs() < FLOAT_EXACT * wave);
    }

    /// Timoshenko & Gere §2.10: the number of half-waves changes from m to
    /// m + 1 at k L^4/(pi^4 EI) = m^2 (m + 1)^2, where both give
    /// P L^2/(pi^2 EI) = m^2 + kappa/m^2 (kappa = 4: 5 for m = 1 and 2).
    #[test]
    fn half_wave_transition() {
        let length: f64 = 1000.0;
        let kappa = 4.0;
        let k = kappa * PI.powi(4) * EI / length.powi(4);
        let (p, _) = pinned(EI, k, length).unwrap();
        let euler = PI * PI * EI / (length * length);
        assert!((p / euler - 5.0).abs() < FLOAT_EXACT);
        // kappa = 36 (m = 2 -> 3): 4 + 9 = 13
        let k = 36.0 * PI.powi(4) * EI / length.powi(4);
        assert!((pinned(EI, k, length).unwrap().0 / euler - 13.0).abs() < FLOAT_EXACT);
    }

    /// A long pinned column tends to the infinite one from above.
    #[test]
    fn long_column_tends_to_the_infinite_one() {
        let k = 300.0;
        let (p_inf, wave) = infinite(EI, k).unwrap();
        for factor in [3.3, 10.7, 41.2] {
            let (p, _) = pinned(EI, k, factor * wave).unwrap();
            assert!(p >= p_inf * (1.0 - FLOAT_EXACT), "{factor}");
            // integer half-waves: at most (x + 1/x)/2 - 1 with x = (m/m*)^2,
            // below 0.5/m* for m* = L/l >= 1
            assert!(p / p_inf - 1.0 < 0.5 / factor, "{factor}: {}", p / p_inf);
        }
    }
}
