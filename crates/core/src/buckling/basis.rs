//! One-dimensional trial functions of the Ritz series and Gauss-Legendre
//! quadrature.
//!
//! * sine series sin(n pi x/L), n = 1..N: zero at both ends (w of a simply
//!   supported edge, tangential displacements of Navier type);
//! * cosine series cos(n pi x/L), n = 0..N-1: free at both ends;
//! * clamped-clamped beam functions (w and w' zero at both ends): the
//!   free-vibration modes of a clamped Euler-Bernoulli beam,
//!   phi = cosh t - cos t - sigma (sinh t - sin t), t = beta x/L,
//!   cos beta cosh beta = 1, sigma = (cosh beta - cos beta)/(sinh beta -
//!   sin beta) (R. D. Blevins, *Formulas for Natural Frequency and Mode
//!   Shape*, Van Nostrand 1979, table 8-1; used as Ritz functions for
//!   clamped plates by Warburton 1954 and Leissa, *Vibration of Plates*,
//!   NASA SP-160, 1969);
//! * periodic pair cos(k x), sin(k x) over one wavelength (infinitely long
//!   panel: the energy per wavelength).

use crate::consts::PI;

/// Kind of a one-dimensional function family.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Family {
    Sine,
    Cosine,
    ClampedBeam,
    /// cos(k x), sin(k x) with the wave number k [1/mm].
    Periodic {
        wave_number: f64,
    },
}

/// Values of the functions of a family at quadrature points:
/// `values[d][point][function]`, d = 0, 1, 2 (derivative order).
#[derive(Clone, Debug)]
pub struct Tabulated {
    pub count: usize,
    pub values: [Vec<Vec<f64>>; 3],
}

/// Root beta_n of cos(beta) cosh(beta) = 1 (n = 1, 2, ...), Newton from
/// the asymptote (2n + 1) pi/2 on f = cos(beta) - 1/cosh(beta).
pub fn beam_root(n: usize) -> f64 {
    let mut beta = (2.0 * n as f64 + 1.0) * PI / 2.0;
    for _ in 0..50 {
        let f = beta.cos() - 1.0 / beta.cosh();
        let df = -beta.sin() + beta.tanh() / beta.cosh();
        let step = f / df;
        beta -= step;
        if step.abs() < 1e-15 * beta {
            break;
        }
    }
    beta
}

/// Clamped-clamped beam function n (1-based) and its first two
/// derivatives with respect to xi = x/L, in the cancellation-free form
/// phi = e^-t + (1 - sigma) sinh t - cos t + sigma sin t.
fn beam_function(n: usize, xi: f64) -> [f64; 3] {
    let beta = beam_root(n);
    let sigma_complement = (-(-beta).exp() - beta.sin() + beta.cos()) / (beta.sinh() - beta.sin());
    let sigma = 1.0 - sigma_complement;
    let t = beta * xi;
    let (e, sh, ch, s, c) = ((-t).exp(), t.sinh(), t.cosh(), t.sin(), t.cos());
    [
        e + sigma_complement * sh - c + sigma * s,
        beta * (-e + sigma_complement * ch + s + sigma * c),
        beta * beta * (e + sigma_complement * sh + c - sigma * s),
    ]
}

/// Tabulate `count` functions of `family` on [0, length] at `points`
/// (periodic: `count` is ignored, the pair cos, sin).
pub fn tabulate(family: Family, count: usize, length: f64, points: &[f64]) -> Tabulated {
    let functions = match family {
        Family::Periodic { .. } => 2,
        _ => count,
    };
    let mut values: [Vec<Vec<f64>>; 3] = Default::default();
    for derivative in values.iter_mut() {
        *derivative = vec![vec![0.0; functions]; points.len()];
    }
    for (p, &x) in points.iter().enumerate() {
        for f in 0..functions {
            let v: [f64; 3] = match family {
                Family::Sine => {
                    let a = (f + 1) as f64 * PI / length;
                    let (s, c) = (a * x).sin_cos();
                    [s, a * c, -a * a * s]
                }
                Family::Cosine => {
                    let a = f as f64 * PI / length;
                    let (s, c) = (a * x).sin_cos();
                    [c, -a * s, -a * a * c]
                }
                Family::ClampedBeam => {
                    let [v0, v1, v2] = beam_function(f + 1, x / length);
                    [v0, v1 / length, v2 / (length * length)]
                }
                Family::Periodic { wave_number: k } => {
                    let (s, c) = (k * x).sin_cos();
                    if f == 0 {
                        [c, -k * s, -k * k * c]
                    } else {
                        [s, k * c, -k * k * s]
                    }
                }
            };
            for d in 0..3 {
                values[d][p][f] = v[d];
            }
        }
    }
    Tabulated {
        count: functions,
        values,
    }
}

/// Gauss-Legendre nodes and weights on [a, b] (n points; Newton iteration
/// on the Legendre polynomial, Golub-Welsch accuracy for n <= 100).
pub fn gauss_legendre(n: usize, a: f64, b: f64) -> (Vec<f64>, Vec<f64>) {
    let mut nodes = vec![0.0; n];
    let mut weights = vec![0.0; n];
    let (mid, half) = (0.5 * (a + b), 0.5 * (b - a));
    for i in 0..n.div_ceil(2) {
        let mut x = (PI * (i as f64 + 0.75) / (n as f64 + 0.5)).cos();
        let mut derivative = 1.0;
        for _ in 0..100 {
            let (mut p0, mut p1) = (1.0, x);
            for k in 2..=n {
                let p2 = ((2 * k - 1) as f64 * x * p1 - (k - 1) as f64 * p0) / k as f64;
                p0 = p1;
                p1 = p2;
            }
            if n == 1 {
                p0 = 1.0;
                p1 = x;
            }
            derivative = n as f64 * (x * p1 - p0) / (x * x - 1.0);
            let step = p1 / derivative;
            x -= step;
            if step.abs() < 1e-15 {
                break;
            }
        }
        let w = 2.0 / ((1.0 - x * x) * derivative * derivative);
        nodes[i] = mid - half * x;
        nodes[n - 1 - i] = mid + half * x;
        weights[i] = half * w;
        weights[n - 1 - i] = half * w;
    }
    (nodes, weights)
}

/// Uniform points over one period [0, period) with equal weights: exact
/// for trigonometric polynomials of degree below `n`.
pub fn periodic_rule(n: usize, period: f64) -> (Vec<f64>, Vec<f64>) {
    let h = period / n as f64;
    ((0..n).map(|i| (i as f64 + 0.5) * h).collect(), vec![h; n])
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Beam roots and orthonormality against the 9-digit tables of
    /// Blevins [-]: half a unit of the 9th digit is 5e-9 relative for roots
    /// of order 10; 1e-8 also covers the quadrature of the products.
    const TABLE_DIGITS: f64 = 1e-8;

    /// Slope of a clamped beam function at the end [-]: the cosh - cos
    /// terms of the higher modes cancel from ~1e4, so the rounding is
    /// ~1e-12 x 1e4 x mode factor; 1e-6 is still far below a real slope
    /// (of order 1 .. 10).
    const CLAMPED_END_SLOPE: f64 = 1e-6;

    /// Gauss-Legendre with 5 points against the exact integral of x^9 over
    /// 0..2 (102.4) [-]: exact up to rounding of a 5-term sum of values up
    /// to 512, i.e. ~1e-13; 1e-11 absolute.
    const QUADRATURE_ROUNDING: f64 = 1e-11;

    #[test]
    fn beam_roots_match_the_tables() {
        // Blevins table 8-1: 4.73004074, 7.85320462, 10.9956078, 14.1371655
        for (n, expected) in [(1, 4.730_040_745), (2, 7.853_204_624), (3, 10.995_607_838)] {
            assert!((beam_root(n) - expected).abs() < TABLE_DIGITS);
        }
        assert!((beam_root(4) - 14.137_165_491).abs() < TABLE_DIGITS);
    }

    #[test]
    fn beam_functions_are_clamped_and_orthogonal() {
        let (x, w) = gauss_legendre(60, 0.0, 1.0);
        let t = tabulate(Family::ClampedBeam, 8, 1.0, &[0.0, 1.0]);
        for f in 0..8 {
            for d in 0..2 {
                assert!(
                    t.values[d][0][f].abs() < TABLE_DIGITS
                        && t.values[d][1][f].abs() < CLAMPED_END_SLOPE
                );
            }
        }
        let t = tabulate(Family::ClampedBeam, 8, 1.0, &x);
        for i in 0..8 {
            for j in 0..8 {
                let product: f64 = (0..x.len())
                    .map(|p| w[p] * t.values[0][p][i] * t.values[0][p][j])
                    .sum();
                let expected = if i == j { 1.0 } else { 0.0 };
                assert!(
                    (product - expected).abs() < TABLE_DIGITS,
                    "{i} {j} {product}"
                );
            }
        }
    }

    #[test]
    fn gauss_integrates_polynomials() {
        let (x, w) = gauss_legendre(5, 0.0, 2.0);
        let integral: f64 = x.iter().zip(&w).map(|(x, w)| w * x.powi(9)).sum();
        assert!((integral - 2.0_f64.powi(10) / 10.0).abs() < QUADRATURE_ROUNDING);
    }
}
