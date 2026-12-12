//! Antisymmetric lift of the two panels of a surface (V-tail in sideslip
//! or with the rudder input) from the lifting-line solution of the
//! program, and its representation in the deck format.
//!
//! * The panels carry equal and opposite angles of attack +-alpha. The
//!   jump at the centre is split off analytically (the limit eta* -> 0 of
//!   [`alpha_jump_correction`]), the rest is solved with the Multhopp
//!   matrix of the surface ([`Wing::solve_lifting_line`]).
//! * K ([`antisymmetric_lift_ratio`]) = lift of one panel with opposite
//!   angles / lift of one panel with equal angles (Purser and Campbell,
//!   NACA Report 823, fig. 2, in eq. 7 and 8).
//! * An antisymmetric distribution of the deck (card ALA) is balanced by
//!   the program with the distribution of a steady roll (rolling moment
//!   zero), which a V-tail clamped to the fuselage does not do. The deck
//!   shows one panel only, so the circulation of that panel is entered as
//!   the symmetric distribution that has the same circulation on it
//!   ([`equivalent_symmetric_alpha`]): exact at every Multhopp station.
//!
//! Circulations are dimensionless (gamma = Gamma / (b V)) at the Multhopp
//! stations n = 1..16, theta_n = n pi/32, of the shown panel (index n - 1;
//! n = 16 is the centre).

use super::cores::Wing;
use super::wing_loads::alpha_jump_correction;
use crate::consts::{DEG_TO_RAD, MULTHOPP_M, PI};

/// Multhopp stations of one half span including the centre.
pub const HALF_STATIONS: usize = MULTHOPP_M / 2 + 1;

/// Quantity per Multhopp station of one panel.
pub type HalfSpan = [f64; HALF_STATIONS];

/// theta_n of the half-span index i = n - 1 [rad].
fn theta(i: usize) -> f64 {
    (i + 1) as f64 * PI / (MULTHOPP_M + 1) as f64
}

/// Dimensionless span station eta_n = cos(theta_n) of index i.
pub fn station_eta(i: usize) -> f64 {
    if i + 1 == HALF_STATIONS {
        0.0 // the centre exactly, not cos(pi/2) rounded
    } else {
        theta(i).cos()
    }
}

/// Symmetry of a distribution over both panels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PanelSymmetry {
    /// Equal angles on both panels.
    Equal,
    /// Opposite angles.
    Opposite,
}

/// Solve with the values of one panel mirrored (`sign` +1 or -1) to the
/// other one.
fn solve(wing: &Wing, alpha: &HalfSpan, sign: f64) -> HalfSpan {
    let mut full = [0.0; MULTHOPP_M];
    for i in 0..HALF_STATIONS {
        full[MULTHOPP_M - 1 - i] = sign * alpha[i];
        full[i] = alpha[i];
    }
    let gamma = wing.solve_lifting_line(&full);
    std::array::from_fn(|i| gamma[i])
}

/// Linear interpolation of the corner points at y (a jump: the outer
/// value).
fn polygon_at(points: &[(f64, f64)], y: f64) -> f64 {
    let Some(k) = points.iter().rposition(|p| p.0 <= y) else {
        return points.first().map_or(0.0, |p| p.1);
    };
    match points.get(k + 1) {
        Some(&(y1, a1)) => {
            let (y0, a0) = points[k];
            a0 + (a1 - a0) * (y - y0) / (y1 - y0)
        }
        None => points[k].1,
    }
}

/// Circulation of the centre jump from -1 to +1 rad at the index i: the
/// limit eta* -> 0 of [`alpha_jump_correction`] (antisymmetric),
/// gamma_s = (2/pi) eta ln[(1 + s)/(1 - s)], s = sin(theta); 0 at the
/// centre. INT_0^1 gamma_s d eta = 2/pi ([`CENTRE_JUMP_INTEGRAL`]).
fn centre_jump_shape(i: usize) -> f64 {
    if i + 1 == HALF_STATIONS {
        return 0.0;
    }
    let sin = theta(i).sin();
    station_eta(i) * ((1.0 + sin) / (1.0 - sin)).ln() * 2.0 / PI
}

/// Exact integral of [`centre_jump_shape`] over the panel [-]:
/// (2/pi) INT_0^1 s ln[(1 + s)/(1 - s)] ds = 2/pi.
const CENTRE_JUMP_INTEGRAL: f64 = 2.0 / PI;

/// Circulation of one panel for the polygon (y [m], alpha [deg]) on it,
/// equal or opposite on the other panel. `jump_eps`:
/// [`crate::params::NumParams::alpha_jump_eps`].
pub fn circulation(
    wing: &Wing,
    polygon: &[(f64, f64)],
    symmetry: PanelSymmetry,
    jump_eps: f64,
) -> HalfSpan {
    let opposite = symmetry == PanelSymmetry::Opposite;
    let half_span = wing.half_span_m;
    let chord: HalfSpan = std::array::from_fn(|i| wing.chord_at(station_eta(i) * half_span));
    let half_slope: HalfSpan = std::array::from_fn(|i| wing.lift_slope_at(station_eta(i)) / 2.0);
    let words: Vec<f64> = polygon.iter().flat_map(|p| [p.0, p.1]).collect();
    let jump = alpha_jump_correction(&words, half_span, opposite, &chord, &half_slope, jump_eps);
    // opposite angles: the jump 2 alpha(0) at the centre
    let centre = if opposite {
        polygon_at(polygon, 0.0) * DEG_TO_RAD
    } else {
        0.0
    };
    let mut alpha: HalfSpan = [0.0; HALF_STATIONS];
    let mut split: HalfSpan = [0.0; HALF_STATIONS];
    for i in 0..HALF_STATIONS {
        let eta = station_eta(i);
        split[i] = jump.gamma[i];
        alpha[i] = jump.rhs_rad[i];
        if opposite && i + 1 == HALF_STATIONS {
            // antisymmetric: zero circulation and angle at the centre
            split[i] = 0.0;
            alpha[i] = 0.0;
            continue;
        }
        alpha[i] += polygon_at(polygon, eta * half_span) * DEG_TO_RAD;
        if centre != 0.0 {
            let g = centre_jump_shape(i) * centre;
            split[i] += g;
            alpha[i] -= centre + g / wing.kappa_at(eta * half_span);
        }
    }
    let rest = solve(wing, &alpha, if opposite { -1.0 } else { 1.0 });
    std::array::from_fn(|i| rest[i] + split[i])
}

/// INT gamma d eta over the panel (the Multhopp quadrature of the lift
/// coefficient): panel load = q S (b^2/S) INT gamma d eta.
pub fn half_integral(gamma: &HalfSpan) -> f64 {
    quadrature(gamma, |_| 1.0)
}

/// Spanwise centre of the circulation, fraction of the half span; None for
/// a distribution without load.
pub fn load_center_eta(gamma: &HalfSpan) -> Option<f64> {
    let load = half_integral(gamma);
    (load != 0.0).then(|| quadrature(gamma, |eta| eta) / load)
}

fn quadrature(gamma: &HalfSpan, weight: impl Fn(f64) -> f64) -> f64 {
    let step = PI / (MULTHOPP_M + 1) as f64;
    (0..HALF_STATIONS)
        .map(|i| {
            let end = if i + 1 == HALF_STATIONS { 0.5 } else { 1.0 };
            end * gamma[i] * weight(station_eta(i)) * theta(i).sin() * step
        })
        .sum()
}

/// K = panel lift with opposite angles / panel lift with equal angles
/// (NACA Report 823, fig. 2). The kink of the circulation at the centre is
/// integrated in closed form: the quadrature of the 16 stations alone
/// gives 1 % less.
pub fn antisymmetric_lift_ratio(wing: &Wing, jump_eps: f64) -> f64 {
    let flat = [(0.0, 1.0), (wing.half_span_m, 1.0)];
    let kink = CENTRE_JUMP_INTEGRAL - half_integral(&std::array::from_fn(centre_jump_shape));
    let opposite = half_integral(&circulation(wing, &flat, PanelSymmetry::Opposite, jump_eps))
        + kink * DEG_TO_RAD;
    opposite / half_integral(&circulation(wing, &flat, PanelSymmetry::Equal, jump_eps))
}

/// The symmetric angle distribution [rad] at the Multhopp stations whose
/// circulation on the panel is `gamma`: the inverse of the symmetric
/// lifting-line solution.
pub fn equivalent_symmetric_alpha(wing: &Wing, gamma: &HalfSpan) -> HalfSpan {
    // gamma_i = SUM_j response[j][i] alpha_j
    let n = HALF_STATIONS;
    let mut matrix = vec![0.0; n * n];
    for j in 0..n {
        let mut unit = [0.0; HALF_STATIONS];
        unit[j] = 1.0;
        let response = solve(wing, &unit, 1.0);
        for i in 0..n {
            matrix[i * n + j] = response[i];
        }
    }
    let mut alpha = *gamma;
    super::cores::gauss(&mut matrix, &mut alpha, n, n);
    alpha
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::section::station_input::Planform;

    const EPS: f64 = 1e-6;

    fn trapezoid(aspect_ratio: f64, taper: f64) -> Wing {
        // half span 1, S = b^2/A = 4/A = root (1 + taper)
        let root = 4.0 / aspect_ratio / (1.0 + taper);
        Wing {
            half_span_m: 1.0,
            lift_slope_per_rad: 2.0 * PI,
            sweep_deg: 0.0,
            neutral_point_chord_frac: 0.25,
            planform: Planform::from_umr(&[0.0, root, 1.0, taper * root], &[0.0, 0.0, 1.0, 0.0]),
        }
    }

    /// Elliptic planform, opposite angles: the odd Fourier coefficients of
    /// the sign function solve the lifting-line equation in closed form.
    #[test]
    fn ellipse_against_the_fourier_series() {
        // chord c = c0 sin(theta), gamma = 2 SUM A_n sin(n theta);
        // elliptic wing: A_n (sin(theta) / kappa + n) with kappa_n =
        // a0 c / (4 b2) = k sin(theta): A_n (1/k' + n) sin(n theta) ...
        // for alpha = sign(cos theta): alpha sin(theta) = SUM_n s_n sin(n theta),
        // s_n = (2/pi) INT sign(cos t) sin t sin(n t) dt, n even:
        // s_n = (4/pi) INT_0^{pi/2} sin t sin(n t) dt = -(4/pi) n cos(n pi/2)/(n^2 - 1)
        // A_n (n + pi A / a0) = s_n; a0 = 2 pi: A_n = s_n / (n + A/2).
        // panel load INT_0^{pi/2} gamma sin dtheta; same for equal angles
        // with A_1 = 1 / (1 + A/2).
        let a = 5.0;
        let panel = |n: f64| -(n * (n * PI / 2.0).cos()) / (n * n - 1.0);
        let opposite: f64 = (1..20_000)
            .map(|k| {
                let n = 2.0 * k as f64;
                4.0 / PI * panel(n) / (n + a / 2.0) * panel(n)
            })
            .sum();
        let equal = 1.0 / (1.0 + a / 2.0) * PI / 4.0;
        let series = opposite / equal;
        // the program: a planform that is an ellipse (tip ellipse over the
        // whole half span: chord c0 sqrt(1 - eta^2)), from chord pairs
        let c0 = 4.0 / a * 4.0 / PI / 2.0;
        let mut chords = Vec::new();
        let mut edges = Vec::new();
        for i in (0..HALF_STATIONS).rev() {
            chords.extend([station_eta(i), c0 * theta(i).sin()]);
            edges.extend([station_eta(i), 0.0]);
        }
        chords.extend([1.0, 1e-6]);
        edges.extend([1.0, 0.0]);
        let wing = Wing {
            planform: Planform::from_umr(&chords, &edges),
            ..trapezoid(a, 1.0)
        };
        let k = antisymmetric_lift_ratio(&wing, EPS);
        assert!((k / series - 1.0).abs() < 6e-3, "{k} vs {series}");
    }

    #[test]
    fn ratio_against_naca_823() {
        for (a, taper, figure) in [(5.55, 0.39, 0.70), (3.70, 0.56, 0.67)] {
            let k = antisymmetric_lift_ratio(&trapezoid(a, taper), EPS);
            println!("A {a} taper {taper}: K = {k:.4}, NACA 823 fig. 2 {figure}");
            // the figure is for round tips and not from this lifting line:
            // deviation reported (docs/PROJECT.md), not tuned
            assert!((k / figure - 1.0).abs() < 0.06, "{k} vs {figure}");
        }
    }

    #[test]
    fn equivalent_distribution_reproduces_the_panel() {
        let wing = trapezoid(5.0, 0.5);
        let polygon = [
            (0.0, 3.0),
            (0.3, 3.0),
            (0.3, 8.0),
            (0.8, 8.0),
            (0.8, 0.0),
            (1.0, 0.0),
        ];
        let gamma = circulation(&wing, &polygon, PanelSymmetry::Opposite, EPS);
        let alpha = equivalent_symmetric_alpha(&wing, &gamma);
        let back = solve(&wing, &alpha, 1.0);
        for i in 0..HALF_STATIONS {
            assert!((gamma[i] - back[i]).abs() < 1e-12);
        }
        // the antisymmetric load lies further outboard than the symmetric
        let flat = [(0.0, 1.0), (1.0, 1.0)];
        let center = |s| load_center_eta(&circulation(&wing, &flat, s, EPS)).unwrap();
        assert!(center(PanelSymmetry::Opposite) > center(PanelSymmetry::Equal) + 0.05);
    }
}
