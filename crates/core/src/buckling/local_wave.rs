//! Smallest load factor of a plane buckling wave under the local load of a
//! panel: a cheap value from below for panels whose Ritz series converges
//! slowly (docs/BUCKLING.md "What does not converge").
//!
//! The panel is thought as an infinite wall with the stiffness, the curvature
//! and the load of one of its points; the wave w = cos(kx x + ky y) of least
//! load factor over all points and all wave numbers counts, with kx >= pi/a and
//! ky >= pi/b, since a supported panel has no longer waves. In a panel under a
//! load that varies, a buckle feels the mean of the load over its size and must
//! fulfil the edge conditions, so its factor is larger. For uniform N_x and
//! N_y on a simply supported orthotropic panel the value is the exact one but
//! for the integer number of waves. It is an estimate from below, not a strict
//! bound: in the comparison with about 3000 panels of the examples it was never
//! above the Ritz value.

use super::ritz::{LoadDistribution, Panel, PanelStiffness};
use crate::consts::PI;

/// Points of the search grid per direction of the wave numbers, evenly in
/// their logarithm [-]: neighbours differ by less than a third for the usual
/// ratio of 1000 between longest and shortest wave; the search around the best
/// point follows. Chosen by the port; more points cost time.
const GRID: usize = 28;
/// Halvings of the step in the search around the best grid point [-]: from a
/// third to 2e-5 in ln k, where the factor, flat at its minimum, is exact to
/// rounding. Chosen by the port.
const HALVINGS: usize = 14;
/// Shortest wave (half-wavelength) in bending thicknesses sqrt(12 D11/A11)
/// [-]. A sandwich tends to shear crimping with short waves; at this length it
/// is within 0.1 % of it, shorter ones change nothing. Chosen by the port.
const SHORTEST_WAVE_PER_THICKNESS: f64 = 0.2;

/// Stiffness K(kx, ky) [N/mm^3] of an infinite wall against the wave w =
/// cos(kx x + ky y): the wave buckles under the load N at K = -k N k. The
/// amplitudes of u, v and the rotations take the values of least energy. None:
/// a mode without stiffness.
fn wave_stiffness(s: &PanelStiffness, curvature: f64, kx: f64, ky: f64) -> Option<f64> {
    // amplitudes of the generalized strains (rows: eps, kappa, gamma as in
    // the Ritz model) per amplitude of (w, u, v, psi_x, psi_y)
    let shear = s.transverse_shear;
    let mut strain = [[0.0; 5]; 8];
    strain[0][1] = kx;
    strain[1][2] = ky;
    strain[1][0] = curvature;
    strain[2][1] = ky;
    strain[2][2] = kx;
    let n = if shear.is_some() {
        strain[3][3] = kx;
        strain[4][4] = ky;
        strain[5][3] = ky;
        strain[5][4] = kx;
        strain[6][0] = -kx;
        strain[6][3] = 1.0;
        strain[7][0] = -ky;
        strain[7][4] = 1.0;
        5
    } else {
        strain[3][0] = kx * kx;
        strain[4][0] = ky * ky;
        strain[5][0] = 2.0 * kx * ky;
        3
    };
    let c = |r: usize, q: usize| -> f64 {
        match (r, q) {
            (0..=2, 0..=2) => s.a[r][q],
            (0..=2, 3..=5) => s.b[r][q - 3],
            (3..=5, 0..=2) => s.b[q][r - 3],
            (3..=5, 3..=5) => s.d[r - 3][q - 3],
            (6, 6) => shear.map_or(0.0, |v| v[0]),
            (7, 7) => shear.map_or(0.0, |v| v[1]),
            (6, 7) | (7, 6) => shear.map_or(0.0, |v| v[2]),
            _ => 0.0,
        }
    };
    let mut k = [[0.0; 5]; 5];
    for r in 0..8 {
        for q in 0..8 {
            let value = c(r, q);
            if value == 0.0 {
                continue;
            }
            for i in 0..n {
                for j in 0..n {
                    k[i][j] += strain[r][i] * value * strain[q][j];
                }
            }
        }
    }
    // eliminate the last unknowns
    for p in (1..n).rev() {
        if k[p][p] <= 0.0 {
            return None;
        }
        for i in 0..p {
            let f = k[i][p] / k[p][p];
            for j in 0..p {
                k[i][j] -= f * k[p][j];
            }
        }
    }
    Some(k[0][0])
}

/// Smallest load factor of a plane wave under the load of the piece ends of
/// `panel`; `longest_mm`: longest half-waves along x and y. None: no wave is
/// loaded in compression.
pub fn local_wave_factor(
    panel: &Panel,
    load: &LoadDistribution,
    longest_mm: [f64; 2],
) -> Option<f64> {
    let shortest = SHORTEST_WAVE_PER_THICKNESS * panel.bending_thickness_mm();
    if shortest <= 0.0 {
        return None;
    }
    // logarithms of the half-waves below the longest ones
    let range = longest_mm.map(|l| (l / shortest).ln().max(0.0));
    let factor = |[x, y]: [f64; 2], sign: f64| -> f64 {
        let (kx, ky) = (
            PI / longest_mm[0] * x.exp(),
            sign * PI / longest_mm[1] * y.exp(),
        );
        let mut smallest = f64::INFINITY;
        let mut known: Option<(&super::ritz::PanelPiece, f64)> = None;
        for (piece, l) in panel.pieces.iter().zip(&load.pieces) {
            let work = [0, 1]
                .map(|e| -(l.nx[e] * kx * kx + 2.0 * l.nxy[e] * kx * ky + l.ny[e] * ky * ky))
                .into_iter()
                .fold(0.0, f64::max);
            if work <= 0.0 {
                continue;
            }
            let stiffness = match known {
                Some((other, value))
                    if other.curvature_per_mm == piece.curvature_per_mm
                        && other.stiffness == piece.stiffness =>
                {
                    value
                }
                _ => {
                    wave_stiffness(&piece.stiffness, piece.curvature_per_mm, kx, ky).unwrap_or(0.0)
                }
            };
            known = Some((piece, stiffness));
            smallest = smallest.min(stiffness / work);
        }
        smallest
    };
    let step = range.map(|r| r / (GRID - 1) as f64);
    let mut best = (f64::INFINITY, [0.0; 2], 1.0);
    for sign in [1.0, -1.0] {
        for i in 0..GRID {
            for j in 0..GRID {
                let at = [step[0] * i as f64, step[1] * j as f64];
                let value = factor(at, sign);
                if value < best.0 {
                    best = (value, at, sign);
                }
            }
        }
    }
    if !best.0.is_finite() {
        return None;
    }
    let mut step = step;
    for _ in 0..HALVINGS {
        loop {
            let (before, [x, y], sign) = best;
            for dx in [-1.0, 0.0, 1.0] {
                for dy in [-1.0, 0.0, 1.0] {
                    let at = [
                        (x + dx * step[0]).clamp(0.0, range[0]),
                        (y + dy * step[1]).clamp(0.0, range[1]),
                    ];
                    let value = factor(at, sign);
                    if value < best.0 {
                        best = (value, at, sign);
                    }
                }
            }
            if best.0 >= before * (1.0 - SEARCH_TOLERANCE) {
                break;
            }
        }
        step = step.map(|s| 0.5 * s);
    }
    Some(best.0)
}

/// Relative gain below which the search halves its step [-]: far below any
/// effect on a margin; 0 could go in circles at rounding. Chosen by the port.
const SEARCH_TOLERANCE: f64 = 1e-9;

#[cfg(test)]
mod tests {
    use super::super::ritz::{self, Along, Edges, PanelPiece, Terms};
    use super::*;

    /// D [N mm], E t [N/mm] and core shear stiffness S [N/mm] of the wall.
    const BENDING: f64 = 615_384.6;
    const HOOPS: f64 = 35_000.0;
    const CORE: f64 = 480.0;

    /// Isotropic wall (nu = 0.3) with E t = [`HOOPS`] and D = [`BENDING`].
    fn panel(width_mm: f64, radius_mm: Option<f64>, core: Option<f64>) -> Panel {
        let plate = |d: f64| [[d, 0.3 * d, 0.0], [0.3 * d, d, 0.0], [0.0, 0.0, 0.35 * d]];
        Panel {
            pieces: vec![PanelPiece {
                width_mm,
                stiffness: PanelStiffness {
                    a: plate(HOOPS / 0.91),
                    b: [[0.0; 3]; 3],
                    d: plate(BENDING),
                    transverse_shear: core.map(|s| [s, s, 0.0]),
                },
                curvature_per_mm: radius_mm.map_or(0.0, |r| 1.0 / r),
            }],
            edges: Edges::SimplySupported,
        }
    }

    fn assert_close(value: Option<f64>, expected: f64) {
        let value = value.unwrap();
        assert!((value / expected - 1.0).abs() < 1e-3, "{value} {expected}");
    }

    /// Closed forms:
    /// * flat, compression, a = 3 b: 4 pi^2 D/b^2,
    /// * flat, long, shear: K/(2 kx ky) = D ky^2 (1 + x)^2/(2 x^(1/2)) with x =
    ///   (kx/ky)^2 is smallest at x = 1/3: 8 sqrt(3)/9 pi^2 D/b^2 (the plate:
    ///   5.35 pi^2 D/b^2),
    /// * cylinder R = 1 m in compression: N0 - N0^2/(4 S), N0 = 2 (D E t)^(1/2)/R
    ///   = 293.52: 248.65 N/mm,
    /// * a soft core in shear, S << pi^2 D/b^2: crimping, S.
    #[test]
    fn closed_forms() {
        let factor = |p: Panel, nx: f64, nxy: f64, longest: [f64; 2]| {
            local_wave_factor(&p, &LoadDistribution::uniform(1, nx, 0.0, nxy), longest)
        };
        let euler = PI * PI * BENDING / (500.0 * 500.0);
        let flat = |nx, nxy| factor(panel(500.0, None, None), nx, nxy, [1500.0, 500.0]);
        assert_close(flat(-1.0, 0.0), 4.0 * euler);
        assert_close(flat(0.0, 1.0), 8.0 * 3.0_f64.sqrt() / 9.0 * euler);
        assert_close(flat(0.0, -1.0), 8.0 * 3.0_f64.sqrt() / 9.0 * euler);
        assert_eq!(flat(1.0, 0.0), None);
        let shell = panel(3000.0, Some(1000.0), Some(CORE));
        assert_close(factor(shell, -1.0, 0.0, [3000.0; 2]), 248.65);
        let soft = panel(20.0, None, Some(1.0));
        assert_close(factor(soft, 0.0, 1.0, [20.0; 2]), 1.0);
    }

    /// Not above the converged Ritz value, for loads that vary over the width.
    #[test]
    fn below_the_ritz_value() {
        for (radius, width) in [(None, 500.0), (Some(1000.0), 900.0), (Some(400.0), 500.0)] {
            for core in [None, Some(CORE)] {
                let panel = panel(width, radius, core);
                for (nx, nxy) in [
                    ([-1.0, 1.0], [0.0; 2]),
                    ([0.0; 2], [1.0, 0.2]),
                    ([-1.0, 0.0], [0.5, 1.0]),
                ] {
                    let load = LoadDistribution {
                        pieces: vec![ritz::PieceLoad {
                            nx,
                            nxy,
                            ny: [0.0; 2],
                        }],
                    };
                    let along = Along::Finite { length_mm: 700.0 };
                    let terms = Terms {
                        along: 16,
                        across: 16,
                    };
                    let loads = [load];
                    let ritz = ritz::single_critical_factor(&panel, &loads, &[1.0], along, terms);
                    let local = local_wave_factor(&panel, &loads[0], [700.0, width]);
                    assert!(
                        local.unwrap() <= ritz.unwrap(),
                        "{local:?} {ritz:?} {radius:?}"
                    );
                }
            }
        }
    }
}
