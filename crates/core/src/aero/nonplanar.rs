//! Non-planar lifting line (one-row vortex lattice) of a wing with fins on
//! its tips, mirrored in the plane y = 0.
//!
//! Every strip carries a horseshoe vortex: bound vortex on the quarter-chord
//! line, trailing legs parallel to the flow (+x) to infinity; the flow is
//! tangential at one control point behind it. References: J. Weissinger,
//! "The Lift Distribution of Swept-Back Wings", NACA TM 1120, 1947 (control
//! points on the three-quarter-chord line); J. A. Blackwell, "A Finite-Step
//! Method for Calculation of Theoretical Load Distributions for Arbitrary
//! Lifting-Surface Arrangements at Subsonic Speeds", NASA TN D-5335, 1969
//! (the same for non-planar arrangements with end plates and winglets);
//! J. Katz, A. Plotkin, "Low-Speed Aerodynamics", ch. 12. Incompressible,
//! linear, no rolling-up of the wake, no fuselage.

use crate::consts::PI;

type Vec3 = [f64; 3];

/// Distance of a control point from a vortex line below which the line
/// induces nothing [m]: a point on the line itself (collinear strips).
const CORE_RADIUS_M: f64 = 1e-9;

/// Lift slope of the flat plate [1/rad]: with it the control point lies half
/// a chord behind the bound vortex.
const FLAT_PLATE_LIFT_SLOPE: f64 = 2.0 * PI;

/// One strip of the right half. The bound vortex runs from `a` to `b`: up
/// the wing span and on up the fin, so that a positive circulation lifts
/// along the normal of both.
#[derive(Clone, Copy, Debug)]
pub struct Strip {
    /// Inner and outer end of the bound vortex (quarter-chord line) [m].
    pub a: Vec3,
    pub b: Vec3,
    /// Chord at the middle of the strip [m].
    pub chord_m: f64,
    /// Unit normal: direction of the lift.
    pub normal: Vec3,
    /// Lift slope of the profile [1/rad].
    pub lift_slope_per_rad: f64,
}

impl Strip {
    /// Point of action of the strip load (middle of the bound vortex).
    pub fn center(&self) -> Vec3 {
        std::array::from_fn(|k| 0.5 * (self.a[k] + self.b[k]))
    }

    /// Strip width across the flow [m].
    pub fn width_m(&self) -> f64 {
        (self.b[1] - self.a[1]).hypot(self.b[2] - self.a[2])
    }

    /// Control point: a/(4 pi) chords behind the bound vortex, half a chord
    /// for the flat plate. A strip in plane flow then has the lift slope a.
    fn control(&self) -> Vec3 {
        let mut p = self.center();
        p[0] += 0.5 * self.chord_m * self.lift_slope_per_rad / FLAT_PLATE_LIFT_SLOPE;
        p
    }
}

/// Symmetry of the loads about the plane y = 0.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Symmetry {
    /// Equal loads on both halves (along the mirrored normals).
    Symmetric,
    /// Opposite loads on the two halves.
    Antisymmetric,
}

/// Solved lattice: loads per dynamic pressure for unit angles at each strip.
#[derive(Clone, Debug)]
pub struct Lattice {
    pub strips: Vec<Strip>,
    symmetric: Vec<Vec<f64>>,
    antisymmetric: Vec<Vec<f64>>,
}

impl Lattice {
    /// None for an empty or degenerate arrangement.
    pub fn new(strips: Vec<Strip>) -> Option<Lattice> {
        let influence = |sign: f64| -> Vec<Vec<f64>> {
            strips
                .iter()
                .map(|at| {
                    let p = at.control();
                    let mirrored = [p[0], -p[1], p[2]];
                    strips
                        .iter()
                        .map(|s| {
                            let v = horseshoe(s, p);
                            let m = horseshoe(s, mirrored);
                            // mirror image of the vortex: v'(p) = M v(M p)
                            -(dot(v, at.normal) + sign * dot([m[0], -m[1], m[2]], at.normal))
                        })
                        .collect()
                })
                .collect()
        };
        Some(Lattice {
            symmetric: inverse(influence(1.0))?,
            antisymmetric: inverse(influence(-1.0))?,
            strips,
        })
    }

    /// Load of every strip along its normal, divided by the dynamic
    /// pressure [m^2], for the local angles of attack `alpha_rad`.
    pub fn loads(&self, alpha_rad: &[f64], symmetry: Symmetry) -> Vec<f64> {
        let inverse = match symmetry {
            Symmetry::Symmetric => &self.symmetric,
            Symmetry::Antisymmetric => &self.antisymmetric,
        };
        inverse
            .iter()
            .zip(&self.strips)
            .map(|(row, strip)| {
                // Kutta-Joukowski: F / q = 2 Gamma / V * width
                let circulation: f64 = row.iter().zip(alpha_rad).map(|(a, b)| a * b).sum();
                2.0 * circulation * strip.width_m()
            })
            .collect()
    }
}

/// Angle of attack [rad] induced at the control points of the strips `at`
/// by the symmetric loads `loads_m2` (per dynamic pressure, right half) of
/// the strips `from` and their mirror image; upwash positive.
pub fn induced_angles(from: &[Strip], loads_m2: &[f64], at: &[Strip]) -> Vec<f64> {
    at.iter()
        .map(|target| {
            let p = target.control();
            let mirrored = [p[0], -p[1], p[2]];
            from.iter()
                .zip(loads_m2)
                .map(|(strip, load)| {
                    let v = horseshoe(strip, p);
                    let m = horseshoe(strip, mirrored);
                    let sum = [v[0] + m[0], v[1] - m[1], v[2] + m[2]];
                    dot(sum, target.normal) * load / (2.0 * strip.width_m())
                })
                .sum()
        })
        .collect()
}

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    std::array::from_fn(|k| a[k] - b[k])
}

/// Velocity at `p` of the horseshoe of a strip with unit circulation:
/// from +x infinity to `a`, along the bound vortex to `b`, back to +x
/// infinity (Biot-Savart).
fn horseshoe(strip: &Strip, p: Vec3) -> Vec3 {
    let (r1, r2) = (sub(p, strip.a), sub(p, strip.b));
    let (d1, d2) = (dot(r1, r1).sqrt(), dot(r2, r2).sqrt());
    let mut v = [0.0; 3];
    let c = cross(r1, r2);
    let c2 = dot(c, c);
    let length2 = dot(sub(strip.b, strip.a), sub(strip.b, strip.a));
    if c2 > (CORE_RADIUS_M * CORE_RADIUS_M) * length2 {
        let r0 = sub(strip.b, strip.a);
        let k = (dot(r0, r1) / d1 - dot(r0, r2) / d2) / (4.0 * PI * c2);
        v = c.map(|x| x * k);
    }
    // semi-infinite legs along +x: e x r (1 + r_x/|r|) / (4 pi d^2)
    for (r, d, sign) in [(r1, d1, -1.0), (r2, d2, 1.0)] {
        let d_perp2 = r[1] * r[1] + r[2] * r[2];
        if d_perp2 > CORE_RADIUS_M * CORE_RADIUS_M {
            let k = sign * (1.0 + r[0] / d) / (4.0 * PI * d_perp2);
            v[1] -= k * r[2];
            v[2] += k * r[1];
        }
    }
    v
}

/// Inverse by Gauss-Jordan elimination with column pivoting; None if
/// singular.
fn inverse(mut a: Vec<Vec<f64>>) -> Option<Vec<Vec<f64>>> {
    let n = a.len();
    if n == 0 {
        return None;
    }
    let mut inv: Vec<Vec<f64>> = (0..n)
        .map(|i| (0..n).map(|j| if i == j { 1.0 } else { 0.0 }).collect())
        .collect();
    for k in 0..n {
        let pivot = (k..n).max_by(|&i, &j| a[i][k].abs().total_cmp(&a[j][k].abs()))?;
        if !a[pivot][k].is_normal() {
            return None;
        }
        a.swap(k, pivot);
        inv.swap(k, pivot);
        let f = 1.0 / a[k][k];
        a[k].iter_mut()
            .chain(inv[k].iter_mut())
            .for_each(|v| *v *= f);
        let (row, inv_row) = (a[k].clone(), inv[k].clone());
        for i in (0..n).filter(|&i| i != k) {
            let f = a[i][k];
            for j in 0..n {
                a[i][j] -= f * row[j];
                inv[i][j] -= f * inv_row[j];
            }
        }
    }
    Some(inv)
}

#[cfg(test)]
mod tests {
    use super::*;

    const UP: Vec3 = [0.0, 0.0, 1.0];

    /// Edge stations 0 ... 1, dense at 1 (and at 0 with `both`).
    fn edges(n: usize, both: bool) -> Vec<f64> {
        (0..=n)
            .map(|k| k as f64 / n as f64)
            .map(|t| {
                if both {
                    0.5 * (1.0 - (PI * t).cos())
                } else {
                    (0.5 * PI * t).sin()
                }
            })
            .collect()
    }

    /// Trapezoidal half wing (half span, root and tip chord, sweep offset of
    /// the tip quarter-chord point) with a plate of height `h` up and, with
    /// `down`, also below the tip.
    fn wing(b2: f64, root: f64, tip: f64, dx: f64, h: f64) -> (Vec<Strip>, usize) {
        let mut strips = Vec::new();
        for w in edges(40, false).windows(2) {
            strips.push(Strip {
                a: [dx * w[0], b2 * w[0], 0.0],
                b: [dx * w[1], b2 * w[1], 0.0],
                chord_m: root + (tip - root) * 0.5 * (w[0] + w[1]),
                normal: UP,
                lift_slope_per_rad: 2.0 * PI,
            });
        }
        let n = strips.len();
        if h > 0.0 {
            for w in edges(30, true).windows(2) {
                strips.push(Strip {
                    a: [dx, b2, h * w[0]],
                    b: [dx, b2, h * w[1]],
                    chord_m: tip,
                    normal: [0.0, -1.0, 0.0],
                    lift_slope_per_rad: 2.0 * PI,
                });
            }
        }
        (strips, n)
    }

    fn slope(strips: Vec<Strip>, n: usize, half_area: f64) -> (f64, Vec<f64>) {
        let alpha: Vec<f64> = strips.iter().map(|s| s.normal[2]).collect();
        let loads = Lattice::new(strips)
            .unwrap()
            .loads(&alpha, Symmetry::Symmetric);
        (loads[..n].iter().sum::<f64>() / half_area, loads)
    }

    /// Warren 12 planform (A = 2 sqrt 2, taper 1/3, leading-edge sweep
    /// 53.54 deg), the usual test case of vortex lattices: CL_alpha =
    /// 2.743/rad with a fine lattice. One row gives it within 3 %.
    #[test]
    fn warren_12_lift_slope() {
        let b2 = 2f64.sqrt();
        let quarter = b2 * 53.54f64.to_radians().tan() + 0.25 * (0.5 - 1.5);
        let (strips, n) = wing(b2, 1.5, 0.5, quarter, 0.0);
        let (a, _) = slope(strips, n, b2);
        assert!((a / 2.743 - 1.0).abs() < 0.03, "{a}");
    }

    /// Trefftz plane: with the wash of the wake constant times the normal's
    /// vertical part (Munk) the induced drag is the smallest; the lift per
    /// wash then gives the span efficiency against the plane wing. Upward
    /// winglets of height h/b = 0.2: e = 1.41 (I. Kroo, J. McMasters,
    /// S. C. Smith, "Highly Nonplanar Lifting Systems", in: Transportation
    /// Beyond 2000, NASA 1996, NTRS 19960023622, p. 346, figure "Span
    /// Efficiency of Various Nonplanar Shapes", height/span = 0.2).
    #[test]
    fn winglet_span_efficiency() {
        // far behind the wing only the trailing legs act
        const FAR_M: f64 = 1e5;
        let lift_per_wash = |h: f64| {
            let (strips, _) = wing(0.5, 0.1, 0.1, 0.0, h);
            let rows: Vec<Vec<f64>> = strips
                .iter()
                .map(|at| {
                    let mut p = at.center();
                    p[0] += FAR_M;
                    let m = [p[0], -p[1], p[2]];
                    strips
                        .iter()
                        .map(|s| {
                            let (v, w) = (horseshoe(s, p), horseshoe(s, m));
                            -dot(
                                std::array::from_fn(|k| v[k] + [1.0, -1.0, 1.0][k] * w[k]),
                                at.normal,
                            )
                        })
                        .collect()
                })
                .collect();
            let inverse = inverse(rows).unwrap();
            let wash: Vec<f64> = strips.iter().map(|s| s.normal[2]).collect();
            inverse
                .iter()
                .zip(&strips)
                .map(|(row, s)| {
                    let circulation: f64 = row.iter().zip(&wash).map(|(a, b)| a * b).sum();
                    circulation * s.width_m() * s.normal[2]
                })
                .sum::<f64>()
        };
        let e = lift_per_wash(0.2) / lift_per_wash(0.0);
        assert!((e / 1.41 - 1.0).abs() < 0.02, "{e}");
        // plane wing: elliptic circulation, sum = pi b^2 / 8 per half and
        // unit wash (Gamma_0 = b w with the wash w of the far wake)
        let plain = lift_per_wash(0.0);
        assert!((plain / (PI / 8.0) - 1.0).abs() < 0.03, "{plain}");
    }

    /// The plates raise the lift of the wing, by less than the same area
    /// laid out flat as a span extension.
    #[test]
    fn end_plates_raise_the_lift_slope() {
        for (b2, h) in [(2.0, 0.4), (3.0, 0.6)] {
            let (strips, n) = wing(b2, 1.0, 1.0, 0.0, 0.0);
            let (plain, _) = slope(strips, n, b2);
            let (strips, n) = wing(b2, 1.0, 1.0, 0.0, h);
            let flat: Vec<Strip> = strips
                .iter()
                .map(|s| Strip {
                    a: [s.a[0], s.a[1] + s.a[2], 0.0],
                    b: [s.b[0], s.b[1] + s.b[2], 0.0],
                    normal: UP,
                    ..*s
                })
                .collect();
            let (plates, _) = slope(strips, n, b2);
            let (extended, _) = slope(flat, n, b2);
            assert!(
                plain < plates && plates < extended,
                "{plain} {plates} {extended}"
            );
        }
    }

    /// The plates are pressed inboard, the two halves mirror each other,
    /// and the antisymmetric case loads both plates to the same side.
    #[test]
    fn plate_loads_point_inboard_and_balance() {
        let (strips, n) = wing(3.0, 1.0, 1.0, 0.5, 0.8);
        let (_, loads) = slope(strips.clone(), n, 3.0);
        let plate: f64 = loads[n..].iter().sum();
        assert!(plate > 0.0);
        // explicit left half: the same solution without the mirror terms
        let full: Vec<Strip> = strips
            .iter()
            .map(|s| Strip {
                a: [s.b[0], -s.b[1], s.b[2]],
                b: [s.a[0], -s.a[1], s.a[2]],
                normal: [s.normal[0], -s.normal[1], s.normal[2]],
                ..*s
            })
            .chain(strips.iter().copied())
            .collect();
        let rows: Vec<Vec<f64>> = full
            .iter()
            .map(|at| {
                full.iter()
                    .map(|s| -dot(horseshoe(s, at.control()), at.normal))
                    .collect()
            })
            .collect();
        let inverse = inverse(rows).unwrap();
        let load = |i: usize| -> f64 {
            2.0 * full[i].width_m()
                * inverse[i]
                    .iter()
                    .zip(&full)
                    .map(|(a, s)| a * s.normal[2])
                    .sum::<f64>()
        };
        let m = strips.len();
        let mut side = 0.0;
        for i in 0..m {
            assert!((load(i) - load(m + i)).abs() < 1e-9);
            assert!((load(m + i) - loads[i]).abs() < 1e-9);
            side += load(i) * full[i].normal[1] + load(m + i) * full[m + i].normal[1];
        }
        assert!(side.abs() < 1e-9);
        // sideslip: onset normal to the plates
        let beta: Vec<f64> = strips.iter().map(|s| -s.normal[1]).collect();
        let lateral = Lattice::new(strips)
            .unwrap()
            .loads(&beta, Symmetry::Antisymmetric);
        assert!(lateral[n..].iter().sum::<f64>() > 0.0);
    }
}
