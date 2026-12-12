//! Beam of a control surface with its support reactions: the supports
//! carry the forces normal to the surface (overhangs on both sides
//! allowed); the moment about the hinge line goes into the actuator
//! (hinges) or into the supports (tracks). Two hinges are statically
//! determinate ([`Beam::solve`]); the reactions of every other arrangement
//! come from `supports.rs` ([`Beam::with_reactions`]).
//!
//! Loads are elements at span stations y: a force F [N] (normal to the
//! surface, positive towards its upper side) and a moment T [N m] about
//! the hinge line (positive: an upward force behind the hinge line). The
//! cut loads at a station s are those of the outboard part, as the wing
//! deck's Q, MB, MD (from the tip inwards):
//!
//! * Q(s) = SUM_{y_i > s} F_i,
//! * M(s) = SUM_{y_i > s} F_i (y_i - s),
//! * T(s) = SUM_{y_i > s} T_i,
//!
//! including the hinge and actuator reactions, so all three vanish at both
//! free ends. With the actuator at the inner hinge the inner overhang
//! carries the torsion of its own load with the opposite sense, the rest
//! of the surface the torsion accumulated from the outer end.

use crate::tolerance::SAME_POSITION_M;

/// A load element of the beam.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Element {
    /// Span station [m].
    pub y_m: f64,
    /// Force normal to the surface [N].
    pub force_n: f64,
    /// Moment about the hinge line [N m].
    pub moment_n_m: f64,
}

/// Cut loads at a station.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Cut {
    /// Shear force Q [N].
    pub shear_n: f64,
    /// Bending moment M [N m].
    pub bending_n_m: f64,
    /// Torsion moment T about the hinge line [N m].
    pub torsion_n_m: f64,
}

/// Side of a station with a concentrated load (support, actuator, mass
/// balance): the cut just inboard includes the element at s, the cut just
/// outboard does not.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    Inboard,
    Outboard,
}

/// Reactions of the supports on the surface.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Reactions {
    /// Force per support [N] (normal).
    pub forces_n: Vec<f64>,
    /// Moment per support about the hinge line [N m]; empty: hinges, the
    /// actuator holds the surface.
    pub moments_n_m: Vec<f64>,
}

/// The solved beam: loads and reactions.
#[derive(Clone, Debug, PartialEq)]
pub struct Beam {
    /// Reactions of the supports on the surface.
    pub reactions: Reactions,
    /// Moment of the loads about the hinge line [N m] (positive: the load
    /// tends to raise the trailing edge).
    pub hinge_moment_n_m: f64,
    /// Load elements and the reactions.
    elements: Vec<Element>,
}

impl Beam {
    /// Solve the support reactions of the load `elements` on the two hinges
    /// `hinge_y_m` (distinct) and the actuator at `actuator_y_m`:
    /// SUM F = 0, SUM F (y - y1) = 0 about the inner hinge, SUM T = 0.
    pub fn solve(elements: &[Element], hinge_y_m: [f64; 2], actuator_y_m: f64) -> Beam {
        let [y1, y2] = hinge_y_m;
        let total: f64 = elements.iter().map(|e| e.force_n).sum();
        let moment: f64 = elements.iter().map(|e| e.force_n * (e.y_m - y1)).sum();
        let r2 = -moment / (y2 - y1);
        let r1 = -total - r2;
        let reactions = Reactions {
            forces_n: vec![r1, r2],
            moments_n_m: Vec::new(),
        };
        Beam::with_reactions(elements, &hinge_y_m, reactions, actuator_y_m)
    }

    /// The beam of the load `elements` with known support `reactions` at
    /// `support_y_m`; without support moments the actuator at
    /// `actuator_y_m` carries the moment of the loads.
    pub fn with_reactions(
        elements: &[Element],
        support_y_m: &[f64],
        reactions: Reactions,
        actuator_y_m: f64,
    ) -> Beam {
        let torque: f64 = elements.iter().map(|e| e.moment_n_m).sum();
        let mut all = elements.to_vec();
        for (k, (&y_m, &force_n)) in support_y_m.iter().zip(&reactions.forces_n).enumerate() {
            all.push(Element {
                y_m,
                force_n,
                moment_n_m: reactions.moments_n_m.get(k).copied().unwrap_or(0.0),
            });
        }
        if reactions.moments_n_m.is_empty() {
            all.push(Element {
                y_m: actuator_y_m,
                force_n: 0.0,
                moment_n_m: -torque,
            });
        }
        Beam {
            reactions,
            hinge_moment_n_m: torque,
            elements: all,
        }
    }

    /// All elements: the loads, the support reactions and the actuator
    /// moment (a self-equilibrated set on the surface).
    pub fn elements(&self) -> &[Element] {
        &self.elements
    }

    /// Cut loads at station `y` on the given side of a concentrated load.
    pub fn cut(&self, y: f64, side: Side) -> Cut {
        let mut cut = Cut::default();
        for e in &self.elements {
            let outboard = match side {
                Side::Inboard => e.y_m > y - SAME_POSITION_M,
                Side::Outboard => e.y_m > y + SAME_POSITION_M,
            };
            if outboard {
                cut.shear_n += e.force_n;
                cut.bending_n_m += e.force_n * (e.y_m - y);
                cut.torsion_n_m += e.moment_n_m;
            }
        }
        cut
    }

    /// Diagram points (y, cut) at the `stations` (increasing): at a station
    /// with a concentrated load both sides (inboard first), else one point.
    pub fn diagram(&self, stations: &[f64]) -> Vec<(f64, Cut)> {
        let mut points = Vec::new();
        for &y in stations {
            let inboard = self.cut(y, Side::Inboard);
            let outboard = self.cut(y, Side::Outboard);
            points.push((y, inboard));
            if inboard != outboard {
                points.push((y, outboard));
            }
        }
        points
    }
}

/// Strip boundaries over [y0, y1]: every break (hinges, actuator, point
/// loads) is a boundary, each interval is divided into equal strips no
/// wider than `max_width_m`.
pub fn strip_boundaries(y0: f64, y1: f64, breaks: &[f64], max_width_m: f64) -> Vec<f64> {
    let mut knots: Vec<f64> = vec![y0, y1];
    knots.extend(breaks.iter().copied().filter(|&y| y > y0 && y < y1));
    knots.sort_by(f64::total_cmp);
    knots.dedup_by(|a, b| (*a - *b).abs() < SAME_POSITION_M);
    let mut out = vec![knots[0]];
    for w in knots.windows(2) {
        let n = ((w[1] - w[0]) / max_width_m).ceil().max(1.0) as usize;
        for k in 1..=n {
            out.push(w[0] + (w[1] - w[0]) * k as f64 / n as f64);
        }
    }
    out
}

/// Elements of a distributed load: per strip the resultant of the force
/// per length `force_per_m(y)` and the moment per length
/// `moment_per_m(y)` at the strip midpoint (midpoint rule; exact for
/// constant loads, second order otherwise).
pub fn distributed(
    boundaries: &[f64],
    force_per_m: impl Fn(f64) -> f64,
    moment_per_m: impl Fn(f64) -> f64,
) -> Vec<Element> {
    boundaries
        .windows(2)
        .map(|w| {
            let (y, width) = (0.5 * (w[0] + w[1]), w[1] - w[0]);
            Element {
                y_m: y,
                force_n: force_per_m(y) * width,
                moment_n_m: moment_per_m(y) * width,
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tolerance::{FLOAT_EXACT, ROUNDING_NOISE};

    fn uniform(length: f64, w: f64, t: f64) -> (Vec<f64>, Vec<Element>) {
        let b = strip_boundaries(0.0, length, &[0.1, 0.2071, 0.7929, 0.5], 0.001);
        let e = distributed(&b, |_| w, |_| t);
        (b, e)
    }

    /// Simply supported at the ends: R = wL/2, M_mid = wL^2/8, Q = 0 at
    /// midspan.
    #[test]
    fn simply_supported_uniform_load() {
        let (_, e) = uniform(1.0, 100.0, 0.0);
        let beam = Beam::solve(&e, [0.0, 1.0], 0.0);
        assert!((beam.reactions.forces_n[0] + 50.0).abs() < ROUNDING_NOISE);
        assert!((beam.reactions.forces_n[1] + 50.0).abs() < ROUNDING_NOISE);
        let mid = beam.cut(0.5, Side::Outboard);
        assert!(mid.shear_n.abs() < ROUNDING_NOISE);
        assert!((mid.bending_n_m + 12.5).abs() < ROUNDING_NOISE, "{mid:?}");
        // free of load at both ends
        let end = beam.cut(1.0, Side::Outboard);
        assert!(end.shear_n.abs() < FLOAT_EXACT && end.bending_n_m.abs() < FLOAT_EXACT);
    }

    /// Overhang a = L/(2 + 2 sqrt 2) = 0.2071 L on both sides: the hinge
    /// moments w a^2/2 equal the span moment w (L - 2a)^2/8 - w a^2/2.
    #[test]
    fn optimal_overhang_equal_moments() {
        let a = 1.0 / (2.0 + 2.0 * 2f64.sqrt());
        let b = strip_boundaries(0.0, 1.0, &[a, 1.0 - a, 0.5], 0.0005);
        let e = distributed(&b, |_| 100.0, |_| 0.0);
        let beam = Beam::solve(&e, [a, 1.0 - a], a);
        let hinge = beam.cut(a, Side::Inboard).bending_n_m;
        let mid = beam.cut(0.5, Side::Outboard).bending_n_m;
        assert!(
            (hinge - 100.0 * a * a / 2.0).abs() < ROUNDING_NOISE,
            "{hinge}"
        );
        assert!(
            (hinge.abs() - mid.abs()).abs() < ROUNDING_NOISE,
            "{hinge} {mid}"
        );
        // overhang without load beyond the hinge: shear jumps by R
        let jump = beam.cut(a, Side::Outboard).shear_n - beam.cut(a, Side::Inboard).shear_n;
        assert!((jump + beam.reactions.forces_n[0]).abs() < ROUNDING_NOISE);
    }

    /// Torsion: uniform moment t, actuator at the inner hinge y_a = 0.2:
    /// outboard of the actuator T(s) = t (L - s); inboard of it the inner
    /// overhang carries its own part with the opposite sense, -t s.
    #[test]
    fn torsion_piecewise_to_the_actuator() {
        let (_, e) = uniform(1.0, 0.0, 10.0);
        let beam = Beam::solve(&e, [0.2071, 0.7929], 0.2071);
        assert!((beam.hinge_moment_n_m - 10.0).abs() < ROUNDING_NOISE);
        let t = |s: f64, side| beam.cut(s, side).torsion_n_m;
        assert!((t(0.5, Side::Outboard) - 5.0).abs() < ROUNDING_NOISE);
        assert!((t(0.2071, Side::Outboard) - 10.0 * 0.7929).abs() < ROUNDING_NOISE);
        assert!((t(0.2071, Side::Inboard) + 10.0 * 0.2071).abs() < ROUNDING_NOISE);
        assert!((t(0.1, Side::Outboard) + 1.0).abs() < ROUNDING_NOISE);
        assert!(t(1.0, Side::Outboard).abs() < FLOAT_EXACT);
    }

    /// Point load on an overhang: lever rule.
    #[test]
    fn point_load_on_the_overhang() {
        let e = [Element {
            y_m: 1.5,
            force_n: -10.0,
            moment_n_m: 0.0,
        }];
        let beam = Beam::solve(&e, [0.0, 1.0], 0.0);
        // R2 = 10 * 1.5 = 15 up, R1 = -5
        assert!((beam.reactions.forces_n[1] - 15.0).abs() < FLOAT_EXACT);
        assert!((beam.reactions.forces_n[0] + 5.0).abs() < FLOAT_EXACT);
        assert!((beam.cut(1.0, Side::Outboard).bending_n_m + 5.0).abs() < FLOAT_EXACT);
        let diagram = beam.diagram(&[0.0, 0.5, 1.0, 1.5]);
        assert_eq!(diagram.len(), 7);
    }
}
