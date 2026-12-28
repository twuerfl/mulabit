//! Coupling of the vortex lattice with the lift curves of the sections, for
//! the lift beyond the straight line and the first stall.
//!
//! Every strip gets an additional angle until the lattice and the lift curve of
//! its section give the same lift (alpha coupling; C. P. van Dam, "The
//! aerodynamic design of multi-element high-lift systems for transport
//! airplanes", Progress in Aerospace Sciences 38, 2002, and C. P. van Dam,
//! J. C. Vander Kam, J. K. Paris, "Design-Oriented High-Lift Methodology for
//! General Aviation and Civil Transport Aircraft", J. Aircraft 38, 2001):
//!
//! 1. c_l of the strip from the lattice, with the additional angle delta;
//! 2. effective angle of the section: alpha_e = c_l / a0 - delta;
//! 3. delta = delta + (c_l,curve(alpha_e) - c_l) / a, until both agree; a is a0
//!    or the steepest slope of the curve if that is larger. With a0 alone the
//!    step overshoots without end where a computed curve rises steeply.
//!
//! **Maximum lift** is the lift at which the first strip reaches the maximum
//! of its curve (critical-section method; R. F. Anderson, "Determination of the
//! Characteristics of Tapered Wings", NACA Report 572, 1936). Behind it the
//! solution is no longer unique and is not offered.
//!
//! **Limits:** no flow along the span (on swept wings it moves the first stall
//! towards the tip), no separation behind the first one.

use super::lattice::{Lattice, Symmetry};

/// Largest change of c_l between two iterations at the end [-].
const TOLERANCE: f64 = 1e-8;
/// Most iterations [-]; usual are 5 to 30.
const MAX_ITERATIONS: usize = 400;
/// Angle of attack [rad] within which the first stall is found.
const ANGLE_TOLERANCE_RAD: f64 = 1e-5;
/// Angle [rad] by which the critical strip may miss the maximum of its curve
/// at the first stall. More means that the iteration failed before the stall;
/// a tenth of a degree costs about 0.01 of c_l.
const STALL_TOLERANCE_RAD: f64 = 2e-3;

/// Lift curve of a section against the angle from zero lift.
#[derive(Clone, Debug, PartialEq)]
pub struct LiftCurve {
    /// (angle [rad], c_l), angle rising, c_l rising up to the maximum, which
    /// is the last point.
    points: Vec<(f64, f64)>,
}

impl LiftCurve {
    /// From points with rising angle [rad], counted from any line. The curve
    /// ends at its highest point, which the caller takes care to be the
    /// maximum; points before it that do not rise are left out. Without
    /// a point below zero lift the first two are drawn on to it. None if they
    /// are not in the lower half of the curve, or without lift.
    pub fn new(points: &[(f64, f64)]) -> Option<LiftCurve> {
        let mut rising: Vec<(f64, f64)> = Vec::new();
        for p in points {
            if rising.last().is_none_or(|last| p.1 > last.1) {
                rising.push(*p);
            }
        }
        let crossing = rising.windows(2).find(|w| w[0].1 <= 0.0 && w[1].1 > 0.0);
        let first = crossing.or_else(|| {
            let lowest = rising.windows(2).next()?;
            let top = rising[rising.len() - 1].1;
            (lowest[0].1 > 0.0 && lowest[1].1 < 0.5 * top).then_some(lowest)
        })?;
        let ((x0, y0), (x1, y1)) = (first[0], first[1]);
        let zero = x0 - y0 * (x1 - x0) / (y1 - y0);
        Some(LiftCurve {
            points: rising.iter().map(|(x, y)| (x - zero, *y)).collect(),
        })
    }

    /// Between two curves: `share` of the other one, over the angle relative
    /// to that of the maximum.
    pub fn between(&self, other: &LiftCurve, share: f64) -> LiftCurve {
        let (end, other_end) = (self.stall_angle_rad(), other.stall_angle_rad());
        let mix = |a: f64, b: f64| a + share * (b - a);
        let start = self.points[0].0.max(other.points[0].0);
        let angle = |k: usize| k as f64 / CURVE_STEPS as f64;
        let end_mixed = mix(end, other_end);
        let mut points = vec![(start, mix(self.lift(start), other.lift(start)))];
        points.extend((0..=CURVE_STEPS).map(|k| {
            let t = angle(k);
            let lift = mix(self.lift(t * end), other.lift(t * other_end));
            (t * end_mixed, lift)
        }));
        points.dedup_by(|b, a| b.0 <= a.0);
        LiftCurve { points }
    }

    pub fn stall_angle_rad(&self) -> f64 {
        self.points[self.points.len() - 1].0
    }

    pub fn maximum_lift(&self) -> f64 {
        self.points[self.points.len() - 1].1
    }

    /// Slope of the steepest piece [1/rad].
    fn steepest(&self) -> f64 {
        let pieces = self.points.windows(2);
        pieces
            .map(|w| (w[1].1 - w[0].1) / (w[1].0 - w[0].0))
            .fold(0.0, f64::max)
    }

    /// c_l at an angle from zero lift; straight on at both ends.
    pub fn lift(&self, angle_rad: f64) -> f64 {
        let last = self.points.len() - 1;
        let k = self.points.partition_point(|p| p.0 < angle_rad);
        let k = k.clamp(1, last);
        let ((x0, y0), (x1, y1)) = (self.points[k - 1], self.points[k]);
        y0 + (angle_rad - x0) * (y1 - y0) / (x1 - x0)
    }
}

/// Steps of a curve between two others from zero lift to the maximum [-].
const CURVE_STEPS: usize = 40;

/// The lattice with a lift curve per strip. A strip without one keeps the
/// straight line of the lattice and does not stall.
pub struct StripPolars<'a> {
    lattice: &'a Lattice,
    curves: Vec<Option<LiftCurve>>,
    /// c_l of every strip by 1 rad on one strip: `[row of the strip][from]`.
    response: Vec<Vec<f64>>,
    /// Box loads by 1 rad on one strip, with those on the fuselage.
    loads: Vec<Vec<f64>>,
}

/// A solution in symmetric flow.
#[derive(Clone, Debug, PartialEq)]
pub struct StripSolution {
    /// Box loads per dynamic pressure, as [`Lattice::loads`] [m^2].
    pub box_loads: Vec<f64>,
    /// c_l of the strips.
    pub lift_coefficients: Vec<f64>,
    /// Effective angles of the sections from zero lift [rad].
    pub effective_angles_rad: Vec<f64>,
}

impl<'a> StripPolars<'a> {
    /// `curves`: one entry per strip of the lattice, at its Mach number.
    pub fn new(lattice: &'a Lattice, curves: Vec<Option<LiftCurve>>) -> StripPolars<'a> {
        let strips = &lattice.strips;
        assert_eq!(curves.len(), strips.len());
        let loads: Vec<Vec<f64>> = (0..strips.len())
            .map(|j| {
                let angles = lattice.angles(|strip, _| f64::from(u8::from(strip == j)));
                lattice.loads(&angles, Symmetry::Symmetric)
            })
            .collect();
        let per_strip: Vec<Vec<f64>> = loads.iter().map(|l| lattice.strip_loads(l)).collect();
        let response = strips
            .iter()
            .enumerate()
            .map(|(i, s)| {
                let area = s.chord_m() * s.width_m();
                per_strip.iter().map(|l| l[i] / area).collect()
            })
            .collect();
        StripPolars {
            lattice,
            curves,
            response,
            loads,
        }
    }

    /// Slope of a strip in plane flow at the Mach number [1/rad].
    fn slope(&self, strip: usize) -> f64 {
        self.lattice.strips[strip].lift_slope_per_rad / self.lattice.beta()
    }

    /// The flow at the angles `angles_rad` of the strips from zero lift plus
    /// `incidence_rad` of the airplane. None without convergence.
    pub fn solve(&self, incidence_rad: f64, angles_rad: &[f64]) -> Option<StripSolution> {
        let strips = &self.lattice.strips;
        let n = strips.len();
        // the fuselage takes part in the angle of attack
        let incidence: Vec<f64> = self
            .lattice
            .incidence()
            .iter()
            .map(|a| a * incidence_rad)
            .collect();
        let by_incidence = self.lattice.loads(&incidence, Symmetry::Symmetric);
        let base = self.lattice.strip_loads(&by_incidence);
        let base: Vec<f64> = (0..n)
            .map(|i| base[i] / (strips[i].chord_m() * strips[i].width_m()))
            .collect();
        let step_slope: Vec<f64> = (0..n)
            .map(|i| {
                let curve = self.curves[i].as_ref();
                curve.map_or(0.0, LiftCurve::steepest).max(self.slope(i))
            })
            .collect();
        let mut added = vec![0.0; n];
        for _ in 0..MAX_ITERATIONS {
            let given: Vec<f64> = (0..n).map(|j| angles_rad[j] + added[j]).collect();
            let lift: Vec<f64> = (0..n)
                .map(|i| {
                    let row = self.response[i].iter().zip(&given);
                    base[i] + row.map(|(r, g)| r * g).sum::<f64>()
                })
                .collect();
            let effective: Vec<f64> = (0..n).map(|i| lift[i] / self.slope(i) - added[i]).collect();
            let error: Vec<f64> = (0..n)
                .map(|i| {
                    let curve = self.curves[i].as_ref();
                    curve.map_or(0.0, |c| c.lift(effective[i]) - lift[i])
                })
                .collect();
            if error.iter().all(|e| e.abs() < TOLERANCE) {
                let mut box_loads = by_incidence;
                for (loads, angle) in self.loads.iter().zip(&given) {
                    for (sum, load) in box_loads.iter_mut().zip(loads) {
                        *sum += load * angle;
                    }
                }
                return Some(StripSolution {
                    box_loads,
                    lift_coefficients: lift,
                    effective_angles_rad: effective,
                });
            }
            for i in 0..n {
                added[i] += error[i] / step_slope[i];
            }
        }
        None
    }

    /// Strip that is closest to the maximum of its curve, and the angle left
    /// [rad], negative behind it.
    fn closest(&self, solution: &StripSolution) -> Option<(usize, f64)> {
        let angles = solution.effective_angles_rad.iter();
        angles
            .zip(&self.curves)
            .enumerate()
            .filter_map(|(i, (a, c))| Some((i, c.as_ref()?.stall_angle_rad() - a)))
            .min_by(|a, b| a.1.total_cmp(&b.1))
    }

    /// Angle of attack [rad] between the two limits at which the first strip
    /// reaches the maximum of its section, the strip and the flow there. None
    /// if none does, one does at the lower limit already, or the iteration
    /// fails before the stall ([`STALL_TOLERANCE_RAD`]).
    pub fn first_stall(
        &self,
        angles_rad: &[f64],
        (mut low, mut high): (f64, f64),
    ) -> Option<(f64, usize, StripSolution)> {
        let left = |angle: f64| {
            let solution = self.solve(angle, angles_rad)?;
            let (strip, left) = self.closest(&solution)?;
            Some((strip, left, solution))
        };
        let mut found = left(low).filter(|f| f.1 > 0.0)?;
        if left(high).is_some_and(|f| f.1 > 0.0) {
            return None;
        }
        while high - low > ANGLE_TOLERANCE_RAD {
            let middle = 0.5 * (low + high);
            match left(middle) {
                Some(f) if f.1 > 0.0 => (low, found) = (middle, f),
                _ => high = middle,
            }
        }
        (found.1 < STALL_TOLERANCE_RAD).then_some((low, found.0, found.2))
    }
}

#[cfg(test)]
mod tests {
    use super::super::lattice::{span_stations, Edge, Strip};
    use super::*;
    use crate::consts::PI;

    const SPAN_M: f64 = 10.0;
    const SECTION_MAXIMUM: f64 = 1.5;

    /// Wing with the chord `chord(y / half span)`.
    fn wing(chord: impl Fn(f64) -> f64, mach: f64) -> Lattice {
        let edge = |f: f64| {
            let c = chord(f);
            Edge {
                // straight quarter-chord line
                leading_edge: [-0.25 * c, 0.5 * SPAN_M * f, 0.0],
                chord_m: c,
            }
        };
        let strips = span_stations(20, false, &[])
            .into_iter()
            .map(|[a, control, b]| Strip {
                a: edge(a),
                b: edge(b),
                normal: [0.0, 0.0, 1.0],
                lift_slope_per_rad: 2.0 * PI,
                rows: (0..=4).map(|k| f64::from(k) / 4.0).collect(),
                control_span: (control - a) / (b - a),
                surface: 0,
                body_section: None,
            })
            .collect();
        Lattice::new(strips, None, mach).unwrap()
    }

    /// Straight up to 60 % of the maximum, then a parabola with the maximum.
    fn curve() -> LiftCurve {
        let slope = 2.0 * PI;
        let (lift, rest) = (0.6 * SECTION_MAXIMUM, 0.4 * SECTION_MAXIMUM);
        let (start, width) = (lift / slope, 2.0 * rest / slope);
        let mut points = vec![(-0.2, -0.2 * slope), (0.1 * start, 0.1 * lift)];
        points.extend((0..=40).map(|k| {
            let t = f64::from(k) / 40.0;
            let lift = lift + rest * (2.0 * t - t * t);
            (start + width * t, lift)
        }));
        points.push((start + 1.1 * width, SECTION_MAXIMUM - 0.01));
        LiftCurve::new(&points).unwrap()
    }

    fn lift_coefficient(lattice: &Lattice, box_loads: &[f64]) -> f64 {
        let area: f64 = lattice
            .strips
            .iter()
            .map(|s| s.chord_m() * s.width_m())
            .sum();
        box_loads.iter().sum::<f64>() / area
    }

    #[test]
    fn a_straight_curve_changes_nothing() {
        let lattice = wing(|f| 1.5 - 0.7 * f, 0.4);
        let slope = 2.0 * PI / lattice.beta();
        let line = LiftCurve {
            points: vec![(-1.0, -slope), (1.0, slope)],
        };
        let n = lattice.strips.len();
        let twist: Vec<f64> = (0..n).map(|i| -0.002 * i as f64).collect();
        let solution = StripPolars::new(&lattice, vec![Some(line); n])
            .solve(0.1, &twist)
            .unwrap();
        let angles = lattice.angles(|strip, _| 0.1 + twist[strip]);
        for (a, b) in lattice
            .loads(&angles, Symmetry::Symmetric)
            .iter()
            .zip(&solution.box_loads)
        {
            assert!((a - b).abs() < 1e-9, "{a} {b}");
        }
    }

    /// The ellipse has the same c_l everywhere: all sections stall together,
    /// the wing reaches the maximum of the section (NACA Report 572).
    #[test]
    fn the_elliptical_wing_reaches_the_maximum_of_its_section() {
        let lattice = wing(|f| (1.5 * (1.0 - f * f).sqrt()).max(0.02), 0.0);
        let n = lattice.strips.len();
        // the last strip is cut off and no part of an ellipse
        let curves = (0..n).map(|i| (i + 1 < n).then(curve)).collect();
        let polars = StripPolars::new(&lattice, curves);
        let (_, _, stall) = polars.first_stall(&vec![0.0; n], (0.0, 0.6)).unwrap();
        let lift = lift_coefficient(&lattice, &stall.box_loads);
        assert!((lift / SECTION_MAXIMUM - 1.0).abs() < 0.02, "{lift}");
    }

    /// Rectangular wing: first stall at the root, below the maximum of the
    /// section; washin moves it outboard, washout costs lift.
    /// A computed curve with a steep piece, seven times the slope of the
    /// lattice, as where the solution of a section jumps between two angles:
    /// the first strip still gets to the maximum of its section.
    #[test]
    fn a_steep_piece_does_not_end_the_search() {
        let a0 = 2.0 * PI;
        let steep = LiftCurve::new(&[
            (0.0, 0.0),
            (0.10, 0.08 * a0),
            (0.11, 0.15 * a0),
            (0.25, SECTION_MAXIMUM),
        ])
        .unwrap();
        let lattice = wing(|_| 1.0, 0.0);
        let count = lattice.strips.len();
        let polars = StripPolars::new(&lattice, vec![Some(steep); count]);
        let (_, strip, flow) = polars.first_stall(&vec![0.0; count], (0.0, 0.7)).unwrap();
        assert!((flow.lift_coefficients[strip] - SECTION_MAXIMUM).abs() < 1e-3);
    }

    #[test]
    fn the_rectangular_wing_stalls_at_the_root() {
        let lattice = wing(|_| 1.2, 0.0);
        let n = lattice.strips.len();
        let polars = StripPolars::new(&lattice, vec![Some(curve()); n]);
        let straight = polars.first_stall(&vec![0.0; n], (0.0, 0.6)).unwrap();
        let lift = lift_coefficient(&lattice, &straight.2.box_loads);
        assert_eq!(straight.1, 0);
        assert!((0.85..0.97).contains(&(lift / SECTION_MAXIMUM)), "{lift}");
        assert!((straight.2.lift_coefficients[0] - SECTION_MAXIMUM).abs() < 1e-3);
        let twist = |tip: f64| -> Vec<f64> { (0..n).map(|i| tip * i as f64 / n as f64).collect() };
        let washin = polars.first_stall(&twist(0.15), (-0.2, 0.6)).unwrap();
        assert!(washin.1 > n / 3, "{}", washin.1);
        // washout unloads the tips further
        let washout = polars.first_stall(&twist(-0.1), (0.0, 0.6)).unwrap();
        assert_eq!(washout.1, 0);
        assert!(lift_coefficient(&lattice, &washout.2.box_loads) < lift);
    }

    #[test]
    fn a_curve_ends_at_its_highest_point() {
        let points = [(-0.1, -0.4), (0.0, 0.2), (0.1, 0.8), (0.2, 1.2), (0.3, 1.1)];
        let curve = LiftCurve::new(&points).unwrap();
        assert!((curve.stall_angle_rad() - 0.2 - 0.1 / 3.0).abs() < 1e-12);
        assert_eq!(curve.maximum_lift(), 1.2);
        assert!(curve.lift(0.0).abs() < 1e-12);
        // the zero from the straight part, or none
        let drawn_on = LiftCurve::new(&points[2..]);
        assert!(drawn_on.is_none());
        let drawn_on = LiftCurve::new(&[(0.0, 0.2), (0.05, 0.5), (0.2, 1.2)]).unwrap();
        assert!((drawn_on.stall_angle_rad() - 0.2 - 0.1 / 3.0).abs() < 1e-12);
        let same = curve.between(&curve, 0.3);
        assert!((same.maximum_lift() - 1.2).abs() < 1e-12);
        assert!((same.lift(0.1) - curve.lift(0.1)).abs() < 0.02);
    }
}
