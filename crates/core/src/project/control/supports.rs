//! Supports of a control surface: hinges and tracks, and the reactions of a
//! statically indeterminate arrangement (docs/PROJECT.md "More than two
//! supports"). This is the only place that knows how a surface is
//! supported; load cases, sections, stick model and displays take the
//! sorted list of [`Supports`] and the reactions from here.
//!
//! Force method. Unknown are the reactions r of the surface (per support a
//! force R normal to the surface, on tracks also a moment T about the hinge
//! line) and its rigid-body motion w = a + b y (tracks: also a rotation c).
//! At every support the surface and its parent move together, apart from
//! the give of the fitting:
//!
//! ```text
//! w_load + C_surface r + rigid-body motion + C_fitting r
//!     = w_parent - C_parent r
//! ```
//!
//! * w_load, C_surface: the surface as a beam on the hinge line with its own
//!   bending and torsion stiffness,
//! * C_fitting: 1 / stiffness of the fitting (input; absent: 0),
//! * w_parent, C_parent: motion of the supports with the loaded parent and
//!   its compliance (`parent.rs`, from the stick model); absent: a parent
//!   at rest.
//!
//! Together with the equilibrium of the surface (forces, moments about the
//! chord direction, tracks: moments about the hinge line) these are as many
//! equations as unknowns.

use super::beam::{Beam, Element, Reactions};
use crate::project::model::{ControlSurface, Hinge, SupportKind};
use crate::section::stress::gauss;

/// The supports of a surface, sorted along the span.
#[derive(Clone, Debug, PartialEq)]
pub struct Supports {
    pub kind: SupportKind,
    list: Vec<Hinge>,
}

impl Supports {
    /// The supports of a surface; None with fewer than two.
    pub fn of(surface: &ControlSurface) -> Option<Supports> {
        if surface.hinges.len() < 2 {
            return None;
        }
        let mut list = surface.hinges.clone();
        list.sort_by(|a, b| a.y_m.total_cmp(&b.y_m));
        Some(Supports {
            kind: list[0].support,
            list,
        })
    }

    /// Span stations [m], inner first.
    pub fn stations(&self) -> Vec<f64> {
        self.list.iter().map(|h| h.y_m).collect()
    }

    /// The supports take the moment about the hinge line.
    pub fn hold_rotation(&self) -> bool {
        self.kind == SupportKind::Track
    }

    /// The two hinges of a statically determinate surface.
    pub fn determinate(&self) -> Option<[f64; 2]> {
        match self.list.as_slice() {
            [a, b] if self.kind == SupportKind::Hinge => Some([a.y_m, b.y_m]),
            _ => None,
        }
    }

    /// Number of unknown reactions: forces, on tracks also moments.
    pub fn reaction_count(&self) -> usize {
        self.list.len() * if self.hold_rotation() { 2 } else { 1 }
    }

    /// Compliance of the fitting of reaction `i` (forces first) [m/N,
    /// rad/(N m)].
    fn fitting_compliance(&self, i: usize) -> f64 {
        let n = self.list.len();
        let stiffness = if i < n {
            self.list[i].stiffness_n_per_m
        } else {
            self.list[i - n].rotation_stiffness_n_m_per_rad
        };
        stiffness.map_or(0.0, |k| 1.0 / k)
    }

    /// At least one fitting without an entered stiffness.
    pub fn rigid_fittings(&self) -> bool {
        (0..self.reaction_count()).any(|i| self.fitting_compliance(i) == 0.0)
    }

    /// Name of support `k` (German, user-visible).
    pub fn label(&self, k: usize) -> String {
        support_label(self.kind, k, self.list.len())
    }
}

/// Name of support `k` of `count` (0 = inner; German, user-visible).
pub fn support_label(kind: SupportKind, k: usize, count: usize) -> String {
    let noun = kind.noun();
    match k {
        0 => format!("{noun} innen"),
        _ if k + 1 == count => format!("{noun} außen"),
        _ if count == 3 => format!("{noun} Mitte"),
        _ => kind.station_label(k),
    }
}

/// Bending and torsion stiffness of the surface at a station.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StiffnessStation {
    /// Span station [m].
    pub y_m: f64,
    /// Bending stiffness normal to the surface [N m^2].
    pub bending_n_m2: f64,
    /// Torsion stiffness [N m^2].
    pub torsion_n_m2: f64,
}

/// Intervals of the integration along the surface [-]. The stiffness is
/// linear between the stations, so Simpson's rule on 400 intervals is exact
/// to rounding for constant and to about 1e-9 for tapered surfaces.
const INTEGRATION_INTERVALS: usize = 400;

/// Compliance of the surface beam, clamped at its inner end (the clamping
/// only fixes the reference of the rigid-body motion).
#[derive(Clone, Debug)]
pub struct Flexibility {
    start_m: f64,
    step_m: f64,
    /// Beam length per span station length [-] (swept hinge line).
    length_ratio: f64,
    stations: Vec<StiffnessStation>,
    /// Integrals of 1/EI, s/EI, s^2/EI and 1/GJ from the inner end to every
    /// grid point, s = distance from the inner end in span stations.
    integrals: Vec<[f64; 4]>,
}

impl Flexibility {
    /// The surface from `y_start_m` to `y_end_m` with the stiffness
    /// `stations` (not empty; linear between them, constant beyond).
    pub fn new(
        y_start_m: f64,
        y_end_m: f64,
        length_ratio: f64,
        mut stations: Vec<StiffnessStation>,
    ) -> Flexibility {
        stations.sort_by(|a, b| a.y_m.total_cmp(&b.y_m));
        let mut flexibility = Flexibility {
            start_m: y_start_m,
            step_m: (y_end_m - y_start_m) / INTEGRATION_INTERVALS as f64,
            length_ratio,
            stations,
            integrals: vec![[0.0; 4]],
        };
        for k in 0..INTEGRATION_INTERVALS {
            let a = k as f64 * flexibility.step_m;
            let part = flexibility.simpson(a, a + flexibility.step_m);
            let last = flexibility.integrals[k];
            flexibility
                .integrals
                .push(std::array::from_fn(|i| last[i] + part[i]));
        }
        flexibility
    }

    /// Bending and torsion stiffness at the distance `s` from the inner end.
    fn stiffness(&self, s: f64) -> (f64, f64) {
        let y = self.start_m + s;
        let at = |p: &StiffnessStation| (p.bending_n_m2, p.torsion_n_m2);
        let i = self.stations.partition_point(|p| p.y_m <= y);
        match (
            i.checked_sub(1).map(|k| &self.stations[k]),
            self.stations.get(i),
        ) {
            (Some(a), Some(b)) => {
                let t = (y - a.y_m) / (b.y_m - a.y_m);
                let mix = |p: f64, q: f64| p + t * (q - p);
                (
                    mix(a.bending_n_m2, b.bending_n_m2),
                    mix(a.torsion_n_m2, b.torsion_n_m2),
                )
            }
            (Some(p), None) | (None, Some(p)) => at(p),
            (None, None) => (f64::INFINITY, f64::INFINITY),
        }
    }

    fn simpson(&self, a: f64, b: f64) -> [f64; 4] {
        let mut sum = [0.0; 4];
        for (s, weight) in [(a, 1.0), (0.5 * (a + b), 4.0), (b, 1.0)] {
            let (bending, torsion) = self.stiffness(s);
            let w = weight * (b - a) / 6.0;
            sum[0] += w / bending;
            sum[1] += w * s / bending;
            sum[2] += w * s * s / bending;
            sum[3] += w / torsion;
        }
        sum
    }

    fn integral(&self, s: f64) -> [f64; 4] {
        let k = ((s / self.step_m).floor().max(0.0) as usize).min(INTEGRATION_INTERVALS);
        let rest = self.simpson(k as f64 * self.step_m, s);
        std::array::from_fn(|i| self.integrals[k][i] + rest[i])
    }

    /// Deflection at station `a` from a unit force at station `b` [m/N]:
    /// INT_0^min(a,b) (a - s)(b - s) / EI ds.
    pub fn bending(&self, a_m: f64, b_m: f64) -> f64 {
        let (a, b) = (a_m - self.start_m, b_m - self.start_m);
        let [i0, i1, i2, _] = self.integral(a.min(b));
        (a * b * i0 - (a + b) * i1 + i2) * self.length_ratio.powi(3)
    }

    /// Twist at station `a` from a unit moment at station `b` [rad/(N m)].
    pub fn torsion(&self, a_m: f64, b_m: f64) -> f64 {
        self.integral((a_m - self.start_m).min(b_m - self.start_m))[3] * self.length_ratio
    }
}

/// Motion of the parent at the supports for one load case, in the order of
/// the reactions (deflections, on tracks then twists).
#[derive(Clone, Copy, Debug)]
pub struct ParentMotion<'a> {
    /// Compliance [m/N, rad/(N m) and the mixed terms].
    pub compliance: &'a [Vec<f64>],
    /// Motion without the reactions of this surface [m, rad]; None: the
    /// surface case is not combined with a parent case.
    pub free: Option<&'a [f64]>,
}

/// Reactions of any arrangement of supports and the resulting beam. Err
/// (German): the system is singular (supports at the same station).
pub fn solve(
    loads: &[Element],
    supports: &Supports,
    flexibility: &Flexibility,
    parent: Option<ParentMotion>,
    actuator_y_m: f64,
) -> Result<Beam, String> {
    let y = supports.stations();
    let n = y.len();
    let count = supports.reaction_count();
    // moments and rotations enter with the length, so that all compliances
    // have the same unit and order of magnitude
    let length = y[n - 1] - y[0];
    let unit = |i: usize| if i < n { 1.0 } else { length };
    let mut compliance = vec![vec![0.0; count]; count];
    for (i, row) in compliance.iter_mut().enumerate() {
        for (j, value) in row.iter_mut().enumerate() {
            *value = match (i < n, j < n) {
                (true, true) => flexibility.bending(y[i], y[j]),
                (false, false) => flexibility.torsion(y[i - n], y[j - n]),
                _ => 0.0,
            };
            if i == j {
                *value += supports.fitting_compliance(i);
            }
            if let Some(p) = &parent {
                *value += p.compliance[i][j];
            }
            *value *= unit(i) * unit(j);
        }
    }
    let scale = (0..count).map(|i| compliance[i][i]).fold(0.0, f64::max);
    if !(scale > 0.0 && scale.is_finite()) {
        return Err("Nachgiebigkeit des Ruders nicht bestimmbar".into());
    }
    // unknowns: reactions, then a, b (and c)
    let rigid = if supports.hold_rotation() { 3 } else { 2 };
    let mode = |i: usize, k: usize| match (i < n, k) {
        (true, 0) | (false, 2) => 1.0,
        (true, 1) => (y[i] - y[0]) / length,
        _ => 0.0,
    };
    let size = count + rigid;
    let mut matrix = vec![vec![0.0; size]; size];
    let mut rhs = vec![vec![0.0]; size];
    for i in 0..count {
        for j in 0..count {
            matrix[i][j] = compliance[i][j] / scale;
        }
        for k in 0..rigid {
            matrix[i][count + k] = mode(i, k);
            matrix[count + k][i] = mode(i, k);
        }
        let of_loads: f64 = loads
            .iter()
            .map(|e| {
                if i < n {
                    e.force_n * flexibility.bending(y[i], e.y_m)
                } else {
                    e.moment_n_m * flexibility.torsion(y[i - n], e.y_m)
                }
            })
            .sum();
        let of_parent = parent.and_then(|p| p.free).map_or(0.0, |free| free[i]);
        rhs[i][0] = (of_parent - of_loads) * unit(i) / scale;
    }
    for e in loads {
        rhs[count][0] -= e.force_n;
        rhs[count + 1][0] -= e.force_n * (e.y_m - y[0]) / length;
        if rigid == 3 {
            rhs[count + 2][0] -= e.moment_n_m / length;
        }
    }
    gauss(&mut matrix, &mut rhs).map_err(|_| "Lagerung des Ruders singulär".to_string())?;
    let value = |i: usize| rhs[i][0] * unit(i);
    let reactions = Reactions {
        forces_n: (0..n).map(value).collect(),
        moments_n_m: (n..count).map(value).collect(),
    };
    Ok(Beam::with_reactions(loads, &y, reactions, actuator_y_m))
}

#[cfg(test)]
mod tests {
    use super::super::beam::{distributed, strip_boundaries};
    use super::*;

    const EI: f64 = 2.0e3;
    const GJ: f64 = 1.5e3;
    /// Strip load of 5 mm width against the closed forms [-].
    const STRIP_ACCURACY: f64 = 1e-4;

    fn supports(kind: SupportKind, stations: &[f64]) -> Supports {
        let list = stations
            .iter()
            .map(|&y_m| Hinge {
                y_m,
                support: kind,
                ..Hinge::default()
            })
            .collect();
        Supports { kind, list }
    }

    fn uniform_surface(length: f64) -> Flexibility {
        let station = StiffnessStation {
            y_m: 0.0,
            bending_n_m2: EI,
            torsion_n_m2: GJ,
        };
        Flexibility::new(0.0, length, 1.0, vec![station])
    }

    fn uniform_load(length: f64, breaks: &[f64], force: f64, moment: f64) -> Vec<Element> {
        let boundaries = strip_boundaries(0.0, length, breaks, 0.005);
        distributed(&boundaries, |_| force, |_| moment)
    }

    fn close(value: f64, hand: f64, reference: f64) {
        assert!(
            (value - hand).abs() < STRIP_ACCURACY * reference.abs(),
            "{value} vs {hand}"
        );
    }

    /// Cantilever: tip deflection L^3/(3 EI), load at mid-length 5/48, twist
    /// L/GJ; a swept beam is longer by the ratio.
    #[test]
    fn cantilever_compliance_by_hand() {
        let f = uniform_surface(2.0);
        close(f.bending(2.0, 2.0), 8.0 / (3.0 * EI), 8.0 / EI);
        close(f.bending(2.0, 1.0), 5.0 * 8.0 / (48.0 * EI), 8.0 / EI);
        assert_eq!(f.bending(1.0, 2.0), f.bending(2.0, 1.0));
        close(f.torsion(2.0, 1.2), 1.2 / GJ, 1.2 / GJ);
        let station = f.stations[0];
        let swept = Flexibility::new(0.0, 2.0, 1.1, vec![station]);
        close(
            swept.bending(2.0, 2.0),
            f.bending(2.0, 2.0) * 1.331,
            8.0 / EI,
        );
    }

    /// Two hinges through the general solution: the determinate reactions.
    #[test]
    fn two_hinges_agree_with_the_determinate_beam() {
        let loads = uniform_load(2.0, &[0.3, 1.5], -120.0, 4.0);
        let hinges = supports(SupportKind::Hinge, &[0.3, 1.5]);
        let general = solve(&loads, &hinges, &uniform_surface(2.0), None, 0.3).unwrap();
        let determinate = Beam::solve(&loads, hinges.determinate().unwrap(), 0.3);
        for k in 0..2 {
            let (a, b) = (
                general.reactions.forces_n[k],
                determinate.reactions.forces_n[k],
            );
            assert!((a - b).abs() < 1e-8 * b.abs(), "{a} {b}");
        }
        assert_eq!(general.hinge_moment_n_m, determinate.hinge_moment_n_m);
    }

    /// Two equal spans under uniform load: 3/8, 10/8, 3/8 of w L.
    #[test]
    fn three_rigid_hinges_are_the_continuous_beam() {
        let loads = uniform_load(2.0, &[1.0], 100.0, 0.0);
        let hinges = supports(SupportKind::Hinge, &[0.0, 1.0, 2.0]);
        let beam = solve(&loads, &hinges, &uniform_surface(2.0), None, 0.0).unwrap();
        for (r, hand) in beam.reactions.forces_n.iter().zip([-37.5, -125.0, -37.5]) {
            close(*r, hand, 100.0);
        }
    }

    /// Middle support of stiffness k under a uniform load 2 w L: the middle
    /// deflection 5 w (2L)^4 / 384 EI is undone by R (2L)^3 / 48 EI + R/k.
    #[test]
    fn elastic_middle_fitting_by_hand() {
        let loads = uniform_load(2.0, &[1.0], 100.0, 0.0);
        let mut hinges = supports(SupportKind::Hinge, &[0.0, 1.0, 2.0]);
        hinges.list[1].stiffness_n_per_m = Some(2.0e4);
        let beam = solve(&loads, &hinges, &uniform_surface(2.0), None, 0.0).unwrap();
        let hand = -(5.0 * 100.0 * 16.0 / (384.0 * EI)) / (8.0 / (48.0 * EI) + 1.0 / 2.0e4);
        close(beam.reactions.forces_n[1], hand, 100.0);
        assert!(hinges.rigid_fittings());
    }

    /// The parent bends into a curve: without any load the surface is forced
    /// along. Middle support lifted by d: R = 48 EI d / (2L)^3, half of it
    /// down at each end. A compliant parent halves R when its compliance
    /// equals that of the surface. A straight motion of the parent
    /// (inclination) gives no reactions.
    #[test]
    fn bending_of_the_parent_forces_the_surface() {
        let hinges = supports(SupportKind::Hinge, &[0.0, 1.0, 2.0]);
        let surface = uniform_surface(2.0);
        let rigid = vec![vec![0.0; 3]; 3];
        let reactions = |compliance: &[Vec<f64>], free: &[f64]| {
            let motion = ParentMotion {
                compliance,
                free: Some(free),
            };
            solve(&[], &hinges, &surface, Some(motion), 0.0)
                .unwrap()
                .reactions
                .forces_n
        };
        let hand = 48.0 * EI * 0.004 / 8.0;
        let r = reactions(&rigid, &[0.0, 0.004, 0.0]);
        for (r, hand) in r.iter().zip([-0.5 * hand, hand, -0.5 * hand]) {
            close(*r, hand, hand);
        }
        let mut soft = rigid.clone();
        soft[1][1] = 8.0 / (48.0 * EI);
        close(reactions(&soft, &[0.0, 0.004, 0.0])[1], 0.5 * hand, hand);
        for r in reactions(&rigid, &[0.5, 0.6, 0.7]) {
            assert!(r.abs() < 1e-6, "{r}");
        }
    }

    /// Two tracks at the ends under a uniform moment: half each. A twist of
    /// the parent between them adds GJ dtheta / L; a common rotation adds
    /// nothing. The actuator carries no moment, the ends are free of it.
    #[test]
    fn tracks_hold_the_rotation() {
        let loads = uniform_load(2.0, &[], 50.0, 10.0);
        let tracks = supports(SupportKind::Track, &[0.0, 2.0]);
        assert!(tracks.determinate().is_none());
        let surface = uniform_surface(2.0);
        let rigid = vec![vec![0.0; 4]; 4];
        let moments = |free: &[f64]| {
            let motion = ParentMotion {
                compliance: &rigid,
                free: Some(free),
            };
            let beam = solve(&loads, &tracks, &surface, Some(motion), 0.0).unwrap();
            assert!((beam.reactions.forces_n[0] + 50.0).abs() < 1e-6);
            let end = beam.cut(2.0, super::super::beam::Side::Outboard);
            assert!(end.torsion_n_m.abs() < 1e-9);
            assert!((beam.reactions.moments_n_m.iter().sum::<f64>() + 20.0).abs() < 1e-6);
            beam.reactions.moments_n_m[1]
        };
        close(moments(&[0.0, 0.0, 0.03, 0.03]), -10.0, 10.0);
        close(
            moments(&[0.0, 0.0, 0.0, 0.002]),
            -10.0 + GJ * 0.002 / 2.0,
            10.0,
        );
    }

    #[test]
    fn labels() {
        let names = |kind, n| {
            (0..n)
                .map(|k| support_label(kind, k, n))
                .collect::<Vec<_>>()
        };
        assert_eq!(
            names(SupportKind::Hinge, 3),
            ["Scharnier innen", "Scharnier Mitte", "Scharnier außen"]
        );
        assert_eq!(
            names(SupportKind::Track, 2),
            ["Schiene innen", "Schiene außen"]
        );
        assert_eq!(names(SupportKind::Hinge, 4)[2], "Scharnier 3");
    }
}
