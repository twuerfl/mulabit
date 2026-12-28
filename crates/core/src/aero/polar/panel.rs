//! [`SectionSolver`] with RustFoil (MIT OR Apache-2.0): panel method with
//! linear vorticity, integral boundary layers and wake, solved together by
//! Newton's method (M. Drela, M. B. Giles, "Viscous-Inviscid Analysis of
//! Transonic and Low Reynolds Number Airfoils", AIAA Journal 25, 1987). The
//! only file that knows this crate.
//!
//! Asked at M = 0; the Mach number enters by the Prandtl-Glauert rule, as in
//! the lattice. RustFoil's own Karman-Tsien rule raises the lift slope of a
//! 12 % section by 21 to 25 % at M = 0.5 instead of 15 %, growing with the
//! angle of attack, which the straight lines of a polar cannot carry.

use super::{Contour, Flap, Flow, PolarError, SectionSolver, SectionState, Side};
use rustfoil::{
    AeroPointResult, Airfoil, FlapSpec, FoilError, MultiAirfoil, MultiPanelSolver,
    OperatingConditions, PanelSolver, Point2D, SolverMode,
};

/// Panels around the contour [-]. 160 and 240 give the same lift slope
/// within 0.1 % on the NACA sections, at a third of the time.
const PANELS: usize = 160;

/// Panels per retracted chord of a section of several elements [-]: the
/// coupled solution of a main element and a slotted flap converges from
/// 240 on independently of the panels (RustFoil f7981b0, docs/validation.md
/// there), 160 is too coarse for the gap.
const ELEMENT_PANELS: usize = 240;

/// Most iterations of one angle of attack [-]; usual are 8 to 25.
const MAX_ITERATIONS: usize = 100;

/// Width of the rounding at the hinge line [chord], the default of RustFoil:
/// a sharp corner would give a suction peak that grows with the panels.
const HINGE_ROUNDING: f64 = 0.03;

/// Highest Mach number [-] of the Prandtl-Glauert rule, which holds without
/// supersonic regions on the section. Chosen for MULABIT for sections of 12
/// to 15 % thickness at small angles of attack.
const MAX_MACH: f64 = 0.6;

/// The solver.
#[derive(Clone, Copy, Debug, Default)]
pub struct PanelMethod;

fn error(e: FoilError) -> PolarError {
    PolarError(e.to_string())
}

/// The contour in panels, with the deflected flap.
fn airfoil(contour: &Contour, flap: Option<Flap>) -> Result<Airfoil, PolarError> {
    let points = contour.points().iter();
    let points = points.map(|p| Point2D::new(p[0], p[1])).collect();
    let airfoil = Airfoil::from_points("section", points).map_err(error)?;
    match flap {
        Some(f) => airfoil.with_flap(
            FlapSpec {
                hinge_x: f.hinge,
                hinge_y_frac: 0.5,
                deflection_deg: f.deflection_rad.to_degrees(),
                seal_arc_ext: HINGE_ROUNDING,
            },
            PANELS,
        ),
        None => airfoil.repanel(PANELS),
    }
    .map_err(error)
}

/// Is the point a solution of Newton's method? Where that fails RustFoil
/// answers with its simpler coupling, which counts as converged there. Points
/// with an upwind energy equation or a weaker shear stress at transition count:
/// they are solutions of the full coupling.
fn solved_by_newton(result: &AeroPointResult) -> bool {
    result.converged && result.info.mode_used == SolverMode::NewtonCoupled
}

/// Pressures of the upper and the lower side, x rising, from the nodes `x`
/// round the contour and their pressures `cp`.
fn sides(x: &[f64], cp: &[f64], beta: f64) -> (Side, Side) {
    let points: Side = x.iter().zip(cp).map(|(x, p)| (*x, p / beta)).collect();
    let nose = (0..points.len())
        .min_by(|&a, &b| points[a].0.total_cmp(&points[b].0))
        .unwrap_or(0);
    let upper = points.iter().take(nose + 1).rev().copied().collect();
    let lower = points.iter().skip(nose).copied().collect();
    (upper, lower)
}

impl SectionSolver for PanelMethod {
    fn name(&self) -> &'static str {
        "RustFoil (f7981b0)"
    }

    fn analyze(
        &self,
        contour: &Contour,
        flap: Option<Flap>,
        alpha_deg: &[f64],
        flow: Flow,
    ) -> Result<Vec<SectionState>, PolarError> {
        let solver = PanelSolver::new(airfoil(contour, flap)?).map_err(error)?;
        let conditions = OperatingConditions {
            reynolds: flow.reynolds,
            mach: 0.0,
            mode: SolverMode::NewtonCoupled,
            max_iterations: MAX_ITERATIONS,
            ..OperatingConditions::default()
        };
        let beta = flow.beta();
        alpha_deg
            .iter()
            .map(|&alpha| {
                let result = solver.solve_viscous(alpha, &conditions).map_err(error)?;
                let (upper, lower) = sides(&result.cp_x, &result.cp, beta);
                Ok(SectionState {
                    lift_coefficient: result.cl / beta,
                    moment_coefficient: result.cm / beta,
                    drag_coefficient: result.cd,
                    upper,
                    lower,
                    reliable: solved_by_newton(&result) && flow.mach <= MAX_MACH,
                })
            })
            .collect()
    }

    fn analyze_elements(
        &self,
        elements: &[Contour],
        alpha_deg: &[f64],
        flow: Flow,
    ) -> Result<Vec<SectionState>, PolarError> {
        let contours = elements
            .iter()
            .map(|e| {
                e.points()
                    .iter()
                    .map(|p| Point2D::new(p[0], p[1]))
                    .collect()
            })
            .collect();
        let mut geometry = MultiAirfoil::from_contours("section", contours).map_err(error)?;
        // coefficients with the retracted chord about its quarter point
        geometry.ref_chord = 1.0;
        geometry.moment_ref = Point2D::new(0.25, 0.0);
        let geometry = geometry
            .repanel_for_coupling(ELEMENT_PANELS)
            .map_err(error)?;
        let solver = MultiPanelSolver::new(geometry).map_err(error)?;
        let conditions = OperatingConditions {
            reynolds: flow.reynolds,
            mach: 0.0,
            ..OperatingConditions::default()
        };
        let beta = flow.beta();
        alpha_deg
            .iter()
            .map(|&alpha| {
                // every angle on its own, so a kept value equals a new one
                let result = solver.solve_viscous(alpha, &conditions).map_err(error)?;
                let main = result.elements.first();
                let (upper, lower) =
                    main.map_or((Vec::new(), Vec::new()), |e| sides(&e.x, &e.cp, beta));
                // a point that did not converge has no coefficients
                let finite = [result.cl, result.cm, result.cd]
                    .iter()
                    .all(|v| v.is_finite());
                Ok(SectionState {
                    lift_coefficient: result.cl / beta,
                    moment_coefficient: result.cm / beta,
                    drag_coefficient: result.cd,
                    upper,
                    lower,
                    reliable: result.converged && finite && flow.mach <= MAX_MACH,
                })
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Large deflection at which Newton's method fails: RustFoil calls the
    /// answer of the simpler coupling converged, it is recognised here. With
    /// a small deflection the answer is the one asked for.
    #[test]
    fn the_simpler_coupling_is_recognised() {
        let conditions = OperatingConditions {
            reynolds: 2.76e6,
            max_iterations: MAX_ITERATIONS,
            ..OperatingConditions::default()
        };
        for (deflection_deg, simple) in [(5.0, false), (40.0, true)] {
            let flap = FlapSpec {
                hinge_x: 0.8,
                hinge_y_frac: 0.5,
                deflection_deg,
                seal_arc_ext: HINGE_ROUNDING,
            };
            let airfoil = Airfoil::naca4("0009", PANELS, false)
                .and_then(|a| a.with_flap(flap, PANELS))
                .unwrap();
            let result = PanelSolver::new(airfoil)
                .and_then(|s| s.solve_viscous(0.0, &conditions))
                .unwrap();
            assert!(result.converged);
            assert_eq!(!solved_by_newton(&result), simple, "{deflection_deg}");
        }
    }
}
