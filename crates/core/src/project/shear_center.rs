//! Shear-centre line of the lifting surfaces as a result of their
//! cross-sections.
//!
//! The spanwise loads are given about a beam axis: the torsion moment of a
//! station is the moment about this line, and the section takes it as pure
//! torsion. The line therefore has to run through the shear centres of the
//! sections; every distance between the two is a torsion error of shear
//! force times distance. The shear centre depends on walls and cells, not
//! on the loads, so the surfaces are computed once with a start line, the
//! line is laid through the computed shear centres, and the pass is
//! repeated until it stands still (a swept axis turns the section planes
//! and moves the shear centre a little). See docs/PROJECT.md
//! "Shear-centre line".

use super::build::{self, ComponentKind};
use super::derive::{derive_with, interpolate, Derived, ShearCenterLine, SurfaceGeometry};
use super::model::Project;
use super::summary::{run_deck, DeckRun};

use super::checks::{CheckDiagnostic, CheckSeverity};
use super::loads;
use super::Built;
use crate::aero::cards::RunOptions;
use crate::consts::{CM_PER_M, MM_PER_CM, PERCENT_PER_UNIT};
use crate::input::json::{InputError, PositionPoint};
use crate::output::json::{SectionRun, SeverityOut};
use crate::params::Params;

/// Largest distance of the line from a computed shear centre [fraction of
/// the local chord] before the fit gets a further knot. Chosen by the
/// port: a torsion error of 2 % chord times shear force is small against
/// the distance between lift and shear centre (10 to 20 % chord), while
/// steps of the shear centre at the edge of a lay-up zone do not kink the
/// beam axis (a kink turns bending into torsion).
const FIT_TOLERANCE_CHORD: f64 = 0.02;

/// Change of the line between two passes that ends the iteration [m]: the
/// resolution of the cards.
const CONVERGED_M: f64 = 1e-3;

/// Largest number of passes [-]; two to three are usual because the shear
/// centre depends on the line only through the direction of the section
/// plane.
const MAX_PASSES: usize = 6;

/// Computed shear-centre lines; None: prescribed by the project
/// (`shear_center_chord_fraction`) or no such surface.
#[derive(Clone, Debug, Default)]
pub struct ComputedLines {
    pub wing: Option<ShearCenterLine>,
    pub horizontal_tail: Option<ShearCenterLine>,
    pub vertical_tail: Option<ShearCenterLine>,
}

impl ComputedLines {
    fn of(&mut self, kind: ComponentKind) -> Option<&mut Option<ShearCenterLine>> {
        match kind {
            ComponentKind::Wing => Some(&mut self.wing),
            ComponentKind::HorizontalTail => Some(&mut self.horizontal_tail),
            ComponentKind::VerticalTail => Some(&mut self.vertical_tail),
            _ => None,
        }
    }
}

/// Surfaces whose line is to be computed (no prescribed fraction).
fn surfaces_to_compute(project: &Project) -> Vec<(ComponentKind, &'static str)> {
    let c = &project.components;
    let mut list = Vec::new();
    if c.wing.shear_center_chord_fraction.is_none() {
        list.push((ComponentKind::Wing, "components.wing"));
    }
    if c.horizontal_tail
        .as_ref()
        .is_some_and(|t| t.shear_center_chord_fraction.is_none())
    {
        list.push((ComponentKind::HorizontalTail, "components.horizontal_tail"));
    }
    if c.vertical_tail
        .as_ref()
        .is_some_and(|f| f.shear_center_chord_fraction.is_none() && f.deck_name.is_some())
    {
        list.push((ComponentKind::VerticalTail, "components.vertical_tail"));
    }
    list
}

/// The lines of all surfaces without a prescribed fraction.
pub fn compute(
    project: &Project,
    params: &Params,
    source: &str,
) -> Result<ComputedLines, Vec<InputError>> {
    let surfaces = surfaces_to_compute(project);
    let mut lines = ComputedLines::default();
    if surfaces.is_empty() {
        return Ok(lines);
    }
    let generator = loads::generator_for(project.load_cases.source);
    let options = RunOptions {
        params: params.clone(),
        ..Default::default()
    };
    for _ in 0..MAX_PASSES {
        let derived = derive_with(project, params.model.neutral_point_chord_fraction, &lines);
        let resolved = generator.generate(project, &derived)?;
        let decks = build::build_decks(project, &derived, &resolved, source)?;
        let mut change: f64 = 0.0;
        for &(kind, path) in &surfaces {
            let geometry = match kind {
                ComponentKind::Wing => Some(&derived.wing),
                ComponentKind::HorizontalTail => derived.horizontal_tail.as_ref(),
                _ => derived.vertical_tail_surface.as_ref(),
            };
            let Some((geometry, deck)) = geometry.zip(decks.iter().find(|d| d.kind == kind)) else {
                // no load case, no deck: nothing refers to the line
                continue;
            };
            let run = run_deck(deck, &options);
            let centres = computed_centres(&run);
            // the cause first: a deck whose cards are rejected
            if let Some(d) = run
                .output
                .diagnostics
                .iter()
                .find(|d| centres.is_empty() && matches!(d.severity, SeverityOut::Error))
            {
                return Err(vec![InputError::new(
                    path,
                    format!("the cross-sections cannot be computed: {}; a surface without cross-sections needs shear_center_chord_fraction", d.message),
                )]);
            }
            if centres.is_empty() {
                return Err(vec![InputError::new(
                    path,
                    "the shear centre cannot be computed (no cross-sections in `structure`): \
                     give shear_center_chord_fraction",
                )]);
            }
            let line = fit(geometry, &centres);
            for &(y, _) in &centres {
                change = change.max((line.x_at(geometry, y) - geometry.shear_center_x_at(y)).abs());
            }
            if let Some(slot) = lines.of(kind) {
                *slot = Some(line);
            }
        }
        if change < CONVERGED_M {
            break;
        }
    }
    Ok(lines)
}

/// Shear centres of the computed sections: (y, x in the axes of the
/// planform). The section lies normal to the beam axis; its coordinates
/// are the profile's times the `x_factor`.
pub(super) fn computed_centres(run: &DeckRun) -> Vec<(f64, f64)> {
    let mut centres: Vec<(f64, f64)> = run
        .output
        .sections
        .iter()
        .filter(|s| matches!(s.run, SectionRun::Wing) && s.chord_m > 0.0 && s.x_factor > 0.0)
        .filter_map(|s| {
            let x = s.solution.as_ref()?.shear_centre_x_cm?;
            Some((s.position_m, s.leading_edge_x_m + x / CM_PER_M / s.x_factor))
        })
        .filter(|c| c.1.is_finite())
        .collect();
    centres.sort_by(|a, b| a.0.total_cmp(&b.0));
    centres.dedup_by(|a, b| (a.0 - b.0).abs() < crate::tolerance::SAME_POSITION_M);
    centres
}

/// The computed line of a surface laid through the shear centres of a
/// changed design (same knots, so that it follows the design smoothly):
/// the derived quantities with it. None: prescribed line, no lifting
/// surface or no sections. Used by the optimizer, whose webs move.
pub fn follow(derived: &Derived, run: &DeckRun) -> Option<Derived> {
    let geometry = match run.deck.kind {
        ComponentKind::Wing => &derived.wing,
        ComponentKind::HorizontalTail => derived.horizontal_tail.as_ref()?,
        ComponentKind::VerticalTail => derived.vertical_tail_surface.as_ref()?,
        _ => return None,
    };
    let ShearCenterLine::Computed { points } = &geometry.shear_center else {
        return None;
    };
    let centres = computed_centres(run);
    if centres.is_empty() {
        return None;
    }
    let knots: Vec<f64> = points.iter().map(|p| p.y_m).collect();
    let values = least_squares(&knots, &fit_points(geometry, &centres));
    if values.iter().any(|v| !v.is_finite()) {
        return None;
    }
    let line = ShearCenterLine::Computed {
        points: knots
            .into_iter()
            .zip(values)
            .map(|(y_m, x_m)| PositionPoint { y_m, x_m })
            .collect(),
    };
    let mut followed = derived.clone();
    match run.deck.kind {
        ComponentKind::Wing => followed.wing.shear_center = line,
        ComponentKind::HorizontalTail => followed.horizontal_tail.as_mut()?.shear_center = line,
        _ => followed.vertical_tail_surface.as_mut()?.shear_center = line,
    }
    Some(followed)
}

/// The computed shear centres as (y, x) in the axes of the planform, the
/// root and the tip with the chord fraction of the next section.
fn fit_points(geometry: &SurfaceGeometry, centres: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let at_fraction_of = |y: f64, (y_section, x): (f64, f64)| {
        let (chord_section, x_le_section) = geometry.table_chord_at(y_section);
        let (chord, x_le) = geometry.table_chord_at(y);
        x_le + (x - x_le_section) / chord_section * chord
    };
    let mut points = centres.to_vec();
    let (first, last) = (centres[0], centres[centres.len() - 1]);
    if first.0 > 0.0 {
        points.insert(0, (0.0, at_fraction_of(0.0, first)));
    }
    if last.0 < geometry.half_span_m {
        points.push((
            geometry.half_span_m,
            at_fraction_of(geometry.half_span_m, last),
        ));
    }
    points
}

/// Polygon through the computed shear centres: least squares with as few
/// knots as the tolerance allows, first one straight line from the root to
/// the tip, then a knot at the station of the largest deviation.
fn fit(geometry: &SurfaceGeometry, centres: &[(f64, f64)]) -> ShearCenterLine {
    let points = fit_points(geometry, centres);
    // station of the largest deviation above the tolerance, apart from the
    // knots: the fit cannot come closer there
    let worst = |knots: &[f64]| -> Option<f64> {
        let line: Vec<(f64, f64)> = knots
            .iter()
            .copied()
            .zip(least_squares(knots, &points))
            .collect();
        points
            .iter()
            .filter(|p| !knots.contains(&p.0))
            .map(|p| {
                let chord = geometry.table_chord_at(p.0).0.max(CONVERGED_M);
                let x = interpolate(&line, p.0).unwrap_or(p.1);
                ((x - p.1).abs() / chord, p.0)
            })
            .filter(|d| d.0 > FIT_TOLERANCE_CHORD)
            .max_by(|a, b| a.0.total_cmp(&b.0))
            .map(|d| d.1)
    };
    let mut knots = vec![points[0].0, points[points.len() - 1].0];
    while let Some(y) = worst(&knots) {
        knots.push(y);
        knots.sort_by(f64::total_cmp);
    }
    // knots that later ones have made unnecessary
    let mut k = 1;
    while k + 1 < knots.len() {
        let mut fewer = knots.clone();
        fewer.remove(k);
        if worst(&fewer).is_none() {
            knots = fewer;
        } else {
            k += 1;
        }
    }
    let values = least_squares(&knots, &points);
    ShearCenterLine::Computed {
        points: knots
            .into_iter()
            .zip(values)
            .map(|(y_m, x_m)| PositionPoint { y_m, x_m })
            .collect(),
    }
}

/// Values of the polygon over `knots` (sorted, all of them among the
/// points) with the least square distance from the points: the normal
/// equations of the hat functions are tridiagonal.
fn least_squares(knots: &[f64], points: &[(f64, f64)]) -> Vec<f64> {
    let n = knots.len();
    let (mut diagonal, mut upper, mut rhs) = (vec![0.0; n], vec![0.0; n], vec![0.0; n]);
    for &(y, x) in points {
        let k = knots.partition_point(|&q| q <= y).clamp(1, n - 1) - 1;
        let t = (y - knots[k]) / (knots[k + 1] - knots[k]);
        let (a, b) = (1.0 - t, t);
        diagonal[k] += a * a;
        diagonal[k + 1] += b * b;
        upper[k] += a * b;
        rhs[k] += a * x;
        rhs[k + 1] += b * x;
    }
    for k in 1..n {
        let factor = upper[k - 1] / diagonal[k - 1];
        diagonal[k] -= factor * upper[k - 1];
        rhs[k] -= factor * rhs[k - 1];
    }
    for k in (0..n).rev() {
        let next = if k + 1 < n {
            upper[k] * rhs[k + 1]
        } else {
            0.0
        };
        rhs[k] = (rhs[k] - next) / diagonal[k];
    }
    rhs
}

/// Distance of a prescribed line from the computed shear centres that
/// raises a warning [fraction of the local chord]: the tolerance of the
/// computed line.
const PRESCRIBED_WARNING_CHORD: f64 = FIT_TOLERANCE_CHORD;

/// Notes on the lines of a computed project (check `shear_center`): the
/// computed line with its largest distance from a section (information), a
/// prescribed line that misses the computed shear centres (warning).
pub fn notes(built: &Built, runs: &[DeckRun]) -> Vec<CheckDiagnostic> {
    let derived = &built.derived;
    let mut notes = Vec::new();
    for run in runs {
        let geometry = match run.deck.kind {
            ComponentKind::Wing => Some(&derived.wing),
            ComponentKind::HorizontalTail => derived.horizontal_tail.as_ref(),
            ComponentKind::VerticalTail => derived.vertical_tail_surface.as_ref(),
            _ => None,
        };
        let centres = computed_centres(run);
        let Some(geometry) = geometry.filter(|_| !centres.is_empty()) else {
            continue;
        };
        // (distance / chord, distance [m], y, computed fraction)
        let worst = centres
            .iter()
            .map(|&(y, x)| {
                let (chord, x_le) = geometry.table_chord_at(y);
                let distance = geometry.shear_center_x_at(y) - x;
                (distance.abs() / chord, distance, y, (x - x_le) / chord)
            })
            .max_by(|a, b| a.0.total_cmp(&b.0));
        let Some((relative, distance, y, fraction)) = worst else {
            continue;
        };
        let (severity, message) = match &geometry.shear_center {
            ShearCenterLine::Computed { points } => (
                CheckSeverity::Info,
                format!(
                    "Schubmittelpunktlinie aus den Querschnitten gerechnet ({} Stützstellen); größter Abstand eines Querschnitts {:.0} mm bei y = {y:.3} m",
                    points.len(),
                    distance.abs() * CM_PER_M * MM_PER_CM
                ),
            ),
            ShearCenterLine::ChordFraction(given) if relative > PRESCRIBED_WARNING_CHORD => (
                CheckSeverity::Warning,
                format!(
                    "vorgegebene Schubmittelpunktlinie bei {:.1} % Tiefe, gerechnet {:.1} % bei y = {y:.3} m: die Torsion ist um Querkraft mal {:.0} mm falsch; shear_center_chord_fraction weglassen, dann wird die Linie gerechnet",
                    given * PERCENT_PER_UNIT,
                    fraction * PERCENT_PER_UNIT,
                    distance.abs() * CM_PER_M * MM_PER_CM
                ),
            ),
            ShearCenterLine::ChordFraction(_) => continue,
        };
        notes.push(CheckDiagnostic {
            severity,
            component: run.deck.name.clone(),
            check: "shear_center".into(),
            message,
        });
    }
    notes
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn least_squares_reproduces_a_polygon() {
        let knots = [0.0, 1.0, 3.0];
        let polygon = [(0.0, 2.0), (1.0, 3.0), (3.0, 7.0)];
        let points: Vec<(f64, f64)> = (0..=12)
            .map(|i| {
                let y = 0.25 * f64::from(i);
                (y, crate::project::derive::interpolate(&polygon, y).unwrap())
            })
            .collect();
        for (value, expected) in least_squares(&knots, &points).iter().zip([2.0, 3.0, 7.0]) {
            assert!((value - expected).abs() < 1e-12, "{value} {expected}");
        }
    }
}
