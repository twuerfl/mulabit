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

use super::build;
use super::derive::{
    derive_with, interpolate, Derived, ShearCenterLine, SurfaceGeometry,
    SHEAR_CENTER_START_CHORD_FRACTION,
};
use super::model::{BoxLayout, ParentComponent, Project, SparLine};
use super::summary::{run_deck, DeckRun};

use super::checks::{CheckDiagnostic, CheckSeverity};
use super::loads;
use super::Built;
use crate::aero::cards::RunOptions;
use crate::consts::{CM_PER_M, MM_PER_CM, PERCENT_PER_UNIT};
use crate::input::json::{InputError, PositionPoint};
use crate::output::json::{SectionRun, SeverityOut};
use crate::params::Params;
use crate::tolerance::SAME_POSITION_M;

/// Largest distance of the line from its geometric reference lines
/// ([`box_knots`]) [fraction of the local chord] before it gets a further
/// knot at one of their bends. Chosen by the port: a torsion error of 2 % chord times
/// shear force is small against the distance between lift and shear centre
/// (10 to 20 % chord), while a small bend does not kink the beam axis (a kink turns bending into torsion).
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
    fn of(&mut self, parent: ParentComponent) -> &mut Option<ShearCenterLine> {
        match parent {
            ParentComponent::Wing => &mut self.wing,
            ParentComponent::HorizontalTail => &mut self.horizontal_tail,
            ParentComponent::VerticalTail => &mut self.vertical_tail,
        }
    }
}

/// Surfaces whose line is to be computed (no prescribed fraction).
fn surfaces_to_compute(project: &Project) -> Vec<(ParentComponent, &'static str)> {
    let c = &project.components;
    let mut list = Vec::new();
    if c.wing.shear_center_chord_fraction.is_none() {
        list.push((ParentComponent::Wing, "components.wing"));
    }
    if c.horizontal_tail
        .as_ref()
        .is_some_and(|t| t.shear_center_chord_fraction.is_none())
    {
        list.push((
            ParentComponent::HorizontalTail,
            "components.horizontal_tail",
        ));
    }
    if c.vertical_tail
        .as_ref()
        .is_some_and(|f| f.shear_center_chord_fraction.is_none() && f.deck_name.is_some())
    {
        list.push((ParentComponent::VerticalTail, "components.vertical_tail"));
    }
    list
}

/// Spar lines of a surface.
fn layout_of(project: &Project, parent: ParentComponent) -> Option<&BoxLayout> {
    super::airfoils::surface(project, parent.key())?.box_layout()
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
        for &(parent, path) in &surfaces {
            let deck = decks.iter().find(|d| d.kind.parent() == Some(parent));
            let Some((geometry, deck)) = derived.surface(parent).zip(deck) else {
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
            let line = fit(geometry, layout_of(project, parent), &centres);
            for &(y, _) in &centres {
                change = change.max((line.x_at(geometry, y) - geometry.shear_center_x_at(y)).abs());
            }
            *lines.of(parent) = Some(line);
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
    centres.dedup_by(|a, b| (a.0 - b.0).abs() < SAME_POSITION_M);
    centres
}

/// The computed line of a surface laid through the shear centres of a
/// changed design (same knots, so that it follows the design smoothly):
/// the derived quantities with it. None: prescribed line, no lifting
/// surface or no sections. Used by the optimizer, whose webs move.
pub fn follow(derived: &Derived, run: &DeckRun) -> Option<Derived> {
    let parent = run.deck.kind.parent()?;
    let geometry = derived.surface(parent)?;
    let ShearCenterLine::Computed { points } = &geometry.shear_center else {
        return None;
    };
    let centres = computed_centres(run);
    if centres.is_empty() {
        return None;
    }
    let knots: Vec<f64> = points.iter().map(|p| p.y_m).collect();
    let values = least_squares(&knots, &fit_points(geometry, &centres, &knots));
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
    match parent {
        ParentComponent::Wing => followed.wing.shear_center = line,
        ParentComponent::HorizontalTail => followed.horizontal_tail.as_mut()?.shear_center = line,
        ParentComponent::VerticalTail => {
            followed.vertical_tail_surface.as_mut()?.shear_center = line
        }
    }
    Some(followed)
}

/// The computed shear centres as (y, x) in the axes of the planform, and
/// one at every knot without a section: its chord fraction interpolated
/// between the neighbouring sections (outside them that of the next one),
/// so that every knot is determined.
fn fit_points(
    geometry: &SurfaceGeometry,
    centres: &[(f64, f64)],
    knots: &[f64],
) -> Vec<(f64, f64)> {
    let fractions: Vec<(f64, f64)> = centres
        .iter()
        .map(|&(y, x)| {
            let (chord, x_le) = geometry.table_chord_at(y);
            (y, (x - x_le) / chord)
        })
        .collect();
    let (first, last) = (fractions[0], fractions[fractions.len() - 1]);
    let mut points = centres.to_vec();
    for &y in knots {
        if centres.iter().any(|c| (c.0 - y).abs() < SAME_POSITION_M) {
            continue;
        }
        let fraction = if y <= first.0 {
            first.1
        } else if y >= last.0 {
            last.1
        } else {
            interpolate(&fractions, y).unwrap_or(last.1)
        };
        let (chord, x_le) = geometry.table_chord_at(y);
        points.push((y, x_le + fraction * chord));
    }
    points.sort_by(|a, b| a.0.total_cmp(&b.0));
    points
}

/// Knots of the line: root, tip and the bends of planform and spars, as few
/// as keep two lines within [`FIT_TOLERANCE_CHORD`]: the constant chord
/// fraction the computation starts with
/// ([`SHEAR_CENTER_START_CHORD_FRACTION`]) and the middle of the spars (the
/// mean of the lines that carry a web over the whole span). They depend on
/// the geometry only. Knots chosen by the shear centres themselves would jump
/// from station to station when one ply moves the step at the edge of a
/// lay-up zone, and every such knot kinks the axis.
fn box_knots(geometry: &SurfaceGeometry, layout: Option<&BoxLayout>) -> Vec<f64> {
    let spars: Vec<&SparLine> = layout.map_or_else(Vec::new, |l| {
        l.lines
            .iter()
            .filter(|line| {
                l.ranges
                    .iter()
                    .all(|r| r.webs.iter().any(|w| w.line == line.name))
            })
            .collect()
    });
    let edge = |y: f64| {
        let (chord, x_le) = geometry.table_chord_at(y);
        (x_le, chord)
    };
    // chord and the two reference lines at a station
    let at = |y: f64| {
        let (x_le, chord) = edge(y);
        let shares: Vec<f64> = spars
            .iter()
            .filter_map(|line| line.chord_pct_at(&edge, y))
            .map(|pct| pct / PERCENT_PER_UNIT)
            .collect();
        let start = SHEAR_CENTER_START_CHORD_FRACTION;
        let middle = if shares.is_empty() {
            start
        } else {
            shares.iter().sum::<f64>() / shares.len() as f64
        };
        (chord, [start, middle].map(|share| x_le + share * chord))
    };
    let tip = geometry.half_span_m;
    let planform = &geometry.planform;
    let mut stations: Vec<f64> = [&planform.chord_pairs, &planform.leading_edge_pairs]
        .into_iter()
        .flat_map(|words| words.chunks(2).map(|w| w[0]))
        .chain(spars.iter().flat_map(|l| l.points.iter().map(|p| p.y_m)))
        .filter(|y| *y > SAME_POSITION_M && *y < tip - SAME_POSITION_M)
        .collect();
    stations.sort_by(f64::total_cmp);
    stations.dedup_by(|a, b| (*a - *b).abs() < SAME_POSITION_M);
    // station of the largest deviation above the tolerance
    let worst = |knots: &[f64]| -> Option<f64> {
        let line =
            |k: usize| -> Vec<(f64, f64)> { knots.iter().map(|&y| (y, at(y).1[k])).collect() };
        let lines = [line(0), line(1)];
        stations
            .iter()
            .filter(|y| !knots.contains(y))
            .filter_map(|&y| {
                let (chord, x) = at(y);
                let distance = lines
                    .iter()
                    .zip(x)
                    .filter_map(|(line, x)| Some((interpolate(line, y)? - x).abs()))
                    .fold(0.0, f64::max)
                    / chord.max(CONVERGED_M);
                (distance > FIT_TOLERANCE_CHORD).then_some((distance, y))
            })
            .max_by(|a, b| a.0.total_cmp(&b.0))
            .map(|d| d.1)
    };
    let mut knots = vec![0.0, tip];
    while let Some(y) = worst(&knots) {
        knots.push(y);
        knots.sort_by(f64::total_cmp);
    }
    knots
}

/// Polygon through the computed shear centres: least squares over the
/// knots of the box, so that the line changes continuously with the lay-up.
fn fit(
    geometry: &SurfaceGeometry,
    layout: Option<&BoxLayout>,
    centres: &[(f64, f64)],
) -> ShearCenterLine {
    let knots = box_knots(geometry, layout);
    let values = least_squares(&knots, &fit_points(geometry, centres, &knots));
    ShearCenterLine::Computed {
        points: knots
            .into_iter()
            .zip(values)
            .map(|(y_m, x_m)| PositionPoint { y_m, x_m })
            .collect(),
    }
}

/// Values of the polygon over `knots` (sorted, a point at every one of
/// them) with the least square distance from the points: the normal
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
/// raises a warning [fraction of the local chord]. Chosen by the port: the
/// computed line lies within about this distance wherever the shear centre
/// does not step.
const PRESCRIBED_WARNING_CHORD: f64 = 0.02;

/// Distance of the computed line from a computed shear centre that raises a
/// warning [fraction of the local chord]. Chosen by the port: a quarter to
/// half of the usual arm between lift and shear centre (10 to 20 % chord),
/// i.e. a torsion error that a preliminary design should not overlook.
const COMPUTED_WARNING_CHORD: f64 = 0.05;

/// Notes on the lines of a computed project (check `shear_center`): the
/// computed line with its largest distance from a section (information; a
/// warning beyond [`COMPUTED_WARNING_CHORD`]), a prescribed line that misses the computed shear centres (warning).
pub fn notes(built: &Built, runs: &[DeckRun]) -> Vec<CheckDiagnostic> {
    let derived = &built.derived;
    let mut notes = Vec::new();
    for run in runs {
        let geometry = run.deck.kind.parent().and_then(|p| derived.surface(p));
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
            ShearCenterLine::Computed { .. } if relative > COMPUTED_WARNING_CHORD => (
                CheckSeverity::Warning,
                format!(
                    "Schubmittelpunkt springt entlang der Spannweite: bei y = {y:.3} m liegt er {:.0} mm ({:.0} % Tiefe) neben der gerechneten Linie; die Torsion ist dort um Querkraft mal diesen Abstand falsch",
                    distance.abs() * CM_PER_M * MM_PER_CM,
                    relative * PERCENT_PER_UNIT
                ),
            ),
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

    /// The shear centre does not depend on the loads: one load case gives that of
    /// all of them, for the wing, tail, canard and fin of every example. The
    /// optimizer relies on it (`Context::followed_axis`).
    #[test]
    fn one_load_case_gives_the_shear_centres() {
        // far below the resolution of the cards (1e-5 m); measured: rounding
        const SAME_M: f64 = 1e-9;
        let surfaces = [
            ParentComponent::Wing,
            ParentComponent::HorizontalTail,
            ParentComponent::VerticalTail,
        ];
        let mut compared = Vec::new();
        for example in [
            "legacy/LEGACY_PROJECT",
            "varieze/VARIEZE_PROJECT",
            "vtail4/VTAIL4_PROJECT",
            "starship/STARSHIP_PROJECT",
        ] {
            let path = format!(
                "{}/../../examples/{example}.json",
                env!("CARGO_MANIFEST_DIR")
            );
            let project = crate::project::from_json(&std::fs::read_to_string(path).unwrap());
            let built = crate::project::build(&project.unwrap(), "test").unwrap();
            let options = RunOptions {
                params: crate::project::params(&built.project),
                ..Default::default()
            };
            for parent in surfaces {
                let Some(deck) = built.decks.iter().find(|d| d.kind.parent() == Some(parent))
                else {
                    continue;
                };
                let (derived, loads) = (&built.derived, built.loads.first_cases());
                let own = |name: &str| name == deck.name;
                let single = build::build_decks_of(&built.project, derived, &loads, "test", &own);
                let single = single.unwrap();
                assert_eq!(single.len(), 1);
                let all = computed_centres(&run_deck(deck, &options));
                let one = computed_centres(&run_deck(&single[0], &options));
                assert!(!all.is_empty());
                assert_eq!(all.len(), one.len(), "{example} {parent:?}");
                let distance = all.iter().zip(&one).map(|(a, b)| {
                    assert_eq!(a.0, b.0);
                    (a.1 - b.1).abs()
                });
                let largest = distance.fold(0.0, f64::max);
                eprintln!("{example} {parent:?}: {largest:.1e} m");
                assert!(largest < SAME_M, "{example} {parent:?}: {largest} m");
                compared.push(parent);
            }
        }
        for parent in surfaces {
            let count = compared.iter().filter(|p| **p == parent).count();
            assert!(count > 1, "{parent:?}: {count}");
        }
    }

    /// A step of the shear centre at the edge of a lay-up zone neither adds
    /// a knot nor kinks the line, and one station more or less on the step
    /// moves the line by little: the Legacy wing changed its loads by 10 %
    /// when one ply moved a knot from y = 1.2 to 1.6 m.
    #[test]
    fn step_of_the_shear_centre_does_not_kink_the_line() {
        let path = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../examples/legacy/LEGACY_PROJECT.json"
        );
        let text = std::fs::read_to_string(path).unwrap();
        let project = crate::project::from_json(&text).unwrap();
        let geometry = derive_with(&project, 0.25, &ComputedLines::default()).wing;
        let layout = layout_of(&project, ParentComponent::Wing);
        // shear centre 6 cm further aft from the station of the step on
        let line = |step: f64| {
            let centres: Vec<(f64, f64)> = (0..=19)
                .map(|i| {
                    let y = 0.2 * f64::from(i);
                    let (chord, x_le) = geometry.table_chord_at(y);
                    let aft = if y > step { 0.06 } else { 0.0 };
                    (y, x_le + 0.45 * chord + aft)
                })
                .collect();
            fit(&geometry, layout, &centres)
        };
        let (a, b) = (line(1.3), line(1.5));
        for line in [&a, &b] {
            let ShearCenterLine::Computed { points } = line else {
                panic!("not computed")
            };
            assert_eq!(points.len(), 2, "{points:?}");
        }
        for y in [0.0, 1.0, 2.0, 3.0, geometry.half_span_m] {
            let moved = (a.x_at(&geometry, y) - b.x_at(&geometry, y)).abs();
            assert!(moved < 0.01, "y = {y}: {moved} m");
        }
    }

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
