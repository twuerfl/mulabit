//! Maximum lift of the wing and of the horizontal surface and the place of the
//! first stall, from the lattice and the lift curves of the sections
//! ([`crate::aero::strip_polars`]); computed on demand and shown beside the
//! entered `cl_max_clean` and `cl_min`, which the loads use
//! (docs/PROJECT.md "Maximum lift").

use super::airfoils;
use super::airplane_lattice::{AirplaneLattice, Surface};
use super::derive::{derive, interpolate, SurfaceGeometry};
use super::model::{ParentComponent, Project};
use super::regulation::cs23::stall_speed_kmh;
use super::regulation::SEA_LEVEL_ALTITUDE_M;
use super::section_values::{contour, contours, picked, reynolds_at};
use crate::aero::polar::{solver, Contour, Flow};
use crate::aero::strip_polars::{LiftCurve, StripPolars};
use crate::consts::{isa_density, DEG_TO_RAD};
use crate::input::json::model::ProfilePoint;

/// Angles of attack of a lift curve [deg]: those computed always, from below
/// zero lift of a cambered section into the straight part, and the ones
/// after them up to the stall, at the latest to the last one.
const STRAIGHT_DEG: [f64; 8] = [-10.0, -8.0, -6.0, -4.0, -2.0, 0.0, 3.0, 6.0];
const LAST_DEG: f64 = 26.0;
/// Near the maximum the curve is flat: the step costs below 1 % of the lift.
const STEP_DEG: f64 = 2.0;
/// The maximum is reached when the lift rises by less than this over a step
/// [-]; in the straight part it is ten times as much. Some sections have a
/// flat top instead of a fall, and behind it an angle takes ten times as
/// long.
const LEAST_RISE: f64 = 0.02;
/// Smallest maximum of a section taken as one [-]. Strongly cambered sections
/// upside down separate at the nose shortly above zero lift in the solver;
/// nothing is known about how true that is, so no value is given.
const LEAST_MAXIMUM: f64 = 0.5;
/// Points of a contour and its mirror image closer than this [chord] are the
/// same: a symmetric section.
const SYMMETRY_TOLERANCE: f64 = 1e-6;
/// Angles of attack of the airplane between which the first stall is looked
/// for [rad]: from no lift to far behind the maximum of any section.
const SEARCH_RAD: (f64, f64) = (0.0, 0.7);
/// Lift coefficient of the speed for the Reynolds number without an entered
/// one [-]. The maximum lift changes little with the Reynolds number.
const USUAL_MAXIMUM_LIFT: f64 = 1.4;
/// Angles of one curve computed at the same time [-]; those behind the stall
/// are the dear ones, so only a few ahead.
const THREADS: usize = 2;

/// Neutral point of the sections [chord fraction]: places the deck lines of
/// the derived geometry, without effect on the lattice.
const NEUTRAL_POINT_FRACTION: f64 = 0.25;

/// One strip at the first stall.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StallStation {
    pub y_m: f64,
    pub lift_coefficient: f64,
    /// Maximum of the section there.
    pub section_maximum: f64,
}

/// The first stall of a surface without the other one, in upright or
/// inverted flow. Coefficients of inverted flow are negative.
#[derive(Clone, Debug, PartialEq)]
pub struct MaximumLift {
    pub component: ParentComponent,
    /// With the area of the surface, with the lift on the fuselage.
    pub lift_coefficient: f64,
    /// The entered value it stands beside; None for the horizontal surface.
    pub entered: Option<f64>,
    /// Span station of the first stall [m] and the half span [m].
    pub stall_y_m: f64,
    pub half_span_m: f64,
    /// Reynolds number with the mean chord at the stalling speed [-].
    pub reynolds: f64,
    /// All maxima of the sections were seen; false: the solver ends before one.
    pub maxima_seen: bool,
    /// The flow there, from the root to the tip.
    pub stations: Vec<StallStation>,
}

/// What [`compute`] found.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MaximumLifts {
    pub found: Vec<MaximumLift>,
    /// Why a value is missing.
    pub missing: Vec<String>,
}

/// Lift curve of a section.
#[derive(Clone, Debug)]
struct Curve {
    lift: LiftCurve,
    /// The maximum was seen; false: the solver gives no reliable state above
    /// the highest point.
    seen: bool,
}

/// Lift curve of a contour at one Reynolds number.
fn lift_curve(contour: &Contour, reynolds: f64) -> Option<Curve> {
    let flow = Flow {
        reynolds,
        mach: 0.0,
    };
    let one = |angle: f64| {
        // each angle alone: one without a solution leaves only a gap
        let state = solver()
            .analyze(contour, None, &[angle], flow)
            .ok()?
            .pop()?;
        let usable = state.reliable && state.lift_coefficient.is_finite();
        usable.then_some((angle * DEG_TO_RAD, state.lift_coefficient))
    };
    let all = |angles: &[f64]| -> Vec<Option<(f64, f64)>> {
        std::thread::scope(|scope| {
            let threads: Vec<_> = angles
                .iter()
                .map(|&angle| scope.spawn(move || one(angle)))
                .collect();
            threads
                .into_iter()
                .map(|h| h.join().unwrap_or_else(|e| std::panic::resume_unwind(e)))
                .collect()
        })
    };
    let mut points = Vec::new();
    for angles in STRAIGHT_DEG.chunks(THREADS) {
        points.extend(all(angles).into_iter().flatten());
    }
    let end = |points: &[(f64, f64)], seen: bool| {
        let lift = LiftCurve::new(points)?;
        (lift.maximum_lift() > LEAST_MAXIMUM).then_some(Curve { lift, seen })
    };
    let mut angle = STRAIGHT_DEG[STRAIGHT_DEG.len() - 1];
    while angle < LAST_DEG {
        let next: Vec<f64> = (1..=THREADS).map(|k| angle + STEP_DEG * k as f64).collect();
        angle = next[THREADS - 1];
        let found = all(&next);
        for point in found.iter().flatten() {
            let highest = points.iter().map(|p| p.1).fold(f64::MIN, f64::max);
            points.push(*point);
            if point.1 < highest + LEAST_RISE {
                return end(&points, true);
            }
        }
        if found[THREADS - 1].is_none() {
            break;
        }
    }
    end(&points, false)
}

/// Is the contour the same upside down?
fn symmetric(contour: &Contour, inverted: &Contour) -> bool {
    let pairs = contour.points().iter().zip(inverted.points());
    pairs
        .flat_map(|(a, b)| [a[0] - b[0], a[1] - b[1]])
        .all(|d| d.abs() < SYMMETRY_TOLERANCE)
}

/// Upright and inverted lift curves of a contour.
fn both_curves(contour: &Contour, reynolds: f64) -> [Option<Curve>; 2] {
    let Some(inverted) = inverted(contour) else {
        return [None, None];
    };
    if symmetric(contour, &inverted) {
        let curve = lift_curve(contour, reynolds);
        return [curve.clone(), curve];
    }
    let (upright, inverted) = std::thread::scope(|scope| {
        let other = scope.spawn(|| lift_curve(&inverted, reynolds));
        let upright = lift_curve(contour, reynolds);
        (
            upright,
            other
                .join()
                .unwrap_or_else(|e| std::panic::resume_unwind(e)),
        )
    });
    [upright, inverted]
}

/// The contour upside down, in the same order of the points round it.
fn inverted(contour: &Contour) -> Option<Contour> {
    let points = contour.points().iter().rev().map(|p| [p[0], -p[1]]);
    Contour::new(points.collect()).ok()
}

/// Twist of the wing at a station [rad]: the polygons of every wing case.
pub(super) fn twist_rad(project: &Project, y_m: f64) -> f64 {
    let Some(input) = &project.load_cases.regulation else {
        return 0.0;
    };
    let distributions = &project.components.wing.alpha_distributions;
    let used = distributions
        .iter()
        .filter(|d| input.wing.base_distributions.contains(&d.name));
    used.filter_map(|d| {
        let points: Vec<(f64, f64)> = d
            .points
            .as_ref()?
            .iter()
            .map(|p| (p.y_m, p.alpha_deg))
            .collect();
        interpolate(&points, y_m)
    })
    .sum::<f64>()
        * DEG_TO_RAD
}

/// The curve at a station between those of the contours at theirs.
fn curve_at(curves: &[(f64, LiftCurve)], y_m: f64) -> LiftCurve {
    let k = curves.partition_point(|c| c.0 <= y_m);
    if k == 0 || k == curves.len() {
        return curves[k.min(curves.len() - 1)].1.clone();
    }
    let ((y0, inner), (y1, outer)) = (&curves[k - 1], &curves[k]);
    inner.between(outer, (y_m - y0) / (y1 - y0))
}

/// First stall of wing and horizontal surface with flaps and control surfaces
/// at zero, upright and inverted. Surfaces without a contour are left out.
/// Changes nothing in the project.
pub fn compute(project: &Project) -> Result<MaximumLifts, String> {
    let derived = derive(project, NEUTRAL_POINT_FRACTION);
    let aero = &project.aerodynamics;
    let mass = project.mass_cases.iter().map(|m| m.mass_kg);
    let mass = mass.fold(0.0, f64::max);
    if !(mass > 0.0 && derived.wing.area_m2 > 0.0) {
        return Err("mass_cases oder Flügelfläche fehlt".into());
    }
    let speed_kmh = stall_speed_kmh(
        mass,
        isa_density(SEA_LEVEL_ALTITUDE_M),
        derived.wing.area_m2,
        aero.cl_max_clean.unwrap_or(USUAL_MAXIMUM_LIFT),
    );
    let components = &project.components;
    let wing = (
        ParentComponent::Wing,
        Surface::Wing,
        &components.wing,
        &derived.wing,
    );
    let horizontal = components
        .horizontal_tail
        .as_ref()
        .zip(derived.horizontal_tail.as_ref());
    let horizontal =
        horizontal.map(|(s, g)| (ParentComponent::HorizontalTail, Surface::Horizontal, s, g));
    let mut results = MaximumLifts::default();
    for (component, surface, input, geometry) in std::iter::once(wing).chain(horizontal) {
        let failed = |why: &str| format!("{}: {why}", component.label());
        let structure = airfoils::structure_with_profiles(project, input);
        let sections = contours(&structure);
        if sections.is_empty() {
            continue;
        }
        let is_wing = surface == Surface::Wing;
        let wanted = |s| s != Surface::Fin && (s == Surface::Horizontal) != is_wing;
        let airplane = AirplaneLattice::new(project, &derived, 0.0, wanted)
            .ok_or_else(|| failed("kein Wirbelgitter"))?;
        let section = |(y_m, name, points): &(f64, &str, &[ProfilePoint])| {
            let contour = contour(points).map_err(|e| failed(&format!("{name}: {e}")))?;
            let reynolds = reynolds_at(speed_kmh, geometry.chord_at(*y_m).0);
            Ok(both_curves(&contour, reynolds))
        };
        let picked = picked(&sections);
        let curves = std::thread::scope(|scope| {
            let threads: Vec<_> = picked.iter().map(|s| scope.spawn(|| section(s))).collect();
            threads
                .into_iter()
                .map(|h| h.join().unwrap_or_else(|e| std::panic::resume_unwind(e)))
                .collect::<Result<Vec<_>, String>>()
        })?;
        for (index, sign) in [1.0, -1.0].into_iter().enumerate() {
            let mut used: Vec<(f64, LiftCurve)> = Vec::new();
            let mut seen = true;
            let mut without = None;
            for ((y_m, name, _), both) in picked.iter().zip(&curves) {
                match &both[index] {
                    Some(curve) => {
                        used.push((*y_m, curve.lift.clone()));
                        seen &= curve.seen;
                    }
                    None => without = Some(*name),
                }
            }
            let direction = if sign > 0.0 { "CL_max" } else { "CL_min" };
            if let Some(name) = without {
                results.missing.push(failed(&format!(
                    "{direction} nicht berechnet, kein Auftriebsmaximum von {name} gefunden"
                )));
                continue;
            }
            let twist = |y: f64| {
                if is_wing {
                    sign * twist_rad(project, y)
                } else {
                    0.0
                }
            };
            let Some(found) = first_stall(&airplane, surface, geometry, &used, twist) else {
                results.missing.push(failed(&format!(
                    "{direction} nicht berechnet, kein Strömungsabriss gefunden"
                )));
                continue;
            };
            let entered = if sign > 0.0 {
                aero.cl_max_clean
            } else {
                aero.cl_min
            };
            results.found.push(MaximumLift {
                component,
                lift_coefficient: sign * found.0,
                entered: entered.filter(|_| is_wing),
                stall_y_m: found.1,
                half_span_m: geometry.half_span_m,
                reynolds: reynolds_at(speed_kmh, 0.5 * geometry.area_m2 / geometry.half_span_m),
                maxima_seen: seen,
                stations: found
                    .2
                    .into_iter()
                    .map(|s| StallStation {
                        lift_coefficient: sign * s.lift_coefficient,
                        section_maximum: sign * s.section_maximum,
                        ..s
                    })
                    .collect(),
            });
        }
    }
    Ok(results)
}

/// Lift coefficient, station of the first stall and the strips there.
fn first_stall(
    airplane: &AirplaneLattice,
    surface: Surface,
    geometry: &SurfaceGeometry,
    curves: &[(f64, LiftCurve)],
    twist_rad: impl Fn(f64) -> f64,
) -> Option<(f64, f64, Vec<StallStation>)> {
    let part = airplane.part(surface)?;
    let count = airplane.lattice.strips.len();
    // fins on the wing tips keep the straight line of the lattice
    let mut of_strip = vec![None; count];
    let mut angles = vec![0.0; count];
    for (k, &y) in part.strips.clone().zip(&part.stations) {
        of_strip[k] = Some(curve_at(curves, y));
        angles[k] = twist_rad(y);
    }
    let maxima: Vec<f64> = of_strip[part.strips.clone()]
        .iter()
        .flatten()
        .map(LiftCurve::maximum_lift)
        .collect();
    let polars = StripPolars::new(&airplane.lattice, of_strip);
    let (_, strip, flow) = polars.first_stall(&angles, SEARCH_RAD)?;
    let (lift, _) = airplane.whole_lift(&flow.box_loads)?;
    let stations = part
        .stations
        .iter()
        .zip(&flow.lift_coefficients[part.strips.clone()]);
    let stations = stations
        .zip(&maxima)
        .map(
            |((&y_m, &lift_coefficient), &section_maximum)| StallStation {
                y_m,
                lift_coefficient,
                section_maximum,
            },
        )
        .collect();
    Some((
        lift / geometry.area_m2,
        part.stations[strip - part.strips.start],
        stations,
    ))
}

/// The results beside the entered values, as text.
pub fn to_listing(results: &[MaximumLift]) -> String {
    let mut text = format!(
        " Maximalauftrieb ohne Klappen, erster Strömungsabriss aus Wirbelgitter und Profilpolaren, {}\n \
         obere Schätzung; gerechnet wird mit den eingetragenen Werten\n",
        solver().name()
    );
    for r in results {
        let what = if r.lift_coefficient > 0.0 {
            "CL_max"
        } else {
            "CL_min"
        };
        let entered = r
            .entered
            .map_or(String::new(), |v| format!(", eingetragen {v:.2}"));
        text += &format!(
            "\n {} {what}: berechnet {:.2}{entered}; Abriss zuerst bei y = {:.2} m ({:.0} % der Halbspannweite), Re {:.1} Mio\n",
            r.component.label(),
            r.lift_coefficient,
            r.stall_y_m,
            100.0 * r.stall_y_m / r.half_span_m,
            r.reynolds / 1e6,
        );
        if !r.maxima_seen {
            text += "   Höchstwert eines Profils nicht erreicht: der Löser endet vorher, Wert unsicher\n";
        }
        text += "      y [m]      cl   cl_max des Profils\n";
        for s in r
            .stations
            .iter()
            .step_by(r.stations.len().div_ceil(LISTED_STATIONS))
        {
            text += &format!(
                "   {:8.2}  {:6.2}   {:6.2}\n",
                s.y_m, s.lift_coefficient, s.section_maximum
            );
        }
    }
    text
}

/// Most stations in the listing [-].
const LISTED_STATIONS: usize = 10;

#[cfg(test)]
mod tests {
    use super::*;

    fn legacy() -> Project {
        let path = "../../examples/legacy/LEGACY_PROJECT.json";
        crate::project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
    }

    /// Straight sections up to c_l 1.5 on the tapered wing with washout: the
    /// stall begins inboard, the airplane gets less than the section.
    #[test]
    fn the_legacy_wing_stalls_inboard() {
        let project = legacy();
        let derived = derive(&project, NEUTRAL_POINT_FRACTION);
        let wanted = |s| s != Surface::Horizontal && s != Surface::Fin;
        let airplane = AirplaneLattice::new(&project, &derived, 0.0, wanted).unwrap();
        let curve = LiftCurve::new(&[(-0.2, -1.2), (0.25, 1.5)]).unwrap();
        let twist = |y: f64| twist_rad(&project, y);
        assert!((twist(3.886) / DEG_TO_RAD + 2.0).abs() < 1e-9);
        let (lift, y, stations) = first_stall(
            &airplane,
            Surface::Wing,
            &derived.wing,
            &[(0.0, curve)],
            twist,
        )
        .unwrap();
        assert!((1.2..1.5).contains(&lift), "{lift}");
        assert!(y < 0.5 * derived.wing.half_span_m, "{y}");
        assert!(stations
            .iter()
            .all(|s| s.lift_coefficient <= s.section_maximum + 1e-3));
    }

    /// NACA 0012 at Re 6e6: measured 1.61 (C. L. Ladson, NASA TM 4074); the
    /// solver gives up to 10 % more, and the same upside down.
    #[test]
    fn maximum_of_the_naca_0012() {
        let project = legacy();
        let airfoil = project.airfoils.iter().find(|a| a.name == "NACA 0012");
        let points = airfoil.unwrap().points.iter().map(|p| [p.x, p.y]);
        let contour = Contour::new(points.collect()).unwrap();
        assert!(symmetric(&contour, &inverted(&contour).unwrap()));
        let curve = lift_curve(&contour, 6e6).unwrap();
        assert!(curve.seen);
        let maximum = curve.lift.maximum_lift();
        assert!((1.55..1.78).contains(&maximum), "{maximum}");
    }

    /// The whole way on an example; upside down the solver finds no maximum of
    /// the cambered wing section.
    #[test]
    #[ignore = "slow: lift curves up to the stall"]
    fn maximum_lift_of_the_legacy() {
        let results = compute(&legacy()).unwrap();
        assert_eq!(results.missing.len(), 1, "{:?}", results.missing);
        let [wing, tail, tail_inverted] = results.found.as_slice() else {
            panic!("{:?}", results.found);
        };
        assert_eq!(wing.entered, Some(1.5));
        assert!((1.5..1.75).contains(&wing.lift_coefficient));
        assert!(wing.stall_y_m < 0.4 * wing.half_span_m);
        // a symmetric section without twist
        assert!((tail.lift_coefficient + tail_inverted.lift_coefficient).abs() < 1e-9);
        assert!(to_listing(&results.found).contains("eingetragen 1.50"));
    }
}
