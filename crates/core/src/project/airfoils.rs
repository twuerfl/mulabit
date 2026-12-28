//! Airfoils of the project (docs/PROJECT.md "Airfoils"): every contour stands
//! once in `airfoils`, with the chord 1; a surface names the airfoil and its
//! thickness at span stations (`airfoil_stations`). The `profile` steps of the
//! decks are made from them here, one for every span station whose contour
//! differs from the one before. A surface without stations keeps the `profile`
//! steps of its `structure`.
//!
//! A split airfoil (`fowler_flap`) names another airfoil: its structure
//! keeps the contour of that one, its section values come from the main
//! element and the extended flap ([`elements_at`]). It holds from its
//! station up to the next station.

use super::derive::core_planform;
use super::model::{
    Airfoil, AirfoilStation, BoxLayout, FowlerFlapAirfoil, LiftingSurface, ParentComponent,
    Project, Rib, VerticalTail,
};
use super::section_values;
use crate::aero::polar::fowler::{self, FowlerFlap};
use crate::aero::polar::{Contour, PolarError};
use crate::input::json::model::{NormalAngles, Profile, ProfilePoint, Step};
use crate::input::json::InputError;
use std::borrow::Cow;

/// Percent of the chord per chord (unit of the `profile` step).
const PERCENT: f64 = 100.0;
/// Steps per percent of the chord the contour is rounded to [-]: takes the
/// last bits of the change of unit away (0.997261 c = 99.7261 %).
const STEPS_PER_PERCENT: f64 = 1e6;
/// Fewest points of a contour [-]: below it is no closed contour with an
/// upper and a lower side.
const MIN_POINTS: usize = 5;
/// Number on the PROF card, customary with computed normal angles.
const PROFILE_NUMBER: i64 = -1;
/// Longest label of the point lines on the PROF card [characters].
const LABEL_LENGTH: usize = 6;

/// A surface that can take its contour from the airfoil list.
pub trait HasSections {
    fn structure(&self) -> &[Step];
    fn airfoil_stations(&self) -> &[AirfoilStation];
    fn box_layout(&self) -> Option<&BoxLayout>;
    fn ribs(&self) -> &[Rib];
    /// Leading edge and chord [m] over the span station.
    fn edge(&self) -> Box<dyn Fn(f64) -> (f64, f64) + '_>;
}

impl HasSections for LiftingSurface {
    fn structure(&self) -> &[Step] {
        &self.structure
    }
    fn airfoil_stations(&self) -> &[AirfoilStation] {
        &self.airfoil_stations
    }
    fn box_layout(&self) -> Option<&BoxLayout> {
        self.box_layout.as_ref()
    }
    fn ribs(&self) -> &[Rib] {
        &self.ribs
    }
    fn edge(&self) -> Box<dyn Fn(f64) -> (f64, f64) + '_> {
        let planform = core_planform(&self.planform);
        Box::new(move |y| {
            let (chord, leading_edge) = planform.chord_at(y);
            (leading_edge, chord)
        })
    }
}

impl HasSections for VerticalTail {
    fn structure(&self) -> &[Step] {
        &self.structure
    }
    fn airfoil_stations(&self) -> &[AirfoilStation] {
        &self.airfoil_stations
    }
    fn box_layout(&self) -> Option<&BoxLayout> {
        self.box_layout.as_ref()
    }
    fn ribs(&self) -> &[Rib] {
        &self.ribs
    }
    fn edge(&self) -> Box<dyn Fn(f64) -> (f64, f64) + '_> {
        Box::new(|y| {
            let (chord, leading_edge) = self.chord_at(y);
            (leading_edge, chord)
        })
    }
}

/// A contour at a span station.
#[derive(Clone, Debug, PartialEq)]
pub struct SectionContour {
    /// Name of the airfoil, with the thickness if it is scaled; between two
    /// airfoils both names.
    pub name: String,
    /// Where the airfoil comes from.
    pub source: Option<String>,
    /// Points from the trailing edge over the upper side to the nose and back
    /// [chord].
    pub points: Vec<[f64; 2]>,
}

impl SectionContour {
    /// The contour of an airfoil as entered.
    pub fn of(airfoil: &Airfoil) -> SectionContour {
        SectionContour {
            name: airfoil.name.clone(),
            source: airfoil.source.clone(),
            points: airfoil.points.iter().map(|p| [p.x, p.y]).collect(),
        }
    }

    pub(super) fn step(&self) -> Profile {
        let rounded = |v: f64| (v * PERCENT * STEPS_PER_PERCENT).round() / STEPS_PER_PERCENT;
        let wrapped = |source: &String| super::build::wrap(source, super::build::COMMENT_COLUMNS);
        let comment = self.source.as_ref().map(wrapped);
        Profile {
            comment: comment.unwrap_or_default(),
            name: self.name.clone(),
            line_label: self
                .name
                .chars()
                .filter(char::is_ascii_alphanumeric)
                .take(LABEL_LENGTH)
                .collect::<String>()
                .to_uppercase(),
            number: PROFILE_NUMBER,
            normal_angles: NormalAngles::Computed,
            points: self
                .points
                .iter()
                .map(|p| ProfilePoint {
                    x_pct: rounded(p[0]),
                    y_pct: rounded(p[1]),
                    normal_angle_rad: None,
                })
                .collect(),
            dat_lines: None,
        }
    }
}

/// Index of the point farthest ahead.
fn nose(points: &[[f64; 2]]) -> usize {
    (0..points.len())
        .min_by(|&a, &b| points[a][0].total_cmp(&points[b][0]))
        .unwrap_or(0)
}

/// Ordinate of one side at `x`, linear between its points; the end value
/// outside of them.
fn side_at(side: &[[f64; 2]], x: f64) -> f64 {
    let between = side.windows(2).find(|w| {
        let (a, b) = (w[0][0].min(w[1][0]), w[0][0].max(w[1][0]));
        a <= x && x <= b && a < b
    });
    match between {
        Some(w) => w[0][1] + (w[1][1] - w[0][1]) * (x - w[0][0]) / (w[1][0] - w[0][0]),
        None => side
            .iter()
            .min_by(|a, b| (a[0] - x).abs().total_cmp(&(b[0] - x).abs()))
            .map_or(0.0, |p| p[1]),
    }
}

/// Ordinate at the same x on the other side, for every point.
fn opposite(points: &[[f64; 2]]) -> Vec<f64> {
    let nose = nose(points);
    let (upper, lower) = (&points[..=nose], &points[nose..]);
    points
        .iter()
        .enumerate()
        .map(|(i, p)| side_at(if i < nose { lower } else { upper }, p[0]))
        .collect()
}

/// Largest distance of the upper from the lower side, square to the chord line
/// [chord].
pub fn thickness_ratio(points: &[[f64; 2]]) -> f64 {
    points
        .iter()
        .zip(opposite(points))
        .map(|(p, other)| (p[1] - other).abs())
        .fold(0.0, f64::max)
}

/// Strips in which the area of a contour is summed up [-]: below 0.1 % error
/// for a section between two spars.
const AREA_STRIPS: usize = 100;

/// Area of a contour between two places behind the nose [chord^2] and the place
/// of its centre [chord].
pub(super) fn area_between(points: &[[f64; 2]], from: f64, to: f64) -> (f64, f64) {
    let nose = nose(points);
    let (upper, lower) = (&points[..=nose], &points[nose..]);
    let width = (to - from) / AREA_STRIPS as f64;
    let (mut area, mut moment) = (0.0, 0.0);
    for k in 0..AREA_STRIPS {
        let x = from + (k as f64 + 0.5) * width;
        let strip = (side_at(upper, x) - side_at(lower, x)).max(0.0) * width.max(0.0);
        area += strip;
        moment += strip * x;
    }
    (area, if area > 0.0 { moment / area } else { from })
}

/// The contour with another thickness, the camber line kept.
fn with_thickness(points: &[[f64; 2]], ratio: f64) -> Vec<[f64; 2]> {
    let factor = ratio / thickness_ratio(points);
    points
        .iter()
        .zip(opposite(points))
        .map(|(p, other)| {
            let camber = 0.5 * (p[1] + other);
            [p[0], camber + factor * (p[1] - camber)]
        })
        .collect()
}

/// The airfoil `name` with its contour: a split one stands for the
/// airfoil it divides.
pub fn airfoil<'a>(project: &'a Project, name: &str) -> Option<&'a Airfoil> {
    let found = entry(project, name)?;
    match &found.fowler_flap {
        Some(split) => entry(project, &split.airfoil).filter(|a| a.fowler_flap.is_none()),
        None => Some(found),
    }
}

/// The entry `name` of `airfoils` as it stands.
pub fn entry<'a>(project: &'a Project, name: &str) -> Option<&'a Airfoil> {
    project.airfoils.iter().find(|a| a.name == name)
}

/// The Fowler flap of a split airfoil in chord fractions and radians.
pub fn fowler_flap(split: &FowlerFlapAirfoil) -> FowlerFlap {
    FowlerFlap {
        flap_chord: split.flap_chord_pct / PERCENT,
        lip: split.lip_pct / PERCENT,
        deflection_rad: split.deflection_deg.to_radians(),
        gap: split.gap_pct / PERCENT,
        overlap: split.overlap_pct / PERCENT,
    }
}

/// Main element and extended flap at span station `y_m`, cut from the
/// contour there: where the station at or inside `y_m` has a split
/// airfoil (it holds up to the next station). None elsewhere.
pub fn elements_at(
    project: &Project,
    stations: &[AirfoilStation],
    y_m: f64,
) -> Option<Result<[Contour; 2], PolarError>> {
    split_at(project, stations, y_m, fowler::elements)
}

/// The Fowler flap of the split airfoil holding at span station `y_m`
/// (the station at or inside it); None where the airfoil is not split.
pub fn split_flap_at(
    project: &Project,
    stations: &[AirfoilStation],
    y_m: f64,
) -> Option<FowlerFlap> {
    let inner = stations.iter().rev().find(|s| s.y_m <= y_m)?;
    entry(project, &inner.airfoil)?
        .fowler_flap
        .as_ref()
        .map(fowler_flap)
}

/// A way to cut a contour into main element and flap.
type Cut = fn(&Contour, &FowlerFlap) -> Result<[Contour; 2], PolarError>;

fn split_at(
    project: &Project,
    stations: &[AirfoilStation],
    y_m: f64,
    cut: Cut,
) -> Option<Result<[Contour; 2], PolarError>> {
    let inner = stations.iter().rev().find(|s| s.y_m <= y_m)?;
    let split = entry(project, &inner.airfoil)?.fowler_flap.as_ref()?;
    let contour = contour_at(project, stations, y_m)?;
    Some(Contour::new(contour.points).and_then(|c| cut(&c, &fowler_flap(split))))
}

/// One airfoil with the thickness asked for.
pub(super) fn scaled(airfoil: &Airfoil, ratio: Option<f64>) -> SectionContour {
    let mut contour = SectionContour::of(airfoil);
    if let Some(ratio) = ratio {
        contour.points = with_thickness(&contour.points, ratio);
        contour.name = format!("{} t={:.1}%", airfoil.name, ratio * PERCENT);
    }
    contour
}

/// The contour at span station `y_m`: between two stations linear in the
/// thickness, between two airfoils linear in the ordinates; outside of the
/// stations the nearest one. None without stations (or with an unknown name).
pub fn contour_at(
    project: &Project,
    stations: &[AirfoilStation],
    y_m: f64,
) -> Option<SectionContour> {
    let after = stations.partition_point(|s| s.y_m <= y_m);
    let last = stations.len().checked_sub(1)?;
    let inner = &stations[after.saturating_sub(1).min(last)];
    let outer = stations.get(after).unwrap_or(inner);
    let (a, b) = (
        airfoil(project, &inner.airfoil)?,
        airfoil(project, &outer.airfoil)?,
    );
    let width = outer.y_m - inner.y_m;
    let share = if width > 0.0 {
        ((y_m - inner.y_m) / width).clamp(0.0, 1.0)
    } else {
        0.0
    };
    if share == 0.0 || inner.same_section(outer) {
        return Some(scaled(a, inner.thickness_ratio));
    }
    if a.name == b.name {
        let ratio = |s: &AirfoilStation, airfoil: &Airfoil| {
            s.thickness_ratio
                .unwrap_or_else(|| thickness_ratio(&SectionContour::of(airfoil).points))
        };
        let (from, to) = (ratio(inner, a), ratio(outer, b));
        return Some(scaled(a, Some(from + (to - from) * share)));
    }
    let (from, to) = (
        scaled(a, inner.thickness_ratio),
        scaled(b, outer.thickness_ratio),
    );
    let (nose_from, nose_to) = (nose(&from.points), nose(&to.points));
    let points = from
        .points
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let side = if i <= nose_from {
                &to.points[..=nose_to]
            } else {
                &to.points[nose_to..]
            };
            [p[0], p[1] + (side_at(side, p[0]) - p[1]) * share]
        })
        .collect();
    Some(SectionContour {
        name: format!("{} / {}", from.name, to.name),
        source: from.source,
        points,
    })
}

/// The contour of a surface at `y_m` as points of the `profile` step: from the
/// airfoil stations, else the first `profile` step.
pub fn profile_at(
    project: &Project,
    surface: &dyn HasSections,
    y_m: f64,
) -> Option<Vec<ProfilePoint>> {
    if let Some(contour) = contour_at(project, surface.airfoil_stations(), y_m) {
        return Some(contour.step().points);
    }
    surface.structure().iter().find_map(|step| match step {
        Step::Profile(p) => Some(p.points.clone()),
        _ => None,
    })
}

/// The steps of a surface with the `profile` steps of its airfoil stations and
/// the `webs` and `partition` steps of its spar lines, each where it changes.
pub fn structure_with_profiles<'a>(
    project: &Project,
    surface: &'a dyn HasSections,
) -> Cow<'a, [Step]> {
    let structure = super::box_layout::structure_with_spars(surface);
    let stations = surface.airfoil_stations();
    if contour_at(project, stations, 0.0).is_none() {
        return structure;
    }
    Cow::Owned(super::box_layout::with_station_steps(
        &structure,
        |y| contour_at(project, stations, y).map(|c| c.step()),
        |a, b| a.points == b.points,
        |profile| vec![Step::Profile(profile)],
    ))
}

/// The surfaces of a project with their keys.
pub fn surfaces(project: &Project) -> impl Iterator<Item = (&'static str, &dyn HasSections)> {
    let c = &project.components;
    let surfaces: [(&'static str, Option<&dyn HasSections>); 3] = [
        ("wing", Some(&c.wing)),
        (
            "horizontal_tail",
            c.horizontal_tail.as_ref().map(|t| t as &dyn HasSections),
        ),
        (
            "vertical_tail",
            c.vertical_tail.as_ref().map(|t| t as &dyn HasSections),
        ),
    ];
    surfaces.into_iter().filter_map(|(key, s)| Some((key, s?)))
}

/// The polars computed so far for the contours of the project (both ways
/// up, as entered and as the decks carry them), for the project file.
pub fn kept_polars(project: &Project) -> super::model::PolarCache {
    use crate::aero::polar::{cache, solver, Contour};
    let mut contours: Vec<Contour> = uses(project)
        .into_iter()
        .filter_map(|u| Contour::new(u.contour.points).ok())
        .collect();
    for (_, surface) in surfaces(project) {
        let structure = structure_with_profiles(project, surface);
        contours.extend(
            section_values::contours(&structure)
                .into_iter()
                .filter_map(|(_, _, points)| section_values::contour(points).ok()),
        );
    }
    let mut keys: Vec<u64> = contours
        .iter()
        .flat_map(|c| [Some(c.clone()), c.inverted()])
        .flatten()
        .map(|c| cache::contour_key(&c))
        .collect();
    keys.extend(
        uses(project)
            .into_iter()
            .filter(|u| !u.elements.is_empty())
            .map(|u| cache::elements_key(&u.elements)),
    );
    keys.extend(
        section_values::split_flaps(project)
            .into_iter()
            .filter_map(|d| d.elements.ok())
            .map(|e| cache::elements_key(&e)),
    );
    keys.sort_unstable();
    keys.dedup();
    cache::kept_for(solver(), &keys)
}

/// A surface by its key ("wing", "horizontal_tail", "vertical_tail").
pub fn surface<'a>(project: &'a Project, key: &str) -> Option<&'a dyn HasSections> {
    surfaces(project).find(|s| s.0 == key).map(|s| s.1)
}

/// A contour on the aircraft.
#[derive(Clone, Debug, PartialEq)]
pub struct Use {
    pub component: ParentComponent,
    /// Span station [m].
    pub y_m: f64,
    pub chord_m: f64,
    /// Name of the airfoil without its thickness.
    pub airfoil: String,
    pub contour: SectionContour,
    /// Main element and extended flap of a split airfoil; empty for one
    /// contour.
    pub elements: Vec<Contour>,
    /// Main element with the real cove and the retracted flap of a split
    /// airfoil, for drawing; empty for one contour.
    pub nested: Vec<Contour>,
}

/// The contours of the surfaces at their airfoil stations; without stations
/// those of the `profile` steps.
pub fn uses(project: &Project) -> Vec<Use> {
    let c = &project.components;
    let mut all = Vec::new();
    let mut add = |component, surface: &dyn HasSections, chord: &dyn Fn(f64) -> f64| {
        let mut push =
            |y_m: f64, airfoil: &str, contour: SectionContour, split: [Vec<Contour>; 2]| {
                let [elements, nested] = split;
                all.push(Use {
                    component,
                    y_m,
                    chord_m: chord(y_m),
                    airfoil: airfoil.to_string(),
                    contour,
                    elements,
                    nested,
                })
            };
        let stations = surface.airfoil_stations();
        for station in stations {
            if let Some(contour) = contour_at(project, stations, station.y_m) {
                let split = |cut: Cut| {
                    split_at(project, stations, station.y_m, cut)
                        .and_then(Result::ok)
                        .map_or_else(Vec::new, Vec::from)
                };
                let split = [split(fowler::elements), split(fowler::nested)];
                push(station.y_m, &station.airfoil, contour, split);
            }
        }
        if surface.airfoil_stations().is_empty() {
            for (y_m, name, points) in section_values::contours(surface.structure()) {
                let unit = |p: &ProfilePoint| [p.x_pct / PERCENT, p.y_pct / PERCENT];
                push(
                    y_m,
                    name,
                    SectionContour {
                        name: name.to_string(),
                        source: None,
                        points: points.iter().map(unit).collect(),
                    },
                    [Vec::new(), Vec::new()],
                );
            }
        }
    };
    let wing = core_planform(&c.wing.planform);
    add(ParentComponent::Wing, &c.wing, &|y| wing.chord_at(y).0);
    if let Some(tail) = &c.horizontal_tail {
        let planform = core_planform(&tail.planform);
        add(ParentComponent::HorizontalTail, tail, &|y| {
            planform.chord_at(y).0
        });
    }
    if let Some(fin) = &c.vertical_tail {
        add(ParentComponent::VerticalTail, fin, &|y| fin.chord_at(y).0);
    }
    all
}

/// Rules of `airfoils` and `airfoil_stations`.
pub fn check(project: &Project, errors: &mut Vec<InputError>) {
    let mut error = |path: String, message: String| errors.push(InputError::new(path, message));
    for (i, a) in project.airfoils.iter().enumerate() {
        let path = format!("airfoils[{i}]");
        if a.name.trim().is_empty() {
            error(format!("{path}.name"), "needs a name".into());
        }
        if project.airfoils[..i].iter().any(|b| b.name == a.name) {
            error(
                format!("{path}.name"),
                format!("\"{}\" is there twice", a.name),
            );
        }
        if let Some(split) = &a.fowler_flap {
            check_split(project, a, split, &path, &mut error);
            continue;
        }
        let points = SectionContour::of(a).points;
        let nose = nose(&points);
        let closed = points.first() == points.last();
        if points.len() < MIN_POINTS || nose == 0 || nose + 1 == points.len() || !closed {
            error(
                format!("{path}.points"),
                "must run from the trailing edge over the upper side to the nose and back to \
                 the same point"
                    .into(),
            );
        } else if thickness_ratio(&points) <= 0.0 {
            error(format!("{path}.points"), "contour without thickness".into());
        }
    }
    for (key, surface) in surfaces(project) {
        let stations = surface.airfoil_stations();
        let path = format!("components.{key}.airfoil_stations");
        for (i, station) in stations.iter().enumerate() {
            if airfoil(project, &station.airfoil).is_none() {
                error(
                    format!("{path}[{i}].airfoil"),
                    format!("no airfoil \"{}\" in airfoils", station.airfoil),
                );
            }
            if station
                .thickness_ratio
                .is_some_and(|t| !(t > 0.0 && t < 1.0))
            {
                error(
                    format!("{path}[{i}].thickness_ratio"),
                    "must lie between 0 and 1".into(),
                );
            }
            if i > 0 && station.y_m <= stations[i - 1].y_m {
                error(
                    format!("{path}[{i}].y_m"),
                    "the stations must run from the root to the tip".into(),
                );
            }
        }
        let profile = |s: &Step| matches!(s, Step::Profile(_));
        if !stations.is_empty() && surface.structure().iter().any(profile) {
            error(
                path,
                "give either airfoil_stations or profile steps in structure, not both".into(),
            );
        }
    }
}

/// Rules of a split airfoil: no points of its own, the split airfoil
/// has points, the flap can be cut from it.
fn check_split(
    project: &Project,
    a: &Airfoil,
    split: &FowlerFlapAirfoil,
    path: &str,
    error: &mut impl FnMut(String, String),
) {
    if !a.points.is_empty() {
        error(
            format!("{path}.points"),
            "give either points or fowler_flap, not both".into(),
        );
    }
    let base = entry(project, &split.airfoil);
    match base {
        None => error(
            format!("{path}.fowler_flap.airfoil"),
            format!("no airfoil \"{}\" in airfoils", split.airfoil),
        ),
        Some(b) if b.fowler_flap.is_some() => error(
            format!("{path}.fowler_flap.airfoil"),
            "must name an airfoil with points".into(),
        ),
        Some(b) => {
            let cut = Contour::new(SectionContour::of(b).points)
                .and_then(|c| fowler::elements(&c, &fowler_flap(split)));
            if let Err(e) = cut {
                error(format!("{path}.fowler_flap"), e.0);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A polar of the first section of the Legacy is written with the
    /// project and read again on opening.
    #[test]
    fn kept_polars_go_with_the_project() {
        use crate::aero::polar::{cache, section_polar, solver, Flow};
        let path = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../examples/legacy/LEGACY_PROJECT.json"
        );
        let project = super::super::from_json(&std::fs::read_to_string(path).unwrap()).unwrap();
        let first = uses(&project).remove(0);
        let contour = crate::aero::polar::Contour::new(first.contour.points).unwrap();
        let flow = Flow {
            reynolds: 2.345_678e6,
            mach: 0.0,
        };
        section_polar(solver(), &contour, flow).unwrap();
        let mut saved = project.clone();
        saved.polar_cache = kept_polars(&project);
        let key = format!("{:016x}", cache::contour_key(&contour));
        let text = super::super::to_json(&saved);
        let read = super::super::from_json(&text).unwrap();
        let polar = read
            .polar_cache
            .polars
            .iter()
            .find(|p| p.contour == key && p.reynolds == flow.reynolds);
        assert!(polar.is_some_and(|p| !p.states.is_empty()));
        assert!(read == project, "the kept polars are no input");
    }

    /// Cambered section: parabolic camber 2 %, thickness 12 %, 21 stations.
    fn section(name: &str, camber: f64, thickness: f64) -> Airfoil {
        let half = |x: f64| thickness * 2.0 * x * (1.0 - x);
        let line = |x: f64| camber * 4.0 * x * (1.0 - x);
        let x = |k: usize| k as f64 / 20.0;
        let upper = (0..=20).rev().map(|k| (x(k), line(x(k)) + half(x(k))));
        let lower = (1..=20).map(|k| (x(k), line(x(k)) - half(x(k))));
        Airfoil {
            name: name.into(),
            source: None,
            points: upper
                .chain(lower)
                .map(|(x, y)| super::super::model::AirfoilPoint { x, y })
                .collect(),
            fowler_flap: None,
        }
    }

    fn project(airfoils: Vec<Airfoil>) -> Project {
        let text = include_str!("../../../../examples/legacy/LEGACY_PROJECT.json");
        let mut project = super::super::from_json(text).unwrap();
        project.airfoils.extend(airfoils);
        project
    }

    fn station(y_m: f64, airfoil: &str, thickness_ratio: Option<f64>) -> AirfoilStation {
        AirfoilStation {
            y_m,
            airfoil: airfoil.into(),
            thickness_ratio,
        }
    }

    #[test]
    fn thickness_is_scaled_about_the_camber_line() {
        let points = SectionContour::of(&section("A", 0.02, 0.12)).points;
        assert!((thickness_ratio(&points) - 0.12).abs() < 1e-12);
        let thick = with_thickness(&points, 0.18);
        assert!((thickness_ratio(&thick) - 0.18).abs() < 1e-12);
        // upper and lower ordinate at half chord: camber 2 % +- 9 %
        assert!((thick[10][1] - 0.11).abs() < 1e-12);
        assert!((thick[30][1] + 0.07).abs() < 1e-12);
    }

    #[test]
    fn contours_between_the_stations() {
        let p = project(vec![section("A", 0.0, 0.10), section("B", 0.04, 0.20)]);
        let stations = [
            station(0.0, "A", None),
            station(2.0, "A", Some(0.14)),
            station(4.0, "B", None),
        ];
        let at = |y: f64| contour_at(&p, &stations, y).unwrap();
        assert_eq!(
            at(0.0).points,
            SectionContour::of(&p.airfoils[p.airfoils.len() - 2]).points
        );
        assert!((thickness_ratio(&at(1.0).points) - 0.12).abs() < 1e-12);
        // halfway between the airfoils: thickness 17 %, camber 2 %
        let mixed = at(3.0).points;
        assert!((mixed[10][1] - 0.105).abs() < 1e-12);
        assert!((mixed[30][1] + 0.065).abs() < 1e-12);
        assert_eq!(at(9.0).name, "B");
        assert!(contour_at(&p, &[], 1.0).is_none());
    }

    #[test]
    fn stations_and_profile_steps_exclude_each_other() {
        let mut p = project(vec![section("A", 0.0, 0.10)]);
        p.components.wing.airfoil_stations = vec![station(0.0, "C", Some(2.0))];
        p.components.wing.structure.insert(
            0,
            Step::Profile(SectionContour::of(&section("D", 0.0, 0.1)).step()),
        );
        let mut errors = Vec::new();
        check(&p, &mut errors);
        let paths: Vec<_> = errors.iter().map(|e| e.path.as_str()).collect();
        let path = "components.wing.airfoil_stations";
        assert_eq!(
            paths,
            [
                format!("{path}[0].airfoil"),
                format!("{path}[0].thickness_ratio"),
                path.to_string()
            ]
        );
    }
}
