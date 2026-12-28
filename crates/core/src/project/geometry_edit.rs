//! Changes of the geometry by hand (GUI): an element of the aircraft
//! ([`GeometryItem`]) has a few values ([`fields`]) that can be set one at a
//! time ([`set`]), independent of the display. The changed project is
//! checked by [`super::validate`] and built like the project file.

use super::airfoils::HasSections;
use super::derive::{core_planform, OutlineStation, SHAPE_FACTOR_RANGE};
use super::frames::LOAD_INTRODUCTION_TOLERANCE_M;
use super::layup_edit::follow_derived_segments;
use super::model::*;
use super::optimizer::geometry::{owner_layout_mut, ATTACHED_BOUNDARY_PCT};
use super::owner::surface_parts;
use crate::input::json::{ChordPoint, HalfWidthPoint, LeadingEdgePoint, Step, Web};
use crate::section::station_input::Planform;
use std::borrow::Cow;
use std::ops::RangeInclusive;

/// Span stations closer than this are the same station [m].
const SAME_STATION_M: f64 = 1e-6;
/// Smallest distance between two stations of an outline, and smallest
/// length of a cutout [m]: keeps the order of the points.
const MIN_GAP_M: f64 = 0.01;
/// Smallest distance of two webs, and of a web from the leading and
/// trailing edge [% chord]: keeps their order. Below the distance at which a
/// spar of the Starship example ends beside the next one (0.9 %).
const MIN_WEB_GAP_PCT: f64 = 0.5;
/// Range of the entered chords [m].
const CHORD_RANGE_M: RangeInclusive<f64> = 0.05..=20.0;
/// Largest entered offset of a leading edge or span [m].
const MAX_LENGTH_M: f64 = 50.0;
/// Range of the entered chord of a control surface [% of the local chord].
const SURFACE_CHORD_RANGE_PCT: (f64, f64) = (5.0, 80.0);
/// Range of the used share of a tank volume [%].
const VOLUME_USE_RANGE_PCT: (f64, f64) = (10.0, 100.0);
/// Largest entered capacity of a tank [kg].
const MAX_CAPACITY_KG: f64 = 50_000.0;
/// Range of the fuel density [kg/m^3]: gasoline to kerosene with margin.
const FUEL_DENSITY_RANGE: (f64, f64) = (500.0, 1100.0);
/// Density entered with the first wet zone of a project without one [kg/m^3]:
/// Avgas 100LL (about 720 at 15 °C). It then stands in the project and can be
/// changed there.
const NEW_FUEL_DENSITY: f64 = 720.0;
/// Outer end of a new wet zone that could reach the tip [half span]: a tank
/// ends before the tip.
const NEW_TANK_END: f64 = 0.95;
/// Stations at which the fuselage width beside the wing root is taken.
const ROOT_WIDTH_SAMPLES: usize = 20;
/// Largest entered half width and half height of the fuselage [m].
const MAX_HALF_SIZE_M: f64 = super::MAX_SECTION_SIZE_M;
/// Smallest half width and half height of a named cross section [m] (1 mm,
/// the card resolution); zero is only allowed as an own number (nose, tail).
pub(super) const MIN_SECTION_SIZE_M: f64 = 1e-3;
/// Shape factor of an elliptic section, shown where no structure range
/// gives one.
const ELLIPSE_FACTOR: f64 = 1.0;
/// Decimals of the computed positions [m, % chord]: removes the noise of
/// the shift.
const DECIMALS: i32 = 6;

/// An element of the geometry. `component`: "wing", "horizontal_tail" or
/// "vertical_tail".
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum GeometryItem {
    /// Rib (index in `ribs`).
    Rib { component: String, index: usize },
    /// Station of the planform (index in [`stations`]).
    Station { component: String, index: usize },
    /// Web (number) over the whole span.
    Web { component: String, number: i64 },
    /// Fuselage frame (index in `frames`).
    Frame { index: usize },
    /// Fuselage cutout (index in `cutouts`).
    Cutout { index: usize },
    /// Control surface (index in `control_surfaces`).
    ControlSurface { component: String, index: usize },
    /// Support (hinge or track) of a control surface.
    Support {
        component: String,
        surface: usize,
        index: usize,
    },
    /// Fuel tank of the wing (index in `fuel_tanks`).
    Tank { index: usize },
    /// Point of the fuselage outline in the top view (index in
    /// `half_width`).
    HalfWidth { index: usize },
    /// Point of the fuselage outline in the side view (index in `height`).
    Height { index: usize },
}

/// A value of an element.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GeometryField {
    /// Span station [m].
    Y,
    /// Chord [m].
    Chord,
    /// Leading edge behind the root leading edge [m].
    LeadingEdge,
    /// Web at the same place over the span [% chord].
    WebChordPct,
    /// Web whose place in the chord varies: distance behind the leading
    /// edge at its first section [m]; the web is shifted parallel.
    WebX,
    /// Fuselage station [m].
    X,
    /// Forward and aft end of a cutout [m].
    XStart,
    XEnd,
    /// Sill and upper edge of a cutout, global z [m].
    Sill,
    UpperEdge,
    /// Inner and outer end of a control surface [m].
    YStart,
    YEnd,
    /// Chord of a control surface [% of the local chord], or at its inner
    /// and outer end [m].
    SurfaceChordPct,
    InnerChord,
    OuterChord,
    /// Half width of the fuselage [m].
    HalfWidth,
    /// Section axis of the fuselage, global z [m], and the half heights
    /// above and below it [m].
    AxisZ,
    Upper,
    Lower,
    /// Shape factor of the section above and below the axis at a station
    /// of the side outline (1 = ellipse).
    UpperShape,
    LowerShape,
    /// Inner and outer end of a tank [m].
    TankStart,
    TankEnd,
    /// Entered fuel in the full tank of one side [kg].
    Capacity,
    /// Used share of the volume of a tank [%] and density of the fuel
    /// [kg/m^3].
    VolumeUsePct,
    FuelDensity,
}

/// A value with its allowed range.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FieldValue {
    pub field: GeometryField,
    pub value: f64,
    pub min: f64,
    pub max: f64,
}

/// Station of a planform: a point of the chord table, of the leading-edge
/// table or of both.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlanformStation {
    pub y_m: f64,
    pub chord_m: Option<f64>,
    pub leading_edge_x_m: Option<f64>,
}

/// The stations of the planform from the root to the tip.
pub fn stations(project: &Project, component: &str) -> Vec<PlanformStation> {
    let c = &project.components;
    let surface = match component {
        "wing" => &c.wing,
        "horizontal_tail" => match &c.horizontal_tail {
            Some(tail) => tail,
            None => return Vec::new(),
        },
        "vertical_tail" => {
            return c.vertical_tail.as_ref().map_or(Vec::new(), |fin| {
                [
                    (0.0, fin.root_chord_m, None),
                    (
                        fin.height_m,
                        fin.tip_chord_m,
                        Some(fin.tip_leading_edge_offset_m),
                    ),
                ]
                .map(|(y_m, chord_m, leading_edge_x_m)| PlanformStation {
                    y_m,
                    chord_m: Some(chord_m),
                    leading_edge_x_m,
                })
                .to_vec()
            });
        }
        _ => return Vec::new(),
    };
    let chord = &surface.planform.chord;
    let edge = &surface.planform.leading_edge;
    let mut y: Vec<f64> = chord.iter().map(|p| p.y_m).collect();
    y.extend(edge.iter().map(|p| p.y_m));
    y.sort_by(f64::total_cmp);
    y.dedup_by(|a, b| same(*a, *b));
    y.into_iter()
        .map(|y_m| PlanformStation {
            y_m,
            chord_m: chord.iter().find(|p| same(p.y_m, y_m)).map(|p| p.chord_m),
            leading_edge_x_m: edge.iter().find(|p| same(p.y_m, y_m)).map(|p| p.x_m),
        })
        .collect()
}

fn same(a: f64, b: f64) -> bool {
    (a - b).abs() < SAME_STATION_M
}

fn round(value: f64) -> f64 {
    let scale = 10f64.powi(DECIMALS);
    (value * scale).round() / scale
}

/// Chord at y from the stations (linear between them) [m]. Differs from
/// [`super::derive::interpolate`] in the last bit at the tip.
fn chord_at(stations: &[PlanformStation], y_m: f64) -> Option<f64> {
    let points: Vec<(f64, f64)> = stations
        .iter()
        .filter_map(|s| Some((s.y_m, s.chord_m?)))
        .collect();
    let next = points.partition_point(|p| p.0 < y_m);
    let (a, b) = match next {
        0 => return points.first().map(|p| p.1),
        n if n == points.len() => return points.last().map(|p| p.1),
        n => (points[n - 1], points[n]),
    };
    Some(a.1 + (b.1 - a.1) * (y_m - a.0) / (b.0 - a.0))
}

/// The steps of a surface with its webs.
fn structure<'a>(project: &'a Project, component: &str) -> Option<Cow<'a, [Step]>> {
    super::airfoils::surface(project, component).map(super::box_layout::structure_with_spars)
}

fn structure_mut<'a>(project: &'a mut Project, component: &str) -> Option<&'a mut Vec<Step>> {
    surface_parts(project, component).map(|p| p.structure)
}

/// The ribs of a lifting surface.
pub fn ribs<'a>(project: &'a Project, component: &str) -> &'a [Rib] {
    super::airfoils::surface(project, component).map_or(&[], |s| s.ribs())
}

fn ribs_mut<'a>(project: &'a mut Project, component: &str) -> Option<&'a mut Vec<Rib>> {
    surface_parts(project, component).map(|p| p.ribs)
}

/// The control surfaces of a lifting surface.
pub fn control_surfaces<'a>(project: &'a Project, component: &str) -> &'a [ControlSurface] {
    let lists = project.components.control_surface_lists();
    let list = lists.into_iter().find(|(p, _)| p.key() == component);
    list.map_or(&[], |(_, surfaces)| surfaces)
}

fn control_surface_mut<'a>(
    project: &'a mut Project,
    component: &str,
    index: usize,
) -> Option<&'a mut ControlSurface> {
    let surfaces = surface_parts(project, component)?.control_surfaces;
    surfaces.get_mut(index)
}

/// Values of a control surface: both ends, limited by the neighbours and
/// by the supports between them (a support at an end moves with it), and
/// its chord.
fn surface_fields(project: &Project, component: &str, index: usize) -> Option<Vec<FieldValue>> {
    let surfaces = control_surfaces(project, component);
    let surface = surfaces.get(index)?;
    let outline = stations(project, component);
    let tip = outline.last()?.y_m;
    let (start, end) = (surface.y_start_m, surface.y_end_m);
    let others = || {
        surfaces
            .iter()
            .enumerate()
            .filter(move |(k, _)| *k != index)
    };
    let inboard = others()
        .map(|(_, s)| s.y_end_m)
        .filter(|y| *y <= start + SAME_STATION_M)
        .fold(0.0, f64::max);
    let outboard = others()
        .map(|(_, s)| s.y_start_m)
        .filter(|y| *y >= end - SAME_STATION_M)
        .fold(tip, f64::min);
    // the supports that stay when an end moves
    let supports = |moving: f64| {
        surface
            .hinges
            .iter()
            .map(|h| h.y_m)
            .filter(move |y| !same(*y, moving))
    };
    let gap = |y: f64| {
        if supports(y).count() < surface.hinges.len() {
            MIN_GAP_M
        } else {
            0.0
        }
    };
    let start_max = supports(start).fold(end - MIN_GAP_M, |m, y| m.min(y - gap(start)));
    let end_min = supports(end).fold(start + MIN_GAP_M, |m, y| m.max(y + gap(end)));
    // a given value outside the range (an unusual input) stays possible
    let value = |field, value: f64, min: f64, max: f64| FieldValue {
        field,
        value,
        min: min.min(value),
        max: max.max(value),
    };
    let mut list = vec![
        value(GeometryField::YStart, start, inboard, start_max),
        value(GeometryField::YEnd, end, end_min, outboard),
    ];
    let (low, high) = SURFACE_CHORD_RANGE_PCT;
    match surface.chord_m {
        Some(ends) => {
            for (field, chord_m, y) in [
                (GeometryField::InnerChord, ends.inner, start),
                (GeometryField::OuterChord, ends.outer, end),
            ] {
                let local = chord_at(&outline, y)? / 100.0;
                list.push(value(field, chord_m, low * local, high * local));
            }
        }
        None => list.push(value(
            GeometryField::SurfaceChordPct,
            surface.chord_pct?,
            low,
            high,
        )),
    }
    Some(list)
}

/// Moves what lies at span station `from` of a control surface (support,
/// actuator) and the rib under that support to `to`. A rib that also
/// carries another control surface stays.
fn move_support(
    project: &mut Project,
    component: &str,
    index: usize,
    from: f64,
    to: f64,
) -> Option<()> {
    let carried = |s: &ControlSurface| s.hinges.iter().any(|h| same(h.y_m, from));
    let surfaces = control_surfaces(project, component);
    let has_support = carried(surfaces.get(index)?);
    let shared = surfaces
        .iter()
        .enumerate()
        .any(|(k, s)| k != index && carried(s));
    let surface = control_surface_mut(project, component, index)?;
    for hinge in surface.hinges.iter_mut().filter(|h| same(h.y_m, from)) {
        hinge.y_m = to;
    }
    if let Some(y) = surface.actuator.as_mut().and_then(|a| a.y_m.as_mut()) {
        if same(*y, from) {
            *y = to;
        }
    }
    if has_support && !shared {
        for rib in ribs_mut(project, component)? {
            if same(rib.y_m, from) {
                rib.y_m = to;
            }
        }
    }
    Some(())
}

/// The webs at the root of a lifting surface on the fuselage: component
/// and global x of the upper end [m].
fn root_webs(project: &Project) -> Vec<(&'static str, i64, f64)> {
    let c = &project.components;
    let fin = c
        .vertical_tail
        .as_ref()
        .filter(|fin| fin.wing_tips().is_none())
        .and_then(|fin| fin.placement);
    let roots = [
        ("wing", Some(c.wing.placement.root_leading_edge_x_m)),
        (
            "horizontal_tail",
            c.horizontal_tail
                .as_ref()
                .map(|t| t.placement.root_leading_edge_x_m),
        ),
        ("vertical_tail", fin.map(|p| p.root_leading_edge_x_m)),
    ];
    let mut webs = Vec::new();
    for (component, root_x_m) in roots {
        let (Some(root_x_m), Some(steps)) = (root_x_m, structure(project, component)) else {
            continue;
        };
        let Some(chord_m) = chord_at(&stations(project, component), 0.0) else {
            continue;
        };
        let first = steps
            .iter()
            .position(|s| matches!(s, Step::WingSections(_)))
            .unwrap_or(0);
        for web in webs_at(&steps, first) {
            let x = web.upper_chord_pct / 100.0 * chord_m + web.upper_offset_cm / 100.0;
            webs.push((component, web.number, root_x_m + x));
        }
    }
    webs
}

/// Moves a frame and what ends exactly at it: structure ranges, computed
/// sections, sill longerons, engine compartment.
fn move_frame(fuselage: &mut Fuselage, index: usize, to: f64) -> Option<()> {
    let frame = &mut fuselage.frames.get_mut(index)?.x_m;
    let from = std::mem::replace(frame, to);
    let structure = fuselage.structure.iter_mut();
    let sections_and_ranges = structure.flat_map(|s| {
        let ranges = s.ranges.iter_mut();
        let ends = ranges.flat_map(|r| [&mut r.x_start_m, &mut r.x_end_m]);
        s.sections.iter_mut().map(|s| &mut s.x_m).chain(ends)
    });
    let longerons = fuselage
        .cutouts
        .iter_mut()
        .filter_map(|c| c.sill_longeron.as_mut())
        .flat_map(|l| [&mut l.x_start_m, &mut l.x_end_m]);
    let engine = fuselage.engine_compartment.iter_mut();
    let engine = engine.flat_map(|e| [&mut e.x_start_m, &mut e.x_end_m]);
    for x in sections_and_ranges.chain(longerons).chain(engine) {
        if same(*x, from) {
            *x = to;
        }
    }
    Some(())
}

/// Moves the attachment frames with the webs they carry: `before` are the
/// root webs before the change. A frame that also carries a web of another
/// surface stays.
fn frames_follow_webs(project: &mut Project, before: &[(&'static str, i64, f64)]) {
    let after = root_webs(project);
    let Some(fuselage) = project.components.fuselage.as_mut() else {
        return;
    };
    let near = |frame: &Frame, x: f64| (frame.x_m - x).abs() <= LOAD_INTRODUCTION_TOLERANCE_M;
    let mut shifts = Vec::new();
    for (component, number, old_x) in before {
        let new = after.iter().find(|w| w.0 == *component && w.1 == *number);
        let Some(shift) = new.map(|w| w.2 - old_x).filter(|d| d.abs() > 1e-9) else {
            continue;
        };
        let purpose = match *component {
            "wing" => FramePurpose::SparAttachment,
            _ => FramePurpose::TailAttachment,
        };
        let frame = fuselage
            .frames
            .iter()
            .enumerate()
            .filter(|(_, f)| f.purpose == purpose && near(f, *old_x))
            .min_by(|a, b| (a.1.x_m - old_x).abs().total_cmp(&(b.1.x_m - old_x).abs()));
        let Some((k, frame)) = frame else { continue };
        let shared = before.iter().any(|w| w.0 != *component && near(frame, w.2));
        if !shared && shifts.iter().all(|(other, _)| *other != k) {
            shifts.push((k, shift));
        }
    }
    if shifts.is_empty() {
        return;
    }
    for (k, shift) in shifts {
        let to = round(fuselage.frames[k].x_m + shift);
        move_frame(fuselage, k, to);
    }
    follow_derived_segments(project);
}

/// One definition of a web in the structure steps: it holds from there to
/// the next one.
struct WebEntry {
    step: usize,
    entry: usize,
    web: Web,
    /// Chord at the first section with this definition [m].
    chord_m: f64,
    /// Allowed place of the upper end [% chord].
    range_pct: (f64, f64),
}

fn web_entries(project: &Project, component: &str, number: i64) -> Vec<WebEntry> {
    let Some(steps) = structure(project, component) else {
        return Vec::new();
    };
    let stations = stations(project, component);
    let mut entries = Vec::new();
    for (step, webs) in steps.iter().enumerate() {
        let Step::Webs(webs) = webs else { continue };
        for (entry, web) in webs.webs.iter().enumerate() {
            if web.number != number {
                continue;
            }
            let y_m = steps[step..].iter().find_map(|s| match s {
                Step::WingSections(s) => s.stations_m.first().copied(),
                _ => None,
            });
            let Some(chord_m) = chord_at(&stations, y_m.unwrap_or(0.0)) else {
                continue;
            };
            let place = web.upper_chord_pct;
            let mut range_pct = (MIN_WEB_GAP_PCT, 100.0 - MIN_WEB_GAP_PCT);
            for other in webs_at(&steps, step).iter().filter(|w| w.number != number) {
                if other.upper_chord_pct < place {
                    range_pct.0 = range_pct.0.max(other.upper_chord_pct + MIN_WEB_GAP_PCT);
                } else {
                    range_pct.1 = range_pct.1.min(other.upper_chord_pct - MIN_WEB_GAP_PCT);
                }
            }
            entries.push(WebEntry {
                step,
                entry,
                web: *web,
                chord_m,
                range_pct: (range_pct.0.min(place), range_pct.1.max(place)),
            });
        }
    }
    entries
}

/// The webs that hold at the sections after step `step` (a web keeps its
/// definition until a later step repeats its number).
fn webs_at(steps: &[Step], step: usize) -> Vec<Web> {
    let end = steps[step..]
        .iter()
        .position(|s| matches!(s, Step::WingSections(_)))
        .map_or(steps.len(), |k| step + k);
    let mut webs: Vec<Web> = Vec::new();
    for s in &steps[..end] {
        let Step::Webs(s) = s else { continue };
        for web in &s.webs {
            webs.retain(|w| w.number != web.number);
            webs.push(*web);
        }
    }
    webs
}

/// One value for the whole web: its place in the chord if that is the same
/// everywhere, otherwise its distance behind the leading edge.
fn web_field(entries: &[WebEntry]) -> Option<FieldValue> {
    let first = entries.first()?;
    let place = first.web.upper_chord_pct;
    let constant = entries.iter().all(|e| e.web.upper_chord_pct == place);
    let scale = |e: &WebEntry| if constant { 1.0 } else { e.chord_m / 100.0 };
    // the shift every definition allows
    let (mut down, mut up) = (f64::NEG_INFINITY, f64::INFINITY);
    for e in entries {
        down = down.max((e.range_pct.0 - e.web.upper_chord_pct) * scale(e));
        up = up.min((e.range_pct.1 - e.web.upper_chord_pct) * scale(e));
    }
    let value = place * scale(first);
    Some(FieldValue {
        field: if constant {
            GeometryField::WebChordPct
        } else {
            GeometryField::WebX
        },
        value: round(value),
        min: value + down,
        max: value + up,
    })
}

/// Moves a web; the contour boundaries beside it (spar cap strip, end of
/// the box skin) move along: those on its line, without `box_layout` those
/// close to it.
fn move_web(project: &mut Project, component: &str, number: i64, value: &FieldValue, new: f64) {
    let entries = web_entries(project, component, number);
    let shift_pct = |e: &WebEntry| match value.field {
        GeometryField::WebX => (new - value.value) / e.chord_m * 100.0,
        _ => new - value.value,
    };
    let outline = stations(project, component);
    if let Some(layout) = owner_layout_mut(project, component) {
        let name = layout
            .web_lines()
            .iter()
            .find(|w| w.0 == number)
            .map(|w| w.1.name.clone());
        for line in layout
            .lines
            .iter_mut()
            .filter(|l| Some(&l.name) == name.as_ref())
        {
            for point in &mut line.points {
                let shift = match (value.field, chord_at(&outline, point.y_m)) {
                    (GeometryField::WebX, Some(chord_m)) => (new - value.value) / chord_m * 100.0,
                    _ => new - value.value,
                };
                point.chord_pct = round(point.chord_pct + shift);
            }
        }
        return;
    }
    let Some(steps) = structure_mut(project, component) else {
        return;
    };
    for (k, step) in steps.iter_mut().enumerate() {
        match step {
            Step::Webs(webs) => {
                for e in entries.iter().filter(|e| e.step == k) {
                    let web = &mut webs.webs[e.entry];
                    web.upper_chord_pct = round(web.upper_chord_pct + shift_pct(e));
                    web.lower_chord_pct = round(web.lower_chord_pct + shift_pct(e));
                }
            }
            Step::Partition(partition) => {
                let holds = entries.iter().rev().find(|e| e.step < k);
                let Some(e) = holds.or(entries.first()) else {
                    continue;
                };
                for section in &mut partition.sections {
                    let place = match section.search_mode {
                        1 => e.web.upper_chord_pct,
                        2 => e.web.lower_chord_pct,
                        _ => continue,
                    };
                    if (section.chord_pct - place).abs() <= ATTACHED_BOUNDARY_PCT {
                        section.chord_pct = round(section.chord_pct + shift_pct(e));
                    }
                }
            }
            _ => {}
        }
    }
}

/// The values of an element; empty if it does not exist.
pub fn fields(project: &Project, item: &GeometryItem) -> Vec<FieldValue> {
    fields_inner(project, item).unwrap_or_default()
}

fn fields_inner(project: &Project, item: &GeometryItem) -> Option<Vec<FieldValue>> {
    let value = |field, value, min, max| FieldValue {
        field,
        value,
        min,
        max,
    };
    let fuselage = project.components.fuselage.as_ref();
    Some(match item {
        GeometryItem::Rib { component, index } => {
            let rib = ribs(project, component).get(*index)?;
            let tip = stations(project, component).last()?.y_m;
            vec![value(GeometryField::Y, rib.y_m, 0.0, tip)]
        }
        GeometryItem::Station { component, index } => {
            let stations = stations(project, component);
            let station = stations.get(*index)?;
            let mut list = Vec::new();
            if let Some(before) = index.checked_sub(1) {
                let min = stations[before].y_m + MIN_GAP_M;
                let max = stations
                    .get(index + 1)
                    .map_or(MAX_LENGTH_M, |next| next.y_m - MIN_GAP_M);
                list.push(value(GeometryField::Y, station.y_m, min, max));
            }
            if let Some(chord_m) = station.chord_m {
                let (min, max) = (*CHORD_RANGE_M.start(), *CHORD_RANGE_M.end());
                list.push(value(GeometryField::Chord, chord_m, min, max));
            }
            // the leading edge at the root is the origin of the planform
            if let (Some(x_m), true) = (station.leading_edge_x_m, *index > 0) {
                list.push(value(
                    GeometryField::LeadingEdge,
                    x_m,
                    -MAX_LENGTH_M,
                    MAX_LENGTH_M,
                ));
            }
            list
        }
        GeometryItem::Web { component, number } => {
            vec![web_field(&web_entries(project, component, *number))?]
        }
        GeometryItem::Frame { index } => {
            let fuselage = fuselage?;
            let frame = fuselage.frames.get(*index)?;
            let (first, last) = (fuselage.height.first()?.x_m, fuselage.height.last()?.x_m);
            let x = frame.x_m;
            let others = || fuselage.frames.iter().map(|f| f.x_m);
            let min = others().filter(|o| *o < x).fold(first, f64::max);
            let max = others().filter(|o| *o > x).fold(last, f64::min);
            let gap = |limit: f64| {
                if limit == first || limit == last {
                    0.0
                } else {
                    MIN_GAP_M
                }
            };
            vec![value(
                GeometryField::X,
                x,
                (min + gap(min)).min(x),
                (max - gap(max)).max(x),
            )]
        }
        GeometryItem::Cutout { index } => {
            let fuselage = fuselage?;
            let cutout = fuselage.cutouts.get(*index)?;
            let (first, last) = (fuselage.height.first()?.x_m, fuselage.height.last()?.x_m);
            let (start, end) = (cutout.x_start_m, cutout.x_end_m);
            let contour = fuselage.outline_stations();
            let outline = |z: fn(&OutlineStation) -> f64| contour.iter().map(z);
            let bottom = outline(|p| p.axis_z_m - p.lower_m).fold(f64::INFINITY, f64::min);
            let top = outline(|p| p.axis_z_m + p.upper_m).fold(f64::NEG_INFINITY, f64::max);
            let upper = cutout.z_below_m;
            let mut list = vec![
                value(GeometryField::XStart, start, first, end - MIN_GAP_M),
                value(GeometryField::XEnd, end, start + MIN_GAP_M, last),
                value(
                    GeometryField::Sill,
                    cutout.z_above_m,
                    bottom,
                    upper.unwrap_or(top) - MIN_GAP_M,
                ),
            ];
            if let Some(z) = upper {
                let min = cutout.z_above_m + MIN_GAP_M;
                list.push(value(GeometryField::UpperEdge, z, min, top));
            }
            list
        }
        GeometryItem::ControlSurface { component, index } => {
            surface_fields(project, component, *index)?
        }
        GeometryItem::Support {
            component,
            surface,
            index,
        } => {
            let surface = control_surfaces(project, component).get(*surface)?;
            let y = surface.hinges.get(*index)?.y_m;
            let others = || surface.hinges.iter().map(|h| h.y_m);
            let min = others()
                .filter(|o| *o < y)
                .fold(surface.y_start_m, |m, o| m.max(o + MIN_GAP_M));
            let max = others()
                .filter(|o| *o > y)
                .fold(surface.y_end_m, |m, o| m.min(o - MIN_GAP_M));
            vec![value(GeometryField::Y, y, min.min(y), max.max(y))]
        }
        GeometryItem::Tank { index } => tank_fields(project, *index)?,
        GeometryItem::HalfWidth { index } => {
            let fuselage = fuselage?;
            let point = fuselage.half_width.get(*index)?;
            let x = half_width_x(fuselage, point.x_m, *index);
            let mut list: Vec<FieldValue> = x.into_iter().collect();
            let a = point.half_width_m;
            list.push(value(GeometryField::HalfWidth, a, 0.0, MAX_HALF_SIZE_M));
            list
        }
        GeometryItem::Height { index } => {
            let fuselage = fuselage?;
            let x: Vec<f64> = fuselage.height.iter().map(|p| p.x_m).collect();
            let mut position = outline_x(&x, *index);
            let point = fuselage.height.get(*index)?;
            let p = fuselage.outline_station(*index)?;
            // smallest size; largest size with a factor on it
            let (mut least, mut width_limit, mut height_limit) =
                (0.0, MAX_HALF_SIZE_M, MAX_HALF_SIZE_M);
            if point.cross_section.is_some() {
                // its width is a point of the top view: between the others
                let width = half_width_x(fuselage, p.x_m, 0);
                position = position.zip(width).map(|(a, b)| FieldValue {
                    min: a.min.max(b.min),
                    max: a.max.min(b.max),
                    ..a
                });
                let limit = |scale: Option<f64>| MAX_HALF_SIZE_M * scale.unwrap_or(1.0).min(1.0);
                least = MIN_SECTION_SIZE_M;
                width_limit = limit(point.width_scale);
                height_limit = limit(point.height_scale);
            }
            let mut list: Vec<FieldValue> = position.into_iter().collect();
            list.extend([
                value(
                    GeometryField::AxisZ,
                    p.axis_z_m,
                    -MAX_LENGTH_M,
                    MAX_LENGTH_M,
                ),
                value(GeometryField::Upper, p.upper_m, least, height_limit),
                value(GeometryField::Lower, p.lower_m, least, height_limit),
            ]);
            let a = fuselage.half_width_at(p.x_m)?;
            list.push(value(
                GeometryField::HalfWidth,
                round(a),
                least,
                width_limit,
            ));
            let fallback = fuselage
                .range_shape_factors_at(p.x_m)
                .unwrap_or((ELLIPSE_FACTOR, ELLIPSE_FACTOR));
            let (upper, lower) = fuselage.shape_factors_at(p.x_m, fallback);
            let (min, max) = (*SHAPE_FACTOR_RANGE.start(), *SHAPE_FACTOR_RANGE.end());
            list.extend([
                value(GeometryField::UpperShape, round(upper), min, max),
                value(GeometryField::LowerShape, round(lower), min, max),
            ]);
            list
        }
    })
}

/// Station of the point at `x` of the half width that counts, between its
/// neighbours there (also stations with a cross section). `entered`: number
/// of the point in the entered table, 0 for a station.
fn half_width_x(fuselage: &Fuselage, x: f64, entered: usize) -> Option<FieldValue> {
    let table = fuselage.half_width_table();
    let list: Vec<f64> = table.iter().map(|p| p.x_m).collect();
    // stations only add points: the entered one is there or behind
    let position = list.iter().skip(entered).position(|w| same(*w, x))?;
    outline_x(&list, entered + position)
}

/// Station of a point of the fuselage outline between its neighbours; None
/// for the first and last point: nose and tail bound both outline tables
/// and the engine compartment.
fn outline_x(x: &[f64], index: usize) -> Option<FieldValue> {
    let (before, here, next) = (
        x.get(index.checked_sub(1)?)?,
        x.get(index)?,
        x.get(index + 1)?,
    );
    Some(FieldValue {
        field: GeometryField::X,
        value: *here,
        min: (before + MIN_GAP_M).min(*here),
        max: (next - MIN_GAP_M).max(*here),
    })
}

/// Values of a tank: both ends and the entered capacity, or with walls and a
/// fuel density the used share of the volume.
fn tank_fields(project: &Project, index: usize) -> Option<Vec<FieldValue>> {
    let wing = &project.components.wing;
    let tank = wing.fuel_tanks.get(index)?;
    let tip = stations(project, "wing").last()?.y_m;
    let value = |field, value: f64, min: f64, max: f64| FieldValue {
        field,
        value,
        min: min.min(value),
        max: max.max(value),
    };
    let (start, end) = (tank.y_start_m, tank.y_end_m);
    let mut list = vec![
        value(GeometryField::TankStart, start, MIN_GAP_M, end - MIN_GAP_M),
        value(
            GeometryField::TankEnd,
            end,
            start + MIN_GAP_M,
            tip - MIN_GAP_M,
        ),
    ];
    if let Some(mass_kg) = tank.capacity_kg {
        list.push(value(
            GeometryField::Capacity,
            mass_kg,
            1.0,
            MAX_CAPACITY_KG,
        ));
    } else if let Some(share) = super::fuel::volume_use(project, tank) {
        let (low, high) = VOLUME_USE_RANGE_PCT;
        list.push(value(GeometryField::VolumeUsePct, 100.0 * share, low, high));
    }
    if let Some(density) = wing.fuel_density_kg_per_m3 {
        let (low, high) = FUEL_DENSITY_RANGE;
        list.push(value(GeometryField::FuelDensity, density, low, high));
    }
    Some(list)
}

/// Sets one value, limited to its range. What belongs to the element moves
/// along: the contour boundaries beside a web, the attachment frame of the
/// fuselage under a web, the structure ranges that end at a frame, the
/// actuator and the rib at a support. A size of a fuselage station with a
/// named cross section changes that cross section, so all its stations.
/// False: the element or value does
/// not exist or the number is not finite (the project is unchanged then).
pub fn set(project: &mut Project, item: &GeometryItem, field: GeometryField, value: f64) -> bool {
    let list = fields(project, item);
    let Some(old) = list.iter().find(|f| f.field == field) else {
        return false;
    };
    if !value.is_finite() {
        return false;
    }
    let value = value.max(old.min).min(old.max);
    let webs = root_webs(project);
    let done = set_inner(project, item, old, value).is_some();
    frames_follow_webs(project, &webs);
    done
}

fn set_inner(
    project: &mut Project,
    item: &GeometryItem,
    old: &FieldValue,
    value: f64,
) -> Option<()> {
    match item {
        GeometryItem::Rib { component, index } => {
            ribs_mut(project, component)?.get_mut(*index)?.y_m = value;
        }
        GeometryItem::Station { component, index } => {
            let y_m = stations(project, component).get(*index)?.y_m;
            set_station(project, component, y_m, *index, old.field, value)?;
        }
        GeometryItem::Web { component, number } => {
            move_web(project, component, *number, old, value);
        }
        GeometryItem::Frame { index } => {
            let fuselage = project.components.fuselage.as_mut()?;
            move_frame(fuselage, *index, value)?;
            follow_derived_segments(project);
        }
        GeometryItem::Cutout { index } => {
            let fuselage = project.components.fuselage.as_mut()?;
            let cutout = fuselage.cutouts.get_mut(*index)?;
            match old.field {
                GeometryField::XStart => cutout.x_start_m = value,
                GeometryField::XEnd => cutout.x_end_m = value,
                GeometryField::Sill => cutout.z_above_m = value,
                _ => cutout.z_below_m = Some(value),
            }
            follow_derived_segments(project);
        }
        GeometryItem::ControlSurface { component, index } => {
            if matches!(old.field, GeometryField::YStart | GeometryField::YEnd) {
                move_support(project, component, *index, old.value, value)?;
            }
            let surface = control_surface_mut(project, component, *index)?;
            match old.field {
                GeometryField::YStart => surface.y_start_m = value,
                GeometryField::YEnd => surface.y_end_m = value,
                GeometryField::SurfaceChordPct => surface.chord_pct = Some(value),
                GeometryField::InnerChord => surface.chord_m.as_mut()?.inner = value,
                _ => surface.chord_m.as_mut()?.outer = value,
            }
        }
        GeometryItem::Support {
            component, surface, ..
        } => move_support(project, component, *surface, old.value, value)?,
        GeometryItem::Tank { index } => {
            let wing = &mut project.components.wing;
            let tank = wing.fuel_tanks.get_mut(*index)?;
            match old.field {
                GeometryField::TankStart => tank.y_start_m = value,
                GeometryField::TankEnd => tank.y_end_m = value,
                GeometryField::Capacity => tank.capacity_kg = Some(value),
                GeometryField::VolumeUsePct => tank.volume_use = Some(value / 100.0),
                _ => wing.fuel_density_kg_per_m3 = Some(value),
            }
        }
        GeometryItem::HalfWidth { index } => {
            let fuselage = project.components.fuselage.as_mut()?;
            let point = fuselage.half_width.get_mut(*index)?;
            match old.field {
                GeometryField::X => point.x_m = value,
                _ => point.half_width_m = value,
            }
            follow_derived_segments(project);
        }
        GeometryItem::Height { index } => {
            let fuselage = project.components.fuselage.as_mut()?;
            let x = fuselage.height.get(*index)?.x_m;
            let shared = fuselage.height[*index].cross_section.is_some();
            if shared && !matches!(old.field, GeometryField::X | GeometryField::AxisZ) {
                // the size as it is: dividing it by the scale again would shift
                // the last decimal of the definition (drag along x). A shape
                // factor shown may be that of the structure range: entering it
                // writes it into the definition
                let is_size = !matches!(
                    old.field,
                    GeometryField::UpperShape | GeometryField::LowerShape
                );
                if is_size && same(old.value, value) {
                    return Some(());
                }
                set_section_value(fuselage, *index, old.field, value)?;
                follow_derived_segments(project);
                return Some(());
            }
            match old.field {
                GeometryField::HalfWidth => set_half_width_at(fuselage, x, value),
                // a point of the top view at the same station goes along
                GeometryField::X => {
                    let widths: Vec<f64> = fuselage.half_width.iter().map(|p| p.x_m).collect();
                    if let Some(k) = widths.iter().position(|w| same(*w, x)) {
                        let inside =
                            outline_x(&widths, k).is_some_and(|f| f.min <= value && value <= f.max);
                        if inside {
                            fuselage.half_width[k].x_m = value;
                        }
                    }
                }
                _ => {}
            }
            let point = fuselage.height.get_mut(*index)?;
            match old.field {
                GeometryField::HalfWidth => {}
                GeometryField::UpperShape => point.upper_shape_factor = Some(value),
                GeometryField::LowerShape => point.lower_shape_factor = Some(value),
                field => {
                    *match field {
                        GeometryField::X => &mut point.x_m,
                        GeometryField::AxisZ => &mut point.axis_z_m,
                        GeometryField::Upper => point.upper_m.as_mut()?,
                        _ => point.lower_m.as_mut()?,
                    } = value
                }
            }
            follow_derived_segments(project);
        }
    }
    Some(())
}

/// Sets a size or shape factor of the cross section of point `index` of the
/// side outline, so that `value` results at that station; its scales stay.
/// All stations with the cross section follow.
fn set_section_value(
    fuselage: &mut Fuselage,
    index: usize,
    field: GeometryField,
    value: f64,
) -> Option<()> {
    let point = fuselage.height.get(index)?;
    let (width_scale, height_scale) = (point.width_scale, point.height_scale);
    let name = point.cross_section.as_deref()?;
    let mut sections = fuselage.cross_sections.iter_mut();
    let section = sections.find(|s| s.name == name)?;
    let unscaled = |scale: Option<f64>| scale.map_or(value, |s| round(value / s));
    match field {
        GeometryField::HalfWidth => section.half_width_m = unscaled(width_scale),
        GeometryField::Upper => section.upper_m = unscaled(height_scale),
        GeometryField::Lower => section.lower_m = unscaled(height_scale),
        GeometryField::UpperShape => section.upper_shape_factor = Some(value),
        GeometryField::LowerShape => section.lower_shape_factor = Some(value),
        _ => return None,
    }
    Some(())
}

/// Sets the half width of the top view at x: the point there, or a new
/// point at x (the outline elsewhere stays as it was).
fn set_half_width_at(fuselage: &mut Fuselage, x: f64, value: f64) {
    let points = &mut fuselage.half_width;
    if let Some(point) = points.iter_mut().find(|p| same(p.x_m, x)) {
        point.half_width_m = value;
        return;
    }
    if fuselage
        .half_width_at(x)
        .is_some_and(|a| (a - value).abs() < SAME_STATION_M)
    {
        return;
    }
    let at = fuselage.half_width.partition_point(|p| p.x_m < x);
    fuselage.half_width.insert(
        at,
        HalfWidthPoint {
            x_m: x,
            half_width_m: value,
        },
    );
}

fn set_station(
    project: &mut Project,
    component: &str,
    y_m: f64,
    index: usize,
    field: GeometryField,
    value: f64,
) -> Option<()> {
    let c = &mut project.components;
    let surface = match component {
        "wing" => &mut c.wing,
        "horizontal_tail" => c.horizontal_tail.as_mut()?,
        _ => {
            let fin = c.vertical_tail.as_mut()?;
            *match field {
                GeometryField::Y => &mut fin.height_m,
                GeometryField::Chord if index == 0 => &mut fin.root_chord_m,
                GeometryField::Chord => &mut fin.tip_chord_m,
                _ => &mut fin.tip_leading_edge_offset_m,
            } = value;
            return Some(());
        }
    };
    let chord = |p: &&mut ChordPoint| same(p.y_m, y_m);
    let edge = |p: &&mut LeadingEdgePoint| same(p.y_m, y_m);
    let planform = &mut surface.planform;
    match field {
        GeometryField::Y => {
            planform
                .chord
                .iter_mut()
                .filter(chord)
                .for_each(|p| p.y_m = value);
            planform
                .leading_edge
                .iter_mut()
                .filter(edge)
                .for_each(|p| p.y_m = value);
        }
        GeometryField::Chord => planform.chord.iter_mut().find(chord)?.chord_m = value,
        _ => planform.leading_edge.iter_mut().find(edge)?.x_m = value,
    }
    Some(())
}

/// A new rib midway between rib `index` and the next one (or the tip);
/// returns its index.
pub fn add_rib(project: &mut Project, component: &str, index: usize) -> Option<usize> {
    let tip = stations(project, component).last()?.y_m;
    let ribs = ribs_mut(project, component)?;
    let y_m = ribs.get(index)?.y_m;
    let next = ribs
        .iter()
        .map(|r| r.y_m)
        .filter(|y| *y > y_m + SAME_STATION_M)
        .fold(tip, f64::min);
    let new = Rib {
        y_m: round(0.5 * (y_m + next)),
        label: None,
    };
    ribs.insert(index + 1, new);
    Some(index + 1)
}

/// The compartment of the wing beside web `number`: front and rear line (None:
/// the leading edge) and span between the fuselage and the last range with both
/// webs. `ahead`: ahead of the web, otherwise behind it. None behind the last
/// web and without `box_layout`.
fn compartment(project: &Project, number: i64, ahead: bool) -> Option<FuelTank> {
    let wing = &project.components.wing;
    let layout = wing.box_layout.as_ref()?;
    let line = &layout
        .web_lines()
        .into_iter()
        .find(|w| w.0 == number)?
        .1
        .name;
    let tip = stations(project, "wing").last()?.y_m;
    let edge = wing.edge();
    let root_x = wing.placement.root_leading_edge_x_m;
    let side = project.components.fuselage.as_ref().map_or(0.0, |f| {
        (0..=ROOT_WIDTH_SAMPLES)
            .map(|k| root_x + edge(0.0).1 * k as f64 / ROOT_WIDTH_SAMPLES as f64)
            .filter_map(|x| f.half_width_at(x))
            .fold(0.0, f64::max)
    });
    // the neighbour is the nearest web on that side in the innermost range
    // outside the fuselage
    let mut found: Option<(Option<String>, f64, f64)> = None;
    for (k, range) in layout.ranges.iter().enumerate() {
        let end = layout.ranges.get(k + 1).map_or(tip, |r| r.y_start_m);
        let start = range.y_start_m.max(side);
        if end <= start + MIN_GAP_M || !range.webs.iter().any(|w| &w.line == line) {
            continue;
        }
        let middle = 0.5 * (start + end);
        let place = |name: &str| layout.line(name)?.chord_pct_at(&edge, middle);
        let here = place(line)?;
        let neighbour = range
            .webs
            .iter()
            .filter_map(|w| Some((w.line.clone(), place(&w.line)?)))
            .filter(|(_, p)| if ahead { *p < here } else { *p > here })
            .min_by(|a, b| (a.1 - here).abs().total_cmp(&(b.1 - here).abs()))
            .map(|(name, _)| name);
        match &mut found {
            None => found = Some((neighbour, start, end)),
            Some((other, _, outer)) if *other == neighbour => *outer = end,
            Some(_) => break,
        }
    }
    let (other, start, end) = found?;
    if other.is_none() && !ahead {
        return None;
    }
    let (front, rear) = if ahead {
        (other, Some(line.clone()))
    } else {
        (Some(line.clone()), other)
    };
    Some(FuelTank {
        label: None,
        y_start_m: (start / MIN_GAP_M).ceil() * MIN_GAP_M,
        y_end_m: end.min(NEW_TANK_END * tip),
        front_line: front,
        rear_line: rear,
        volume_use: None,
        capacity_kg: None,
        cg_chord_fraction: None,
        shape: TankShape::default(),
    })
}

/// The compartment beside a web can become a wet zone: it has walls and no tank
/// between the same walls.
pub fn can_add_wet_zone(project: &Project, number: i64, ahead: bool) -> bool {
    compartment(project, number, ahead).is_some_and(|new| {
        !project
            .components
            .wing
            .fuel_tanks
            .iter()
            .any(|t| t.front_line == new.front_line && t.rear_line == new.rear_line)
    })
}

/// Declares the compartment of the wing ahead of or behind web `number` a tank;
/// returns its index. It is filled after the tanks already there.
pub fn add_wet_zone(project: &mut Project, number: i64, ahead: bool) -> Option<usize> {
    if !can_add_wet_zone(project, number, ahead) {
        return None;
    }
    let mut tank = compartment(project, number, ahead)?;
    tank.y_start_m = round(tank.y_start_m);
    tank.y_end_m = round(tank.y_end_m);
    let wing = &mut project.components.wing;
    wing.fuel_density_kg_per_m3.get_or_insert(NEW_FUEL_DENSITY);
    wing.fuel_tanks.push(tank);
    Some(wing.fuel_tanks.len() - 1)
}

pub fn remove_tank(project: &mut Project, index: usize) -> bool {
    let tanks = &mut project.components.wing.fuel_tanks;
    if index >= tanks.len() {
        return false;
    }
    tanks.remove(index);
    true
}

pub fn remove_rib(project: &mut Project, component: &str, index: usize) -> bool {
    match ribs_mut(project, component) {
        Some(ribs) if index < ribs.len() => {
            ribs.remove(index);
            true
        }
        _ => false,
    }
}

/// The planform of a lifting surface as its deck gets it.
pub fn planform(project: &Project, component: &str) -> Option<Planform> {
    let c = &project.components;
    match component {
        "wing" => Some(core_planform(&c.wing.planform)),
        "horizontal_tail" => Some(core_planform(&c.horizontal_tail.as_ref()?.planform)),
        "vertical_tail" => {
            let fin = c.vertical_tail.as_ref()?;
            Some(Planform::from_umr(
                &[0.0, fin.root_chord_m, fin.height_m, fin.tip_chord_m],
                &[0.0, 0.0, fin.height_m, fin.tip_leading_edge_offset_m],
            ))
        }
        _ => None,
    }
}

/// Course of every web: number and points (y, distance of the upper end
/// behind the leading edge) at the sections [m].
pub fn web_courses(project: &Project, component: &str) -> Vec<(i64, Vec<[f64; 2]>)> {
    let (Some(steps), Some(outline)) =
        (structure(project, component), planform(project, component))
    else {
        return Vec::new();
    };
    let mut courses: Vec<(i64, Vec<[f64; 2]>)> = Vec::new();
    for (k, step) in steps.iter().enumerate() {
        let Step::WingSections(sections) = step else {
            continue;
        };
        for web in webs_at(&steps, k) {
            let points = sections.stations_m.iter().map(|&y| {
                let x = web.upper_chord_pct / 100.0 * outline.chord_at(y).0;
                [y, x + web.upper_offset_cm / 100.0]
            });
            match courses.iter_mut().find(|c| c.0 == web.number) {
                Some(course) => course.1.extend(points),
                None => courses.push((web.number, points.collect())),
            }
        }
    }
    for (_, points) in &mut courses {
        points.sort_by(|a, b| a[0].total_cmp(&b[0]));
    }
    courses
}
