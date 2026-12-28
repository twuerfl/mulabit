//! Dragging in the drawings and dimensions that drive the geometry (GUI).
//!
//! An element grabbed in a drawing changes some of its values
//! ([`GeometryField`]) in proportion to the pointer travel: [`drag_moves`]
//! names them with their change per metre in the plane of the drawing,
//! [`drag`] sets them. The cross section of the fuselage at a station of
//! the side outline has its own grips ([`section_grips`]). A dimension
//! ([`dimensions`]) measures a distance between two points; entering
//! another length moves the element ([`set_dimension`]). Every change goes
//! through [`geometry_edit::set`], so ranges and what moves along are the
//! same as for a typed value.

use super::derive::interpolate;
use super::geometry_edit::{
    self, control_surfaces, fields, ribs, stations, GeometryField, GeometryItem,
};
use super::model::*;
use crate::section::fuselage::contour;
use crate::section::station_input::Planform;

/// The plane of a drawing and its coordinates [m].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Plane {
    /// Top view of a lifting surface: (y along the span, x aft of the root
    /// leading edge).
    Planform,
    /// Top view of the fuselage: (x, y).
    FuselageTop,
    /// Side view of the fuselage with the heights measured from the section
    /// axis: (x, z - axis z).
    FuselageSide,
    /// Cross section at a station of the side outline: (y, global z).
    FuselageSection,
}

/// A value that follows the pointer: change of the value per metre of
/// pointer travel in both coordinates of the plane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GripMove {
    pub field: GeometryField,
    pub along: [f64; 2],
}

/// A grip of the cross section: where it is drawn and what it moves.
#[derive(Clone, Debug, PartialEq)]
pub struct Grip {
    pub at: [f64; 2],
    pub moves: Vec<GripMove>,
}

/// A dimension: the distance between `from` and `to` (plane coordinates)
/// along `direction` (0: first coordinate, 1: second). Entering a length L
/// sets `field` to `offset + scale * L`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Dimension {
    pub from: [f64; 2],
    pub to: [f64; 2],
    pub direction: usize,
    pub value: f64,
    pub field: GeometryField,
    pub offset: f64,
    pub scale: f64,
}

/// Points of the drawn cross-section contour (closed).
const SECTION_POINTS: usize = 73;
/// Cosine of 45 deg: the grips of the shape factors sit where the contour
/// differs most from the ellipse.
const COS_45: f64 = std::f64::consts::FRAC_1_SQRT_2;
/// Grip at the trailing edge of a planform station: grabbed behind this
/// share of the chord.
const REAR_GRIP_SHARE: f64 = 0.5;
/// Percent per unit.
const PERCENT: f64 = 100.0;
/// Values set by dragging or by a dimension are rounded to steps of one
/// part in this number (micrometres, % chord in millionths): no noise of
/// the arithmetic in the project file.
const STEPS_PER_UNIT: f64 = 1e6;

fn rounded(value: f64) -> f64 {
    (value * STEPS_PER_UNIT).round() / STEPS_PER_UNIT
}

fn moves(list: &[(GeometryField, [f64; 2])]) -> Vec<GripMove> {
    list.iter()
        .map(|&(field, along)| GripMove { field, along })
        .collect()
}

/// The nearer of two ends along one coordinate.
fn nearer(at: f64, start: f64, end: f64) -> bool {
    (at - start).abs() <= (at - end).abs()
}

/// What follows the pointer when `item` is grabbed at `at` in `plane`;
/// empty: it cannot be dragged there. Only values the element has
/// ([`fields`]) are named.
pub fn drag_moves(
    project: &Project,
    item: &GeometryItem,
    plane: Plane,
    at: [f64; 2],
) -> Vec<GripMove> {
    let list = drag_moves_inner(project, item, plane, at).unwrap_or_default();
    let present = fields(project, item);
    list.into_iter()
        .filter(|m| present.iter().any(|f| f.field == m.field))
        .collect()
}

fn drag_moves_inner(
    project: &Project,
    item: &GeometryItem,
    plane: Plane,
    at: [f64; 2],
) -> Option<Vec<GripMove>> {
    use GeometryField as F;
    let (u, v) = ([1.0, 0.0], [0.0, 1.0]);
    let fuselage = project.components.fuselage.as_ref();
    Some(match (item, plane) {
        (GeometryItem::Rib { .. } | GeometryItem::Support { .. }, Plane::Planform) => {
            moves(&[(F::Y, u)])
        }
        (GeometryItem::Station { component, .. }, Plane::Planform) => {
            let planform = geometry_edit::planform(project, component)?;
            let rear =
                at[1] > planform.chord_at(at[0]).1 + REAR_GRIP_SHARE * planform.chord_at(at[0]).0;
            let x = if rear { F::Chord } else { F::LeadingEdge };
            moves(&[(F::Y, u), (x, v)])
        }
        (GeometryItem::Web { component, .. }, Plane::Planform) => {
            let chord = geometry_edit::planform(project, component)?
                .chord_at(at[0])
                .0;
            if chord <= 0.0 {
                return None;
            }
            moves(&[(F::WebChordPct, [0.0, PERCENT / chord]), (F::WebX, v)])
        }
        (GeometryItem::ControlSurface { component, index }, Plane::Planform) => {
            let surface = control_surfaces(project, component).get(*index)?;
            let end = if nearer(at[0], surface.y_start_m, surface.y_end_m) {
                F::YStart
            } else {
                F::YEnd
            };
            moves(&[(end, u)])
        }
        (GeometryItem::Tank { index }, Plane::Planform) => {
            let tank = project.components.wing.fuel_tanks.get(*index)?;
            let end = if nearer(at[0], tank.y_start_m, tank.y_end_m) {
                F::TankStart
            } else {
                F::TankEnd
            };
            moves(&[(end, u)])
        }
        (GeometryItem::Frame { .. }, Plane::FuselageTop | Plane::FuselageSide) => {
            moves(&[(F::X, u)])
        }
        (GeometryItem::Cutout { index }, Plane::FuselageTop | Plane::FuselageSide) => {
            let fuselage = fuselage?;
            let cutout = fuselage.cutouts.get(*index)?;
            let x_end = if nearer(at[0], cutout.x_start_m, cutout.x_end_m) {
                (F::XStart, (at[0] - cutout.x_start_m).abs())
            } else {
                (F::XEnd, (at[0] - cutout.x_end_m).abs())
            };
            if plane == Plane::FuselageTop {
                return Some(moves(&[(x_end.0, u)]));
            }
            // side view: the nearest edge, heights from the axis
            let axis = fuselage.height_at(at[0])?.axis_z_m;
            let mut edges = vec![x_end, (F::Sill, (at[1] - (cutout.z_above_m - axis)).abs())];
            if let Some(z) = cutout.z_below_m {
                edges.push((F::UpperEdge, (at[1] - (z - axis)).abs()));
            }
            let edge = edges.into_iter().min_by(|a, b| a.1.total_cmp(&b.1))?.0;
            let along = if matches!(edge, F::XStart | F::XEnd) {
                u
            } else {
                v
            };
            moves(&[(edge, along)])
        }
        (GeometryItem::HalfWidth { .. }, Plane::FuselageTop) => {
            moves(&[(F::X, u), (F::HalfWidth, [0.0, at[1].signum()])])
        }
        (GeometryItem::Height { .. }, Plane::FuselageSide) => {
            let height = if at[1] >= 0.0 {
                (F::Upper, v)
            } else {
                (F::Lower, [0.0, -1.0])
            };
            moves(&[(F::X, u), height])
        }
        _ => return None,
    })
}

/// The values of `moves` now, in their order; None if one is missing.
pub fn start_values(
    project: &Project,
    item: &GeometryItem,
    moves: &[GripMove],
) -> Option<Vec<f64>> {
    let list = fields(project, item);
    moves
        .iter()
        .map(|m| list.iter().find(|f| f.field == m.field).map(|f| f.value))
        .collect()
}

/// Sets the values of `moves` to their value at the grab (`start`) plus
/// the pointer travel `delta` [m] in the plane. False: nothing changed.
pub fn drag(
    project: &mut Project,
    item: &GeometryItem,
    moves: &[GripMove],
    start: &[f64],
    delta: [f64; 2],
) -> bool {
    let mut changed = false;
    for (m, value) in moves.iter().zip(start) {
        let target = value + m.along[0] * delta[0] + m.along[1] * delta[1];
        changed |= geometry_edit::set(project, item, m.field, rounded(target));
    }
    changed
}

/// Station x, axis z, half width a, half heights b and b', shape factors
/// (upper, lower) of the cross section at point `index` of the side
/// outline.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SectionValues {
    pub x_m: f64,
    pub axis_z_m: f64,
    pub half_width_m: f64,
    pub upper_m: f64,
    pub lower_m: f64,
    pub upper_factor: f64,
    pub lower_factor: f64,
}

/// The section values at point `index` of the side outline.
pub fn section_values(project: &Project, index: usize) -> Option<SectionValues> {
    let list = fields(project, &GeometryItem::Height { index });
    let get = |field| list.iter().find(|f| f.field == field).map(|f| f.value);
    let fuselage = project.components.fuselage.as_ref()?;
    let point = fuselage.outline_station(index)?;
    Some(SectionValues {
        x_m: point.x_m,
        axis_z_m: point.axis_z_m,
        half_width_m: get(GeometryField::HalfWidth)?,
        upper_m: point.upper_m,
        lower_m: point.lower_m,
        upper_factor: get(GeometryField::UpperShape)?,
        lower_factor: get(GeometryField::LowerShape)?,
    })
}

/// Closed contour (y, global z) of the cross section at point `index` of
/// the side outline, as its RUMP card describes it.
pub fn section_contour(project: &Project, index: usize) -> Option<Vec<[f64; 2]>> {
    contour_of(&section_values(project, index)?)
}

/// Closed contour (y, global z) of a cross section with these values; None
/// without a width.
pub fn contour_of(s: &SectionValues) -> Option<Vec<[f64; 2]>> {
    let a = s.half_width_m;
    if a <= 0.0 {
        return None;
    }
    let shape = |b: f64, factor: f64| factor * ((a * a + b * b) / 2.0).sqrt();
    let points = contour(
        SECTION_POINTS,
        a,
        s.upper_m,
        shape(s.upper_m, s.upper_factor),
        s.lower_m,
        shape(s.lower_m, s.lower_factor),
    );
    let metres = 2.0 * a / PERCENT;
    Some(
        points
            .iter()
            .map(|&(y, z, _)| [y * metres, s.axis_z_m + z * metres])
            .collect(),
    )
}

/// Grips of the cross section at point `index` of the side outline: top,
/// bottom, side, axis and both shape factors (at 45 deg, where the factor
/// is the distance from the axis in units of the ellipse point).
pub fn section_grips(project: &Project, index: usize) -> Vec<Grip> {
    let Some(s) = section_values(project, index) else {
        return Vec::new();
    };
    use GeometryField as F;
    let z = s.axis_z_m;
    let shape_grip = |field, b: f64, factor: f64, sign: f64| {
        let d = [s.half_width_m * COS_45, sign * b * COS_45];
        let length_sq = d[0] * d[0] + d[1] * d[1];
        (length_sq > 0.0).then(|| Grip {
            at: [factor * d[0], z + factor * d[1]],
            moves: moves(&[(field, [d[0] / length_sq, d[1] / length_sq])]),
        })
    };
    let mut grips = vec![
        Grip {
            at: [0.0, z + s.upper_m],
            moves: moves(&[(F::Upper, [0.0, 1.0])]),
        },
        Grip {
            at: [0.0, z - s.lower_m],
            moves: moves(&[(F::Lower, [0.0, -1.0])]),
        },
        Grip {
            at: [s.half_width_m, z],
            moves: moves(&[(F::HalfWidth, [1.0, 0.0])]),
        },
        Grip {
            at: [0.0, z],
            moves: moves(&[(F::AxisZ, [0.0, 1.0])]),
        },
    ];
    grips.extend(shape_grip(F::UpperShape, s.upper_m, s.upper_factor, 1.0));
    grips.extend(shape_grip(F::LowerShape, s.lower_m, s.lower_factor, -1.0));
    grips
}

/// Neighbours of `x` in an ascending list: the next smaller and the next
/// larger value.
fn neighbours(list: impl Iterator<Item = f64>, x: f64) -> (Option<f64>, Option<f64>) {
    let (mut before, mut after) = (None::<f64>, None::<f64>);
    for o in list {
        if o < x {
            before = Some(before.map_or(o, |b| b.max(o)));
        } else if o > x {
            after = Some(after.map_or(o, |a| a.min(o)));
        }
    }
    (before, after)
}

/// Places a dimension from `fixed` to `moving` along `direction`, at
/// `across` in the other coordinate. `rate`: change of the field per metre
/// of the length; the offset follows from the value `current` now.
fn dimension(
    field: GeometryField,
    current: f64,
    direction: usize,
    [fixed, moving]: [f64; 2],
    across: f64,
    rate: f64,
) -> Dimension {
    let point = |along: f64| {
        let mut p = [0.0; 2];
        p[direction] = along;
        p[1 - direction] = across;
        p
    };
    let value = (moving - fixed).abs();
    Dimension {
        from: point(fixed),
        to: point(moving),
        direction,
        value,
        field,
        offset: current - rate * value,
        scale: rate,
    }
}

/// Rate of a position measured from a fixed point: +1 if it lies beyond.
fn away(fixed: f64, moving: f64) -> f64 {
    if moving >= fixed {
        1.0
    } else {
        -1.0
    }
}

/// The dimensions of `item` in `plane`: distances to its neighbours and
/// its own sizes.
pub fn dimensions(project: &Project, item: &GeometryItem, plane: Plane) -> Vec<Dimension> {
    dimensions_inner(project, item, plane)
        .unwrap_or_default()
        .into_iter()
        .filter(|d| d.value > 0.0)
        .collect()
}

fn dimensions_inner(
    project: &Project,
    item: &GeometryItem,
    plane: Plane,
) -> Option<Vec<Dimension>> {
    use GeometryField as F;
    let fuselage = project.components.fuselage.as_ref();
    let values = fields(project, item);
    let current = |field| values.iter().find(|f| f.field == field).map(|f| f.value);
    let mut out = Vec::new();
    // a position measured from fixed points (neighbours)
    let positions = |out: &mut Vec<Dimension>,
                     field,
                     direction,
                     fixed: &[Option<f64>],
                     moving: f64,
                     across: f64| {
        if let Some(now) = current(field) {
            for f in fixed.iter().flatten() {
                let rate = away(*f, moving);
                out.push(dimension(field, now, direction, [*f, moving], across, rate));
            }
        }
    };
    match (item, plane) {
        (GeometryItem::Rib { component, index }, Plane::Planform) => {
            let planform = geometry_edit::planform(project, component)?;
            let y = ribs(project, component).get(*index)?.y_m;
            let others = ribs(project, component)
                .iter()
                .map(|r| r.y_m)
                .chain([0.0, planform.half_span_m]);
            let (before, after) = neighbours(others, y);
            let front = planform.chord_at(y).1;
            positions(&mut out, F::Y, 0, &[before, after], y, front);
        }
        (GeometryItem::Station { component, index }, Plane::Planform) => {
            // the entered tables, without the tip ellipse of the drawn outline
            let list = stations(project, component);
            let y = list.get(*index)?.y_m;
            let edge: Vec<(f64, f64)> = list
                .iter()
                .filter_map(|s| Some((s.y_m, s.leading_edge_x_m?)))
                .collect();
            let table_edge = |y: f64| interpolate(&edge, y).unwrap_or(0.0);
            let le = table_edge(y);
            let before = index
                .checked_sub(1)
                .and_then(|i| list.get(i))
                .map(|s| s.y_m);
            positions(&mut out, F::Y, 0, &[before], y, le);
            if let Some(chord) = current(F::Chord) {
                out.push(dimension(F::Chord, chord, 1, [le, le + chord], y, 1.0));
            }
            let root = table_edge(0.0);
            positions(&mut out, F::LeadingEdge, 1, &[Some(root)], le, y);
        }
        (GeometryItem::Web { component, .. }, Plane::Planform) => {
            let planform = geometry_edit::planform(project, component)?;
            let web = values.first()?;
            let chord = planform.chord_at(0.0).0;
            let le = planform.chord_at(0.0).1;
            let (behind, rate) = match web.field {
                F::WebChordPct if chord > 0.0 => (web.value / PERCENT * chord, PERCENT / chord),
                F::WebChordPct => return None,
                _ => (web.value, 1.0),
            };
            out.push(dimension(
                web.field,
                web.value,
                1,
                [le, le + behind],
                0.0,
                rate,
            ));
        }
        (GeometryItem::ControlSurface { component, index }, Plane::Planform) => {
            let planform = geometry_edit::planform(project, component)?;
            let surface = control_surfaces(project, component).get(*index)?;
            let (start, end) = (surface.y_start_m, surface.y_end_m);
            let te = trailing_edge(&planform, start).max(trailing_edge(&planform, end));
            positions(&mut out, F::YEnd, 0, &[Some(start)], end, te);
            positions(&mut out, F::YStart, 0, &[Some(0.0)], start, te);
        }
        (
            GeometryItem::Support {
                component,
                surface,
                index,
            },
            Plane::Planform,
        ) => {
            let planform = geometry_edit::planform(project, component)?;
            let surface = control_surfaces(project, component).get(*surface)?;
            let y = surface.hinges.get(*index)?.y_m;
            let others = surface
                .hinges
                .iter()
                .map(|h| h.y_m)
                .chain([surface.y_start_m, surface.y_end_m]);
            let (before, after) = neighbours(others, y);
            let te = trailing_edge(&planform, y);
            positions(&mut out, F::Y, 0, &[before, after], y, te);
        }
        (GeometryItem::Tank { index }, Plane::Planform) => {
            let planform = geometry_edit::planform(project, "wing")?;
            let tank = project.components.wing.fuel_tanks.get(*index)?;
            let (start, end) = (tank.y_start_m, tank.y_end_m);
            let front = planform.chord_at(start).1.min(planform.chord_at(end).1);
            positions(&mut out, F::TankEnd, 0, &[Some(start)], end, front);
            positions(&mut out, F::TankStart, 0, &[Some(0.0)], start, front);
        }
        (GeometryItem::Frame { index }, Plane::FuselageTop) => {
            let fuselage = fuselage?;
            let x = fuselage.frames.get(*index)?.x_m;
            let (before, after) = neighbours(fuselage.frames.iter().map(|f| f.x_m), x);
            let side = largest_half_width(fuselage);
            positions(&mut out, F::X, 0, &[before, after], x, side);
        }
        (GeometryItem::Cutout { index }, Plane::FuselageTop) => {
            let fuselage = fuselage?;
            let cutout = fuselage.cutouts.get(*index)?;
            let (start, end) = (cutout.x_start_m, cutout.x_end_m);
            let side = largest_half_width(fuselage);
            positions(&mut out, F::XEnd, 0, &[Some(start)], end, side);
            let (frame, _) = neighbours(fuselage.frames.iter().map(|f| f.x_m), start);
            positions(&mut out, F::XStart, 0, &[frame], start, side);
        }
        (GeometryItem::Cutout { index }, Plane::FuselageSide) => {
            let fuselage = fuselage?;
            let cutout = fuselage.cutouts.get(*index)?;
            let axis = fuselage.height_at(cutout.x_start_m)?.axis_z_m;
            let sill = cutout.z_above_m - axis;
            let (start, end) = (cutout.x_start_m, cutout.x_end_m);
            if let Some(z) = cutout.z_below_m {
                positions(&mut out, F::UpperEdge, 1, &[Some(sill)], z - axis, start);
            }
            positions(&mut out, F::Sill, 1, &[Some(0.0)], sill, end);
        }
        (GeometryItem::HalfWidth { index }, Plane::FuselageTop) => {
            let fuselage = fuselage?;
            let p = fuselage.half_width.get(*index)?;
            let a = p.half_width_m;
            out.push(dimension(F::HalfWidth, a, 1, [-a, a], p.x_m, 0.5));
            let before = index
                .checked_sub(1)
                .and_then(|i| fuselage.half_width.get(i))
                .map(|b| b.x_m);
            positions(&mut out, F::X, 0, &[before], p.x_m, a);
        }
        (GeometryItem::Height { index }, Plane::FuselageSide) => {
            let fuselage = fuselage?;
            let p = fuselage.outline_station(*index)?;
            out.push(dimension(
                F::Upper,
                p.upper_m,
                1,
                [0.0, p.upper_m],
                p.x_m,
                1.0,
            ));
            out.push(dimension(
                F::Lower,
                p.lower_m,
                1,
                [0.0, -p.lower_m],
                p.x_m,
                1.0,
            ));
            let before = index
                .checked_sub(1)
                .and_then(|i| fuselage.height.get(i))
                .map(|b| b.x_m);
            positions(&mut out, F::X, 0, &[before], p.x_m, p.upper_m);
        }
        (GeometryItem::Height { index }, Plane::FuselageSection) => {
            let s = section_values(project, *index)?;
            let (z, a) = (s.axis_z_m, s.half_width_m);
            let below = z - s.lower_m;
            out.push(dimension(F::HalfWidth, a, 0, [-a, a], below, 0.5));
            out.push(dimension(
                F::Upper,
                s.upper_m,
                1,
                [z, z + s.upper_m],
                a,
                1.0,
            ));
            out.push(dimension(F::Lower, s.lower_m, 1, [z, below], a, 1.0));
        }
        _ => {}
    }
    Some(out)
}

/// Trailing edge x_LE + c at y [m].
fn trailing_edge(planform: &Planform, y: f64) -> f64 {
    let (chord, leading_edge) = planform.chord_at(y);
    leading_edge + chord
}

/// Largest half width of the fuselage outline [m]: the side line of the
/// dimensions in the top view.
fn largest_half_width(fuselage: &Fuselage) -> f64 {
    fuselage
        .half_width_table()
        .iter()
        .map(|p| p.half_width_m)
        .fold(0.0, f64::max)
}

/// Sets `dimension` of `item` to the length `length` [m]. False: nothing
/// changed (not a positive finite length, or the value it gives is out of
/// the range of its field: unlike dragging, a typed length is not cut).
pub fn set_dimension(
    project: &mut Project,
    item: &GeometryItem,
    dimension: &Dimension,
    length: f64,
) -> bool {
    if !(length.is_finite() && length > 0.0) {
        return false;
    }
    let value = rounded(dimension.offset + dimension.scale * length);
    let inside = fields(project, item)
        .iter()
        .any(|f| f.field == dimension.field && f.min <= value && value <= f.max);
    inside && geometry_edit::set(project, item, dimension.field, value)
}
