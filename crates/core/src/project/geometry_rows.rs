//! Adding and removing rows of the geometry tables by hand (GUI): stations
//! of a planform, points of the fuselage outline, frames and cutouts of the
//! fuselage. A new row lies
//! midway to the next one and takes the values the tables give there, so
//! the geometry does not change until it is edited. A row is removed only
//! if the project stays valid ([`super::validate`] reports no new error):
//! root and tip, nose and tail, frames that something refers to by name or
//! that have a purpose stay.

use super::definition_edit::{used_by, DefinitionKind};
use super::derive::{
    interpolate, round_decimals, OutlineStation, LENGTH_DECIMALS, SAME_OUTLINE_STATION_M,
};
use super::geometry_edit::{stations, PlanformStation};
use super::layup_edit::follow_derived_segments;
use super::model::*;
use crate::input::json::{ChordPoint, HalfWidthPoint, LeadingEdgePoint, WingGeometry};

/// Decimals of a new position [m]: removes the noise of the midpoint.
const STEPS_PER_M: f64 = 1e6;
/// Smallest distance of a new row from its neighbours [m].
const MIN_ROW_GAP_M: f64 = 0.01;
/// Share of a frame bay that a new cutout leaves closed at each end [-]:
/// edge band and pillar beside the frame. Starting value of the drawing,
/// changed by hand afterwards.
const CUTOUT_END_SHARE: f64 = 0.1;
/// Shortest bay that takes a new cutout [m].
const MIN_CUTOUT_BAY_M: f64 = 0.1;
/// Heights of the sill and of the upper edge of a new cutout [part of the
/// height of the contour above the section axis]. Starting values: the sill
/// above the axis is above a low wing box and the floor, the upper edge
/// leaves a carrying roof.
const NEW_SILL_SHARE: f64 = 0.25;
const NEW_UPPER_EDGE_SHARE: f64 = 0.7;
/// Shape factors (upper, lower) of a fuselage section outside all structure
/// ranges: an ellipse.
const ELLIPSE_FACTORS: (f64, f64) = (1.0, 1.0);
/// Stations along a new cutout where the contour is read [-].
const CUTOUT_SAMPLES: usize = 8;

fn round(value: f64) -> f64 {
    (value * STEPS_PER_M).round() / STEPS_PER_M
}

/// Midway between `x` and the next value of `list` beyond it; None if they
/// lie too close for a row between them.
fn midway(list: &[f64], x: f64) -> Option<f64> {
    let next = list
        .iter()
        .copied()
        .filter(|o| *o > x)
        .fold(f64::INFINITY, f64::min);
    (next.is_finite() && next - x >= 2.0 * MIN_ROW_GAP_M).then(|| round(0.5 * (x + next)))
}

/// Does `change` keep the project free of new input errors?
fn stays_valid(project: &Project, change: impl FnOnce(&mut Project) -> bool) -> Option<Project> {
    let before = super::validate(project).len();
    let mut changed = project.clone();
    (change(&mut changed) && super::validate(&changed).len() <= before).then_some(changed)
}

fn planform_mut<'a>(project: &'a mut Project, component: &str) -> Option<&'a mut WingGeometry> {
    let c = &mut project.components;
    match component {
        "wing" => Some(&mut c.wing.planform),
        "horizontal_tail" => c.horizontal_tail.as_mut().map(|t| &mut t.planform),
        _ => None,
    }
}

/// A new station of the planform midway between station `index` and the
/// next one, in both tables (chord and leading edge); returns its index.
/// Not for the fin (root and tip only).
pub fn add_station(project: &mut Project, component: &str, index: usize) -> Option<usize> {
    let list = stations(project, component);
    let y = list.get(index)?.y_m;
    let ys: Vec<f64> = list.iter().map(|s| s.y_m).collect();
    let new = midway(&ys, y)?;
    let table = |f: fn(&PlanformStation) -> Option<f64>| -> Vec<(f64, f64)> {
        list.iter().filter_map(|s| Some((s.y_m, f(s)?))).collect()
    };
    let chord = interpolate(&table(|s| s.chord_m), new)?;
    let edge = interpolate(&table(|s| s.leading_edge_x_m), new).unwrap_or(0.0);
    let planform = planform_mut(project, component)?;
    let k = planform.chord.partition_point(|p| p.y_m < new);
    planform.chord.insert(
        k,
        ChordPoint {
            y_m: new,
            chord_m: round(chord),
        },
    );
    let k = planform.leading_edge.partition_point(|p| p.y_m < new);
    planform.leading_edge.insert(
        k,
        LeadingEdgePoint {
            y_m: new,
            x_m: round(edge),
        },
    );
    Some(index + 1)
}

/// Removes station `index` of the planform from both tables; root and tip
/// stay.
pub fn remove_station(project: &mut Project, component: &str, index: usize) -> bool {
    let list = stations(project, component);
    if index == 0 || index + 1 >= list.len() {
        return false;
    }
    let y = list[index].y_m;
    let changed = stays_valid(project, |p| {
        let Some(planform) = planform_mut(p, component) else {
            return false;
        };
        let same = |v: f64| (v - y).abs() < 1e-9;
        planform.chord.retain(|c| !same(c.y_m));
        planform.leading_edge.retain(|c| !same(c.y_m));
        true
    });
    changed.map(|c| *project = c).is_some()
}

/// The two tables of the fuselage outline.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outline {
    /// Top view: half width.
    Top,
    /// Side view: axis, heights and shape factors.
    Side,
}

/// A new point of the fuselage outline midway between point `index` and
/// the next one, with the values of the table there; returns its index.
pub fn add_outline_point(project: &mut Project, outline: Outline, index: usize) -> Option<usize> {
    let fuselage = project.components.fuselage.as_mut()?;
    match outline {
        Outline::Top => {
            let table = fuselage.half_width_table();
            let xs: Vec<f64> = table.iter().map(|p| p.x_m).collect();
            let x = midway(&xs, fuselage.half_width.get(index)?.x_m)?;
            let a = fuselage.half_width_at(x)?;
            fuselage.half_width.insert(
                index + 1,
                HalfWidthPoint {
                    x_m: x,
                    half_width_m: round(a),
                },
            );
        }
        Outline::Side => {
            let xs: Vec<f64> = fuselage.height.iter().map(|p| p.x_m).collect();
            let x = midway(&xs, *xs.get(index)?)?;
            let point = point_between(fuselage, index, x)?;
            fuselage.height.insert(index + 1, point);
        }
    }
    follow_derived_segments(project);
    Some(index + 1)
}

/// The point of the side outline at `x` between the points `index` and
/// `index + 1` that leaves the outline as it is: with the cross section of
/// both neighbours if it fits there, else with own numbers.
fn point_between(fuselage: &Fuselage, index: usize, x: f64) -> Option<FuselageHeightPoint> {
    let h = fuselage.height_at(x)?;
    let (before, after) = (fuselage.height.get(index)?, fuselage.height.get(index + 1)?);
    let own = FuselageHeightPoint {
        x_m: x,
        axis_z_m: round(h.axis_z_m),
        cross_section: None,
        width_scale: None,
        height_scale: None,
        upper_m: None,
        lower_m: None,
        upper_shape_factor: None,
        lower_shape_factor: None,
    };
    let near = |a: f64, b: f64| (a - b).abs() < SAME_OUTLINE_STATION_M;
    let same_section = before.cross_section.is_some()
        && before.cross_section == after.cross_section
        && before.width_scale == after.width_scale
        && before.height_scale == after.height_scale;
    // entered points of the top view between them may change the width
    let same_width = near(
        fuselage.half_width_at(x)?,
        fuselage.half_width_at(before.x_m)?,
    );
    if same_section && same_width && !fuselage.half_width.iter().any(|p| near(p.x_m, x)) {
        return Some(FuselageHeightPoint {
            cross_section: before.cross_section.clone(),
            width_scale: before.width_scale,
            height_scale: before.height_scale,
            ..own
        });
    }
    // a factor beside the new point runs through it; without a factor of its
    // own it would fall back to that of the structure range
    let (left, right) = (
        fuselage.outline_station(index)?,
        fuselage.outline_station(index + 1)?,
    );
    let range = fuselage.range_shape_factors_at(x);
    let (upper, lower) = fuselage.shape_factors_at(x, range.unwrap_or(ELLIPSE_FACTORS));
    let shaped = |f: fn(&OutlineStation) -> Option<f64>| f(&left).or(f(&right)).is_some();
    Some(FuselageHeightPoint {
        upper_m: Some(round(h.upper_m)),
        lower_m: Some(round(h.lower_m)),
        upper_shape_factor: shaped(|s| s.upper_shape_factor).then(|| round(upper)),
        lower_shape_factor: shaped(|s| s.lower_shape_factor).then(|| round(lower)),
        ..own
    })
}

/// Removes point `index` of a table of the fuselage outline; nose and tail
/// stay.
pub fn remove_outline_point(project: &mut Project, outline: Outline, index: usize) -> bool {
    let changed = stays_valid(project, |p| {
        let Some(fuselage) = p.components.fuselage.as_mut() else {
            return false;
        };
        let is_end = |length: usize| index == 0 || index + 1 >= length;
        let removable = match outline {
            Outline::Top => {
                // a station with a cross section may be the nose or the tail
                let table = fuselage.half_width_table();
                fuselage.half_width.get(index).is_some_and(|p| {
                    !is_end(fuselage.half_width.len())
                        || (table.iter().any(|w| w.x_m < p.x_m)
                            && table.iter().any(|w| w.x_m > p.x_m))
                })
            }
            Outline::Side => !is_end(fuselage.height.len()),
        };
        if !removable {
            return false;
        }
        match outline {
            Outline::Top => {
                fuselage.half_width.remove(index);
            }
            Outline::Side => {
                fuselage.height.remove(index);
            }
        }
        follow_derived_segments(p);
        true
    });
    changed.map(|c| *project = c).is_some()
}

/// A new frame (purpose `other`) midway between frame `index` and the next
/// one, or the tail; returns its index.
pub fn add_frame(project: &mut Project, index: usize) -> Option<usize> {
    let fuselage = project.components.fuselage.as_mut()?;
    let (_, tail) = fuselage.x_range_m()?;
    let x = fuselage.frames.get(index)?.x_m;
    let mut xs: Vec<f64> = fuselage.frames.iter().map(|f| f.x_m).collect();
    xs.push(tail);
    let new = midway(&xs, x)?;
    let names: Vec<&str> = fuselage.frames.iter().map(|f| f.name.as_str()).collect();
    let name = (1..)
        .map(|k| format!("F{k}"))
        .find(|n| !names.contains(&n.as_str()))?;
    let at = fuselage.frames.partition_point(|f| f.x_m < new);
    fuselage.frames.insert(
        at,
        Frame {
            name,
            x_m: new,
            purpose: FramePurpose::Other,
            carries: Vec::new(),
            label: None,
            bounds_cutout_bays: None,
            profile_name: None,
        },
    );
    follow_derived_segments(project);
    Some(at)
}

/// Can frame `index` be removed? Only a frame without a purpose that
/// carries nothing and that nothing in the project refers to.
pub fn can_remove_frame(project: &Project, index: usize) -> bool {
    let Some(frame) = project
        .components
        .fuselage
        .as_ref()
        .and_then(|f| f.frames.get(index))
    else {
        return false;
    };
    if frame.purpose != FramePurpose::Other || !frame.carries.is_empty() {
        return false;
    }
    used_by(project, DefinitionKind::Frame, &frame.name).is_empty()
}

/// The frames that clamp the derived segments, forward to aft [m]: the spar
/// attachments of the last state without an error.
fn clamp_frames(fuselage: &Fuselage) -> Vec<f64> {
    let clamps = fuselage.segments.iter().filter_map(|s| s.derived.as_ref());
    let mut xs: Vec<f64> = clamps
        .map(|d| {
            // the name: the frame can have been moved since
            let mut frames = fuselage.frames.iter();
            frames
                .find(|f| f.name == d.clamp_frame)
                .map_or(d.clamp_x_m, |f| f.x_m)
        })
        .collect();
    xs.sort_by(f64::total_cmp);
    xs.dedup();
    xs
}

/// Moves the limits of the structure ranges from the spar frames of the last
/// state without an error to those of now, the forward one to the forward
/// one. Only with as many spar frames as then, and only if every segment lies
/// in a range afterwards. Computed sections, sill longerons and the engine
/// compartment stay: the old frame is still there.
fn ranges_follow_spar_frames(project: &mut Project) {
    let mut moved = project.clone();
    let Some(fuselage) = moved.components.fuselage.as_mut() else {
        return;
    };
    let old = clamp_frames(fuselage);
    let spars = fuselage.frames.iter();
    let mut new: Vec<f64> = spars
        .filter(|f| f.purpose == FramePurpose::SparAttachment)
        .map(|f| f.x_m)
        .collect();
    new.sort_by(f64::total_cmp);
    if new.len() != old.len() || new == old {
        return;
    }
    // the grid of the segments: a limit may be rounded, a frame need not
    let grid = |x: f64| round_decimals(x, LENGTH_DECIMALS);
    let ranges = fuselage.structure.iter_mut().flat_map(|s| &mut s.ranges);
    for x in ranges.flat_map(|r| [&mut r.x_start_m, &mut r.x_end_m]) {
        if let Some(k) = old.iter().position(|o| grid(*o) == grid(*x)) {
            *x = new[k];
        }
    }
    if super::fuselage_segments::resolved(&moved).1.is_empty() {
        *project = moved;
    }
}

/// Gives frame `index` a purpose; the derived fuselage segments follow. While
/// the spar attachments are moved from one frame to another there can be a
/// wrong number of them: the project has an input error then and the segments
/// keep their state until it is right again. The limits of the structure
/// ranges at the old spar frame then follow to the new one. False: there is
/// no such frame.
pub fn set_frame_purpose(project: &mut Project, index: usize, purpose: FramePurpose) -> bool {
    let fuselage = project.components.fuselage.as_mut();
    let Some(frame) = fuselage.and_then(|f| f.frames.get_mut(index)) else {
        return false;
    };
    frame.purpose = purpose;
    ranges_follow_spar_frames(project);
    follow_derived_segments(project);
    true
}

/// Removes frame `index` (see [`can_remove_frame`]).
pub fn remove_frame(project: &mut Project, index: usize) -> bool {
    if !can_remove_frame(project, index) {
        return false;
    }
    let changed = stays_valid(project, |p| {
        let Some(fuselage) = p.components.fuselage.as_mut() else {
            return false;
        };
        fuselage.frames.remove(index);
        follow_derived_segments(p);
        true
    });
    changed.map(|c| *project = c).is_some()
}

/// Kind of a new cutout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CutoutKind {
    /// Open to the top.
    Canopy,
    /// Opening in both side walls below a carrying roof (window, door).
    SideOpening,
}

/// The free stretches between neighbouring frames in the range that are
/// long enough for a cutout, the longest first: (start, end) [m].
fn free_bays(fuselage: &Fuselage, range_m: (f64, f64)) -> Vec<(f64, f64)> {
    let mut limits = vec![range_m.0, range_m.1];
    limits.extend(fuselage.frames.iter().map(|f| f.x_m));
    limits.extend(
        fuselage
            .cutouts
            .iter()
            .flat_map(|c| [c.x_start_m, c.x_end_m]),
    );
    limits.retain(|x| *x >= range_m.0 && *x <= range_m.1);
    limits.sort_by(f64::total_cmp);
    let covered = |x: f64| {
        let mut cutouts = fuselage.cutouts.iter();
        cutouts.any(|c| c.x_start_m < x && x < c.x_end_m)
    };
    let mut bays: Vec<(f64, f64)> = limits
        .windows(2)
        .map(|w| (w[0], w[1]))
        .filter(|(a, b)| b - a >= MIN_CUTOUT_BAY_M && !covered(0.5 * (a + b)))
        .collect();
    bays.sort_by(|a, b| (b.1 - b.0).total_cmp(&(a.1 - a.0)));
    bays
}

/// A cutout in the bay (start, end); None if no sill and upper edge at one
/// height fit into the contour over its length (strong taper).
fn new_cutout(
    fuselage: &Fuselage,
    (start, end): (f64, f64),
    kind: CutoutKind,
) -> Option<FuselageCutout> {
    let margin = CUTOUT_END_SHARE * (end - start);
    let (start, end) = (start + margin, end - margin);
    let (mut sill, mut top) = (f64::NEG_INFINITY, f64::INFINITY);
    for k in 0..=CUTOUT_SAMPLES {
        let x = start + (end - start) * k as f64 / CUTOUT_SAMPLES as f64;
        let h = fuselage.height_at(x)?;
        sill = sill.max(h.axis_z_m + NEW_SILL_SHARE * h.upper_m);
        top = top.min(h.axis_z_m + NEW_UPPER_EDGE_SHARE * h.upper_m);
    }
    if top < sill + MIN_ROW_GAP_M {
        return None;
    }
    let name = (1..)
        .map(|k| format!("cutout_{k}"))
        .find(|n| fuselage.cutouts.iter().all(|c| c.name != *n))?;
    Some(FuselageCutout {
        name,
        label: None,
        x_start_m: round(start),
        x_end_m: round(end),
        z_above_m: round(sill),
        z_below_m: (kind == CutoutKind::SideOpening).then(|| round(top)),
        side: None,
        sill_longeron: None,
    })
}

/// A new cutout in a free frame bay between the stations `range_m`, without
/// sill longerons; returns its index. The longest bay is tried first, then the
/// next one if no opening fits into the contour or the project would be invalid
/// with it. Never under the engine cowling: it is no structure of the fuselage
/// ([`super::masses::fuselage_structure_range`]). None: no bay is left.
pub fn add_cutout(project: &mut Project, range_m: (f64, f64), kind: CutoutKind) -> Option<usize> {
    let fuselage = project.components.fuselage.as_ref()?;
    let structure = super::masses::fuselage_structure_range(project)?;
    let range_m = (
        range_m.0.max(structure.start_m),
        range_m.1.min(structure.end_m),
    );
    let changed = free_bays(fuselage, range_m)
        .into_iter()
        .filter_map(|bay| new_cutout(fuselage, bay, kind))
        .find_map(|cutout| {
            stays_valid(project, |p| {
                let Some(fuselage) = p.components.fuselage.as_mut() else {
                    return false;
                };
                fuselage.cutouts.push(cutout);
                follow_derived_segments(p);
                true
            })
        })?;
    *project = changed;
    Some(project.components.fuselage.as_ref()?.cutouts.len() - 1)
}

/// Removes cutout `index` with its sill longerons.
pub fn remove_cutout(project: &mut Project, index: usize) -> bool {
    let changed = stays_valid(project, |p| {
        let Some(fuselage) = p.components.fuselage.as_mut() else {
            return false;
        };
        if index >= fuselage.cutouts.len() {
            return false;
        }
        fuselage.cutouts.remove(index);
        follow_derived_segments(p);
        true
    });
    changed.map(|c| *project = c).is_some()
}
