//! Adding and removing rows of the geometry tables by hand (GUI): stations
//! of a planform, points of the fuselage outline and frames. A new row lies
//! midway to the next one and takes the values the tables give there, so
//! the geometry does not change until it is edited. A row is removed only
//! if the project stays valid ([`super::validate`] reports no new error):
//! root and tip, nose and tail, frames that something refers to by name or
//! that have a purpose stay.

use super::geometry_edit::{stations, PlanformStation};
use super::layup_edit::follow_derived_segments;
use super::model::*;
use crate::input::json::{ChordPoint, HalfWidthPoint, LeadingEdgePoint, WingGeometry};
use serde_json::Value;

/// Decimals of a new position [m]: removes the noise of the midpoint.
const STEPS_PER_M: f64 = 1e6;
/// Smallest distance of a new row from its neighbours [m].
const MIN_ROW_GAP_M: f64 = 0.01;

fn round(value: f64) -> f64 {
    (value * STEPS_PER_M).round() / STEPS_PER_M
}

/// Linear value of a table at x (constant beyond its ends).
fn at(points: &[(f64, f64)], x: f64) -> Option<f64> {
    super::derive::interpolate(points, x)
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
    let chord = at(&table(|s| s.chord_m), new)?;
    let edge = at(&table(|s| s.leading_edge_x_m), new).unwrap_or(0.0);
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
            let xs: Vec<f64> = fuselage.half_width.iter().map(|p| p.x_m).collect();
            let x = midway(&xs, *xs.get(index)?)?;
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
            let h = fuselage.height_at(x)?;
            fuselage.height.insert(
                index + 1,
                FuselageHeightPoint {
                    x_m: x,
                    axis_z_m: round(h.axis_z_m),
                    upper_m: round(h.upper_m),
                    lower_m: round(h.lower_m),
                    upper_shape_factor: None,
                    lower_shape_factor: None,
                },
            );
        }
    }
    follow_derived_segments(project);
    Some(index + 1)
}

/// Removes point `index` of a table of the fuselage outline; nose and tail
/// stay.
pub fn remove_outline_point(project: &mut Project, outline: Outline, index: usize) -> bool {
    let changed = stays_valid(project, |p| {
        let Some(fuselage) = p.components.fuselage.as_mut() else {
            return false;
        };
        let length = match outline {
            Outline::Top => fuselage.half_width.len(),
            Outline::Side => fuselage.height.len(),
        };
        if index == 0 || index + 1 >= length {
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
        },
    );
    follow_derived_segments(project);
    Some(at)
}

/// Can frame `index` be removed? Only a frame without a purpose that
/// carries nothing and whose name nothing else in the project names.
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
    let Ok(value) = serde_json::to_value(project) else {
        return false;
    };
    let mut count = 0;
    count_strings(&value, &frame.name, &mut count);
    count == 1
}

fn count_strings(value: &Value, text: &str, count: &mut usize) {
    match value {
        Value::String(s) if s == text => *count += 1,
        Value::Array(list) => list.iter().for_each(|v| count_strings(v, text, count)),
        Value::Object(map) => map.values().for_each(|v| count_strings(v, text, count)),
        _ => {}
    }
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
