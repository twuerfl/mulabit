//! Changes of the named fuselage cross sections by hand (GUI): creating one
//! from a station, assigning, and editing a station for all or only here.
//! Names, copies and uses: [`super::definition_edit`].
//!
//! A station is a point of the side outline (`components.fuselage.height`),
//! given by its index. Every function that reports a failure leaves the
//! project as it was.

use super::definition_edit::{self, DefinitionKind, Place, Scope};
use super::derive::{round_decimals, SAME_OUTLINE_STATION_M, SECTION_SCALE_RANGE};
use super::derive::{OutlineStation, SHAPE_FACTOR_RANGE};
use super::geometry_drag::{self, Dimension, GripMove};
use super::geometry_edit::{self, GeometryField, GeometryItem, MIN_SECTION_SIZE_M};
use super::layup_edit::follow_derived_segments;
use super::model::*;
use super::MAX_SECTION_SIZE_M;
use crate::input::json::HalfWidthPoint;
use std::ops::RangeInclusive;

/// Name of a new cross section without a name of its own (with a number if
/// taken).
const NEW_SECTION_NAME: &str = "section";
/// Decimals of the sizes of a cross section made from a station [decimals of
/// m]: without the noise of the interpolation, far below the card resolution.
const SIZE_DECIMALS: usize = 6;
/// Half a step of the last of [`SIZE_DECIMALS`] [m]: a scaled size this close
/// to the size of the station is written as that size.
const HALF_SIZE_STEP_M: f64 = 0.5e-6;
/// Most decimals tried for a scale that keeps the size of a station; the
/// first that hits the size is taken, so the file shows a short number.
const MAX_SCALE_DECIMALS: usize = 9;

/// Which size a station has after a cross section was assigned to it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StationSize {
    /// That of the definition, without scales.
    Definition,
    /// The one it had: the scales are set to keep it. The shape factors are
    /// those of the definition.
    Station,
}

/// A scale of a station on its cross section.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SectionScale {
    Width,
    /// Both half heights.
    Height,
}

/// A change made at a station.
#[derive(Clone, Debug, PartialEq)]
pub enum StationChange {
    /// A number entered ([`geometry_edit::set`]).
    Value { field: GeometryField, value: f64 },
    /// A length entered at a dimension ([`geometry_drag::set_dimension`]).
    Dimension { dimension: Dimension, length_m: f64 },
    /// A grip dragged ([`geometry_drag::drag`]).
    Drag {
        moves: Vec<GripMove>,
        start: Vec<f64>,
        delta_m: [f64; 2],
    },
}

impl StationChange {
    /// Applies the change; a size or shape factor goes to the cross section
    /// of the station if it has one.
    fn apply(&self, project: &mut Project, index: usize) -> bool {
        let item = GeometryItem::Height { index };
        match self {
            Self::Value { field, value } => geometry_edit::set(project, &item, *field, *value),
            Self::Dimension {
                dimension,
                length_m,
            } => geometry_drag::set_dimension(project, &item, dimension, *length_m),
            Self::Drag {
                moves,
                start,
                delta_m,
            } => geometry_drag::drag(project, &item, moves, start, *delta_m),
        }
    }
}

fn station(project: &Project, index: usize) -> Option<&FuselageHeightPoint> {
    project.components.fuselage.as_ref()?.height.get(index)
}

/// The cross section of a station; None: it has its own numbers, or the
/// reference is broken.
pub fn station_section(project: &Project, index: usize) -> Option<&FuselageCrossSection> {
    let name = station(project, index)?.cross_section.as_deref()?;
    project.components.fuselage.as_ref()?.cross_section(name)
}

/// Half width [m] and the other values that count at a station.
fn effective(fuselage: &Fuselage, index: usize) -> Option<(f64, OutlineStation)> {
    let values = fuselage.outline_station(index)?;
    Some((fuselage.half_width_at(values.x_m)?, values))
}

// ---------------------------------------------------------------------
// a change at a station
// ---------------------------------------------------------------------

/// Where the cross section of a station is used besides this station; empty
/// for a station with its own numbers.
pub fn other_uses(project: &Project, index: usize) -> Vec<Place> {
    let Some(section) = station_section(project, index) else {
        return Vec::new();
    };
    // by path: two stations may show the same x
    let own = format!("components.fuselage.height[{index}].cross_section");
    definition_edit::used_by(project, DefinitionKind::CrossSection, &section.name)
        .into_iter()
        .filter(|r| r.path != own)
        .map(|r| r.place)
        .collect()
}

/// [`other_uses`] if `change` changes the cross section itself; empty if it
/// only moves the station, so the scope makes no difference.
pub fn other_uses_changed(project: &Project, index: usize, change: &StationChange) -> Vec<Place> {
    let uses = other_uses(project, index);
    if uses.is_empty() {
        return uses;
    }
    let mut changed = project.clone();
    change.apply(&mut changed, index);
    if station_section(&changed, index) == station_section(project, index) {
        return Vec::new();
    }
    uses
}

/// Changes a station. Sizes and shape factors belong to its cross section, if
/// it has one: with [`Scope::All`] all its stations follow; with
/// [`Scope::OnlyHere`] a cross section that is used elsewhere is copied, the
/// station gets the copy and the copy changes: one change of the project, so
/// one step to undo. The scales of the station stay. A change that leaves the
/// cross section as it is makes no copy. False: the station or value does not
/// exist, or the number is not allowed.
pub fn edit_station(
    project: &mut Project,
    index: usize,
    change: &StationChange,
    scope: Scope,
) -> bool {
    if scope == Scope::OnlyHere && !other_uses_changed(project, index, change).is_empty() {
        return edit_copy(project, index, change).is_some();
    }
    change.apply(project, index)
}

/// Copies the cross section of the station, assigns the copy and changes it.
fn edit_copy(project: &mut Project, index: usize, change: &StationChange) -> Option<()> {
    let name = station_section(project, index)?.name.clone();
    let mut changed = project.clone();
    let copy = definition_edit::copy(&mut changed, DefinitionKind::CrossSection, &name)?;
    let fuselage = changed.components.fuselage.as_mut()?;
    fuselage.height.get_mut(index)?.cross_section = Some(copy);
    change.apply(&mut changed, index).then_some(())?;
    *project = changed;
    Some(())
}

/// Sets a scale of a station with a cross section, limited to
/// [`SECTION_SCALE_RANGE`]; 1 is not written. False: the station has no cross
/// section or the number is not finite.
pub fn set_scale(project: &mut Project, index: usize, scale: SectionScale, value: f64) -> bool {
    if station_section(project, index).is_none() || !value.is_finite() {
        return false;
    }
    let Some(fuselage) = project.components.fuselage.as_mut() else {
        return false;
    };
    let value = value
        .max(*SECTION_SCALE_RANGE.start())
        .min(*SECTION_SCALE_RANGE.end());
    let point = &mut fuselage.height[index];
    *match scale {
        SectionScale::Width => &mut point.width_scale,
        SectionScale::Height => &mut point.height_scale,
    } = (value != 1.0).then_some(value);
    follow_derived_segments(project);
    true
}

// ---------------------------------------------------------------------
// the definition
// ---------------------------------------------------------------------

/// Allowed values of a cross section: half sizes [m] or shape factors [-].
/// None: not a value of a cross section.
pub fn value_range(field: GeometryField) -> Option<RangeInclusive<f64>> {
    match field {
        GeometryField::HalfWidth | GeometryField::Upper | GeometryField::Lower => {
            Some(MIN_SECTION_SIZE_M..=MAX_SECTION_SIZE_M)
        }
        GeometryField::UpperShape | GeometryField::LowerShape => Some(SHAPE_FACTOR_RANGE),
        _ => None,
    }
}

/// Sets a value of the definition `name`, limited to its [`value_range`]; all
/// its stations follow. None: no shape factor of its own, the one of the
/// structure range counts; not possible for a size. False: the definition
/// does not exist or has no such value.
pub fn set(project: &mut Project, name: &str, field: GeometryField, value: Option<f64>) -> bool {
    set_inner(project, name, field, value).is_some()
}

fn set_inner(
    project: &mut Project,
    name: &str,
    field: GeometryField,
    value: Option<f64>,
) -> Option<()> {
    let range = value_range(field)?;
    if value.is_some_and(|v| !v.is_finite()) {
        return None;
    }
    let value = value.map(|v| v.max(*range.start()).min(*range.end()));
    let fuselage = project.components.fuselage.as_mut()?;
    let mut sections = fuselage.cross_sections.iter_mut();
    let section = sections.find(|s| s.name == name)?;
    match field {
        GeometryField::HalfWidth => section.half_width_m = value?,
        GeometryField::Upper => section.upper_m = value?,
        GeometryField::Lower => section.lower_m = value?,
        GeometryField::UpperShape => section.upper_shape_factor = value,
        GeometryField::LowerShape => section.lower_shape_factor = value,
        _ => return None,
    }
    follow_derived_segments(project);
    Some(())
}

/// Makes a cross section from the values that count at a station and assigns
/// it there; the outline stays as it is. The shape factors are those entered
/// at the station or in its cross section: without one the value of the
/// structure range goes on to count. The name is `name`, with a number if
/// taken; the result is the name given. None: the station does not exist or
/// has no size (nose, tail).
pub fn add_from_station(project: &mut Project, index: usize, name: &str) -> Option<String> {
    let fuselage = project.components.fuselage.as_ref()?;
    let (half_width_m, values) = effective(fuselage, index)?;
    let size = |value: f64| {
        let value = round_decimals(value, SIZE_DECIMALS);
        (value > 0.0 && value <= MAX_SECTION_SIZE_M).then_some(value)
    };
    let base = match name.trim() {
        "" => NEW_SECTION_NAME,
        name => name,
    };
    let section = FuselageCrossSection {
        name: definition_edit::free_name(project, DefinitionKind::CrossSection, base),
        label: None,
        half_width_m: size(half_width_m)?,
        upper_m: size(values.upper_m)?,
        lower_m: size(values.lower_m)?,
        upper_shape_factor: values.upper_shape_factor,
        lower_shape_factor: values.lower_shape_factor,
        note: None,
    };
    let name = section.name.clone();
    let fuselage = project.components.fuselage.as_mut()?;
    fuselage.cross_sections.push(section);
    refer(fuselage, index, &name, (None, None))?;
    follow_derived_segments(project);
    Some(name)
}

// ---------------------------------------------------------------------
// assigning
// ---------------------------------------------------------------------

/// Gives a station the cross section `name` instead of its own numbers, also
/// of its point in the top view, or with None its own numbers with the values
/// that count now (the outline stays as it is).
///
/// The result is the size the station has now. [`StationSize::Definition`]
/// although [`StationSize::Station`] was asked for: no scale keeps the size,
/// because both half heights need different ones or one is outside of
/// [`SECTION_SCALE_RANGE`]. None: the station or cross section does not exist.
pub fn assign(
    project: &mut Project,
    index: usize,
    name: Option<&str>,
    size: StationSize,
) -> Option<StationSize> {
    let fuselage = project.components.fuselage.as_mut()?;
    let result = match name {
        None => {
            own_numbers(fuselage, index)?;
            StationSize::Station
        }
        Some(name) => {
            let section = fuselage.cross_section(name)?;
            if size == StationSize::Station
                && fuselage.height.get(index)?.cross_section.as_deref() == Some(name)
            {
                return Some(size);
            }
            let kept = match size {
                StationSize::Definition => None,
                StationSize::Station => {
                    let (half_width_m, values) = effective(fuselage, index)?;
                    let width = keeping_scale(&[(half_width_m, section.half_width_m)]);
                    let height = keeping_scale(&[
                        (values.upper_m, section.upper_m),
                        (values.lower_m, section.lower_m),
                    ]);
                    width.zip(height)
                }
            };
            let written = |scale: f64| (scale != 1.0).then_some(scale);
            let scales = kept.map_or((None, None), |(w, h)| (written(w), written(h)));
            refer(fuselage, index, name, scales)?;
            if kept.is_some() {
                StationSize::Station
            } else {
                StationSize::Definition
            }
        }
    };
    follow_derived_segments(project);
    Some(result)
}

/// The scale that turns every definition size into the station size; `sizes`:
/// (station, definition) [m]. None: there is none, or it is not allowed.
fn keeping_scale(sizes: &[(f64, f64)]) -> Option<f64> {
    let (mut low, mut high) = (*SECTION_SCALE_RANGE.start(), *SECTION_SCALE_RANGE.end());
    for (station, definition) in sizes {
        low = low.max((station - HALF_SIZE_STEP_M) / definition);
        high = high.min((station + HALF_SIZE_STEP_M) / definition);
    }
    if low > high {
        return None;
    }
    let middle = 0.5 * (low + high);
    (0..=MAX_SCALE_DECIMALS)
        .map(|decimals| round_decimals(middle, decimals))
        .find(|scale| (low..=high).contains(scale))
        .or(Some(middle))
}

/// Refers station `index` to a cross section, with its (width, height)
/// scales, and drops its own numbers.
fn refer(
    fuselage: &mut Fuselage,
    index: usize,
    name: &str,
    (width_scale, height_scale): (Option<f64>, Option<f64>),
) -> Option<()> {
    let point = fuselage.height.get_mut(index)?;
    let x_m = point.x_m;
    *point = FuselageHeightPoint {
        x_m,
        axis_z_m: point.axis_z_m,
        cross_section: Some(name.to_string()),
        width_scale,
        height_scale,
        upper_m: None,
        lower_m: None,
        upper_shape_factor: None,
        lower_shape_factor: None,
    };
    let widths = &mut fuselage.half_width;
    widths.retain(|w| (w.x_m - x_m).abs() >= SAME_OUTLINE_STATION_M);
    Some(())
}

/// Writes the values that count at a station with a cross section as its own
/// numbers. The width always gets a point of the top view: without one it
/// would follow the neighbours.
fn own_numbers(fuselage: &mut Fuselage, index: usize) -> Option<()> {
    let (half_width_m, values) = effective(fuselage, index)?;
    let point = fuselage.height.get_mut(index)?;
    if point.cross_section.is_none() {
        return Some(());
    }
    *point = FuselageHeightPoint {
        x_m: values.x_m,
        axis_z_m: values.axis_z_m,
        cross_section: None,
        width_scale: None,
        height_scale: None,
        upper_m: Some(values.upper_m),
        lower_m: Some(values.lower_m),
        upper_shape_factor: values.upper_shape_factor,
        lower_shape_factor: values.lower_shape_factor,
    };
    let widths = &mut fuselage.half_width;
    let at = widths.partition_point(|w| w.x_m < values.x_m);
    widths.insert(
        at,
        HalfWidthPoint {
            x_m: values.x_m,
            half_width_m,
        },
    );
    Some(())
}
