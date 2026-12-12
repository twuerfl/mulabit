//! Changes of the lay-up by hand (GUI): one [`StackEdit`] at a time on the
//! stack of a zone, independent of the display. The changed project is
//! checked by [`super::layup::validate`] and built like the project file.

use super::layup::{self, zone_owners};
use super::model::*;
use super::optimizer::geometry::set_distribution;
use super::optimizer::plan::{derived_range, owner_zones_mut};
use crate::input::json::{SpanValue, Step};

/// One change of the stack of a zone. `layer`: index from the outside.
#[derive(Clone, Debug, PartialEq)]
pub enum StackEdit {
    /// Ply material or core material of a layer (the kind stays).
    Material {
        layer: usize,
        name: String,
    },
    /// Orientation of a ply group [deg].
    Angle {
        layer: usize,
        angle_deg: f64,
    },
    /// Number of plies of a group.
    Count {
        layer: usize,
        count: u32,
    },
    /// The optimizer leaves the layer as it is.
    Fixed {
        layer: usize,
        fixed: bool,
    },
    /// Thickness of a core [mm].
    CoreThickness {
        layer: usize,
        thickness_mm: f64,
    },
    /// Copy of a layer directly inside of it.
    Duplicate {
        layer: usize,
    },
    Remove {
        layer: usize,
    },
    /// One place outwards (`outward`) or inwards.
    Move {
        layer: usize,
        outward: bool,
    },
    /// A core as the innermost layer.
    AddCore {
        name: String,
        thickness_mm: f64,
    },
    /// Value `point` of a thickness distribution (number from 1) of the
    /// component [mm].
    Distribution {
        number: i64,
        point: usize,
        thickness_mm: f64,
    },
    /// Another stack of the project for this zone.
    UseStack {
        name: String,
    },
    /// A copy of the stack for this zone alone.
    OwnStack,
}

/// Where else a stack is used.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum StackUse {
    /// Another zone: owner key and zone name.
    Zone { component: String, zone: String },
    /// Floor of the fuselage above the wing (`carry_through.floor_stack`).
    CarryThroughFloor,
}

/// The place a zone is stored: derived fuselage segments of one structure
/// range share the zones of the range.
fn place(project: &Project, component: &str) -> String {
    match derived_range(project, component) {
        Some((range, _)) => format!("fuselage.structure.ranges[{range}]"),
        None => component.to_string(),
    }
}

/// The zone `zone` of the owner `component`.
pub fn zone<'a>(project: &'a Project, component: &str, zone: &str) -> Option<&'a LayupZone> {
    let owner = zone_owners(project)
        .into_iter()
        .find(|o| o.key == component)?;
    owner.zones.iter().find(|z| z.name == zone)
}

/// The stack of a zone.
pub fn zone_stack<'a>(project: &'a Project, component: &str, name: &str) -> Option<&'a Stack> {
    let zone = zone(project, component, name)?;
    layup::stack(project.laminates.as_ref()?, &zone.stack)
}

/// Thickness distribution `number` (from 1) of a component [mm over m].
pub fn distribution<'a>(
    project: &'a Project,
    component: &str,
    number: i64,
) -> Option<&'a [SpanValue]> {
    let owner = zone_owners(project)
        .into_iter()
        .find(|o| o.key == component)?;
    let index = usize::try_from(number - 1).ok()?;
    layup::linear_distributions(owner.structure)
        .get(index)
        .copied()
}

/// Where the stack of a zone is used besides the zone itself.
pub fn other_uses(project: &Project, component: &str, name: &str) -> Vec<StackUse> {
    let Some(own) = zone(project, component, name) else {
        return Vec::new();
    };
    let own_place = place(project, component);
    let mut uses = Vec::new();
    let mut add = |usage: StackUse| {
        if !uses.contains(&usage) {
            uses.push(usage);
        }
    };
    for owner in zone_owners(project) {
        let same_place = place(project, &owner.key) == own_place;
        for z in owner.zones {
            if z.stack == own.stack && !(same_place && z.name == own.name) {
                add(StackUse::Zone {
                    component: owner.key.clone(),
                    zone: z.name.clone(),
                });
            }
        }
    }
    let floor = project.components.wing.carry_through.as_ref();
    if floor.and_then(|c| c.floor_stack.as_ref()) == Some(&own.stack) {
        add(StackUse::CarryThroughFloor);
    }
    uses
}

/// The structure steps of a lifting surface or control surface (the owners
/// with thickness distributions).
fn owner_structure_mut<'a>(project: &'a mut Project, key: &str) -> Option<&'a mut Vec<Step>> {
    let c = &mut project.components;
    match key {
        "wing" => return Some(&mut c.wing.structure),
        "horizontal_tail" => return c.horizontal_tail.as_mut().map(|t| &mut t.structure),
        "vertical_tail" => return c.vertical_tail.as_mut().map(|t| &mut t.structure),
        _ => {}
    }
    let (parent, name) = key.split_once('/')?;
    let list = match parent {
        "wing" => &mut c.wing.control_surfaces,
        "horizontal_tail" => &mut c.horizontal_tail.as_mut()?.control_surfaces,
        "vertical_tail" => &mut c.vertical_tail.as_mut()?.control_surfaces,
        _ => return None,
    };
    list.iter_mut()
        .find(|s| s.name == name)
        .map(|s| &mut s.structure)
}

/// A name that no stack has: "<name>_2", "<name>_3", ...
fn free_name(laminates: &Laminates, name: &str) -> String {
    (2..)
        .map(|k| format!("{name}_{k}"))
        .find(|candidate| layup::stack(laminates, candidate).is_none())
        .unwrap_or_default()
}

/// Gives the zone another stack; derived fuselage segments follow.
fn assign(project: &mut Project, component: &str, name: &str, stack: String) -> Option<()> {
    let zones = owner_zones_mut(project, component)?;
    zones.iter_mut().find(|z| z.name == name)?.stack = stack;
    follow_derived_segments(project);
    Some(())
}

/// Derives the fuselage segments again after a change; with errors they
/// stay (the validation shows them).
pub(super) fn follow_derived_segments(project: &mut Project) {
    let (resolved, errors) = super::fuselage_segments::resolved(project);
    if errors.is_empty() {
        if let std::borrow::Cow::Owned(resolved) = resolved {
            *project = resolved;
        }
    }
}

/// Applies one change to the stack of the zone `name` of `component`.
/// False: the zone, layer, material or distribution does not exist (the
/// project is unchanged then).
pub fn apply(project: &mut Project, component: &str, name: &str, edit: &StackEdit) -> bool {
    apply_inner(project, component, name, edit).is_some()
}

fn apply_inner(project: &mut Project, component: &str, name: &str, edit: &StackEdit) -> Option<()> {
    let stack_name = zone(project, component, name)?.stack.clone();
    match edit {
        StackEdit::Distribution {
            number,
            point,
            thickness_mm,
        } => {
            let mut points = distribution(project, component, *number)?.to_vec();
            points.get_mut(*point)?.value = *thickness_mm;
            let structure = owner_structure_mut(project, component)?;
            set_distribution(structure, usize::try_from(number - 1).ok()?, points);
            return Some(());
        }
        StackEdit::UseStack { name: other } => {
            layup::stack(project.laminates.as_ref()?, other)?;
            return assign(project, component, name, other.clone());
        }
        StackEdit::OwnStack => {
            let laminates = project.laminates.as_mut()?;
            let mut copy = layup::stack(laminates, &stack_name)?.clone();
            copy.name = free_name(laminates, &stack_name);
            let new = copy.name.clone();
            laminates.stacks.push(copy);
            return assign(project, component, name, new);
        }
        _ => {}
    }
    let laminates = project.laminates.as_mut()?;
    if let StackEdit::Material { name: material, .. } | StackEdit::AddCore { name: material, .. } =
        edit
    {
        let known = layup::ply_index(laminates, material).is_some()
            || layup::core_index(laminates, material).is_some();
        known.then_some(())?;
    }
    let layers = &mut laminates
        .stacks
        .iter_mut()
        .find(|s| s.name == stack_name)?
        .layers;
    match edit {
        StackEdit::Material { layer, name } => {
            let layer = layers.get_mut(*layer)?;
            let material = if layer.ply.is_some() {
                &mut layer.ply
            } else {
                &mut layer.core
            };
            *material = Some(name.clone());
        }
        StackEdit::Angle { layer, angle_deg } => {
            layers.get_mut(*layer)?.angle_deg = Some(*angle_deg);
        }
        StackEdit::Count { layer, count } => {
            *layers.get_mut(*layer)?.count.as_mut()? = *count;
        }
        StackEdit::Fixed { layer, fixed } => layers.get_mut(*layer)?.fixed = *fixed,
        StackEdit::CoreThickness {
            layer,
            thickness_mm,
        } => *layers.get_mut(*layer)?.thickness_mm.as_mut()? = *thickness_mm,
        StackEdit::Duplicate { layer } => {
            let copy = layers.get(*layer)?.clone();
            layers.insert(layer + 1, copy);
        }
        StackEdit::Remove { layer } => {
            layers.get(*layer)?;
            layers.remove(*layer);
        }
        StackEdit::Move { layer, outward } => {
            let other = if *outward {
                layer.checked_sub(1)?
            } else {
                layer + 1
            };
            layers.get(*layer.max(&other))?;
            layers.swap(*layer, other);
        }
        StackEdit::AddCore { name, thickness_mm } => layers.push(StackLayer {
            ply: None,
            angle_deg: None,
            count: None,
            thickness_distribution: None,
            core: Some(name.clone()),
            thickness_mm: Some(*thickness_mm),
            fixed: false,
            relaxed_count: None,
        }),
        StackEdit::Distribution { .. } | StackEdit::UseStack { .. } | StackEdit::OwnStack => {}
    }
    Some(())
}
