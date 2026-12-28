//! Changes of the lay-up by hand (GUI): one [`StackEdit`] at a time on the
//! stack of a zone, independent of the display. The changed project is
//! checked by [`super::layup::validate`] and built like the project file.

use super::definition_edit::{self, DefinitionKind, Place, Scope};
use super::layup::{self, zone_owners};
use super::model::*;
use super::optimizer::geometry::set_distribution;
use super::optimizer::plan::{derived_range, owner_zones_mut};
use super::owner::owner_parts;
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
}

impl StackEdit {
    /// Does the edit change the layers of the stack? Then everything that
    /// uses the stack changes with it. The other edits concern the zone or,
    /// for a thickness distribution, the component.
    pub fn changes_layers(&self) -> bool {
        !matches!(self, Self::Distribution { .. } | Self::UseStack { .. })
    }
}

/// The place a zone is stored: derived fuselage segments of one structure
/// range share the zones of the range.
fn place(project: &Project, component: &str, zone: &str) -> Place {
    let zone = zone.to_string();
    match derived_range(project, component) {
        Some((range, _)) => Place::RangeZone { range, zone },
        None => Place::Zone {
            component: component.to_string(),
            zone,
        },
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
pub fn other_uses(project: &Project, component: &str, name: &str) -> Vec<Place> {
    let Some(own) = zone(project, component, name) else {
        return Vec::new();
    };
    let own_place = place(project, component, name);
    definition_edit::used_by(project, DefinitionKind::Stack, &own.stack)
        .into_iter()
        .map(|r| r.place)
        .filter(|p| *p != own_place)
        .collect()
}

/// Number of other places that change with `edit` in [`Scope::All`]; 0: the
/// scope makes no difference.
pub fn other_use_count(project: &Project, component: &str, name: &str, edit: &StackEdit) -> usize {
    if edit.changes_layers() {
        other_uses(project, component, name).len()
    } else {
        0
    }
}

/// The structure steps of a lifting surface or control surface (the owners
/// with thickness distributions); not of a fuselage segment.
fn owner_structure_mut<'a>(project: &'a mut Project, key: &str) -> Option<&'a mut Vec<Step>> {
    if key.starts_with("fuselage/") {
        return None;
    }
    owner_parts(project, key).map(|p| p.structure)
}

/// Gives the zone another stack; derived fuselage segments follow, also
/// while an error elsewhere keeps them from being derived again.
fn assign(project: &mut Project, component: &str, name: &str, stack: &str) -> Option<()> {
    let set = |zones: &mut Vec<LayupZone>| {
        let zone = zones.iter_mut().find(|z| z.name == name)?;
        zone.stack = stack.to_string();
        Some(())
    };
    let range = derived_range(project, component).map(|(range, _)| range);
    set(owner_zones_mut(project, component)?)?;
    if let (Some(range), Some(fuselage)) = (range, project.components.fuselage.as_mut()) {
        for segment in &mut fuselage.segments {
            if segment.derived.as_ref().is_some_and(|d| d.range == range) {
                set(&mut segment.layup_zones);
            }
        }
    }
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

/// [`apply`] for everything that uses the stack or for this zone alone. In
/// [`Scope::OnlyHere`] a stack that is used elsewhere is copied, the zone
/// gets the copy and the copy changes: one change of the project, so one step
/// to undo. An edit that leaves the layers as they are makes no copy. False:
/// as for [`apply`], the project is unchanged then.
pub fn apply_in_scope(
    project: &mut Project,
    component: &str,
    name: &str,
    edit: &StackEdit,
    scope: Scope,
) -> bool {
    if scope == Scope::All || other_use_count(project, component, name, edit) == 0 {
        return apply(project, component, name, edit);
    }
    apply_to_copy(project, component, name, edit).is_some()
}

/// Copies the stack of the zone, assigns the copy and changes it.
fn apply_to_copy(
    project: &mut Project,
    component: &str,
    name: &str,
    edit: &StackEdit,
) -> Option<()> {
    let shared = zone_stack(project, component, name)?.clone();
    let mut changed = project.clone();
    let copy = definition_edit::copy(&mut changed, DefinitionKind::Stack, &shared.name)?;
    change_layers(&mut changed, &copy, edit)?;
    let layers = &layup::stack(changed.laminates.as_ref()?, &copy)?.layers;
    if *layers != shared.layers {
        assign(&mut changed, component, name, &copy)?;
        *project = changed;
    }
    Some(())
}

/// Applies a change of the layers to a stack, also to one that no zone uses.
/// False: the stack, layer or material does not exist or the edit is not one
/// of the layers ([`StackEdit::changes_layers`]); the project is unchanged
/// then.
pub fn apply_to_stack(project: &mut Project, stack: &str, edit: &StackEdit) -> bool {
    change_layers(project, stack, edit).is_some()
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
            Some(())
        }
        StackEdit::UseStack { name: other } => {
            layup::stack(project.laminates.as_ref()?, other)?;
            assign(project, component, name, other)
        }
        _ => change_layers(project, &stack_name, edit),
    }
}

/// Changes the layers of the stack `stack_name`.
fn change_layers(project: &mut Project, stack_name: &str, edit: &StackEdit) -> Option<()> {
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
        StackEdit::Distribution { .. } | StackEdit::UseStack { .. } => {
            return None;
        }
    }
    Some(())
}
