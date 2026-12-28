//! The parts of a lay-up owner by its key: the lifting surfaces "wing",
//! "horizontal_tail" and "vertical_tail", their control surfaces
//! ("wing/aileron") and the fuselage segments ("fuselage/rear"). The one
//! place that finds what the optimizer and the editing by hand change.

use super::model::*;
use crate::input::json::Step;

/// What every owner has.
pub(super) struct OwnerParts<'a> {
    pub structure: &'a mut Vec<Step>,
    pub zones: &'a mut Vec<LayupZone>,
}

/// What a lifting surface has.
pub(super) struct SurfaceParts<'a> {
    pub structure: &'a mut Vec<Step>,
    pub zones: &'a mut Vec<LayupZone>,
    pub layout: Option<&'a mut BoxLayout>,
    pub ribs: &'a mut Vec<Rib>,
    pub control_surfaces: &'a mut Vec<ControlSurface>,
}

/// The parts of a lifting surface; None for the keys of control surfaces
/// and fuselage segments (with '/') and for a surface the project lacks.
pub(super) fn surface_parts<'a>(project: &'a mut Project, key: &str) -> Option<SurfaceParts<'a>> {
    // two types with the same fields
    macro_rules! parts {
        ($surface:expr) => {{
            let surface = $surface;
            SurfaceParts {
                structure: &mut surface.structure,
                zones: &mut surface.layup_zones,
                layout: surface.box_layout.as_mut(),
                ribs: &mut surface.ribs,
                control_surfaces: &mut surface.control_surfaces,
            }
        }};
    }
    let c = &mut project.components;
    Some(match ParentComponent::from_key(key)? {
        ParentComponent::Wing => parts!(&mut c.wing),
        ParentComponent::HorizontalTail => parts!(c.horizontal_tail.as_mut()?),
        ParentComponent::VerticalTail => parts!(c.vertical_tail.as_mut()?),
    })
}

/// The parts of any owner.
pub(super) fn owner_parts<'a>(project: &'a mut Project, key: &str) -> Option<OwnerParts<'a>> {
    match key.split_once('/') {
        None => {
            let SurfaceParts {
                structure, zones, ..
            } = surface_parts(project, key)?;
            Some(OwnerParts { structure, zones })
        }
        Some(("fuselage", segment)) => segment_parts(project, segment),
        Some((parent, name)) => {
            let surfaces = surface_parts(project, parent)?.control_surfaces;
            let surface = surfaces.iter_mut().find(|s| s.name == name)?;
            Some(OwnerParts {
                structure: &mut surface.structure,
                zones: &mut surface.layup_zones,
            })
        }
    }
}

/// The parts of a fuselage segment; those of a derived segment live in its
/// structure range.
fn segment_parts<'a>(project: &'a mut Project, name: &str) -> Option<OwnerParts<'a>> {
    let fuselage = project.components.fuselage.as_mut()?;
    let segment = fuselage.segments.iter_mut().find(|s| s.name == name)?;
    let range = segment.derived.as_ref().map(|d| d.range);
    if let (Some(range), Some(structure)) = (range, fuselage.structure.as_mut()) {
        let range = structure.ranges.get_mut(range)?;
        return Some(OwnerParts {
            structure: &mut range.structure,
            zones: &mut range.layup_zones,
        });
    }
    Some(OwnerParts {
        structure: &mut segment.structure,
        zones: &mut segment.layup_zones,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::project::layup::zone_owners;

    fn legacy() -> Project {
        let path = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../examples/legacy/LEGACY_PROJECT.json"
        );
        let text = std::fs::read_to_string(path).unwrap();
        crate::project::from_json(&text).unwrap()
    }

    #[test]
    fn keys_of_the_owners() {
        let mut project = legacy();
        // every owner of zones is found with its own zones
        let owners: Vec<(String, Vec<LayupZone>)> = zone_owners(&project)
            .into_iter()
            .map(|o| (o.key.clone(), o.zones.to_vec()))
            .collect();
        for prefix in ["wing", "wing/", "fuselage/"] {
            assert!(owners.iter().any(|(key, _)| key.starts_with(prefix)));
        }
        for (key, zones) in &owners {
            let parts = owner_parts(&mut project, key).unwrap();
            assert_eq!(parts.zones, zones, "{key}");
            // only the lifting surfaces themselves have ribs and spar lines
            let surface = surface_parts(&mut project, key).is_some();
            assert_eq!(surface, !key.contains('/'), "{key}");
        }
        for key in ["", "fuselage", "wing/", "wing/none", "fuselage/none", "a/b"] {
            assert!(owner_parts(&mut project, key).is_none(), "{key}");
        }
        project.components.horizontal_tail = None;
        assert!(owner_parts(&mut project, "horizontal_tail").is_none());
    }

    /// The zones and steps of a derived segment are changed in its structure
    /// range, from which the segments are generated again, not in the copy
    /// of the segment.
    #[test]
    fn derived_segment_changes_its_range() {
        let base = legacy();
        let fuselage = base.components.fuselage.as_ref().unwrap();
        let segments: Vec<(String, usize)> = fuselage
            .segments
            .iter()
            .filter_map(|s| Some((s.name.clone(), s.derived.as_ref()?.range)))
            .collect();
        assert!(!segments.is_empty());
        // the ranges of the example have no steps of their own (longerons):
        // a step and a zone of the wing mark the changed place
        let step = base.components.wing.structure[0].clone();
        let zone = base.components.wing.layup_zones[0].clone();
        for (name, range) in segments {
            let (mut project, mut expected) = (base.clone(), base.clone());
            let fuselage = expected.components.fuselage.as_mut().unwrap();
            let source = &mut fuselage.structure.as_mut().unwrap().ranges[range];
            source.structure.push(step.clone());
            source.layup_zones.push(zone.clone());
            let parts = owner_parts(&mut project, &format!("fuselage/{name}")).unwrap();
            parts.structure.push(step.clone());
            parts.zones.push(zone.clone());
            assert!(project == expected, "{name}");
        }
    }
}
