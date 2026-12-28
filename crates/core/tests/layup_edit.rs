//! Changes of the stacks by hand (`project::layup_edit`).

use mulabit_core::project::definition_edit::{self, DefinitionKind, Place, Scope};
use mulabit_core::project::layup_edit::{
    apply, apply_in_scope, apply_to_stack, distribution, other_use_count, other_uses, zone,
    zone_stack, StackEdit,
};
use mulabit_core::project::{self, layup, Project};
use std::path::PathBuf;

fn example(file: &str) -> Project {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples")
        .join(file);
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

fn resolved(project: &Project) -> Project {
    project::build(project, "test.json")
        .unwrap()
        .input_project()
        .clone()
}

/// The project as its file would bring it back.
fn reread(project: &Project) -> Project {
    project::from_json(&project::to_json(project)).unwrap()
}

#[test]
fn every_change_of_a_sandwich_skin() {
    let mut p = resolved(&example("legacy/LEGACY_PROJECT.json"));
    let layers = |p: &Project| zone_stack(p, "wing", "box_skin").unwrap().layers.clone();
    let original = layers(&p);
    let n = original.len();
    let core = original.iter().position(|l| l.core.is_some()).unwrap();
    let ply = original.iter().position(|l| l.count.is_some()).unwrap();
    let mut change = |edit: StackEdit| {
        assert!(apply(&mut p, "wing", "box_skin", &edit), "{edit:?}");
        layers(&p)
    };
    let now = change(StackEdit::Count {
        layer: ply,
        count: 7,
    });
    assert_eq!(now[ply].count, Some(7));
    let now = change(StackEdit::Angle {
        layer: ply,
        angle_deg: 30.0,
    });
    assert_eq!(now[ply].angle_deg, Some(30.0));
    let now = change(StackEdit::CoreThickness {
        layer: core,
        thickness_mm: 12.5,
    });
    assert_eq!(now[core].thickness_mm, Some(12.5));
    let now = change(StackEdit::Duplicate { layer: ply });
    assert_eq!((now.len(), &now[ply]), (n + 1, &now[ply + 1]));
    let now = change(StackEdit::Remove { layer: ply });
    assert_eq!(now.len(), n);
    let now = change(StackEdit::Move {
        layer: core,
        outward: true,
    });
    assert!(now[core - 1].core.is_some());

    // what does not exist changes nothing
    let before = p.clone();
    for edit in [
        StackEdit::Count {
            layer: 99,
            count: 1,
        },
        StackEdit::Count {
            layer: core - 1,
            count: 1,
        },
        StackEdit::Move {
            layer: 0,
            outward: true,
        },
        StackEdit::Move {
            layer: n - 1,
            outward: false,
        },
        StackEdit::Remove { layer: n },
        StackEdit::Material {
            layer: ply,
            name: "unknown".into(),
        },
        StackEdit::UseStack {
            name: "unknown".into(),
        },
        StackEdit::Distribution {
            number: 99,
            point: 0,
            thickness_mm: 1.0,
        },
    ] {
        assert!(!apply(&mut p, "wing", "box_skin", &edit), "{edit:?}");
        assert!(p == before, "{edit:?}");
    }
    let copy = StackEdit::Duplicate { layer: 0 };
    assert!(!apply(&mut p, "wing", "unknown", &copy));
    assert!(!apply_in_scope(
        &mut p,
        "wing",
        "unknown",
        &copy,
        Scope::OnlyHere
    ));
    assert!(p == before);
    assert_eq!(
        zone_stack(&reread(&p), "wing", "box_skin"),
        zone_stack(&p, "wing", "box_skin")
    );
}

#[test]
fn spar_cap_thickness_over_the_span() {
    let mut p = resolved(&example("legacy/LEGACY_PROJECT.json"));
    let stack = zone_stack(&p, "wing", "spar_cap").unwrap();
    let number = stack
        .layers
        .iter()
        .find_map(|l| l.thickness_distribution)
        .unwrap();
    let edit = StackEdit::Distribution {
        number,
        point: 0,
        thickness_mm: 9.75,
    };
    let before = distribution(&p, "wing", number).unwrap().to_vec();
    assert!(apply(&mut p, "wing", "spar_cap", &edit));
    let after = distribution(&p, "wing", number).unwrap();
    assert_eq!(after[0].value, 9.75);
    assert_eq!(after[1..], before[1..]);
}

/// A stack of its own leaves the other zones as they are; in the fuselage
/// the zones of derived segments follow their structure range, also after
/// saving.
#[test]
fn own_stack_of_one_zone() {
    for file in ["legacy/LEGACY_PROJECT.json", "vtail4/VTAIL4_PROJECT.json"] {
        let mut p = resolved(&example(file));
        // a stack shared by two zones
        let shared_stack = zone(&p, "wing", "box_skin").unwrap().stack.clone();
        let edit = StackEdit::UseStack { name: shared_stack };
        assert!(apply(&mut p, "wing", "nose_skin", &edit));
        let uses = other_uses(&p, "wing", "box_skin");
        assert!(uses.contains(&Place::Zone {
            component: "wing".into(),
            zone: "nose_skin".into()
        }));
        let mut shared = 0;
        for owner in layup::zone_owners(&p) {
            for z in owner.zones {
                let uses = other_uses(&p, &owner.key, &z.name);
                let mut changed = p.clone();
                assert!(apply_in_scope(
                    &mut changed,
                    &owner.key,
                    &z.name,
                    &StackEdit::Duplicate { layer: 0 },
                    Scope::OnlyHere
                ));
                assert!(other_uses(&changed, &owner.key, &z.name).is_empty());
                let new = &zone(&changed, &owner.key, &z.name).unwrap().stack;
                assert_eq!(*new == z.stack, uses.is_empty());
                for usage in &uses {
                    shared += 1;
                    let places =
                        definition_edit::used_by(&changed, DefinitionKind::Stack, &z.stack);
                    assert!(places.iter().any(|r| r.place == *usage), "{usage:?}");
                }
                let back = resolved(&reread(&changed));
                assert_eq!(zone(&back, &owner.key, &z.name).unwrap().stack, *new);
            }
        }
        assert!(shared > 0, "{file}: no shared stack");
    }
}

/// One more ply in the first ply group; None: the zone has no such group.
fn one_more_ply(p: &Project, component: &str, name: &str) -> Option<StackEdit> {
    let layers = &zone_stack(p, component, name)?.layers;
    let layer = layers.iter().position(|l| l.count.is_some())?;
    let count = layers[layer].count? + 1;
    Some(StackEdit::Count { layer, count })
}

/// The change of a shared stack for all its users or only for one zone. Only
/// here: every other reference and every other stack stays, and the project
/// from before is one step back.
#[test]
fn shared_stack_for_all_or_only_here() {
    for file in [
        "legacy/LEGACY_PROJECT.json",
        "vtail4/VTAIL4_PROJECT.json",
        "starship/STARSHIP_PROJECT.json",
    ] {
        let mut p = resolved(&example(file));
        // two zones of the wing share a stack
        let zones = p.components.wing.layup_zones.clone();
        let share = StackEdit::UseStack {
            name: zones[0].stack.clone(),
        };
        assert!(apply(&mut p, "wing", &zones[1].name, &share));
        let mut shared = 0;
        let keys: Vec<(String, String)> = layup::zone_owners(&p)
            .into_iter()
            .flat_map(|o| o.zones.iter().map(move |z| (o.key.clone(), z.name.clone())))
            .collect();
        for (component, name) in &keys {
            let context = format!("{file} {component} {name}");
            let Some(edit) = one_more_ply(&p, component, name) else {
                continue;
            };
            let old = zone_stack(&p, component, name).unwrap().clone();
            let uses = other_uses(&p, component, name);
            assert_eq!(other_use_count(&p, component, name, &edit), uses.len());

            let mut all = p.clone();
            assert!(apply_in_scope(&mut all, component, name, &edit, Scope::All));
            let mut plain = p.clone();
            assert!(apply(&mut plain, component, name, &edit));
            assert!(all == plain, "{context}");

            let mut here = p.clone();
            let only = Scope::OnlyHere;
            assert!(apply_in_scope(&mut here, component, name, &edit, only));
            let new = zone_stack(&here, component, name).unwrap();
            let changed = zone_stack(&all, component, name).unwrap();
            assert_eq!(new.layers, changed.layers, "{context}");
            let saved = reread(&here);
            let (saved, _) = project::fuselage_segments::resolved(&saved);
            assert!(*saved == here, "{context}");
            if uses.is_empty() {
                // nobody else uses it: no copy
                assert!(here == all, "{context}");
                continue;
            }
            shared += 1;
            assert_ne!(new.name, old.name);
            assert!(other_uses(&here, component, name).is_empty(), "{context}");
            let before = &p.laminates.as_ref().unwrap().stacks;
            let after = &here.laminates.as_ref().unwrap().stacks;
            assert_eq!(after[..before.len()], before[..], "{context}");
            assert_eq!(after.len(), before.len() + 1);
            // of all references only the one of this zone changed (and those
            // of the layers of the new stack came)
            let references = definition_edit::references(&here);
            let mut differing = 0;
            for r in definition_edit::references(&p) {
                let now = references.iter().find(|n| n.path == r.path).unwrap();
                differing += usize::from(now.name != r.name);
            }
            assert_eq!(differing, 1, "{context}");
            // the next change goes into the same copy
            let next = one_more_ply(&here, component, name).unwrap();
            assert_eq!(other_use_count(&here, component, name, &next), 0);
            assert!(apply_in_scope(&mut here, component, name, &next, only));
            assert_eq!(
                here.laminates.as_ref().unwrap().stacks.len(),
                before.len() + 1
            );
        }
        assert!(shared > 1, "{file}: no shared stack");
    }
}

#[test]
fn only_here_without_a_change_of_the_layers() {
    let mut p = resolved(&example("legacy/LEGACY_PROJECT.json"));
    let shared = zone(&p, "wing", "spar_cap").unwrap().stack.clone();
    let share = StackEdit::UseStack { name: shared };
    assert!(apply(&mut p, "wing", "nose_skin", &share));
    let before = p.clone();
    let here = |p: &mut Project, edit: &StackEdit| {
        apply_in_scope(p, "wing", "spar_cap", edit, Scope::OnlyHere)
    };
    assert_eq!(other_uses(&p, "wing", "spar_cap").len(), 1);
    // refused: no copy is left behind
    let unknown = StackEdit::Remove { layer: 99 };
    assert!(!here(&mut p, &unknown));
    // same value: no copy
    let layers = &zone_stack(&p, "wing", "spar_cap").unwrap().layers;
    let same = StackEdit::Fixed {
        layer: 0,
        fixed: layers[0].fixed,
    };
    let number = layers.iter().find_map(|l| l.thickness_distribution);
    assert!(here(&mut p, &same));
    assert!(p == before);
    // the thickness over the span belongs to the component, not to the stack
    let thicker = StackEdit::Distribution {
        number: number.unwrap(),
        point: 0,
        thickness_mm: 9.75,
    };
    assert_eq!(other_use_count(&p, "wing", "spar_cap", &thicker), 0);
    assert!(here(&mut p, &thicker));
    assert!(p.laminates == before.laminates);
}

/// While another error keeps the fuselage segments from being derived again,
/// the zone still gets its copy once and keeps it.
#[test]
fn only_here_in_an_invalid_project() {
    let mut p = resolved(&example("legacy/LEGACY_PROJECT.json"));
    let fuselage = p.components.fuselage.as_mut().unwrap();
    let range = fuselage.segments[0].derived.as_ref().unwrap().range;
    let component = format!("fuselage/{}", fuselage.segments[0].name);
    let ranges = &mut fuselage.structure.as_mut().unwrap().ranges;
    let zones = &ranges[range].layup_zones;
    let (name, other) = (zones[0].name.clone(), zones[1].name.clone());
    let share = StackEdit::UseStack {
        name: zones[0].stack.clone(),
    };
    ranges[range].x_end_m = ranges[range].x_start_m;
    assert!(!project::validate(&p).is_empty());
    assert!(apply(&mut p, &component, &other, &share));
    let stacks = p.laminates.as_ref().unwrap().stacks.len();
    let shared = zone_stack(&p, &component, &other).unwrap().clone();
    let plies = |p: &Project| {
        let layers = &zone_stack(p, &component, &name).unwrap().layers;
        layers.iter().filter_map(|l| l.count).sum::<u32>()
    };
    let before = plies(&p);
    for step in 1..=2 {
        let edit = one_more_ply(&p, &component, &name).unwrap();
        let scope = Scope::OnlyHere;
        assert!(apply_in_scope(&mut p, &component, &name, &edit, scope));
        assert_eq!(plies(&p), before + step);
    }
    assert_eq!(p.laminates.as_ref().unwrap().stacks.len(), stacks + 1);
    assert_eq!(zone_stack(&p, &component, &other), Some(&shared));
}

/// The stack of the window posts is in no zone.
#[test]
fn stack_without_a_zone() {
    let mut p = resolved(&example("vtail4/VTAIL4_PROJECT.json"));
    let posts = p.components.fuselage.as_ref().unwrap();
    let name = posts.window_posts.as_ref().unwrap().stack.clone();
    let before = p.clone();
    let layers = |p: &Project| {
        layup::stack(p.laminates.as_ref().unwrap(), &name)
            .unwrap()
            .layers
            .clone()
    };
    let copy = StackEdit::Duplicate { layer: 0 };
    assert!(apply_to_stack(&mut p, &name, &copy));
    assert_eq!(layers(&p).len(), layers(&before).len() + 1);
    assert!(apply_to_stack(
        &mut p,
        &name,
        &StackEdit::Remove { layer: 0 }
    ));
    assert!(p == before);
    for (stack, edit) in [
        ("unknown", copy),
        (name.as_str(), StackEdit::UseStack { name: name.clone() }),
        (name.as_str(), StackEdit::Remove { layer: 99 }),
    ] {
        assert!(!apply_to_stack(&mut p, stack, &edit), "{edit:?}");
        assert!(p == before);
    }
}
