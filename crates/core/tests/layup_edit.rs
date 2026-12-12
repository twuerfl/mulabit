//! Changes of the stacks by hand (`project::layup_edit`).

use mulabit_core::project::layup_edit::{
    apply, distribution, other_uses, zone, zone_stack, StackEdit, StackUse,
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
    assert!(!apply(&mut p, "wing", "unknown", &StackEdit::OwnStack));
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
        assert!(uses.contains(&StackUse::Zone {
            component: "wing".into(),
            zone: "nose_skin".into()
        }));
        let mut shared = 0;
        for owner in layup::zone_owners(&p) {
            for z in owner.zones {
                let uses = other_uses(&p, &owner.key, &z.name);
                let mut changed = p.clone();
                assert!(apply(
                    &mut changed,
                    &owner.key,
                    &z.name,
                    &StackEdit::OwnStack
                ));
                assert!(other_uses(&changed, &owner.key, &z.name).is_empty());
                let new = &zone(&changed, &owner.key, &z.name).unwrap().stack;
                assert_ne!(*new, z.stack);
                for usage in &uses {
                    shared += 1;
                    if let StackUse::Zone {
                        component,
                        zone: name,
                    } = usage
                    {
                        assert_eq!(zone(&changed, component, name).unwrap().stack, z.stack);
                    }
                }
                let back = resolved(&reread(&changed));
                assert_eq!(zone(&back, &owner.key, &z.name).unwrap().stack, *new);
            }
        }
        assert!(shared > 0, "{file}: no shared stack");
    }
}
