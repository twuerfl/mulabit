//! Changes of the material data sets and environments
//! (`project::condition_edit`).

use mulabit_core::project::condition_edit::{
    add_data_set, add_environment, conditions, data_sets, edit_data_set, edit_environment,
    environment_path, materials_without, remove_data_set, remove_environment, set_value, values,
    zones, DataSetEdit, EnvironmentEdit, MaterialRef,
};
use mulabit_core::project::{self, MoistureState, Project, BASE_CONDITION};
use std::path::PathBuf;

const EXAMPLES: [&str; 4] = [
    "legacy/LEGACY_PROJECT.json",
    "varieze/VARIEZE_PROJECT.json",
    "vtail4/VTAIL4_PROJECT.json",
    "starship/STARSHIP_PROJECT.json",
];

fn example(file: &str) -> Project {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples")
        .join(file);
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

fn materials(p: &Project) -> Vec<MaterialRef> {
    let laminates = p.laminates.as_ref().unwrap();
    let plies = (0..laminates.ply_materials.len()).map(MaterialRef::Ply);
    let cores = (0..laminates.core_materials.len()).map(MaterialRef::Core);
    plies.chain(cores).collect()
}

/// Every number of every data set can be changed and set back, changes
/// nothing else, and an invalid one is reported at its own path.
#[test]
fn every_number_of_every_data_set() {
    for file in EXAMPLES {
        let original = example(file);
        assert!(project::validate(&original).is_empty(), "{file}");
        for material in materials(&original) {
            let sets = data_sets(&original, material).len();
            for set in std::iter::once(None).chain((0..sets).map(Some)) {
                let list = values(&original, material, set);
                assert!(!list.is_empty());
                for (k, (key, value)) in list.iter().enumerate() {
                    let context = format!("{file} {material:?} {set:?} {key}");
                    let Some(value) = value else { continue };
                    let mut p = original.clone();
                    assert!(
                        set_value(&mut p, material, set, key, value + 0.5),
                        "{context}"
                    );
                    let mut expected = list.clone();
                    expected[k].1 = Some(value + 0.5);
                    assert_eq!(values(&p, material, set), expected, "{context}");
                    assert!(set_value(&mut p, material, set, key, *value));
                    assert_eq!(p, original, "{context}");

                    assert!(set_value(&mut p, material, set, key, -1.0));
                    let path = format!("{}.{key}", material.path(set));
                    let errors = project::validate(&p);
                    assert!(
                        errors.iter().any(|e| e.path == path),
                        "{context}: {errors:?}"
                    );
                }
            }
        }
        let mut p = original.clone();
        let ply = MaterialRef::Ply(0);
        assert!(!set_value(&mut p, ply, None, "e1_mpa", f64::NAN));
        assert!(!set_value(&mut p, ply, None, "name", 1.0));
        assert!(!set_value(&mut p, ply, Some(99), "e1_mpa", 1.0));
        assert!(!set_value(
            &mut p,
            MaterialRef::Core(99),
            None,
            "e_in_plane_mpa",
            1.0
        ));
        assert_eq!(p, original);
    }
}

/// A new data set is a complete, valid copy of the base values that says so;
/// name, temperature, moisture and source can be changed.
#[test]
fn data_sets_are_added_changed_and_removed() {
    for file in EXAMPLES {
        let original = example(file);
        for material in materials(&original) {
            let mut p = original.clone();
            let count = data_sets(&p, material).len();
            let new = add_data_set(&mut p, material).unwrap();
            assert_eq!(new, count);
            assert!(project::validate(&p).is_empty(), "{file} {material:?}");
            assert_eq!(values(&p, material, Some(new)), values(&p, material, None));
            assert!(data_sets(&p, material)[new].source.contains("Kopie"));
            for edit in [
                DataSetEdit::Condition("cold_dry".into()),
                DataSetEdit::Temperature(-55.0),
                DataSetEdit::Moisture(MoistureState::Dry),
                DataSetEdit::Source("Prüfbericht".into()),
            ] {
                assert!(edit_data_set(&mut p, material, new, &edit), "{edit:?}");
            }
            let head = data_sets(&p, material)[new];
            assert_eq!((head.condition, head.temperature_c), ("cold_dry", -55.0));
            assert_eq!(
                (head.moisture, head.source),
                (MoistureState::Dry, "Prüfbericht")
            );
            // a second set of the same name: reported at its name
            let twin = add_data_set(&mut p, material).unwrap();
            edit_data_set(
                &mut p,
                material,
                twin,
                &DataSetEdit::Condition("cold_dry".into()),
            );
            let path = format!("{}.condition", material.path(Some(twin)));
            assert!(project::validate(&p).iter().any(|e| e.path == path));
            assert!(remove_data_set(&mut p, material, twin));
            assert!(remove_data_set(&mut p, material, new));
            assert!(!remove_data_set(&mut p, material, new));
            assert_eq!(p, original);
        }
    }
}

/// The environments follow a new name of a condition once no material has
/// the old one; until then the validation names the material without it.
#[test]
fn environments_follow_a_renamed_condition() {
    let mut p = example("legacy/LEGACY_PROJECT.json");
    let hot = p
        .environments
        .iter()
        .position(|e| e.condition == "hot_wet")
        .unwrap();
    let mut renamed = 0;
    for material in materials(&p) {
        let sets = data_sets(&p, material);
        let Some(set) = sets.iter().position(|s| s.condition == "hot_wet") else {
            continue;
        };
        assert_eq!(p.environments[hot].condition, "hot_wet");
        edit_data_set(
            &mut p,
            material,
            set,
            &DataSetEdit::Condition("80C_wet".into()),
        );
        renamed += 1;
    }
    assert!(renamed > 1);
    assert_eq!(p.environments[hot].condition, "80C_wet");
    assert!(project::validate(&p).is_empty());
}

#[test]
fn environments_are_added_changed_and_removed() {
    let original = example("legacy/LEGACY_PROJECT.json");
    let mut p = original.clone();
    assert_eq!(conditions(&p)[0], BASE_CONDITION);
    let new = add_environment(&mut p);
    assert_eq!(new, original.environments.len());
    assert!(project::validate(&p).is_empty());
    let all = zones(&p);
    let (component, zone) = all.iter().find(|z| z.0 == "wing").cloned().unwrap();
    assert!(all.iter().any(|z| z.0 == "fuselage"));
    let own = |condition: &str| EnvironmentEdit::AddZone {
        component: component.clone(),
        zone: zone.clone(),
        condition: condition.into(),
    };
    for edit in [
        EnvironmentEdit::Name("Landung heiß".into()),
        EnvironmentEdit::Condition(BASE_CONDITION.into()),
        EnvironmentEdit::LoadCases(vec!["23.473".into()]),
        own("hot_wet"),
    ] {
        assert!(edit_environment(&mut p, new, &edit), "{edit:?}");
        assert!(project::validate(&p).is_empty(), "{edit:?}");
    }
    assert_eq!(p.environments[new].load_cases, Some(vec!["23.473".into()]));

    // the same zone twice, an unknown condition: reported there
    let path = environment_path(new);
    edit_environment(&mut p, new, &own("hot_wet"));
    let errors = project::validate(&p);
    assert!(errors.iter().any(|e| e.path == format!("{path}.zones[1]")));
    assert!(edit_environment(
        &mut p,
        new,
        &EnvironmentEdit::RemoveZone { index: 1 }
    ));
    let unknown = EnvironmentEdit::ZoneCondition {
        index: 0,
        condition: "cold".into(),
    };
    assert!(edit_environment(&mut p, new, &unknown));
    assert!(!materials_without(&p, "cold").is_empty());
    assert!(project::validate(&p).iter().any(|e| e.path == path));

    let missing = EnvironmentEdit::RemoveZone { index: 5 };
    assert!(!edit_environment(&mut p, new, &missing));
    assert!(!edit_environment(&mut p, 99, &missing));
    assert!(edit_environment(
        &mut p,
        new,
        &EnvironmentEdit::LoadCases(Vec::new())
    ));
    assert_eq!(p.environments[new].load_cases, None);
    assert!(remove_environment(&mut p, new) && !remove_environment(&mut p, new));
    assert_eq!(p, original);
}

/// Every zone offered for an environment is one the validation knows.
#[test]
fn every_offered_zone_is_accepted() {
    for file in EXAMPLES {
        let original = example(file);
        let all = zones(&original);
        assert!(all.len() > 3, "{file}");
        for (component, zone) in all {
            let mut p = original.clone();
            let new = add_environment(&mut p);
            let context = format!("{file} {component} {zone}");
            let edit = EnvironmentEdit::AddZone {
                component,
                zone,
                condition: BASE_CONDITION.into(),
            };
            assert!(edit_environment(&mut p, new, &edit), "{context}");
            let errors = project::validate(&p);
            assert!(errors.is_empty(), "{context}: {errors:?}");
        }
    }
}
