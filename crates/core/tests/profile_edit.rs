//! Named cap profiles: the same computation as with a profile entered at the
//! sill longeron, the input rules and the changes by hand
//! (`project::profile_edit`).

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::project::definition_edit::{self, used_by, DefinitionKind, Place, Scope};
use mulabit_core::project::profile_edit::{
    add_from_sill, assign, at_sill, edit_sill, first_use, flange_stack_choices, other_uses,
    own_profile_errors, set, ProfileEdit, NEW_FLANGE_WIDTH_M,
};
use mulabit_core::project::{
    self, environment, summary, CapProfile, Environment, FuselageCutout, MoistureState,
    PlyCondition, ProfileShape, Project, SillLongeron, ZoneCondition,
};
use std::path::PathBuf;

const KIND: DefinitionKind = DefinitionKind::SectionProfile;
const NAME: &str = "sill_angle";
/// Second sill zone of [`with_two_sill_zones`].
const SECOND_ZONE: &str = "second_sill";
/// Shell number of that zone, free in the example.
const SECOND_SHELL: i64 = 19;
/// Factor of the synthetic material sets on the moduli.
const SOFTENING: [(&str, f64); 2] = [("hot_wet", 0.7), ("hot_dry", 0.9)];

fn legacy() -> Project {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/base_projects/legacy/LEGACY_PROJECT.json");
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

/// The Legacy with its sill profile as a definition.
fn named_legacy() -> Project {
    let mut p = legacy();
    assert_eq!(add_from_sill(&mut p, 0, NAME).as_deref(), Some(NAME));
    p
}

/// Two openings with sill longerons that share the named profile; for the
/// edits, not to compute.
fn shared() -> Project {
    let mut p = named_legacy();
    let mut second = cutouts(&mut p)[0].clone();
    second.name = "second".into();
    cutouts(&mut p).push(second);
    p
}

fn cutouts(p: &mut Project) -> &mut Vec<FuselageCutout> {
    &mut p.components.fuselage.as_mut().unwrap().cutouts
}

fn sill_mut(p: &mut Project, cutout: usize) -> &mut SillLongeron {
    cutouts(p)[cutout].sill_longeron.as_mut().unwrap()
}

fn sill(p: &Project, cutout: usize) -> &SillLongeron {
    let cutouts = &p.components.fuselage.as_ref().unwrap().cutouts;
    cutouts[cutout].sill_longeron.as_ref().unwrap()
}

/// The profile that counts at a sill longeron.
fn effective(p: &Project, cutout: usize) -> CapProfile {
    p.sill_profile(sill(p, cutout)).unwrap().clone()
}

fn definition_mut(p: &mut Project) -> &mut CapProfile {
    &mut p.laminates.as_mut().unwrap().profiles[0].profile
}

fn errors(p: &Project) -> Vec<String> {
    let errors = project::validate(p);
    errors.iter().map(ToString::to_string).collect()
}

fn run(p: &Project) -> String {
    assert_eq!(errors(p), Vec::<String>::new());
    let built = project::build(p, "t").unwrap();
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    summary::to_json(&summary::summarize(&built, &runs, "t"))
}

/// Material sets for the environments, a flange stack of its own and a hat,
/// so that every field of the profile counts.
fn prepared() -> Project {
    let mut p = legacy();
    let laminates = p.laminates.as_mut().unwrap();
    for ply in &mut laminates.ply_materials {
        for (condition, factor) in SOFTENING {
            ply.conditions.push(PlyCondition {
                condition: condition.into(),
                temperature_c: 70.0,
                moisture: MoistureState::Wet,
                source: "synthetic".into(),
                e1_mpa: ply.e1_mpa * factor,
                e2_mpa: ply.e2_mpa * factor,
                g12_mpa: ply.g12_mpa * factor,
                nu12: ply.nu12,
                strength: ply.strength,
            });
        }
    }
    // the cores keep their values; a set of the same name is needed
    for core in &mut laminates.core_materials {
        for (condition, _) in SOFTENING {
            core.conditions.push(project::CoreCondition {
                condition: condition.into(),
                temperature_c: 70.0,
                moisture: MoistureState::Wet,
                source: "synthetic".into(),
                shear_modulus_xz_mpa: core.shear_modulus_xz_mpa,
                shear_modulus_yz_mpa: core.shear_modulus_yz_mpa,
                e_in_plane_mpa: core.e_in_plane_mpa,
                g_in_plane_mpa: core.g_in_plane_mpa,
                shear_strength_xz_mpa: core.shear_strength_xz_mpa,
                shear_strength_yz_mpa: core.shear_strength_yz_mpa,
                compressive_strength_mpa: core.compressive_strength_mpa,
                e_through_thickness_mpa: core.e_through_thickness_mpa,
            });
        }
    }
    let zone = sill(&p, 0).zone.clone();
    let structure = p.components.fuselage.as_ref().unwrap().structure.as_ref();
    let mut zones = structure
        .unwrap()
        .ranges
        .iter()
        .flat_map(|r| &r.layup_zones);
    let zone_stack = zones.find(|z| z.name == zone).unwrap().stack.clone();
    let flange = definition_edit::copy(&mut p, DefinitionKind::Stack, &zone_stack).unwrap();
    let stacks = &mut p.laminates.as_mut().unwrap().stacks;
    let count = stacks.last_mut().unwrap().layers[0].count.as_mut().unwrap();
    *count += 1;
    let profile = sill_mut(&mut p, 0).profile.as_mut().unwrap();
    profile.shape = ProfileShape::Hat;
    profile.crown_width_m = Some(0.03);
    profile.flange_stack = Some(flange);
    profile.effective_wall_height_m = Some(0.05);
    p
}

fn environment(name: &str, condition: &str) -> Environment {
    Environment {
        name: name.into(),
        condition: condition.into(),
        zones: Vec::new(),
        load_cases: None,
    }
}

// ---------------------------------------------------------------------
// the computation
// ---------------------------------------------------------------------

#[test]
fn named_and_own_profile_give_the_same_results() {
    let mut own = prepared();
    let flat = {
        let mut p = own.clone();
        sill_mut(&mut p, 0).profile = None;
        p
    };
    let mut named = own.clone();
    add_from_sill(&mut named, 0, NAME).unwrap();
    let expected = run(&own);
    assert!(run(&named) == expected);
    assert!(run(&flat) != expected, "the profile must matter");

    // with two environments
    let environments = vec![environment("RT", "rt_dry"), environment("HW", "hot_wet")];
    own.environments.clone_from(&environments);
    named.environments = environments;
    assert!(run(&named) == run(&own));
}

/// [`prepared`] with a second opening on a sill zone of its own, both with
/// the same profile.
fn with_two_sill_zones() -> Project {
    let mut p = prepared();
    let first = sill(&p, 0).zone.clone();
    let mut second = cutouts(&mut p)[0].clone();
    second.name = "second".into();
    second.sill_longeron.as_mut().unwrap().zone = SECOND_ZONE.into();
    cutouts(&mut p).push(second);
    let structure = &mut p.components.fuselage.as_mut().unwrap().structure;
    for range in &mut structure.as_mut().unwrap().ranges {
        let zone = range.layup_zones.iter().find(|z| z.name == first).cloned();
        if let Some(mut zone) = zone {
            zone.name = SECOND_ZONE.into();
            zone.shell = SECOND_SHELL;
            range.layup_zones.push(zone);
        }
    }
    p
}

/// One definition in zones of different condition: each sill longeron takes
/// the flange stack with the material values of its own zone.
#[test]
fn one_profile_in_zones_of_different_condition() {
    let own = resolved(&with_two_sill_zones());
    let mut named = own.clone();
    add_from_sill(&mut named, 0, NAME).unwrap();
    assert!(assign(&mut named, 1, Some(NAME)));
    let segments = &own.components.fuselage.as_ref().unwrap().segments;
    let hot = Environment {
        zones: segments
            .iter()
            .map(|s| ZoneCondition {
                component: format!("fuselage/{}", s.name),
                zone: SECOND_ZONE.into(),
                condition: "hot_dry".into(),
            })
            .collect(),
        ..environment("HW", "hot_wet")
    };
    let at = |p: &Project| environment::at_environment(p, &hot, "environments[0]").unwrap();
    let result = at(&named);
    assert!(result == at(&own));
    let modulus = |cutout: usize| {
        let laminates = result.laminates.as_ref().unwrap();
        let flange = effective(&result, cutout).flange_stack.unwrap();
        let stack = laminates.stacks.iter().find(|s| s.name == flange).unwrap();
        let ply = stack.layers[0].ply.as_ref().unwrap();
        let mut plies = laminates.ply_materials.iter();
        plies.find(|p| p.name == *ply).unwrap().e1_mpa
    };
    let ratio = modulus(0) / modulus(1);
    assert!((ratio - SOFTENING[0].1 / SOFTENING[1].1).abs() < 1e-12);
}

/// The project with derived fuselage segments.
fn resolved(p: &Project) -> Project {
    let (resolved, errors) = project::fuselage_segments::resolved(p);
    assert!(errors.is_empty(), "{errors:?}");
    resolved.into_owned()
}

// ---------------------------------------------------------------------
// the input rules
// ---------------------------------------------------------------------

#[test]
fn every_message_once() {
    type Change = fn(&mut Project);
    let of_profile = |key: &str| format!("laminates.profiles[0].profile.{key}: ");
    let at_sill = "components.fuselage.cutouts[0].sill_longeron.profile_name: ";
    let cases: Vec<(Change, String, &str)> = vec![
        (
            |p| {
                let profiles = &mut p.laminates.as_mut().unwrap().profiles;
                profiles.push(profiles[0].clone());
            },
            "laminates.profiles: ".into(),
            "used twice",
        ),
        (
            |p| {
                let profiles = &mut p.laminates.as_mut().unwrap().profiles;
                let mut unnamed = profiles[0].clone();
                unnamed.name = " ".into();
                profiles.push(unnamed);
            },
            "laminates.profiles[1].name: ".into(),
            "Name fehlt",
        ),
        (
            |p| definition_mut(p).flange_width_m = None,
            of_profile("flange_width_m"),
            "fehlt",
        ),
        (
            |p| definition_mut(p).flange_width_m = Some(0.0),
            of_profile("flange_width_m"),
            "größer als 0",
        ),
        (
            |p| definition_mut(p).crown_width_m = Some(-0.1),
            of_profile("crown_width_m"),
            "größer als 0",
        ),
        (
            |p| definition_mut(p).effective_wall_height_m = Some(-0.1),
            of_profile("effective_wall_height_m"),
            "nicht negativ",
        ),
        (
            |p| definition_mut(p).flange_stack = Some("unknown".into()),
            of_profile("flange_stack"),
            "„unknown“ nicht in laminates.stacks",
        ),
        (
            |p| definition_mut(p).crippling_curve = Some("unknown".into()),
            of_profile("crippling_curve"),
            "„unknown“ nicht in laminates.crippling_curves",
        ),
        (
            |p| sill_mut(p, 0).profile_name = Some("unknown".into()),
            at_sill.into(),
            "„unknown“ nicht in laminates.profiles",
        ),
        (
            |p| sill_mut(p, 0).profile = Some(definition_mut(p).clone()),
            at_sill.into(),
            "nur eines von beiden",
        ),
    ];
    assert_eq!(errors(&named_legacy()), Vec::<String>::new());
    for (change, path, message) in cases {
        let mut p = named_legacy();
        change(&mut p);
        let found = errors(&p);
        assert_eq!(found.len(), 1, "{found:?}");
        assert!(found[0].starts_with(&path), "{found:?}");
        assert!(found[0].contains(message), "{found:?}");
    }
}

/// The same values at the sill longeron itself load as before.
#[test]
fn own_profile_has_no_new_error() {
    let mut p = legacy();
    let profile = sill_mut(&mut p, 0).profile.as_mut().unwrap();
    profile.flange_width_m = None;
    profile.crown_width_m = Some(-0.1);
    profile.flange_stack = Some("unknown".into());
    profile.crippling_curve = Some("unknown".into());
    assert_eq!(errors(&p), Vec::<String>::new());
}

/// A flange stack with a thickness over the span leaves the profile out of
/// the section: reported for a named profile too.
#[test]
fn flange_stack_that_does_not_count_is_reported() {
    let mut p = named_legacy();
    let stacks = &p.laminates.as_ref().unwrap().stacks;
    let mut tapered = stacks[0].clone();
    tapered.name = "tapered".into();
    tapered.layers[0].count = None;
    tapered.layers[0].thickness_distribution = Some(1);
    p.laminates.as_mut().unwrap().stacks.push(tapered);
    let messages = |p: &Project| -> Vec<String> {
        assert_eq!(errors(p), Vec::<String>::new());
        let built = project::build(p, "t").unwrap();
        let found = built.diagnostics.iter();
        let found = found.filter(|d| d.check == "flange_stack");
        found.map(|d| d.message.clone()).collect()
    };
    assert!(messages(&p).is_empty());
    definition_mut(&mut p).flange_stack = Some("tapered".into());
    let found = messages(&p);
    assert_eq!(found.len(), 1);
    assert!(found[0].contains("flange_stack des Gurtprofils „sill_angle“"));
    assert!(found[0].contains("Dickenverteilung"));
}

// ---------------------------------------------------------------------
// the changes
// ---------------------------------------------------------------------

#[test]
fn own_values_become_a_definition_and_back() {
    let original = legacy();
    let mut p = named_legacy();
    assert_eq!(sill(&p, 0).profile, None);
    assert_eq!(effective(&p, 0), effective(&original, 0));
    let read = project::from_json(&project::to_json(&p)).unwrap();
    assert!(read == p);
    // a second definition from the same place is refused
    let before = p.clone();
    assert_eq!(add_from_sill(&mut p, 0, "other"), None);
    assert!(p == before);

    // written back, and without the definition the file is the old one
    assert!(assign(&mut p, 0, None));
    definition_edit::remove(&mut p, KIND, NAME).unwrap();
    assert_eq!(project::to_json(&p), project::to_json(&original));

    // a taken name gets a number, a missing one is refused
    let mut p = named_legacy();
    assert!(assign(&mut p, 0, None));
    assert_eq!(add_from_sill(&mut p, 0, "  "), None);
    let second = add_from_sill(&mut p, 0, &format!(" {NAME} "));
    assert_eq!(second, Some(format!("{NAME}_2")));

    // a flat cap becomes a rectangle
    let mut p = legacy();
    sill_mut(&mut p, 0).profile = None;
    add_from_sill(&mut p, 0, "flat").unwrap();
    assert_eq!(effective(&p, 0).shape, ProfileShape::Rectangle);
    assert_eq!(errors(&p), Vec::<String>::new());
}

#[test]
fn changes_that_are_refused() {
    let original = named_legacy();
    let width = ProfileEdit::FlangeWidth(0.03);
    let stack = ProfileEdit::FlangeStack(Some("unknown".into()));
    let curve = ProfileEdit::CripplingCurve(Some("unknown".into()));
    let mut p = original.clone();
    let none = usize::MAX;
    assert!(!assign(&mut p, 0, Some("unknown")));
    assert!(!assign(&mut p, none, Some(NAME)));
    assert!(!assign(&mut p, none, None));
    assert_eq!(add_from_sill(&mut p, none, "other"), None);
    assert!(!set(&mut p, "unknown", &width));
    assert!(!edit_sill(&mut p, none, &width, Scope::All));
    for edit in [&stack, &curve] {
        assert!(!set(&mut p, NAME, edit));
    }
    assert!(p == original);
    let shared = shared();
    let own = legacy();
    for original in [shared, own] {
        for scope in [Scope::All, Scope::OnlyHere] {
            for edit in [&stack, &curve] {
                let mut p = original.clone();
                assert!(!edit_sill(&mut p, 0, edit, scope));
                assert!(p == original);
            }
        }
    }
    // a broken name has no values to write back
    let mut p = original;
    sill_mut(&mut p, 0).profile_name = Some("unknown".into());
    let before = p.clone();
    assert!(!assign(&mut p, 0, None));
    assert!(p == before);
}

/// Values that load at the sill longeron but not in a definition: refused
/// with the reason, the project stays valid.
#[test]
fn faulty_own_profile_makes_no_definition() {
    type Change = fn(&mut CapProfile);
    let cases: [(Change, &str); 6] = [
        (|c| c.flange_width_m = None, "flange_width_m"),
        (|c| c.flange_width_m = Some(0.0), "flange_width_m"),
        (|c| c.crown_width_m = Some(-0.1), "crown_width_m"),
        (
            |c| c.effective_wall_height_m = Some(-0.1),
            "effective_wall_height_m",
        ),
        (|c| c.flange_stack = Some("unknown".into()), "flange_stack"),
        (
            |c| c.crippling_curve = Some("unknown".into()),
            "crippling_curve",
        ),
    ];
    assert!(own_profile_errors(&legacy(), 0).is_empty());
    for (change, key) in cases {
        let mut p = legacy();
        change(sill_mut(&mut p, 0).profile.as_mut().unwrap());
        assert_eq!(errors(&p), Vec::<String>::new());
        let before = p.clone();
        assert_eq!(add_from_sill(&mut p, 0, NAME), None, "{key}");
        assert!(p == before);
        let found = own_profile_errors(&p, 0);
        assert_eq!(found.len(), 1);
        let path = format!("components.fuselage.cutouts[0].sill_longeron.profile.{key}: ");
        assert!(found[0].to_string().starts_with(&path), "{}", found[0]);
    }
}

#[test]
fn sizes_out_of_range_are_refused() {
    let edits = [
        ProfileEdit::FlangeWidth(0.0),
        ProfileEdit::FlangeWidth(f64::NAN),
        ProfileEdit::CrownWidth(Some(0.0)),
        ProfileEdit::CrownWidth(Some(-0.01)),
        ProfileEdit::EffectiveWallHeight(Some(-0.01)),
    ];
    for original in [legacy(), named_legacy(), shared()] {
        for edit in &edits {
            for scope in [Scope::All, Scope::OnlyHere] {
                let mut p = original.clone();
                assert!(!edit_sill(&mut p, 0, edit, scope), "{edit:?}");
                assert!(p == original);
            }
        }
    }
    // a new shape repairs a flange without width
    let mut p = legacy();
    sill_mut(&mut p, 0).profile.as_mut().unwrap().flange_width_m = Some(0.0);
    let edit = ProfileEdit::Shape(ProfileShape::Hat);
    assert!(edit_sill(&mut p, 0, &edit, Scope::All));
    assert_eq!(effective(&p, 0).flange_width_m, Some(NEW_FLANGE_WIDTH_M));
}

#[test]
fn profile_at_a_sill_longeron_is_read() {
    let mut p = shared();
    assert_eq!(at_sill(&p, 1), Some(effective(&p, 1)));
    assert_eq!(first_use(&p, NAME), Some(0));
    assert!(assign(&mut p, 0, None));
    assert_eq!(first_use(&p, NAME), Some(1));
    assert_eq!(first_use(&p, "unknown"), None);
    sill_mut(&mut p, 0).profile = None;
    assert_eq!(at_sill(&p, 0).unwrap().shape, ProfileShape::Rectangle);
    sill_mut(&mut p, 1).profile_name = Some("unknown".into());
    assert_eq!(at_sill(&p, 1), None);
    cutouts(&mut p)[0].sill_longeron = None;
    assert_eq!(at_sill(&p, 0), None);
    let mut expected = flange_stack_choices(&p);
    let stacks = &mut p.laminates.as_mut().unwrap().stacks;
    assert_eq!(expected[0], stacks[0].name);
    stacks[0].layers[0].count = None;
    stacks[0].layers[0].thickness_distribution = Some(1);
    expected.remove(0);
    assert_eq!(flange_stack_choices(&p), expected);
}

#[test]
fn every_value_is_set() {
    let mut p = named_legacy();
    let stack = definition_edit::names(&p, DefinitionKind::Stack)[0].to_string();
    let curve = effective(&p, 0).crippling_curve.unwrap();
    let edits = [
        ProfileEdit::Shape(ProfileShape::Hat),
        ProfileEdit::FlangeWidth(0.021),
        ProfileEdit::CrownWidth(Some(0.032)),
        ProfileEdit::EffectiveWallHeight(Some(0.043)),
        ProfileEdit::FlangeStack(Some(stack.clone())),
        ProfileEdit::CripplingCurve(None),
        ProfileEdit::CripplingCurve(Some(curve.clone())),
    ];
    for edit in &edits {
        assert!(set(&mut p, NAME, edit));
    }
    let expected = CapProfile {
        shape: ProfileShape::Hat,
        flange_width_m: Some(0.021),
        crown_width_m: Some(0.032),
        flange_stack: Some(stack),
        effective_wall_height_m: Some(0.043),
        crippling_curve: Some(curve),
    };
    assert_eq!(effective(&p, 0), expected);
    assert_eq!(errors(&p), Vec::<String>::new());

    // a flat cap that becomes an angle has a flange
    let mut p = legacy();
    sill_mut(&mut p, 0).profile = None;
    let edit = ProfileEdit::Shape(ProfileShape::Angle);
    assert!(edit_sill(&mut p, 0, &edit, Scope::OnlyHere));
    assert_eq!(effective(&p, 0).flange_width_m, Some(NEW_FLANGE_WIDTH_M));
    assert!(p.laminates.as_ref().unwrap().profiles.is_empty());
}

#[test]
fn change_for_all_or_only_here() {
    let original = shared();
    let second = Place::Row {
        list: "components.fuselage.cutouts",
        name: "second".into(),
    };
    assert_eq!(other_uses(&original, 0), [second]);
    assert!(other_uses(&legacy(), 0).is_empty());
    let edit = ProfileEdit::FlangeWidth(0.031);
    let width = |p: &Project, cutout: usize| effective(p, cutout).flange_width_m.unwrap();
    let old = width(&original, 0);

    let mut p = original.clone();
    assert!(edit_sill(&mut p, 0, &edit, Scope::All));
    assert_eq!((width(&p, 0), width(&p, 1)), (0.031, 0.031));
    assert_eq!(definition_edit::names(&p, KIND), [NAME]);

    let mut p = original.clone();
    assert!(edit_sill(&mut p, 0, &edit, Scope::OnlyHere));
    assert_eq!((width(&p, 0), width(&p, 1)), (0.031, old));
    assert_eq!(sill(&p, 1), sill(&original, 1));
    let copy = format!("{NAME}_2");
    assert_eq!(definition_edit::names(&p, KIND), [NAME, copy.as_str()]);
    // the copy is used here alone: the next change needs no other one
    assert!(other_uses(&p, 0).is_empty());
    let next = ProfileEdit::FlangeWidth(0.032);
    assert!(edit_sill(&mut p, 0, &next, Scope::OnlyHere));
    assert_eq!((width(&p, 0), width(&p, 1)), (0.032, old));
    assert_eq!(definition_edit::names(&p, KIND).len(), 2);

    // the same value again: no copy
    let mut p = original.clone();
    let same = ProfileEdit::FlangeWidth(old);
    assert!(edit_sill(&mut p, 0, &same, Scope::OnlyHere));
    assert!(p == original);
}

#[test]
fn definition_in_use_stays_and_its_name_is_carried_along() {
    let mut p = shared();
    let uses = used_by(&p, KIND, NAME);
    assert_eq!(uses.len(), 2);
    let refused = definition_edit::remove(&mut p, KIND, NAME);
    assert_eq!(
        refused,
        Err(definition_edit::DefinitionError::InUse { uses })
    );
    definition_edit::rename(&mut p, KIND, NAME, "rail").unwrap();
    for cutout in 0..2 {
        assert_eq!(sill(&p, cutout).profile_name.as_deref(), Some("rail"));
    }
    // stack and crippling curve of a definition are uses as well
    let stack = definition_edit::names(&p, DefinitionKind::Stack)[0].to_string();
    let edit = ProfileEdit::FlangeStack(Some(stack.clone()));
    assert!(set(&mut p, "rail", &edit));
    let path = "laminates.profiles[0].profile.flange_stack";
    let uses = used_by(&p, DefinitionKind::Stack, &stack);
    assert!(uses.iter().any(|r| r.path == path));
    definition_edit::rename(&mut p, DefinitionKind::Stack, &stack, "flange").unwrap();
    assert_eq!(effective(&p, 1).flange_stack.as_deref(), Some("flange"));
}
