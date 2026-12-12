//! Material and lay-up library (`mulabit_core::project::library`,
//! docs/PROJECT.md "Material library", library/README.md):
//!
//! * the public library `library/composites.json` is valid, in canonical
//!   form and matches the committed schema;
//! * every standard stack previews; stacks described as symmetric /
//!   balanced have B = 0 / A16 = A26 = 0;
//! * import into the Legacy project: dependencies, source tags, name
//!   clashes (rename / skip), repeated import, change detection;
//! * library input errors name the field.
//!
//! Regenerate the schema and the canonical library after an intended
//! change: `MULABIT_UPDATE_SCHEMA=1 cargo test --release -p mulabit-core --test library`.

use mulabit_core::project::library::{
    self, ClashPolicy, EntryKind, ImportAction, Library, LoadedLibrary,
};
use mulabit_core::project::{self, checks::CheckSeverity, Project};
use mulabit_core::tolerance::ROUNDING_NOISE;
use std::path::PathBuf;

fn workspace() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn update() -> bool {
    std::env::var_os("MULABIT_UPDATE_SCHEMA").is_some()
}

fn legacy() -> Project {
    let path = workspace().join("crates/core/tests/base_projects/legacy/LEGACY_PROJECT.json");
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

/// Coupling ratios below this count as zero [-]: summation rounding only.
const NOISE: f64 = 1e-9;

#[test]
fn shipped_library_is_valid_canonical_and_matches_the_schema() {
    let path = workspace().join("docs/schema/mulabit-library.schema.json");
    let generated = library::schema();
    if update() {
        std::fs::write(&path, &generated).unwrap();
    }
    assert!(
        std::fs::read_to_string(&path).unwrap_or_default() == generated,
        "docs/schema/mulabit-library.schema.json is out of date; regenerate with \
         MULABIT_UPDATE_SCHEMA=1 cargo test --release -p mulabit-core --test library"
    );
    let file = workspace().join("library").join(library::SHIPPED_FILE_NAME);
    let text = std::fs::read_to_string(&file).unwrap();
    let parsed = library::from_json(&text).unwrap_or_else(|e| panic!("{e}"));
    let canonical = library::to_json(&parsed);
    if update() {
        std::fs::write(&file, &canonical).unwrap();
    }
    assert!(
        std::fs::read_to_string(&file).unwrap() == canonical,
        "library/composites.json is not in canonical form; regenerate with \
         MULABIT_UPDATE_SCHEMA=1 cargo test --release -p mulabit-core --test library"
    );
    let schema: serde_json::Value = serde_json::from_str(&generated).unwrap();
    let value: serde_json::Value = serde_json::from_str(&canonical).unwrap();
    assert!(jsonschema::validator_for(&schema).unwrap().is_valid(&value));
    // the compiled-in copy is the file
    assert_eq!(library::shipped().library, parsed);
}

#[test]
fn shipped_library_content() {
    let shipped = library::shipped();
    let lib = &shipped.library;
    let l = &lib.laminates;
    // every entry names its source; every ply has a fibre
    for ply in &l.ply_materials {
        assert!(
            ply.source.as_deref().is_some_and(|s| !s.is_empty()),
            "{}",
            ply.name
        );
        assert!(lib.fibre(&ply.name).is_some());
    }
    for core in &l.core_materials {
        assert!(
            core.source.as_deref().is_some_and(|s| !s.is_empty()),
            "{}",
            core.name
        );
    }
    // every fibre class and zone kind occurs in one of the public
    // libraries (wood: library/wood.json, tests/wood.rs)
    let public = library::shipped_all();
    for fibre in library::Fibre::ALL {
        assert!(public.iter().any(|p| p
            .library
            .laminates
            .ply_materials
            .iter()
            .any(|m| p.library.fibre(&m.name) == Some(fibre))));
    }
    // every stack is a standard stack with a reasoned minimum
    assert_eq!(lib.standard_stacks.len(), l.stacks.len());
    for zone in library::ZoneKind::ALL {
        assert!(
            public
                .iter()
                .any(|p| p.library.standard_stacks.iter().any(|s| s.zone == zone)),
            "{zone:?}"
        );
    }
    for stack in &l.stacks {
        let standard = lib.standard(&stack.name).unwrap();
        assert!(!standard.minimum.as_ref().unwrap().reason.is_empty());
        let preview = library::stack_preview(l, stack).unwrap();
        assert!(preview.thickness_mm > 0.0 && preview.areal_mass_kg_per_m2 > 0.0);
        // the description states the symmetry
        let label = stack.label.as_deref().unwrap_or_default();
        if label.contains("unsymmetric") {
            assert!(preview.abd.coupling_ratio > NOISE, "{}", stack.name);
        } else {
            assert!(
                label.contains("symmetric"),
                "{}: state the symmetry",
                stack.name
            );
            assert!(preview.abd.coupling_ratio < NOISE, "{}", stack.name);
        }
        if label.contains("balanced") {
            assert!(preview.abd.shear_extension_ratio < NOISE, "{}", stack.name);
        }
    }
    // the D-nose sandwich: 4 x 0.26 mm glass + 8 mm foam
    let nose = lib.stack("d_nose_glass_sandwich").unwrap();
    let preview = library::stack_preview(l, nose).unwrap();
    assert!((preview.thickness_mm - 9.04).abs() < ROUNDING_NOISE);
    // 4 * 0.26 * 1.83 + 8 * 0.08 kg/m^2
    assert!((preview.areal_mass_kg_per_m2 - (4.0 * 0.26 * 1.83 + 0.64)).abs() < ROUNDING_NOISE);
}

fn loaded(lib: Library, file: &str) -> LoadedLibrary {
    LoadedLibrary {
        file_name: file.into(),
        path: None,
        library: lib,
    }
}

#[test]
fn import_copies_entries_with_their_dependencies() {
    let libraries = vec![library::shipped()];
    let mut project = legacy();
    let before = project.laminates.as_ref().unwrap().clone();
    let report = library::import(
        &mut project,
        &libraries,
        &["d_nose_glass_sandwich"],
        ClashPolicy::Rename,
    )
    .unwrap();
    // glass fabric, foam, stack (the minimum names the same ply)
    let kinds: Vec<(EntryKind, &str, ImportAction)> = report
        .entries
        .iter()
        .map(|e| (e.kind, e.library_name.as_str(), e.action))
        .collect();
    assert_eq!(
        kinds,
        vec![
            (EntryKind::Ply, "gf_fabric_7781_300", ImportAction::Added),
            (EntryKind::Core, "pvc_h80", ImportAction::Renamed),
            (
                EntryKind::Stack,
                "d_nose_glass_sandwich",
                ImportAction::Added
            ),
        ]
    );
    // the Legacy project has its own pvc_h80 (other values): renamed
    let laminates = project.laminates.as_ref().unwrap();
    let core = laminates
        .core_materials
        .iter()
        .find(|c| c.name == "pvc_h80_2")
        .unwrap();
    assert_eq!(
        core.source.as_deref(),
        Some("library:composites.json#pvc_h80")
    );
    let stack = project::layup::stack(laminates, "d_nose_glass_sandwich").unwrap();
    assert_eq!(stack.layers[1].core.as_deref(), Some("pvc_h80_2"));
    assert_eq!(
        stack.source.as_deref(),
        Some("library:composites.json#d_nose_glass_sandwich")
    );
    // the existing entries are untouched, the project stays valid
    assert_eq!(laminates.ply_materials[..3], before.ply_materials[..]);
    assert!(project::validate(&project).is_empty());
    // a second import changes nothing
    let again = library::import(
        &mut project,
        &libraries,
        &["d_nose_glass_sandwich"],
        ClashPolicy::Rename,
    )
    .unwrap();
    assert_eq!(again.changed(), 0);
    assert!(again
        .entries
        .iter()
        .all(|e| e.action == ImportAction::AlreadyPresent));
    // no change against the library
    assert!(library::changed_entries(&project, &libraries).is_empty());
}

#[test]
fn import_carries_the_data_sets_and_the_check_compares_them() {
    // synthetic set: the base values again
    let mut lib = library::shipped().library;
    let name = lib.laminates.ply_materials[0].name.clone();
    let ply = &mut lib.laminates.ply_materials[0];
    ply.conditions = vec![project::PlyCondition {
        condition: "hot_wet".into(),
        temperature_c: 70.0,
        moisture: project::MoistureState::Wet,
        source: "synthetic".into(),
        e1_mpa: ply.e1_mpa,
        e2_mpa: ply.e2_mpa,
        g12_mpa: ply.g12_mpa,
        nu12: ply.nu12,
        strength: ply.strength,
    }];
    let sets = ply.conditions.clone();
    let mut libraries = vec![loaded(lib, "own.json")];
    let mut project = legacy();
    library::import(&mut project, &libraries, &[&name], ClashPolicy::Rename).unwrap();
    let laminates = project.laminates.as_ref().unwrap();
    let copy = laminates.ply_materials.last().unwrap();
    assert_eq!(copy.conditions, sets);
    assert!(library::changed_entries(&project, &libraries).is_empty());
    libraries[0].library.laminates.ply_materials[0].conditions[0].g12_mpa *= 0.5;
    assert_eq!(library::changed_entries(&project, &libraries).len(), 1);
}

#[test]
fn name_clash_skip_uses_the_project_entry() {
    let libraries = vec![library::shipped()];
    let mut project = legacy();
    let report = library::import(
        &mut project,
        &libraries,
        &["composites.json#fuselage_glass_sandwich"],
        ClashPolicy::Skip,
    )
    .unwrap();
    let core = report
        .entries
        .iter()
        .find(|e| e.kind == EntryKind::Core)
        .unwrap();
    assert_eq!(core.action, ImportAction::SkippedExisting);
    let laminates = project.laminates.as_ref().unwrap();
    let stack = project::layup::stack(laminates, "fuselage_glass_sandwich").unwrap();
    assert_eq!(stack.layers[2].core.as_deref(), Some("pvc_h80"));
    // the stack refers to the project's core: reported as changed against
    // the library (its core is not the library core)
    let found = library::changed_entries(&project, &libraries);
    assert!(
        found.iter().any(|d| d.severity == CheckSeverity::Info
            && d.check == "library_entry"
            && d.message.contains("fuselage_glass_sandwich")),
        "{found:?}"
    );
    // unknown names change nothing
    let before = project.clone();
    assert!(library::import(&mut project, &libraries, &["nothing"], ClashPolicy::Rename).is_err());
    assert_eq!(project, before);
}

#[test]
fn changed_library_entries_are_reported() {
    let mut libraries = vec![library::shipped()];
    let mut project = legacy();
    library::import(
        &mut project,
        &libraries,
        &["spar_cap_carbon_ud"],
        ClashPolicy::Rename,
    )
    .unwrap();
    assert!(library::changed_entries(&project, &libraries).is_empty());
    // the library changes: the ply's modulus and the stack's ply count
    let lib = &mut libraries[0].library;
    lib.laminates
        .ply_materials
        .iter_mut()
        .find(|p| p.name == "cf_ud_t700_300")
        .unwrap()
        .e1_mpa = 140_000.0;
    let stack = lib
        .laminates
        .stacks
        .iter_mut()
        .find(|s| s.name == "spar_cap_carbon_ud")
        .unwrap();
    stack.layers[1].count = Some(10);
    let found = library::changed_entries(&project, &libraries);
    let messages: Vec<&str> = found.iter().map(|d| d.message.as_str()).collect();
    assert_eq!(found.len(), 2, "{messages:?}");
    assert!(messages[0].contains("cf_ud_t700_300") && messages[0].contains("geändert"));
    assert!(messages[1].contains("spar_cap_carbon_ud"));
    // an entry that disappeared
    libraries[0]
        .library
        .laminates
        .stacks
        .retain(|s| s.name != "spar_cap_carbon_ud");
    let found = library::changed_entries(&project, &libraries);
    assert!(found
        .iter()
        .any(|d| d.message.contains("nicht mehr in der Bibliothek")));
    // libraries that are not loaded are not checked
    assert!(library::changed_entries(&project, &[]).is_empty());
}

#[test]
fn user_library_names_must_be_unique_or_qualified() {
    let shipped = library::shipped();
    let user = loaded(shipped.library.clone(), "company.json");
    let libraries = vec![shipped, user];
    let error = library::resolve(&libraries, "pvc_h60").unwrap_err();
    assert!(error.contains("mehreren Bibliotheken"), "{error}");
    let (lib, kind, name) = library::resolve(&libraries, "company.json#pvc_h60").unwrap();
    assert_eq!(
        (lib.file_name.as_str(), kind, name.as_str()),
        ("company.json", EntryKind::Core, "pvc_h60")
    );
}

#[test]
fn library_errors_name_the_field() {
    let base = library::shipped().library;
    let invalid = |lib: &Library| {
        library::from_json(&library::to_json(lib))
            .unwrap_err()
            .to_string()
    };
    let mut lib = base.clone();
    lib.laminates.stacks[0].layers[0].count = None;
    lib.laminates.stacks[0].layers[0].thickness_distribution = Some(1);
    assert!(invalid(&lib).contains("laminates.stacks[0].layers[0].thickness_distribution"));
    let mut lib = base.clone();
    lib.ply_fibres.remove("ar_ud_kevlar49");
    assert!(invalid(&lib).contains("\"ar_ud_kevlar49\" has no fibre"));
    let mut lib = base.clone();
    lib.standard_stacks[0].minimum.as_mut().unwrap().reason = String::new();
    assert!(invalid(&lib).contains("standard_stacks[0].minimum.reason"));
    let mut lib = base.clone();
    lib.format = "mulabit-project".into();
    assert!(invalid(&lib).contains("format"));
    // unknown fields are schema errors
    let text = library::to_json(&base).replacen("\"name\"", "\"nmae\"", 1);
    assert!(library::from_json(&text).is_err());
}
