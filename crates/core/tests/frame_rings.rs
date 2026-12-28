//! Fuselage frames with a profile (docs/PROJECT.md "Frame profiles"): ring
//! mass in the mass breakdown and its consumers, bending stiffness against
//! Shanley's criterion, input rules, assignment. Expected values from the
//! geometry and the laminate data written out here.

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::project::checks::{CheckDiagnostic, CheckSeverity};
use mulabit_core::project::definition_edit::{self, DefinitionKind, Scope};
use mulabit_core::project::masses::{MassBreakdownReport, MassRow, MassRowKind};
use mulabit_core::project::profile_edit::{self, ProfileEdit};
use mulabit_core::project::{
    self, frame_rings, fuselage_mass, summary, CapProfile, CoreMaterial, Environment, PlyForm,
    ProfileShape, Project, SectionProfile, Stack,
};
use std::f64::consts::PI;
use std::path::PathBuf;

/// Name of the profile.
const RING: &str = "ring";
const WIDTH_M: f64 = 0.03;
const FLANGE_M: f64 = 0.02;
const CROWN_M: f64 = 0.025;
/// The stack of the profile: plies of the first material along the frame.
const PLIES: u32 = 8;

fn legacy() -> Project {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/base_projects/legacy/LEGACY_PROJECT.json");
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

/// A hat profile "ring" of plies along the frame alone.
fn add_profile(p: &mut Project) {
    let laminates = p.laminates.as_mut().unwrap();
    let ply = laminates.ply_materials[0].name.clone();
    let mut stack: Stack = laminates.stacks[0].clone();
    stack.name = "ring_plies".into();
    stack.layers.truncate(1);
    stack.layers[0] = serde_json::from_value(serde_json::json!({
        "ply": ply, "count": PLIES, "angle_deg": 0.0
    }))
    .unwrap();
    laminates.stacks.push(stack);
    laminates.profiles.push(SectionProfile {
        name: RING.into(),
        label: None,
        profile: CapProfile {
            shape: ProfileShape::Hat,
            flange_width_m: Some(FLANGE_M),
            crown_width_m: Some(CROWN_M),
            flange_stack: None,
            effective_wall_height_m: None,
            crippling_curve: None,
        },
        width_m: Some(WIDTH_M),
        stack: Some("ring_plies".into()),
        note: None,
    });
}

fn frame_index(p: &Project, name: &str) -> usize {
    let fuselage = p.components.fuselage.as_ref().unwrap();
    fuselage.frames.iter().position(|f| f.name == name).unwrap()
}

/// The Legacy with the profile on its frame "baggage".
fn with_ring() -> Project {
    let mut p = legacy();
    add_profile(&mut p);
    let index = frame_index(&p, "baggage");
    assert!(profile_edit::assign_frame(&mut p, index, Some(RING)));
    p
}

fn report(p: &Project) -> MassBreakdownReport {
    let built = project::build(p, "test.json").unwrap();
    built.derived.mass_breakdown.clone().unwrap()
}

fn ring_row(report: &MassBreakdownReport) -> Option<&MassRow> {
    let mut rows = report.cases[0].rows.iter();
    rows.find(|r| r.kind == MassRowKind::Frame)
}

fn close(a: f64, b: f64, relative: f64) {
    assert!((a - b).abs() <= relative * b.abs(), "{a} != {b}");
}

/// Ring mass of a circle by hand; the empty mass stays, the derived structure
/// gets smaller by the ring; the case CG is that of the rows.
#[test]
fn ring_mass_comes_out_of_the_structure() {
    let round = |mut p: Project| {
        const RADIUS_M: f64 = 0.5;
        let fuselage = p.components.fuselage.as_mut().unwrap();
        for point in &mut fuselage.half_width {
            point.half_width_m = RADIUS_M;
        }
        for point in &mut fuselage.height {
            (point.upper_m, point.lower_m) = (Some(RADIUS_M), Some(RADIUS_M));
        }
        p
    };
    let p = round(with_ring());
    let ply = &p.laminates.as_ref().unwrap().ply_materials[0];
    let areal = f64::from(PLIES) * ply.ply_thickness_mm * ply.density_g_per_cm3;
    let width = WIDTH_M + 2.0 * FLANGE_M + CROWN_M;
    let expected = areal * width * PI; // perimeter 2 pi 0.5 m
    let rings = frame_rings::rings(&p);
    assert_eq!(rings.len(), 1);
    close(rings[0].mass_kg, expected, 1e-12);

    let (without, with) = (report(&legacy()), report(&with_ring()));
    assert!(ring_row(&without).is_none());
    let ring = ring_row(&with).unwrap();
    assert_eq!(ring.name, "baggage_ring");
    assert_eq!(ring.cg_m.unwrap()[0], 3.581);
    assert!(ring.mass_kg > 0.1);
    close(
        with.fuselage_structure_kg + ring.mass_kg,
        without.fuselage_structure_kg,
        1e-12,
    );
    for (a, b) in with.cases.iter().zip(&without.cases) {
        close(a.empty_kg, b.empty_kg, 1e-12);
        close(a.total_kg, b.total_kg, 1e-12);
        assert!(a.sum_ok);
        let moment: f64 = a.rows.iter().map(|r| r.mass_kg * r.cg_m.unwrap()[0]).sum();
        close(a.cg_m.unwrap()[0], moment / a.total_kg, 1e-12);
    }
}

/// The line mass of the fuselage and the stick model carry the ring.
#[test]
fn ring_in_the_line_mass_and_the_stick_model() {
    let total = |p: &Project| {
        let built = project::build(p, "test.json").unwrap();
        let loading = fuselage_mass::Loading::Case(0);
        let mass = fuselage_mass::line_mass(&built.project, &built.derived, loading, false);
        let mass = mass.unwrap();
        let part = mass.parts.iter().find(|m| m.name == "baggage_ring");
        (mass.total_kg(), part.cloned())
    };
    let ((without, none), (with, part)) = (total(&legacy()), total(&with_ring()));
    assert!(none.is_none());
    close(with, without, 1e-12);
    let part = part.unwrap();
    assert_eq!(part.spread, fuselage_mass::MassSpread::Point);
    assert!(part.concentrated);

    let modes = |p: &Project| {
        let built = project::build(p, "test.json").unwrap();
        let runs = summary::run_decks(&built, &RunOptions::default());
        summary::summarize(&built, &runs, "test.json")
            .modes
            .unwrap()
    };
    let (with, without) = (modes(&with_ring()), modes(&legacy()));
    close(with.model_mass_kg, without.model_mass_kg, 1e-9);
    let is_ring = |m: &project::modes::StickMass| m.name.contains("Spant Gepäckraum");
    assert!(with.point_masses.iter().any(is_ring));
    assert!(!without.point_masses.iter().any(is_ring));
}

fn run_with(p: &Project) -> (project::Built, Vec<summary::DeckRun>, Vec<CheckDiagnostic>) {
    let built = project::build(p, "test.json").unwrap();
    let runs = summary::run_decks(&built, &RunOptions::default());
    let found = frame_rings::stiffness_checks(&built, &runs);
    (built, runs, found)
}

/// Bending stiffness of a hat of one modulus by hand, and the criterion with
/// the moments of the decks: below a warning, above an info.
#[test]
fn stiffness_against_shanley() {
    let p = with_ring();
    let laminates = p.laminates.as_ref().unwrap();
    let ply = &laminates.ply_materials[0];
    let t = f64::from(PLIES) * ply.ply_thickness_mm;
    let (b, h, c) = (WIDTH_M * 1e3, FLANGE_M * 1e3, CROWN_M * 1e3);
    // E of a strip of plies along the frame: 1/a11 of the laminate = E1
    let area = t * (b + 2.0 * h + c);
    let centre = t * (2.0 * h * 0.5 * h + c * h) / area;
    // the strips parallel to the skin bend as plates
    let plate = 1.0 / (1.0 - ply.nu12 * ply.nu12 * ply.e2_mpa / ply.e1_mpa);
    let second = t * (2.0 * h.powi(3) / 3.0 + c * h * h) + plate * (b + c) * t.powi(3) / 12.0;
    let expected = ply.e1_mpa * (second - area * centre * centre) * 1e-6;
    let definition = &laminates.profiles[0];
    let stiffness = frame_rings::bending_stiffness_n_m2(laminates, definition).unwrap();
    close(stiffness, expected, 1e-9);

    let (built, runs, found) = run_with(&p);
    assert_eq!(found.len(), 1, "one per frame with a profile");
    // the frame is a station of the decks: per case both moments there
    let mut limit_moment = 0.0_f64;
    for run in &runs {
        let fuselage = &run.output.fuselage;
        let moment = |number: usize| {
            let mut cases = fuselage.section_loads.load_cases.iter();
            let stations = &cases.find(|c| c.load_case == number).unwrap().stations;
            let mut stations = stations.iter();
            let station = stations.find(|s| (s.position_m - 3.581).abs() < 1e-6);
            station.map_or(0.0, |s| s.bending_moment_n_m)
        };
        for case in &fuselage.load_cases {
            let both = moment(case.load_case_vertical).hypot(moment(case.load_case_horizontal));
            limit_moment = limit_moment.max(both);
        }
    }
    assert!(limit_moment > 1000.0);
    let ring = &frame_rings::rings(&built.project)[0];
    let diameter = 2.0 * ring.half_axes_m[0].max(ring.half_axes_m[1]);
    let spacing = 0.5 * (6.053 - 2.985);
    let moment = limit_moment * p.strength.safety_factor;
    let required = moment * diameter * diameter / (16_000.0 * spacing);
    let message = &found[0].message;
    let guide = format!("nach Shanley {required:.1} N m²");
    assert!(message.contains(&guide), "{guide}: {message}");
    let is_below = found[0].severity == CheckSeverity::Warning;
    assert_eq!(is_below, stiffness < required);
    let mut soft = p.clone();
    // 1 mm legs, no crown to speak of
    for edit in [ProfileEdit::FlangeWidth(1e-3), ProfileEdit::Width(1e-3)] {
        assert!(profile_edit::set(&mut soft, RING, &edit));
    }
    let mut stiff = p.clone();
    assert!(profile_edit::set(
        &mut stiff,
        RING,
        &ProfileEdit::FlangeWidth(0.2)
    ));
    assert_eq!(run_with(&soft).2[0].severity, CheckSeverity::Warning);
    assert_eq!(run_with(&stiff).2[0].severity, CheckSeverity::Info);
    assert!(
        found[0].message.contains("L = 1.534 m"),
        "{}",
        found[0].message
    );
    assert!(found[0]
        .message
        .contains("für Sandwichschalen nicht belegt"));

    assert!(run_with(&legacy()).2.is_empty());
}

fn errors(p: &Project) -> Vec<String> {
    let errors = project::validate(p);
    errors.iter().map(ToString::to_string).collect()
}

#[test]
fn incomplete_profiles_are_errors_at_a_frame() {
    assert!(errors(&with_ring()).is_empty());
    let profile = |change: &dyn Fn(&mut SectionProfile)| {
        let mut p = with_ring();
        change(&mut p.laminates.as_mut().unwrap().profiles[0]);
        errors(&p)
    };
    for (found, text) in [
        (profile(&|s| s.width_m = None), "braucht für einen Spant"),
        (profile(&|s| s.stack = None), "braucht für einen Spant"),
        (profile(&|s| s.width_m = Some(0.0)), "größer als 0"),
        (
            profile(&|s| s.stack = Some("none".into())),
            "laminates.stacks",
        ),
        (profile(&|s| s.name = "other".into()), "laminates.profiles"),
    ] {
        assert!(found.iter().any(|e| e.contains(text)), "{text}: {found:?}");
    }
    // without a frame that uses it the profile needs neither
    let mut p = legacy();
    add_profile(&mut p);
    let definition = &mut p.laminates.as_mut().unwrap().profiles[0];
    (definition.width_m, definition.stack) = (None, None);
    assert!(errors(&p).is_empty());
    let index = frame_index(&p, "baggage");
    assert!(!profile_edit::assign_frame(&mut p, index, Some(RING)));
    assert!(profile_edit::frame_choices(&p).is_empty());
}

#[test]
fn profile_of_a_frame_by_hand() {
    let mut p = legacy();
    let (first, second) = (frame_index(&p, "baggage"), frame_index(&p, "fin_front"));
    let name = profile_edit::add_for_frame(&mut p, first, " hat ").unwrap();
    assert_eq!(name, "hat");
    assert!(errors(&p).is_empty());
    assert!(profile_edit::add_for_frame(&mut p, first, "again").is_none());
    let kind = DefinitionKind::SectionProfile;
    assert!(
        definition_edit::remove(&mut p, kind, "hat").is_err(),
        "in use"
    );
    assert!(profile_edit::assign_frame(&mut p, second, Some("hat")));
    assert_eq!(profile_edit::other_uses_of_frame(&p, first).len(), 1);

    let edit = ProfileEdit::Width(0.05);
    let before = p.clone();
    assert!(profile_edit::edit_frame(
        &mut p,
        first,
        &edit,
        Scope::OnlyHere
    ));
    let profile_of = |p: &Project, index: usize| {
        let frame = &p.components.fuselage.as_ref().unwrap().frames[index];
        let profiles = &p.laminates.as_ref().unwrap().profiles;
        let mut profiles = profiles.iter();
        let name = frame.profile_name.as_deref();
        profiles.find(|d| Some(d.name.as_str()) == name).cloned()
    };
    assert_eq!(profile_of(&p, first).unwrap().width_m, Some(0.05));
    assert_eq!(profile_of(&p, second), profile_of(&before, second));
    p = before;
    assert!(profile_edit::edit_frame(&mut p, first, &edit, Scope::All));
    assert_eq!(profile_of(&p, second).unwrap().width_m, Some(0.05));

    definition_edit::rename(&mut p, kind, "hat", "ring").unwrap();
    assert_eq!(profile_of(&p, first).unwrap().name, "ring");
    for index in [first, second] {
        assert!(profile_edit::assign_frame(&mut p, index, None));
    }
    assert!(definition_edit::remove(&mut p, kind, "ring").is_ok());
    let text = |p: &Project| project::to_json(p);
    assert_eq!(text(&p), text(&legacy()));
}

/// In an environment the stacks of the profile have the data of its condition.
#[test]
fn ring_with_environments() {
    let mut p = with_ring();
    let environment = |name: &str, condition: &str| -> Environment {
        serde_json::from_value(serde_json::json!({"name": name, "condition": condition})).unwrap()
    };
    let laminates = p.laminates.as_mut().unwrap();
    let factor = 0.5;
    for ply in &mut laminates.ply_materials {
        assert!(ply.form != PlyForm::SolidWood);
        let strength = serde_json::to_value(ply.strength).unwrap();
        ply.conditions = vec![serde_json::from_value(serde_json::json!({
            "condition": "hot_wet", "temperature_c": 70.0, "moisture": "wet", "source": "test",
            "e1_mpa": factor * ply.e1_mpa, "e2_mpa": factor * ply.e2_mpa,
            "g12_mpa": factor * ply.g12_mpa, "nu12": ply.nu12, "strength": strength
        }))
        .unwrap()];
    }
    let cores: &mut Vec<CoreMaterial> = &mut laminates.core_materials;
    for core in cores {
        let mut value = serde_json::to_value(&*core).unwrap();
        let keep = value.as_object_mut().unwrap();
        keep.retain(|k, _| k.ends_with("_mpa"));
        keep.insert("condition".into(), "hot_wet".into());
        keep.insert("temperature_c".into(), 70.0.into());
        keep.insert("moisture".into(), "wet".into());
        keep.insert("source".into(), "test".into());
        core.conditions = vec![serde_json::from_value(value).unwrap()];
    }
    let hot = environment("hot", "hot_wet");
    let at = project::environment::at_environment(&p, &hot, "environments[0]").unwrap();
    let stiffness = |p: &Project| {
        let laminates = p.laminates.as_ref().unwrap();
        frame_rings::bending_stiffness_n_m2(laminates, &laminates.profiles[0]).unwrap()
    };
    close(stiffness(&at), factor * stiffness(&p), 1e-9);
    assert!(errors(&at).is_empty());
    close(
        frame_rings::rings(&at)[0].mass_kg,
        frame_rings::rings(&p)[0].mass_kg,
        1e-12,
    );
}
