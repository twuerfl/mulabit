//! Aircraft project (`mulabit_core::project`, docs/PROJECT.md):
//!
//! * `examples/legacy/LEGACY_PROJECT_EXPLICIT.json` (the Legacy project
//!   with explicit load cases; `LEGACY_PROJECT.json` generates them, see
//!   tests/regulation_loads.rs) regenerates the four committed Legacy decks: the card content of every generated deck equals that of
//!   the committed deck, except for three documented differences that the
//!   single source of truth removes (see `documented_differences`);
//! * the computation of the generated decks equals that of the committed
//!   decks (identical for the fuselage, within the documented differences
//!   for wing and tail);
//! * derived quantities (MAC, tail arm, CG) and the consistency checks;
//! * schema files in sync, the example file in canonical form, error
//!   messages with field paths.
//!
//! Regenerate the schemas and the canonical example after an intended
//! change: `MULABIT_UPDATE_SCHEMA=1 cargo test --release -p mulabit-core --test project`.

use mulabit_core::aero::cards::{run_bytes, RunOptions};
use mulabit_core::consts::M_PER_IN;
use mulabit_core::input::json::{self as input_json, InputDocument, Step};
use mulabit_core::project::{self, checks::CheckSeverity, summary, Built, Project};
use mulabit_core::tolerance::{FLOAT_EXACT, ROUNDING_NOISE};
use std::path::PathBuf;

/// A derived Legacy dimension against the POH/drawing value it reproduces
/// [m]: the POH gives stations to 0.1 in (2.5 mm) and the project
/// planform is entered to the millimetre, so the chain (MAC, neutral
/// point, CG, VT centre of pressure) agrees to about 1 mm. Larger values
/// would hide a wrong formula (e.g. MAC of the wrong planform), smaller
/// ones fail on the input rounding.
const POH_DIMENSION_M: f64 = 1e-3;

/// The MAC leading edge against the POH [m]: it is derived from the POH
/// CG reference (FS 87.8 = 10 % MAC) minus 10 % of the derived MAC, so it
/// carries the rounding of both (2 x [`POH_DIMENSION_M`]).
const POH_LEMAC_M: f64 = 2e-3;

/// Wing area against the program formula value 7.6645 m^2 [m^2]:
/// reference computed by hand from the rounded planform (4 digits); 1e-3
/// m^2 is 0.013 %.
const REFERENCE_AREA_M2: f64 = 1e-3;

/// A value against its reference printed to the millimetre [m]: half a
/// unit of the last printed digit.
const MILLIMETRE_PRINT_M: f64 = 5e-4;

/// A margin (RF) against the value printed with 3 decimals [-]: one unit
/// of the last digit (printed value and rounding of the reference run).
const PRINTED_MARGIN: f64 = 1e-3;

/// Aircraft neutral point against the reference 45.3 % MAC of the
/// stability evaluation (LSTB) [% MAC]: the reference is printed to 0.1 %
/// and comes from the original program's wing-alone h_n with a fuselage
/// estimate; 0.5 % MAC is the accuracy of such an estimate. Larger values
/// would accept a wrong lever arm.
const NEUTRAL_POINT_MAC_PCT: f64 = 0.5;

/// Relative difference of root loads and utilizations between the
/// generated and the committed wing/tail decks [-]: the documented
/// differences (t_mL in the tail-corrected cases, VD 0.02 % in the tail
/// cases) change them by less than 0.1 %; 2e-3 leaves margin and still
/// catches any further difference in the generated cards.
const DOCUMENTED_DIFFERENCE_REL: f64 = 2e-3;

/// Smallest utilization used as the scale of the relative J comparison
/// [-]: stations with J ~ 0 are compared absolutely against 1e-3 x
/// [`DOCUMENTED_DIFFERENCE_REL`] instead of relative to noise.
const UTILIZATION_SCALE_FLOOR: f64 = 1e-3;

fn workspace() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn update() -> bool {
    std::env::var_os("MULABIT_UPDATE_SCHEMA").is_some()
}

/// The project with explicit load cases (the committed decks).
fn example_path() -> PathBuf {
    workspace().join("examples/legacy/LEGACY_PROJECT_EXPLICIT.json")
}

/// The project files kept in canonical form.
const PROJECT_FILES: [&str; 2] = ["LEGACY_PROJECT.json", "LEGACY_PROJECT_EXPLICIT.json"];

fn example() -> Project {
    project::from_json(&std::fs::read_to_string(example_path()).unwrap()).unwrap()
}

fn built() -> Built {
    project::build(&example(), "LEGACY_PROJECT.json").unwrap()
}

/// Typed content of a document (no comments, no formatting hints).
fn content(doc: &InputDocument) -> Vec<Step> {
    doc.steps.iter().map(Step::content).collect()
}

/// The committed deck as a document.
fn committed(deck: &str) -> InputDocument {
    let data = std::fs::read(workspace().join(format!("examples/legacy/{deck}.DAT"))).unwrap();
    input_json::from_dat(&data)
}

/// The differences between the committed decks and the project, applied to
/// the committed deck. Each one is a duplicate the project resolves:
/// * LEGACY: SCHI 3 was named "CFK-UD (Holmgurt)" in the wing deck and
///   "CFK-UD (Gurt)" in the others; the shared library has one name;
/// * LEGACY: LADA tail chord t_mL 0.479 m (trapezoid formula without the
///   elliptic tip) -> 0.478 m (MAC of the tail planform incl. the tip);
/// * LEGACY_HLW: VD 563.7 km/h (304.4 kt rounded) -> 563.8 km/h, the VD of
///   the wing deck (one VD for the aircraft).
fn documented_differences(deck: &str, doc: &mut InputDocument) -> usize {
    let mut changed = 0;
    for step in &mut doc.steps {
        match (deck, step) {
            ("LEGACY", Step::Material(m)) if m.name == "03 CFK-UD (Holmgurt)" => {
                m.name = "03 CFK-UD (Gurt)".into();
                changed += 1;
            }
            ("LEGACY", Step::MassCase(m)) => {
                let tail = m.tail.as_mut().unwrap();
                assert_eq!(tail.tail_chord_m, 0.479);
                tail.tail_chord_m = 0.478;
                changed += 1;
            }
            ("LEGACY_HLW", Step::LoadCase(c)) if c.speed_kmh == 563.7 => {
                c.speed_kmh = 563.8;
                changed += 1;
            }
            _ => {}
        }
    }
    changed
}

const DECKS: [&str; 4] = ["LEGACY", "LEGACY_HLW", "LEGACY_RUMPF", "LEGACY_RUMPF_VORN"];

/// A generated deck without the point loads of the sweep (docs/PROJECT.md
/// "Sweep in the lift distribution"), which belong to the project: the
/// committed decks are plain decks without them. The listed cases have no
/// other point loads.
fn without_sweep(document: &input_json::InputDocument) -> input_json::InputDocument {
    let mut document = document.clone();
    document.steps.retain(|s| !matches!(s, Step::PointLoad(_)));
    document
}

#[test]
fn project_regenerates_the_legacy_decks() {
    let built = built();
    let names: Vec<&str> = built.decks.iter().map(|d| d.deck_name.as_str()).collect();
    assert_eq!(names, DECKS);
    let expected_changes = [3, 6, 0, 0];
    for (deck, changes) in DECKS.iter().zip(expected_changes) {
        let generated = &without_sweep(
            &built
                .decks
                .iter()
                .find(|d| d.deck_name == *deck)
                .unwrap()
                .document,
        );
        let mut reference = committed(deck);
        assert_eq!(
            documented_differences(deck, &mut reference),
            changes,
            "{deck}"
        );
        let (a, b) = (content(&reference), content(generated));
        assert_eq!(a.len(), b.len(), "{deck}: number of cards");
        for (i, (x, y)) in a.iter().zip(&b).enumerate() {
            assert_eq!(x, y, "{deck}: card {i}");
        }
        // the generated deck is a normal deck: it reads back unchanged
        let data = input_json::to_dat(generated).unwrap();
        assert_eq!(
            content(&input_json::from_dat(&data)),
            b,
            "{deck}: read back"
        );
        let text = String::from_utf8_lossy(&data);
        assert!(
            text.contains("GENERATED from project LEGACY_PROJECT.json"),
            "{deck}"
        );
        assert!(text.contains("DO NOT EDIT"), "{deck}");
    }
}

/// Results of a deck: per load case root Q/MB/MD, per station J.
fn results(data: Vec<u8>) -> (Vec<[f64; 3]>, Vec<Option<f64>>) {
    let results = run_bytes(data, &RunOptions::default());
    let loads = results
        .load_cases
        .iter()
        .filter_map(|c| {
            c.result
                .stations
                .first()
                .map(|s| [s.shear_force_n, s.bending_moment_n_m, s.torsion_moment_n_m])
        })
        .collect();
    let utilization = results.margins.iter().map(|s| s.utilization).collect();
    (loads, utilization)
}

#[test]
fn generated_decks_compute_like_the_committed_decks() {
    let built = built();
    for deck in DECKS {
        let generated = &without_sweep(
            &built
                .decks
                .iter()
                .find(|d| d.deck_name == deck)
                .unwrap()
                .document,
        );
        let original =
            std::fs::read(workspace().join(format!("examples/legacy/{deck}.DAT"))).unwrap();
        let (loads_a, j_a) = results(original);
        let (loads_b, j_b) = results(input_json::to_dat(generated).unwrap());
        assert_eq!(loads_a.len(), loads_b.len(), "{deck}");
        assert_eq!(j_a.len(), j_b.len(), "{deck}");
        // fuselage: identical cards -> identical results; wing/tail: the
        // documented differences (t_mL in the tail-corrected cases, VD
        // 0.02 % in the tail cases) stay below these tolerances
        let (load_tol, j_tol) = match deck {
            "LEGACY_RUMPF" | "LEGACY_RUMPF_VORN" => (0.0, 0.0),
            _ => (DOCUMENTED_DIFFERENCE_REL, DOCUMENTED_DIFFERENCE_REL),
        };
        for (a, b) in loads_a.iter().zip(&loads_b) {
            for k in 0..3 {
                let scale = a[k].abs().max(1.0);
                assert!(
                    (a[k] - b[k]).abs() <= load_tol * scale,
                    "{deck}: {a:?} vs {b:?}"
                );
            }
        }
        for (a, b) in j_a.iter().zip(&j_b) {
            let (Some(a), Some(b)) = (a, b) else {
                assert_eq!(a, b, "{deck}: J evaluated on one side only");
                continue;
            };
            assert!(
                (a - b).abs() <= j_tol * a.abs().max(UTILIZATION_SCALE_FLOOR),
                "{deck}: J {a} vs {b}"
            );
        }
    }
}

#[test]
fn derived_quantities() {
    let built = built();
    let d = &built.derived;
    // wing: S by the program formula, MAC 40.16 in (POH) within 0.1 %
    assert!(
        (d.wing.area_m2 - 7.6645).abs() < REFERENCE_AREA_M2,
        "{}",
        d.wing.area_m2
    );
    assert!(
        (d.wing.mac_m - 40.16 * M_PER_IN).abs() < POH_DIMENSION_M,
        "{}",
        d.wing.mac_m
    );
    // LEMAC at FS 83.78 (POH: 10 % MAC = FS 87.8)
    assert!((d.wing.mac_leading_edge_x_m - 83.78 * M_PER_IN).abs() < POH_LEMAC_M);
    let tail = d.tail.unwrap();
    assert!((tail.neutral_point_x_m - 238.6 * M_PER_IN).abs() < POH_DIMENSION_M);
    assert!((tail.tail_arm_m - 3.613).abs() < MILLIMETRE_PRINT_M);
    assert!((tail.tail_height_m - 0.53).abs() < FLOAT_EXACT);
    assert!((tail.delta_alpha_h_deg - 3.52).abs() < FLOAT_EXACT);
    for case in &d.mass_cases {
        assert!((case.cg_mac_pct - 10.0).abs() < ROUNDING_NOISE);
        assert!((case.cg_x_m - 87.8 * M_PER_IN).abs() < POH_DIMENSION_M);
    }
    let vt = d.vertical_tail.unwrap();
    assert!((vt.center_of_pressure_x_m - 249.0 * M_PER_IN).abs() < POH_DIMENSION_M);
    // no warnings or errors for the example
    for diagnostic in &built.diagnostics {
        assert_eq!(diagnostic.severity, CheckSeverity::Info, "{diagnostic:?}");
    }
}

#[test]
fn consistency_checks_find_misplaced_components() {
    let mut project = example();
    let tail = project.components.horizontal_tail.as_mut().unwrap();
    tail.placement.root_leading_edge_x_m = 8.0; // behind the fuselage
    project.components.wing.placement.root_leading_edge_z_m = 1.5; // above the canopy
    project.mass_cases[0].cg = Some(project::CgPosition::MacPct(40.0));
    let built = project::build(&project, "test").unwrap();
    let errors: Vec<&str> = built
        .diagnostics
        .iter()
        .filter(|d| d.severity == CheckSeverity::Error)
        .map(|d| d.check.as_str())
        .collect();
    assert!(errors.contains(&"root_on_fuselage"), "{errors:?}");
    assert!(errors.contains(&"root_in_fuselage"), "{errors:?}");
    assert!(errors.contains(&"cg_in_limits"), "{errors:?}");
}

/// `load_point_on_fuselage`: an entered load position outside the fuselage
/// is a warning. A generated case carries the resultant of ground load and
/// inertia; its line of action is no load introduction and only an info.
#[test]
fn load_points_outside_the_fuselage() {
    let severities = |project: &Project| -> Vec<CheckSeverity> {
        project::build(project, "test")
            .unwrap()
            .diagnostics
            .iter()
            .filter(|d| d.check == "load_point_on_fuselage")
            .map(|d| d.severity)
            .collect()
    };
    let mut explicit = example();
    assert!(severities(&explicit).is_empty());
    explicit.load_cases.fuselage[0].vertical_force_at = project::ValueRef::Value(-5.0);
    assert!(severities(&explicit).contains(&CheckSeverity::Warning));

    // nose-gear case 23.499(c): an engine group of 280 kg nearly balances
    // the ground load, the resultant is small and acts far ahead of the nose
    let file = workspace().join("examples/legacy/LEGACY_PROJECT.json");
    let mut generated = project::from_json(&std::fs::read_to_string(file).unwrap()).unwrap();
    let items = &mut generated.mass_breakdown.as_mut().unwrap().items;
    let engine = items.iter_mut().find(|i| i.name == "engine_group").unwrap();
    engine.mass_kg = 280.0;
    let found = severities(&generated);
    assert!(!found.is_empty());
    assert!(found.iter().all(|s| *s == CheckSeverity::Info), "{found:?}");
}

#[test]
fn derived_values_follow_the_placement() {
    // one entered value moves every derived card value: the HT 0.1 m aft
    // lengthens L_H, moves the RULA load point and keeps everything else
    let mut project = example();
    project
        .components
        .horizontal_tail
        .as_mut()
        .unwrap()
        .placement
        .root_leading_edge_x_m += 0.1;
    let moved = project::build(&project, "test").unwrap();
    let base = built();
    let arm = |b: &Built| b.derived.tail.unwrap().tail_arm_m;
    assert!((arm(&moved) - arm(&base) - 0.1).abs() < ROUNDING_NOISE);
    let first_rula = |b: &Built| {
        b.decks[2]
            .document
            .steps
            .iter()
            .find_map(|s| match s {
                Step::FuselageLoadCase(c) => Some(c.vertical_force_x_m),
                _ => None,
            })
            .unwrap()
    };
    assert!((first_rula(&moved) - first_rula(&base) - 0.1).abs() < ROUNDING_NOISE);
}

#[test]
fn errors_name_the_field() {
    let text = std::fs::read_to_string(example_path()).unwrap();
    let mut value: serde_json::Value = serde_json::from_str(&text).unwrap();
    value["load_cases"]["wing"][0]["speed"] = "VX".into();
    let project = project::from_json(&value.to_string()).unwrap();
    let error = project::build(&project, "t").unwrap_err().to_string();
    assert!(
        error.contains("load_cases.wing[0].speed: unknown speed \"VX\""),
        "{error}"
    );

    let mut bad = value.clone();
    bad["mass_cases"][0]["mass_kg"] = "heavy".into();
    let error = project::from_json(&bad.to_string())
        .unwrap_err()
        .to_string();
    assert!(
        error.contains("mass_cases[0].mass_kg") && error.contains("[unit: kg]"),
        "{error}"
    );

    let mut bad = value.clone();
    bad["components"]["wing"]["structure"][0]["number"] = "x".into();
    let error = project::from_json(&bad.to_string())
        .unwrap_err()
        .to_string();
    assert!(
        error.contains("components.wing.structure[0].number"),
        "{error}"
    );

    let mut bad = value.clone();
    bad["components"]["wing"]["structure"][0] =
        serde_json::json!({"type": "mass_case", "total_mass_kg": 1.0, "non_lifting_mass_kg": 1.0});
    let error = project::from_json(&bad.to_string())
        .unwrap_err()
        .to_string();
    assert!(
        error.contains("step \"LADA\" is not allowed here"),
        "{error}"
    );

    let mut bad = value;
    bad["load_cases"]["fuselage"][0]["vertical_force_at"] = "tail_tip".into();
    let project = project::from_json(&bad.to_string()).unwrap();
    let error = project::build(&project, "t").unwrap_err().to_string();
    assert!(error.contains("unknown point \"tail_tip\""), "{error}");
}

#[test]
fn run_summary() {
    let built = built();
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    let run = summary::summarize(&built, &runs, "LEGACY_PROJECT.json");
    assert_eq!(run.components.len(), 4);
    for component in &run.components {
        let governing = component.governing.as_ref().unwrap();
        assert!(governing.sufficient, "{component:?}");
        assert!(governing.load_case_title.is_some(), "{component:?}");
        assert!(component.root_loads.is_some());
        assert_eq!(component.run_errors, 0, "{component:?}");
    }
    let wing = &run.components[0].governing.as_ref().unwrap();
    // 11 at the segment ends alone; between them case 3 is larger (2026-12-27)
    assert_eq!(wing.load_case, Some(3));
    // 1.354 before the place of the lift along the chord came from the
    // lattice (2026-12-19), 1.368 before the fuselage was in it; the neutral
    // point before the lattice: 45.3 % MAC
    let margin = wing.margin.unwrap();
    // 1.366 at the segment ends alone (2026-12-27)
    assert!((margin - 1.3499).abs() < PRINTED_MARGIN, "{margin}");
    let np = run.derived.aircraft_neutral_point_mac_pct.unwrap();
    // 48.3 before the fuselage was in the lattice: the higher wash factor
    // moves it aft, and the entered shift of 5 % MAC replaces the calculated
    assert!((np - 55.05).abs() < NEUTRAL_POINT_MAC_PCT, "{np}");
    // the document validates against the committed schema
    let schema: serde_json::Value =
        serde_json::from_str(&schema_file("mulabit-project-run")).unwrap();
    let validator = jsonschema::validator_for(&schema).unwrap();
    let value: serde_json::Value = serde_json::from_str(&summary::to_json(&run)).unwrap();
    let errors: Vec<String> = validator
        .iter_errors(&value)
        .map(|e| e.to_string())
        .collect();
    assert!(errors.is_empty(), "{errors:?}");
    let listing = summary::to_listing(&run);
    assert!(listing.contains("Smallest RF of the aircraft"), "{listing}");
    critical_margins_are_the_smallest_of_all_checks(&run);
    // explicit load cases: no generator block
    assert!(run.generated_load_cases.is_none());
    assert!(!listing.contains("Generated load cases"), "{listing}");
}

fn schema_file(name: &str) -> String {
    std::fs::read_to_string(workspace().join(format!("docs/schema/{name}.schema.json"))).unwrap()
}

#[test]
fn schemas_and_example_in_sync() {
    for (name, generated) in [
        ("mulabit-project", project::schema()),
        ("mulabit-project-run", summary::schema()),
        ("mulabit-project-optimization", project::optimizer::schema()),
    ] {
        let path = workspace().join(format!("docs/schema/{name}.schema.json"));
        if update() {
            std::fs::write(&path, &generated).unwrap();
        }
        assert!(
            std::fs::read_to_string(&path).unwrap_or_default() == generated,
            "docs/schema/{name}.schema.json is out of date; regenerate with \
             MULABIT_UPDATE_SCHEMA=1 cargo test --release -p mulabit-core --test project"
        );
    }
    let schema: serde_json::Value = serde_json::from_str(&schema_file("mulabit-project")).unwrap();
    let validator = jsonschema::validator_for(&schema).unwrap();
    for file in PROJECT_FILES {
        let path = workspace().join("examples/legacy").join(file);
        let project = project::from_json(&std::fs::read_to_string(&path).unwrap()).unwrap();
        let canonical = project::to_json(&project);
        if update() {
            std::fs::write(&path, &canonical).unwrap();
        }
        assert!(
            std::fs::read_to_string(&path).unwrap() == canonical,
            "examples/legacy/{file} is not in canonical form; regenerate with \
             MULABIT_UPDATE_SCHEMA=1 cargo test --release -p mulabit-core --test project"
        );
        // the example validates against the committed project schema
        let value: serde_json::Value = serde_json::from_str(&canonical).unwrap();
        assert!(validator.is_valid(&value), "{file}");
        assert!(project::is_project_json(&canonical));
    }
}

/// Per component the critical margin is the smallest one of the section
/// strength, the ply strength and the buckling results, with its check.
fn critical_margins_are_the_smallest_of_all_checks(run: &summary::ProjectRun) {
    assert_eq!(
        run.critical_margins.len(),
        run.components.len() + run.control_surfaces.len()
    );
    for c in &run.critical_margins {
        let zones = run
            .buckling
            .zones
            .iter()
            .filter(|z| z.component == c.component)
            .filter_map(|z| z.margin);
        let stability = zones.fold(f64::INFINITY, f64::min);
        let found = c.stability.as_ref().map_or(f64::INFINITY, |m| m.margin);
        assert_eq!(found, stability, "{}", c.component);
        let critical = c.critical.as_ref().unwrap();
        let strength = c.strength.as_ref().unwrap();
        assert_eq!(critical.margin, strength.margin.min(stability));
        assert_eq!(critical.check.is_stability(), stability < strength.margin);
        assert!(critical.load_case_title.is_some());
    }
}

/// Planform tables that cannot be computed are refused with the name of the
/// field: too few points, not from the root on, not rising, no chord.
#[test]
fn planform_tables_are_validated() {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/base_projects/varieze/VARIEZE_PROJECT.json"
    );
    let text = std::fs::read_to_string(path).unwrap();
    let good: serde_json::Value = serde_json::from_str(&text).unwrap();
    let errors = |change: &dyn Fn(&mut serde_json::Value)| {
        let mut value = good.clone();
        change(&mut value["components"]["wing"]["planform"]);
        let read = project::from_json(&value.to_string());
        read.err().map(|e| format!("{e:?}")).unwrap_or_default()
    };
    assert_eq!(errors(&|_| ()), "");
    let one_point = errors(&|p| p["chord"].as_array_mut().unwrap().truncate(1));
    assert!(one_point.contains("at least two points"), "{one_point}");
    let off_root = errors(&|p| p["leading_edge"][0]["y_m"] = 0.1.into());
    assert!(off_root.contains("must start at the root"), "{off_root}");
    let not_rising = errors(&|p| p["chord"][1]["y_m"] = 0.0.into());
    assert!(not_rising.contains("must rise"), "{not_rising}");
    let no_chord = errors(&|p| p["chord"][0]["chord_m"] = 0.0.into());
    assert!(no_chord.contains("chord[0].chord_m"), "{no_chord}");
}
