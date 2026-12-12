//! JSON output (`mulabit_core::output::json`): the committed schema
//! `docs/schema/mulabit-output.schema.json` equals the generated one, the
//! documents of the example decks and the test fixtures validate against
//! it (RF and MoS configuration), the numbers round-trip to the
//! [`Results`], and the output is deterministic.
//!
//! Regenerate the schema file after an intended change of the output types:
//! `MULABIT_UPDATE_SCHEMA=1 cargo test --release -p mulabit-core --test json_output`.

mod common;

use mulabit_core::aero::cards::{run_bytes, Results, RunOptions};
use mulabit_core::output::json;
use mulabit_core::params::Params;
use mulabit_core::strength::MarginKind;
use serde_json::Value;
use std::path::{Path, PathBuf};

/// Relative tolerance of a number after the JSON text round trip [-]:
/// shortest representation, so the parser may at most differ in the last
/// bit (measured: exact). Chosen by the port.
const ROUND_TRIP_REL_TOL: f64 = f64::EPSILON;

fn workspace() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn schema_path() -> PathBuf {
    workspace().join("docs/schema/mulabit-output.schema.json")
}

fn example(name: &str) -> PathBuf {
    workspace().join("examples/legacy").join(name)
}

/// All decks of the examples and the core fixtures.
fn decks() -> Vec<PathBuf> {
    let mut decks = Vec::new();
    for dir in [
        workspace().join("examples/legacy"),
        workspace().join("crates/core/tests/fixtures"),
    ] {
        let mut entries: Vec<PathBuf> = std::fs::read_dir(&dir)
            .unwrap()
            .map(|entry| entry.unwrap().path())
            .filter(|path| {
                path.extension()
                    .is_some_and(|ext| ext.eq_ignore_ascii_case("dat"))
            })
            .collect();
        entries.sort();
        decks.extend(entries);
    }
    decks
}

fn options(margin: MarginKind) -> RunOptions {
    let mut params = Params::default();
    params.strength.margin = margin;
    RunOptions {
        params,
        ..Default::default()
    }
}

/// Run a deck; results and the JSON document as text.
fn run_json(path: &Path, options: &RunOptions) -> (Results, String) {
    let data = std::fs::read(path).unwrap();
    let results = run_bytes(data.clone(), options);
    let file = path.file_name().unwrap().to_string_lossy().into_owned();
    let context = json::RunContext {
        file: &file,
        data: &data,
        params: &options.params,
    };
    let text = json::to_string(&json::build(&results, &context));
    (results, text)
}

/// `actual` equals `expected` within [`ROUND_TRIP_REL_TOL`]; an expected
/// None (not evaluated) must be JSON null.
fn assert_close(actual: &Value, expected: impl Into<Option<f64>>, what: &str) {
    let Some(expected) = expected.into() else {
        assert!(actual.is_null(), "{what}: json {actual} != results None");
        return;
    };
    let actual = actual
        .as_f64()
        .unwrap_or_else(|| panic!("{what}: not a number"));
    let tolerance = ROUND_TRIP_REL_TOL * expected.abs().max(f64::MIN_POSITIVE);
    assert!(
        (actual - expected).abs() <= tolerance,
        "{what}: json {actual} != results {expected}"
    );
}

#[test]
fn committed_schema_is_current() {
    let generated = json::schema();
    if std::env::var_os("MULABIT_UPDATE_SCHEMA").is_some() {
        std::fs::write(schema_path(), &generated).unwrap();
    }
    let committed = std::fs::read_to_string(schema_path()).unwrap();
    assert!(
        committed == generated,
        "docs/schema/mulabit-output.schema.json is out of date; regenerate with \
         MULABIT_UPDATE_SCHEMA=1 cargo test --release -p mulabit-core --test json_output"
    );
    let schema: Value = serde_json::from_str(&committed).unwrap();
    assert_eq!(
        schema["$schema"],
        "https://json-schema.org/draft/2020-12/schema"
    );
    assert!(schema["description"]
        .as_str()
        .unwrap()
        .contains("LIMIT loads"));
}

#[test]
fn documents_validate_against_the_schema() {
    let schema: Value = serde_json::from_str(&json::schema()).unwrap();
    let validator = jsonschema::validator_for(&schema).expect("schema is valid");
    let mut checked = 0;
    for deck in decks() {
        for margin in [MarginKind::Rf, MarginKind::Mos] {
            let (_, text) = run_json(&deck, &options(margin));
            let document: Value = serde_json::from_str(&text).unwrap();
            let errors: Vec<String> = validator
                .iter_errors(&document)
                .take(5)
                .map(|error| format!("{} at {}", error, error.instance_path()))
                .collect();
            assert!(
                errors.is_empty(),
                "{} ({margin:?}): {errors:#?}",
                deck.display()
            );
            checked += 1;
        }
    }
    // examples only (public export): 4 decks x 2 margins
    let minimum = if common::fixtures::proprietary_available() {
        20
    } else {
        8
    };
    assert!(checked >= minimum, "only {checked} documents checked");

    // the schema rejects a missing block and a station with both margins
    let (_, text) = run_json(&example("LEGACY.DAT"), &options(MarginKind::Rf));
    let document: Value = serde_json::from_str(&text).unwrap();
    let mut without_strength = document.clone();
    without_strength.as_object_mut().unwrap().remove("strength");
    assert!(!validator.is_valid(&without_strength));
    let mut both_margins = document;
    both_margins["strength"]["stations"][0]["mos"] = Value::from(0.5);
    assert!(!validator.is_valid(&both_margins));
}

#[test]
fn legacy_round_trips_to_the_results() {
    let (results, text) = run_json(&example("LEGACY.DAT"), &options(MarginKind::Rf));
    let document: Value = serde_json::from_str(&text).unwrap();
    assert_eq!(document["schema_version"], json::SCHEMA_VERSION);
    assert_eq!(document["load_basis"], "limit");
    assert_eq!(document["diagnostics"].as_array().unwrap().len(), 0);

    // every load case: number, kind, root loads
    let load_cases = document["load_cases"].as_array().unwrap();
    assert_eq!(load_cases.len(), results.load_cases.len());
    assert_eq!(load_cases[0]["kind"], "neutral_point");
    for (json_case, record) in load_cases.iter().zip(&results.load_cases) {
        assert_eq!(json_case["number"], record.number);
        assert_eq!(json_case["card_line"], record.result.line);
        let root = &json_case["stations"][0];
        let loads = &record.result.stations[0];
        assert_close(
            &root["bending_moment_n_m"],
            loads.bending_moment_n_m,
            "root MB",
        );
        assert_close(&root["shear_force_n"], loads.shear_force_n, "root Q");
        assert_close(
            &root["torsion_moment_n_m"],
            loads.torsion_moment_n_m,
            "root MD",
        );
    }
    let first_last = &load_cases[1];
    assert_eq!(first_last["kind"], "last");
    assert_eq!(first_last["title"], "A Manoever VA  +4.4");

    // largest root bending moment over the load cases
    let root_mb = |case: &Value| case["stations"][0]["bending_moment_n_m"].as_f64().unwrap();
    let max_json = load_cases.iter().map(root_mb).fold(f64::MIN, f64::max);
    let max_results = results
        .load_cases
        .iter()
        .map(|record| record.result.stations[0].bending_moment_n_m)
        .fold(f64::MIN, f64::max);
    assert_close(&Value::from(max_json), max_results, "max root MB");

    // strength: every station has rf and no mos; governing = minimum RF
    let strength = &document["strength"];
    assert_eq!(strength["margin_kind"], "rf");
    let stations = strength["stations"].as_array().unwrap();
    assert_eq!(stations.len(), results.margins.len());
    for (station, margin) in stations.iter().zip(&results.margins) {
        assert!(station.get("mos").is_none());
        assert_close(&station["rf"], margin.reserve_factor, "RF");
        assert_close(&station["utilization"], margin.utilization, "J");
        assert_eq!(station["section_index"], margin.section_index);
    }
    let governing = mulabit_core::strength::governing_station(&results.margins).unwrap();
    let min_rf = stations
        .iter()
        .filter_map(|station| station["rf"].as_f64())
        .fold(f64::MAX, f64::min);
    assert_close(
        &strength["governing"]["rf"],
        governing.reserve_factor,
        "min RF",
    );
    assert_close(
        &Value::from(min_rf),
        governing.reserve_factor,
        "min RF over stations",
    );

    // sections: stiffness and utilization of the root station
    let section = &document["sections"][0];
    let solution = results.sections[0].result.as_ref().unwrap();
    assert_eq!(section["computed"], true);
    assert_close(
        &section["solution"]["axial_stiffness_n"],
        solution.props.axial_stiffness_n,
        "EA",
    );
    assert_close(
        &section["solution"]["max_utilization"],
        solution.stress.max_utilization,
        "section J",
    );
    assert_eq!(
        section["solution"]["segments"].as_array().unwrap().len(),
        solution.stress.segments.len()
    );

    // other blocks are present
    assert_eq!(
        document["lstb"].as_array().unwrap().len(),
        results.lstb.len()
    );
    assert_eq!(
        document["deflections"].as_array().unwrap().len(),
        results.deflections.len()
    );
    assert_eq!(
        document["summaries"].as_array().unwrap().len(),
        results.summaries.len()
    );
    assert_eq!(document["geometry"]["title"], "Legacy generisch");
}

#[test]
fn margin_of_safety_replaces_the_reserve_factor() {
    let (results, text) = run_json(&example("LEGACY.DAT"), &options(MarginKind::Mos));
    let document: Value = serde_json::from_str(&text).unwrap();
    assert_eq!(document["strength"]["margin_kind"], "mos");
    assert_eq!(document["input"]["parameters"]["margin_kind"], "mos");
    for (station, margin) in document["strength"]["stations"]
        .as_array()
        .unwrap()
        .iter()
        .zip(&results.margins)
    {
        assert!(station.get("rf").is_none());
        assert_close(
            &station["mos"],
            margin.reserve_factor.map(|rf| rf - 1.0),
            "MoS",
        );
    }
}

#[test]
fn infinite_margin_is_null() {
    let path = example("LEGACY.DAT");
    let data = std::fs::read(&path).unwrap();
    let options = options(MarginKind::Rf);
    let mut results = run_bytes(data.clone(), &options);
    let unloaded = &mut results.margins[0];
    unloaded.utilization = Some(0.0);
    unloaded.reserve_factor = Some(f64::INFINITY);
    unloaded.margin = Some(f64::INFINITY);
    let context = json::RunContext {
        file: "LEGACY.DAT",
        data: &data,
        params: &options.params,
    };
    let document: Value =
        serde_json::from_str(&json::to_string(&json::build(&results, &context))).unwrap();
    let station = &document["strength"]["stations"][0];
    assert!(station["rf"].is_null());
    assert!(station["governing_load_case"].is_null());
    assert_eq!(station["utilization"], 0.0);
}

/// A station without allowables is "not evaluated": utilization, margin and
/// `sufficient` are null (not 0 / infinite / true).
#[test]
fn not_evaluated_margin_is_null() {
    let path = example("LEGACY.DAT");
    let data = std::fs::read(&path).unwrap();
    let options = options(MarginKind::Rf);
    let mut results = run_bytes(data.clone(), &options);
    let not_evaluated = &mut results.margins[0];
    not_evaluated.utilization = None;
    not_evaluated.reserve_factor = None;
    not_evaluated.margin = None;
    let context = json::RunContext {
        file: "LEGACY.DAT",
        data: &data,
        params: &options.params,
    };
    let document: Value =
        serde_json::from_str(&json::to_string(&json::build(&results, &context))).unwrap();
    let station = &document["strength"]["stations"][0];
    for key in ["utilization", "rf", "sufficient", "governing_load_case"] {
        assert!(station[key].is_null(), "{key}: {}", station[key]);
    }
}

#[test]
fn fuselage_deck_maps_rula_and_rump() {
    let (results, text) = run_json(&example("LEGACY_RUMPF.DAT"), &options(MarginKind::Rf));
    let document: Value = serde_json::from_str(&text).unwrap();
    let fuselage = &document["fuselage"];
    assert_eq!(
        fuselage["load_cases"].as_array().unwrap().len(),
        results.rula_cards.len()
    );
    let stations = fuselage["stations"].as_array().unwrap();
    assert_eq!(stations.len(), results.rump_results.len());
    assert!(!stations.is_empty());
    for station in stations {
        for key in ["section_index_vertical", "section_index_horizontal"] {
            let index = station[key].as_u64().unwrap() as usize;
            assert_eq!(
                document["sections"][index]["card_line"],
                station["card_line"]
            );
        }
    }
    assert_eq!(document["strength"]["stations"][0]["axis"], "fuselage");
    assert_eq!(fuselage["section_loads"]["axis"], "fuselage");
}

#[test]
fn output_is_deterministic_with_stable_key_order() {
    let path = example("LEGACY_HLW.DAT");
    let (_, first) = run_json(&path, &options(MarginKind::Rf));
    let (_, second) = run_json(&path, &options(MarginKind::Rf));
    assert_eq!(first, second);
    // top-level keys in the documented order
    let keys: Vec<&str> = first
        .lines()
        .filter(|line| line.starts_with("  \"") && !line.starts_with("   "))
        .map(|line| line.trim_start().split('"').nth(1).unwrap())
        .collect();
    assert_eq!(
        keys,
        [
            "schema_version",
            "program",
            "input",
            "load_basis",
            "diagnostics",
            "geometry",
            "distributions",
            "load_cases",
            "regulation_envelopes",
            "lstb",
            "section_loads",
            "sections",
            "strength",
            "deflections",
            "summaries",
            "fuselage",
        ]
    );
}
