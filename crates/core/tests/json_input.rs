//! JSON input (`mulabit_core::input::json`): every deck of the CLI
//! regression list, the core fixtures and the examples converts to JSON
//! and back without changing the run:
//!
//! * dat -> JSON -> dat gives the identical deck text, and the run of the
//!   written deck gives the byte-identical listing (input echo included);
//! * without the `dat_lines` formatting hints (canonical card text) the
//!   listing is byte-identical up to the input echo (`1 DATA OF THIS RUN`,
//!   which prints the deck text itself);
//! * the converted documents validate against the committed schema
//!   `docs/schema/mulabit-input.schema.json`, which equals the generated one;
//! * the example JSON files are in sync with their `.DAT` decks;
//! * errors of JSON input name the offending field.
//!
//! Regenerate the schema and the example JSON files after an intended
//! change: `MULABIT_UPDATE_SCHEMA=1 cargo test --release -p mulabit-core --test json_input`.

mod common;

use mulabit_core::aero::cards::{run_bytes, ECHO_HEADER};
use mulabit_core::input::json::{self, InputDocument, Step};
use serde_json::Value;
use std::path::{Path, PathBuf};

fn workspace() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn repo() -> PathBuf {
    workspace().join("..")
}

fn schema_path() -> PathBuf {
    workspace().join("docs/schema/mulabit-input.schema.json")
}

fn update() -> bool {
    std::env::var_os("MULABIT_UPDATE_SCHEMA").is_some()
}

/// Decks of the CLI regression list (repo-relative), the core fixtures and
/// the examples.
fn decks() -> Vec<PathBuf> {
    // the CLI regression list is proprietary: without it only the
    // examples (and whatever fixture decks exist) are converted
    let mut decks: Vec<PathBuf> = common::fixtures::fixture_list("e2e_inputs.txt")
        .iter()
        .filter_map(|line| line.split_whitespace().nth(1))
        .map(|rel| repo().join(rel))
        .collect();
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

fn listing(data: &[u8]) -> Vec<u8> {
    run_bytes(data.to_vec(), &Default::default()).listing
}

/// Listing up to the input echo.
fn listing_before_echo(listing: &[u8]) -> &[u8] {
    let end = listing
        .windows(ECHO_HEADER.len())
        .position(|w| w == ECHO_HEADER)
        .unwrap_or(listing.len());
    &listing[..end]
}

fn name(path: &Path) -> String {
    path.strip_prefix(repo())
        .unwrap_or(path)
        .to_string_lossy()
        .replace("mulabit/../", "")
}

/// Convert a deck via the JSON text.
fn via_json(data: &[u8]) -> InputDocument {
    let text = json::to_json(&json::from_dat(data));
    json::from_json(&text).unwrap_or_else(|e| panic!("converted document rejected:\n{e}"))
}

/// Strength report without the deck line numbers (the canonical deck has
/// other line numbers: continuation lines are joined).
fn without_line_numbers(report: &str) -> String {
    report
        .lines()
        .map(|line| {
            let mut words: Vec<&str> = line.split_whitespace().collect();
            if words.len() > 1 && words[0].chars().all(|c| c.is_ascii_digit()) {
                words.remove(0);
            }
            if let Some(k) = words.iter().position(|w| *w == "(line") {
                words.remove(k + 1);
            }
            words.join(" ")
        })
        .collect::<Vec<_>>()
        .join("\n")
}

fn committed_validator() -> jsonschema::Validator {
    let schema: Value =
        serde_json::from_str(&std::fs::read_to_string(schema_path()).unwrap()).unwrap();
    jsonschema::validator_for(&schema).expect("committed schema is valid")
}

#[test]
fn decks_round_trip() {
    let validator = committed_validator();
    let mut canonical_differences = Vec::new();
    for path in decks() {
        let data = std::fs::read(&path).unwrap();
        let doc = via_json(&data);
        let document: Value = serde_json::from_str(&json::to_json(&doc)).unwrap();
        let errors: Vec<String> = validator
            .iter_errors(&document)
            .take(5)
            .map(|e| format!("{} at {}", e, e.instance_path().as_str()))
            .collect();
        assert!(
            errors.is_empty(),
            "{}: schema errors {errors:?}",
            name(&path)
        );
        let written = json::to_dat(&doc).unwrap();
        let original = run_bytes(data.clone(), &Default::default());
        assert!(
            written == data,
            "{}: dat -> json -> dat changes the deck text",
            name(&path)
        );
        assert!(
            listing(&written) == original.listing,
            "{}: listing differs",
            name(&path)
        );
        let raw: Vec<String> = doc
            .steps
            .iter()
            .filter_map(|step| match step {
                Step::Raw(raw) => Some(format!(
                    "{} line(s): {}",
                    raw.lines.len(),
                    raw.reason.clone().unwrap_or_default()
                )),
                _ => None,
            })
            .collect();
        // canonical card text: same computation, same strength margins
        let mut canonical = doc.clone();
        json::strip_dat_lines(&mut canonical);
        let results = run_bytes(json::to_dat(&canonical).unwrap(), &Default::default());
        let strength = |r: &mulabit_core::aero::cards::Results| {
            without_line_numbers(&mulabit_core::strength::report(
                &r.sections,
                &Default::default(),
            ))
        };
        let same = listing_before_echo(&results.listing) == listing_before_echo(&original.listing)
            && strength(&results) == strength(&original);
        eprintln!(
            "{}: {} steps, {} raw {:?}, canonical {}",
            name(&path),
            doc.steps.len(),
            raw.len(),
            raw,
            if same { "identical" } else { "DIFFERS" }
        );
        if !same {
            canonical_differences.push(name(&path));
        }
    }
    assert!(
        canonical_differences.is_empty(),
        "canonical card text changes the listing: {canonical_differences:?}"
    );
}

#[test]
fn committed_schema_is_current() {
    let generated = json::schema();
    if update() {
        std::fs::write(schema_path(), &generated).unwrap();
    }
    let committed = std::fs::read_to_string(schema_path()).unwrap();
    assert!(
        committed == generated,
        "docs/schema/mulabit-input.schema.json is out of date; regenerate with \
         MULABIT_UPDATE_SCHEMA=1 cargo test --release -p mulabit-core --test json_input"
    );
    let schema: Value = serde_json::from_str(&committed).unwrap();
    assert_eq!(schema["$id"], json::SCHEMA_ID);
    assert_eq!(schema["title"], "MULABIT input");
}

/// The example JSON files are `mulabit convert` of their `.DAT` decks.
#[test]
fn examples_in_sync() {
    let dir = workspace().join("examples/legacy");
    for deck in ["LEGACY", "LEGACY_HLW", "LEGACY_RUMPF", "LEGACY_RUMPF_VORN"] {
        let data = std::fs::read(dir.join(format!("{deck}.DAT"))).unwrap();
        let generated = json::to_json(&json::from_dat(&data));
        let path = dir.join(format!("{deck}.json"));
        if update() {
            std::fs::write(&path, &generated).unwrap();
        }
        let committed = std::fs::read_to_string(&path).unwrap();
        assert!(
            committed == generated,
            "examples/legacy/{deck}.json is out of date; regenerate with \
             MULABIT_UPDATE_SCHEMA=1 cargo test --release -p mulabit-core --test json_input"
        );
        let doc = json::from_json(&committed).unwrap();
        assert_eq!(json::to_dat(&doc).unwrap(), data, "{deck}");
    }
}

fn legacy_document() -> Value {
    let data = std::fs::read(workspace().join("examples/legacy/LEGACY.DAT")).unwrap();
    serde_json::from_str(&json::to_json(&json::from_dat(&data))).unwrap()
}

/// Index of the first step of a type.
fn step_index(document: &Value, kind: &str) -> usize {
    document["steps"]
        .as_array()
        .unwrap()
        .iter()
        .position(|step| step["type"] == kind)
        .unwrap()
}

/// Error lines of an edited document.
fn errors_of(document: &Value) -> Vec<String> {
    match json::from_json(&document.to_string()) {
        Ok(_) => Vec::new(),
        Err(errors) => errors.0.iter().map(|e| e.to_string()).collect(),
    }
}

#[test]
fn errors_name_the_field() {
    let mut document = legacy_document();
    let case = step_index(&document, "load_case");
    document["steps"][case]["speed_kmh"] = "fast".into();
    document["steps"][0]["geometry"]["chord"][1]["chord_m"] = "0.7".into();
    document["steps"][1]["foo"] = 1.into();
    document["steps"][2]["type"] = "alpha_distrib".into();
    document["bar"] = true.into();
    let errors = errors_of(&document);
    let expected = [
        "(document): Additional properties are not allowed ('bar' was unexpected)".to_string(),
        "steps[0].geometry.chord[1].chord_m: \"0.7\" is not of type \"number\" [unit: m]".into(),
        "steps[1]: Additional properties are not allowed ('foo' was unexpected)".into(),
        format!("steps[{case}].speed_kmh: \"fast\" is not of type \"number\" [unit: km/h (equivalent air speed)]"),
    ];
    for line in &expected {
        assert!(errors.contains(line), "missing {line:?} in {errors:#?}");
    }
    assert!(
        errors
            .iter()
            .any(|e| e.starts_with("steps[2].type: unknown step type \"alpha_distrib\"")),
        "{errors:#?}"
    );
}

#[test]
fn errors_of_the_card_rules() {
    let mut document = legacy_document();
    let case = step_index(&document, "load_case");
    document["steps"][case]["title"] = "x".repeat(27).into();
    let end = document["steps"].as_array().unwrap().len() - 1;
    let fuselage = serde_json::json!({
        "type": "fuselage_load_case", "title": "tail", "vertical_force": 100.0,
        "horizontal_force": 0.0, "torsion_moment": 0.0, "vertical_force_x_m": 5.0
    });
    document["steps"]
        .as_array_mut()
        .unwrap()
        .insert(end, fuselage);
    let stability = step_index(&document, "longitudinal_stability");
    document["steps"][stability]["tail_aspect_ratio"] = Value::Null;
    let errors = errors_of(&document);
    for line in [
        format!("steps[{case}].title: longer than 26 characters"),
        format!("steps[{stability}].tail_aspect_ratio: required because 'tail_height_m' is given (values are positional)"),
        format!("steps[{end}].geometry: required on the first fuselage load case after a planform or wing_sections step"),
    ] {
        assert!(errors.contains(&line), "missing {line:?} in {errors:#?}");
    }
    let mut document = legacy_document();
    document["steps"]
        .as_array_mut()
        .unwrap()
        .push(serde_json::json!({"type": "multhopp"}));
    assert_eq!(
        errors_of(&document)[0],
        format!(
            "steps[{}]: the end step must be the last step (the program stops there)",
            end
        )
    );
}

/// A document written by hand (no `dat_lines`): planform, Multhopp, mass
/// case, one load case.
#[test]
fn hand_written_document_runs() {
    let text = r#"{
      "format": "mulabit-input",
      "schema_version": "1.0.0",
      "steps": [
        { "type": "planform", "comment": ["hand-written example"], "title": "WING",
          "geometry": { "chord": [ { "y_m": 0.0, "chord_m": 1.0 }, { "y_m": 5.0, "chord_m": 0.5 } ] } },
        { "type": "multhopp" },
        { "type": "mass_case", "total_mass_kg": 500.0, "non_lifting_mass_kg": 400.0,
          "stations": [ { "y_m": 0.0, "step_m": 0.5 } ],
          "shear_center": [ { "y_m": 0.0, "x_m": 0.3 }, { "y_m": 5.0, "x_m": 0.3 } ] },
        { "type": "load_case", "title": " PULL UP", "load_factor": 3.8, "speed_kmh": 200.0 },
        { "type": "end", "echo_input": false }
      ]
    }"#;
    let doc = json::from_json(text).unwrap();
    let deck = json::to_dat(&doc).unwrap();
    assert_eq!(
        String::from_utf8(deck.clone()).unwrap(),
        "C hand-written example\r\nUMR WING            0 1 5 0.5\r\nMLTH\r\n\
         LADA 500 400 0 0.5  0 0.3 5 0.3\r\n\
         LAST PULL UP                  3.8 200\r\nENDE  *PN\r\n"
    );
    let results = run_bytes(deck, &Default::default());
    assert_eq!(results.load_cases.len(), 2, "neutral-point case + PULL UP");
    assert!(!listing_before_echo(&results.listing).is_empty());
    assert_eq!(listing_before_echo(&results.listing), &results.listing[..]);
}
