//! `mulabit project build|run|check|optimize|modes` and `schema --project|--project-run|--project-optimization`.

use std::path::PathBuf;
use std::process::{Command, Output};

fn workspace() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn mulabit(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_mulabit"))
        .current_dir(workspace())
        .args(args)
        .output()
        .expect("mulabit does not start")
}

/// Public example aircraft project (path relative to the Rust workspace).
const PROJECT: &str = "examples/legacy/LEGACY_PROJECT.json";
/// The Legacy before its sizing (crates/core/tests/base_projects/README.md).
const BASE_PROJECT: &str = "crates/core/tests/base_projects/legacy/LEGACY_PROJECT.json";

#[test]
fn build_writes_every_component_deck() {
    let dir = std::env::temp_dir().join(format!("mulabit_cli_project_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let out = mulabit(&["project", "build", PROJECT, "--out", dir.to_str().unwrap()]);
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    for deck in [
        "LEGACY",
        "LEGACY_HLW",
        "LEGACY_RUMPF",
        "LEGACY_RUMPF_VORN",
        "LEGACY_RUMPF_MITTE",
    ] {
        for extension in ["dat", "json"] {
            let path = dir.join(format!("{deck}.{extension}"));
            assert!(path.exists(), "{}", path.display());
        }
        // a generated deck runs like any deck
        let run = mulabit(&["run", dir.join(format!("{deck}.dat")).to_str().unwrap()]);
        assert!(run.status.success(), "{deck}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn run_listing_and_json() {
    let listing = mulabit(&["project", "run", PROJECT]);
    assert!(listing.status.success());
    let text = String::from_utf8_lossy(&listing.stdout);
    assert!(text.contains("Smallest RF of the aircraft"), "{text}");
    let json = mulabit(&["project", "run", "--format", "json", PROJECT]);
    assert!(json.status.success());
    let value: serde_json::Value = serde_json::from_slice(&json.stdout).unwrap();
    assert_eq!(value["format"], "mulabit-project-run");
    // wing, horizontal and vertical tail, fuselage rear, forward and
    // carry-through
    assert_eq!(value["components"].as_array().unwrap().len(), 6);
    // the generated load cases: one listing line per JSON entry, with
    // mass case, n, speed and paragraph
    let generated = &value["generated_load_cases"];
    let cases = generated["cases"].as_array().unwrap();
    assert!(cases.len() > 50, "{}", cases.len());
    let header = format!(
        "Generated load cases ({}): {}",
        generated["code"].as_str().unwrap(),
        cases.len()
    );
    assert!(text.contains(&header), "{text}");
    let block: Vec<&str> = text
        .lines()
        .skip_while(|line| !line.contains("Generated load cases"))
        .skip(2)
        .take_while(|line| !line.trim().is_empty())
        .collect();
    assert_eq!(block.len(), cases.len());
    let first = &cases[0];
    let line = block[0];
    for part in [
        first["title"].as_str().unwrap(),
        first["mass_case"].as_str().unwrap(),
        &format!("{:.2}", first["load_factor"].as_f64().unwrap()),
        &format!("{:.0}", first["speed_kmh"].as_f64().unwrap()),
        first["paragraph"].as_str().unwrap(),
    ] {
        assert!(line.contains(part), "{part:?} not in {line:?}");
    }
}

#[test]
fn check_fails_on_a_misplaced_tail() {
    assert!(mulabit(&["project", "check", PROJECT]).status.success());
    let mut project: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(workspace().join(PROJECT)).unwrap()).unwrap();
    project["components"]["horizontal_tail"]["placement"]["root_leading_edge_x_m"] = 9.0.into();
    let path =
        std::env::temp_dir().join(format!("mulabit_cli_misplaced_{}.json", std::process::id()));
    std::fs::write(&path, serde_json::to_string(&project).unwrap()).unwrap();
    let out = mulabit(&["project", "check", path.to_str().unwrap()]);
    let _ = std::fs::remove_file(&path);
    // a check error: exit code 3 (the project itself is readable)
    assert_eq!(out.status.code(), Some(3));
    assert!(String::from_utf8_lossy(&out.stdout).contains("root_on_fuselage"));
}

#[test]
fn project_schemas() {
    for (flag, file) in [
        ("--project", "docs/schema/mulabit-project.schema.json"),
        (
            "--project-run",
            "docs/schema/mulabit-project-run.schema.json",
        ),
        (
            "--project-optimization",
            "docs/schema/mulabit-project-optimization.schema.json",
        ),
    ] {
        let out = mulabit(&["schema", flag]);
        assert!(out.status.success());
        let printed: serde_json::Value = serde_json::from_slice(&out.stdout).unwrap();
        let committed: serde_json::Value =
            serde_json::from_str(&std::fs::read_to_string(workspace().join(file)).unwrap())
                .unwrap();
        assert_eq!(printed, committed, "{flag}");
    }
}

/// The Legacy project with every zone but the wing rear web fixed, webs
/// and topology fixed, few iterations (a quick optimization: this test
/// checks the command line, the optimizer itself is checked in
/// `core/tests/optimizer.rs`), written to a temporary file.
fn quick_optimization_project(tag: &str) -> PathBuf {
    let mut project: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(workspace().join(BASE_PROJECT)).unwrap())
            .unwrap();
    let mut fixed = Vec::new();
    let components = &project["components"];
    let mut add = |prefix: String, zones: &serde_json::Value| {
        for zone in zones.as_array().into_iter().flatten() {
            let key = format!("{prefix}/{}", zone["name"].as_str().unwrap());
            if key != "wing/rear_web" {
                fixed.push(serde_json::Value::from(key));
            }
        }
    };
    for parent in ["wing", "horizontal_tail", "vertical_tail"] {
        add(parent.to_string(), &components[parent]["layup_zones"]);
        for surface in components[parent]["control_surfaces"]
            .as_array()
            .into_iter()
            .flatten()
        {
            add(
                format!("{parent}/{}", surface["name"].as_str().unwrap()),
                &surface["layup_zones"],
            );
        }
    }
    // the fuselage structure ranges of the derived segments (forward
    // range first, then the rear one)
    let ranges = components["fuselage"]["structure"]["ranges"]
        .as_array()
        .unwrap();
    for (segment, range) in ["forward", "rear"].iter().zip(ranges) {
        add(format!("fuselage/{segment}"), &range["layup_zones"]);
    }
    project["optimizer"] = serde_json::json!({
        "fixed_zones": fixed,
        "move_webs": false,
        "change_topology": false,
        "max_iterations": 3,
    });
    let path = std::env::temp_dir().join(format!(
        "mulabit_cli_optimize_{tag}_{}.json",
        std::process::id()
    ));
    std::fs::write(&path, serde_json::to_string_pretty(&project).unwrap()).unwrap();
    path
}

#[test]
fn optimize_proposes_and_applies_on_request() {
    let path = quick_optimization_project("apply");
    let file = path.to_str().unwrap();
    let before = std::fs::read_to_string(&path).unwrap();
    // listing: a proposal, the project is unchanged
    let out = mulabit(&["project", "optimize", file]);
    assert_eq!(out.status.code(), Some(0));
    let listing = String::from_utf8_lossy(&out.stdout);
    assert!(listing.contains("lay-up optimization"), "{listing}");
    assert!(listing.contains("wing/rear_web"));
    assert_eq!(std::fs::read_to_string(&path).unwrap(), before);
    // JSON document
    let out = mulabit(&["project", "optimize", "--json", file]);
    assert_eq!(out.status.code(), Some(0));
    let report: serde_json::Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(report["format"], "mulabit-project-optimization");
    // the fixed carry-through and sill caps of the example are below 1
    // (docs/PROJECT.md "Canopy cutout"): only the rear web is free here
    assert!(report["feasible"].is_boolean());
    let web = report["zones"]
        .as_array()
        .unwrap()
        .iter()
        .find(|z| z["component"] == "wing" && z["zone"] == "rear_web")
        .unwrap();
    assert!(web["governing"].is_string() && web["governing"] != "fixed");
    let mut backup = path.clone().into_os_string();
    backup.push(".bak");
    let backup = PathBuf::from(backup);
    // with the canopy cutout the fixed carry-through and sill caps are
    // below 1 (docs/PROJECT.md "Canopy cutout"): --apply refuses the
    // infeasible proposal and leaves the file alone
    let out = mulabit(&["project", "optimize", "--apply", file]);
    assert_eq!(out.status.code(), Some(3));
    assert_eq!(std::fs::read_to_string(&path).unwrap(), before);
    assert!(!backup.exists());
    // without the cutout the proposal is feasible: --apply writes it and
    // keeps the previous file
    let mut closed: serde_json::Value = serde_json::from_str(&before).unwrap();
    closed["components"]["fuselage"]["cutouts"] = serde_json::json!([]);
    // the flap skin needs a thicker core to hold as a fixed zone
    let stacks = closed["laminates"]["stacks"].as_array_mut().unwrap();
    let skin = stacks.iter_mut().find(|s| s["name"] == "control_skin");
    let layers = skin.unwrap()["layers"].as_array_mut().unwrap();
    let core = layers.iter_mut().find(|l| l.get("core").is_some());
    core.unwrap()["thickness_mm"] = 5.0.into();
    let before = serde_json::to_string_pretty(&closed).unwrap();
    std::fs::write(&path, &before).unwrap();
    let out = mulabit(&["project", "optimize", "--apply", file]);
    assert_eq!(
        out.status.code(),
        Some(0),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    assert_eq!(std::fs::read_to_string(&backup).unwrap(), before);
    let after = std::fs::read_to_string(&path).unwrap();
    assert_ne!(after, before);
    // the written project is valid and runs
    let out = mulabit(&["project", "check", file]);
    assert_eq!(out.status.code(), Some(0));
    let _ = std::fs::remove_file(&path);
    let _ = std::fs::remove_file(&backup);
}

#[test]
fn modes_listing_json_and_bdf() {
    let listing = mulabit(&["project", "modes", "--count", "4", PROJECT]);
    assert!(
        listing.status.success(),
        "{}",
        String::from_utf8_lossy(&listing.stderr)
    );
    let text = String::from_utf8_lossy(&listing.stdout);
    assert!(text.contains("1st wing bending, symmetric"), "{text}");
    let json = mulabit(&["project", "modes", "--json", "--half", "symmetric", PROJECT]);
    assert!(json.status.success());
    let value: serde_json::Value = serde_json::from_slice(&json.stdout).unwrap();
    assert_eq!(value["half_model"], "symmetric");
    assert_eq!(value["rigid_body_modes"], 3);
    let path = std::env::temp_dir().join(format!("mulabit_cli_modes_{}.bdf", std::process::id()));
    let bdf = mulabit(&[
        "project",
        "modes",
        "--lumped",
        "--bdf",
        path.to_str().unwrap(),
        PROJECT,
    ]);
    assert!(bdf.status.success());
    let deck = std::fs::read_to_string(&path).unwrap();
    assert!(deck.contains("SOL 103") && deck.contains("CBEAM,"));
    let _ = std::fs::remove_file(&path);
    // an unknown mass case is an error
    let wrong = mulabit(&["project", "modes", "--mass-case", "nope", PROJECT]);
    assert!(!wrong.status.success());
}
