//! Command line shape: `run` / `schema` subcommands, `--format`,
//! `--output`, and backwards compatibility of `mulabit [--config f] deck`.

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

/// Public example deck (path relative to the Rust workspace).
const LEGACY: &str = "examples/legacy/LEGACY.DAT";

#[test]
fn listing_is_the_default_with_and_without_run() {
    let plain = mulabit(&[LEGACY]);
    assert!(plain.status.success());
    assert_eq!(mulabit(&["run", LEGACY]).stdout, plain.stdout);
    assert_eq!(
        mulabit(&["run", "--format", "listing", LEGACY]).stdout,
        plain.stdout
    );
    let config = "crates/core/tests/fixtures/strength_mos.toml";
    assert_eq!(
        mulabit(&["--config", config, LEGACY]).stdout,
        mulabit(&["run", LEGACY, "--config", config]).stdout
    );
}

#[test]
fn json_on_stdout_and_into_a_file() {
    let stdout = mulabit(&["run", "--format", "json", LEGACY]);
    assert!(stdout.status.success());
    let document: serde_json::Value = serde_json::from_slice(&stdout.stdout).unwrap();
    assert_eq!(document["program"]["name"], "mulabit");
    assert_eq!(document["input"]["file"], LEGACY);
    // `run` is optional
    assert_eq!(mulabit(&["--format", "json", LEGACY]).stdout, stdout.stdout);

    let file = std::env::temp_dir().join(format!("mulabit-cli-json-{}.json", std::process::id()));
    let written = mulabit(&[
        "run",
        "--format",
        "json",
        "--output",
        file.to_str().unwrap(),
        LEGACY,
    ]);
    assert!(written.status.success());
    assert!(written.stdout.is_empty());
    assert_eq!(std::fs::read(&file).unwrap(), stdout.stdout);
    std::fs::remove_file(&file).unwrap();
}

#[test]
fn schema_subcommand_prints_the_committed_schema() {
    let output = mulabit(&["schema"]);
    assert!(output.status.success());
    let committed =
        std::fs::read(workspace().join("docs/schema/mulabit-output.schema.json")).unwrap();
    assert_eq!(output.stdout, committed);
}

#[test]
fn usage_errors() {
    let bad_format = mulabit(&["run", "--format", "xml", LEGACY]);
    assert_eq!(bad_format.status.code(), Some(2));
    let missing = mulabit(&["run", "--format", "json", "does/not/exist.dat"]);
    assert_eq!(missing.status.code(), Some(1));
    assert!(missing.stdout.is_empty());
    // no input: usage on stdout, success (as before)
    let usage = mulabit(&[]);
    assert!(usage.status.success());
    assert!(String::from_utf8_lossy(&usage.stdout).contains("Aufruf: mulabit"));
}

/// Base names of all example decks in `examples/legacy`.
const EXAMPLES: [&str; 4] = ["LEGACY", "LEGACY_HLW", "LEGACY_RUMPF", "LEGACY_RUMPF_VORN"];

fn temp(name: &str) -> PathBuf {
    std::env::temp_dir().join(format!("mulabit-cli-{}-{name}", std::process::id()))
}

/// A JSON input deck runs like its `.dat` deck: identical listing (input
/// echo and strength block included) and the same JSON result document
/// apart from the file name.
#[test]
fn json_input_runs_like_the_dat_deck() {
    for deck in EXAMPLES {
        let dat = format!("examples/legacy/{deck}.DAT");
        let json = format!("examples/legacy/{deck}.json");
        let listing = mulabit(&[&dat]);
        assert!(listing.status.success());
        let from_json = mulabit(&["run", &json]);
        assert!(from_json.status.success(), "{deck}");
        assert!(
            from_json.stdout == listing.stdout,
            "{deck}: listing differs"
        );
        let mos = "crates/core/tests/fixtures/strength_mos.toml";
        assert_eq!(
            mulabit(&["--config", mos, &json]).stdout,
            mulabit(&["--config", mos, &dat]).stdout,
            "{deck}"
        );
        let mut document: serde_json::Value =
            serde_json::from_slice(&mulabit(&["--format", "json", &json]).stdout).unwrap();
        assert_eq!(document["input"]["file"], json.as_str());
        let mut reference: serde_json::Value =
            serde_json::from_slice(&mulabit(&["--format", "json", &dat]).stdout).unwrap();
        document["input"]["file"] = serde_json::Value::Null;
        reference["input"]["file"] = serde_json::Value::Null;
        assert!(document == reference, "{deck}: JSON result differs");
    }
}

#[test]
fn convert_both_ways() {
    let json = temp("convert.json");
    let dat = temp("convert.dat");
    let converted = mulabit(&[
        "convert",
        "examples/legacy/LEGACY.DAT",
        json.to_str().unwrap(),
    ]);
    assert!(converted.status.success());
    assert_eq!(
        std::fs::read(&json).unwrap(),
        std::fs::read(workspace().join("examples/legacy/LEGACY.json")).unwrap()
    );
    assert!(
        mulabit(&["convert", json.to_str().unwrap(), dat.to_str().unwrap()])
            .status
            .success()
    );
    assert_eq!(
        std::fs::read(&dat).unwrap(),
        std::fs::read(workspace().join("examples/legacy/LEGACY.DAT")).unwrap()
    );
    // stdout: the other format, or --to
    let stdout = mulabit(&["convert", "examples/legacy/LEGACY.DAT"]);
    assert_eq!(stdout.stdout, std::fs::read(&json).unwrap());
    let stdout = mulabit(&["convert", "--to", "dat", json.to_str().unwrap()]);
    assert_eq!(stdout.stdout, std::fs::read(&dat).unwrap());
    // without formatting hints: canonical card text
    let clean = mulabit(&["convert", "--no-dat-lines", "examples/legacy/LEGACY.DAT"]);
    let text = String::from_utf8(clean.stdout).unwrap();
    assert!(!text.contains("dat_lines"));
    let canonical = mulabit(&[
        "convert",
        "--no-dat-lines",
        "--to",
        "dat",
        "examples/legacy/LEGACY.DAT",
    ]);
    assert!(String::from_utf8(canonical.stdout)
        .unwrap()
        .contains("\r\nLSTB 1.206 33 5.42 3.52 1.9 0.53\r\n"));
    std::fs::remove_file(&json).unwrap();
    std::fs::remove_file(&dat).unwrap();
}

#[test]
fn input_schema_and_invalid_input() {
    let input = mulabit(&["schema", "--input"]);
    assert!(input.status.success());
    let committed =
        std::fs::read(workspace().join("docs/schema/mulabit-input.schema.json")).unwrap();
    assert_eq!(input.stdout, committed);
    assert_eq!(mulabit(&["schema", "--input-schema"]).stdout, committed);
    assert_eq!(
        mulabit(&["schema", "--output-schema"]).stdout,
        mulabit(&["schema"]).stdout
    );

    let bad = temp("bad.json");
    let mut document: serde_json::Value = serde_json::from_slice(
        &std::fs::read(workspace().join("examples/legacy/LEGACY.json")).unwrap(),
    )
    .unwrap();
    document["steps"][0]["title"] = 3.into();
    std::fs::write(&bad, document.to_string()).unwrap();
    for args in [
        vec!["run"],
        vec!["run", "--format", "json"],
        vec!["convert"],
    ] {
        let mut args = args.clone();
        args.push(bad.to_str().unwrap());
        let output = mulabit(&args);
        assert_eq!(output.status.code(), Some(1), "{args:?}");
        assert!(output.stdout.is_empty());
        let stderr = String::from_utf8_lossy(&output.stderr);
        assert!(
            stderr.contains("steps[0].title: 3 is not of type \"string\""),
            "{stderr}"
        );
    }
    std::fs::remove_file(&bad).unwrap();
    assert_eq!(
        mulabit(&["convert", "--to", "xml", "x.dat"]).status.code(),
        Some(2)
    );
    assert_eq!(
        mulabit(&["run", "--to", "dat", LEGACY]).status.code(),
        Some(2)
    );
}
