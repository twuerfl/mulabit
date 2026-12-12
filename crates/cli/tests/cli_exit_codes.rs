//! Exit codes of the CLI (docs/USAGE.md, section "Exit codes"):
//! 0 ok, 1 input unreadable/invalid, 2 usage, 3 error diagnostics,
//! 4 `--strict` + warnings. RF < 1 is a result, not a failure: exit 0.
//!
//! The decks are the public example `examples/legacy/LEGACY.DAT` with one
//! synthetic line inserted before `ENDE`.

use std::path::{Path, PathBuf};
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
/// Public example aircraft project (path relative to the Rust workspace).
const PROJECT: &str = "examples/legacy/LEGACY_PROJECT.json";

/// Scratch file unique to this test process.
fn temp(name: &str) -> PathBuf {
    std::env::temp_dir().join(format!("mulabit-exit-{}-{name}", std::process::id()))
}

/// LEGACY.DAT with `line` inserted before the final ENDE card.
fn legacy_with(name: &str, line: &str) -> PathBuf {
    let data = std::fs::read(workspace().join(LEGACY)).unwrap();
    let marker = b"\r\nENDE\r\n";
    let at = data
        .windows(marker.len())
        .rposition(|w| w == marker)
        .expect("ENDE card");
    let mut deck = data[..at + 2].to_vec();
    deck.extend_from_slice(line.as_bytes());
    deck.extend_from_slice(&data[at..]);
    let path = temp(name);
    std::fs::write(&path, deck).unwrap();
    path
}

fn code(output: &Output) -> Option<i32> {
    output.status.code()
}

fn stderr(output: &Output) -> String {
    String::from_utf8_lossy(&output.stderr).into_owned()
}

fn s(path: &Path) -> &str {
    path.to_str().unwrap()
}

#[test]
fn success_without_error_diagnostics() {
    for args in [
        vec![LEGACY],
        vec!["run", "--format", "json", LEGACY],
        vec!["run", "--strict", LEGACY],
        vec!["project", "check", "--strict", PROJECT],
        vec!["project", "run", "--strict", PROJECT],
    ] {
        let out = mulabit(&args);
        assert_eq!(code(&out), Some(0), "{args:?}: {}", stderr(&out));
        assert!(out.stderr.is_empty(), "{args:?}");
    }
}

#[test]
fn unreadable_or_invalid_input_is_1() {
    // listing: stdout unchanged (error line in the listing), also on stderr
    let out = mulabit(&["gibts/nicht.dat"]);
    assert_eq!(code(&out), Some(1));
    assert_eq!(
        out.stdout,
        b" FEHLER: kann Eingabe nicht oeffnen: gibts/nicht.dat\n"
    );
    assert!(stderr(&out).contains("kann Eingabe nicht oeffnen"));
    // configuration missing: error in the listing as before, exit 1
    let out = mulabit(&["--config", "gibts/nicht.toml", LEGACY]);
    assert_eq!(code(&out), Some(1));
    assert!(String::from_utf8_lossy(&out.stdout).starts_with(" FEHLER: "));
    // invalid TOML
    let toml = temp("bad.toml");
    std::fs::write(&toml, "[strength]\nj = \"x\"\n").unwrap();
    for format in ["listing", "json"] {
        assert_eq!(
            code(&mulabit(&[
                "--config",
                s(&toml),
                "--format",
                format,
                LEGACY
            ])),
            Some(1)
        );
    }
    // invalid JSON input, invalid project
    let json = temp("bad.json");
    std::fs::write(&json, "{ not json").unwrap();
    for args in [
        vec!["run", s(&json)],
        vec!["convert", s(&json)],
        vec!["project", "check", s(&json)],
        vec!["project", "run", s(&json)],
    ] {
        assert_eq!(code(&mulabit(&args)), Some(1), "{args:?}");
    }
    let _ = std::fs::remove_file(&toml);
    let _ = std::fs::remove_file(&json);
}

#[test]
fn usage_errors_are_2() {
    for args in [
        vec!["run", "--bogus", LEGACY],
        vec!["convert", "--strict", LEGACY],
        vec!["schema", "--strict"],
        // the removed option is an unknown option now
        vec!["run", "--fail-on-margin", LEGACY],
    ] {
        assert_eq!(code(&mulabit(&args)), Some(2), "{args:?}");
    }
}

#[test]
fn error_diagnostics_are_3_with_complete_output() {
    let deck = legacy_with("error.dat", "BIEG 1x");
    let plain = mulabit(&[LEGACY]);
    let listing = mulabit(&[s(&deck)]);
    assert_eq!(code(&listing), Some(3));
    // the whole listing incl. the strength block is written
    let text = String::from_utf8_lossy(&listing.stdout);
    assert!(text.contains("Strength evaluation"), "{text}");
    assert!(listing.stdout.len() > plain.stdout.len() / 2);
    let err = stderr(&listing);
    assert!(err.contains("DLFF ERROR IN LINE"), "{err}");
    assert!(
        err.trim_end()
            .ends_with("Exit-Code 3: 1 Fehler, 0 Warnungen, 0 Hinweise"),
        "{err}"
    );
    // JSON: complete document, the error in diagnostics[]
    let json = mulabit(&["run", "--format", "json", s(&deck)]);
    assert_eq!(code(&json), Some(3));
    let value: serde_json::Value = serde_json::from_slice(&json.stdout).unwrap();
    assert_eq!(value["diagnostics"][0]["severity"], "error");
    // errors win over --strict
    assert_eq!(code(&mulabit(&["run", "--strict", s(&deck)])), Some(3));
    let _ = std::fs::remove_file(&deck);
}

#[test]
fn warnings_are_4_only_with_strict() {
    let deck = legacy_with("warning.dat", "XYZW 1 2");
    let out = mulabit(&[s(&deck)]);
    assert_eq!(code(&out), Some(0));
    assert!(out.stderr.is_empty());
    let strict = mulabit(&["run", "--strict", s(&deck)]);
    assert_eq!(code(&strict), Some(4));
    assert_eq!(
        strict.stdout, out.stdout,
        "stdout does not depend on --strict"
    );
    let err = stderr(&strict);
    assert!(err.contains("WRONG LINE"), "{err}");
    assert!(err.contains("Exit-Code 4"), "{err}");
    let json = mulabit(&["run", "--strict", "--format", "json", s(&deck)]);
    assert_eq!(code(&json), Some(4));
    let _ = std::fs::remove_file(&deck);
}

#[test]
fn insufficient_margin_is_a_result_not_a_failure() {
    // j = 10: every loaded station has RF < 1 -- still exit 0, the margins
    // are reported in the output
    let toml = temp("j10.toml");
    std::fs::write(
        &toml,
        "[strength]
j = 10.0
",
    )
    .unwrap();
    for format in ["listing", "json"] {
        let out = mulabit(&["run", "--format", format, "--config", s(&toml), LEGACY]);
        assert_eq!(code(&out), Some(0), "{format}");
        assert!(out.stderr.is_empty(), "{format}");
    }
    let _ = std::fs::remove_file(&toml);
    let mut project: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(workspace().join(PROJECT)).unwrap()).unwrap();
    project["strength"]["safety_factor"] = 10.0.into();
    let path = temp("j10_project.json");
    std::fs::write(&path, serde_json::to_string(&project).unwrap()).unwrap();
    assert_eq!(code(&mulabit(&["project", "run", s(&path)])), Some(0));
    let _ = std::fs::remove_file(&path);
}

#[test]
fn project_check_errors_are_3() {
    let mut project: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(workspace().join(PROJECT)).unwrap()).unwrap();
    project["components"]["horizontal_tail"]["placement"]["root_leading_edge_x_m"] = 9.0.into();
    let path = temp("misplaced.json");
    std::fs::write(&path, serde_json::to_string(&project).unwrap()).unwrap();
    for action in ["check", "run"] {
        let out = mulabit(&["project", action, s(&path)]);
        assert_eq!(code(&out), Some(3), "{action}");
        assert!(stderr(&out).contains("Exit-Code 3"), "{action}");
    }
    let dir = temp("misplaced_out");
    let out = mulabit(&["project", "build", s(&path), "--out", s(&dir)]);
    assert_eq!(code(&out), Some(3));
    let _ = std::fs::remove_dir_all(&dir);
    let _ = std::fs::remove_file(&path);
}
