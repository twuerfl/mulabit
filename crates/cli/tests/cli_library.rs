//! `mulabit library list|show|import`, `schema --library` and the library
//! change check of `project check --library`.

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

fn stdout(out: &Output) -> String {
    String::from_utf8_lossy(&out.stdout).into_owned()
}

/// A scratch directory of this test process.
fn scratch(name: &str) -> PathBuf {
    let dir =
        std::env::temp_dir().join(format!("mulabit_cli_library_{name}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

fn copy_legacy(dir: &Path) -> PathBuf {
    let target = dir.join("project.json");
    std::fs::copy(
        workspace().join("examples/legacy/LEGACY_PROJECT.json"),
        &target,
    )
    .unwrap();
    target
}

#[test]
fn wood_list_and_show() {
    let out = mulabit(&["library", "list"]);
    assert!(out.status.success());
    let text = stdout(&out);
    for name in [
        "wood.json",
        "wd_spruce_4011",
        "pw_birch_beech_2_0",
        "wd_beech_solid",
        "spar_web_plywood_diagonal",
    ] {
        assert!(text.contains(name), "{name}: {text}");
    }
    let out = mulabit(&["library", "show", "wd_spruce_4011"]);
    assert!(out.status.success());
    let text = stdout(&out);
    assert!(
        text.contains("Bezugsfeuchte u = 12 %")
            && text.contains("Fundstelle: Winter")
            && text.contains("Zugfestigkeit längs"),
        "{text}"
    );
    let out = mulabit(&["library", "show", "--format", "json", "wd_beech_solid"]);
    assert!(out.status.success());
    let value: serde_json::Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(value["values"]["tension_parallel"], 1000.0);
    assert_eq!(value["value_basis"], "regulation_minimum");
}

#[test]
fn list_and_show() {
    let out = mulabit(&["library", "list"]);
    assert!(out.status.success());
    let text = stdout(&out);
    for name in [
        "cf_ud_t700_300",
        "pvc_h80",
        "nomex_hrh10_1_8_3_0",
        "d_nose_glass_sandwich",
    ] {
        assert!(text.contains(name), "{name}: {text}");
    }
    let out = mulabit(&["library", "show", "spar_cap_carbon_ud"]);
    assert!(out.status.success());
    let text = stdout(&out);
    assert!(
        text.contains("Vorschlag Mindestaufbau") && text.contains("Kopplung"),
        "{text}"
    );
    let out = mulabit(&["library", "show", "--format", "json", "pvc_h60"]);
    assert!(out.status.success());
    let value: serde_json::Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(value["density_kg_per_m3"], 60.0);
    // unknown entry: input error; wrong usage: exit code 2
    assert_eq!(
        mulabit(&["library", "show", "nothing"]).status.code(),
        Some(1)
    );
    assert_eq!(mulabit(&["library", "show"]).status.code(), Some(2));
    assert_eq!(mulabit(&["library", "frobnicate"]).status.code(), Some(2));
}

#[test]
fn schema_matches_the_committed_file() {
    let out = mulabit(&["schema", "--library"]);
    assert!(out.status.success());
    let committed =
        std::fs::read_to_string(workspace().join("docs/schema/mulabit-library.schema.json"))
            .unwrap();
    assert_eq!(stdout(&out), committed);
}

#[test]
fn import_writes_the_project_with_a_backup() {
    let dir = scratch("import");
    let project = copy_legacy(&dir);
    let original = std::fs::read_to_string(&project).unwrap();
    let path = project.to_str().unwrap();
    let out = mulabit(&["library", "import", path, "control_skin_glass_solid"]);
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    assert!(stdout(&out).contains("gespeichert"), "{}", stdout(&out));
    let backup = dir.join("project.json.bak");
    assert_eq!(std::fs::read_to_string(&backup).unwrap(), original);
    let text = std::fs::read_to_string(&project).unwrap();
    assert!(text.contains("\"source\": \"library:composites.json#control_skin_glass_solid\""));
    assert!(text.contains("library:composites.json#gf_fabric_120_105"));
    // the result is a valid project; checking it reports no library change
    let check = mulabit(&["project", "check", path]);
    assert!(check.status.success());
    assert!(!stdout(&check).contains("library_entry"));
    // a second import changes nothing
    let again = mulabit(&["library", "import", path, "control_skin_glass_solid"]);
    assert!(
        stdout(&again).contains("Projekt unverändert"),
        "{}",
        stdout(&again)
    );
    // a changed library entry (user library with the same file name is
    // rejected: the public library is always loaded first)
    let user = dir.join("composites.json");
    std::fs::write(
        &user,
        std::fs::read(workspace().join("library/composites.json")).unwrap(),
    )
    .unwrap();
    let out = mulabit(&[
        "project",
        "check",
        "--library",
        user.to_str().unwrap(),
        path,
    ]);
    assert_eq!(out.status.code(), Some(1));
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn user_library_entries_and_change_check() {
    let dir = scratch("user");
    let project = copy_legacy(&dir);
    let path = project.to_str().unwrap();
    // a user library: the public one under another file name
    let user = dir.join("company.json");
    std::fs::write(
        &user,
        std::fs::read(workspace().join("library/composites.json")).unwrap(),
    )
    .unwrap();
    let user_path = user.to_str().unwrap();
    // ambiguous without the file name
    let out = mulabit(&["library", "import", "--library", user_path, path, "pvc_h60"]);
    assert_eq!(out.status.code(), Some(1));
    let out = mulabit(&[
        "library",
        "import",
        "--library",
        user_path,
        "--on-clash",
        "skip",
        path,
        "company.json#pvc_h60",
    ]);
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    assert!(std::fs::read_to_string(&project)
        .unwrap()
        .contains("library:company.json#pvc_h60"));
    // the user library changes: info diagnostic in project check
    let changed = std::fs::read_to_string(&user)
        .unwrap()
        .replace("\"density_kg_per_m3\": 60.0", "\"density_kg_per_m3\": 62.0");
    std::fs::write(&user, changed).unwrap();
    let out = mulabit(&["project", "check", "--library", user_path, path]);
    assert!(out.status.success());
    let text = stdout(&out);
    assert!(
        text.contains("library_entry") && text.contains("company.json#pvc_h60"),
        "{text}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}
