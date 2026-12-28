//! CLI end to end on the public example: usage/open error and the strength
//! block after the listing (RF or MoS). The byte-identical regression over
//! the proprietary decks is in `e2e_regression.rs` (not exported).

use std::path::PathBuf;
use std::process::Command;

/// Workspace root (`mulabit/`).
fn workspace() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

#[test]
fn usage_and_open_error() {
    let output = Command::new(env!("CARGO_BIN_EXE_mulabit"))
        .output()
        .unwrap();
    assert!(output.status.success());
    assert_eq!(
        output.stdout,
        b" Aufruf: mulabit [--config <datei.toml>] <eingabe.dat>\n"
    );
    let output = Command::new(env!("CARGO_BIN_EXE_mulabit"))
        .arg("gibts/nicht.dat")
        .output()
        .unwrap();
    // stdout as before, exit code 1 (input not readable)
    assert_eq!(output.status.code(), Some(1));
    assert_eq!(
        output.stdout,
        b" FEHLER: kann Eingabe nicht oeffnen: gibts/nicht.dat\n"
    );
}

/// Strength block after the reference listing: the listing part is unchanged,
/// the block reports either RF (default) or MoS, never both. The listing has
/// the largest J of the segment ends (0.499, RF 1.335), the block that of all
/// contour points.
#[test]
fn strength_block_rf_or_mos() {
    let run = |config: &str| {
        let output = Command::new(env!("CARGO_BIN_EXE_mulabit"))
            .current_dir(workspace())
            .args(["--config", config, "examples/legacy/LEGACY.DAT"])
            .output()
            .unwrap();
        assert!(output.status.success());
        String::from_utf8_lossy(&output.stdout).into_owned()
    };
    let rf = run("crates/core/tests/fixtures/original_params.toml");
    let mos = run("crates/core/tests/fixtures/strength_mos.toml");
    let head = "1 Strength evaluation";
    let (lst_rf, blk_rf) = rf.split_at(rf.find(head).expect("RF block"));
    let (lst_mos, blk_mos) = mos.split_at(mos.find(head).expect("MoS block"));
    assert_eq!(lst_rf, lst_mos);
    assert!(lst_rf.trim_end().ends_with("ENDE"));
    assert!(blk_rf.contains(" Minimum RF 1.334 ") && !blk_rf.contains("MoS"));
    assert!(blk_mos.contains(" Minimum MoS 0.334 ") && !blk_mos.contains(" RF "));
}
