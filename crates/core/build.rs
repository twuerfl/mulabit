//! Enables `cfg(proprietary_tests)` when `src/proprietary_tests/` exists:
//! unit tests against proprietary regression decks live there and are not
//! part of the public export (`.public-exclude`).

fn main() {
    println!("cargo::rustc-check-cfg=cfg(proprietary_tests)");
    println!("cargo::rerun-if-changed=src/proprietary_tests");
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/proprietary_tests");
    if dir.is_dir() {
        println!("cargo::rustc-cfg=proprietary_tests");
    }
}
