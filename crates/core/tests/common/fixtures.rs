//! Proprietary test fixtures.
//!
//! The regression decks, reference listings (also the `examples/legacy/*.L`
//! listings of the original program) and reference values under
//! `crates/core/tests/fixtures/` (except the synthetic configurations
//! `original_params.toml` and `strength_mos.toml`) and the reference
//! directories next to the workspace are not public. A test that needs one
//! of them skips cleanly when it is missing: it prints
//! `skipped: proprietary fixture <name> not available` to stderr and
//! returns. With `MULABIT_REQUIRE_FIXTURES=1` a missing fixture is a
//! failure instead (use it in the full checkout, where nothing may skip).
//!
//! Shared by the test crates of core, cli and gui (`#[path]` include).

#![allow(dead_code)]

use std::path::{Path, PathBuf};

/// Environment variable that turns a missing fixture into a failure.
pub const REQUIRE_FIXTURES_ENV: &str = "MULABIT_REQUIRE_FIXTURES";

/// Marker file of the proprietary fixture set (inside the fixture directory).
pub const PROPRIETARY_MARKER: &str = "PROPRIETARY.txt";

/// Workspace root (`mulabit/`): every crate lives in `crates/<name>`.
pub fn workspace_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// Fixture directory of the core crate.
pub fn fixture_dir() -> PathBuf {
    workspace_root().join("crates/core/tests/fixtures")
}

/// True if `MULABIT_REQUIRE_FIXTURES=1` is set.
pub fn fixtures_required() -> bool {
    std::env::var(REQUIRE_FIXTURES_ENV).is_ok_and(|value| value == "1")
}

/// `Some(path)` if it exists; otherwise prints the skip message (or panics
/// when fixtures are required) and returns `None`.
fn available(path: PathBuf, name: &str) -> Option<PathBuf> {
    if path.exists() {
        return Some(path);
    }
    assert!(
        !fixtures_required(),
        "proprietary fixture {name} missing ({} = 1): {}",
        REQUIRE_FIXTURES_ENV,
        path.display()
    );
    eprintln!("skipped: proprietary fixture {name} not available");
    None
}

/// A file (or directory) of the core fixture directory.
pub fn fixture_path(name: &str) -> Option<PathBuf> {
    available(fixture_dir().join(name), name)
}

/// A file relative to the directory that contains the workspace (reference
/// material next to `mulabit/`).
pub fn repo_file(relative: &str) -> Option<PathBuf> {
    available(workspace_root().join("..").join(relative), relative)
}

/// A file relative to the workspace root (`mulabit/`), e.g. the reference
/// listings `examples/legacy/*.L` of the original program, which are not
/// part of the public export.
pub fn workspace_file(relative: &str) -> Option<PathBuf> {
    available(workspace_root().join(relative), relative)
}

/// True if the proprietary fixture set is present (marker file).
pub fn proprietary_available() -> bool {
    fixture_path(PROPRIETARY_MARKER).is_some()
}

/// Lines of a fixture list file (`#` comments and empty lines dropped);
/// empty if the list is not available.
pub fn fixture_list(name: &str) -> Vec<String> {
    fixture_path(name)
        .map(|path| read_list(&path))
        .unwrap_or_default()
}

fn read_list(path: &Path) -> Vec<String> {
    std::fs::read_to_string(path)
        .unwrap_or_else(|error| panic!("{}: {error}", path.display()))
        .lines()
        .map(str::trim)
        .filter(|line| !line.is_empty() && !line.starts_with('#'))
        .map(String::from)
        .collect()
}

/// Path of a core fixture, or skip the calling test (`return`).
#[macro_export]
macro_rules! require_fixture {
    ($name:expr) => {
        match $crate::common::fixtures::fixture_path($name) {
            Some(path) => path,
            None => return,
        }
    };
}

/// Skip the calling test (`return`) unless the proprietary fixture set is
/// present.
#[macro_export]
macro_rules! require_proprietary {
    () => {
        if !$crate::common::fixtures::proprietary_available() {
            return;
        }
    };
}
