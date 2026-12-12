#![allow(dead_code)]

pub mod fixtures;
pub mod print_compare;
pub mod section_ref;

use std::path::{Path, PathBuf};

/// Repository root (three levels above the core crate).
pub fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../..")
}

/// Run options with the parameters of the original program
/// (`fixtures/original_params.toml`).
pub fn original_run_options() -> mulabit_core::aero::cards::RunOptions {
    let config_path =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/original_params.toml");
    mulabit_core::aero::cards::RunOptions::from_config(Some(&config_path)).unwrap()
}

/// Run a deck with the original parameters; `tail_load_factor_overrides`
/// sets the tail-corrected load factor N1 of individual load cases
/// (load case number, N1).
pub fn run_original(
    path: &Path,
    tail_load_factor_overrides: &[(usize, f64)],
) -> mulabit_core::aero::cards::Results {
    let mut options = original_run_options();
    options.n1_override = tail_load_factor_overrides.to_vec();
    mulabit_core::aero::cards::run_bytes(std::fs::read(path).unwrap(), &options)
}
