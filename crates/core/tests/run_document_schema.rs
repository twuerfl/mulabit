//! The run document (`project run --format json`) of every example project
//! in `examples/` against the committed schema
//! `docs/schema/mulabit-project-run.schema.json`. The example files are
//! found by name, a new one is checked without a change here.

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::project::{self, summary};
use std::path::{Path, PathBuf};

/// Ending of the project files in the example directories (the other JSON
/// files there are decks).
const PROJECT_FILE_MARK: &str = "_PROJECT";

/// Directory of the largest examples; checked in a test of its own, so
/// that the two tests run side by side and each stays below the 30 s of
/// docs/TESTING.md.
const LARGEST_EXAMPLE: &str = "starship";

fn workspace() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// Project files of one example directory, sorted by name.
fn project_files(directory: &Path) -> Vec<PathBuf> {
    let mut files: Vec<PathBuf> = std::fs::read_dir(directory)
        .unwrap()
        .map(|entry| entry.unwrap().path())
        .filter(|path| {
            path.extension().is_some_and(|e| e == "json")
                && path
                    .file_stem()
                    .is_some_and(|s| s.to_string_lossy().contains(PROJECT_FILE_MARK))
        })
        .collect();
    files.sort();
    files
}

/// The run document as the command line writes it.
fn run_document(path: &Path) -> serde_json::Value {
    let project = project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap();
    let name = path.to_string_lossy();
    let built = project::build(&project, &name).unwrap();
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    let document = summary::summarize(&built, &runs, &name);
    serde_json::from_str(&summary::to_json(&document)).unwrap()
}

/// Fails with the first errors of a project's run document.
fn fits_the_schema(validator: &jsonschema::Validator, file: &Path) {
    let errors: Vec<String> = validator
        .iter_errors(&run_document(file))
        .map(|e| format!("{}: {:?}", e.instance_path(), e.kind()))
        .collect();
    assert!(
        errors.is_empty(),
        "{}: {} errors, first {:?}",
        file.display(),
        errors.len(),
        errors.iter().take(5).collect::<Vec<_>>()
    );
}

/// Checks every project of the example directories chosen by `wanted`.
fn documents_fit_the_schema(wanted: impl Fn(&str) -> bool) {
    let schema_path = workspace().join("docs/schema/mulabit-project-run.schema.json");
    let schema: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(schema_path).unwrap()).unwrap();
    let validator = jsonschema::validator_for(&schema).unwrap();
    let mut directories: Vec<PathBuf> = std::fs::read_dir(workspace().join("examples"))
        .unwrap()
        .map(|entry| entry.unwrap().path())
        .filter(|path| path.is_dir() && wanted(&path.file_name().unwrap().to_string_lossy()))
        .collect();
    directories.sort();
    assert!(!directories.is_empty());
    for directory in directories {
        let files = project_files(&directory);
        assert!(!files.is_empty(), "no project in {}", directory.display());
        // side by side: most of a run is on one core
        std::thread::scope(|scope| {
            for file in &files {
                scope.spawn(|| fits_the_schema(&validator, file));
            }
        });
    }
}

#[test]
fn run_documents_of_the_examples_fit_the_schema() {
    documents_fit_the_schema(|directory| directory != LARGEST_EXAMPLE);
}

#[test]
fn run_documents_of_the_largest_example_fit_the_schema() {
    documents_fit_the_schema(|directory| directory == LARGEST_EXAMPLE);
}
