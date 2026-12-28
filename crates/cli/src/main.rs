//! mulabit -- command line.
//!
//! ```text
//! mulabit [run] [--config <file.toml>] [--format listing|json] [--output <file>]
//!               [--strict] <deck.dat|deck.json>
//! mulabit convert [--to dat|json] [--no-dat-lines] <input> [<output>]
//! mulabit schema [--input | --output-schema | --project | --project-run | --project-optimization | --library] [--output <file>]
//! mulabit project new --template <name> --name <airplane> --span <m> --mass <kg>
//!                     [--power <kW>] [--vc|--vd|--vf <km/h>] [--n-positive|--n-negative <n>] <new.json>
//! mulabit project build <project.json> --out <dir>
//! mulabit project run [--format listing|json] [--output <file>] [--strict] [--library <file>]... <project.json>
//! mulabit project check [--strict] [--library <file>]... <project.json>
//! mulabit project optimize [--apply] [--json] [--allow-core <zone>] [--list-variables] [--output <file>] <project.json>
//! mulabit project modes [--json] [--count N] [--mass-case <name>] [--half symmetric|antisymmetric]
//!                       [--lumped] [--control-surfaces rigid|hinged] [--bdf <file.bdf>]
//!                       [--output <file>] <project.json>
//! mulabit library list [--library <file>]...
//! mulabit library show [--format text|json] [--library <file>]... <name>
//! mulabit library import [--on-clash rename|skip] [--library <file>]... <project.json> <name>...
//! ```
//!
//! * `library`: the material and lay-up library (docs/PROJECT.md,
//!   "Material library"): the public library compiled into the program
//!   plus user libraries (`--library`, repeatable). `import` copies the
//!   named entries with their ply/core dependencies into the project file
//!   (validated; the previous file is kept as `<file>.bak`). `project
//!   check|run` report project entries whose library entry changed.
//!
//! * `project`: an aircraft project file (docs/PROJECT.md): `new` creates one
//!   from an example scaled to span and take-off mass (an existing file is
//!   never replaced), `build` writes
//!   the component decks (`.dat` and `.json`), `run` builds and runs them
//!   and prints the aircraft summary, `check` prints the consistency
//!   diagnostics, `optimize` sizes the lay-up zones for minimum mass
//!   (docs/OPTIMIZER.md); it only proposes, `--apply` writes the optimized
//!   stacks into the project file (validated, previous file as `.bak`);
//!   `--list-variables` lists the design-variable ids with their state
//!   (`optimizer.inactive_variables`) without optimizing;
//!   `--allow-core <component>/<zone>` (repeatable) lets this solid zone get
//!   a core, as `optimizer.core_allowed_zones` does.
//!   `modes` the normal modes of the stick model
//!   (docs/MODES.md; `--json` = `--format json`, `--bdf` also writes a
//!   NASTRAN SOL 103 deck of the model with lumped masses).
//!
//! * `--format listing` (default): the listing (load cases with Q, MB, MD
//!   per station, ...); with computed cross-section stations, a strength
//!   margin block (RF or MoS) follows the reference listing.
//! * `--format json`: the machine-readable result document
//!   (`mulabit_core::output::json`, docs/JSON_OUTPUT.md).
//! * A deck named `*.json` is a JSON input document
//!   (`mulabit_core::input::json`, docs/JSON_INPUT.md); it runs through the
//!   `.dat` deck written from it.
//! * `convert`: `.dat` <-> JSON input; the target format comes from `--to`
//!   or the extension of `<output>` (default: the other format), output to
//!   stdout without `<output>`.
//! * `schema`: the JSON Schema of the result document (default,
//!   `--output-schema`) or of the input document (`--input`).
//!
//! `run` is optional: `mulabit [--config f.toml] deck.dat` works as before.
//! Output goes to stdout unless `--output` names a file.
//!
//! Exit codes (the same for every subcommand; docs/USAGE.md, section "Exit codes"):
//!
//! | code | meaning |
//! |------|---------|
//! | 0 | success: no error diagnostics (warnings and infos allowed) |
//! | 1 | input not readable or invalid (file missing, invalid JSON/TOML, schema violation of a JSON input or project), or output not writable |
//! | 2 | wrong command line |
//! | 3 | computed, but with ERROR diagnostics (output written completely) |
//! | 4 | `--strict`: computed, with WARNING diagnostics |
//!
//! If several apply, the smallest code wins. For codes 3 and 4 a summary line
//! (and the offending diagnostics) goes to stderr; stdout is unchanged.

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::input::json as input_json;
use mulabit_core::output::json;
use mulabit_core::project::new_project::{self, EnteredValues, StartValues, Template};
use std::collections::BTreeMap;
use std::ffi::OsString;
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

/// Short usage, printed without arguments (unchanged since the first
/// version; German as the rest of the CLI messages).
const USAGE: &[u8] = b" Aufruf: mulabit [--config <datei.toml>] <eingabe.dat>\n";

/// Full usage (`--help`, usage errors).
const USAGE_FULL: &[u8] = b" Aufruf: mulabit [--config <datei.toml>] <eingabe.dat>\n\
\x20        mulabit [run] [--config <datei.toml>] [--format listing|json] [--output <datei>] <eingabe.dat|eingabe.json>\n\
\x20        mulabit convert [--to dat|json] [--no-dat-lines] <eingabe> [<ausgabe>]   (.dat <-> JSON-Eingabe)\n\
\x20        mulabit schema [--input | --output-schema | --project | --project-run | --library] [--output <datei>]   (JSON-Schema)\n\
\x20        mulabit project new --template legacy|vtail4|varieze --name <flugzeug> --span <m> --mass <kg>\n\
\x20            [--power <kW>] [--vc|--vd|--vf <km/h>] [--n-positive|--n-negative <n>] <neu.json>\n\
\x20            (neues Projekt: Vorlage, skaliert auf Spannweite und Abflugmasse)\n\
\x20        mulabit project build <projekt.json> --out <verzeichnis>   (Bauteil-Decks erzeugen)\n\
\x20        mulabit project run [--format listing|json] [--output <datei>] <projekt.json>   (Flugzeug rechnen)\n\
\x20        mulabit project check <projekt.json>   (Konsistenzpruefung)\n\
\x20        mulabit project optimize [--apply] [--json] [--allow-core <zone>] [--list-variables] [--output <datei>] <projekt.json>   (Lagenaufbau optimieren)\n\
\x20        mulabit project modes [--json] [--count N] [--mass-case <name>] [--half symmetric|antisymmetric]\n\
\x20            [--lumped] [--control-surfaces rigid|hinged] [--bdf <datei.bdf>] <projekt.json>\n\
\x20            (Eigenformen, Stabmodell)\n\
\x20        mulabit project sections [--apply [--keep <wert>]...] [--output <datei>] <projekt.json>   (Profilwerte aus der Kontur)\n\
\x20        mulabit project stall [--output <datei>] <projekt.json>   (Maximalauftrieb, erster Abriss)\n\
\x20        mulabit project stability [--mass-case <name>] [--output <datei>] <projekt.json>   (Stabilitaetsbeiwerte bei VC)\n\
\x20        mulabit project performance [--mass-case <name>] [--output <datei>] <projekt.json>   (Flugleistungen)\n\
\x20        mulabit project drag-fit [--apply] [--output <datei>] <projekt.json>   (Widerstandszuschlag aus Messpunkten)\n\
\x20        mulabit library list | show <name> | import <projekt.json> <name>...   (Werkstoffbibliothek)\n\
\x20            [--library <datei>]... (Nutzerbibliotheken)  [--on-clash rename|skip] (import)\n\
\n\
\x20 --strict          Warnungen ergeben Exit-Code 4 (run, project)\n\
\n\
\x20 Exit-Codes: 0 ok (Warnungen/Hinweise erlaubt); 1 Eingabe/Konfiguration nicht lesbar\n\
\x20 oder ungueltig; 2 falscher Aufruf; 3 gerechnet, aber mit FEHLER-Diagnosen;\n\
\x20 4 --strict und Warnungen. Mehrere: der kleinste Code. RF < 1 (MoS < 0) ist ein\n\
\x20 Rechenergebnis, kein Programmfehler: es steht in der Ausgabe, Exit-Code bleibt 0.\n";

/// Exit code if the input or configuration cannot be read or is invalid
/// (or the output cannot be written).
const EXIT_INPUT: u8 = 1;
/// Exit code for wrong command-line usage.
const EXIT_USAGE: u8 = 2;
/// Exit code if the computation produced error diagnostics.
const EXIT_ERRORS: u8 = 3;
/// Exit code with `--strict` if warning diagnostics are present.
const EXIT_WARNINGS: u8 = 4;
/// At most this many diagnostics are repeated on stderr.
const MAX_DETAILS: usize = 10;

/// Output format of `run` (`library show`: listing = text).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Format {
    Listing,
    Json,
}

/// Deck format of `convert`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DeckFormat {
    Dat,
    Json,
}

impl DeckFormat {
    fn of(path: &Path) -> DeckFormat {
        if input_json::is_json_path(path) {
            DeckFormat::Json
        } else {
            DeckFormat::Dat
        }
    }
}

/// Subcommand.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Mode {
    #[default]
    Run,
    Schema,
    Convert,
    Project(ProjectAction),
    Library(LibraryAction),
}

/// Subcommand of `library`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum LibraryAction {
    List,
    Show,
    Import,
}

/// Subcommand of `project`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ProjectAction {
    New,
    Build,
    Run,
    Check,
    Optimize,
    Modes,
    Sections,
    MaximumLift,
    Stability,
    Performance,
    DragFit,
}

/// Which schema `schema` prints.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum SchemaKind {
    #[default]
    Output,
    Input,
    Project,
    ProjectRun,
    ProjectOptimization,
    Library,
}

/// The number options of `project new` with the start value each one enters
/// (`StartValues`).
const START_VALUE_OPTIONS: [(&str, &str); 8] = [
    ("--span", "span_m"),
    ("--mass", "take_off_mass_kg"),
    ("--power", "power_kw"),
    ("--vc", "vc_kmh"),
    ("--vd", "vd_kmh"),
    ("--vf", "vf_kmh"),
    ("--n-positive", "n_positive"),
    ("--n-negative", "n_negative"),
];

/// Options of `project new`.
#[derive(Debug, Default)]
struct NewProjectOptions {
    template: Option<Template>,
    name: Option<String>,
    /// [`START_VALUE_OPTIONS`]: start value and number
    numbers: BTreeMap<&'static str, f64>,
}

impl NewProjectOptions {
    /// The first required option that is missing.
    fn missing(&self) -> Option<&'static str> {
        [
            ("--template", self.template.is_none()),
            ("--name", self.name.is_none()),
            ("--span", !self.numbers.contains_key("span_m")),
            ("--mass", !self.numbers.contains_key("take_off_mass_kg")),
        ]
        .into_iter()
        .find_map(|(option, missing)| missing.then_some(option))
    }
}

/// Parsed command line.
#[derive(Debug, Default)]
struct Command {
    mode: Mode,
    config: Option<PathBuf>,
    format: Option<Format>,
    output: Option<PathBuf>,
    /// free arguments (run: the deck; convert: input and output)
    files: Vec<OsString>,
    /// schema: which schema
    schema: SchemaKind,
    /// project build: target directory
    out_dir: Option<PathBuf>,
    /// convert: target format
    to: Option<DeckFormat>,
    /// convert: drop the `dat_lines` formatting hints
    no_dat_lines: bool,
    /// warnings give exit code 4
    strict: bool,
    /// project optimize: write the optimized stacks, web positions and
    /// tapers into the project
    apply: bool,
    /// project sections: values that stay as entered (`--keep`, repeatable)
    keep: Vec<String>,
    /// project optimize: list the design-variable ids and stop
    list_variables: bool,
    /// `project optimize --allow-core`: solid zones that may get a core.
    allow_core: Vec<String>,
    /// user library files (`--library`, repeatable)
    libraries: Vec<PathBuf>,
    /// library import: name clash policy
    on_clash: Option<mulabit_core::project::library::ClashPolicy>,
    /// project modes: elastic modes, mass case, half model, lumped mass, BDF file
    modes_count: Option<usize>,
    mass_case: Option<String>,
    half: Option<mulabit_core::project::modes::HalfModel>,
    lumped: bool,
    control_surfaces: Option<mulabit_core::project::model::ControlSurfaceModel>,
    bdf: Option<PathBuf>,
    /// project new: template, name and start values
    new_project: NewProjectOptions,
    help: bool,
    version: bool,
}

fn parse(args: Vec<OsString>) -> Result<Command, String> {
    let mut command = Command::default();
    let mut args = args.into_iter().peekable();
    match args.peek().and_then(|arg| arg.to_str()) {
        Some("run") => {
            args.next();
        }
        Some("schema") => {
            args.next();
            command.mode = Mode::Schema;
        }
        Some("convert") => {
            args.next();
            command.mode = Mode::Convert;
        }
        Some("library") => {
            args.next();
            command.mode = Mode::Library(match args.next().as_ref().and_then(|a| a.to_str()) {
                Some("list") => LibraryAction::List,
                Some("show") => LibraryAction::Show,
                Some("import") => LibraryAction::Import,
                other => {
                    return Err(format!(
                        "library erwartet list, show oder import (gefunden: {})",
                        other.unwrap_or("nichts")
                    ))
                }
            });
        }
        Some("project") => {
            args.next();
            command.mode = Mode::Project(match args.next().as_ref().and_then(|a| a.to_str()) {
                Some("new") => ProjectAction::New,
                Some("build") => ProjectAction::Build,
                Some("run") => ProjectAction::Run,
                Some("check") => ProjectAction::Check,
                Some("optimize") => ProjectAction::Optimize,
                Some("modes") => ProjectAction::Modes,
                Some("sections") => ProjectAction::Sections,
                Some("stall") => ProjectAction::MaximumLift,
                Some("stability") => ProjectAction::Stability,
                Some("performance") => ProjectAction::Performance,
                Some("drag-fit") => ProjectAction::DragFit,
                other => {
                    return Err(format!(
                        "project erwartet new, build, run, check, optimize, modes, sections, stall, stability, performance oder drag-fit (gefunden: {})",
                        other.unwrap_or("nichts")
                    ))
                }
            });
        }
        _ => {}
    }
    let value = |args: &mut std::iter::Peekable<std::vec::IntoIter<OsString>>, option: &str| {
        args.next()
            .ok_or_else(|| format!("Option {option} ohne Wert"))
    };
    while let Some(arg) = args.next() {
        match arg.to_str() {
            Some("--config") => command.config = Some(value(&mut args, "--config")?.into()),
            Some("--output") | Some("-o") => {
                command.output = Some(value(&mut args, "--output")?.into())
            }
            Some("--format") => {
                let format = value(&mut args, "--format")?;
                command.format = Some(match format.to_str() {
                    Some("listing") | Some("text") => Format::Listing,
                    Some("json") => Format::Json,
                    _ => {
                        return Err(format!(
                            "unbekanntes Format {} (listing oder json)",
                            format.to_string_lossy()
                        ))
                    }
                });
            }
            Some("--to") => {
                let to = value(&mut args, "--to")?;
                command.to = Some(match to.to_str() {
                    Some("dat") => DeckFormat::Dat,
                    Some("json") => DeckFormat::Json,
                    _ => {
                        return Err(format!(
                            "unbekanntes Zielformat {} (dat oder json)",
                            to.to_string_lossy()
                        ))
                    }
                });
            }
            Some("--no-dat-lines") => command.no_dat_lines = true,
            Some("--strict") => command.strict = true,
            Some("--apply")
                if matches!(
                    command.mode,
                    Mode::Project(
                        ProjectAction::Optimize | ProjectAction::Sections | ProjectAction::DragFit
                    )
                ) =>
            {
                command.apply = true
            }
            Some("--keep") if command.mode == Mode::Project(ProjectAction::Sections) => {
                let id = value(&mut args, "--keep")?;
                command.keep.push(id.to_string_lossy().into_owned())
            }
            Some("--allow-core") if command.mode == Mode::Project(ProjectAction::Optimize) => {
                let zone = value(&mut args, "--allow-core")?;
                command.allow_core.push(zone.to_string_lossy().into_owned())
            }
            Some("--list-variables") if command.mode == Mode::Project(ProjectAction::Optimize) => {
                command.list_variables = true
            }
            Some("--json") if command.mode == Mode::Project(ProjectAction::Optimize) => {
                command.format = Some(Format::Json)
            }
            Some("--json") if command.mode == Mode::Project(ProjectAction::Modes) => {
                command.format = Some(Format::Json)
            }
            Some("--count") if command.mode == Mode::Project(ProjectAction::Modes) => {
                let text = value(&mut args, "--count")?;
                command.modes_count = Some(
                    text.to_str()
                        .and_then(|t| t.parse().ok())
                        .filter(|&n: &usize| n > 0)
                        .ok_or_else(|| "--count erwartet eine positive ganze Zahl".to_string())?,
                );
            }
            Some("--mass-case")
                if matches!(
                    command.mode,
                    Mode::Project(
                        ProjectAction::Modes
                            | ProjectAction::Stability
                            | ProjectAction::Performance
                    )
                ) =>
            {
                command.mass_case = Some(
                    value(&mut args, "--mass-case")?
                        .to_string_lossy()
                        .into_owned(),
                );
            }
            Some("--half") if command.mode == Mode::Project(ProjectAction::Modes) => {
                use mulabit_core::project::modes::HalfModel;
                command.half = Some(match value(&mut args, "--half")?.to_str() {
                    Some("symmetric") => HalfModel::Symmetric,
                    Some("antisymmetric") => HalfModel::Antisymmetric,
                    _ => return Err("--half erwartet symmetric oder antisymmetric".to_string()),
                });
            }
            Some("--lumped") if command.mode == Mode::Project(ProjectAction::Modes) => {
                command.lumped = true
            }
            Some("--control-surfaces") if command.mode == Mode::Project(ProjectAction::Modes) => {
                use mulabit_core::project::model::ControlSurfaceModel;
                command.control_surfaces =
                    Some(match value(&mut args, "--control-surfaces")?.to_str() {
                        Some("rigid") => ControlSurfaceModel::Rigid,
                        Some("hinged") => ControlSurfaceModel::Hinged,
                        _ => {
                            return Err("--control-surfaces erwartet rigid oder hinged".to_string())
                        }
                    });
            }
            Some("--bdf") if command.mode == Mode::Project(ProjectAction::Modes) => {
                command.bdf = Some(value(&mut args, "--bdf")?.into())
            }
            Some("--template") if command.mode == Mode::Project(ProjectAction::New) => {
                let key = value(&mut args, "--template")?;
                let template = Template::ALL
                    .into_iter()
                    .find(|t| key.to_str() == Some(t.key()));
                command.new_project.template = Some(template.ok_or_else(|| {
                    format!(
                        "unbekannte Vorlage {} (bekannt: {})",
                        key.to_string_lossy(),
                        Template::ALL.map(Template::key).join(", ")
                    )
                })?);
            }
            Some("--name") if command.mode == Mode::Project(ProjectAction::New) => {
                let name = value(&mut args, "--name")?;
                command.new_project.name = Some(name.to_string_lossy().into_owned())
            }
            Some(option)
                if command.mode == Mode::Project(ProjectAction::New)
                    && START_VALUE_OPTIONS.iter().any(|(o, _)| *o == option) =>
            {
                let (option, field) = (START_VALUE_OPTIONS.into_iter())
                    .find(|(o, _)| *o == option)
                    .expect("checked by the guard");
                let text = value(&mut args, option)?;
                let number = text.to_str().and_then(|t| t.parse().ok());
                let number = number.ok_or_else(|| {
                    format!(
                        "{option} erwartet eine Zahl mit Dezimalpunkt (gefunden: {})",
                        text.to_string_lossy()
                    )
                })?;
                command.new_project.numbers.insert(field, number);
            }
            Some("--out") if matches!(command.mode, Mode::Project(_)) => {
                command.out_dir = Some(value(&mut args, "--out")?.into())
            }
            Some("--input") | Some("--input-schema") if command.mode == Mode::Schema => {
                command.schema = SchemaKind::Input
            }
            Some("--output-schema") if command.mode == Mode::Schema => {
                command.schema = SchemaKind::Output
            }
            Some("--project") if command.mode == Mode::Schema => {
                command.schema = SchemaKind::Project
            }
            Some("--project-run") if command.mode == Mode::Schema => {
                command.schema = SchemaKind::ProjectRun
            }
            Some("--project-optimization") if command.mode == Mode::Schema => {
                command.schema = SchemaKind::ProjectOptimization
            }
            Some("--library") if command.mode == Mode::Schema => {
                command.schema = SchemaKind::Library
            }
            Some("--library") if matches!(command.mode, Mode::Library(_) | Mode::Project(_)) => {
                command
                    .libraries
                    .push(value(&mut args, "--library")?.into())
            }
            Some("--on-clash") if command.mode == Mode::Library(LibraryAction::Import) => {
                use mulabit_core::project::library::ClashPolicy;
                let policy = value(&mut args, "--on-clash")?;
                command.on_clash = Some(match policy.to_str() {
                    Some("rename") => ClashPolicy::Rename,
                    Some("skip") => ClashPolicy::Skip,
                    _ => {
                        return Err(format!(
                            "unbekannte Namenskollision-Regel {} (rename oder skip)",
                            policy.to_string_lossy()
                        ))
                    }
                });
            }
            Some("--help") | Some("-h") => command.help = true,
            Some("--version") | Some("-V") => command.version = true,
            Some(option) if option.starts_with("--") => {
                return Err(format!("unbekannte Option {option}"))
            }
            _ => command.files.push(arg),
        }
    }
    let missing = command.new_project.missing();
    match command.mode {
        Mode::Schema if !command.files.is_empty() || command.format.is_some() => {
            return Err("schema erwartet keine Eingabedatei und kein --format".to_string())
        }
        Mode::Convert if command.files.is_empty() || command.files.len() > 2 => {
            return Err("convert erwartet <eingabe> [<ausgabe>]".to_string())
        }
        Mode::Convert if command.output.is_some() => {
            return Err("convert: Ausgabedatei als zweites Argument angeben".to_string())
        }
        Mode::Run | Mode::Schema | Mode::Project(_) | Mode::Library(_)
            if command.to.is_some() || command.no_dat_lines =>
        {
            return Err("--to und --no-dat-lines gibt es nur bei convert".to_string())
        }
        Mode::Schema | Mode::Convert | Mode::Library(_) if command.strict => {
            return Err("--strict gibt es nur bei run und project".to_string())
        }
        Mode::Project(_) if command.files.len() != 1 => {
            return Err("project erwartet genau eine Projektdatei".to_string())
        }
        Mode::Project(ProjectAction::New)
            if command.output.is_some() || command.format.is_some() =>
        {
            return Err(
                "project new: die neue Datei ohne --output angeben, kein --format".to_string(),
            )
        }
        Mode::Project(ProjectAction::New) if missing.is_some() => {
            return Err(format!(
                "project new erwartet {}",
                missing.expect("checked by the guard")
            ))
        }
        Mode::Project(ProjectAction::Build) if command.out_dir.is_none() => {
            return Err("project build erwartet --out <verzeichnis>".to_string())
        }
        Mode::Project(action) if action != ProjectAction::Build && command.out_dir.is_some() => {
            return Err("--out gibt es nur bei project build".to_string())
        }
        Mode::Library(LibraryAction::List) if !command.files.is_empty() => {
            return Err("library list erwartet keine weiteren Argumente".to_string())
        }
        Mode::Library(LibraryAction::Show) if command.files.len() != 1 => {
            return Err("library show erwartet genau einen Namen".to_string())
        }
        Mode::Library(LibraryAction::Import) if command.files.len() < 2 => {
            return Err(
                "library import erwartet <projekt.json> und mindestens einen Namen".to_string(),
            )
        }
        Mode::Library(action) if action != LibraryAction::Show && command.format.is_some() => {
            return Err("--format gibt es bei library nur fuer show".to_string())
        }
        Mode::Library(_) if command.output.is_some() => {
            return Err("--output gibt es bei library nicht".to_string())
        }
        _ => {}
    }
    Ok(command)
}

/// Diagnostics and margins of a finished computation; gives the exit code.
#[derive(Debug, Default)]
struct Outcome {
    errors: usize,
    warnings: usize,
    infos: usize,
    /// error diagnostics as text, for stderr
    error_lines: Vec<String>,
    /// warning diagnostics as text, for stderr (`--strict`)
    warning_lines: Vec<String>,
}

/// Severity of a diagnostic, independent of its source.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Level {
    Info,
    Warning,
    Error,
}

impl Outcome {
    fn add(&mut self, level: Level, text: String) {
        match level {
            Level::Info => self.infos += 1,
            Level::Warning => {
                self.warnings += 1;
                self.warning_lines.push(text);
            }
            Level::Error => {
                self.errors += 1;
                self.error_lines.push(text);
            }
        }
    }

    /// Diagnostics of the card reader and the card handlers.
    fn add_cards(&mut self, prefix: &str, diagnostics: &[mulabit_core::input::dlff::Diagnostic]) {
        use mulabit_core::input::dlff::Severity;
        for diagnostic in diagnostics {
            let level = match diagnostic.severity {
                Severity::Info => Level::Info,
                Severity::Warning => Level::Warning,
                Severity::Error => Level::Error,
            };
            self.add_card(prefix, level, diagnostic.line, &diagnostic.message);
        }
    }

    fn add_card(&mut self, prefix: &str, level: Level, line: Option<usize>, message: &str) {
        let label = match level {
            Level::Info => "Hinweis",
            Level::Warning => "Warnung",
            Level::Error => "Fehler",
        };
        let text = match line {
            Some(line) => format!("{prefix}Zeile {line}: {label}: {}", message.trim()),
            None => format!("{prefix}{label}: {}", message.trim()),
        };
        self.add(level, text);
    }

    /// Consistency checks of a project.
    fn add_checks(&mut self, diagnostics: &[mulabit_core::project::checks::CheckDiagnostic]) {
        use mulabit_core::project::checks::CheckSeverity;
        for diagnostic in diagnostics {
            let level = match diagnostic.severity {
                CheckSeverity::Info => Level::Info,
                CheckSeverity::Warning => Level::Warning,
                CheckSeverity::Error => Level::Error,
            };
            self.add(
                level,
                format!(
                    "{}: [{}/{}] {}",
                    diagnostic.severity.label(),
                    diagnostic.component,
                    diagnostic.check,
                    diagnostic.message
                ),
            );
        }
    }

    /// Exit code: the smallest code that applies.
    fn code(&self, command: &Command) -> u8 {
        if self.errors > 0 {
            EXIT_ERRORS
        } else if command.strict && self.warnings > 0 {
            EXIT_WARNINGS
        } else {
            0
        }
    }

    /// Exit code; for a code != 0 the offending diagnostics (`details`) and
    /// a summary line go to stderr.
    fn finish(&self, command: &Command, details: bool) -> ExitCode {
        let code = self.code(command);
        if code == 0 {
            return ExitCode::SUCCESS;
        }
        let mut err = io::stderr().lock();
        if details {
            let mut lines: Vec<&String> = self.error_lines.iter().collect();
            if command.strict {
                lines.extend(&self.warning_lines);
            }
            for line in lines.iter().take(MAX_DETAILS) {
                let _ = writeln!(err, " {line}");
            }
            if lines.len() > MAX_DETAILS {
                let _ = writeln!(err, " ... und {} weitere", lines.len() - MAX_DETAILS);
            }
        }
        let summary = format!(
            " mulabit: Exit-Code {code}: {} Fehler, {} Warnungen, {} Hinweise",
            self.errors, self.warnings, self.infos
        );
        let _ = writeln!(err, "{summary}");
        ExitCode::from(code)
    }
}

/// Writer for the output: the file named by `--output`, or stdout.
fn open_output(output: Option<&Path>) -> io::Result<Box<dyn Write>> {
    Ok(match output {
        Some(path) => Box::new(io::BufWriter::new(std::fs::File::create(path)?)),
        None => Box::new(io::BufWriter::new(io::stdout().lock())),
    })
}

/// Read a file; the error names the file.
fn read_input(path: &Path) -> io::Result<Vec<u8>> {
    std::fs::read(path).map_err(|error| {
        io::Error::new(
            error.kind(),
            format!("kann Eingabe nicht oeffnen: {} ({error})", path.display()),
        )
    })
}

/// A JSON input document, validated.
fn read_json_input(path: &Path) -> io::Result<input_json::InputDocument> {
    let data = read_input(path)?;
    let text = String::from_utf8(data).map_err(|_| {
        io::Error::other(format!("{}: JSON-Eingabe ist kein UTF-8", path.display()))
    })?;
    input_json::from_json(&text).map_err(|errors| {
        io::Error::other(format!(
            "JSON-Eingabe {} ungueltig:\n{errors}",
            path.display()
        ))
    })
}

/// `.dat` deck of a JSON input document.
fn json_deck(path: &Path) -> io::Result<Vec<u8>> {
    let doc = read_json_input(path)?;
    input_json::to_dat(&doc).map_err(|errors| io::Error::other(errors.to_string()))
}

/// Strength margins (RF or MoS) after the reference listing; the outcome of
/// the run.
fn finish_listing(
    run: mulabit_core::aero::cards::ListingRun<Box<dyn Write>>,
    options: &RunOptions,
) -> io::Result<Outcome> {
    let mut out = run.out;
    let strength = &options.params.strength;
    let report = mulabit_core::strength::report(&run.sections, strength);
    if !report.is_empty() {
        out.write_all(report.as_bytes())?;
    }
    out.flush()?;
    let mut outcome = Outcome::default();
    outcome.add_cards("", &run.diagnostics);
    Ok(outcome)
}

/// JSON document of a run.
fn run_json(input: &Path, options: &RunOptions, mut out: Box<dyn Write>) -> io::Result<Outcome> {
    let data = if input_json::is_json_path(input) {
        json_deck(input)?
    } else {
        read_input(input)?
    };
    let results = mulabit_core::aero::cards::run_bytes(data.clone(), options);
    let file = input.to_string_lossy();
    let context = json::RunContext {
        file: &file,
        data: &data,
        params: &options.params,
    };
    out.write_all(json::to_string(&json::build(&results, &context)).as_bytes())?;
    out.flush()?;
    let mut outcome = Outcome::default();
    outcome.add_cards("", &results.diagnostics);
    Ok(outcome)
}

/// `convert`: `.dat` <-> JSON input.
fn convert(command: &Command) -> io::Result<()> {
    let input = PathBuf::from(&command.files[0]);
    let output = command.files.get(1).map(PathBuf::from);
    let from = DeckFormat::of(&input);
    let to = command.to.unwrap_or_else(|| match &output {
        Some(path) => DeckFormat::of(path),
        None if from == DeckFormat::Dat => DeckFormat::Json,
        None => DeckFormat::Dat,
    });
    let mut doc = match from {
        DeckFormat::Dat => input_json::from_dat(&read_input(&input)?),
        DeckFormat::Json => read_json_input(&input)?,
    };
    if command.no_dat_lines {
        input_json::strip_dat_lines(&mut doc);
    }
    let bytes = match to {
        DeckFormat::Json => input_json::to_json(&doc).into_bytes(),
        DeckFormat::Dat => {
            input_json::to_dat(&doc).map_err(|errors| io::Error::other(errors.to_string()))?
        }
    };
    let mut out = open_output(output.as_deref())?;
    out.write_all(&bytes)?;
    out.flush()
}

/// `project optimize`: optimize, print the report (listing or JSON), and
/// with `--apply` save the optimized project (only a feasible design).
fn project_optimize(command: &Command) -> io::Result<ExitCode> {
    use mulabit_core::project::{self, optimizer};
    let path = PathBuf::from(&command.files[0]);
    let text = std::fs::read_to_string(&path)
        .map_err(|e| io::Error::other(format!("{}: {e}", path.display())))?;
    let mut input = project::from_json(&text)
        .map_err(|e| io::Error::other(format!("project {} invalid:\n{e}", path.display())))?;
    let source = path.file_name().map_or_else(
        || path.display().to_string(),
        |n| n.to_string_lossy().into_owned(),
    );
    if command.list_variables {
        let mut out = open_output(command.output.as_deref())?;
        out.write_all(variable_list(&input).as_bytes())?;
        out.flush()?;
        return Ok(Outcome::default().finish(command, true));
    }
    optimizer::allow_cores(&mut input, &command.allow_core);
    let errors: Vec<String> = project::validate(&input)
        .iter()
        .map(ToString::to_string)
        .collect();
    if !errors.is_empty() {
        return Err(io::Error::other(format!(
            "--allow-core:\n{}",
            errors.join("\n")
        )));
    }
    let mut last_component = String::new();
    let mut observer = |p: &optimizer::Progress| {
        if p.component != last_component {
            last_component = p.component.clone();
            if !last_component.is_empty() {
                eprintln!(" Optimierung: {} ...", last_component);
            }
        }
        true
    };
    let result = optimizer::optimize(&input, &source, &mut observer).map_err(io::Error::other)?;
    let text = match command.format.unwrap_or(Format::Listing) {
        Format::Listing => optimizer::report::to_listing(&result.report),
        Format::Json => optimizer::to_json(&result.report),
    };
    let mut out = open_output(command.output.as_deref())?;
    out.write_all(text.as_bytes())?;
    out.flush()?;
    let mut outcome = Outcome::default();
    for (component, limits) in result.report.limited_components() {
        outcome.add(
            Level::Warning,
            format!(
                "Warnung: {component} nicht konvergiert, Grenze erreicht ({}); in „optimizer“ erhöhen oder mit --apply übernehmen und erneut starten",
                limits.join(", ")
            ),
        );
    }
    if command.apply {
        if result.report.feasible {
            let backup = project::save(&result.project, &path).map_err(io::Error::other)?;
            let webs = result
                .report
                .webs
                .iter()
                .filter(|w| w.position_optimized_pct != w.position_initial_pct)
                .count();
            eprintln!(
                " Projekt {} aktualisiert ({} Stapel, {} Stegpositionen, {} Verjüngungen){}",
                path.display(),
                result.report.stacks.len(),
                webs,
                result.report.tapers.len(),
                backup.map_or(String::new(), |b| format!(
                    ", vorherige Datei: {}",
                    b.display()
                ))
            );
        } else {
            outcome.add(
                Level::Error,
                "Fehler: optimierter Entwurf erfüllt nicht alle Nebenbedingungen; Projekt nicht geändert".into(),
            );
        }
    }
    Ok(outcome.finish(command, true))
}

/// `project sections`: section values from the contours beside the entered
/// ones; `--apply` enters them.
fn project_sections(command: &Command) -> io::Result<ExitCode> {
    use mulabit_core::project::{self, section_values};
    let path = PathBuf::from(&command.files[0]);
    let text = std::fs::read_to_string(&path)
        .map_err(|e| io::Error::other(format!("{}: {e}", path.display())))?;
    let mut input = project::from_json(&text)
        .map_err(|e| io::Error::other(format!("project {} invalid:\n{e}", path.display())))?;
    let results = section_values::compute(&input).map_err(io::Error::other)?;
    let changes = section_values::changes(&results);
    if let Some(id) = command
        .keep
        .iter()
        .find(|id| changes.iter().all(|c| c.id() != **id))
    {
        let known: Vec<String> = changes.iter().map(|c| c.id()).collect();
        return Err(io::Error::other(format!(
            "--keep: Wert {id} nicht gefunden; vorhanden: {}",
            known.join(", ")
        )));
    }
    let mut out = open_output(command.output.as_deref())?;
    out.write_all(section_values::to_listing(&results).as_bytes())?;
    out.flush()?;
    if command.apply {
        section_values::apply_except(&mut input, &results, &command.keep);
        let backup = project::save(&input, &path).map_err(io::Error::other)?;
        eprintln!(
            " Projekt {} aktualisiert{}",
            path.display(),
            backup.map_or(String::new(), |b| format!(
                ", vorherige Datei: {}",
                b.display()
            ))
        );
    }
    let mut outcome = Outcome::default();
    for result in results.iter().filter(|r| !r.reliable()) {
        outcome.add(
            Level::Warning,
            format!(
                "Warnung: {}: Profilwerte teils nicht verlässlich, bitte prüfen",
                result.component.label()
            ),
        );
    }
    let strong = changes.iter().filter(|c| c.applied && c.differs_strongly());
    for change in strong.filter(|c| !command.keep.contains(&c.id())) {
        outcome.add(
            Level::Warning,
            format!(
                "Warnung: {} weicht stark vom eingetragenen Wert ab{}; eine bewusste \
                 Schätzung bleibt mit --keep {}",
                change.id(),
                if command.apply {
                    " und wurde ersetzt"
                } else {
                    ""
                },
                change.id()
            ),
        );
    }
    // `finish` names warnings only with --strict; here they decide whether
    // the values may be entered
    if !command.strict {
        for line in &outcome.warning_lines {
            eprintln!(" {line}");
        }
    }
    Ok(outcome.finish(command, true))
}

/// `project stability`: derivatives and flight modes of the rigid airplane in
/// level flight at VC with a mass case (the first without `--mass-case`);
/// mass, centre of gravity and inertia from the stick model.
fn project_stability(command: &Command) -> io::Result<ExitCode> {
    use mulabit_core::project::{self, drag, flight_modes, modes, stability, summary};
    let path = PathBuf::from(&command.files[0]);
    let built = project::load(&path).map_err(io::Error::other)?;
    let input = &built.project;
    let index = match &command.mass_case {
        Some(name) => input.mass_cases.iter().position(|c| &c.name == name),
        None => Some(0),
    }
    .ok_or_else(|| io::Error::other("Massenfall nicht gefunden"))?;
    let speed_kmh = input
        .speeds_kmh
        .get("VC")
        .copied()
        .ok_or_else(|| io::Error::other("speeds_kmh.VC fehlt"))?;
    let options = RunOptions {
        params: project::params(input),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    let modes_options = modes::ModesOptions {
        mass_case: Some(input.mass_cases[index].name.clone()),
        ..Default::default()
    };
    let stick = modes::build_model(&built, &runs, &modes_options).map_err(io::Error::other)?;
    let (mass_kg, cg) = stick
        .model
        .mass_properties()
        .map_err(|e| io::Error::other(e.to_string()))?;
    let inertia = stick
        .model
        .inertia_about_cg()
        .map_err(|e| io::Error::other(e.to_string()))?;
    // VC equivalent: true speed at the cruise altitude
    let altitude_m = input
        .performance
        .as_ref()
        .map_or(0.0, |p| p.cruise_altitude_m);
    let density = mulabit_core::consts::isa_density(altitude_m);
    let speed_m_s = speed_kmh / 3.6 * (mulabit_core::consts::isa_density(0.0) / density).sqrt();
    let lift_coefficient = mass_kg * mulabit_core::consts::G0
        / (0.5 * density * speed_m_s * speed_m_s * built.derived.wing.area_m2);
    let derivatives = stability::compute_about(input, (cg[0], Some(cg[2])), lift_coefficient)
        .ok_or_else(|| io::Error::other("kein Wirbelgitter"))?;
    let state = flight_modes::State {
        mass_kg,
        inertia_kg_m2: [inertia[0][0], inertia[1][1], inertia[2][2]],
        // the tensor holds -INT x z dm in x aft, z up; Etkin wants INT x z dm
        // in x forward, z down, the same product
        product_xz_kg_m2: -inertia[0][2],
        speed_m_s,
        density_kg_m3: density,
        drag: None,
    };
    // entered polar first, else the one computed from the parts
    let mut polar_listing = String::new();
    let state = match input.aerodynamics.drag {
        Some(d) => flight_modes::State {
            drag: Some((d.zero_lift, d.oswald_factor)),
            ..state
        },
        None => match drag::compute(input, lift_coefficient, speed_kmh) {
            Ok(polar) => {
                polar_listing = drag::to_listing(&polar);
                flight_modes::State {
                    drag: drag::as_parabola(
                        &polar,
                        4.0 * built.derived.wing.half_span_m * built.derived.wing.half_span_m
                            / built.derived.wing.area_m2,
                    ),
                    ..state
                }
            }
            Err(e) => {
                polar_listing = format!("\n Widerstand nicht gerechnet: {e}\n");
                state
            }
        },
    };
    let modes = flight_modes::compute(&derivatives, &state);
    let mut out = open_output(command.output.as_deref())?;
    writeln!(
        out,
        " Massenfall {}, Masse des Stabmodells {mass_kg:.1} kg, VC {speed_kmh:.0} km/h (EAS), \
         Höhe {altitude_m:.0} m\n \
         Trägheitsmomente um den Schwerpunkt [kg m²]: Ixx {:.0}, Iyy {:.0}, Izz {:.0}, Ixz {:.0}",
        input.mass_cases[index].name,
        state.inertia_kg_m2[0],
        state.inertia_kg_m2[1],
        state.inertia_kg_m2[2],
        state.product_xz_kg_m2
    )?;
    out.write_all(stability::to_listing(&derivatives).as_bytes())?;
    out.write_all(polar_listing.as_bytes())?;
    out.write_all(flight_modes::to_listing(&modes).as_bytes())?;
    if let Some(beta) = &derivatives.beta_without_fuselage {
        let alone = flight_modes::compute_with_beta(&derivatives, &state, beta);
        out.write_all(
            flight_modes::lateral_listing(
                &alone,
                "mit den Beiwerten des Schiebewinkels ohne Rumpf:",
            )
            .as_bytes(),
        )?;
    }
    out.flush()?;
    Ok(Outcome::default().finish(command, true))
}

/// `project performance`: performance of a mass case (the first without
/// `--mass-case`).
fn project_performance(command: &Command) -> io::Result<ExitCode> {
    use mulabit_core::project::{self, performance};
    let path = PathBuf::from(&command.files[0]);
    let built = project::load(&path).map_err(io::Error::other)?;
    let input = &built.project;
    let index = match &command.mass_case {
        Some(name) => input.mass_cases.iter().position(|c| &c.name == name),
        None => Some(0),
    }
    .ok_or_else(|| io::Error::other("Massenfall nicht gefunden"))?;
    let result = performance::compute(input, index).map_err(io::Error::other)?;
    let mut out = open_output(command.output.as_deref())?;
    out.write_all(performance::to_listing(&result).as_bytes())?;
    out.flush()?;
    Ok(Outcome::default().finish(command, true))
}

/// `project drag-fit`: shares of the drag penalty from the measured points;
/// `--apply` enters them.
fn project_drag_fit(command: &Command) -> io::Result<ExitCode> {
    use mulabit_core::project::{self, drag_fit};
    let path = PathBuf::from(&command.files[0]);
    let text = std::fs::read_to_string(&path)
        .map_err(|e| io::Error::other(format!("{}: {e}", path.display())))?;
    let mut input = project::from_json(&text)
        .map_err(|e| io::Error::other(format!("project {} invalid:\n{e}", path.display())))?;
    let fit = drag_fit::compute(&input).map_err(io::Error::other)?;
    let mut out = open_output(command.output.as_deref())?;
    out.write_all(drag_fit::to_listing(&fit).as_bytes())?;
    out.flush()?;
    if command.apply {
        drag_fit::apply(&mut input, &fit);
        let backup = project::save(&input, &path).map_err(io::Error::other)?;
        eprintln!(
            " Projekt {} aktualisiert{}",
            path.display(),
            backup.map_or(String::new(), |b| format!(
                ", vorherige Datei: {}",
                b.display()
            ))
        );
    }
    Ok(Outcome::default().finish(command, true))
}

/// `project stall`: maximum lift and first stall beside the entered values.
fn project_maximum_lift(command: &Command) -> io::Result<ExitCode> {
    use mulabit_core::project::{self, maximum_lift};
    let path = PathBuf::from(&command.files[0]);
    let text = std::fs::read_to_string(&path)
        .map_err(|e| io::Error::other(format!("{}: {e}", path.display())))?;
    let input = project::from_json(&text)
        .map_err(|e| io::Error::other(format!("project {} invalid:\n{e}", path.display())))?;
    let results = maximum_lift::compute(&input).map_err(io::Error::other)?;
    let mut out = open_output(command.output.as_deref())?;
    out.write_all(maximum_lift::to_listing(&results.found).as_bytes())?;
    out.flush()?;
    let mut outcome = Outcome::default();
    for text in results.missing {
        outcome.add(Level::Warning, format!("Warnung: {text}"));
    }
    Ok(outcome.finish(command, true))
}

/// `project optimize --list-variables`: every selectable design variable
/// with its id, active or inactive (and why).
fn variable_list(project: &mulabit_core::project::Project) -> String {
    use mulabit_core::project::optimizer::selection;
    let catalog = selection::catalog(project);
    let mut text = String::from(" Entwurfsvariablen (aktiv = [x]; optimizer.inactive_variables)\n");
    let mut component = "";
    for e in &catalog {
        if e.component != component {
            component = &e.component;
            let (active, total) = selection::component_counts(&catalog, component);
            text.push_str(&format!("\n {component}: aktiv {active}/{total}\n"));
        }
        let reason = if let Some(b) = &e.blocked {
            format!("  ({b})")
        } else if e.zone_fixed {
            "  (optimizer.fixed_zones)".to_string()
        } else {
            String::new()
        };
        text.push_str(&format!(
            "   [{}] {:<44} {}{reason}\n",
            if e.active() { 'x' } else { ' ' },
            e.id,
            e.label
        ));
    }
    text
}

/// `project build|run|check`.
fn project(command: &Command, action: ProjectAction) -> io::Result<ExitCode> {
    use mulabit_core::project::{self, checks::CheckSeverity, summary};
    if action == ProjectAction::New {
        return project_new(command);
    }
    if action == ProjectAction::Sections {
        return project_sections(command);
    }
    if action == ProjectAction::MaximumLift {
        return project_maximum_lift(command);
    }
    if action == ProjectAction::Stability {
        return project_stability(command);
    }
    if action == ProjectAction::Performance {
        return project_performance(command);
    }
    if action == ProjectAction::DragFit {
        return project_drag_fit(command);
    }
    if action == ProjectAction::Optimize {
        return project_optimize(command);
    }
    let path = PathBuf::from(&command.files[0]);
    let mut built = project::load(&path).map_err(io::Error::other)?;
    if action != ProjectAction::Build {
        let libraries = load_libraries(command)?;
        built.diagnostics.extend(project::library::changed_entries(
            built.input_project(),
            &libraries,
        ));
    }
    let mut outcome = Outcome::default();
    outcome.add_checks(&built.diagnostics);
    // build and check already print the check diagnostics
    let mut details = false;
    match action {
        ProjectAction::Build => {
            let dir = command.out_dir.as_deref().expect("checked by parse");
            for written in project::write_decks(&built, dir)? {
                println!("{}", written.display());
            }
            for diagnostic in &built.diagnostics {
                if diagnostic.severity != CheckSeverity::Info {
                    eprintln!(
                        " {}: [{}/{}] {}",
                        diagnostic.severity.label(),
                        diagnostic.component,
                        diagnostic.check,
                        diagnostic.message
                    );
                }
            }
        }
        ProjectAction::Check => {
            for diagnostic in &built.diagnostics {
                println!(
                    " {:<8} [{}/{}] {}",
                    diagnostic.severity.label(),
                    diagnostic.component,
                    diagnostic.check,
                    diagnostic.message
                );
            }
        }
        ProjectAction::New
        | ProjectAction::Optimize
        | ProjectAction::Sections
        | ProjectAction::MaximumLift
        | ProjectAction::Stability
        | ProjectAction::Performance
        | ProjectAction::DragFit => {
            unreachable!("handled by their own functions")
        }
        ProjectAction::Modes => {
            use mulabit_core::modal::MassFormulation;
            use mulabit_core::project::modes;
            let options = RunOptions {
                params: project::params(&built.project),
                ..Default::default()
            };
            let runs = summary::run_decks(&built, &options);
            let modes_options = modes::ModesOptions {
                elastic_modes: command.modes_count.unwrap_or(modes::DEFAULT_ELASTIC_MODES),
                mass_case: command.mass_case.clone(),
                half: command.half.unwrap_or_default(),
                mass_formulation: if command.lumped {
                    MassFormulation::Lumped
                } else {
                    MassFormulation::Consistent
                },
                control_surfaces: command.control_surfaces,
                ..Default::default()
            };
            if let Some(name) = &modes_options.mass_case {
                if !built.project.mass_cases.iter().any(|c| &c.name == name) {
                    return Err(io::Error::other(format!(
                        "Massenfall \"{name}\" nicht im Projekt"
                    )));
                }
            }
            let report = modes::evaluate(&built, &runs, &modes_options);
            if report.modes.is_empty() {
                for note in &report.notes {
                    outcome.add_card("[modes] ", Level::Error, None, note);
                }
            }
            if let Some(path) = &command.bdf {
                let stick =
                    modes::build_model(&built, &runs, &modes_options).map_err(io::Error::other)?;
                let count = modes_options.elastic_modes
                    + if modes_options.half == modes::HalfModel::Full {
                        6
                    } else {
                        3
                    };
                let deck =
                    mulabit_core::modal::bdf::write(&stick.model, &built.project.name, count)
                        .map_err(|e| io::Error::other(e.to_string()))?;
                std::fs::write(path, deck)?;
            }
            details = true;
            let text = match command.format.unwrap_or(Format::Listing) {
                Format::Listing => modes::to_listing(&report),
                Format::Json => {
                    let mut text =
                        serde_json::to_string_pretty(&report).expect("modes report serializes");
                    text.push('\n');
                    text
                }
            };
            let mut out = open_output(command.output.as_deref())?;
            out.write_all(text.as_bytes())?;
            out.flush()?;
        }
        ProjectAction::Run => {
            let options = RunOptions {
                params: project::params(&built.project),
                ..Default::default()
            };
            let runs = summary::run_decks(&built, &options);
            let document = summary::summarize(&built, &runs, &path.to_string_lossy());
            details = true;
            for run in &runs {
                let prefix = format!("[{}] ", run.deck.deck_name);
                for diagnostic in &run.output.diagnostics {
                    let level = match diagnostic.severity {
                        json::SeverityOut::Info => Level::Info,
                        json::SeverityOut::Warning => Level::Warning,
                        json::SeverityOut::Error => Level::Error,
                    };
                    outcome.add_card(&prefix, level, diagnostic.line, &diagnostic.message);
                }
            }
            let text = match command.format.unwrap_or(Format::Listing) {
                Format::Listing => summary::to_listing(&document),
                Format::Json => summary::to_json(&document),
            };
            let mut out = open_output(command.output.as_deref())?;
            out.write_all(text.as_bytes())?;
            out.flush()?;
        }
    }
    Ok(outcome.finish(command, details))
}

/// `project new`: a template scaled to span and take-off mass.
fn project_new(command: &Command) -> io::Result<ExitCode> {
    use mulabit_core::project;
    let options = &command.new_project;
    let path = PathBuf::from(&command.files[0]);
    if path.exists() {
        return Err(io::Error::other(format!(
            "{} gibt es schon und wird nicht ersetzt",
            path.display()
        )));
    }
    let template = options.template.expect("checked by parse");
    let number = |field: &str| options.numbers.get(field).copied();
    let mut values = StartValues::preset(
        template,
        number("span_m").expect("checked by parse"),
        number("take_off_mass_kg").expect("checked by parse"),
    )
    .with_entered(&EnteredValues {
        power_kw: number("power_kw"),
        vc_kmh: number("vc_kmh"),
        vd_kmh: number("vd_kmh"),
        vf_kmh: number("vf_kmh"),
        n_positive: number("n_positive"),
        n_negative: number("n_negative"),
    });
    values.name = options.name.clone().expect("checked by parse");
    values.file_stem = (path.file_stem()).map_or(String::new(), |s| s.to_string_lossy().into());
    let project = new_project::create(&values).map_err(|mut errors| {
        // the start values under the names of their options
        for error in &mut errors.0 {
            let mut known = START_VALUE_OPTIONS.iter();
            if let Some((option, _)) = known.find(|(_, field)| *field == error.path) {
                error.path = option.to_string();
            }
        }
        io::Error::other(errors.to_string())
    })?;
    let source = path.file_name().map(|n| n.to_string_lossy());
    let built = project::build(&project, &source.unwrap_or_default())
        .map_err(|errors| io::Error::other(errors.to_string()))?;
    project::save(&project, &path).map_err(io::Error::other)?;
    println!(" {}: {}", path.display(), project.name);
    println!(
        " Vorlage {}: {} m Spannweite, {} kg Abflugmasse",
        template.label(),
        template.span_m(),
        template.take_off_mass_kg()
    );
    println!(
        " Startwerte: {} m, {} kg, {} kW",
        values.span_m, values.take_off_mass_kg, values.power_kw
    );
    let flap_speed = (values.vf_kmh).map_or(String::new(), |vf| format!(", VF {vf}"));
    println!(
        " VC {}, VD {}{flap_speed} km/h; n {} / {}",
        values.vc_kmh, values.vd_kmh, values.n_positive, values.n_negative
    );
    println!(" Alle nicht eingegebenen Werte sind Annahmen aus der Skalierung und zu ersetzen.");
    println!(
        " Insassen (bis {} kg) wie in der Vorlage; Lagenzahlen der Vorlage: für die neue Größe \
         nicht nachgewiesen.",
        template.occupants_kg()
    );
    let mut outcome = Outcome::default();
    outcome.add_checks(&built.diagnostics);
    for line in outcome.error_lines.iter().chain(&outcome.warning_lines) {
        eprintln!(" {line}");
    }
    Ok(outcome.finish(command, false))
}

/// The public library and the user libraries of `--library`; an
/// unreadable user library is an input error.
fn load_libraries(
    command: &Command,
) -> io::Result<Vec<mulabit_core::project::library::LoadedLibrary>> {
    let (libraries, problems) = mulabit_core::project::library::load_all(&command.libraries);
    if !problems.is_empty() {
        return Err(io::Error::other(problems.join("\n")));
    }
    Ok(libraries)
}

/// Number text with a fixed number of decimals.
fn fixed(value: f64, decimals: usize) -> String {
    format!("{value:.decimals$}")
}

/// Text of a wood catalogue record (`library show`): species, moisture
/// basis, value basis, page reference, the transcribed values in the
/// source's units with MPa, notes.
fn wood_record_text(record: &mulabit_core::project::library::WoodData) -> String {
    let mut lines = vec![
        format!(
            " Holz: {}, {}{}",
            record.species,
            record.product.label(),
            record
                .grade
                .as_deref()
                .map_or(String::new(), |g| format!(", {g}"))
        ),
        format!(
            " Bezugsfeuchte u = {} %, Werte: {}",
            record.reference_moisture_pct,
            record.value_basis.label()
        ),
        format!(" Fundstelle: {}", record.reference),
    ];
    for (key, unit, label) in mulabit_core::wood::WOOD_VALUE_KEYS {
        let Some(value) = record.values.get(*key) else {
            continue;
        };
        let si = if mulabit_core::wood::is_stress_key(key) {
            format!(
                " = {} MPa",
                fixed(value * mulabit_core::wood::KGF_PER_CM2_TO_MPA, 2)
            )
        } else {
            String::new()
        };
        lines.push(format!("   {label:<56} {value:>9} {unit}{si}"));
    }
    for note in &record.notes {
        lines.push(format!(" Hinweis: {note}"));
    }
    lines.join("\n")
}

/// `library list|show|import`.
fn library(command: &Command, action: LibraryAction) -> io::Result<ExitCode> {
    use mulabit_core::project::library::{self, ClashPolicy, EntryKind};
    let libraries = load_libraries(command)?;
    let mut out = io::stdout().lock();
    match action {
        LibraryAction::List => {
            for loaded in &libraries {
                let lib = &loaded.library;
                let origin = loaded
                    .path
                    .as_ref()
                    .map_or_else(|| "eingebaut".to_string(), |p| p.display().to_string());
                writeln!(out, " {} – {} ({origin})", loaded.file_name, lib.name)?;
                for ply in &lib.laminates.ply_materials {
                    let fibre = lib.fibre(&ply.name).map_or("–", |f| f.label());
                    let form = ply.form.label();
                    writeln!(
                        out,
                        "   Lage  {:<28} {fibre:<11} {form:<9} {:>6} mm  {}",
                        ply.name,
                        fixed(ply.ply_thickness_mm, 3),
                        ply.label.as_deref().unwrap_or("")
                    )?;
                }
                for core in &lib.laminates.core_materials {
                    let kind = match core.kind {
                        mulabit_core::project::CoreKind::Foam => "Schaum",
                        mulabit_core::project::CoreKind::Honeycomb => "Waben",
                    };
                    writeln!(
                        out,
                        "   Kern  {:<28} {kind:<11} {:>4} kg/m³  {}",
                        core.name,
                        core.density_kg_per_m3,
                        core.label.as_deref().unwrap_or("")
                    )?;
                }
                for record in lib.wood.iter().filter(|w| lib.ply(&w.name).is_none()) {
                    writeln!(
                        out,
                        "   Holz  {:<28} {:<11} {:<9} u = {} %  nur Kenndaten ({})",
                        record.name,
                        record.species,
                        record.product.label(),
                        record.reference_moisture_pct,
                        record.grade.as_deref().unwrap_or("–")
                    )?;
                }
                for stack in &lib.laminates.stacks {
                    let zone = lib.standard(&stack.name).map_or("–", |s| s.zone.label());
                    let preview = library::stack_preview(&lib.laminates, stack);
                    writeln!(
                        out,
                        "   Stapel {:<27} {zone:<20} {} mm  {} kg/m²",
                        stack.name,
                        preview
                            .as_ref()
                            .map_or("–".into(), |p| fixed(p.thickness_mm, 2)),
                        preview
                            .as_ref()
                            .map_or("–".into(), |p| fixed(p.areal_mass_kg_per_m2, 3)),
                    )?;
                }
            }
        }
        LibraryAction::Show => {
            let name = command.files[0].to_string_lossy();
            let (loaded, kind, entry) =
                library::resolve(&libraries, &name).map_err(io::Error::other)?;
            let lib = &loaded.library;
            let json = command.format == Some(Format::Json);
            let text = match kind {
                EntryKind::Ply => {
                    let ply = lib.ply(&entry).expect("resolved");
                    let wood = lib.wood_data(&entry);
                    if json {
                        match wood {
                            Some(record) => serde_json::to_string_pretty(&serde_json::json!({
                                "ply_material": ply,
                                "wood": record,
                            }))?,
                            None => serde_json::to_string_pretty(ply)?,
                        }
                    } else {
                        let s = &ply.strength;
                        let wood_text = wood.map_or_else(String::new, |record| {
                            format!("\n{}", wood_record_text(record))
                        });
                        format!(
                            " Lagenwerkstoff {} ({}#{})\n {}\n Quelle: {}\n Faser: {}, Form: {:?}\n E1 = {} MPa, E2 = {} MPa, G12 = {} MPa, nu12 = {}\n Dichte {} g/cm³, Lagendicke {} mm, Flächenmasse {} kg/m²\n Festigkeit (Bemessungswerte ohne j): Xt = {}, Xc = {}, Yt = {}, Yc = {}, S = {} MPa",
                            ply.name, loaded.file_name, entry,
                            ply.label.as_deref().unwrap_or(""),
                            ply.source.as_deref().unwrap_or("–"),
                            lib.fibre(&ply.name).map_or("–", |f| f.label()),
                            ply.form,
                            ply.e1_mpa, ply.e2_mpa, ply.g12_mpa, ply.nu12,
                            ply.density_g_per_cm3, ply.ply_thickness_mm,
                            fixed(library::ply_areal_mass(ply), 3),
                            s.tension_1_mpa, s.compression_1_mpa, s.tension_2_mpa,
                            s.compression_2_mpa, s.shear_12_mpa
                        ) + &wood_text
                    }
                }
                EntryKind::WoodData => {
                    let record = lib.wood_data(&entry).expect("resolved");
                    if json {
                        serde_json::to_string_pretty(record)?
                    } else {
                        format!(
                            " Holz-Kenndaten {} ({}#{}), kein Lagenwerkstoff\n{}",
                            record.name,
                            loaded.file_name,
                            entry,
                            wood_record_text(record)
                        )
                    }
                }
                EntryKind::Core => {
                    let core = lib.core(&entry).expect("resolved");
                    if json {
                        serde_json::to_string_pretty(core)?
                    } else {
                        format!(
                            " Kernwerkstoff {} ({}#{})\n {}\n Quelle: {}\n Art: {:?}, Dichte {} kg/m³\n G_xz = {} MPa, G_yz = {} MPa, E (Ebene) = {} MPa, G (Ebene) = {} MPa\n Schubfestigkeit τ_xz (L) = {} MPa, τ_yz (W) = {} MPa, Druckfestigkeit {} MPa (Bemessungswerte ohne j)",
                            core.name, loaded.file_name, entry,
                            core.label.as_deref().unwrap_or(""),
                            core.source.as_deref().unwrap_or("–"),
                            core.kind, core.density_kg_per_m3,
                            core.shear_modulus_xz_mpa, core.shear_modulus_yz_mpa,
                            core.e_in_plane_mpa, core.g_in_plane_mpa,
                            core.shear_strengths_mpa().map_or("–".into(), |v| v[0].to_string()),
                            core.shear_strengths_mpa().map_or("–".into(), |v| v[1].to_string()),
                            core.compressive_strength_mpa.map_or("–".into(), |v| v.to_string()),
                        )
                    }
                }
                EntryKind::Stack => {
                    let stack = lib.stack(&entry).expect("resolved");
                    let standard = lib.standard(&entry);
                    let preview = library::stack_preview(&lib.laminates, stack);
                    if json {
                        serde_json::to_string_pretty(&serde_json::json!({
                            "stack": stack,
                            "standard": standard,
                            "preview": preview,
                        }))?
                    } else {
                        let mut lines = vec![
                            format!(" Stapel {} ({}#{})", stack.name, loaded.file_name, entry),
                            format!(" {}", stack.label.as_deref().unwrap_or("")),
                        ];
                        if let Some(standard) = standard {
                            lines.push(format!(" Zone: {}", standard.zone.label()));
                        }
                        if let Some(p) = &preview {
                            lines.push(format!(
                                " {}, Dicke {} mm, Flächenmasse {} kg/m²",
                                p.construction.label(),
                                fixed(p.thickness_mm, 3),
                                fixed(p.areal_mass_kg_per_m2, 3)
                            ));
                            for (k, row) in p.plies.iter().enumerate() {
                                lines.push(match row.angle_deg {
                                    Some(a) => format!(
                                        "   {:>2}  {:<28} {a:>6}°  × {}  {} mm{}",
                                        k + 1,
                                        row.material,
                                        row.plies.unwrap_or(0.0),
                                        fixed(row.thickness_mm, 3),
                                        if row.fixed { "  (feste Lage)" } else { "" }
                                    ),
                                    None => format!(
                                        "   {:>2}  {:<28} Kern     {} mm",
                                        k + 1,
                                        row.material,
                                        fixed(row.thickness_mm, 3)
                                    ),
                                });
                            }
                            let a = &p.abd;
                            let opt = |v: Option<f64>| v.map_or("–".into(), |v| fixed(v, 0));
                            lines.push(format!(
                                " E_x = {} MPa, E_y = {} MPa, G_xy = {} MPa; Kopplung |B|/(|A| h) = {}, |A16|/A11 = {}",
                                opt(a.e_x_mpa),
                                opt(a.e_y_mpa),
                                opt(a.g_xy_mpa),
                                fixed(a.coupling_ratio, 3),
                                fixed(a.shear_extension_ratio, 3)
                            ));
                        }
                        lines.join("\n")
                    }
                }
            };
            writeln!(out, "{text}")?;
        }
        LibraryAction::Import => {
            let path = PathBuf::from(&command.files[0]);
            let text = std::fs::read_to_string(&path)
                .map_err(|e| io::Error::other(format!("{}: {e}", path.display())))?;
            let mut project = mulabit_core::project::from_json(&text).map_err(|e| {
                io::Error::other(format!("Projekt {} ungueltig:\n{e}", path.display()))
            })?;
            let names: Vec<String> = command.files[1..]
                .iter()
                .map(|n| n.to_string_lossy().into_owned())
                .collect();
            let names: Vec<&str> = names.iter().map(String::as_str).collect();
            let report = library::import(
                &mut project,
                &libraries,
                &names,
                command.on_clash.unwrap_or(ClashPolicy::Rename),
            )
            .map_err(io::Error::other)?;
            for line in report.lines() {
                writeln!(out, " {line}")?;
            }
            if report.changed() == 0 {
                writeln!(out, " Projekt unverändert.")?;
            } else {
                let backup =
                    mulabit_core::project::save(&project, &path).map_err(io::Error::other)?;
                writeln!(
                    out,
                    " {} Einträge übernommen, gespeichert: {}{}",
                    report.changed(),
                    path.display(),
                    backup.map_or(String::new(), |b| format!(" (vorher: {})", b.display()))
                )?;
            }
        }
    }
    out.flush()?;
    Ok(ExitCode::SUCCESS)
}

fn main() -> ExitCode {
    let command = match parse(std::env::args_os().skip(1).collect()) {
        Ok(command) => command,
        Err(message) => {
            eprintln!(" FEHLER: {message}");
            let _ = io::stderr().write_all(USAGE_FULL);
            return ExitCode::from(EXIT_USAGE);
        }
    };
    match execute(command) {
        Ok(code) => code,
        Err(error) => {
            eprintln!(" FEHLER: {error}");
            ExitCode::from(EXIT_INPUT)
        }
    }
}

fn execute(command: Command) -> io::Result<ExitCode> {
    if command.help {
        io::stdout().write_all(USAGE_FULL)?;
        return Ok(ExitCode::SUCCESS);
    }
    if command.version {
        println!("mulabit {}", env!("CARGO_PKG_VERSION"));
        return Ok(ExitCode::SUCCESS);
    }
    match command.mode {
        Mode::Schema => {
            let schema = match command.schema {
                SchemaKind::Input => input_json::schema(),
                SchemaKind::Output => json::schema(),
                SchemaKind::Project => mulabit_core::project::schema(),
                SchemaKind::ProjectRun => mulabit_core::project::summary::schema(),
                SchemaKind::ProjectOptimization => mulabit_core::project::optimizer::schema(),
                SchemaKind::Library => mulabit_core::project::library::schema(),
            };
            let mut out = open_output(command.output.as_deref())?;
            out.write_all(schema.as_bytes())?;
            out.flush()?;
            return Ok(ExitCode::SUCCESS);
        }
        Mode::Convert => {
            convert(&command)?;
            return Ok(ExitCode::SUCCESS);
        }
        Mode::Project(action) => return project(&command, action),
        Mode::Library(action) => return library(&command, action),
        Mode::Run => {}
    }
    let format = command.format.unwrap_or(Format::Listing);
    // as before: the first free argument is the input
    let Some(input) = command.files.first().filter(|arg| !arg.is_empty()) else {
        // as before: usage on stdout, exit code 0
        let mut out = io::stdout().lock();
        out.write_all(USAGE)?;
        out.flush()?;
        return Ok(ExitCode::SUCCESS);
    };
    let input = PathBuf::from(input);
    let options = RunOptions::from_config(command.config.as_deref());
    match format {
        Format::Listing => {
            if input_json::is_json_path(&input) {
                // JSON input: errors on stderr before any listing
                let options = options.map_err(io::Error::other)?;
                let deck = json_deck(&input)?;
                let out = open_output(command.output.as_deref())?;
                let run = mulabit_core::aero::cards::run_data(deck, out, &options)?;
                return Ok(finish_listing(run, &options)?.finish(&command, true));
            }
            let mut out = open_output(command.output.as_deref())?;
            match options {
                Ok(options) => {
                    let run = mulabit_core::aero::cards::run_file(&input, out, &options)?;
                    if !run.input_read {
                        // as before: the error in the listing; also on stderr
                        let mut out = run.out;
                        out.flush()?;
                        eprintln!(" FEHLER: kann Eingabe nicht oeffnen: {}", input.display());
                        return Ok(ExitCode::from(EXIT_INPUT));
                    }
                    Ok(finish_listing(run, &options)?.finish(&command, true))
                }
                Err(error) => {
                    // as before: the error in the listing; also on stderr
                    writeln!(out, " FEHLER: {error}")?;
                    out.flush()?;
                    eprintln!(" FEHLER: {error}");
                    Ok(ExitCode::from(EXIT_INPUT))
                }
            }
        }
        Format::Json => {
            let options = options.map_err(io::Error::other)?;
            if let Err(error) = std::fs::metadata(&input) {
                return Err(io::Error::new(
                    error.kind(),
                    format!("kann Eingabe nicht oeffnen: {} ({error})", input.display()),
                ));
            }
            let outcome = run_json(&input, &options, open_output(command.output.as_deref())?)?;
            Ok(outcome.finish(&command, true))
        }
    }
}
