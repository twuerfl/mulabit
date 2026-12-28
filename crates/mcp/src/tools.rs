//! The MCP tools: definitions (name, description, input schema) and their
//! implementations over the public API of `mulabit-core`.
//!
//! Answers are small by default (governing values, counts, the error and
//! warning diagnostics); details on request (`component`, `include`,
//! `full_output`). Messages of the core (diagnostics, notes) are German
//! and passed through unchanged.

use crate::args::Args;
use crate::pointer::{self, Op};
use mulabit_core::aero::cards::RunOptions;
use mulabit_core::input::json::{self as input_json, InputErrors};
use mulabit_core::output::json as output_json;
use mulabit_core::project::checks::{CheckDiagnostic, CheckSeverity};
use mulabit_core::project::definition_edit::{self, DefinitionError, DefinitionKind};
use mulabit_core::project::library::{self, ClashPolicy, EntryKind, LoadedLibrary};
use mulabit_core::project::new_project::{self, EnteredValues, StartValues, Template};
use mulabit_core::project::{self, modes, optimizer, section_values, summary, Built, Project};
use serde_json::{json, Map, Value};
use std::path::{Path, PathBuf};

// ---------------------------------------------------------------------
// results and errors
// ---------------------------------------------------------------------

/// A successful tool answer: one summary line and the JSON data.
#[derive(Clone, Debug)]
pub struct Answer {
    pub summary: String,
    pub data: Value,
}

/// A structured tool error.
#[derive(Clone, Debug)]
pub struct ToolError {
    /// Machine-readable code (`invalid_arguments`, `io_error`,
    /// `invalid_project`, `build_failed`, `invalid_deck`, `not_found`,
    /// `in_use`, `already_exists`, `invalid_library`, `infeasible`, `modes_failed`,
    /// `sections_failed`).
    pub code: &'static str,
    pub message: String,
    /// Where: argument (`arguments.<name>`), project field path or file.
    pub path: Option<String>,
    /// Further data (e.g. every validation error).
    pub details: Option<Value>,
}

impl ToolError {
    pub fn new(code: &'static str, message: impl Into<String>) -> Self {
        ToolError {
            code,
            message: message.into(),
            path: None,
            details: None,
        }
    }

    pub fn at(mut self, path: impl Into<String>) -> Self {
        self.path = Some(path.into());
        self
    }

    fn with(mut self, details: Value) -> Self {
        self.details = Some(details);
        self
    }

    /// An invalid argument.
    pub fn invalid(argument: &str, message: String) -> Self {
        ToolError::new("invalid_arguments", format!("{argument}: {message}"))
            .at(format!("arguments.{argument}"))
    }

    fn io(path: &Path, error: impl std::fmt::Display) -> Self {
        ToolError::new("io_error", format!("{}: {error}", path.display()))
            .at(path.display().to_string())
    }

    /// Validation errors of a document (every error in `details`).
    fn input(code: &'static str, what: &str, errors: &InputErrors) -> Self {
        let first = errors.0.first();
        ToolError::new(
            code,
            format!(
                "{what}: {} error(s), first: {}",
                errors.0.len(),
                first.map_or(String::new(), |e| format!("{}: {}", e.path, e.message))
            ),
        )
        .at(first.map_or("(document)".into(), |e| e.path.clone()))
        .with(json!({ "errors": input_errors(errors) }))
    }

    pub fn to_value(&self) -> Value {
        let mut value = json!({ "code": self.code, "message": self.message, "path": self.path });
        if let Some(details) = &self.details {
            value["details"] = details.clone();
        }
        value
    }
}

pub type ToolResult = Result<Answer, ToolError>;

fn answer(summary: String, data: Value) -> ToolResult {
    Ok(Answer { summary, data })
}

fn input_errors(errors: &InputErrors) -> Value {
    errors
        .0
        .iter()
        .map(|e| json!({ "path": e.path, "message": e.message }))
        .collect()
}

// ---------------------------------------------------------------------
// definitions
// ---------------------------------------------------------------------

fn tool(name: &str, description: &str, properties: Value, required: &[&str]) -> Value {
    json!({
        "name": name,
        "description": description,
        "inputSchema": {
            "type": "object",
            "properties": properties,
            "required": required,
            "additionalProperties": false,
        },
    })
}

fn prop(kind: &str, description: &str) -> Value {
    json!({ "type": kind, "description": description })
}

fn project_prop() -> Value {
    prop(
        "string",
        "Path of the project JSON file (\"format\": \"mulabit-project\"), relative to the server's working directory.",
    )
}

fn libraries_prop() -> Value {
    json!({ "type": "array", "items": { "type": "string" },
            "description": "User library files in addition to the shipped library." })
}

fn write_prop(what: &str) -> Value {
    prop(
        "boolean",
        &format!("Write {what} (default false: dry run). The previous file is kept as <file>.bak."),
    )
}

fn full_output_prop(what: &str) -> Value {
    prop(
        "string",
        &format!("Optional path: write the complete {what} JSON document there."),
    )
}

/// Actions of the tool `definitions` (default: the first).
const DEFINITION_ACTIONS: [&str; 4] = ["list", "copy", "rename", "delete"];

/// The kinds of the tool `definitions` with their names in its arguments and
/// answers; ply, core and stack as in the library tools. The last four are
/// only listed.
const DEFINITION_KINDS: [(&str, DefinitionKind); 16] = [
    ("stack", DefinitionKind::Stack),
    ("airfoil", DefinitionKind::Airfoil),
    ("ply", DefinitionKind::Ply),
    ("core", DefinitionKind::Core),
    ("cross_section", DefinitionKind::CrossSection),
    ("section_profile", DefinitionKind::SectionProfile),
    ("mass_case", DefinitionKind::MassCase),
    ("mass_item", DefinitionKind::MassItem),
    ("point", DefinitionKind::Point),
    ("speed", DefinitionKind::Speed),
    ("load_factor", DefinitionKind::LoadFactor),
    ("load_case", DefinitionKind::LoadCaseTitle),
    ("frame", DefinitionKind::Frame),
    ("crippling_curve", DefinitionKind::CripplingCurve),
    ("alpha_distribution", DefinitionKind::AlphaDistribution),
    ("fuselage_segment", DefinitionKind::FuselageSegment),
];

/// The tool list of `tools/list`.
pub fn definitions() -> Vec<Value> {
    vec![
        tool(
            "project_check",
            "Validate a project file (schema and rules, with the field path of each error) and run the consistency checks. Returns valid, the validation errors and the error/warning diagnostics (German messages); infos on request.",
            json!({ "project": project_prop(), "libraries": libraries_prop(),
                    "include_info": prop("boolean", "Also list info diagnostics (default: only counted).") }),
            &["project"],
        ),
        tool(
            "project_run",
            "Compute every component of a project (LIMIT loads, strength, buckling, ply strength, control surfaces, stiffness targets, modes). Default: per component the governing station (utilization J, margin RF or MoS as the project's strength settings, load case), root loads and the worst buckling/ply-strength zone; the overall governing margin. With `component`: stations, load cases, section-load envelope and buckling/ply-strength zones of that component.",
            json!({ "project": project_prop(), "libraries": libraries_prop(),
                    "component": prop("string", "Detail for one component: wing, horizontal_tail, vertical_tail or fuselage/<segment> (or the segment name)."),
                    "include": { "type": "array", "items": { "type": "string", "enum": ["stations", "load_cases", "section_loads", "buckling", "ply_strength", "diagnostics"] },
                                 "description": "Parts of the component detail (default: all)." },
                    "full_output": full_output_prop("project run (mulabit-project-run)") }),
            &["project"],
        ),
        tool(
            "project_build",
            "Generate the component decks of a project (<deck>.dat and <deck>.json) into a directory, to inspect or archive them (they are derived: edit the project, not the decks).",
            json!({ "project": project_prop(), "out_dir": prop("string", "Output directory (created if missing).") }),
            &["project", "out_dir"],
        ),
        tool(
            "project_get",
            "Read a value of the project file by JSON pointer (RFC 6901, e.g. /components/wing/placement). Large values come back as an outline (keys, lengths); point deeper or raise max_chars.",
            json!({ "project": project_prop(),
                    "pointer": prop("string", "JSON pointer; default \"\" (the whole document)."),
                    "max_chars": prop("integer", "Largest value returned in full (characters of compact JSON; default 20000).") }),
            &["project"],
        ),
        tool(
            "project_set",
            "Change the project file: one value (`pointer` + `value`, added or replaced) or a JSON Patch subset (`patch`: add/remove/replace). The result is validated (field paths of errors) and checked (diagnostics); returns the diff. Writes only with write: true and only a valid project.",
            json!({ "project": project_prop(),
                    "pointer": prop("string", "JSON pointer of the value to set."),
                    "value": { "description": "New value (any JSON)." },
                    "patch": { "type": "array", "description": "Operations {op: add|remove|replace, path, value}.",
                               "items": { "type": "object", "properties": { "op": { "type": "string", "enum": ["add", "remove", "replace"] }, "path": { "type": "string" }, "value": {} }, "required": ["op", "path"] } },
                    "write": write_prop("the changed project") }),
            &["project"],
        ),
        tool(
            "project_new",
            "Create a project file from a template: an example airplane scaled to the span and take-off mass of the new one. The other start values follow from the scale (returned in `values`) unless given. Every dimension, mass, speed and stiffness is then an assumption to replace; occupants keep the masses of the template, all other masses take the difference; ply counts stay those of the template and are not verified for the new size. Dry run unless write: true; an existing file is never replaced.",
            json!({ "project": prop("string", "Path of the new project file (its directory must exist), relative to the server's working directory. The deck names begin with the file name."),
                    "template": { "type": "string", "enum": Template::ALL.map(Template::key),
                                  "description": "legacy: low wing, conventional tail, tractor propeller. vtail4: four seats, V-tail, tractor propeller. varieze: canard, fins at the wing tips, pusher propeller." },
                    "name": prop("string", "Name of the airplane."),
                    "span_m": prop("number", "Wing span [m]."),
                    "take_off_mass_kg": prop("number", "Take-off mass [kg]."),
                    "power_kw": prop("number", "Maximum continuous power [kW]."),
                    "vc_kmh": prop("number", "Design cruising speed VC [km/h EAS]."),
                    "vd_kmh": prop("number", "Design diving speed VD [km/h EAS]."),
                    "vf_kmh": prop("number", "Design flap speed VF [km/h EAS]; only for a template with flaps."),
                    "n_positive": prop("number", "Positive limit manoeuvring load factor."),
                    "n_negative": prop("number", "Negative limit manoeuvring load factor (below 0)."),
                    "write": prop("boolean", "Write the file (default false: dry run).") }),
            &["project", "template", "name", "span_m", "take_off_mass_kg"],
        ),
        tool(
            "definitions",
            "Named definitions of a project (stacks, airfoils, ply and core materials, fuselage cross sections, cap and frame profiles, mass cases and items, points, speeds, load factors, load cases) and what refers to them. list: every definition with the field paths that use it (used_by) and fixed: true if the program itself reads the name (then never renamed, and needed also without used_by). copy: under new_name or a free name. rename: every reference follows, which project_set cannot do. delete: only if nothing uses it. Changes are a dry run unless write: true.",
            json!({ "project": project_prop(),
                    "action": { "type": "string", "enum": DEFINITION_ACTIONS, "description": "Default: list." },
                    "kind": { "type": "string", "enum": DEFINITION_KINDS.map(|(key, _)| key),
                              "description": "Kind of definition; required for copy, rename and delete. section_profile: cap or frame profile; load_case: title of entered load cases, rename only; frame, crippling_curve, alpha_distribution and fuselage_segment: list only. list: only this kind." },
                    "name": prop("string", "The definition; required for copy, rename and delete. list: only this one."),
                    "new_name": prop("string", "rename: the new name (required). copy: name of the copy (default: <name>_2, ...)."),
                    "write": write_prop("the project") }),
            &["project"],
        ),
        tool(
            "library_list",
            "List the material library entries (ply materials, cores, stacks, wood records) of the shipped library and user libraries.",
            json!({ "libraries": libraries_prop(),
                    "kind": { "type": "string", "enum": ["ply", "core", "stack", "wood_data"], "description": "Only this kind." },
                    "filter": prop("string", "Only names or labels containing this text (case ignored).") }),
            &[],
        ),
        tool(
            "library_show",
            "Values of one library entry: ply material (with wood record), core, stack (with preview: thickness, areal mass, ABD-derived moduli) or wood record. Strengths are design values without j.",
            json!({ "libraries": libraries_prop(),
                    "name": prop("string", "Entry name, or <library file>#<name>.") }),
            &["name"],
        ),
        tool(
            "library_import",
            "Copy library entries (with the plies and cores of a stack) into the project's laminates. Dry run unless write: true.",
            json!({ "project": project_prop(), "libraries": libraries_prop(),
                    "names": { "type": "array", "items": { "type": "string" }, "description": "Entry names." },
                    "on_clash": { "type": "string", "enum": ["rename", "skip"], "description": "Name clash with a different project entry: import as <name>_2 (default) or keep the project entry." },
                    "write": write_prop("the project") }),
            &["project", "names"],
        ),
        tool(
            "section_values",
            "Aerodynamic section values from the contours of the project (lift slope, zero-lift moment, control surface moments, values of an extended Fowler flap) beside the entered ones. Takes some seconds, with an extended Fowler flap up to minutes. Changes nothing unless apply: true, which enters them.",
            json!({ "project": project_prop(),
                    "apply": prop("boolean", "Enter the computed values into the project (default false). The previous file is kept as <file>.bak."),
                    "keep": json!({ "type": "array", "items": { "type": "string" },
                        "description": "With apply: ids of values (from the preview) that stay as entered. Check those with differs_strongly: the entered value may be a deliberate estimate." }) }),
            &["project"],
        ),
        tool(
            "optimize",
            "Lay-up optimizer: proposes ply counts, core thicknesses and web positions per zone for minimum mass under strength, buckling and stiffness constraints; layers with fixed: true stay (settings in the project's `optimizer`). Can take minutes (progress notifications). Returns the proposal; apply: true writes it (only a feasible design).",
            json!({ "project": project_prop(),
                    "core_allowed_zones": { "type": "array", "items": { "type": "string" },
                        "description": "Solid zones (<component>/<zone>) that may get a core in this run, beside optimizer.core_allowed_zones of the project. Default: a solid zone stays solid. Only when the user wants it." },
                    "apply": prop("boolean", "Write the optimized project if feasible (default false). The previous file is kept as <file>.bak."),
                    "full_output": full_output_prop("optimization report (mulabit-project-optimization)") }),
            &["project"],
        ),
        tool(
            "optimize_list_variables",
            "List the optimizer's design variables with id, component, zone, kind and whether they are active (inactive: optimizer.inactive_variables, fixed zones, or blocked with a reason).",
            json!({ "project": project_prop(),
                    "component": prop("string", "Only this owner (e.g. wing, wing/aileron, fuselage/rear).") }),
            &["project"],
        ),
        tool(
            "set_inactive_variables",
            "Set optimizer.inactive_variables (variables kept at their input value). Ids from optimize_list_variables. Dry run unless write: true.",
            json!({ "project": project_prop(),
                    "ids": { "type": "array", "items": { "type": "string" }, "description": "Variable ids." },
                    "mode": { "type": "string", "enum": ["set", "add", "remove"], "description": "Replace the list (default), add to it or remove from it." },
                    "write": write_prop("the project") }),
            &["project", "ids"],
        ),
        tool(
            "modes",
            "Normal modes of the stick model: frequencies with classification (component, deformation, symmetry, order), the wing torsion/bending frequency ratios, model notes; optional NASTRAN BDF export. No flutter analysis.",
            json!({ "project": project_prop(),
                    "count": prop("integer", "Elastic modes (default 10)."),
                    "mass_case": prop("string", "Mass case name (default: the first)."),
                    "half": { "type": "string", "enum": ["full", "symmetric", "antisymmetric"], "description": "Free-free full model (default) or half model." },
                    "control_surfaces": { "type": "string", "enum": ["project", "rigid", "hinged"], "description": "Control surfaces as hinged beams on their actuator or as rigid point masses; project (default): the project setting modes.control_surfaces, else hinged." },
                    "lumped": prop("boolean", "Lumped instead of consistent mass."),
                    "include_rigid": prop("boolean", "Also list the rigid-body modes."),
                    "bdf": prop("string", "Path: write the stick model as a NASTRAN bulk data file (SOL 103).") }),
            &["project"],
        ),
        tool(
            "schema",
            "JSON Schema of a MULABIT document. Default: an outline (top-level properties, definitions); `pointer` returns a part, `output` writes the whole schema to a file.",
            json!({ "kind": { "type": "string", "enum": ["project", "run", "optimization", "library", "input", "output"],
                              "description": "project file, project run result, optimization report, library, deck input JSON, deck result JSON." },
                    "pointer": prop("string", "JSON pointer into the schema, e.g. /$defs/Placement (\"\" = whole schema)."),
                    "output": prop("string", "Path: write the whole schema there.") }),
            &["kind"],
        ),
        tool(
            "run_deck",
            "Run one deck (.dat card deck or .json input document): diagnostics, load-case count, root loads, governing strength station (J, RF or MoS).",
            json!({ "deck": prop("string", "Path of the deck (.dat/.DAT or .json)."),
                    "config": prop("string", "Optional TOML configuration (model, regulation, strength)."),
                    "include": { "type": "array", "items": { "type": "string", "enum": ["stations", "load_cases", "section_loads", "diagnostics"] },
                                 "description": "Further parts (default: none)." },
                    "full_output": full_output_prop("result (mulabit output)") }),
            &["deck"],
        ),
    ]
}

/// Run a tool; None for an unknown tool name.
pub fn call(name: &str, arguments: &Value, progress: &mut dyn FnMut(String)) -> Option<ToolResult> {
    let definition = definitions().into_iter().find(|d| d["name"] == name)?;
    if let Err(e) = check_arguments(&definition, arguments) {
        return Some(Err(e));
    }
    let args = Args(arguments);
    Some(match name {
        "project_check" => project_check(&args),
        "project_run" => project_run(&args),
        "project_build" => project_build(&args),
        "project_get" => project_get(&args),
        "project_set" => project_set(&args),
        "project_new" => project_new(&args),
        "definitions" => named_definitions(&args),
        "library_list" => library_list(&args),
        "library_show" => library_show(&args),
        "library_import" => library_import(&args),
        "section_values" => section_values_tool(&args),
        "optimize" => optimize(&args, progress),
        "optimize_list_variables" => optimize_list_variables(&args),
        "set_inactive_variables" => set_inactive_variables(&args),
        "modes" => modes_tool(&args),
        "schema" => schema(&args),
        "run_deck" => run_deck(&args),
        _ => unreachable!("every defined tool is dispatched"),
    })
}

/// Arguments must be an object with known keys and the required ones.
fn check_arguments(definition: &Value, arguments: &Value) -> Result<(), ToolError> {
    let schema = &definition["inputSchema"];
    let Some(map) = arguments.as_object() else {
        return Err(
            ToolError::new("invalid_arguments", "arguments must be an object").at("arguments"),
        );
    };
    let properties = schema["properties"].as_object().expect("object schema");
    if let Some(unknown) = map.keys().find(|k| !properties.contains_key(*k)) {
        let known: Vec<&str> = properties.keys().map(String::as_str).collect();
        return Err(ToolError::invalid(
            unknown,
            format!("unknown argument (known: {})", known.join(", ")),
        ));
    }
    for required in schema["required"].as_array().into_iter().flatten() {
        let key = required.as_str().expect("names");
        if map.get(key).is_none_or(Value::is_null) {
            return Err(ToolError::invalid(key, "is required".into()));
        }
    }
    Ok(())
}

// ---------------------------------------------------------------------
// shared helpers
// ---------------------------------------------------------------------

fn read_text(path: &Path) -> Result<String, ToolError> {
    std::fs::read_to_string(path).map_err(|e| ToolError::io(path, e))
}

fn source_name(path: &Path) -> String {
    path.file_name().map_or_else(
        || path.display().to_string(),
        |n| n.to_string_lossy().into_owned(),
    )
}

/// Read and validate a project file.
fn read_project(path: &Path) -> Result<Project, ToolError> {
    let text = read_text(path)?;
    project::from_json(&text).map_err(|e| {
        ToolError::input(
            "invalid_project",
            &format!("project {}", path.display()),
            &e,
        )
    })
}

fn build(project: &Project, path: &Path) -> Result<Built, ToolError> {
    project::build(project, &source_name(path)).map_err(|e| {
        ToolError::input(
            "build_failed",
            &format!("project {} cannot be built", path.display()),
            &e,
        )
    })
}

fn libraries(args: &Args) -> Result<Vec<LoadedLibrary>, ToolError> {
    let paths: Vec<PathBuf> = args
        .strings("libraries")?
        .into_iter()
        .map(PathBuf::from)
        .collect();
    let (loaded, problems) = library::load_all(&paths);
    if problems.is_empty() {
        Ok(loaded)
    } else {
        Err(ToolError::new("invalid_library", problems.join("\n")).at("arguments.libraries"))
    }
}

fn to_value<T: serde::Serialize>(value: &T) -> Value {
    serde_json::to_value(value).expect("result types serialize")
}

/// The listed fields of an object (missing ones skipped).
fn pick(value: &Value, keys: &[&str]) -> Value {
    let mut out = Map::new();
    for key in keys {
        if let Some(v) = value.get(*key) {
            out.insert((*key).to_string(), v.clone());
        }
    }
    Value::Object(out)
}

fn write_file(path: &Path, text: &str) -> Result<String, ToolError> {
    if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
        std::fs::create_dir_all(dir).map_err(|e| ToolError::io(dir, e))?;
    }
    std::fs::write(path, text).map_err(|e| ToolError::io(path, e))?;
    Ok(path.display().to_string())
}

/// Save a project (validated; `<file>.bak` kept); the backup path.
fn save(project: &Project, path: &Path) -> Result<Option<String>, ToolError> {
    project::save(project, path)
        .map(|b| b.map(|b| b.display().to_string()))
        .map_err(|e| ToolError::new("io_error", e).at(path.display().to_string()))
}

fn severity_counts(diagnostics: &[CheckDiagnostic]) -> Value {
    let count = |s: CheckSeverity| diagnostics.iter().filter(|d| d.severity == s).count();
    json!({ "error": count(CheckSeverity::Error), "warning": count(CheckSeverity::Warning),
            "info": count(CheckSeverity::Info) })
}

fn check_list(diagnostics: &[CheckDiagnostic], include_info: bool) -> Value {
    diagnostics
        .iter()
        .filter(|d| include_info || d.severity != CheckSeverity::Info)
        .map(to_value)
        .collect()
}

/// Smallest finite margin of a list of (margin, entry) pairs.
fn min_by_margin<'a>(items: impl Iterator<Item = &'a Value>, key: &str) -> Option<&'a Value> {
    items
        .filter(|v| v.get(key).and_then(Value::as_f64).is_some())
        .min_by(|a, b| {
            let m = |v: &Value| v[key].as_f64().unwrap_or(f64::INFINITY);
            m(a).total_cmp(&m(b))
        })
}

/// Key of a run component: wing, horizontal_tail, vertical_tail,
/// fuselage/<segment>.
fn component_key(component: &Value) -> String {
    let name = component["name"].as_str().unwrap_or_default();
    if component["kind"] == "fuselage_segment" {
        format!("fuselage/{name}")
    } else {
        name.to_string()
    }
}

/// A zone's component belongs to `key` (itself or one of its control
/// surfaces).
fn belongs(zone_component: &str, key: &str) -> bool {
    zone_component == key
        || zone_component
            .strip_prefix(key)
            .is_some_and(|rest| rest.starts_with('/'))
}

// ---------------------------------------------------------------------
// deck results
// ---------------------------------------------------------------------

/// Strength stations of a deck result: position, J, margin, load case.
fn deck_stations(output: &Value) -> Value {
    let kind = output["strength"]["margin_kind"].as_str().unwrap_or("rf");
    output["strength"]["stations"]
        .as_array()
        .into_iter()
        .flatten()
        .map(|s| {
            json!({ "position_m": s["position_m"], "utilization": s["utilization"],
                    "margin": s.get(kind).cloned().unwrap_or(Value::Null),
                    "sufficient": s["sufficient"], "load_case": s["governing_load_case"] })
        })
        .collect()
}

/// Load cases of a deck result: LAST cases, or the fuselage RULA cases.
fn deck_load_cases(output: &Value) -> Value {
    let wing = output["load_cases"]
        .as_array()
        .into_iter()
        .flatten()
        .map(|c| {
            pick(
                c,
                &[
                    "number",
                    "kind",
                    "title",
                    "load_factor",
                    "speed_kmh",
                    "mass_kg",
                ],
            )
        });
    let fuselage = output["fuselage"]["load_cases"]
        .as_array()
        .into_iter()
        .flatten()
        .map(|c| {
            pick(
                c,
                &[
                    "load_case_vertical",
                    "load_case_horizontal",
                    "title",
                    "force_vertical_n",
                    "force_horizontal_n",
                    "torsion_moment_n_m",
                ],
            )
        });
    wing.chain(fuselage).collect()
}

fn deck_diagnostics(output: &Value, include_info: bool) -> Value {
    output["diagnostics"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|d| include_info || d["severity"] != "info")
        .cloned()
        .collect()
}

/// Section-load envelope: wing stations, or the fuselage cut loads.
fn deck_section_loads(output: &Value) -> Value {
    let stations = &output["section_loads"]["stations"];
    if stations.as_array().is_some_and(|s| !s.is_empty()) {
        stations.clone()
    } else {
        output["fuselage"]["section_loads"]["stations"].clone()
    }
}

/// Requested parts of a detail answer (`include`; default all of
/// `default`).
fn includes(args: &Args, default: &[&str]) -> Result<Vec<String>, ToolError> {
    let list = args.strings("include")?;
    Ok(if list.is_empty() && args.get("include").is_none() {
        default.iter().map(|s| s.to_string()).collect()
    } else {
        list
    })
}

// ---------------------------------------------------------------------
// project tools
// ---------------------------------------------------------------------

fn project_check(args: &Args) -> ToolResult {
    let path = args.required_path("project")?;
    let include_info = args.bool("include_info")?;
    let text = read_text(&path)?;
    let invalid = |errors: &InputErrors, stage: &str| {
        let first = errors.0.first();
        answer(
            format!(
                "{}: invalid ({stage}), {} error(s); first: {}",
                path.display(),
                errors.0.len(),
                first.map_or(String::new(), |e| format!("{}: {}", e.path, e.message))
            ),
            json!({ "valid": false, "stage": stage, "errors": input_errors(errors),
                    "counts": { "error": errors.0.len(), "warning": 0, "info": 0 },
                    "diagnostics": [] }),
        )
    };
    let project = match project::from_json(&text) {
        Ok(p) => p,
        Err(e) => return invalid(&e, "validation"),
    };
    let mut built = match project::build(&project, &source_name(&path)) {
        Ok(b) => b,
        Err(e) => return invalid(&e, "build"),
    };
    let libraries = libraries(args)?;
    built
        .diagnostics
        .extend(library::changed_entries(built.input_project(), &libraries));
    let counts = severity_counts(&built.diagnostics);
    answer(
        format!(
            "{}: valid; {} error(s), {} warning(s), {} info(s)",
            path.display(),
            counts["error"],
            counts["warning"],
            counts["info"]
        ),
        json!({ "valid": true, "errors": [], "counts": counts,
                "diagnostics": check_list(&built.diagnostics, include_info) }),
    )
}

/// Built project, deck runs and the run document.
fn run_project(
    args: &Args,
    path: &Path,
) -> Result<(Built, Vec<summary::DeckRun>, summary::ProjectRun), ToolError> {
    let project = read_project(path)?;
    let mut built = build(&project, path)?;
    let libraries = libraries(args)?;
    built
        .diagnostics
        .extend(library::changed_entries(built.input_project(), &libraries));
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    let document = summary::summarize(&built, &runs, &path.to_string_lossy());
    Ok((built, runs, document))
}

fn project_run(args: &Args) -> ToolResult {
    let path = args.required_path("project")?;
    let component = args.str("component")?;
    let parts = includes(
        args,
        &[
            "stations",
            "load_cases",
            "section_loads",
            "buckling",
            "ply_strength",
            "diagnostics",
        ],
    )?;
    let (_built, runs, document) = run_project(args, &path)?;
    let full = match args.path("full_output")? {
        Some(out) => Some(write_file(&out, &summary::to_json(&document))?),
        None => None,
    };
    let doc = to_value(&document);
    let kind = doc["margin_kind"].as_str().unwrap_or("rf").to_string();
    let zones = |list: &Value, key: &str| -> Vec<Value> {
        list.as_array()
            .into_iter()
            .flatten()
            .filter(|z| belongs(z["component"].as_str().unwrap_or_default(), key))
            .cloned()
            .collect()
    };
    let buckling_keys = [
        "component",
        "zone",
        "stack",
        "construction",
        "criterion",
        "station_m",
        "load_case_title",
        "mode",
        "load_factor",
        "margin",
        "sufficient",
    ];
    let ply_keys = [
        "component",
        "zone",
        "stack",
        "station_m",
        "layer",
        "ply_material",
        "angle_deg",
        "load_case_title",
        "load_factor",
        "margin",
        "sufficient",
    ];
    let components = doc["components"].as_array().cloned().unwrap_or_default();

    if let Some(wanted) = component {
        let Some(c) = components
            .iter()
            .find(|c| component_key(c) == wanted || c["name"] == wanted)
        else {
            let known: Vec<String> = components.iter().map(component_key).collect();
            return Err(ToolError::new(
                "not_found",
                format!("no component {wanted} (components: {})", known.join(", ")),
            )
            .at("arguments.component"));
        };
        let key = component_key(c);
        let run = runs
            .iter()
            .find(|r| r.deck.deck_name == c["deck_name"].as_str().unwrap_or_default())
            .expect("every component comes from a deck run");
        let output = to_value(&run.output);
        let mut data = json!({
            "component": key, "deck_name": c["deck_name"], "kind": c["kind"],
            "margin_kind": kind, "safety_factor": doc["safety_factor"],
            "governing": c["governing"], "root_loads": c["root_loads"],
        });
        let has = |p: &str| parts.iter().any(|x| x == p);
        if has("stations") {
            data["stations"] = deck_stations(&output);
            data["stations_not_computed"] = output["strength"]["stations_not_computed"].clone();
        }
        if has("load_cases") {
            data["load_cases"] = deck_load_cases(&output);
        }
        if has("section_loads") {
            data["section_loads"] = deck_section_loads(&output);
        }
        if has("buckling") {
            data["buckling_zones"] = zones(&doc["buckling"]["zones"], &key)
                .iter()
                .map(|z| pick(z, &buckling_keys))
                .collect();
        }
        if has("ply_strength") {
            data["ply_strength_zones"] = zones(&doc["ply_strength"]["zones"], &key)
                .iter()
                .map(|z| pick(z, &ply_keys))
                .collect();
        }
        if has("diagnostics") {
            data["diagnostics"] = deck_diagnostics(&output, false);
        }
        data["full_output"] = json!(full);
        let g = &c["governing"];
        let summary = if g.is_null() {
            format!("{key}: no computed strength station")
        } else {
            format!(
                "{key}: governing {kind} {} (J {}) at {} m, LC {} {}",
                fmt(&g["margin"]),
                fmt(&g["utilization"]),
                fmt(&g["position_m"]),
                g["load_case"],
                g["load_case_title"].as_str().unwrap_or("").trim()
            )
        };
        return answer(summary, data);
    }

    // aircraft summary
    let mut governing: Option<(f64, Value)> = None;
    let mut consider = |margin: &Value, source: &str, component: &str, detail: Value| {
        if let Some(m) = margin.as_f64() {
            if governing.as_ref().is_none_or(|(g, _)| m < *g) {
                let mut entry = json!({ "source": source, "component": component, "margin": m });
                if let (Some(e), Some(d)) = (entry.as_object_mut(), detail.as_object()) {
                    e.extend(d.clone());
                }
                governing = Some((m, entry));
            }
        }
    };
    let mut component_rows = Vec::new();
    for c in &components {
        let key = component_key(c);
        let g = &c["governing"];
        consider(
            &g["margin"],
            "strength",
            &key,
            json!({ "position_m": g["position_m"], "load_case_title": g["load_case_title"] }),
        );
        let worst_buckling = min_by_margin(
            doc["buckling"]["zones"]
                .as_array()
                .into_iter()
                .flatten()
                .filter(|z| z["component"] == key.as_str()),
            "margin",
        )
        .map(|z| {
            pick(
                z,
                &[
                    "zone",
                    "margin",
                    "sufficient",
                    "mode",
                    "station_m",
                    "load_case_title",
                ],
            )
        });
        if let Some(z) = &worst_buckling {
            consider(
                &z["margin"],
                "buckling",
                &key,
                pick(z, &["zone", "station_m", "load_case_title"]),
            );
        }
        let worst_ply = min_by_margin(
            doc["ply_strength"]["zones"]
                .as_array()
                .into_iter()
                .flatten()
                .filter(|z| z["component"] == key.as_str()),
            "margin",
        )
        .map(|z| {
            pick(
                z,
                &[
                    "zone",
                    "margin",
                    "sufficient",
                    "station_m",
                    "ply_material",
                    "load_case_title",
                ],
            )
        });
        if let Some(z) = &worst_ply {
            consider(
                &z["margin"],
                "ply_strength",
                &key,
                pick(z, &["zone", "station_m", "load_case_title"]),
            );
        }
        let root = &c["root_loads"];
        let cut = |name: &str| pick(&root[name], &["value", "load_case", "load_case_title"]);
        component_rows.push(json!({
            "component": key, "kind": c["kind"], "deck_name": c["deck_name"],
            "load_case_count": c["load_case_count"],
            "governing": if g.is_null() { Value::Null } else {
                pick(g, &["position_m", "utilization", "margin", "sufficient", "load_case", "load_case_title"]) },
            "root_loads": if root.is_null() { Value::Null } else { json!({
                "position_m": root["position_m"], "shear_force_n": cut("shear_force_n"),
                "bending_moment_n_m": cut("bending_moment_n_m"), "torsion_moment_n_m": cut("torsion_moment_n_m") }) },
            "worst_buckling_zone": worst_buckling, "worst_ply_strength_zone": worst_ply,
            "run_errors": c["run_errors"], "run_warnings": c["run_warnings"],
        }));
    }
    let mut surfaces = Vec::new();
    for s in doc["control_surfaces"].as_array().into_iter().flatten() {
        let key = format!(
            "{}/{}",
            s["parent"].as_str().unwrap_or_default(),
            s["name"].as_str().unwrap_or_default()
        );
        let worst = min_by_margin(s["stations"].as_array().into_iter().flatten(), "margin");
        if let Some(w) = worst {
            consider(
                &w["margin"],
                "control_surface",
                &key,
                json!({ "y_m": w["y_m"], "load_case_title": w["governing_case"] }),
            );
        }
        surfaces.push(json!({
            "component": key,
            "margin": worst.map_or(Value::Null, |w| w["margin"].clone()),
            "utilization": worst.map_or(Value::Null, |w| w["utilization"].clone()),
            "y_m": worst.map_or(Value::Null, |w| w["y_m"].clone()),
            "load_case_title": worst.map_or(Value::Null, |w| w["governing_case"].clone()),
            "errors": s["stations"].as_array().into_iter().flatten().filter(|w| !w["error"].is_null()).count(),
        }));
    }
    let stiffness: Vec<Value> = doc["stiffness_targets"]
        .as_array()
        .into_iter()
        .flatten()
        .map(|t| {
            pick(
                t,
                &[
                    "name",
                    "component",
                    "kind",
                    "value",
                    "limit",
                    "ratio",
                    "margin",
                    "note",
                ],
            )
        })
        .collect();
    let modes = doc["modes"].as_object().map(|m| {
        let elastic: Vec<Value> = m["modes"]
            .as_array()
            .into_iter()
            .flatten()
            .filter(|x| x["rigid_body"] == false)
            .take(5)
            .map(|x| pick(x, &["number", "frequency_hz", "label"]))
            .collect();
        json!({ "mass_case": m["mass_case"], "first_elastic_modes": elastic,
                "wing_torsion_bending_ratio_symmetric": m["wing_torsion_bending_ratio_symmetric"],
                "wing_torsion_bending_ratio_antisymmetric": m["wing_torsion_bending_ratio_antisymmetric"] })
    });
    // diagnostics: check errors/warnings and the deck-run errors
    let checks: Vec<CheckDiagnostic> = document.diagnostics.clone();
    let run_errors: Vec<Value> = runs
        .iter()
        .flat_map(|r| {
            let output = to_value(&r.output);
            let deck = r.deck.deck_name.clone();
            deck_diagnostics(&output, false)
                .as_array()
                .cloned()
                .unwrap_or_default()
                .into_iter()
                .filter(|d| d["severity"] == "error")
                .map(move |mut d| {
                    d["deck"] = json!(deck);
                    d
                })
        })
        .collect();
    let counts = severity_counts(&checks);
    let errors: Vec<Value> = checks
        .iter()
        .filter(|d| d.severity == CheckSeverity::Error)
        .map(to_value)
        .collect();
    // with environments the envelope governs; the tables are those of the
    // first environment
    let environments = doc["environments"].as_array();
    if environments.is_some() {
        for c in doc["critical_margins"].as_array().into_iter().flatten() {
            let critical = &c["critical"];
            consider(
                &critical["margin"],
                critical["check"].as_str().unwrap_or_default(),
                c["component"].as_str().unwrap_or_default(),
                pick(
                    critical,
                    &["environment", "zone", "station_m", "load_case_title"],
                ),
            );
        }
    }
    let governing = governing.map(|(_, g)| g);
    let summary = format!(
        "{}: {} components; governing {kind} {} ({} {}); {} check error(s), {} warning(s), {} deck error(s)",
        doc["project"].as_str().unwrap_or_default(),
        components.len(),
        governing.as_ref().map_or("-".into(), |g| fmt(&g["margin"])),
        governing.as_ref().map_or("", |g| g["source"].as_str().unwrap_or("")),
        governing.as_ref().map_or("", |g| g["component"].as_str().unwrap_or("")),
        counts["error"],
        counts["warning"],
        run_errors.len()
    );
    let mut data = json!({
            "project": doc["project"], "load_basis": doc["load_basis"],
            "safety_factor": doc["safety_factor"], "margin_kind": kind,
            "governing": governing, "components": component_rows,
            "control_surfaces": surfaces, "stiffness_targets": stiffness, "modes": modes,
            "diagnostics": { "counts": counts, "errors": errors, "deck_errors": run_errors },
            "full_output": full,
    });
    if let Some(list) = environments {
        // the margins per environment stay in the full output: the envelope
        // below names the governing environment of every component
        let rows: Vec<Value> = list
            .iter()
            .map(|e| {
                pick(
                    e,
                    &["name", "condition", "not_evaluated", "stiffness_targets"],
                )
            })
            .collect();
        data["environments"] = rows.into();
        data["critical_margins"] = doc["critical_margins"].clone();
    }
    answer(summary, data)
}

/// Number for a summary line (4 significant decimals).
fn fmt(value: &Value) -> String {
    match value.as_f64() {
        Some(v) => format!("{v:.4}")
            .trim_end_matches('0')
            .trim_end_matches('.')
            .to_string(),
        None => value.to_string(),
    }
}

fn project_build(args: &Args) -> ToolResult {
    let path = args.required_path("project")?;
    let dir = args.required_path("out_dir")?;
    let project = read_project(&path)?;
    let built = build(&project, &path)?;
    let written = project::write_decks(&built, &dir).map_err(|e| ToolError::io(&dir, e))?;
    let files: Vec<String> = written.iter().map(|p| p.display().to_string()).collect();
    let counts = severity_counts(&built.diagnostics);
    answer(
        format!(
            "{} decks written to {} ({} check error(s), {} warning(s))",
            built.decks.len(),
            dir.display(),
            counts["error"],
            counts["warning"]
        ),
        json!({ "files": files, "decks": built.decks.iter().map(|d| json!({"deck_name": d.deck_name, "component": d.name})).collect::<Vec<_>>(),
                "counts": counts, "diagnostics": check_list(&built.diagnostics, false) }),
    )
}

/// Outline of a large value: keys with type and size, or array length.
fn outline(value: &Value) -> Value {
    let describe = |v: &Value| match v {
        Value::Object(m) => json!({ "type": "object", "keys": m.len() }),
        Value::Array(a) => json!({ "type": "array", "length": a.len() }),
        Value::String(_) => json!({ "type": "string" }),
        Value::Number(_) => json!({ "type": "number" }),
        Value::Bool(_) => json!({ "type": "boolean" }),
        Value::Null => json!({ "type": "null" }),
    };
    match value {
        Value::Object(m) => {
            Value::Object(m.iter().map(|(k, v)| (k.clone(), describe(v))).collect())
        }
        Value::Array(a) => json!({ "length": a.len(),
            "items": a.iter().take(50).map(describe).collect::<Vec<_>>() }),
        other => describe(other),
    }
}

fn read_document(path: &Path) -> Result<Value, ToolError> {
    let text = read_text(path)?;
    serde_json::from_str(&text).map_err(|e| {
        ToolError::new(
            "invalid_project",
            format!("{}: not valid JSON: {e}", path.display()),
        )
        .at(path.display().to_string())
    })
}

fn project_get(args: &Args) -> ToolResult {
    let path = args.required_path("project")?;
    let pointer = args.str("pointer")?.unwrap_or("");
    let max_chars = args.usize("max_chars")?.unwrap_or(20_000);
    let document = read_document(&path)?;
    let value = document.pointer(pointer).ok_or_else(|| {
        ToolError::new("not_found", format!("no value at {pointer:?}")).at("arguments.pointer")
    })?;
    let size = value.to_string().len();
    if size > max_chars {
        return answer(
            format!(
                "{pointer:?}: {size} characters, outline only (point deeper or raise max_chars)"
            ),
            json!({ "pointer": pointer, "truncated": true, "chars": size, "outline": outline(value) }),
        );
    }
    answer(
        format!("{pointer:?}: {size} characters"),
        json!({ "pointer": pointer, "truncated": false, "value": value }),
    )
}

fn project_set(args: &Args) -> ToolResult {
    let path = args.required_path("project")?;
    let write = args.bool("write")?;
    // the operations
    let mut operations: Vec<(Op, String, Option<Value>, String)> = Vec::new();
    if let Some(pointer) = args.str("pointer")? {
        let value = args
            .0
            .get("value")
            .cloned()
            .ok_or_else(|| ToolError::invalid("value", "is required with pointer".into()))?;
        operations.push((
            Op::Add,
            pointer.to_string(),
            Some(value),
            "arguments.pointer".into(),
        ));
    }
    if let Some(patch) = args.get("patch") {
        let items = patch
            .as_array()
            .ok_or_else(|| ToolError::invalid("patch", "must be an array".into()))?;
        for (i, item) in items.iter().enumerate() {
            let at = format!("arguments.patch[{i}]");
            let bad = |m: &str| ToolError::new("invalid_arguments", format!("{at}: {m}")).at(&at);
            let op = item["op"]
                .as_str()
                .and_then(Op::parse)
                .ok_or_else(|| bad("op must be add, remove or replace"))?;
            let pointer = item["path"].as_str().ok_or_else(|| bad("path missing"))?;
            let value = item.get("value").cloned();
            if op != Op::Remove && value.is_none() {
                return Err(bad("value missing"));
            }
            operations.push((op, pointer.to_string(), value, at));
        }
    }
    if operations.is_empty() {
        return Err(
            ToolError::new("invalid_arguments", "give pointer + value or patch").at("arguments"),
        );
    }
    let mut document = read_document(&path)?;
    let mut diff = Vec::new();
    for (op, pointer, value, at) in operations {
        let new = value.clone();
        let old = pointer::apply(&mut document, op, &pointer, value)
            .map_err(|m| ToolError::new("invalid_arguments", m).at(at))?;
        diff.push(json!({
            "op": match op {
                Op::Add if old.is_some() => "replace",
                Op::Add => "add",
                Op::Remove => "remove",
                Op::Replace => "replace",
            },
            "path": pointer, "old": old, "new": new,
        }));
    }
    let text = serde_json::to_string(&document).expect("values serialize");
    let project = project::from_json(&text).map_err(|e| {
        ToolError::input("invalid_value", "the changed project is invalid", &e)
            .with(json!({ "errors": input_errors(&e), "diff": diff }))
    })?;
    let built = build(&project, &path)?;
    let counts = severity_counts(&built.diagnostics);
    let (written, backup) = if write {
        (true, save(&project, &path)?)
    } else {
        (false, None)
    };
    answer(
        format!(
            "{} change(s) valid; {} check error(s), {} warning(s); {}",
            diff.len(),
            counts["error"],
            counts["warning"],
            if written {
                format!("written to {}", path.display())
            } else {
                "not written (write: true to save)".into()
            }
        ),
        json!({ "valid": true, "written": written, "backup": backup, "diff": diff,
                "counts": counts, "diagnostics": check_list(&built.diagnostics, false) }),
    )
}

// ---------------------------------------------------------------------
// new project
// ---------------------------------------------------------------------

/// The argument of `project_new` that holds a field of the start values.
fn start_value_argument(field: &str) -> Option<&str> {
    match field {
        "file_stem" => Some("project"),
        "name" | "span_m" | "take_off_mass_kg" | "power_kw" | "vc_kmh" | "vd_kmh" | "vf_kmh"
        | "n_positive" | "n_negative" => Some(field),
        _ => None,
    }
}

/// Errors of a new project: a wrong start value is a wrong argument,
/// anything else a rule the scaled project breaks.
fn new_project_error(errors: &InputErrors) -> ToolError {
    let first = errors.0.first();
    match first.and_then(|e| Some((start_value_argument(&e.path)?, e))) {
        Some((argument, e)) => ToolError::invalid(argument, e.message.clone())
            .with(json!({ "errors": input_errors(errors) })),
        None => ToolError::input("invalid_value", "the scaled project is invalid", errors),
    }
}

fn project_new(args: &Args) -> ToolResult {
    let path = args.required_path("project")?;
    args.required_str("template")?;
    let key = args.choice("template", &Template::ALL.map(Template::key))?;
    let template = (Template::ALL.into_iter())
        .find(|t| t.key() == key)
        .expect("the choices are the keys");
    let required = |name: &str| {
        args.number(name)?
            .ok_or_else(|| ToolError::invalid(name, "is required".into()))
    };
    let mut values =
        StartValues::preset(template, required("span_m")?, required("take_off_mass_kg")?)
            .with_entered(&EnteredValues {
                power_kw: args.number("power_kw")?,
                vc_kmh: args.number("vc_kmh")?,
                vd_kmh: args.number("vd_kmh")?,
                vf_kmh: args.number("vf_kmh")?,
                n_positive: args.number("n_positive")?,
                n_negative: args.number("n_negative")?,
            });
    values.name = args.required_str("name")?.into();
    values.file_stem = (path.file_stem()).map_or(String::new(), |s| s.to_string_lossy().into());
    let write = args.bool("write")?;
    if path.exists() {
        return Err(ToolError::new(
            "already_exists",
            format!("{} exists and is not replaced", path.display()),
        )
        .at("arguments.project"));
    }
    let project = new_project::create(&values).map_err(|e| new_project_error(&e))?;
    let built = build(&project, &path)?;
    let counts = severity_counts(&built.diagnostics);
    if write {
        save(&project, &path)?;
    }
    answer(
        format!(
            "{} from template {key}; {} check error(s), {} warning(s); {}",
            project.name,
            counts["error"],
            counts["warning"],
            if write {
                format!("written to {}", path.display())
            } else {
                "not written (write: true to save)".into()
            }
        ),
        json!({ "name": project.name,
                "template": { "key": key, "span_m": template.span_m(),
                              "take_off_mass_kg": template.take_off_mass_kg() },
                "values": { "span_m": values.span_m, "take_off_mass_kg": values.take_off_mass_kg,
                            "power_kw": values.power_kw, "vc_kmh": values.vc_kmh,
                            "vd_kmh": values.vd_kmh, "vf_kmh": values.vf_kmh,
                            "n_positive": values.n_positive, "n_negative": values.n_negative },
                "written": write, "counts": counts,
                "diagnostics": check_list(&built.diagnostics, false) }),
    )
}

// ---------------------------------------------------------------------
// named definitions
// ---------------------------------------------------------------------

/// Field paths that use a definition.
fn use_paths(project: &Project, kind: DefinitionKind, name: &str) -> Vec<String> {
    let uses = definition_edit::used_by(project, kind, name);
    uses.into_iter().map(|r| r.path).collect()
}

/// Why the definition `name` was not changed.
fn definition_error(error: &DefinitionError, name: &str) -> ToolError {
    let (code, argument) = match error {
        DefinitionError::Unknown { .. } => ("not_found", "name"),
        DefinitionError::InUse { .. } => ("in_use", "name"),
        DefinitionError::NotManaged { .. } => ("invalid_arguments", "kind"),
        // given up, not taken
        DefinitionError::FixedName { name: fixed } if fixed == name => {
            ("invalid_arguments", "name")
        }
        DefinitionError::MissingName
        | DefinitionError::NameTaken { .. }
        | DefinitionError::FixedName { .. }
        | DefinitionError::NameTooLong { .. } => ("invalid_arguments", "new_name"),
    };
    let result =
        ToolError::new(code, format!("{argument}: {error}")).at(format!("arguments.{argument}"));
    match error {
        DefinitionError::InUse { uses } => {
            let paths: Vec<&str> = uses.iter().map(|r| r.path.as_str()).collect();
            result.with(json!({ "used_by": paths }))
        }
        _ => result,
    }
}

fn named_definitions(args: &Args) -> ToolResult {
    let path = args.required_path("project")?;
    let action = args.choice("action", &DEFINITION_ACTIONS)?;
    let kind = match args.str("kind")? {
        None => None,
        Some(_) => {
            let key = args.choice("kind", &DEFINITION_KINDS.map(|(key, _)| key))?;
            DEFINITION_KINDS.into_iter().find(|(k, _)| *k == key)
        }
    };
    if action == "list" {
        return list_definitions(&read_project(&path)?, kind, args.str("name")?);
    }
    let (kind_key, kind) =
        kind.ok_or_else(|| ToolError::invalid("kind", format!("is required for {action}")))?;
    let name = args.required_str("name")?;
    let new_name = args.str("new_name")?;
    if action == "delete" && new_name.is_some() {
        return Err(ToolError::invalid(
            "new_name",
            "only for copy and rename".into(),
        ));
    }
    if kind == DefinitionKind::LoadCaseTitle && action != "rename" {
        let message = "load_case can only be renamed: several load cases can share a title";
        return Err(ToolError::invalid("kind", message.into()));
    }
    let write = args.bool("write")?;
    let mut project = read_project(&path)?;
    let before = project.clone();
    let result_name = match action {
        "copy" => copy_definition(&mut project, kind, name, new_name).map(Some),
        "rename" => {
            let new = args.required_str("new_name")?;
            definition_edit::rename(&mut project, kind, name, new)
                .map(|()| Some(new.trim().to_string()))
        }
        _ => definition_edit::remove(&mut project, kind, name).map(|()| None),
    }
    .map_err(|e| definition_error(&e, name))?;
    let errors = project::validate(&project);
    if !errors.is_empty() {
        return Err(ToolError::input(
            "invalid_value",
            "the changed project is invalid",
            &InputErrors(errors),
        ));
    }
    let used_by = match &result_name {
        Some(new) => use_paths(&project, kind, new),
        None => Vec::new(),
    };
    let changed = project != before;
    if changed {
        // e.g. a speed the load generator reads by name, or a mass case whose
        // new name makes the titles of its load cases too long
        if let Err(error) = build(&project, &path) {
            // one that could not be built before can still be changed
            if build(&before, &path).is_ok() {
                return Err(error);
            }
        }
    }
    let (written, backup) = if write && changed {
        (true, save(&project, &path)?)
    } else {
        (false, None)
    };
    // without VB or VMC the load generator leaves out their load cases
    let fixed = definition_edit::fixed_names(&before, kind).contains(&name);
    let new = result_name.as_ref();
    let arrow = new.map_or(String::new(), |new| format!(" -> {new}"));
    answer(
        format!(
            "{action} {kind_key} {name}{arrow}: used by {} field(s); {}",
            used_by.len(),
            if written {
                format!("written to {}", path.display())
            } else if !changed {
                "project unchanged".into()
            } else {
                "not written (write: true to save)".into()
            }
        ),
        json!({ "action": action, "kind": kind_key, "name": name, "new_name": result_name,
                "fixed": fixed, "used_by": used_by, "changed": changed, "written": written, "backup": backup }),
    )
}

/// Copies a definition; the name of the copy (`new_name` or a free one).
fn copy_definition(
    project: &mut Project,
    kind: DefinitionKind,
    name: &str,
    new_name: Option<&str>,
) -> Result<String, DefinitionError> {
    if !kind.is_managed() {
        return Err(DefinitionError::NotManaged { kind });
    }
    let copy = definition_edit::copy(project, kind, name)
        .ok_or_else(|| DefinitionError::Unknown { name: name.into() })?;
    match new_name {
        None => Ok(copy),
        Some(new) => {
            definition_edit::rename(project, kind, &copy, new)?;
            Ok(new.trim().to_string())
        }
    }
}

/// The definitions of one kind or all, or the one called `name`.
fn list_definitions(
    project: &Project,
    only_kind: Option<(&str, DefinitionKind)>,
    only_name: Option<&str>,
) -> ToolResult {
    let mut entries = Vec::new();
    let mut unused = 0;
    for (key, kind) in DEFINITION_KINDS {
        if only_kind.is_some_and(|(_, only)| only != kind) {
            continue;
        }
        let fixed = definition_edit::fixed_names(project, kind);
        for name in definition_edit::names(project, kind) {
            if only_name.is_some_and(|only| only != name) {
                continue;
            }
            let used_by = use_paths(project, kind, name);
            unused += usize::from(used_by.is_empty());
            let mut entry = json!({ "kind": key, "name": name, "used_by": used_by });
            if fixed.contains(&name) {
                entry["fixed"] = json!(true);
            }
            entries.push(entry);
        }
    }
    if let (true, Some(name)) = (entries.is_empty(), only_name) {
        let unknown = DefinitionError::Unknown { name: name.into() };
        return Err(definition_error(&unknown, name));
    }
    answer(
        format!(
            "{} definition(s), {unused} without a reference",
            entries.len()
        ),
        json!({ "definitions": entries }),
    )
}

// ---------------------------------------------------------------------
// library
// ---------------------------------------------------------------------

fn library_list(args: &Args) -> ToolResult {
    let libraries = libraries(args)?;
    let kind = args.str("kind")?;
    let filter = args.str("filter")?.map(str::to_lowercase);
    let keep = |k: &str, name: &str, label: Option<&str>| {
        kind.is_none_or(|w| w == k)
            && filter.as_ref().is_none_or(|f| {
                name.to_lowercase().contains(f)
                    || label.is_some_and(|l| l.to_lowercase().contains(f))
            })
    };
    let mut entries = Vec::new();
    for loaded in &libraries {
        let lib = &loaded.library;
        let file = &loaded.file_name;
        for ply in &lib.laminates.ply_materials {
            if keep("ply", &ply.name, ply.label.as_deref()) {
                entries.push(
                    json!({ "library": file, "kind": "ply", "name": ply.name, "label": ply.label,
                    "fibre": lib.fibre(&ply.name).map(|f| f.label()), "form": ply.form.label(),
                    "ply_thickness_mm": ply.ply_thickness_mm }),
                );
            }
        }
        for core in &lib.laminates.core_materials {
            if keep("core", &core.name, core.label.as_deref()) {
                entries.push(json!({ "library": file, "kind": "core", "name": core.name, "label": core.label,
                    "core_kind": to_value(&core.kind), "density_kg_per_m3": core.density_kg_per_m3 }));
            }
        }
        for stack in &lib.laminates.stacks {
            if keep("stack", &stack.name, stack.label.as_deref()) {
                let preview = library::stack_preview(&lib.laminates, stack);
                entries.push(json!({ "library": file, "kind": "stack", "name": stack.name, "label": stack.label,
                    "zone": lib.standard(&stack.name).map(|s| s.zone.label()),
                    "thickness_mm": preview.as_ref().map(|p| p.thickness_mm),
                    "areal_mass_kg_per_m2": preview.as_ref().map(|p| p.areal_mass_kg_per_m2) }));
            }
        }
        for record in lib.wood.iter().filter(|w| lib.ply(&w.name).is_none()) {
            if keep("wood_data", &record.name, Some(&record.species)) {
                entries.push(
                    json!({ "library": file, "kind": "wood_data", "name": record.name,
                    "species": record.species, "product": record.product.label() }),
                );
            }
        }
    }
    let libs: Vec<Value> = libraries
        .iter()
        .map(|l| json!({ "file": l.file_name, "name": l.library.name, "path": l.path.as_ref().map(|p| p.display().to_string()) }))
        .collect();
    answer(
        format!("{} entries in {} libraries", entries.len(), libs.len()),
        json!({ "libraries": libs, "entries": entries }),
    )
}

fn library_show(args: &Args) -> ToolResult {
    let libraries = libraries(args)?;
    let name = args.required_str("name")?;
    let (loaded, kind, entry) = library::resolve(&libraries, name)
        .map_err(|e| ToolError::new("not_found", e).at("arguments.name"))?;
    let lib = &loaded.library;
    let data = match kind {
        EntryKind::Ply => json!({ "ply_material": lib.ply(&entry), "wood": lib.wood_data(&entry),
                                  "areal_mass_kg_per_m2": lib.ply(&entry).map(library::ply_areal_mass) }),
        EntryKind::Core => json!({ "core_material": lib.core(&entry) }),
        EntryKind::Stack => {
            let stack = lib.stack(&entry).expect("resolved");
            json!({ "stack": stack, "standard": lib.standard(&entry),
                    "preview": library::stack_preview(&lib.laminates, stack) })
        }
        EntryKind::WoodData => json!({ "wood": lib.wood_data(&entry) }),
    };
    let mut data = data;
    data["kind"] = to_value(&kind);
    data["library"] = json!(loaded.file_name);
    data["name"] = json!(entry);
    answer(
        format!(
            "{} {} ({}#{})",
            kind.label(),
            entry,
            loaded.file_name,
            entry
        ),
        data,
    )
}

fn library_import(args: &Args) -> ToolResult {
    let path = args.required_path("project")?;
    let names = args.strings("names")?;
    if names.is_empty() {
        return Err(ToolError::invalid(
            "names",
            "needs at least one entry name".into(),
        ));
    }
    let policy = match args.choice("on_clash", &["rename", "skip"])? {
        "skip" => ClashPolicy::Skip,
        _ => ClashPolicy::Rename,
    };
    let write = args.bool("write")?;
    let libraries = libraries(args)?;
    let mut project = read_project(&path)?;
    let names: Vec<&str> = names.iter().map(String::as_str).collect();
    let report = library::import(&mut project, &libraries, &names, policy)
        .map_err(|e| ToolError::new("not_found", e).at("arguments.names"))?;
    let changed = report.changed();
    let (written, backup) = if write && changed > 0 {
        (true, save(&project, &path)?)
    } else {
        (false, None)
    };
    answer(
        format!(
            "{changed} entr{} to import; {}",
            if changed == 1 { "y" } else { "ies" },
            if written {
                format!("written to {}", path.display())
            } else if changed == 0 {
                "project unchanged".into()
            } else {
                "not written (write: true to save)".into()
            }
        ),
        json!({ "entries": report.entries, "messages": report.lines(), "changed": changed,
                "written": written, "backup": backup }),
    )
}

// ---------------------------------------------------------------------
// optimizer
// ---------------------------------------------------------------------

fn optimize(args: &Args, progress: &mut dyn FnMut(String)) -> ToolResult {
    let path = args.required_path("project")?;
    let apply = args.bool("apply")?;
    let full_output = args.path("full_output")?;
    let mut project = read_project(&path)?;
    let cored = args.strings("core_allowed_zones")?;
    if !cored.is_empty() {
        optimizer::allow_cores(&mut project, &cored);
        let errors = project::validate(&project);
        if !errors.is_empty() {
            return Err(ToolError::input(
                "invalid_value",
                "core_allowed_zones",
                &InputErrors(errors),
            ));
        }
    }
    let mut last = String::new();
    let mut observer = |p: &optimizer::Progress| {
        if p.component != last {
            last = p.component.clone();
            if !last.is_empty() {
                progress(format!("optimizing {}", last));
            }
        }
        true
    };
    let result = optimizer::optimize(&project, &source_name(&path), &mut observer)
        .map_err(|e| ToolError::new("build_failed", e).at(path.display().to_string()))?;
    let report = &result.report;
    let full = match &full_output {
        Some(out) => Some(write_file(out, &optimizer::to_json(report))?),
        None => None,
    };
    let r = to_value(report);
    let zones: Vec<Value> = r["zones"]
        .as_array()
        .into_iter()
        .flatten()
        .map(|z| {
            pick(
                z,
                &[
                    "component",
                    "zone",
                    "optimized",
                    "layup_initial",
                    "layup_optimized",
                    "mass_initial_kg",
                    "mass_optimized_kg",
                    "strength_margin_optimized",
                    "buckling_margin_optimized",
                    "governing",
                    "governing_detail",
                    "feasible",
                ],
            )
        })
        .collect();
    let webs: Vec<Value> = r["webs"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|w| w["position_initial_pct"] != w["position_optimized_pct"])
        .map(|w| {
            pick(
                w,
                &[
                    "component",
                    "number",
                    "position_initial_pct",
                    "position_optimized_pct",
                ],
            )
        })
        .collect();
    let mut data = json!({
        "feasible": report.feasible, "feasible_initial": report.feasible_initial,
        "converged": report.converged,
        "mass_initial_kg": report.mass_initial_kg, "mass_optimized_kg": report.mass_optimized_kg,
        "evaluations": report.evaluations, "runtime_s": report.runtime_s,
        "margin_kind": report.margin_kind,
        "components": r["components"].as_array().into_iter().flatten().map(|c| pick(c, &[
            "component", "count", "mass_initial_kg", "mass_optimized_kg", "strength_margin_initial",
            "strength_margin_optimized", "converged", "continuous_stop", "discrete_stop"])).collect::<Vec<_>>(),
        "zones": zones, "moved_webs": webs, "tapers": r["tapers"].as_array().map_or(0, Vec::len),
        "excluded_checks": report.excluded_checks, "added_cores": report.added_cores,
        "notes": r["notes"], "applied": false, "backup": null, "full_output": full,
    });
    let summary = format!(
        "{}: zone mass of the whole aircraft {:.2} -> {:.2} kg, {}{}",
        path.display(),
        report.mass_initial_kg,
        report.mass_optimized_kg,
        if report.feasible {
            "feasible"
        } else {
            "NOT feasible"
        },
        if report.converged {
            ""
        } else {
            ", NOT converged (see notes)"
        }
    );
    if apply {
        if !report.feasible {
            return Err(ToolError::new(
                "infeasible",
                "the optimized design does not meet every constraint; project not changed",
            )
            .at(path.display().to_string())
            .with(data));
        }
        let backup = save(&result.project, &path)?;
        data["applied"] = json!(true);
        data["backup"] = json!(backup);
        return answer(format!("{summary}; applied to {}", path.display()), data);
    }
    answer(
        format!("{summary}; proposal only (apply: true to write)"),
        data,
    )
}

fn optimize_list_variables(args: &Args) -> ToolResult {
    use optimizer::selection;
    let path = args.required_path("project")?;
    let component = args.str("component")?;
    let project = read_project(&path)?;
    let catalog = selection::catalog(&project);
    let variables: Vec<Value> = catalog
        .iter()
        .filter(|e| component.is_none_or(|c| e.component == c))
        .map(|e| {
            json!({ "id": e.id, "component": e.component, "zone": e.zone, "kind": e.kind.segment(),
                    "label": e.label, "active": e.active(), "deselected": e.deselected,
                    "zone_fixed": e.zone_fixed, "blocked": e.blocked })
        })
        .collect();
    let active = variables.iter().filter(|v| v["active"] == true).count();
    answer(
        format!("{} design variables, {active} active", variables.len()),
        json!({ "variables": variables, "active": active }),
    )
}

fn section_values_tool(args: &Args) -> ToolResult {
    let path = args.required_path("project")?;
    let apply = args.bool("apply")?;
    let mut project = read_project(&path)?;
    let results = section_values::compute(&project)
        .map_err(|e| ToolError::new("sections_failed", e).at(path.display().to_string()))?;
    let changes = section_values::changes(&results);
    let keep = args.strings("keep")?;
    for (i, id) in keep.iter().enumerate() {
        if !changes.iter().any(|c| c.id() == *id) {
            return Err(ToolError::new(
                "not_found",
                format!("unknown value {id} (see the ids of the preview)"),
            )
            .at(format!("arguments.keep[{i}]")));
        }
    }
    let unreliable = changes.iter().filter(|c| !c.reliable).count();
    let (applied, backup) = if apply && !results.is_empty() {
        section_values::apply_except(&mut project, &results, &keep);
        (true, save(&project, &path)?)
    } else {
        (false, None)
    };
    let values: Vec<Value> = changes
        .iter()
        .map(|c| {
            json!({
                "id": c.id(),
                "component": c.component.key(),
                "part": c.part,
                "field": c.quantity.key(),
                "entered": c.entered,
                "computed": c.computed,
                "reliable": c.reliable,
                "differs_strongly": c.differs_strongly(),
                "entered_by_apply": c.applied && !keep.contains(&c.id()),
            })
        })
        .collect();
    let sections: Vec<Value> = results
        .iter()
        .flat_map(|r| r.sections.iter().map(move |s| (r.component, s)))
        .map(|(component, s)| {
            json!({
                "component": component.key(),
                "airfoil": s.name,
                "y_m": s.y_m,
                "reynolds": s.reynolds,
                "reliable": s.polar.reliable,
            })
        })
        .collect();
    answer(
        format!(
            "{} section value(s), {unreliable} not reliable; {}",
            values.len(),
            if applied {
                "entered into the project"
            } else {
                "project unchanged (apply: true to enter them)"
            }
        ),
        json!({ "values": values, "sections": sections, "applied": applied, "backup": backup }),
    )
}

fn set_inactive_variables(args: &Args) -> ToolResult {
    let path = args.required_path("project")?;
    let ids = args.strings("ids")?;
    let mode = args.choice("mode", &["set", "add", "remove"])?;
    let write = args.bool("write")?;
    let mut project = read_project(&path)?;
    let catalog = optimizer::selection::catalog(&project);
    for (i, id) in ids.iter().enumerate() {
        if !catalog.iter().any(|e| &e.id == id) {
            return Err(ToolError::new(
                "not_found",
                format!("unknown design variable {id} (see optimize_list_variables)"),
            )
            .at(format!("arguments.ids[{i}]")));
        }
    }
    let settings = project.optimizer.get_or_insert_with(Default::default);
    let old = settings.inactive_variables.clone();
    let mut new = match mode {
        "set" => ids.clone(),
        "add" => old.iter().chain(ids.iter()).cloned().collect(),
        _ => old.iter().filter(|v| !ids.contains(v)).cloned().collect(),
    };
    let mut seen = std::collections::BTreeSet::new();
    new.retain(|v| seen.insert(v.clone()));
    settings.inactive_variables = new.clone();
    let errors = project::validate(&project);
    if !errors.is_empty() {
        return Err(ToolError::input(
            "invalid_value",
            "the changed project is invalid",
            &InputErrors(errors),
        ));
    }
    let (written, backup) = if write && new != old {
        (true, save(&project, &path)?)
    } else {
        (false, None)
    };
    answer(
        format!(
            "{} inactive variable(s) (was {}); {}",
            new.len(),
            old.len(),
            if written {
                "written".to_string()
            } else if new == old {
                "unchanged".into()
            } else {
                "not written (write: true to save)".into()
            }
        ),
        json!({ "old": old, "new": new, "written": written, "backup": backup }),
    )
}

// ---------------------------------------------------------------------
// modes, schema, decks
// ---------------------------------------------------------------------

fn modes_tool(args: &Args) -> ToolResult {
    use mulabit_core::modal::MassFormulation;
    let path = args.required_path("project")?;
    let half = match args.choice("half", &["full", "symmetric", "antisymmetric"])? {
        "symmetric" => modes::HalfModel::Symmetric,
        "antisymmetric" => modes::HalfModel::Antisymmetric,
        _ => modes::HalfModel::Full,
    };
    let options = modes::ModesOptions {
        elastic_modes: args.usize("count")?.unwrap_or(modes::DEFAULT_ELASTIC_MODES),
        mass_case: args.str("mass_case")?.map(str::to_string),
        half,
        mass_formulation: if args.bool("lumped")? {
            MassFormulation::Lumped
        } else {
            MassFormulation::Consistent
        },
        control_surfaces: match args.choice("control_surfaces", &["project", "rigid", "hinged"])? {
            "rigid" => Some(mulabit_core::project::model::ControlSurfaceModel::Rigid),
            "hinged" => Some(mulabit_core::project::model::ControlSurfaceModel::Hinged),
            _ => None,
        },
        ..modes::ModesOptions::default()
    };
    let include_rigid = args.bool("include_rigid")?;
    let bdf = args.path("bdf")?;
    let project = read_project(&path)?;
    let built = build(&project, &path)?;
    if let Some(name) = &options.mass_case {
        if !built.project.mass_cases.iter().any(|c| &c.name == name) {
            return Err(ToolError::new("not_found", format!("no mass case {name}"))
                .at("arguments.mass_case"));
        }
    }
    let run_options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &run_options);
    let report = modes::evaluate(&built, &runs, &options);
    if report.modes.is_empty() {
        return Err(ToolError::new("modes_failed", report.notes.join("; ")));
    }
    let bdf_path = match &bdf {
        Some(out) => {
            let stick = modes::build_model(&built, &runs, &options)
                .map_err(|e| ToolError::new("modes_failed", e))?;
            let roots = options.elastic_modes
                + if options.half == modes::HalfModel::Full {
                    6
                } else {
                    3
                };
            let deck = mulabit_core::modal::bdf::write(&stick.model, &built.project.name, roots)
                .map_err(|e| ToolError::new("modes_failed", e.to_string()))?;
            Some(write_file(out, &deck)?)
        }
        None => None,
    };
    let r = to_value(&report);
    let list: Vec<Value> = r["modes"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|m| include_rigid || m["rigid_body"] == false)
        .map(|m| {
            pick(
                m,
                &[
                    "number",
                    "frequency_hz",
                    "rigid_body",
                    "generalized_mass_kg",
                    "label",
                    "classification",
                ],
            )
        })
        .collect();
    let first = list
        .iter()
        .find(|m| m["rigid_body"] == false)
        .map_or("-".into(), |m| {
            format!(
                "{} Hz {}",
                fmt(&m["frequency_hz"]),
                m["label"].as_str().unwrap_or("")
            )
        });
    answer(
        format!(
            "mass case {}: {} modes, first elastic {first}; torsion/bending sym {} antisym {}",
            report.mass_case,
            list.len(),
            fmt(&r["wing_torsion_bending_ratio_symmetric"]),
            fmt(&r["wing_torsion_bending_ratio_antisymmetric"])
        ),
        json!({
            "mass_case": r["mass_case"], "half_model": r["half_model"],
            "mass_formulation": r["mass_formulation"], "model_mass_kg": r["model_mass_kg"],
            "model_cg_m": r["model_cg_m"], "rigid_body_modes": r["rigid_body_modes"],
            "modes": list,
            "wing_torsion_bending_ratio_symmetric": r["wing_torsion_bending_ratio_symmetric"],
            "wing_torsion_bending_ratio_antisymmetric": r["wing_torsion_bending_ratio_antisymmetric"],
            "notes": r["notes"], "bdf": bdf_path,
        }),
    )
}

fn schema(args: &Args) -> ToolResult {
    let kind = args.choice(
        "kind",
        &[
            "project",
            "run",
            "optimization",
            "library",
            "input",
            "output",
        ],
    )?;
    let text = match kind {
        "project" => project::schema(),
        "run" => summary::schema(),
        "optimization" => optimizer::schema(),
        "library" => library::schema(),
        "input" => input_json::schema(),
        _ => output_json::schema(),
    };
    if let Some(out) = args.path("output")? {
        let written = write_file(&out, &text)?;
        return answer(
            format!(
                "{kind} schema written to {written} ({} characters)",
                text.len()
            ),
            json!({ "kind": kind, "written": written, "chars": text.len() }),
        );
    }
    let schema: Value = serde_json::from_str(&text).expect("schemas are JSON");
    if let Some(pointer) = args.str("pointer")? {
        let part = schema.pointer(pointer).ok_or_else(|| {
            ToolError::new("not_found", format!("no schema part at {pointer:?}"))
                .at("arguments.pointer")
        })?;
        return answer(
            format!("{kind} schema {pointer:?}"),
            json!({ "kind": kind, "pointer": pointer, "schema": part }),
        );
    }
    let describe = |m: &Value| -> Value {
        m.as_object()
            .map(|m| {
                m.iter()
                    .map(|(k, v)| {
                        let d = v["description"].as_str().unwrap_or("");
                        let first = d.split(". ").next().unwrap_or(d);
                        (k.clone(), json!(first))
                    })
                    .collect::<Map<_, _>>()
            })
            .map_or(Value::Null, Value::Object)
    };
    let definitions: Vec<&String> = schema["$defs"]
        .as_object()
        .map(|d| d.keys().collect())
        .unwrap_or_default();
    answer(
        format!(
            "{kind} schema outline: {} properties, {} definitions (pointer /$defs/<name> for one)",
            schema["properties"].as_object().map_or(0, Map::len),
            definitions.len()
        ),
        json!({ "kind": kind, "id": schema["$id"], "title": schema["title"], "required": schema["required"],
                "properties": describe(&schema["properties"]), "definitions": definitions }),
    )
}

fn run_deck(args: &Args) -> ToolResult {
    let path = args.required_path("deck")?;
    let config = args.path("config")?;
    let parts = includes(args, &[])?;
    let options = RunOptions::from_config(config.as_deref())
        .map_err(|e| ToolError::new("invalid_arguments", e).at("arguments.config"))?;
    let data = if input_json::is_json_path(&path) {
        let text = read_text(&path)?;
        let doc = input_json::from_json(&text).map_err(|e| {
            ToolError::input(
                "invalid_deck",
                &format!("JSON input {}", path.display()),
                &e,
            )
        })?;
        input_json::to_dat(&doc).map_err(|e| {
            ToolError::input(
                "invalid_deck",
                &format!("JSON input {}", path.display()),
                &e,
            )
        })?
    } else {
        std::fs::read(&path).map_err(|e| ToolError::io(&path, e))?
    };
    let results = mulabit_core::aero::cards::run_bytes(data.clone(), &options);
    let file = path.to_string_lossy();
    let context = output_json::RunContext {
        file: &file,
        data: &data,
        params: &options.params,
    };
    let document = output_json::build(&results, &context);
    let full = match args.path("full_output")? {
        Some(out) => Some(write_file(&out, &output_json::to_string(&document))?),
        None => None,
    };
    let output = to_value(&document);
    let kind = output["strength"]["margin_kind"]
        .as_str()
        .unwrap_or("rf")
        .to_string();
    let diagnostics = deck_diagnostics(&output, true);
    let count = |s: &str| {
        diagnostics
            .as_array()
            .map_or(0, |d| d.iter().filter(|x| x["severity"] == s).count())
    };
    let (errors, warnings) = (count("error"), count("warning"));
    let governing = &output["strength"]["governing"];
    let governing = if governing.is_null() {
        Value::Null
    } else {
        json!({ "position_m": governing["position_m"], "utilization": governing["utilization"],
                "margin": governing.get(&kind), "sufficient": governing["sufficient"],
                "load_case": governing["governing_load_case"] })
    };
    let root = deck_section_loads(&output)
        .as_array()
        .and_then(|s| s.first().cloned());
    let mut data = json!({
        "file": file, "margin_kind": kind, "safety_factor": output["strength"]["safety_factor"],
        "load_basis": "limit",
        "counts": { "error": errors, "warning": warnings },
        "errors": diagnostics.as_array().into_iter().flatten().filter(|d| d["severity"] == "error").take(20).cloned().collect::<Vec<_>>(),
        "load_case_count": output["load_cases"].as_array().map_or(0, Vec::len)
            + output["fuselage"]["load_cases"].as_array().map_or(0, Vec::len),
        "root_loads": root, "governing": governing,
        "stations_not_computed": output["strength"]["stations_not_computed"],
        "full_output": full,
    });
    let has = |p: &str| parts.iter().any(|x| x == p);
    if has("stations") {
        data["stations"] = deck_stations(&output);
    }
    if has("load_cases") {
        data["load_cases"] = deck_load_cases(&output);
    }
    if has("section_loads") {
        data["section_loads"] = deck_section_loads(&output);
    }
    if has("diagnostics") {
        data["diagnostics"] = diagnostics.clone();
    }
    let g = &data["governing"];
    answer(
        format!(
            "{}: {} load case(s); governing {kind} {}; {errors} error(s), {warnings} warning(s)",
            path.display(),
            data["load_case_count"],
            if g.is_null() {
                "-".to_string()
            } else {
                format!(
                    "{} (J {}) at {} m, LC {}",
                    fmt(&g["margin"]),
                    fmt(&g["utilization"]),
                    fmt(&g["position_m"]),
                    g["load_case"]
                )
            }
        ),
        data,
    )
}
