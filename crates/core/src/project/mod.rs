//! Aircraft project: one file, every quantity entered once; the component
//! decks (wing, horizontal tail, vertical tail, fuselage segments) are
//! generated from it
//! (docs/PROJECT.md).
//!
//! * [`model`]: the project file types (JSON, schema via schemars),
//! * [`derive`]: derived quantities (MAC, neutral points, tail arm, CG in
//!   global x and % MAC, LADA masses, named points),
//! * [`loads`]: load cases resolved to numbers; [`loads::LoadGenerator`] is
//!   the plug-in point of the load sources,
//! * [`regulation`]: the regulation load generator (CS/FAR 23 limit loads
//!   of wing, tails and fuselage; two stages: wing deck first),
//! * [`build`]: the component decks as input documents,
//! * [`checks`]: consistency diagnostics,
//! * [`environment`]: material data set per condition, zone and load,
//! * [`control`]: control surfaces (CS-23 cases, beam on two hinges,
//!   section analysis, reactions fed back to the parent),
//! * [`summary`]: `project run` (aircraft summary, JSON with schema),
//! * [`layup`]: lay-up zones from ply/core stacks (SCHI/SCHA generation,
//!   ABD, minimum lay-up),
//! * [`layup_edit`]: changes of the stacks by hand (GUI),
//! * [`condition_edit`]: changes of the material data sets and environments
//!   by hand (GUI),
//! * [`definition_edit`]: names of the stacks, airfoils, materials, mass
//!   cases, points, speeds, load cases ...: used by, copy, rename, delete,
//!   choices, unknown names,
//! * [`table_edit`]: rows of the input tables by hand (GUI),
//! * [`new_project`]: a new project from a template,
//! * [`cross_section_edit`]: named cross sections of the fuselage by hand
//!   (GUI),
//! * [`profile_edit`]: named cap profiles by hand (GUI),
//! * [`geometry_edit`]: changes of planform, ribs, webs, frames and cutouts
//!   by hand (GUI),
//! * [`frames`]: ribs and frames (panel boundaries, load introduction),
//! * [`frame_rings`]: frames with a profile (ring mass, bending stiffness),
//! * [`fuselage_segments`]: the forward and rear fuselage cantilevers
//!   derived from the structure over the whole length,
//! * [`pressurization`]: cabin pressure between the pressure bulkheads,
//! * [`pressure_bulkhead`]: check of the pressure bulkheads,
//! * [`stiffness`]: stiffness targets against the computed decks,
//! * [`masses`]: mass breakdown (empty mass, mass items, derived fuselage
//!   structure, mass table and centre of gravity per mass case),
//! * [`modes`]: stick model and normal modes (beams along the elastic
//!   axes, masses of a mass case; docs/MODES.md),
//! * [`library`]: material and lay-up library files (public library
//!   compiled in, user libraries), import into a project, change check,
//! * [`optimizer`]: lay-up optimizer (ply counts and core thicknesses for
//!   minimum mass under strength, buckling, minimum lay-up, stiffness and
//!   manufacturing constraints).

pub mod airfoil_files;
pub mod airfoils;
pub mod airplane_lattice;
pub mod box_layout;
pub mod buckling;
pub mod build;
pub mod canard;
pub mod carry_through;
pub mod checks;
pub mod condition_edit;
pub mod control;
pub mod critical;
pub mod cross_section_edit;
pub mod damage_tolerance;
pub mod definition_edit;
pub mod derive;
pub mod drag;
pub mod drag_fit;
pub mod environment;
pub mod flight_modes;
pub mod frame_rings;
pub mod frames;
pub mod fuel;
pub mod fuselage_mass;
pub mod fuselage_moment;
pub mod fuselage_segments;
pub mod geometry_drag;
pub mod geometry_edit;
pub mod geometry_rows;
pub mod layup;
pub mod layup_edit;
pub mod library;
pub mod loads;
pub mod masses;
pub mod maximum_lift;
pub mod model;
pub mod modes;
pub mod new_project;
pub mod optimizer;
mod owner;
pub mod performance;
pub mod ply_strength;
pub mod pressure_bulkhead;
pub mod pressurization;
pub mod profile_edit;
pub mod regulation;
pub mod section_values;
pub mod shear_center;
pub mod simple_sections;
pub mod slender_body;
pub mod stability;
pub mod stiffness;
pub mod summary;
pub mod sweep;
pub mod table_edit;
pub mod tip_fins;
pub mod window_row;

pub use model::*;

use crate::input::json::{self as input_json, InputError, InputErrors};
use crate::params::Params;
use serde_json::Value;
use std::path::{Path, PathBuf};
use std::sync::OnceLock;

/// `$id` of the project JSON Schema.
pub const SCHEMA_ID: &str = "urn:mulabit:project-schema";

/// A project with everything derived from it.
#[derive(Clone, Debug)]
pub struct Built {
    pub project: Project,
    pub derived: derive::Derived,
    pub loads: loads::ResolvedLoads,
    pub decks: Vec<build::ComponentDeck>,
    pub diagnostics: Vec<checks::CheckDiagnostic>,
    /// Control surfaces with generated loads: beam, section analysis,
    /// reactions fed back to the parent.
    pub surfaces: Vec<control::SurfaceResult>,
    /// Lay-up zones with ABD matrices and minimum lay-up status.
    pub layup: Vec<layup::ZoneReport>,
    /// The environment of this build; None without `environments`.
    pub environment: Option<environment::BuiltEnvironment>,
    /// The project as entered and the builds of the further environments
    /// (first environment only; `project` then holds the substituted
    /// material values, see [`Built::input_project`]).
    pub environments: Option<environment::EnvironmentSet>,
}

/// Does a JSON text look like a project file (`"format": "mulabit-project"`)?
pub fn is_project_json(text: &str) -> bool {
    serde_json::from_str::<Value>(text)
        .ok()
        .and_then(|v| {
            v.get("format")
                .and_then(Value::as_str)
                .map(|f| f == FORMAT_NAME)
        })
        .unwrap_or(false)
}

/// The JSON Schema of [`Project`] (draft 2020-12) as a value.
pub fn schema_value() -> Value {
    let mut schema = schemars::schema_for!(Project);
    schema.insert("$id".to_string(), SCHEMA_ID.into());
    crate::output::json::canonical_schema_text(schema.to_value())
}

/// The JSON Schema of the project file, pretty-printed with a final
/// newline (content of `docs/schema/mulabit-project.schema.json`).
pub fn schema() -> String {
    let mut text = serde_json::to_string_pretty(&schema_value()).expect("schema serializes");
    text.push('\n');
    text
}

/// Validator of the project document with the structure steps as plain
/// objects (they are checked per step with the input-step schemas).
fn document_validator() -> &'static jsonschema::Validator {
    static VALIDATOR: OnceLock<jsonschema::Validator> = OnceLock::new();
    VALIDATOR.get_or_init(|| {
        let mut schema = schema_value();
        if let Some(step) = schema.pointer_mut("/$defs/Step") {
            *step = serde_json::json!({ "type": "object" });
        }
        jsonschema::validator_for(&schema).expect("project schema is valid")
    })
}

/// Structure step lists of a project value with their paths.
fn structure_lists(value: &Value) -> Vec<(String, &Vec<Value>)> {
    let mut lists = Vec::new();
    for surface in ["wing", "horizontal_tail", "vertical_tail"] {
        if let Some(steps) = value
            .pointer(&format!("/components/{surface}/structure"))
            .and_then(Value::as_array)
        {
            lists.push((format!("components.{surface}.structure"), steps));
        }
    }
    for parent in ["wing", "horizontal_tail", "vertical_tail"] {
        let Some(surfaces) = value
            .pointer(&format!("/components/{parent}/control_surfaces"))
            .and_then(Value::as_array)
        else {
            continue;
        };
        for (i, surface) in surfaces.iter().enumerate() {
            if let Some(steps) = surface.get("structure").and_then(Value::as_array) {
                lists.push((
                    format!("components.{parent}.control_surfaces[{i}].structure"),
                    steps,
                ));
            }
        }
    }
    if let Some(ranges) = value
        .pointer("/components/fuselage/structure/ranges")
        .and_then(Value::as_array)
    {
        for (i, range) in ranges.iter().enumerate() {
            if let Some(steps) = range.get("structure").and_then(Value::as_array) {
                lists.push((
                    format!("components.fuselage.structure.ranges[{i}].structure"),
                    steps,
                ));
            }
        }
    }
    if let Some(segments) = value
        .pointer("/components/fuselage/segments")
        .and_then(Value::as_array)
    {
        for (i, segment) in segments.iter().enumerate() {
            if let Some(steps) = segment.get("structure").and_then(Value::as_array) {
                lists.push((
                    format!("components.fuselage.segments[{i}].structure"),
                    steps,
                ));
            }
        }
    }
    lists
}

/// Read a project file: schema (with the paths of offending fields), then
/// the semantic rules ([`validate`]).
pub fn from_json(text: &str) -> Result<Project, InputErrors> {
    let mut value: Value = serde_json::from_str(text).map_err(|e| {
        InputErrors(vec![InputError::new(
            "(document)",
            format!("not valid JSON: {e}"),
        )])
    })?;
    if let Some(laminates) = value.get_mut("laminates") {
        model::read_former_core_fields(laminates);
    }
    let mut errors = input_json::validate::validator_errors(document_validator(), &value, "");
    for (path, steps) in structure_lists(&value) {
        for (i, step) in steps.iter().enumerate() {
            errors.extend(input_json::validate::check_step_schema(
                step,
                &format!("{path}[{i}]"),
            ));
        }
    }
    if !errors.is_empty() {
        return Err(InputErrors(errors));
    }
    let mut project: Project = serde_json::from_value(value)
        .map_err(|e| InputErrors(vec![InputError::new("(document)", e.to_string())]))?;
    crate::aero::polar::cache::remember(&project.polar_cache);
    // derivation errors are reported again by `validate`
    let _ = fuselage_segments::resolve(&mut project);
    let errors = validate(&project);
    if errors.is_empty() {
        Ok(project)
    } else {
        Err(InputErrors(errors))
    }
}

/// JSON text of a project (pretty, innermost objects on one line, final
/// newline).
pub fn to_json(project: &Project) -> String {
    let text = serde_json::to_string_pretty(project).expect("project serializes");
    let mut text = input_json::inline_innermost(&text);
    text.push('\n');
    text
}

/// Planform tables of the wing and the horizontal tail: at least two
/// points, from the root (y = 0) outward, chords > 0 (0 only at the tip).
fn planform_rules(project: &Project, error: &mut dyn FnMut(&str, String)) {
    let c = &project.components;
    let surfaces = [
        ("wing", Some(&c.wing)),
        ("horizontal_tail", c.horizontal_tail.as_ref()),
    ];
    for (name, surface) in surfaces {
        let Some(surface) = surface else {
            continue;
        };
        let planform = &surface.planform;
        let chord: Vec<[f64; 2]> = planform.chord.iter().map(|p| [p.y_m, p.chord_m]).collect();
        let edge: Vec<[f64; 2]> = (planform.leading_edge.iter())
            .map(|p| [p.y_m, p.x_m])
            .collect();
        for (key, table) in [("chord", &chord), ("leading_edge", &edge)] {
            let path = format!("components.{name}.planform.{key}");
            if table.len() < 2 {
                error(&path, "needs at least two points (root and tip)".into());
                continue;
            }
            if table.iter().flatten().any(|v| !v.is_finite()) {
                error(&path, "all values must be finite".into());
            } else if table[0][0] != 0.0 {
                error(&path, "must start at the root, y_m = 0".into());
            } else if table.windows(2).any(|w| w[1][0] <= w[0][0]) {
                error(&path, "y_m must rise from the root to the tip".into());
            }
        }
        for (k, p) in chord.iter().enumerate() {
            let tip = k > 0 && k + 1 == chord.len();
            if p[1] < 0.0 || (p[1] == 0.0 && !tip) {
                error(
                    &format!("components.{name}.planform.chord[{k}].chord_m"),
                    "must be > 0 (0 only at the tip)".into(),
                );
            }
        }
    }
}

/// Chord input of the control surfaces: one of the two forms, inside the
/// parent chord; only a wing flap can lie under the wing.
fn control_surface_chord_rules(project: &Project, error: &mut dyn FnMut(&str, String)) {
    for (parent, surfaces) in project.components.control_surface_lists() {
        for (i, surface) in surfaces.iter().enumerate() {
            let path = format!("components.{}.control_surfaces[{i}]", parent.key());
            match (surface.chord_pct, surface.chord_m) {
                (Some(pct), None) if pct > 0.0 && pct < 100.0 => {}
                (Some(pct), None) => error(
                    &format!("{path}.chord_pct"),
                    format!("{pct} must lie between 0 and 100 %"),
                ),
                (None, Some(ends)) => {
                    for (key, y, chord) in [
                        ("inner", surface.y_start_m, ends.inner),
                        ("outer", surface.y_end_m, ends.outer),
                    ] {
                        let limit = project.components.parent_chord_at(parent, y);
                        if !(chord > 0.0 && chord < limit) {
                            error(
                                &format!("{path}.chord_m.{key}"),
                                format!(
                                    "{chord} m must lie between 0 and the local chord {limit:.3} m"
                                ),
                            );
                        }
                    }
                }
                _ => error(
                    &path,
                    "give the chord either as chord_pct or as chord_m (both ends)".into(),
                ),
            }
            if surface.nested
                && !(parent == ParentComponent::Wing && surface.motion == SurfaceMotion::Symmetric)
            {
                error(
                    &format!("{path}.nested"),
                    "only for a flap of the wing (motion symmetric)".into(),
                );
            }
        }
    }
}

/// Rules of the V-tail input (docs/PROJECT.md, "V-tail"): contradictions
/// with a conventional tail are rejected, nothing is ignored silently.
fn v_tail_rules(project: &Project, error: &mut dyn FnMut(&str, String)) {
    for (parent, surfaces) in project.components.control_surface_lists() {
        let v_tail = parent == ParentComponent::HorizontalTail
            && project
                .components
                .horizontal_tail
                .as_ref()
                .is_some_and(|t| t.role.is_v_tail());
        for (i, surface) in surfaces.iter().enumerate() {
            if surface.ruddervator.is_some() && !v_tail {
                error(
                    &format!(
                        "components.{}.control_surfaces[{i}].ruddervator",
                        parent.key()
                    ),
                    "only for the control surface of a V-tail (horizontal_tail.role = \"v_tail\")"
                        .into(),
                );
            }
        }
    }
    let Some(tail) = project
        .components
        .horizontal_tail
        .as_ref()
        .filter(|t| t.role.is_v_tail())
    else {
        return;
    };
    if project.components.vertical_tail.is_some() {
        error(
            "components.vertical_tail",
            "a V-tail (horizontal_tail.role = \"v_tail\") replaces the vertical tail: remove \
             vertical_tail or use role \"tail\" (a Y-tail is not modelled)"
                .into(),
        );
    }
    let dihedral = tail.placement.dihedral_deg;
    if !(dihedral > 0.0 && dihedral < 90.0) {
        error(
            "components.horizontal_tail.placement.dihedral_deg",
            format!(
                "a V-tail needs the dihedral of its panels between 0 and 90 deg (found {dihedral}; \
                 an inverted V is not modelled)"
            ),
        );
    }
    let list = "components.horizontal_tail.control_surfaces";
    match tail.control_surfaces.as_slice() {
        [surface] => {
            let path = format!("{list}[0]");
            if surface.motion != SurfaceMotion::Symmetric {
                error(
                    &format!("{path}.motion"),
                    "a ruddervator moves equally as elevator and oppositely as rudder: leave \
                     motion out"
                        .into(),
                );
            }
            match (&surface.ruddervator, &surface.deflection_limits_deg) {
                (None, _) => error(
                    &format!("{path}.ruddervator"),
                    "the control surface of a V-tail needs its elevator and rudder limits".into(),
                ),
                (_, None) => error(
                    &format!("{path}.deflection_limits_deg"),
                    "the control surface of a V-tail needs its combined travel".into(),
                ),
                (Some(input), Some(travel)) => {
                    let elevator = input.elevator_limits_deg;
                    for (name, value, limit) in [
                        (
                            "elevator_limits_deg.trailing_edge_down_deg",
                            elevator.trailing_edge_down_deg,
                            travel.trailing_edge_down_deg,
                        ),
                        (
                            "elevator_limits_deg.trailing_edge_up_deg",
                            elevator.trailing_edge_up_deg,
                            travel.trailing_edge_up_deg,
                        ),
                        (
                            "rudder_limit_deg",
                            input.rudder_limit_deg,
                            travel
                                .trailing_edge_down_deg
                                .min(travel.trailing_edge_up_deg),
                        ),
                    ] {
                        if !(value > 0.0 && value <= limit) {
                            error(
                                &format!("{path}.ruddervator.{name}"),
                                format!(
                                    "{value} deg must be above 0 and not above the combined \
                                     travel {limit} deg (deflection_limits_deg)"
                                ),
                            );
                        }
                    }
                    if input
                        .rudder_pilot_control
                        .is_some_and(|p| p.kind != PilotControlKind::Pedals)
                    {
                        error(
                            &format!("{path}.ruddervator.rudder_pilot_control.kind"),
                            "the rudder axis is moved by pedals".into(),
                        );
                    }
                    if surface
                        .pilot_control
                        .is_some_and(|p| p.kind == PilotControlKind::Pedals)
                    {
                        error(
                            &format!("{path}.pilot_control.kind"),
                            "the elevator axis is moved by stick or wheel (pedals: \
                             ruddervator.rudder_pilot_control)"
                                .into(),
                        );
                    }
                }
            }
        }
        other => error(
            list,
            format!(
                "a V-tail needs exactly one control surface per panel (found {})",
                other.len()
            ),
        ),
    }
    if !project.load_cases.horizontal_tail.is_empty() {
        error(
            "load_cases.horizontal_tail",
            "the loads of a V-tail come from the generator (load_cases.source = \"regulation\"); \
             listed tail loads are defined for a tail without dihedral"
                .into(),
        );
    }
    if let Some(input) = &project.load_cases.regulation {
        if input.fin_aspect_ratio_factor.is_some() {
            error(
                "load_cases.regulation.fin_aspect_ratio_factor",
                "a V-tail has no fin: its side-force slope comes from the panels".into(),
            );
        }
    }
}

/// Semantic rules the schema cannot express.
pub fn validate(project: &Project) -> Vec<InputError> {
    let (resolved, mut errors) = fuselage_segments::resolved(project);
    let project = resolved.as_ref();
    let mut error = |path: &str, message: String| errors.push(InputError::new(path, message));
    if let Some(h) = project
        .load_cases
        .regulation
        .as_ref()
        .and_then(|r| r.max_operating_altitude_m)
        .filter(|h| !(h.is_finite() && *h >= 0.0))
    {
        error(
            "load_cases.regulation.max_operating_altitude_m",
            format!("{h} m is not an altitude >= 0"),
        );
    }
    if project.format != FORMAT_NAME {
        error(
            "format",
            format!("must be \"{FORMAT_NAME}\" (found \"{}\")", project.format),
        );
    }
    let major = SCHEMA_VERSION.split('.').next().unwrap_or("1");
    if project.schema_version.split('.').next() != Some(major) {
        error(
            "schema_version",
            format!(
                "version {} is not supported (this program reads {SCHEMA_VERSION})",
                project.schema_version
            ),
        );
    }
    let unique = |names: Vec<&str>, path: &str, error: &mut dyn FnMut(&str, String)| {
        let mut seen = std::collections::BTreeSet::new();
        for name in names {
            if !seen.insert(name) {
                error(path, format!("name \"{name}\" is used twice"));
            }
        }
    };
    unique(
        project.mass_cases.iter().map(|c| c.name.as_str()).collect(),
        "mass_cases",
        &mut error,
    );
    unique(
        project
            .reference_points
            .iter()
            .map(|p| p.name.as_str())
            .collect(),
        "reference_points",
        &mut error,
    );
    let wing = &project.components.wing;
    unique(
        wing.alpha_distributions
            .iter()
            .map(|d| d.name.as_str())
            .collect(),
        "components.wing.alpha_distributions",
        &mut error,
    );
    unique(
        wing.control_surfaces
            .iter()
            .map(|d| d.name.as_str())
            .collect(),
        "components.wing.control_surfaces",
        &mut error,
    );
    if let Some(tail) = &project.components.horizontal_tail {
        unique(
            tail.control_surfaces
                .iter()
                .map(|d| d.name.as_str())
                .collect(),
            "components.horizontal_tail.control_surfaces",
            &mut error,
        );
    }
    if let Some(fin) = &project.components.vertical_tail {
        unique(
            fin.control_surfaces
                .iter()
                .map(|d| d.name.as_str())
                .collect(),
            "components.vertical_tail.control_surfaces",
            &mut error,
        );
        validate_fin_attachment(project, fin, &mut error);
        if fin.rudder_chord_pct.is_some() && !fin.control_surfaces.is_empty() {
            error(
                "components.vertical_tail.rudder_chord_pct",
                "give the rudder either as rudder_chord_pct or in control_surfaces, not both"
                    .into(),
            );
        }
        // the structural model: all fields together
        let model_fields = [
            ("deck_name", fin.deck_name.is_some()),
            ("title", fin.title.is_some()),
            (
                "lift_slope_fraction_of_2pi",
                fin.lift_slope_fraction_of_2pi.is_some(),
            ),
            ("output_station_step_m", fin.output_station_step_m.is_some()),
            ("structure", !fin.structure.is_empty()),
        ];
        let given: Vec<&str> = model_fields.iter().filter(|f| f.1).map(|f| f.0).collect();
        let missing: Vec<&str> = model_fields.iter().filter(|f| !f.1).map(|f| f.0).collect();
        if !given.is_empty() && !missing.is_empty() {
            error(
                "components.vertical_tail",
                format!(
                    "the fin structure model needs {} together (given: {}; missing: {})",
                    model_fields.map(|f| f.0).join(", "),
                    given.join(", "),
                    missing.join(", ")
                ),
            );
        }
        if !fin.layup_zones.is_empty() && fin.structure.is_empty() {
            error(
                "components.vertical_tail.layup_zones",
                "lay-up zones need the fin structure (structure, deck_name, ...)".into(),
            );
        }
        if fin.mass_kg.is_some_and(|m| m < 0.0) {
            error("components.vertical_tail.mass_kg", "must be >= 0".into());
        }
        if fin.output_station_step_m.is_some_and(|s| s <= 0.0) {
            error(
                "components.vertical_tail.output_station_step_m",
                "must be > 0".into(),
            );
        }
        if fin.control_surfaces.len() > 1 && fin.has_deck() {
            error(
                "components.vertical_tail.control_surfaces",
                "the fin deck takes one rudder (one control surface)".into(),
            );
        }
    }
    if project.mass_cases.is_empty() {
        error("mass_cases", "at least one mass case is needed".into());
    }
    let has_stacks = project
        .laminates
        .as_ref()
        .is_some_and(|l| !l.stacks.is_empty());
    if project.materials.items.is_empty() && !has_stacks {
        error(
            "materials.items",
            "at least one material (or a laminates stack) is needed".into(),
        );
    }
    if let Some(tail) = &project.components.horizontal_tail {
        if !tail.fuel_tanks.is_empty() {
            error(
                "components.horizontal_tail.fuel_tanks",
                "only the wing has fuel tanks".into(),
            );
        }
        if !tail.alpha_distributions.is_empty() {
            error(
                "components.horizontal_tail.alpha_distributions",
                "the horizontal tail gets one elevator distribution per load case".into(),
            );
        }
    }
    planform_rules(project, &mut error);
    control_surface_chord_rules(project, &mut error);
    v_tail_rules(project, &mut error);
    let mut decks = vec![wing.deck_name.as_str()];
    decks.extend(
        project
            .components
            .horizontal_tail
            .iter()
            .map(|t| t.deck_name.as_str()),
    );
    decks.extend(
        project
            .components
            .vertical_tail
            .iter()
            .filter_map(|f| f.deck_name.as_deref()),
    );
    if let Some(fuselage) = &project.components.fuselage {
        decks.extend(fuselage.segments.iter().map(|s| s.deck_name.as_str()));
        unique(
            fuselage.segments.iter().map(|s| s.name.as_str()).collect(),
            "components.fuselage.segments",
            &mut error,
        );
        cross_section_rules(fuselage, &mut error);
        unique(
            fuselage
                .cross_sections
                .iter()
                .map(|s| s.name.as_str())
                .collect(),
            CROSS_SECTIONS_PATH,
            &mut error,
        );
        let range = derive::SHAPE_FACTOR_RANGE;
        for (i, point) in fuselage.height.iter().enumerate() {
            for (key, factor) in [
                ("upper_shape_factor", point.upper_shape_factor),
                ("lower_shape_factor", point.lower_shape_factor),
            ] {
                if let Some(f) = factor.filter(|f| !range.contains(f)) {
                    error(
                        &format!("components.fuselage.height[{i}].{key}"),
                        format!(
                            "{f} liegt nicht zwischen {} und {}",
                            range.start(),
                            range.end()
                        ),
                    );
                }
            }
        }
    }
    unique(decks, "deck_name", &mut error);
    let aero = &project.aerodynamics;
    for (key, value) in [
        ("cl_max_clean", aero.cl_max_clean),
        ("cl_max_flaps", aero.cl_max_flaps),
    ] {
        if value.is_some_and(|v| v <= 0.0) {
            error(&format!("aerodynamics.{key}"), "must be > 0".into());
        }
    }
    if aero.cl_min.is_some_and(|v| v >= 0.0) {
        error("aerodynamics.cl_min", "must be < 0".into());
    }
    if aero.cl_max_flaps.is_some() && aero.cl_max_clean.is_none() {
        error(
            "aerodynamics.cl_max_flaps",
            "needs aerodynamics.cl_max_clean (the clean stall speed)".into(),
        );
    }
    if let Some(drag) = &aero.drag {
        if drag.zero_lift.is_nan() || drag.zero_lift < 0.0 {
            error("aerodynamics.drag.zero_lift", "must be >= 0".into());
        }
        if !(0.0..=1.0).contains(&drag.oswald_factor) || drag.oswald_factor == 0.0 {
            error(
                "aerodynamics.drag.oswald_factor",
                "must be > 0 and <= 1".into(),
            );
        }
    }
    if let Some(p) = &aero.drag_penalty {
        for (name, value) in [
            ("fraction", p.fraction),
            ("induced_fraction", p.induced_fraction.unwrap_or(0.0)),
            ("landing_gear_area_m2", p.landing_gear_area_m2),
            ("other_area_m2", p.other_area_m2),
        ] {
            if !(value.is_finite() && value >= 0.0) {
                error(
                    &format!("aerodynamics.drag_penalty.{name}"),
                    "must be >= 0".into(),
                );
            }
        }
    }
    if let Some(m) = &aero.drag_measurements {
        drag_fit::validate(m, &mut error);
    }
    if let Some(p) = &project.performance {
        let positive = |v: f64| v.is_finite() && v > 0.0;
        if !positive(p.propeller_efficiency) || p.propeller_efficiency > 1.0 {
            error(
                "performance.propeller_efficiency",
                "must be > 0 and <= 1".into(),
            );
        }
        if !positive(p.fuel_consumption_kg_per_kwh) {
            error(
                "performance.fuel_consumption_kg_per_kwh",
                "must be > 0".into(),
            );
        }
        match p.power_lapse {
            model::PowerLapse::DensityPower(n) if !positive(n) => error(
                "performance.power_lapse.density_power",
                "must be > 0".into(),
            ),
            model::PowerLapse::FlatRated {
                up_to_altitude_m,
                density_power,
            } if !(positive(density_power)
                && (0.0..=crate::consts::ISA_TROPOPAUSE).contains(&up_to_altitude_m)) =>
            {
                error(
                    "performance.power_lapse.flat_rated",
                    "density_power must be > 0, up_to_altitude_m between 0 and 11000 m".into(),
                )
            }
            _ => {}
        }
        if !(0.0..=crate::consts::ISA_TROPOPAUSE).contains(&p.cruise_altitude_m) {
            error(
                "performance.cruise_altitude_m",
                "must be between 0 and 11000 m (ISA troposphere)".into(),
            );
        }
        if p.reserve_min.is_some_and(|v| !(v.is_finite() && v >= 0.0)) {
            error("performance.reserve_min", "must be >= 0".into());
        }
        if let Some(b) = &p.propeller {
            let angle = |a: f64| a > 0.0 && a < 90.0;
            let valid = match b.pitch {
                model::PitchControl::Fixed { angle_deg } => angle(angle_deg),
                model::PitchControl::ConstantSpeed {
                    least_deg,
                    largest_deg,
                } => angle(least_deg) && angle(largest_deg) && least_deg < largest_deg,
            };
            if !valid {
                error(
                    "performance.propeller.pitch",
                    "blade angles must be > 0 and < 90 deg, least_deg < largest_deg".into(),
                );
            }
            if b.chord_diameter_ratio.is_some_and(|c| !positive(c)) {
                error(
                    "performance.propeller.chord_diameter_ratio",
                    "must be > 0".into(),
                );
            }
            if !positive(b.installation_factor) || b.installation_factor > 1.0 {
                error(
                    "performance.propeller.installation_factor",
                    "must be > 0 and <= 1".into(),
                );
            }
            let stations = &b.blade_stations;
            let rising = stations
                .windows(2)
                .all(|w| w[0].radius_ratio < w[1].radius_ratio);
            let inside = stations.iter().all(|s| {
                positive(s.radius_ratio)
                    && s.radius_ratio <= 1.0
                    && positive(s.chord_diameter_ratio)
                    && positive(s.thickness_ratio)
                    && positive(s.pitch_diameter_ratio)
            });
            if !stations.is_empty()
                && !(stations.len() >= 2
                    && rising
                    && inside
                    && stations[0].radius_ratio < performance::propeller::REFERENCE_RADIUS)
            {
                error(
                    "performance.propeller.blade_stations",
                    "at least two stations, radius_ratio rising from below 0.75 to at most 1, all values > 0"
                        .into(),
                );
            }
            let regulation = project.load_cases.regulation.as_ref();
            let engine = regulation.and_then(|r| r.engine.as_ref());
            let count = engine
                .and_then(|e| e.propeller.as_ref())
                .and_then(|e| e.blades);
            if !count.is_some_and(|n| n > 0) {
                error(
                    "performance.propeller",
                    "needs load_cases.regulation.engine.propeller with diameter_m and blades"
                        .into(),
                );
            }
        }
        if let Some(r) = &p.runway {
            if !(0.0..=crate::consts::ISA_TROPOPAUSE).contains(&r.altitude_m) {
                error(
                    "performance.runway.altitude_m",
                    "must be between 0 and 11000 m (ISA troposphere)".into(),
                );
            }
            for (name, value, valid) in [
                (
                    "rolling_friction",
                    r.rolling_friction,
                    r.rolling_friction >= 0.0,
                ),
                (
                    "braking_friction",
                    r.braking_friction,
                    r.braking_friction > 0.0,
                ),
                (
                    "extended_drag_area_m2",
                    r.extended_drag_area_m2,
                    r.extended_drag_area_m2 >= 0.0,
                ),
            ] {
                if !(value.is_finite() && valid) {
                    let least = if name == "braking_friction" {
                        ">"
                    } else {
                        ">="
                    };
                    error(
                        &format!("performance.runway.{name}"),
                        format!("must be {least} 0"),
                    );
                }
            }
            let regulation = project.load_cases.regulation.as_ref();
            let engine = regulation.and_then(|r| r.engine.as_ref());
            if engine.and_then(|e| e.propeller.as_ref()).is_none() {
                error(
                    "performance.runway",
                    "needs load_cases.regulation.engine.propeller (diameter)".into(),
                );
            }
        }
    }
    if project.strength.safety_factor <= 0.0 {
        error("strength.safety_factor", "must be > 0".into());
    }
    build::check_structures(project, &mut errors);
    airfoils::check(project, &mut errors);
    box_layout::check(project, &mut errors);
    simple_sections::check(project, &mut errors);
    fuel::check(project, &mut errors);
    layup::validate(project, &mut errors);
    frames::validate(project, &mut errors);
    stiffness::validate(project, &mut errors);
    buckling::validate(project, &mut errors);
    optimizer::validate(project, &mut errors);
    masses::validate(project, &mut errors);
    environment::validate(project, &mut errors);
    errors
}

/// Run parameters of a project: defaults with its strength settings.
pub fn params(project: &Project) -> Params {
    let mut params = Params::default();
    params.strength.safety_factor = project.strength.safety_factor;
    params.strength.margin = match project.strength.margin {
        MarginSetting::Rf => crate::strength::MarginKind::Rf,
        MarginSetting::Mos => crate::strength::MarginKind::Mos,
    };
    params
}

/// Derive, resolve the loads, generate the decks and check the project.
/// `source`: name of the project file (deck headers). With `environments`
/// every one is built: the result is the first one, with the others in
/// [`Built::environments`].
pub fn build(project: &Project, source: &str) -> Result<Built, InputErrors> {
    let (resolved, errors) = fuselage_segments::resolved(project);
    if !errors.is_empty() {
        return Err(InputErrors(errors));
    }
    let project = resolved.as_ref();
    if project.environments.is_empty() {
        let (mut built, _) = build_one(project, source, None)?;
        built
            .diagnostics
            .extend(environment::base_only_check(project));
        return Ok(built);
    }
    let mut builds = Vec::new();
    let mut cases = Vec::new();
    for (i, env) in project.environments.iter().enumerate() {
        let path = format!("environments[{i}]");
        let at = environment::at_environment(project, env, &path).map_err(InputErrors)?;
        let (built, all_cases) = build_one(&at, source, Some(env))?;
        let unknown = environment::unknown_cases(env, &all_cases, &path);
        if !unknown.is_empty() {
            return Err(InputErrors(unknown));
        }
        if i == 0 {
            cases = all_cases;
        }
        builds.push(built);
    }
    let of_environments: Vec<environment::BuiltEnvironment> = builds
        .iter()
        .filter_map(|b| b.environment.clone())
        .collect();
    let others = builds.split_off(1);
    let mut first = builds.remove(0);
    first
        .diagnostics
        .extend(environment::checks(project, &cases, &of_environments));
    first
        .diagnostics
        .sort_by_key(|d| std::cmp::Reverse(d.severity));
    first.environments = Some(environment::EnvironmentSet {
        input: project.clone(),
        others,
    });
    Ok(first)
}

/// Build the project of one environment (material values substituted,
/// fuselage segments derived). Also returns the keys of all load cases
/// before the restriction to those of the environment.
fn build_one(
    project: &Project,
    source: &str,
    env: Option<&Environment>,
) -> Result<(Built, Vec<environment::CaseKey>), InputErrors> {
    let load_cases = env.and_then(|e| e.load_cases.as_deref());
    let params = params(project);
    let lines = shear_center::compute(project, &params, source).map_err(InputErrors)?;
    let mut derived =
        derive::derive_with(project, params.model.neutral_point_chord_fraction, &lines);
    let generator = loads::generator_for(project.load_cases.source);
    let mut loads = generator.generate(project, &derived).map_err(InputErrors)?;
    // the coupling of the control surfaces to their parents needs every
    // parent case, also those of other environments
    let unrestricted =
        (control::parent::needed(project) && load_cases.is_some()).then(|| loads.clone());
    let (mut cases, mut not_evaluated) =
        environment::restrict_loads(project, &mut loads, load_cases);
    let mut decks = build::build_decks(project, &derived, &loads, source).map_err(InputErrors)?;
    let mut surfaces = control::analyze(project, &derived, &loads.control_surfaces, &params);
    // what the loads take from the stick model of the computed decks: the
    // bay torque split of the wing carry-through and the coupling of the
    // statically indeterminate control surfaces; then the loads, decks and
    // surfaces once more
    let bay_torque = carry_through::needs_bay_torque_split(project);
    let couple_surfaces = control::parent::needed(project);
    if bay_torque || couple_surfaces {
        let at_hand = (&loads, decks.as_slice(), surfaces.as_slice());
        let first_pass = first_pass(project, &derived, source, &params, unrestricted, at_hand)?;
        let options = crate::aero::cards::RunOptions {
            params: params.clone(),
            ..Default::default()
        };
        let runs = summary::run_decks(&first_pass, &options);
        if bay_torque {
            let split = carry_through::stick_bay_torque_split(&first_pass, &runs);
            derived.bay_torque = Some(carry_through::BayTorqueSplit {
                computed: split.as_ref().ok().copied(),
                reason: split.err(),
            });
        }
        if couple_surfaces {
            derived.support_couplings = control::parent::couple(&first_pass, &runs);
        }
        loads = generator.generate(project, &derived).map_err(InputErrors)?;
        (cases, not_evaluated) = environment::restrict_loads(project, &mut loads, load_cases);
        decks = build::build_decks(project, &derived, &loads, source).map_err(InputErrors)?;
        if couple_surfaces {
            surfaces = control::analyze(project, &derived, &loads.control_surfaces, &params);
        }
    }
    let mut diagnostics = checks::check(project, &derived, Some(&loads));
    let evaluated: Vec<control::SurfaceResult> = surfaces
        .iter()
        .filter(|s| !not_evaluated.contains(&critical::surface_key(s)))
        .cloned()
        .collect();
    diagnostics.extend(checks::surface_result_checks(&evaluated));
    let layup = layup::zone_reports(project);
    diagnostics.extend(layup::zone_checks(&layup));
    diagnostics.extend(frames::check(project, &derived));
    diagnostics.sort_by_key(|d| std::cmp::Reverse(d.severity));
    let built = Built {
        project: project.clone(),
        derived,
        loads,
        decks,
        diagnostics,
        surfaces,
        layup,
        environment: env.map(|e| environment::BuiltEnvironment {
            environment: e.clone(),
            not_evaluated,
        }),
        environments: None,
    };
    Ok((built, cases))
}

/// The project of the first pass of [`build_one`], whose decks give the
/// stick model: with all load cases (`unrestricted`) when the environment
/// takes only some of them, else with the loads, decks and surfaces at hand.
fn first_pass(
    project: &Project,
    derived: &derive::Derived,
    source: &str,
    params: &Params,
    unrestricted: Option<loads::ResolvedLoads>,
    (loads, decks, surfaces): (
        &loads::ResolvedLoads,
        &[build::ComponentDeck],
        &[control::SurfaceResult],
    ),
) -> Result<Built, InputErrors> {
    let (loads, decks, surfaces) = match unrestricted {
        Some(all) => {
            let decks = build::build_decks(project, derived, &all, source).map_err(InputErrors)?;
            let surfaces = control::analyze(project, derived, &all.control_surfaces, params);
            (all, decks, surfaces)
        }
        None => (loads.clone(), decks.to_vec(), surfaces.to_vec()),
    };
    Ok(Built {
        project: project.clone(),
        derived: derived.clone(),
        loads,
        decks,
        diagnostics: Vec::new(),
        surfaces,
        layup: Vec::new(),
        environment: None,
        environments: None,
    })
}

/// Read and build a project file.
pub fn load(path: &Path) -> Result<Built, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let project =
        from_json(&text).map_err(|e| format!("project {} invalid:\n{e}", path.display()))?;
    let source = path.file_name().map_or_else(
        || path.display().to_string(),
        |n| n.to_string_lossy().into_owned(),
    );
    build(&project, &source)
        .map_err(|e| format!("project {} cannot be built:\n{e}", path.display()))
}

/// Save a project file safely: the project must pass [`validate`]; the
/// text ([`to_json`]: canonical key order of the project types) goes to
/// `<file>.tmp` first, an existing file is kept as `<file>.bak`, then the
/// temporary file replaces the file. Returns the backup path, if any.
pub fn save(project: &Project, path: &Path) -> Result<Option<PathBuf>, String> {
    let errors = validate(project);
    if !errors.is_empty() {
        return Err(format!(
            "Projekt nicht gespeichert, es ist ungültig:\n{}",
            InputErrors(errors)
        ));
    }
    let with_suffix = |suffix: &str| {
        let mut name = path.as_os_str().to_owned();
        name.push(suffix);
        PathBuf::from(name)
    };
    let temporary = with_suffix(".tmp");
    let io = |e: std::io::Error, p: &Path| format!("{}: {e}", p.display());
    // with the polars computed for its contours so far
    let mut with_polars = project.clone();
    with_polars.polar_cache = airfoils::kept_polars(project);
    std::fs::write(&temporary, to_json(&with_polars)).map_err(|e| io(e, &temporary))?;
    let backup = if path.exists() {
        let backup = with_suffix(".bak");
        std::fs::copy(path, &backup).map_err(|e| io(e, &backup))?;
        Some(backup)
    } else {
        None
    };
    std::fs::rename(&temporary, path).map_err(|e| io(e, path))?;
    Ok(backup)
}

/// Write the decks (`<deck_name>.dat` and `<deck_name>.json`) into `dir`;
/// returns the written paths.
pub fn write_decks(built: &Built, dir: &Path) -> std::io::Result<Vec<PathBuf>> {
    std::fs::create_dir_all(dir)?;
    let mut written = Vec::new();
    for deck in &built.decks {
        let dat =
            input_json::to_dat(&deck.document).map_err(|e| std::io::Error::other(e.to_string()))?;
        let dat_path = dir.join(format!("{}.dat", deck.deck_name));
        std::fs::write(&dat_path, dat)?;
        let json_path = dir.join(format!("{}.json", deck.deck_name));
        std::fs::write(&json_path, input_json::to_json(&deck.document))?;
        written.push(dat_path);
        written.push(json_path);
    }
    Ok(written)
}

/// Largest cant angle of a wing-tip fin [deg]: beyond it the surface is a
/// wing extension and belongs to the wing planform; the fin deck and the
/// lateral cases (side force Y / cos(cant)) lose their meaning.
pub const MAX_TIP_FIN_CANT_DEG: f64 = 60.0;

/// Largest toe angle of a wing-tip fin [deg]: range of the linear lift.
pub const MAX_TIP_FIN_TOE_DEG: f64 = 15.0;

/// Path of the named cross sections in the project file.
const CROSS_SECTIONS_PATH: &str = "components.fuselage.cross_sections";

/// Largest size of a named cross section (half width, half height) [m]: the
/// bound of the fields for entering it.
pub(crate) const MAX_SECTION_SIZE_M: f64 = 5.0;

/// The named cross sections and the stations of the side outline: a station
/// has either a cross section (with scales) or its own numbers.
fn cross_section_rules(fuselage: &Fuselage, error: &mut dyn FnMut(&str, String)) {
    let (shapes, scales) = (derive::SHAPE_FACTOR_RANGE, derive::SECTION_SCALE_RANGE);
    let outside = |value: f64, range: &std::ops::RangeInclusive<f64>| {
        (!range.contains(&value)).then(|| {
            let (start, end) = (range.start(), range.end());
            format!("{value} liegt nicht zwischen {start} und {end}")
        })
    };
    for (i, section) in fuselage.cross_sections.iter().enumerate() {
        let path = format!("{CROSS_SECTIONS_PATH}[{i}]");
        if section.name.trim().is_empty() {
            error(&format!("{path}.name"), "Name fehlt".into());
        }
        for (key, size) in [
            ("half_width_m", section.half_width_m),
            ("upper_m", section.upper_m),
            ("lower_m", section.lower_m),
        ] {
            if !(size > 0.0 && size <= MAX_SECTION_SIZE_M) {
                error(
                    &format!("{path}.{key}"),
                    format!("muss zwischen 0 und {MAX_SECTION_SIZE_M} m liegen"),
                );
            }
        }
        for (key, factor) in [
            ("upper_shape_factor", section.upper_shape_factor),
            ("lower_shape_factor", section.lower_shape_factor),
        ] {
            if let Some(message) = factor.and_then(|f| outside(f, &shapes)) {
                error(&format!("{path}.{key}"), message);
            }
        }
    }
    for (i, point) in fuselage.height.iter().enumerate() {
        let path = |key: &str| format!("components.fuselage.height[{i}].{key}");
        let sizes = [("upper_m", point.upper_m), ("lower_m", point.lower_m)];
        let factors = [
            ("upper_shape_factor", point.upper_shape_factor),
            ("lower_shape_factor", point.lower_shape_factor),
        ];
        let entered_scales = [
            ("width_scale", point.width_scale),
            ("height_scale", point.height_scale),
        ];
        let Some(name) = &point.cross_section else {
            for (key, _) in sizes.iter().filter(|s| s.1.is_none()) {
                let message = "fehlt: eigene Höhe oder cross_section nötig";
                error(&path(key), message.into());
            }
            for (key, _) in entered_scales.iter().filter(|s| s.1.is_some()) {
                error(&path(key), "nur zusammen mit cross_section".into());
            }
            continue;
        };
        if fuselage.cross_section(name).is_none() {
            error(
                &path("cross_section"),
                format!("Querschnitt „{name}“ nicht in {CROSS_SECTIONS_PATH}"),
            );
        }
        for (key, _) in sizes.iter().chain(&factors).filter(|s| s.1.is_some()) {
            error(
                &path(key),
                format!("nicht zusammen mit cross_section („{name}“)"),
            );
        }
        for (key, scale) in entered_scales {
            if let Some(message) = scale.and_then(|s| outside(s, &scales)) {
                error(&path(key), message);
            }
        }
        for (k, width) in fuselage.half_width.iter().enumerate() {
            if (width.x_m - point.x_m).abs() < derive::SAME_OUTLINE_STATION_M {
                error(
                    &format!("components.fuselage.half_width[{k}]"),
                    format!(
                        "die Halbbreite bei x = {} m kommt aus dem Querschnitt „{name}“ \
                         (height[{i}])",
                        point.x_m
                    ),
                );
            }
        }
    }
}

/// The attachment of the vertical tail: what contradicts the chosen place
/// is an error.
fn validate_fin_attachment(
    project: &Project,
    fin: &model::VerticalTail,
    error: &mut dyn FnMut(&str, String),
) {
    const PATH: &str = "components.vertical_tail";
    let Some(tips) = fin.wing_tips() else {
        if fin.placement.is_none() {
            error(
                &format!("{PATH}.placement"),
                "a fin on the fuselage needs its root leading edge".into(),
            );
        }
        return;
    };
    let at = format!("{PATH}.attachment.wing_tips");
    if fin.placement.is_some() {
        error(
            &format!("{PATH}.placement"),
            "fins on the wing tips take their place from the wing (attachment.wing_tips); \
             remove placement"
                .into(),
        );
    }
    if !tips.leading_edge_offset_m.is_finite() {
        error(
            &format!("{at}.leading_edge_offset_m"),
            "must be finite".into(),
        );
    }
    let rudder_up = fin
        .control_surfaces
        .iter()
        .filter_map(|r| r.deflection_limits_deg)
        .any(|l| l.trailing_edge_up_deg != 0.0);
    if tips.rudder_motion == model::TipRudderMotion::OutwardOnly && rudder_up {
        error(
            &format!("{PATH}.control_surfaces"),
            "rudder_motion \"outward_only\" allows no deflection to the inboard side: \
             trailing_edge_up_deg must be 0 (down = outboard)"
                .into(),
        );
    }
    if fin.control_surfaces.len() > 1 {
        error(
            &format!("{PATH}.control_surfaces"),
            "a fin on the wing tip takes one rudder".into(),
        );
    }
    if tips.cant_deg.is_nan() || tips.cant_deg.abs() > MAX_TIP_FIN_CANT_DEG {
        error(
            &format!("{at}.cant_deg"),
            format!("must lie in -{MAX_TIP_FIN_CANT_DEG} ... {MAX_TIP_FIN_CANT_DEG}"),
        );
    }
    if tips.toe_in_deg.is_nan() || tips.toe_in_deg.abs() > MAX_TIP_FIN_TOE_DEG {
        error(
            &format!("{at}.toe_in_deg"),
            format!("must lie in -{MAX_TIP_FIN_TOE_DEG} ... {MAX_TIP_FIN_TOE_DEG}"),
        );
    }
    let planform = &project.components.wing.planform;
    if planform.tip_ellipse_length_m.is_some_and(|l| l > 0.0)
        || planform.chord.last().is_none_or(|p| p.chord_m <= 0.0)
    {
        error(
            &at,
            "a fin needs a wing tip with a finite chord (tip_ellipse_length_m 0)".into(),
        );
    }
    if !fin.mass_kg.is_some_and(|m| m > 0.0) {
        error(
            &format!("{PATH}.mass_kg"),
            "fins on the wing tips need the mass of one fin (inertia on the wing)".into(),
        );
    }
    if fin.rudder_chord_pct.is_some() {
        error(
            &format!("{PATH}.rudder_chord_pct"),
            "fins on the wing tips take the rudder from control_surfaces".into(),
        );
    }
    if project
        .components
        .horizontal_tail
        .as_ref()
        .is_some_and(|t| t.role.is_v_tail())
    {
        error(
            &at,
            "fins on the wing tips beside a V-tail are not modelled".into(),
        );
    }
    if let Some(input) = &project.load_cases.regulation {
        if input.fin_aspect_ratio_factor.is_some() {
            error(
                "load_cases.regulation.fin_aspect_ratio_factor",
                "belongs to a fin on the fuselage; the lift of wing-tip fins comes from the \
                 vortex lattice of wing and fins"
                    .into(),
            );
        }
        if input.vertical_tail_center_of_pressure_height_m.is_some() {
            error(
                "load_cases.regulation.vertical_tail_center_of_pressure_height_m",
                "belongs to a fin on the fuselage".into(),
            );
        }
    }
    for (i, item) in project
        .mass_breakdown
        .iter()
        .flat_map(|b| &b.items)
        .enumerate()
    {
        if item.attached_to == model::MassAttachment::VerticalTail {
            error(
                &format!("mass_breakdown.items[{i}].attached_to"),
                "fins on the wing tips have their mass in components.vertical_tail.mass_kg; \
                 an item cannot be attached to them"
                    .into(),
            );
        }
    }
}
