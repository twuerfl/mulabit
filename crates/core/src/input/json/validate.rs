//! Validation of JSON input: JSON Schema (structure, types, unknown
//! fields) per step with the path of the offending field, then the rules of
//! the card handlers that the schema cannot express.

use super::model::*;
use super::InputError;
use crate::aero::cards::MAX_POLYGON_POINTS;
use crate::aero::cores::MAX_TABLE_POINTS;
use crate::aero::lfs::MAX_LAKO_ENTRIES;
use crate::section::tables::{MAX_EINT_SECTIONS, MAX_LAMINATES, MAX_PROFILE_POINTS, MAX_WEBS};
use serde_json::Value;
use std::collections::BTreeMap;
use std::sync::OnceLock;

/// Unit hints by field-name suffix (longest suffix first).
const UNIT_HINTS: [(&str, &str); 14] = [
    ("_kg_per_m", "kg/m"),
    ("_g_per_cm3", "g/cm^3"),
    ("_per_cm2", "force unit/cm^2 (N/cm^2 or kgf/cm^2)"),
    ("_per_rad", "1/rad"),
    ("_per_deg", "1/deg"),
    ("_kmh", "km/h (equivalent air speed)"),
    ("_deg", "degrees"),
    ("_pct", "% of chord"),
    ("_m2", "m^2"),
    ("_mm", "mm"),
    ("_cm", "cm"),
    ("_kg", "kg"),
    ("_rad", "rad"),
    ("_m", "m"),
];

/// Unit hint of a field path ("" if the name has no unit suffix).
pub(super) fn unit_hint(path: &str) -> String {
    let name = path
        .rsplit(['.', '['])
        .next()
        .unwrap_or(path)
        .trim_end_matches(']');
    UNIT_HINTS
        .iter()
        .find(|(suffix, _)| name.ends_with(suffix))
        .map(|(_, unit)| format!(" [unit: {unit}]"))
        .unwrap_or_default()
}

/// JSON pointer -> "steps[3].title".
fn pointer_to_path(prefix: &str, pointer: &str) -> String {
    let mut path = prefix.to_string();
    for segment in pointer.split('/').filter(|s| !s.is_empty()) {
        let segment = segment.replace("~1", "/").replace("~0", "~");
        if segment.chars().all(|c| c.is_ascii_digit()) {
            path.push_str(&format!("[{segment}]"));
        } else {
            if !path.is_empty() {
                path.push('.');
            }
            path.push_str(&segment);
        }
    }
    path
}

/// Validators: the document without step details, and one per step type.
struct Validators {
    document: jsonschema::Validator,
    steps: BTreeMap<String, jsonschema::Validator>,
}

fn validators() -> &'static Validators {
    static VALIDATORS: OnceLock<Validators> = OnceLock::new();
    VALIDATORS.get_or_init(|| {
        let schema = super::schema_value();
        let defs = schema.get("$defs").cloned().unwrap_or(Value::Null);
        let mut steps = BTreeMap::new();
        let variants = defs
            .get("Step")
            .and_then(|step| step.get("oneOf"))
            .and_then(Value::as_array)
            .cloned()
            .unwrap_or_default();
        for variant in variants {
            let Some(tag) = variant
                .pointer("/properties/type/const")
                .and_then(Value::as_str)
            else {
                continue;
            };
            let mut variant_schema = variant.clone();
            if let Value::Object(map) = &mut variant_schema {
                map.insert("$defs".into(), defs.clone());
            }
            let validator =
                jsonschema::validator_for(&variant_schema).expect("step schema is valid");
            steps.insert(tag.to_string(), validator);
        }
        let mut document_schema = schema.clone();
        if let Some(items) = document_schema.pointer_mut("/properties/steps/items") {
            *items = serde_json::json!({ "type": "object" });
        }
        Validators {
            document: jsonschema::validator_for(&document_schema).expect("schema is valid"),
            steps,
        }
    })
}

fn schema_errors(
    validator: &jsonschema::Validator,
    value: &Value,
    prefix: &str,
    errors: &mut Vec<InputError>,
) {
    for error in validator.iter_errors(value) {
        let mut found = Vec::new();
        expand(&error, &mut found);
        for (pointer, message) in found {
            let path = pointer_to_path(prefix, &pointer);
            let hint = unit_hint(&path);
            let path = if path.is_empty() {
                "(document)".to_string()
            } else {
                path
            };
            errors.push(InputError::new(path, format!("{message}{hint}")));
        }
    }
}

/// Messages of an error. An `anyOf`/`oneOf` error (e.g. an optional field:
/// value or null) is replaced by the errors of its only alternative of the
/// right JSON type, so the message names the innermost offending field.
fn expand(error: &jsonschema::ValidationError<'_>, out: &mut Vec<(String, String)>) {
    use jsonschema::error::ValidationErrorKind;
    let pointer = error.instance_path().as_str().to_string();
    if let ValidationErrorKind::AnyOf { context } | ValidationErrorKind::OneOfNotValid { context } =
        error.kind()
    {
        let matching: Vec<_> = context
            .iter()
            .filter(|branch| {
                !branch.iter().any(|e| {
                    matches!(e.kind(), ValidationErrorKind::Type { .. })
                        && e.instance_path().as_str() == pointer
                })
            })
            .collect();
        if let [branch] = matching.as_slice() {
            for inner in branch.iter() {
                expand(inner, out);
            }
            return;
        }
    }
    out.push((pointer, error.to_string()));
}

/// Check a JSON value against the input schema; step by step, so that the
/// messages name the field of the step instead of "not valid under any of
/// the step types".
pub(super) fn check_schema(value: &Value) -> Vec<InputError> {
    let validators = validators();
    let mut errors = Vec::new();
    schema_errors(&validators.document, value, "", &mut errors);
    let Some(steps) = value.get("steps").and_then(Value::as_array) else {
        return errors;
    };
    for (i, step) in steps.iter().enumerate() {
        let path = format!("steps[{i}]");
        let Some(tag) = step.get("type") else {
            errors.push(InputError::new(path, "missing \"type\" (the step type)"));
            continue;
        };
        let Some(validator) = tag.as_str().and_then(|t| validators.steps.get(t)) else {
            let known: Vec<&str> = validators.steps.keys().map(String::as_str).collect();
            errors.push(InputError::new(
                format!("{path}.type"),
                format!("unknown step type {tag}; known: {}", known.join(", ")),
            ));
            continue;
        };
        schema_errors(validator, step, &path, &mut errors);
    }
    errors
}

/// Check one step value (JSON) against the schema of its step type; paths
/// start with `path` (used by the project file for its structure steps).
pub(crate) fn check_step_schema(step: &Value, path: &str) -> Vec<InputError> {
    let validators = validators();
    let mut errors = Vec::new();
    let Some(tag) = step.get("type") else {
        errors.push(InputError::new(path, "missing \"type\" (the step type)"));
        return errors;
    };
    let Some(validator) = tag.as_str().and_then(|t| validators.steps.get(t)) else {
        let known: Vec<&str> = validators.steps.keys().map(String::as_str).collect();
        errors.push(InputError::new(
            format!("{path}.type"),
            format!("unknown step type {tag}; known: {}", known.join(", ")),
        ));
        return errors;
    };
    schema_errors(validator, step, path, &mut errors);
    errors
}

/// Errors of a JSON value against a validator, with paths from `prefix`
/// and unit hints.
pub(crate) fn validator_errors(
    validator: &jsonschema::Validator,
    value: &Value,
    prefix: &str,
) -> Vec<InputError> {
    let mut errors = Vec::new();
    schema_errors(validator, value, prefix, &mut errors);
    errors
}

/// Rules of the card handlers that the schema does not express.
pub(super) fn check_rules(doc: &InputDocument) -> Vec<InputError> {
    let mut errors = Vec::new();
    let mut error = |path: String, message: String| errors.push(InputError::new(path, message));
    if doc.format != FORMAT_NAME {
        error(
            "format".into(),
            format!("must be \"{FORMAT_NAME}\" (found \"{}\")", doc.format),
        );
    }
    let major = SCHEMA_VERSION.split('.').next().unwrap_or("1");
    if doc.schema_version.split('.').next() != Some(major) {
        error(
            "schema_version".into(),
            format!(
                "version {} is not supported (this program reads {SCHEMA_VERSION})",
                doc.schema_version
            ),
        );
    }
    let close_eps = crate::params::Params::default()
        .num
        .profile_close_eps_percent;
    // run state that decides whether a card is accepted
    let mut antisymmetric_seen = false;
    let mut fuselage_started = false;
    let mut fuselage_mode = false;
    let step_count = doc.steps.len();
    for (i, step) in doc.steps.iter().enumerate() {
        let path = format!("steps[{i}]");
        let at = |field: &str| format!("{path}.{field}");
        match step {
            Step::End(_) if i + 1 != step_count => error(
                path.clone(),
                "the end step must be the last step (the program stops there)".into(),
            ),
            Step::Planform(s) | Step::PlanformChange(s) => {
                if matches!(step, Step::Planform(_)) {
                    fuselage_started = false;
                }
                if let Some(g) = &s.geometry {
                    antisymmetric_seen = false;
                    if g.chord.is_empty() {
                        error(at("geometry.chord"), "needs at least one point".into());
                    }
                    for (field, count) in [
                        ("geometry.chord", g.chord.len()),
                        ("geometry.leading_edge", g.leading_edge.len()),
                    ] {
                        if count > MAX_TABLE_POINTS {
                            error(
                                at(field),
                                format!("at most {MAX_TABLE_POINTS} points ({count} given)"),
                            );
                        }
                    }
                    if let Some(CmHalf::Table(table)) = &g.profile_cm_half {
                        if table.len() < 2 {
                            error(
                                at("geometry.profile_cm_half"),
                                "a table needs at least 2 points (use a number for a constant)"
                                    .into(),
                            );
                        }
                    }
                }
            }
            Step::AlphaDistribution(s) => {
                match s.symmetry {
                    Symmetry::Symmetric if antisymmetric_seen => error(
                        at("symmetry"),
                        "a symmetric distribution after an antisymmetric one is rejected by the \
                         program (give all symmetric distributions first)"
                            .into(),
                    ),
                    Symmetry::Antisymmetric => antisymmetric_seen = true,
                    _ => {}
                }
                if s.points.len() > MAX_POLYGON_POINTS {
                    error(
                        at("points"),
                        format!(
                            "at most {MAX_POLYGON_POINTS} corner points ({} given)",
                            s.points.len()
                        ),
                    );
                }
            }
            Step::LoadCaseCollective(s) => {
                if s.end_mark < crate::aero::lfs::LAKO_END_MARK_MIN {
                    error(at("end_mark"), "must be >= 997 (997, 998 or 999)".into());
                }
                if s.codes.last().is_some_and(|&c| c >= 997) {
                    error(at("codes"), "the last code must be < 997".into());
                }
                if s.codes.len() >= MAX_LAKO_ENTRIES {
                    error(
                        at("codes"),
                        format!("at most {} codes", MAX_LAKO_ENTRIES - 1),
                    );
                }
                let own = s.end_mark == crate::aero::lfs::LAKO_END_MARK_OWN_TABLES;
                if own && s.codes.is_empty() {
                    error(at("codes"), "end mark 999 needs at least one code".into());
                }
                match &s.tables {
                    Some(_) if !own => error(at("tables"), "only allowed with end mark 999".into()),
                    Some(t) if t.utility.is_empty() && t.acrobatic.is_some() => error(
                        at("tables.acrobatic"),
                        "needs a non-empty utility table (an empty table ends the card)".into(),
                    ),
                    _ => {}
                }
            }
            Step::Profile(s) => {
                if s.points.len() < 3 {
                    error(at("points"), "needs at least 3 points".into());
                } else if s.points.len() > MAX_PROFILE_POINTS {
                    error(at("points"), format!("at most {MAX_PROFILE_POINTS} points"));
                } else {
                    let first = s.points[0];
                    let closes = |p: &ProfilePoint| {
                        (p.x_pct - first.x_pct).abs() + (p.y_pct - first.y_pct).abs() < close_eps
                    };
                    let last = s.points.len() - 1;
                    if let Some(k) = (1..last).find(|&k| closes(&s.points[k])) {
                        error(
                            at(&format!("points[{k}]")),
                            "equals the first point: the contour ends here".into(),
                        );
                    }
                    if !closes(&s.points[last]) {
                        error(
                            at(&format!("points[{last}]")),
                            "the last point must equal the first point (closes the contour)".into(),
                        );
                    }
                }
            }
            Step::Shell(s) => {
                if !(0..MAX_LAMINATES as i64).contains(&s.number) {
                    error(
                        at("number"),
                        format!("must lie in 1..{} (0 clears all)", MAX_LAMINATES - 1),
                    );
                }
                for (k, layer) in s.layers.iter().enumerate() {
                    match (layer.thickness_mm, layer.thickness_distribution) {
                        (Some(t), None) if t < 0.0 => error(
                            at(&format!("layers[{k}].thickness_mm")),
                            "must be >= 0 (use thickness_distribution for a distribution)".into(),
                        ),
                        (None, Some(d)) if d < 1 => error(
                            at(&format!("layers[{k}].thickness_distribution")),
                            "must be >= 1".into(),
                        ),
                        (Some(_), None) | (None, Some(_)) => {}
                        _ => error(
                            at(&format!("layers[{k}]")),
                            "give exactly one of thickness_mm and thickness_distribution".into(),
                        ),
                    }
                }
            }
            Step::Webs(s) => {
                for (k, web) in s.webs.iter().enumerate() {
                    if !(1..=MAX_WEBS as i64).contains(&web.number) {
                        error(
                            at(&format!("webs[{k}].number")),
                            format!("must lie in 1..{MAX_WEBS}"),
                        );
                    }
                }
            }
            Step::Partition(s) => {
                for (k, section) in s.sections.iter().enumerate() {
                    if !(1..=MAX_EINT_SECTIONS as i64).contains(&section.number) {
                        error(
                            at(&format!("sections[{k}].number")),
                            format!("must lie in 1..{MAX_EINT_SECTIONS}"),
                        );
                    }
                }
            }
            Step::WingSections(_) => {
                fuselage_started = false;
                fuselage_mode = false;
            }
            Step::Deflection(_) if fuselage_mode => error(
                path.clone(),
                "a deflection after a fuselage load case is rejected by the program (give a \
                 wing_sections step first)"
                    .into(),
            ),
            Step::FuselageLoadCase(s) => {
                fuselage_mode = true;
                match (&s.geometry, fuselage_started) {
                    (None, false) => error(
                        at("geometry"),
                        "required on the first fuselage load case after a planform or \
                         wing_sections step"
                            .into(),
                    ),
                    (Some(_), true) => error(
                        at("geometry"),
                        "only allowed on the first fuselage load case after a planform or \
                         wing_sections step"
                            .into(),
                    ),
                    _ => {}
                }
                fuselage_started = true;
            }
            Step::FuselageSection(s) => {
                if s.lower_shape_m < 0.0 {
                    error(
                        at("lower_shape_m"),
                        "must be >= 0 (use summary for the summaries)".into(),
                    );
                }
                match (s.cutout_bay_arm_m, s.cutout_bay_length_m) {
                    (None, None) => {}
                    (Some(arm), Some(length)) => {
                        if !(length > 0.0
                            && arm.abs()
                                <= 0.5 * length + crate::section::fuselage::CUTOUT_ARM_TOLERANCE_M)
                        {
                            error(
                                at("cutout_bay_arm_m"),
                                "needs cutout_bay_length_m > 0 and |arm| <= length/2".into(),
                            );
                        }
                    }
                    _ => error(
                        at("cutout_bay_arm_m"),
                        "cutout_bay_arm_m and cutout_bay_length_m only together".into(),
                    ),
                }
                if let Some(window) = &s.window_bay {
                    if s.cutout_bay_length_m.is_none() {
                        error(at("window_bay"), "needs cutout_bay_length_m".into());
                    }
                    if crate::section::fuselage::window_bay_from_words(&window.words()).is_none() {
                        error(
                            at("window_bay"),
                            "needs post_bay_length_m > 0, |post_arm_m| <= post_bay_length_m/2, \
                             0 <= row_position_m <= row_length_m, post_stiffness_mn_per_m2 >= 0"
                                .into(),
                        );
                    }
                }
                if let Some(depth) = s.floor_depth_m {
                    if !(depth > 0.0 && depth < s.lower_height_m) {
                        error(
                            at("floor_depth_m"),
                            "must lie between 0 and lower_height_m".into(),
                        );
                    }
                    let points = s
                        .contour_points
                        .unwrap_or(crate::section::fuselage::RUMP_DEFAULT_POINTS as i64);
                    let min = crate::section::fuselage::FLOOR_MIN_POINTS as i64;
                    if points < min {
                        error(
                            at("contour_points"),
                            format!("must be >= {min} with a floor"),
                        );
                    }
                }
                if let Some(points) = s.contour_points {
                    let min = crate::section::fuselage::RUMP_MIN_POINTS as i64;
                    if !(min..=MAX_PROFILE_POINTS as i64).contains(&points) {
                        error(
                            at("contour_points"),
                            format!("must lie in {min}..{MAX_PROFILE_POINTS}"),
                        );
                    }
                }
            }
            _ => {}
        }
    }
    errors
}
