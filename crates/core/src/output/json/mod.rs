//! JSON output document (`mulabit run --format json`) and its JSON Schema
//! (`mulabit schema`).
//!
//! The document is built from [`Results`] by [`build`]; the output types
//! here are dedicated DTOs (the internal result types stay free of serde
//! and schema annotations). Conventions:
//!
//! * All forces, moments and stresses are LIMIT loads (no safety factor).
//!   The safety factor j enters only the strength margin (`strength`).
//! * Field names are English snake_case with the unit in the name
//!   (`_m`, `_n`, `_n_m`, `_n_per_cm2`, `_deg`, ...); names without a unit
//!   suffix are dimensionless.
//! * Objects keep a fixed key order (declaration order), arrays keep the
//!   listing order: the output of a deck is deterministic.
//! * Non-finite numbers are written as `null`; fields where this can occur
//!   document the meaning of `null`.
//!
//! [`SCHEMA_VERSION`] follows semantic versioning: a new optional field is
//! a minor change, a renamed/removed field or changed meaning a major one.

mod aero;
mod structure;

pub use aero::*;
pub use structure::*;

use crate::aero::cards::Results;
use crate::encoding::{decode_cp850, decode_dat, DiskEncoding};
use crate::input::dlff::{DiagKind, Diagnostic, Severity};
use crate::params::Params;
use schemars::JsonSchema;
use serde::Serialize;
use std::collections::BTreeMap;

/// Version of the output format (semantic versioning).
pub const SCHEMA_VERSION: &str = "1.0.0";

/// Program name in `program.name`.
pub const PROGRAM_NAME: &str = "mulabit";

/// `$id` of the JSON Schema.
pub const SCHEMA_ID: &str = "urn:mulabit:output-schema";

/// MULABIT result document: wing load cases (shear force, bending and
/// torsion moment along the span), V-n envelope, longitudinal stability,
/// cross-section strength (stresses, stiffnesses, utilization, RF or MoS),
/// deflections and fuselage sections of one card deck.
///
/// ALL loads in this document (load-case cut loads, envelopes, section
/// loads, stresses and shear flows) are LIMIT loads. The SCHI allowables are
/// design allowables without a safety factor; the safety factor j is applied
/// only in `strength` (RF = 1 / (j J), MoS = RF - 1). Non-finite numbers are
/// written as null.
#[derive(Clone, Debug, Serialize, JsonSchema)]
#[schemars(title = "MULABIT output")]
pub struct Output {
    /// Version of this output format (semantic versioning).
    pub schema_version: String,
    pub program: Program,
    pub input: Input,
    /// Basis of all loads and stresses in this document: always "limit".
    pub load_basis: LoadBasis,
    /// Messages of the card reader and the card handlers (with line
    /// reference), in reading order.
    pub diagnostics: Vec<DiagnosticOut>,
    /// Wing geometry at the end of the run (last UMR/UMRA card); null
    /// without a UMR card.
    pub geometry: Option<GeometryOut>,
    /// Lift distributions per MLTH card (Multhopp lifting line).
    pub distributions: Vec<MlthRun>,
    /// Computed load cases (LAST cards, neutral-point cases of LADA,
    /// LFS/LAKO cases) in listing order. LIMIT loads.
    pub load_cases: Vec<LoadCaseOut>,
    /// V-n envelope per LFS card (airworthiness regulation).
    pub regulation_envelopes: Vec<RegulationEnvelope>,
    /// LSTB cards: aircraft neutral point and elevator deflections.
    pub lstb: Vec<LstbOut>,
    /// Wing cut loads handed to the cross-section part at the end of the
    /// run: envelopes (largest magnitude over the load cases) and the loads
    /// per load case. LIMIT loads.
    pub section_loads: SectionLoadsOut,
    /// Cross-section stations (STRT; a RUMP card gives a vertical and a
    /// horizontal run) in listing order.
    pub sections: Vec<SectionOut>,
    /// Strength margins per computed station (RF or MoS, never both).
    pub strength: StrengthOut,
    /// BIEG cards: bending deflection and twist per design load case.
    pub deflections: Vec<DeflectionOut>,
    /// Cross-section summaries (STRT/RUMP with a negative last value).
    pub summaries: Vec<SummaryOut>,
    /// Fuselage: RULA load cases, fuselage cut loads, RUMP stations.
    pub fuselage: FuselageOut,
}

/// Program that wrote the document.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct Program {
    /// Always "mulabit".
    pub name: String,
    /// Program version (Cargo package version).
    pub version: String,
    /// What the program computes.
    pub description: String,
}

/// Input deck and the parameters of the run.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct Input {
    /// Deck file name as given on the command line.
    pub file: String,
    /// Detected character set of the deck.
    pub encoding: TextEncoding,
    /// Detected line ending of the deck.
    pub line_ending: LineEnding,
    /// Number of lines of the deck.
    pub line_count: usize,
    /// Model, regulation, strength and numerics parameters used.
    pub parameters: ParametersOut,
}

/// Character set of the deck.
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum TextEncoding {
    /// DOS code page 850 (original format; also plain ASCII)
    Cp850,
    /// UTF-8 with non-ASCII characters
    #[serde(rename = "utf-8")]
    Utf8,
}

/// Line ending of the deck.
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum LineEnding {
    Crlf,
    Lf,
}

/// Load basis marker.
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum LoadBasis {
    /// Limit loads (maximum loads expected in service, no safety factor).
    Limit,
}

/// Parameters of the run (defaults, overridden by `--config <file.toml>`;
/// docs/PARAMETERS.md).
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct ParametersOut {
    /// Air density used for dynamic pressure and envelope [kg/m^3]
    /// (override, or ISA at `altitude_m`).
    pub air_density_kg_per_m3: f64,
    /// ISA altitude for the air density [m].
    pub altitude_m: f64,
    /// Explicit air density (TOML `rho_override`) [kg/m^3]; null = ISA.
    pub air_density_override_kg_per_m3: Option<f64>,
    /// Gravitational acceleration [m/s^2].
    pub gravity_m_per_s2: f64,
    /// Profile neutral point xi_NP [fraction of chord].
    pub neutral_point_chord_fraction: f64,
    /// Pitching moment coefficient cm of the neutral-point case.
    pub neutral_point_case_cm: f64,
    /// Airworthiness regulation profile of the envelope.
    pub regulation_profile: RegulationProfile,
    /// Safety factor j (ultimate = j * limit), applied only in `strength`.
    pub safety_factor: f64,
    /// Reported strength margin: reserve factor or margin of safety.
    pub margin_kind: MarginKindOut,
    /// Rigid connector laminate (TOML `[model.connector]`, keys as there).
    pub connector: BTreeMap<String, f64>,
    /// Numerical tolerances and step sizes (TOML `[num]`, keys as there,
    /// units in docs/PARAMETERS.md).
    pub numerics: BTreeMap<String, f64>,
}

/// Regulation profile choice (TOML `[regulation] profile`).
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum RegulationProfile {
    /// LFS at the start; LAKO end mark 998 selects LFSM, 997 FAR
    Auto,
    /// LFS 1966, fixed
    Lfs,
    /// LFSM 1973, fixed
    Lfsm,
}

/// Kind of strength margin.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum MarginKindOut {
    /// Reserve factor RF = 1 / (j J); sufficient for RF >= 1.
    Rf,
    /// Margin of safety MoS = 1 / (j J) - 1; sufficient for MoS >= 0.
    Mos,
}

/// Message of the card reader or a card handler.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct DiagnosticOut {
    /// 1-based line of the deck; null without a line reference.
    pub line: Option<usize>,
    pub severity: SeverityOut,
    pub kind: DiagnosticKind,
    /// Message text (German, as shown to the user).
    pub message: String,
}

/// Severity of a diagnostic.
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum SeverityOut {
    /// harmless
    Info,
    /// processed differently from what was probably intended
    Warning,
    /// card or set rejected
    Error,
}

/// Kind of a diagnostic.
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum DiagnosticKind {
    /// a `C` line was read as a continuation line
    CommentAsContinuation,
    /// character outside the number alphabet (`DLFF ERROR IN LINE`)
    InvalidCharacter,
    /// unknown card name (`WRONG LINE`)
    WrongLine,
    /// card rejected by its handler
    CardRejected,
    /// card read but not implemented
    NotImplemented,
    /// other message of a card handler
    Message,
    /// numbers behind a double blank that ended a data set were ignored
    IgnoredNumbers,
}

/// A point (position, value) of an input polygon.
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
pub struct PolylinePoint {
    /// Abscissa: span station y [m].
    pub y_m: f64,
    /// Function value (unit given by the containing field).
    pub value: f64,
}

/// Run context: the deck as read and the parameters.
#[derive(Clone, Copy, Debug)]
pub struct RunContext<'a> {
    /// File name as given by the user
    pub file: &'a str,
    /// Raw file content (as computed)
    pub data: &'a [u8],
    pub params: &'a Params,
}

/// Deck text helpers: decoding of card titles and the card at a line.
pub(crate) struct DeckText {
    encoding: DiskEncoding,
    /// raw lines without line end
    lines: Vec<Vec<u8>>,
}

impl DeckText {
    fn new(data: &[u8]) -> Self {
        let encoding = decode_dat(data).encoding;
        let lines = data
            .split(|&b| b == b'\n')
            .map(|line| line.strip_suffix(b"\r").unwrap_or(line).to_vec())
            .collect();
        DeckText { encoding, lines }
    }

    /// Bytes of the deck -> text (CP850 or UTF-8 as detected), trimmed.
    pub(crate) fn decode(&self, bytes: &[u8]) -> String {
        let text = match self.encoding {
            DiskEncoding::Utf8 => String::from_utf8_lossy(bytes).into_owned(),
            DiskEncoding::Cp850 => decode_cp850(bytes),
        };
        text.trim().to_owned()
    }

    /// Card name (columns 1-4, upper case, trimmed) at a 1-based line.
    pub(crate) fn card_at(&self, line: usize) -> String {
        line.checked_sub(1)
            .and_then(|index| self.lines.get(index))
            .map(|bytes| {
                let end = bytes.len().min(4);
                String::from_utf8_lossy(&bytes[..end])
                    .trim()
                    .to_ascii_uppercase()
            })
            .unwrap_or_default()
    }
}

/// Build the JSON document of a run.
pub fn build(results: &Results, context: &RunContext) -> Output {
    let deck = DeckText::new(context.data);
    let decoded = decode_dat(context.data);
    let line_count = decoded.text.lines().count();
    Output {
        schema_version: SCHEMA_VERSION.to_string(),
        program: Program {
            name: PROGRAM_NAME.to_string(),
            version: env!("CARGO_PKG_VERSION").to_string(),
            description: "MULABIT: wing loads and cross-section strength".to_string(),
        },
        input: Input {
            file: context.file.to_string(),
            encoding: match decoded.encoding {
                DiskEncoding::Cp850 => TextEncoding::Cp850,
                DiskEncoding::Utf8 => TextEncoding::Utf8,
            },
            line_ending: if decoded.crlf {
                LineEnding::Crlf
            } else {
                LineEnding::Lf
            },
            line_count,
            parameters: parameters(context.params),
        },
        load_basis: LoadBasis::Limit,
        diagnostics: results.diagnostics.iter().map(diagnostic).collect(),
        geometry: results.geometry.as_ref().map(geometry),
        distributions: distributions(&results.distributions),
        load_cases: results
            .load_cases
            .iter()
            .map(|record| load_case(record, &deck))
            .collect(),
        regulation_envelopes: results.envelopes.iter().map(regulation_envelope).collect(),
        lstb: results.lstb.iter().map(lstb).collect(),
        section_loads: section_loads(&results.section_loads, Axis::Span),
        sections: results.sections.iter().enumerate().map(section).collect(),
        strength: strength(results, &context.params.strength),
        deflections: results.deflections.iter().map(deflection).collect(),
        summaries: results.summaries.iter().map(summary).collect(),
        fuselage: fuselage(results),
    }
}

/// The document as pretty-printed JSON with a final newline.
pub fn to_string(output: &Output) -> String {
    let mut text = serde_json::to_string_pretty(output).expect("output types serialize");
    text.push('\n');
    text
}

/// The JSON Schema of [`Output`] (draft 2020-12) as a value.
///
/// Post-processed for a strict, stable contract: every property of an
/// object is required (the document always writes all fields, optional
/// values as null), descriptions are joined to single paragraphs, and all
/// object keys are sorted.
pub fn schema_value() -> serde_json::Value {
    let mut schema = schemars::schema_for!(Output);
    schema.insert("$id".to_string(), SCHEMA_ID.into());
    canonical_schema(schema.to_value())
}

fn canonical_schema(value: serde_json::Value) -> serde_json::Value {
    canonical_schema_with(value, true)
}

/// Schema post-processing of an output document (every property required,
/// descriptions joined, keys sorted); used by the project run document.
pub(crate) fn canonical_output_schema(value: serde_json::Value) -> serde_json::Value {
    canonical_schema(value)
}

/// Schema post-processing without the "every property required" rule:
/// descriptions joined to single paragraphs, keys sorted (input schema).
pub(crate) fn canonical_schema_text(value: serde_json::Value) -> serde_json::Value {
    canonical_schema_with(value, false)
}

fn canonical_schema_with(value: serde_json::Value, require_all: bool) -> serde_json::Value {
    use serde_json::Value;
    match value {
        Value::Object(map) => {
            let mut entries: Vec<(String, Value)> = map
                .into_iter()
                .map(|(key, value)| match (key.as_str(), value) {
                    ("description", Value::String(text)) => (key, Value::String(join_lines(&text))),
                    (_, value) => (key, canonical_schema_with(value, require_all)),
                })
                .collect();
            let property_names: Option<Vec<Value>> = entries
                .iter()
                .find(|(key, _)| key == "properties")
                .and_then(|(_, properties)| properties.as_object())
                .map(|properties| properties.keys().cloned().map(Value::String).collect());
            if let (Some(mut names), true) = (property_names, require_all) {
                names.sort_by(|a, b| a.as_str().cmp(&b.as_str()));
                entries.retain(|(key, _)| key != "required");
                entries.push(("required".to_string(), Value::Array(names)));
            }
            entries.sort_by(|a, b| a.0.cmp(&b.0));
            Value::Object(entries.into_iter().collect())
        }
        Value::Array(items) => Value::Array(
            items
                .into_iter()
                .map(|item| canonical_schema_with(item, require_all))
                .collect(),
        ),
        other => other,
    }
}

/// Doc-comment text -> description: single line breaks become spaces,
/// blank lines (paragraphs) stay.
fn join_lines(text: &str) -> String {
    text.split("\n\n")
        .map(|paragraph| {
            paragraph
                .split('\n')
                .map(str::trim)
                .collect::<Vec<_>>()
                .join(" ")
        })
        .collect::<Vec<_>>()
        .join("\n\n")
}

/// The JSON Schema of [`Output`], pretty-printed with a final newline
/// (content of `docs/schema/mulabit-output.schema.json`).
pub fn schema() -> String {
    let mut text = serde_json::to_string_pretty(&schema_value()).expect("schema serializes");
    text.push('\n');
    text
}

fn parameters(params: &Params) -> ParametersOut {
    use crate::aero::regulation::ProfileChoice;
    use crate::strength::MarginKind;
    let model = &params.model;
    ParametersOut {
        air_density_kg_per_m3: model.air_density_kg_per_m3(),
        altitude_m: model.altitude_m,
        air_density_override_kg_per_m3: model.air_density_override_kg_per_m3,
        gravity_m_per_s2: model.gravity_m_per_s2,
        neutral_point_chord_fraction: model.neutral_point_chord_fraction,
        neutral_point_case_cm: model.neutral_point_case_cm,
        regulation_profile: match params.regulation.profile {
            ProfileChoice::Auto => RegulationProfile::Auto,
            ProfileChoice::Lfs => RegulationProfile::Lfs,
            ProfileChoice::Lfsm => RegulationProfile::Lfsm,
        },
        safety_factor: params.strength.safety_factor,
        margin_kind: match params.strength.margin {
            MarginKind::Rf => MarginKindOut::Rf,
            MarginKind::Mos => MarginKindOut::Mos,
        },
        connector: number_map(&model.connector),
        numerics: number_map(&params.num),
    }
}

/// Numeric fields of a serde struct by their TOML key.
fn number_map<T: Serialize>(value: &T) -> BTreeMap<String, f64> {
    match serde_json::to_value(value) {
        Ok(serde_json::Value::Object(map)) => map
            .into_iter()
            .filter_map(|(key, value)| value.as_f64().map(|number| (key, number)))
            .collect(),
        _ => BTreeMap::new(),
    }
}

fn diagnostic(diagnostic: &Diagnostic) -> DiagnosticOut {
    DiagnosticOut {
        line: diagnostic.line,
        severity: match diagnostic.severity {
            Severity::Info => SeverityOut::Info,
            Severity::Warning => SeverityOut::Warning,
            Severity::Error => SeverityOut::Error,
        },
        kind: match diagnostic.kind {
            DiagKind::CommentAsContinuation => DiagnosticKind::CommentAsContinuation,
            DiagKind::InvalidCharacter => DiagnosticKind::InvalidCharacter,
            DiagKind::WrongLine => DiagnosticKind::WrongLine,
            DiagKind::CardRejected => DiagnosticKind::CardRejected,
            DiagKind::NotImplemented => DiagnosticKind::NotImplemented,
            DiagKind::Message => DiagnosticKind::Message,
            DiagKind::IgnoredNumbers => DiagnosticKind::IgnoredNumbers,
        },
        message: diagnostic.message.clone(),
    }
}

/// `Some(n)` for a load-case number n > 0; 0 means "none".
pub(crate) fn load_case_number(number: usize) -> Option<usize> {
    (number > 0).then_some(number)
}
