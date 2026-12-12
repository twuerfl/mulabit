//! JSON input: the card deck as a domain model (docs/JSON_INPUT.md).
//!
//! * [`from_dat`]: `.dat` deck -> [`InputDocument`] (never fails; cards
//!   that cannot be represented become `raw` steps),
//! * [`to_dat`]: [`InputDocument`] -> `.dat` deck (validated; every card is
//!   read back and must give exactly the typed values),
//! * [`from_json`] / [`to_json`]: JSON text <-> [`InputDocument`] with
//!   schema validation and messages naming the offending field,
//! * [`schema`]: the JSON Schema of the input document.
//!
//! The computation of a JSON input runs on the `.dat` deck written by
//! [`to_dat`]: both formats give the same listing.

mod dat_reader;
mod dat_writer;
pub mod model;
pub(crate) mod validate;

pub use dat_reader::from_dat;
pub use model::*;

/// `$id` of the input JSON Schema.
pub const SCHEMA_ID: &str = "urn:mulabit:input-schema";

/// An error of an input document: path of the field and message.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct InputError {
    /// Field path, e.g. `steps[3].speed_kmh` (`(document)` for the whole
    /// document).
    pub path: String,
    pub message: String,
}

impl InputError {
    pub fn new(path: impl Into<String>, message: impl Into<String>) -> Self {
        InputError {
            path: path.into(),
            message: message.into(),
        }
    }
}

impl std::fmt::Display for InputError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}: {}", self.path, self.message)
    }
}

/// All errors of an input document (one per line in `Display`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct InputErrors(pub Vec<InputError>);

impl std::fmt::Display for InputErrors {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        for (i, error) in self.0.iter().enumerate() {
            if i > 0 {
                writeln!(f)?;
            }
            write!(f, "{error}")?;
        }
        Ok(())
    }
}

impl std::error::Error for InputErrors {}

/// Read a JSON input document: schema check (types, required and unknown
/// fields), then the rules of the card handlers, then a trial `.dat`
/// write (every step must be representable as its card).
pub fn from_json(text: &str) -> Result<InputDocument, InputErrors> {
    let value: serde_json::Value = serde_json::from_str(text).map_err(|e| {
        InputErrors(vec![InputError::new(
            "(document)",
            format!("not valid JSON: {e}"),
        )])
    })?;
    let errors = validate::check_schema(&value);
    if !errors.is_empty() {
        return Err(InputErrors(errors));
    }
    let doc: InputDocument = serde_json::from_value(value)
        .map_err(|e| InputErrors(vec![InputError::new("(document)", e.to_string())]))?;
    to_dat(&doc)?;
    Ok(doc)
}

/// JSON text of a document: pretty-printed, innermost objects and arrays
/// that fit into [`INLINE_WIDTH`] columns on one line (one table point per
/// line), final newline.
pub fn to_json(doc: &InputDocument) -> String {
    let text = serde_json::to_string_pretty(doc).expect("input types serialize");
    let mut text = inline_innermost(&text);
    text.push('\n');
    text
}

/// Width up to which an innermost object or array is written on one line.
pub const INLINE_WIDTH: usize = 100;

/// Join innermost containers of pretty-printed JSON (every value on its own
/// line; only structural lines end with `{` or `[`) into one line.
pub(crate) fn inline_innermost(text: &str) -> String {
    let lines: Vec<&str> = text.lines().collect();
    let opens = |line: &str| line.ends_with('{') || line.ends_with('[');
    let closes = |line: &str| line.starts_with('}') || line.starts_with(']');
    let mut out: Vec<String> = Vec::with_capacity(lines.len());
    let mut i = 0;
    while i < lines.len() {
        let line = lines[i];
        if opens(line) {
            let end = (i + 1..lines.len())
                .find(|&j| opens(lines[j].trim()) || closes(lines[j].trim()))
                .filter(|&j| closes(lines[j].trim()));
            if let Some(j) = end {
                let items: Vec<&str> = lines[i + 1..j].iter().map(|l| l.trim()).collect();
                let close = lines[j].trim();
                let joined = if line.ends_with('{') {
                    format!("{line} {} {close}", items.join(" "))
                } else {
                    format!("{line}{}{close}", items.join(" "))
                };
                if joined.len() <= INLINE_WIDTH {
                    out.push(joined);
                    i = j + 1;
                    continue;
                }
            }
        }
        out.push(line.to_string());
        i += 1;
    }
    out.join("\n")
}

/// Write the `.dat` deck of a document (bytes in the document's encoding
/// and line ending). Validates the document first.
pub fn to_dat(doc: &InputDocument) -> Result<Vec<u8>, InputErrors> {
    let mut errors = validate::check_rules(doc);
    let lines = match dat_writer::write_lines(doc) {
        Ok(lines) if errors.is_empty() => lines,
        Ok(_) => return Err(InputErrors(errors)),
        Err(write_errors) => {
            // a step already reported by the rules is not repeated
            for error in write_errors {
                if !errors
                    .iter()
                    .any(|e| step_of(&e.path) == step_of(&error.path))
                {
                    errors.push(error);
                }
            }
            errors.sort_by_key(|e| step_index(&e.path));
            return Err(InputErrors(errors));
        }
    };
    let ending: &[u8] = match doc.line_ending {
        LineEnding::Crlf => b"\r\n",
        LineEnding::Lf => b"\n",
    };
    let mut data = Vec::new();
    for line in lines {
        data.extend_from_slice(&line);
        data.extend_from_slice(ending);
    }
    Ok(data)
}

/// The step part of an error path (`steps[3]`), or the whole path.
fn step_of(path: &str) -> &str {
    match (path.starts_with("steps["), path.find(']')) {
        (true, Some(end)) => &path[..=end],
        _ => path,
    }
}

/// Step index of an error path (document-level errors first).
fn step_index(path: &str) -> Option<usize> {
    step_of(path)
        .strip_prefix("steps[")
        .and_then(|rest| rest.strip_suffix(']'))
        .and_then(|index| index.parse().ok())
}

/// Remove the `dat_lines` formatting hints (canonical card text on the
/// next `.dat` write).
pub fn strip_dat_lines(doc: &mut InputDocument) {
    for step in &mut doc.steps {
        *step.dat_lines_mut() = None;
    }
}

/// The JSON Schema of [`InputDocument`] (draft 2020-12) as a value,
/// descriptions joined to single paragraphs, keys sorted.
pub fn schema_value() -> serde_json::Value {
    let mut schema = schemars::schema_for!(InputDocument);
    schema.insert("$id".to_string(), SCHEMA_ID.into());
    crate::output::json::canonical_schema_text(schema.to_value())
}

/// The JSON Schema of the input document, pretty-printed with a final
/// newline (content of `docs/schema/mulabit-input.schema.json`).
pub fn schema() -> String {
    let mut text = serde_json::to_string_pretty(&schema_value()).expect("schema serializes");
    text.push('\n');
    text
}

/// Does a file name denote a JSON input document (extension `.json`)?
pub fn is_json_path(path: &std::path::Path) -> bool {
    path.extension()
        .and_then(|e| e.to_str())
        .is_some_and(|e| e.eq_ignore_ascii_case("json"))
}
