//! Material and lay-up library: files with the structure of the project's
//! `laminates` (ply materials, core materials, named stacks) plus a little
//! catalogue data (fibre of each ply material, zone and suggested minimum
//! lay-up of the standard stacks). Entries are *copied* into a project
//! (the project stays self-contained); the copy notes its origin in
//! `source = "library:<file>#<name>"`, so a later change of the library
//! entry can be reported ([`changed_entries`]).
//!
//! The public libraries `library/composites.json` and `library/wood.json`
//! of the repository are compiled in ([`shipped`], [`shipped_wood`]); user
//! libraries (company data) are further files given by path and stay
//! outside the repository. Wood entries carry a catalogue record
//! ([`WoodData`]: species, reference moisture, value basis, page reference
//! and the transcribed values in Winter's units).
//! See docs/PROJECT.md, section "Material library", and library/README.md.

use super::checks::{CheckDiagnostic, CheckSeverity};
use super::layup::{self, AbdOut, Construction, PlyRow, MAX_CORE_NAME_LENGTH, MAX_PLY_NAME_LENGTH};
use super::model::*;
use crate::input::json::{self as input_json, InputError, InputErrors};
use crate::laminate::{self, Lamina};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::OnceLock;

/// Value of `format` (identifies a library file).
pub const LIBRARY_FORMAT_NAME: &str = "mulabit-library";

/// Version of the library format (semantic versioning).
pub const LIBRARY_SCHEMA_VERSION: &str = "1.0.0";

/// `$id` of the library JSON Schema.
pub const LIBRARY_SCHEMA_ID: &str = "urn:mulabit:library-schema";

/// Prefix of the `source` of an imported entry: "library:<file>#<name>".
pub const SOURCE_PREFIX: &str = "library:";

/// File name of the public library compiled into the program (the file
/// `library/composites.json` of the repository).
pub const SHIPPED_FILE_NAME: &str = "composites.json";

/// Text of the public library.
const SHIPPED_TEXT: &str = include_str!("../../../../library/composites.json");

/// File name of the public wood library compiled into the program (the
/// file `library/wood.json` of the repository).
pub const SHIPPED_WOOD_FILE_NAME: &str = "wood.json";

/// Text of the public wood library.
const SHIPPED_WOOD_TEXT: &str = include_str!("../../../../library/wood.json");

/// Fibre of a ply material (library filter).
#[derive(
    Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize, JsonSchema,
)]
#[serde(rename_all = "snake_case")]
pub enum Fibre {
    Carbon,
    Glass,
    Aramid,
    /// Wood (solid wood and plywood; material class rather than a fibre).
    Wood,
}

impl Fibre {
    /// All fibres in display order.
    pub const ALL: [Fibre; 4] = [Fibre::Carbon, Fibre::Glass, Fibre::Aramid, Fibre::Wood];

    /// German label.
    pub fn label(self) -> &'static str {
        match self {
            Fibre::Carbon => "Kohlefaser",
            Fibre::Glass => "Glasfaser",
            Fibre::Aramid => "Aramidfaser",
            Fibre::Wood => "Holz",
        }
    }
}

/// Typical zone of a standard stack.
#[derive(
    Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize, JsonSchema,
)]
#[serde(rename_all = "snake_case")]
pub enum ZoneKind {
    /// Wing or tail skin (box region).
    WingSkin,
    /// Leading-edge shell (D-nose).
    DNose,
    /// Spar web, shear web.
    SparWeb,
    /// Spar cap (unidirectional).
    SparCap,
    /// Skin of a control surface or flap.
    ControlSurfaceSkin,
    /// Fuselage shell.
    FuselageShell,
    /// Rib cap (wooden rib flange).
    RibCap,
}

impl ZoneKind {
    /// All zone kinds in display order.
    pub const ALL: [ZoneKind; 7] = [
        ZoneKind::WingSkin,
        ZoneKind::DNose,
        ZoneKind::SparWeb,
        ZoneKind::SparCap,
        ZoneKind::ControlSurfaceSkin,
        ZoneKind::FuselageShell,
        ZoneKind::RibCap,
    ];

    /// German label.
    pub fn label(self) -> &'static str {
        match self {
            ZoneKind::WingSkin => "Flügelschale",
            ZoneKind::DNose => "Nasenschale (D-Box)",
            ZoneKind::SparWeb => "Holmsteg",
            ZoneKind::SparCap => "Holmgurt",
            ZoneKind::ControlSurfaceSkin => "Ruderhaut",
            ZoneKind::FuselageShell => "Rumpfschale",
            ZoneKind::RibCap => "Rippengurt",
        }
    }
}

/// Catalogue data of a standard stack.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct StandardStack {
    /// Name of the stack in `laminates.stacks`.
    pub stack: String,
    /// Typical zone.
    pub zone: ZoneKind,
    /// Suggested minimum lay-up of a zone with this stack (with its
    /// reason); copied by hand into the zone's `minimum`. Ply materials
    /// and a minimum stack named here are imported with the stack.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub minimum: Option<MinimumLayup>,
}

/// Wood product of a catalogue record.
#[derive(
    Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize, JsonSchema,
)]
#[serde(rename_all = "snake_case")]
pub enum WoodProduct {
    /// Solid wood ("Vollholz") of one species.
    SolidWood,
    /// Aircraft plywood ("Flugzeugsperrholz").
    Plywood,
}

impl WoodProduct {
    /// German label.
    pub fn label(self) -> &'static str {
        match self {
            WoodProduct::SolidWood => "Vollholz",
            WoodProduct::Plywood => "Sperrholz",
        }
    }
}

/// What the transcribed values of a wood record are.
#[derive(
    Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize, JsonSchema,
)]
#[serde(rename_all = "snake_case")]
pub enum WoodValueBasis {
    /// Winter's "Festigkeitsrechenwerte": the values for the strength
    /// calculation (design values without safety factor), not mean values.
    CalculationValue,
    /// Minimum values of the regulation reproduced by Winter (BVF
    /// Deckblatt 9, Forderung 2511): the values the strength proof is
    /// based on.
    RegulationMinimum,
}

impl WoodValueBasis {
    /// German label.
    pub fn label(self) -> &'static str {
        match self {
            WoodValueBasis::CalculationValue => "Festigkeitsrechenwert (Bemessungswert)",
            WoodValueBasis::RegulationMinimum => "Mindestwert der Bauvorschrift",
        }
    }
}

/// Catalogue record of a wood material: the values as transcribed from the
/// source (H. Winter, "Richtlinien für den Holzflugzeugbau") in its units,
/// with the reference moisture and the page reference. The record either
/// describes the ply material of the same name (whose MPa values are
/// converted from it) or stands alone (catalogue only: the source does not
/// give a complete set for a ply material).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct WoodData {
    /// Name: the ply material described, or a catalogue-only name.
    pub name: String,
    /// Species as named by the source (e.g. "Kiefer", "Fichte",
    /// "Buche/Birke").
    pub species: String,
    /// Solid wood or plywood.
    pub product: WoodProduct,
    /// Grade, standard or type (e.g. "Fliegwerkstoff 4011", "DIN L 182/183
    /// Sorte 1 und 2, 2.0 mm").
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub grade: Option<String>,
    /// Moisture content the values apply to [%].
    pub reference_moisture_pct: f64,
    /// What the values are.
    pub value_basis: WoodValueBasis,
    /// Page reference: "Winter, ..., Abschnitt ..., S. ... (PDF S. ...)".
    pub reference: String,
    /// Transcribed values in the source's units: stresses and moduli in
    /// kg/cm^2, densities in g/cm^3; keys in `mulabit_core::wood`
    /// (`WOOD_VALUE_KEYS`). A value the source leaves open is absent.
    pub values: BTreeMap<String, f64>,
    /// Remarks: derived values of the ply material, open or unreadable
    /// values, cautions.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub notes: Vec<String>,
}

impl WoodData {
    /// Transcribed value of `key` converted to MPa (stresses, moduli) or
    /// left in g/cm^3 (densities).
    pub fn value_si(&self, key: &str) -> Option<f64> {
        let v = *self.values.get(key)?;
        Some(if crate::wood::is_stress_key(key) {
            v * crate::wood::KGF_PER_CM2_TO_MPA
        } else {
            v
        })
    }
}

/// MULABIT material and lay-up library file.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
#[schemars(title = "MULABIT material library")]
pub struct Library {
    /// Always "mulabit-library".
    pub format: String,
    /// Version of this library format (semantic versioning), currently
    /// "1.0.0".
    pub schema_version: String,
    /// Name of the library.
    pub name: String,
    /// Free text (scope, knock-downs, disclaimers).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub description: Vec<String>,
    /// Ply materials, core materials and stacks: the same structure as the
    /// project's `laminates`. Stacks must not use thickness distributions
    /// (they belong to a component).
    pub laminates: Laminates,
    /// Fibre of every ply material (by name), for filtering.
    #[serde(default)]
    pub ply_fibres: BTreeMap<String, Fibre>,
    /// Zone and suggested minimum lay-up of the standard stacks.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub standard_stacks: Vec<StandardStack>,
    /// Catalogue records of wood materials (the wood ply materials and
    /// catalogue-only species).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub wood: Vec<WoodData>,
}

/// A library with the file it came from.
#[derive(Clone, Debug, PartialEq)]
pub struct LoadedLibrary {
    /// File name (without directory): the `<file>` of the source tags.
    pub file_name: String,
    /// Path of a user library; None for the compiled-in public library.
    pub path: Option<PathBuf>,
    pub library: Library,
}

/// Kind of a library entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum EntryKind {
    Ply,
    Core,
    Stack,
    /// Catalogue-only wood record (no ply material; cannot be imported).
    WoodData,
}

impl EntryKind {
    /// German label.
    pub fn label(self) -> &'static str {
        match self {
            EntryKind::Ply => "Lagenwerkstoff",
            EntryKind::Core => "Kernwerkstoff",
            EntryKind::Stack => "Stapel",
            EntryKind::WoodData => "Holz-Kenndaten",
        }
    }
}

// ----------------------------------------------------------------------
// Reading and validation
// ----------------------------------------------------------------------

/// The JSON Schema of [`Library`] (draft 2020-12) as a value.
pub fn schema_value() -> Value {
    let mut schema = schemars::schema_for!(Library);
    schema.insert("$id".to_string(), LIBRARY_SCHEMA_ID.into());
    crate::output::json::canonical_schema_text(schema.to_value())
}

/// The JSON Schema of a library file, pretty-printed with a final newline
/// (content of `docs/schema/mulabit-library.schema.json`).
pub fn schema() -> String {
    let mut text = serde_json::to_string_pretty(&schema_value()).expect("schema serializes");
    text.push('\n');
    text
}

fn validator() -> &'static jsonschema::Validator {
    static VALIDATOR: OnceLock<jsonschema::Validator> = OnceLock::new();
    VALIDATOR.get_or_init(|| {
        jsonschema::validator_for(&schema_value()).expect("library schema is valid")
    })
}

/// Read a library file: schema (with the paths of offending fields), then
/// the semantic rules ([`validate`]).
pub fn from_json(text: &str) -> Result<Library, InputErrors> {
    let value: Value = serde_json::from_str(text).map_err(|e| {
        InputErrors(vec![InputError::new(
            "(document)",
            format!("not valid JSON: {e}"),
        )])
    })?;
    let errors = input_json::validate::validator_errors(validator(), &value, "");
    if !errors.is_empty() {
        return Err(InputErrors(errors));
    }
    let library: Library = serde_json::from_value(value)
        .map_err(|e| InputErrors(vec![InputError::new("(document)", e.to_string())]))?;
    let errors = validate(&library);
    if errors.is_empty() {
        Ok(library)
    } else {
        Err(InputErrors(errors))
    }
}

/// JSON text of a library (pretty, innermost objects on one line, final
/// newline).
pub fn to_json(library: &Library) -> String {
    let text = serde_json::to_string_pretty(library).expect("library serializes");
    let mut text = input_json::inline_innermost(&text);
    text.push('\n');
    text
}

/// Semantic rules the schema cannot express.
pub fn validate(library: &Library) -> Vec<InputError> {
    let mut errors = Vec::new();
    if library.format != LIBRARY_FORMAT_NAME {
        errors.push(InputError::new(
            "format",
            format!(
                "must be \"{LIBRARY_FORMAT_NAME}\" (found \"{}\")",
                library.format
            ),
        ));
    }
    let major = LIBRARY_SCHEMA_VERSION.split('.').next().unwrap_or("1");
    if library.schema_version.split('.').next() != Some(major) {
        errors.push(InputError::new(
            "schema_version",
            format!(
                "version {} is not supported (this program reads {LIBRARY_SCHEMA_VERSION})",
                library.schema_version
            ),
        ));
    }
    let laminates = &library.laminates;
    layup::validate_laminates(laminates, &mut errors);
    let mut error = |path: String, message: String| errors.push(InputError::new(path, message));
    // one name space over all kinds: `library show <name>` must be unique
    let mut seen = std::collections::BTreeSet::new();
    for name in all_names(library) {
        if !seen.insert(name) {
            error(
                "laminates".into(),
                format!("name \"{name}\" is used by two entries of different kinds"),
            );
        }
    }
    for (i, stack) in laminates.stacks.iter().enumerate() {
        for (k, layer) in stack.layers.iter().enumerate() {
            if layer.thickness_distribution.is_some() {
                error(
                    format!("laminates.stacks[{i}].layers[{k}].thickness_distribution"),
                    "not allowed in a library (it refers to a component); give count".into(),
                );
            }
        }
    }
    for ply in &laminates.ply_materials {
        if !library.ply_fibres.contains_key(&ply.name) {
            error(
                "ply_fibres".into(),
                format!("ply material \"{}\" has no fibre", ply.name),
            );
        }
    }
    for name in library.ply_fibres.keys() {
        if !laminates.ply_materials.iter().any(|p| &p.name == name) {
            error(
                "ply_fibres".into(),
                format!("unknown ply material \"{name}\""),
            );
        }
    }
    validate_wood(library, &mut error);
    let mut standard = std::collections::BTreeSet::new();
    for (i, entry) in library.standard_stacks.iter().enumerate() {
        let path = format!("standard_stacks[{i}]");
        if layup::stack(laminates, &entry.stack).is_none() {
            error(
                format!("{path}.stack"),
                format!("unknown stack \"{}\"", entry.stack),
            );
        }
        if !standard.insert(entry.stack.as_str()) {
            error(
                format!("{path}.stack"),
                format!("stack \"{}\" is listed twice", entry.stack),
            );
        }
        if let Some(minimum) = &entry.minimum {
            layup::validate_minimum(laminates, minimum, &format!("{path}.minimum"), &mut error);
        }
    }
    errors
}

/// Rules of the wood records: unique names, known value keys, positive
/// values; a record of a ply material matches its form (solid wood /
/// plywood); every wood ply material (fibre "wood" or wood form) has a
/// record.
fn validate_wood(library: &Library, error: &mut dyn FnMut(String, String)) {
    let mut names = std::collections::BTreeSet::new();
    for (i, record) in library.wood.iter().enumerate() {
        let path = format!("wood[{i}]");
        if !names.insert(record.name.as_str()) {
            error(
                format!("{path}.name"),
                format!("wood record \"{}\" is listed twice", record.name),
            );
        }
        if record.reference.trim().is_empty() {
            error(format!("{path}.reference"), "page reference missing".into());
        }
        if !(record.reference_moisture_pct > 0.0 && record.reference_moisture_pct < 100.0) {
            error(
                format!("{path}.reference_moisture_pct"),
                "must be in 0..100 %".into(),
            );
        }
        for (key, value) in &record.values {
            if crate::wood::value_key(key).is_none() {
                error(
                    format!("{path}.values.{key}"),
                    "unknown key (see mulabit_core::wood::WOOD_VALUE_KEYS)".into(),
                );
            }
            if !(value.is_finite() && *value > 0.0) {
                error(format!("{path}.values.{key}"), "must be > 0".into());
            }
        }
        if let Some(ply) = library.ply(&record.name) {
            let expected = match record.product {
                WoodProduct::SolidWood => PlyForm::SolidWood,
                WoodProduct::Plywood => PlyForm::Plywood,
            };
            if ply.form != expected {
                error(
                    format!("{path}.product"),
                    format!(
                        "ply material \"{}\" has form {:?}, the record says {:?}",
                        record.name, ply.form, record.product
                    ),
                );
            }
        }
    }
    for ply in &library.laminates.ply_materials {
        let wood = ply.form.is_wood() || library.fibre(&ply.name) == Some(Fibre::Wood);
        if wood && !names.contains(ply.name.as_str()) {
            error(
                "wood".into(),
                format!("wood ply material \"{}\" has no wood record", ply.name),
            );
        }
        if ply.form.is_wood() != (library.fibre(&ply.name) == Some(Fibre::Wood))
            && library.fibre(&ply.name).is_some()
        {
            error(
                "ply_fibres".into(),
                format!(
                    "ply material \"{}\": fibre \"wood\" and a wood form go together",
                    ply.name
                ),
            );
        }
    }
}

fn all_names(library: &Library) -> impl Iterator<Item = &str> {
    let l = &library.laminates;
    l.ply_materials
        .iter()
        .map(|p| p.name.as_str())
        .chain(l.core_materials.iter().map(|c| c.name.as_str()))
        .chain(l.stacks.iter().map(|s| s.name.as_str()))
        .chain(
            library
                .wood
                .iter()
                .filter(|w| library.ply(&w.name).is_none())
                .map(|w| w.name.as_str()),
        )
}

/// A compiled-in library (parsed once).
fn compiled(cell: &'static OnceLock<Library>, file_name: &str, text: &str) -> LoadedLibrary {
    let library = cell.get_or_init(|| {
        from_json(text).unwrap_or_else(|e| panic!("shipped library {file_name} is invalid:\n{e}"))
    });
    LoadedLibrary {
        file_name: file_name.into(),
        path: None,
        library: library.clone(),
    }
}

/// The public composites library compiled into the program.
pub fn shipped() -> LoadedLibrary {
    static SHIPPED: OnceLock<Library> = OnceLock::new();
    compiled(&SHIPPED, SHIPPED_FILE_NAME, SHIPPED_TEXT)
}

/// The public wood library compiled into the program (values after
/// H. Winter, library/README.md).
pub fn shipped_wood() -> LoadedLibrary {
    static SHIPPED_WOOD: OnceLock<Library> = OnceLock::new();
    compiled(&SHIPPED_WOOD, SHIPPED_WOOD_FILE_NAME, SHIPPED_WOOD_TEXT)
}

/// All public libraries compiled into the program, in display order.
pub fn shipped_all() -> Vec<LoadedLibrary> {
    vec![shipped(), shipped_wood()]
}

/// Read a user library file.
pub fn load(path: &Path) -> Result<LoadedLibrary, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let library =
        from_json(&text).map_err(|e| format!("Bibliothek {} ungültig:\n{e}", path.display()))?;
    let file_name = path.file_name().map_or_else(
        || path.display().to_string(),
        |n| n.to_string_lossy().into_owned(),
    );
    Ok(LoadedLibrary {
        file_name,
        path: Some(path.to_path_buf()),
        library,
    })
}

/// The public libraries followed by the user libraries; unreadable user
/// libraries are reported (German) and skipped. A user library with the
/// file name of an earlier one is skipped too (the file name is the key of
/// the source tags).
pub fn load_all(user_paths: &[PathBuf]) -> (Vec<LoadedLibrary>, Vec<String>) {
    let mut libraries = shipped_all();
    let mut problems = Vec::new();
    for path in user_paths {
        match load(path) {
            Ok(library) if libraries.iter().any(|l| l.file_name == library.file_name) => {
                problems.push(format!(
                    "Bibliothek {} übersprungen: Dateiname {} ist schon geladen",
                    path.display(),
                    library.file_name
                ));
            }
            Ok(library) => libraries.push(library),
            Err(e) => problems.push(e),
        }
    }
    (libraries, problems)
}

// ----------------------------------------------------------------------
// Catalogue queries
// ----------------------------------------------------------------------

impl Library {
    /// Kinds of the entries with this name (at most one in a valid file).
    pub fn kind_of(&self, name: &str) -> Option<EntryKind> {
        let l = &self.laminates;
        if l.ply_materials.iter().any(|p| p.name == name) {
            Some(EntryKind::Ply)
        } else if l.core_materials.iter().any(|c| c.name == name) {
            Some(EntryKind::Core)
        } else if l.stacks.iter().any(|s| s.name == name) {
            Some(EntryKind::Stack)
        } else if self.wood.iter().any(|w| w.name == name) {
            Some(EntryKind::WoodData)
        } else {
            None
        }
    }

    /// Wood catalogue record by name (of a wood ply material or a
    /// catalogue-only record).
    pub fn wood_data(&self, name: &str) -> Option<&WoodData> {
        self.wood.iter().find(|w| w.name == name)
    }

    /// Ply material by name.
    pub fn ply(&self, name: &str) -> Option<&PlyMaterial> {
        self.laminates.ply_materials.iter().find(|p| p.name == name)
    }

    /// Core material by name.
    pub fn core(&self, name: &str) -> Option<&CoreMaterial> {
        self.laminates
            .core_materials
            .iter()
            .find(|c| c.name == name)
    }

    /// Stack by name.
    pub fn stack(&self, name: &str) -> Option<&Stack> {
        layup::stack(&self.laminates, name)
    }

    /// Catalogue data of a standard stack.
    pub fn standard(&self, stack: &str) -> Option<&StandardStack> {
        self.standard_stacks.iter().find(|s| s.stack == stack)
    }

    /// Fibre of a ply material.
    pub fn fibre(&self, ply: &str) -> Option<Fibre> {
        self.ply_fibres.get(ply).copied()
    }

    /// Fibres of the plies of a stack (sorted, unique).
    pub fn stack_fibres(&self, stack: &Stack) -> Vec<Fibre> {
        let mut fibres: Vec<Fibre> = stack
            .layers
            .iter()
            .filter_map(|l| l.ply.as_deref().and_then(|p| self.fibre(p)))
            .collect();
        fibres.sort();
        fibres.dedup();
        fibres
    }

    /// Ply forms of a stack (sorted, unique).
    pub fn stack_forms(&self, stack: &Stack) -> Vec<PlyForm> {
        let mut forms: Vec<PlyForm> = Vec::new();
        for layer in &stack.layers {
            if let Some(ply) = layer.ply.as_deref().and_then(|p| self.ply(p)) {
                if !forms.contains(&ply.form) {
                    forms.push(ply.form);
                }
            }
        }
        forms
    }
}

/// Preview of a stack: plies, thickness, areal mass, ABD.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct StackPreview {
    pub construction: Construction,
    pub plies: Vec<PlyRow>,
    /// Total thickness [mm].
    pub thickness_mm: f64,
    /// Mass per area [kg/m^2].
    pub areal_mass_kg_per_m2: f64,
    pub abd: AbdOut,
}

/// Preview of a stack of `laminates` (count layers only); None if a
/// reference is unknown or a layer uses a thickness distribution.
pub fn stack_preview(laminates: &Laminates, stack: &Stack) -> Option<StackPreview> {
    let laminas = layup::stack_laminas(laminates, stack, &[], 0.0)?;
    let layers: Vec<Lamina> = laminas.iter().map(|(l, _)| *l).collect();
    let abd = laminate::abd(&layers);
    let plies = stack
        .layers
        .iter()
        .zip(&laminas)
        .map(|(layer, (lamina, _))| PlyRow {
            material: layer
                .ply
                .clone()
                .or_else(|| layer.core.clone())
                .unwrap_or_default(),
            kind: if layer.ply.is_some() { "ply" } else { "core" }.into(),
            angle_deg: layer.angle_deg,
            plies: layer.count.map(f64::from),
            thickness_mm: lamina.thickness_mm,
            thickness_distribution: None,
        })
        .collect();
    Some(StackPreview {
        construction: layup::construction(stack),
        plies,
        thickness_mm: abd.thickness_mm,
        // t [mm] * rho [g/cm^3] = kg/m^2
        areal_mass_kg_per_m2: laminas.iter().map(|(l, rho)| l.thickness_mm * rho).sum(),
        abd: AbdOut::new(&abd),
    })
}

/// Areal mass of one cured ply [kg/m^2] (t [mm] * rho [g/cm^3]).
pub fn ply_areal_mass(ply: &PlyMaterial) -> f64 {
    ply.ply_thickness_mm * ply.density_g_per_cm3
}

// ----------------------------------------------------------------------
// Source tags
// ----------------------------------------------------------------------

/// Source tag of an imported entry: "library:<file>#<name>".
pub fn source_tag(file_name: &str, name: &str) -> String {
    format!("{SOURCE_PREFIX}{file_name}#{name}")
}

/// (file, name) of a source tag; None if the source is no library tag.
pub fn parse_source(source: &str) -> Option<(&str, &str)> {
    source.strip_prefix(SOURCE_PREFIX)?.rsplit_once('#')
}

// ----------------------------------------------------------------------
// Import
// ----------------------------------------------------------------------

/// What to do if the project already has a different entry of that name.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ClashPolicy {
    /// Import under a new name ("<name>_2", "<name>_3", ...).
    Rename,
    /// Keep the project entry; stacks imported with it refer to it.
    Skip,
}

/// What happened to one entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum ImportAction {
    /// Copied under its library name.
    Added,
    /// Copied under a new name (name clash).
    Renamed,
    /// The project already has an identical copy (nothing changed).
    AlreadyPresent,
    /// Name clash, not copied: the project entry of that name is used.
    SkippedExisting,
}

/// One imported (or skipped) entry.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ImportedEntry {
    pub kind: EntryKind,
    /// Name in the library.
    pub library_name: String,
    /// Name in the project (after renaming).
    pub project_name: String,
    pub action: ImportAction,
    /// The entry was requested (false: a dependency of a requested stack).
    pub requested: bool,
}

/// Result of [`import`].
#[derive(Clone, Debug, Default, PartialEq, Serialize)]
pub struct ImportReport {
    pub entries: Vec<ImportedEntry>,
}

impl ImportReport {
    /// German one-line-per-entry summary.
    pub fn lines(&self) -> Vec<String> {
        self.entries
            .iter()
            .map(|e| {
                let what = match e.action {
                    ImportAction::Added => "übernommen".to_string(),
                    ImportAction::Renamed => format!("übernommen als {}", e.project_name),
                    ImportAction::AlreadyPresent => "schon im Projekt (unverändert)".to_string(),
                    ImportAction::SkippedExisting => format!(
                        "übersprungen: Projekt hat einen anderen Eintrag {} (wird verwendet)",
                        e.project_name
                    ),
                };
                format!(
                    "{} {}{}: {what}",
                    e.kind.label(),
                    e.library_name,
                    if e.requested { "" } else { " (abhängig)" }
                )
            })
            .collect()
    }

    /// Number of entries that changed the project.
    pub fn changed(&self) -> usize {
        self.entries
            .iter()
            .filter(|e| matches!(e.action, ImportAction::Added | ImportAction::Renamed))
            .count()
    }
}

/// Resolve a name (plain or "<file>#<name>") in the libraries: the library
/// and the entry kind.
pub fn resolve<'a>(
    libraries: &'a [LoadedLibrary],
    name: &str,
) -> Result<(&'a LoadedLibrary, EntryKind, String), String> {
    let (file, entry) = match name.rsplit_once('#') {
        Some((file, entry)) => (Some(file), entry),
        None => (None, name),
    };
    let hits: Vec<(&LoadedLibrary, EntryKind)> = libraries
        .iter()
        .filter(|l| file.is_none_or(|f| l.file_name == f))
        .filter_map(|l| l.library.kind_of(entry).map(|k| (l, k)))
        .collect();
    match hits.as_slice() {
        [] => Err(format!("kein Bibliothekseintrag \"{name}\"")),
        [(library, kind)] => Ok((library, *kind, entry.to_string())),
        _ => Err(format!(
            "\"{name}\" steht in mehreren Bibliotheken ({}); <datei>#<name> angeben",
            hits.iter()
                .map(|(l, _)| l.file_name.as_str())
                .collect::<Vec<_>>()
                .join(", ")
        )),
    }
}

/// Dependencies of a stack (and of its suggested minimum): ply, core and
/// stack names of the library, the stack itself last.
fn closure(library: &Library, name: &str, kind: EntryKind, out: &mut Vec<(EntryKind, String)>) {
    if out.iter().any(|(k, n)| *k == kind && n == name) {
        return;
    }
    if kind == EntryKind::Stack {
        if let Some(stack) = library.stack(name) {
            for layer in &stack.layers {
                if let Some(ply) = &layer.ply {
                    closure(library, ply, EntryKind::Ply, out);
                }
                if let Some(core) = &layer.core {
                    closure(library, core, EntryKind::Core, out);
                }
            }
        }
        if let Some(minimum) = library.standard(name).and_then(|s| s.minimum.as_ref()) {
            for p in &minimum.plies {
                closure(library, &p.ply, EntryKind::Ply, out);
            }
            if let Some(min_stack) = &minimum.stack {
                closure(library, min_stack, EntryKind::Stack, out);
            }
        }
    }
    out.push((kind, name.to_string()));
}

/// Longest name of an entry kind [characters].
fn max_name_length(kind: EntryKind) -> usize {
    match kind {
        EntryKind::Ply => MAX_PLY_NAME_LENGTH,
        EntryKind::Core => MAX_CORE_NAME_LENGTH,
        EntryKind::Stack | EntryKind::WoodData => usize::MAX,
    }
}

/// A free name "<base>_<k>" (k = 2, 3, ...), the base shortened to fit
/// the length limit.
fn free_name(base: &str, kind: EntryKind, taken: &dyn Fn(&str) -> bool) -> String {
    let limit = max_name_length(kind);
    (2..)
        .map(|k| {
            let suffix = format!("_{k}");
            let keep = limit.saturating_sub(suffix.chars().count());
            let head: String = base.chars().take(keep).collect();
            format!("{head}{suffix}")
        })
        .find(|candidate| !taken(candidate))
        .expect("an unbounded range finds a free name")
}

/// Copy library entries (with their dependencies) into the project.
/// `names` are plain entry names or "<file>#<name>"; the copies get
/// `source = "library:<file>#<name>"`. The project is not validated here
/// (the caller checks it before saving).
pub fn import(
    project: &mut Project,
    libraries: &[LoadedLibrary],
    names: &[&str],
    policy: ClashPolicy,
) -> Result<ImportReport, String> {
    // resolve first: nothing changes if a name is wrong
    let mut order: Vec<(usize, EntryKind, String, bool)> = Vec::new();
    for name in names {
        let (library, kind, entry) = resolve(libraries, name)?;
        if kind == EntryKind::WoodData {
            return Err(format!(
                "\"{name}\" sind nur Holz-Kenndaten (kein Lagenwerkstoff, die Quelle gibt keinen vollständigen Satz) und können nicht übernommen werden"
            ));
        }
        let index = libraries
            .iter()
            .position(|l| std::ptr::eq(l, library))
            .expect("resolved from the list");
        let mut deps = Vec::new();
        closure(&library.library, &entry, kind, &mut deps);
        for (k, n) in deps {
            let requested = k == kind && n == entry;
            if let Some(existing) = order
                .iter_mut()
                .find(|(i, ek, en, _)| *i == index && *ek == k && *en == n)
            {
                existing.3 |= requested;
            } else {
                order.push((index, k, n, requested));
            }
        }
    }
    // plies and cores before the stacks that use them
    order.sort_by_key(|(_, kind, _, _)| *kind);
    let laminates = project.laminates.get_or_insert_with(Laminates::default);
    // library (index, kind, name) -> project name
    let mut mapping: BTreeMap<(usize, EntryKind, String), String> = BTreeMap::new();
    let mut report = ImportReport::default();
    for (index, kind, name, requested) in order {
        let loaded = &libraries[index];
        let library = &loaded.library;
        let tag = source_tag(&loaded.file_name, &name);
        let rename = |n: &str, k: EntryKind| {
            mapping
                .get(&(index, k, n.to_string()))
                .cloned()
                .unwrap_or_else(|| n.to_string())
        };
        let (action, project_name) = match kind {
            EntryKind::Ply => {
                let mut copy = library.ply(&name).expect("closure of the library").clone();
                copy.source = Some(tag.clone());
                place(
                    &mut laminates.ply_materials,
                    copy,
                    kind,
                    policy,
                    |p| &mut p.name,
                    |a, b| same_ignoring_source(a, b, |p| (&mut p.name, &mut p.source)),
                )
            }
            EntryKind::Core => {
                let mut copy = library.core(&name).expect("closure of the library").clone();
                copy.source = Some(tag.clone());
                place(
                    &mut laminates.core_materials,
                    copy,
                    kind,
                    policy,
                    |c| &mut c.name,
                    |a, b| same_ignoring_source(a, b, |c| (&mut c.name, &mut c.source)),
                )
            }
            EntryKind::Stack => {
                let mut copy = library
                    .stack(&name)
                    .expect("closure of the library")
                    .clone();
                copy.source = Some(tag.clone());
                for layer in &mut copy.layers {
                    if let Some(p) = &layer.ply {
                        layer.ply = Some(rename(p, EntryKind::Ply));
                    }
                    if let Some(c) = &layer.core {
                        layer.core = Some(rename(c, EntryKind::Core));
                    }
                }
                place(
                    &mut laminates.stacks,
                    copy,
                    kind,
                    policy,
                    |s| &mut s.name,
                    |a, b| same_ignoring_source(a, b, |s| (&mut s.name, &mut s.source)),
                )
            }
            // rejected above; never a dependency of a stack
            EntryKind::WoodData => continue,
        };
        mapping.insert((index, kind, name.clone()), project_name.clone());
        report.entries.push(ImportedEntry {
            kind,
            library_name: name,
            project_name,
            action,
            requested,
        });
    }
    Ok(report)
}

/// Equal up to name and source.
fn same_ignoring_source<T: Clone + PartialEq>(
    a: &T,
    b: &T,
    fields: impl Fn(&mut T) -> (&mut String, &mut Option<String>),
) -> bool {
    let (mut a, mut b) = (a.clone(), b.clone());
    let (an, asrc) = fields(&mut a);
    *an = String::new();
    *asrc = None;
    let (bn, bsrc) = fields(&mut b);
    *bn = String::new();
    *bsrc = None;
    a == b
}

/// Put `copy` into `list`: reuse an identical entry (same name, or the
/// same source tag under another name), otherwise add it, renaming or
/// skipping on a name clash.
fn place<T: Clone>(
    list: &mut Vec<T>,
    mut copy: T,
    kind: EntryKind,
    policy: ClashPolicy,
    name: impl Fn(&mut T) -> &mut String,
    same: impl Fn(&T, &T) -> bool,
) -> (ImportAction, String) {
    let name_of = |t: &T| name(&mut t.clone()).clone();
    let wanted = name_of(&copy);
    if let Some(existing) = list.iter().find(|e| name_of(e) == wanted) {
        if same(existing, &copy) {
            return (ImportAction::AlreadyPresent, wanted);
        }
        if policy == ClashPolicy::Skip {
            return (ImportAction::SkippedExisting, wanted);
        }
        // an identical copy imported earlier under another name
        if let Some(earlier) = list.iter().find(|e| same(e, &copy)) {
            return (ImportAction::AlreadyPresent, name_of(earlier));
        }
        let taken = |candidate: &str| list.iter().any(|e| name_of(e) == candidate);
        let new_name = free_name(&wanted, kind, &taken);
        *name(&mut copy) = new_name.clone();
        list.push(copy);
        return (ImportAction::Renamed, new_name);
    }
    list.push(copy);
    (ImportAction::Added, wanted)
}

// ----------------------------------------------------------------------
// Change detection
// ----------------------------------------------------------------------

/// Info diagnostics for project entries imported from a loaded library
/// whose library entry changed or disappeared. Entries from libraries
/// that are not loaded are not checked.
pub fn changed_entries(project: &Project, libraries: &[LoadedLibrary]) -> Vec<CheckDiagnostic> {
    let Some(laminates) = &project.laminates else {
        return Vec::new();
    };
    let mut out = Vec::new();
    let mut note = |kind: EntryKind, name: &str, message: String| {
        out.push(CheckDiagnostic {
            severity: CheckSeverity::Info,
            component: "laminates".into(),
            check: "library_entry".into(),
            message: format!("{} {name}: {message}", kind.label()),
        });
    };
    let lookup = |source: &Option<String>| -> Option<(&LoadedLibrary, String)> {
        let (file, entry) = parse_source(source.as_deref()?)?;
        let library = libraries.iter().find(|l| l.file_name == file)?;
        Some((library, entry.to_string()))
    };
    let changed = |file: &str, entry: &str| {
        format!(
            "Bibliothekseintrag {} geändert (Kopie im Projekt ist älter oder bearbeitet)",
            source_tag(file, entry)
        )
    };
    let missing = |file: &str, entry: &str| {
        format!(
            "Eintrag {} nicht mehr in der Bibliothek",
            source_tag(file, entry)
        )
    };
    for ply in &laminates.ply_materials {
        if let Some((library, entry)) = lookup(&ply.source) {
            match library.library.ply(&entry) {
                None => note(
                    EntryKind::Ply,
                    &ply.name,
                    missing(&library.file_name, &entry),
                ),
                Some(original) => {
                    if !same_ignoring_source(ply, original, |p| (&mut p.name, &mut p.source)) {
                        note(
                            EntryKind::Ply,
                            &ply.name,
                            changed(&library.file_name, &entry),
                        );
                    }
                }
            }
        }
    }
    for core in &laminates.core_materials {
        if let Some((library, entry)) = lookup(&core.source) {
            match library.library.core(&entry) {
                None => note(
                    EntryKind::Core,
                    &core.name,
                    missing(&library.file_name, &entry),
                ),
                Some(original) => {
                    if !same_ignoring_source(core, original, |c| (&mut c.name, &mut c.source)) {
                        note(
                            EntryKind::Core,
                            &core.name,
                            changed(&library.file_name, &entry),
                        );
                    }
                }
            }
        }
    }
    for stack in &laminates.stacks {
        let Some((library, entry)) = lookup(&stack.source) else {
            continue;
        };
        let Some(original) = library.library.stack(&entry) else {
            note(
                EntryKind::Stack,
                &stack.name,
                missing(&library.file_name, &entry),
            );
            continue;
        };
        // layer references back to library names (renamed on import); a
        // reference to a project entry that is not a copy of this
        // library's entry of that name counts as a change
        let foreign = |name: &str| format!("(project) {name}");
        let from_library = |source: &Option<String>| {
            source
                .as_deref()
                .and_then(parse_source)
                .filter(|(file, _)| *file == library.file_name)
                .map(|(_, n)| n.to_string())
        };
        let mut copy = stack.clone();
        for layer in &mut copy.layers {
            if let Some(p) = layer.ply.clone() {
                let mapped = match laminates.ply_materials.iter().find(|m| m.name == p) {
                    Some(m) => {
                        from_library(&m.source).unwrap_or_else(|| match library.library.ply(&p) {
                            Some(l)
                                if same_ignoring_source(m, l, |x| (&mut x.name, &mut x.source)) =>
                            {
                                p.clone()
                            }
                            _ => foreign(&p),
                        })
                    }
                    None => foreign(&p),
                };
                layer.ply = Some(mapped);
            }
            if let Some(c) = layer.core.clone() {
                let mapped = match laminates.core_materials.iter().find(|m| m.name == c) {
                    Some(m) => {
                        from_library(&m.source).unwrap_or_else(|| match library.library.core(&c) {
                            Some(l)
                                if same_ignoring_source(m, l, |x| (&mut x.name, &mut x.source)) =>
                            {
                                c.clone()
                            }
                            _ => foreign(&c),
                        })
                    }
                    None => foreign(&c),
                };
                layer.core = Some(mapped);
            }
        }
        if !same_ignoring_source(&copy, original, |s| (&mut s.name, &mut s.source)) {
            note(
                EntryKind::Stack,
                &stack.name,
                changed(&library.file_name, &entry),
            );
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn source_tags_round_trip() {
        let tag = source_tag("composites.json", "carbon_ud");
        assert_eq!(tag, "library:composites.json#carbon_ud");
        assert_eq!(parse_source(&tag), Some(("composites.json", "carbon_ud")));
        assert_eq!(parse_source("data sheet"), None);
    }

    #[test]
    fn free_names_respect_the_length_limit() {
        let long = "x".repeat(MAX_PLY_NAME_LENGTH);
        let taken = |n: &str| n.ends_with("_2");
        let name = free_name(&long, EntryKind::Ply, &taken);
        assert_eq!(name.chars().count(), MAX_PLY_NAME_LENGTH);
        assert!(name.ends_with("_3"));
    }
}
