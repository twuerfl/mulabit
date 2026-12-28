//! Changes of the input tables by hand (GUI): masses, speeds, load factors,
//! centre-of-gravity limits, points, load generator, load cases. One editor
//! for all of them: the schema of the project file gives type, choices and
//! default of a field, a short list here ([`fields`]) its German label, unit
//! and place. Names, uses and renaming: [`super::definition_edit`].
//!
//! A row is shown as the JSON object of the project file; its fields are
//! named by dotted keys ("position.x_m"). A change writes into this object
//! and reads it back, so a value the model does not take leaves the project
//! unchanged. The rules stay in [`super::validate`]; [`path`] gives the path
//! of its messages.
//!
//! A new field of the model is added to the list of its table: the test
//! `core/tests/table_edit.rs` fails until it is there.

use super::build::LOAD_CASE_TITLE_LENGTH;
use super::definition_edit::{self, DefinitionKind, Reference, FUSELAGE_CASE_TITLE_LENGTH};
use super::derive::{derive, point_names, round_decimals, Derived, NamedPoint};
use super::loads::resolve_speed;
use super::masses::{can_be_engine, item_inertia, item_position, CUBOID_INERTIA_DIVISOR};
use super::model::*;
use super::regulation::{cs23, elevator_start_deg, engine_on_wing, load_factor_names, speed_names};
use super::InputError;
use crate::input::json::Symmetry;
use serde::de::DeserializeOwned;
use serde::Serialize;
use serde_json::{json, Map, Value};
use std::collections::BTreeMap;
use std::sync::OnceLock;

/// Decimals of a converted or proposed coordinate [m]: 0.1 mm.
const COORDINATE_DECIMALS: usize = 4;
/// Decimals of a converted position in % MAC: with a chord of some metres
/// finer than [`COORDINATE_DECIMALS`].
const MAC_PCT_DECIMALS: usize = 3;
/// Names of new rows (with a number if taken).
const NEW_POINT_NAME: &str = "point";
const NEW_ITEM_NAME: &str = "item";
const NEW_MASS_CASE_NAME: &str = "case";
const NEW_LOAD_CASE_TITLE: &str = "case";
/// Note of a new mass breakdown: its empty mass is a starting value.
const NEW_EMPTY_MASS_NOTE: &str =
    "Leermasse: Annahme, größte Masse der Massenfälle ohne Kraftstoff; noch zu ersetzen";

/// Radii of gyration of a new input of the load generator [-], as in the
/// examples (docs/PROJECT.md, table of `load_cases.regulation`: Raymer,
/// ch. 16).
const NEW_PITCH_GYRATION_RATIO: f64 = 0.38;
const NEW_YAW_GYRATION_RATIO: f64 = 0.39;
/// Decimals of the proposed elevator angle [deg].
const ANGLE_DECIMALS: usize = 2;
/// Cylinders of a new engine: 23.361(c) has no torque factor for one, so the
/// computation asks for the number instead of using a guess.
const CYLINDERS_TO_ENTER: u32 = 1;
/// Load factor of a new wing load case: level flight.
const NEW_CASE_LOAD_FACTOR: f64 = 1.0;

/// An input table of the project file.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Table {
    /// `reference_points`
    Points,
    /// `speeds_kmh` of the aircraft
    Speeds,
    /// `load_factors`
    LoadFactors,
    /// `cg_limits`; its form: [`cg_limits_form`]
    CgLimits,
    /// `mass_cases`
    MassCases,
    /// `mass_breakdown` without items and finish: one row
    MassSummary,
    /// `mass_breakdown.items`
    MassItems,
    /// `mass_breakdown.finish`: one row
    Finish,
    /// `load_cases.source`: always one row; changed by [`set_load_source`]
    LoadSource,
    /// `load_cases.regulation` without the four tables below: one row
    Regulation,
    /// `load_cases.regulation.engine` without the propeller: one row
    Engine,
    /// `load_cases.regulation.engine.propeller`: one row
    Propeller,
    /// `load_cases.regulation.nose_gear`: one row
    NoseGear,
    /// `load_cases.regulation.concentrated_masses`; only without a mass
    /// breakdown, whose items take their place
    ConcentratedMasses,
    /// `load_cases.wing`
    WingCases,
    /// `load_cases.horizontal_tail`
    TailCases,
    /// `load_cases.fuselage`
    FuselageCases,
}

impl Table {
    pub const ALL: [Self; 17] = [
        Self::Points,
        Self::Speeds,
        Self::LoadFactors,
        Self::CgLimits,
        Self::MassCases,
        Self::MassSummary,
        Self::MassItems,
        Self::Finish,
        Self::LoadSource,
        Self::Regulation,
        Self::Engine,
        Self::Propeller,
        Self::NoseGear,
        Self::ConcentratedMasses,
        Self::WingCases,
        Self::TailCases,
        Self::FuselageCases,
    ];
    /// The entered load cases.
    const LOAD_CASES: [Self; 3] = [Self::WingCases, Self::TailCases, Self::FuselageCases];

    /// Title (German).
    pub fn label(self) -> &'static str {
        match self {
            Self::Points => "Bezugspunkte",
            Self::Speeds => "Geschwindigkeiten",
            Self::LoadFactors => "Lastvielfache",
            Self::CgLimits => "Schwerpunktgrenzen",
            Self::MassCases => "Massenfälle",
            Self::MassSummary => "Leermasse",
            Self::MassItems => "Posten der Massenaufstellung",
            Self::Finish => "Lackierung",
            Self::LoadSource => "Herkunft der Lastfälle",
            Self::Regulation => "Lastfallerzeugung",
            Self::Engine => "Triebwerk",
            Self::Propeller => "Propeller",
            Self::NoseGear => "Bugfahrwerk",
            Self::ConcentratedMasses => "Einzelmassen",
            Self::WingCases => "Lastfälle Flügel",
            Self::TailCases => "Lastfälle Höhenleitwerk",
            Self::FuselageCases => "Lastfälle Rumpf",
        }
    }

    /// What the names of the rows define; None: rows without a name.
    pub fn kind(self) -> Option<DefinitionKind> {
        match self {
            Self::Points => Some(DefinitionKind::Point),
            Self::Speeds => Some(DefinitionKind::Speed),
            Self::LoadFactors => Some(DefinitionKind::LoadFactor),
            Self::MassCases => Some(DefinitionKind::MassCase),
            Self::MassItems | Self::ConcentratedMasses => Some(DefinitionKind::MassItem),
            Self::WingCases | Self::TailCases | Self::FuselageCases => {
                Some(DefinitionKind::LoadCaseTitle)
            }
            Self::CgLimits
            | Self::MassSummary
            | Self::Finish
            | Self::LoadSource
            | Self::Regulation
            | Self::Engine
            | Self::Propeller
            | Self::NoseGear => None,
        }
    }

    /// Key of the name of a row, if the table has a [`Table::kind`].
    pub fn name_key(self) -> &'static str {
        if self.is_load_cases() {
            "title"
        } else {
            "name"
        }
    }

    fn is_load_cases(self) -> bool {
        Self::LOAD_CASES.contains(&self)
    }

    /// Longest title of a load case [characters]. A longer one is not
    /// shortened: it is an error of the computation ([`hints`]).
    pub fn max_title_length(self) -> Option<usize> {
        match self {
            Self::WingCases | Self::TailCases => Some(LOAD_CASE_TITLE_LENGTH),
            Self::FuselageCases => Some(FUSELAGE_CASE_TITLE_LENGTH),
            _ => None,
        }
    }

    /// The rows are entries of a map: they stand in the order of their names
    /// and are added by [`add_entry`].
    pub fn is_map(self) -> bool {
        matches!(self, Self::Speeds | Self::LoadFactors)
    }

    /// The order of the rows is the user's ([`move_row`]). The first mass
    /// case is the default of the normal modes and frequency limits.
    pub fn can_move(self) -> bool {
        matches!(
            self,
            Self::Points | Self::MassCases | Self::MassItems | Self::ConcentratedMasses
        ) || self.is_load_cases()
    }

    /// The table is a block of the file, not a list: it has one row or none.
    pub fn is_single_row(self) -> bool {
        self.kind().is_none() && self != Self::CgLimits
    }

    /// Type of a row in the schema; None for the entries of a map.
    pub fn row_type(self) -> Option<&'static str> {
        match self {
            Self::Points => Some("ReferencePoint"),
            Self::Speeds | Self::LoadFactors => None,
            // the constant form has the same fields but for the mass
            Self::CgLimits => Some("CgLimitPoint"),
            Self::MassCases => Some("MassCase"),
            Self::MassSummary => Some("MassBreakdown"),
            Self::MassItems => Some("MassItem"),
            Self::Finish => Some("Finish"),
            Self::LoadSource => Some("LoadCases"),
            Self::Regulation => Some("RegulationLoadInput"),
            Self::Engine => Some("EngineInput"),
            Self::Propeller => Some("PropellerInput"),
            Self::NoseGear => Some("NoseGearInput"),
            Self::ConcentratedMasses => Some("ConcentratedMass"),
            Self::WingCases => Some("WingLoadCase"),
            Self::TailCases => Some("TailLoadCase"),
            Self::FuselageCases => Some("FuselageLoadCase"),
        }
    }
}

/// A field of a row as it is shown.
#[derive(Debug, PartialEq)]
pub struct Field {
    /// Dotted key within the row; the key of a field with [`Field::forms`]
    /// need not be one of the file.
    pub key: &'static str,
    /// German label.
    pub label: &'static str,
    /// Unit of the file; empty: none.
    pub unit: &'static str,
    /// Also a column in the list of the rows.
    pub in_list: bool,
    /// The forms of a quantity that can be entered in several ways; empty:
    /// a plain field.
    pub forms: &'static [Form],
}

/// One way to enter a quantity.
#[derive(Debug, PartialEq)]
pub struct Form {
    pub key: &'static str,
    /// German label.
    pub label: &'static str,
    /// Key that a row in this form has; empty: a row in no other form.
    marker: &'static str,
    pub fields: &'static [Field],
}

const fn field(key: &'static str, label: &'static str, unit: &'static str) -> Field {
    Field {
        key,
        label,
        unit,
        in_list: false,
        forms: &[],
    }
}

/// A [`Field`] with forms. A macro like [`form!`]: a list borrowed in the
/// argument of a function would not live long enough.
macro_rules! forms {
    ($key:expr, $label:expr, $in_list:expr, $forms:expr $(,)?) => {
        Field {
            key: $key,
            label: $label,
            unit: "",
            in_list: $in_list,
            forms: $forms,
        }
    };
}

/// A [`Form`]: key, label, marker, fields.
macro_rules! form {
    ($key:expr, $label:expr, $marker:expr, $fields:expr $(,)?) => {
        Form {
            key: $key,
            label: $label,
            marker: $marker,
            fields: $fields,
        }
    };
}

impl Field {
    const fn listed(mut self) -> Field {
        self.in_list = true;
        self
    }
}

const NAME: Field = field("name", "Name", "").listed();
const LABEL: Field = field("label", "Beschreibung", "");
const SOURCE: Field = field("source", "Quelle", "");
const NOTE: Field = field("note", "Bemerkung", "");
const TITLE: Field = field("title", "Titel", "").listed();
const MASS_CASE: Field = field("mass_case", "Massenfall", "").listed();
const SPEED: Field = field("speed", "Geschwindigkeit (EAS)", "km/h").listed();

/// Form of a quantity without a value.
const FORM_NONE: &str = "none";
/// Forms of a centre of gravity: the keys of [`CgPosition`].
const FORM_X: &str = "x_m";
const FORM_MAC_PCT: &str = "mac_pct";
/// Forms of the position of an item.
const FORM_POINT: &str = "point";
const FORM_COORDINATES: &str = "coordinates";
/// Forms of the inertia of an item.
const FORM_BOX: &str = "box";
const FORM_TENSOR: &str = "tensor";
/// Form of the flap in fast flight.
const FORM_TURNED_UP: &str = "turned_up";
/// Key of that flap.
const HIGH_SPEED_FLAP: &str = "wing.high_speed_flap";

/// The forms of the [`CgPosition`] at a key: `$none` before the two.
macro_rules! cg_forms {
    ($key:literal $(, $none:expr)?) => {
        &[
            $($none,)?
            form!(FORM_X, "x", concat!($key, ".x_m"), &[field(concat!($key, ".x_m"), "x", "m")]),
            form!(
                FORM_MAC_PCT,
                "% MAC",
                concat!($key, ".mac_pct"),
                &[field(concat!($key, ".mac_pct"), "Position", "% MAC")],
            ),
        ]
    };
}

const POINT_FIELDS: &[Field] = &[
    NAME,
    LABEL,
    field("x_m", "x", "m").listed(),
    field("z_m", "z", "m").listed(),
];
const SPEED_FIELDS: &[Field] = &[
    NAME,
    field("value", "Geschwindigkeit (EAS)", "km/h").listed(),
];
const LOAD_FACTOR_FIELDS: &[Field] =
    &[NAME, field("value", "Lastvielfaches (sicher)", "").listed()];
const CG_LIMIT_FIELDS: &[Field] = &[
    field("mass_kg", "Masse", "kg").listed(),
    forms!("forward", "Vordere Grenze", true, cg_forms!("forward")),
    forms!("aft", "Hintere Grenze", true, cg_forms!("aft")),
];
const MASS_CASE_FIELDS: &[Field] = &[
    NAME,
    field("title", "Beschreibung", ""),
    field("mass_kg", "Masse", "kg").listed(),
    field("fuel_kg", "Kraftstoff im Flügel", "kg").listed(),
    forms!(
        "cg",
        "Schwerpunkt",
        false,
        cg_forms!("cg", form!(FORM_NONE, "nicht angegeben", "", &[])),
    ),
    field("loading_kg", "Zuladung", "kg"),
    field("speeds_kmh", "Geschwindigkeiten (EAS)", "km/h"),
];
const MASS_SUMMARY_FIELDS: &[Field] = &[
    field("empty_mass_kg", "Leermasse", "kg").listed(),
    forms!(
        "empty_cg",
        "Schwerpunkt der Leermasse",
        false,
        cg_forms!("empty_cg", form!(FORM_NONE, "nicht angegeben", "", &[])),
    ),
    SOURCE,
    NOTE,
];
const MASS_ITEM_FIELDS: &[Field] = &[
    NAME,
    LABEL,
    field("category", "Art", "").listed(),
    field("mass_kg", "Masse", "kg").listed(),
    field("attached_to", "Befestigt an", "").listed(),
    forms!(
        "place",
        "Lage im Flug",
        false,
        &[
            form!(
                FORM_POINT,
                "Bezugspunkt",
                "at",
                &[
                    field("at", "Bezugspunkt", ""),
                    field("position.y_m", "y", "m"),
                ],
            ),
            form!(
                FORM_COORDINATES,
                "Koordinaten",
                "position",
                &[
                    field("position.x_m", "x", "m"),
                    field("position.y_m", "y", "m"),
                    field("position.z_m", "z", "m"),
                ],
            ),
        ],
    ),
    field("mirrored", "Auf beiden Seiten", ""),
    forms!(
        "extended_place",
        "Lage bei ausgefahrenem Fahrwerk",
        false,
        &[
            form!(FORM_NONE, "wie im Flug", "", &[]),
            form!(
                FORM_COORDINATES,
                "Koordinaten",
                "extended_position",
                &[
                    field("extended_position.x_m", "x", "m"),
                    field("extended_position.y_m", "y", "m"),
                    field("extended_position.z_m", "z", "m"),
                ],
            ),
        ],
    ),
    forms!(
        "inertia",
        "Eigenträgheit",
        false,
        &[
            form!(FORM_NONE, "Punktmasse", "", &[]),
            form!(
                FORM_BOX,
                "Quader",
                "inertia_box",
                &[
                    field("inertia_box.x_m", "Länge", "m"),
                    field("inertia_box.y_m", "Breite", "m"),
                    field("inertia_box.z_m", "Höhe", "m"),
                ],
            ),
            form!(
                FORM_TENSOR,
                "Trägheitstensor",
                "inertia_kg_m2",
                &[
                    field("inertia_kg_m2.xx", "Ixx", "kg m²"),
                    field("inertia_kg_m2.yy", "Iyy", "kg m²"),
                    field("inertia_kg_m2.zz", "Izz", "kg m²"),
                    field("inertia_kg_m2.xy", "Ixy", "kg m²"),
                    field("inertia_kg_m2.xz", "Ixz", "kg m²"),
                    field("inertia_kg_m2.yz", "Iyz", "kg m²"),
                ],
            ),
        ],
    ),
    SOURCE,
    NOTE,
];
const FINISH_FIELDS: &[Field] = &[
    LABEL,
    field("areal_mass_kg_per_m2", "Flächenmasse", "kg/m²").listed(),
    field("components", "Bauteile (keine Angabe: alle)", "").listed(),
    SOURCE,
    NOTE,
];
const LOAD_SOURCE_FIELDS: &[Field] = &[field("source", "Herkunft", "").listed()];
const REGULATION_FIELDS: &[Field] = &[
    field("code", "Bauvorschrift", "").listed(),
    field("category", "Kategorie", "").listed(),
    field("wing.base_distributions", "Verteilungen in jedem Fall", ""),
    field("wing.flap_distribution", "Klappe ausgefahren", ""),
    forms!(
        HIGH_SPEED_FLAP,
        "Klappe im Schnellflug",
        false,
        &[
            form!(FORM_NONE, "bei 0°", "", &[]),
            form!(
                FORM_TURNED_UP,
                "nach oben gestellt",
                HIGH_SPEED_FLAP,
                &[
                    field("wing.high_speed_flap.distribution", "Verteilung", ""),
                    field(
                        "wing.high_speed_flap.above_speed_kmh",
                        "oberhalb von (EAS)",
                        "km/h",
                    ),
                ],
            ),
        ],
    ),
    field(
        "wing.aileron_va_distribution",
        "Voller Querruderausschlag bei VA",
        "",
    ),
    field(
        "wing.aileron_vd_distribution",
        "Ein Drittel Querruderausschlag bei VD",
        "",
    ),
    field(
        "elevator_full_effective_deg",
        "Wirksamer Winkel bei vollem Höhenruder (τ·η·δ)",
        "°",
    ),
    field("max_operating_altitude_m", "Größte Betriebshöhe", "m"),
    field(
        "pitch_gyration_ratio",
        "Trägheitsradius Nicken / halbe Rumpflänge",
        "",
    ),
    field(
        "yaw_gyration_ratio",
        "Trägheitsradius Gieren / ((b + L)/4)",
        "",
    ),
    field(
        "fin_aspect_ratio_factor",
        "Seitenleitwerk: wirksame / geometrische Streckung",
        "",
    ),
    field("downwash_factor", "Vorgabe Abwindfaktor am Leitwerk", ""),
    field(
        "vertical_tail_center_of_pressure_height_m",
        "Vorgabe Druckpunkthöhe Seitenleitwerk über Rumpfachse",
        "m",
    ),
    field(
        "landing_inertia_load_factor",
        "Trägheitslastvielfaches der Landung",
        "",
    ),
    field("landing_mass_kg", "Größte Landemasse", "kg"),
];
const ENGINE_FIELDS: &[Field] = &[
    field("mass", "Massenposten", "").listed(),
    field("power_kw", "Größte Dauerleistung", "kW").listed(),
    field("propeller_rpm", "Propellerdrehzahl", "1/min").listed(),
    field("takeoff_power_kw", "Startleistung", "kW"),
    field(
        "takeoff_propeller_rpm",
        "Propellerdrehzahl bei Startleistung",
        "1/min",
    ),
    field("cylinders", "Zylinder (0: Propellerturbine)", "").listed(),
    field(
        "stoppage_torque_n_m",
        "Moment bei plötzlichem Stillstand",
        "N m",
    ),
    field(
        "axis_toe_deg",
        "Winkel der Triebwerksachse um die Hochachse (hinten innen positiv)",
        "°",
    ),
];
const PROPELLER_FIELDS: &[Field] = &[
    field("diameter_m", "Durchmesser", "m").listed(),
    field("blades", "Blattzahl", "").listed(),
    field("mass", "Massenposten", "").listed(),
    field("efficiency", "Wirkungsgrad bei VF", ""),
    field("disc_x_m", "Propellerebene x", "m"),
    field("axis_z_m", "Schubachse z", "m"),
    field(
        "windmilling_drag_thrust_ratio",
        "Widerstand des ausgefallenen Propellers / Schub",
        "",
    ),
];
const NOSE_GEAR_FIELDS: &[Field] = &[
    field("wheel", "Aufstandspunkt Bugrad", "").listed(),
    field("main_gear", "Aufstandspunkt Hauptfahrwerk", "").listed(),
    field("main_gear_mass", "Massenposten Hauptfahrwerk am Rumpf", ""),
];
const CONCENTRATED_MASS_FIELDS: &[Field] = &[
    NAME,
    field("mass_kg", "Masse", "kg").listed(),
    field("at", "Lage (x oder Bezugspunkt)", "m").listed(),
];
const WING_CASE_FIELDS: &[Field] = &[
    TITLE,
    MASS_CASE,
    field("load_factor", "Lastvielfaches (sicher)", "").listed(),
    SPEED,
    field("distributions", "Verteilungen", ""),
    field("tail_correction", "Leitwerkskorrektur", ""),
];
const TAIL_CASE_FIELDS: &[Field] = &[
    TITLE,
    MASS_CASE,
    SPEED,
    field("tail_load_n", "Leitwerkslast (nach oben positiv)", "N").listed(),
    field("elevator_effective_deg", "Wirksamer Höhenruderwinkel", "°").listed(),
    field("new_block", "Neuer Grundrissblock", ""),
];
const FUSELAGE_CASE_FIELDS: &[Field] = &[
    TITLE,
    field("segment", "Rumpfsegment", "").listed(),
    field("vertical_force_n", "Vertikalkraft (nach oben positiv)", "N").listed(),
    field(
        "vertical_force_at",
        "Angriffspunkt Vertikalkraft (x oder Bezugspunkt)",
        "m",
    ),
    field("horizontal_force_n", "Seitenkraft", "N").listed(),
    field(
        "horizontal_force_at",
        "Angriffspunkt Seitenkraft (keine Angabe: wie Vertikalkraft)",
        "m",
    ),
    field("torsion_moment_n_m", "Torsionsmoment", "N m").listed(),
];

/// The fields of a table in the order of display.
pub fn fields(table: Table) -> &'static [Field] {
    match table {
        Table::Points => POINT_FIELDS,
        Table::Speeds => SPEED_FIELDS,
        Table::LoadFactors => LOAD_FACTOR_FIELDS,
        Table::CgLimits => CG_LIMIT_FIELDS,
        Table::MassCases => MASS_CASE_FIELDS,
        Table::MassSummary => MASS_SUMMARY_FIELDS,
        Table::MassItems => MASS_ITEM_FIELDS,
        Table::Finish => FINISH_FIELDS,
        Table::LoadSource => LOAD_SOURCE_FIELDS,
        Table::Regulation => REGULATION_FIELDS,
        Table::Engine => ENGINE_FIELDS,
        Table::Propeller => PROPELLER_FIELDS,
        Table::NoseGear => NOSE_GEAR_FIELDS,
        Table::ConcentratedMasses => CONCENTRATED_MASS_FIELDS,
        Table::WingCases => WING_CASE_FIELDS,
        Table::TailCases => TAIL_CASE_FIELDS,
        Table::FuselageCases => FUSELAGE_CASE_FIELDS,
    }
}

/// The fields of a table with those of every form.
fn all_fields(table: Table) -> impl Iterator<Item = &'static Field> {
    fields(table).iter().flat_map(|f| {
        let of_forms = f.forms.iter().flat_map(|form| form.fields);
        std::iter::once(f).chain(of_forms)
    })
}

// ---------------------------------------------------------------------
// types from the schema
// ---------------------------------------------------------------------

/// What a field holds.
#[derive(Clone, Debug, PartialEq)]
pub enum FieldType {
    /// The name of the row: changed by [`definition_edit::rename`] only.
    Name(DefinitionKind),
    Text,
    Number,
    /// A whole number >= 0.
    Integer,
    Bool,
    /// One of these keys.
    Choice(Vec<String>),
    /// Any number of these keys.
    ChoiceList(Vec<String>),
    /// The name of a definition.
    Reference(DefinitionKind),
    /// A number or the name of a definition.
    ReferenceOrNumber(DefinitionKind),
    /// Any number of names of definitions.
    ReferenceList(DefinitionKind),
    /// Numbers by the name of a definition; an entry has the key
    /// "<key>.<name>".
    NumberMap(DefinitionKind),
    /// One of [`Field::forms`]: changed by [`set_form`].
    Forms,
}

/// What the schema says about a field.
#[derive(Clone, Debug, PartialEq)]
pub struct FieldInfo {
    pub field_type: FieldType,
    /// Can be absent: [`set`] with null.
    pub optional: bool,
    /// Value of an absent field, if the schema names one.
    pub default: Option<Value>,
    /// Description in the schema (English).
    pub description: String,
}

/// The reference fields and the kind they name. The schema knows them only
/// as texts and numbers; the test compares the list with the walk of
/// [`definition_edit`].
const REFERENCES: [(Table, &str, DefinitionKind); 23] = [
    (Table::MassCases, "loading_kg", DefinitionKind::MassItem),
    (Table::MassCases, "speeds_kmh", DefinitionKind::Speed),
    (Table::MassItems, "at", DefinitionKind::Point),
    (
        Table::Regulation,
        "wing.base_distributions",
        DefinitionKind::AlphaDistribution,
    ),
    (
        Table::Regulation,
        "wing.flap_distribution",
        DefinitionKind::AlphaDistribution,
    ),
    (
        Table::Regulation,
        "wing.high_speed_flap.distribution",
        DefinitionKind::AlphaDistribution,
    ),
    (
        Table::Regulation,
        "wing.aileron_va_distribution",
        DefinitionKind::AlphaDistribution,
    ),
    (
        Table::Regulation,
        "wing.aileron_vd_distribution",
        DefinitionKind::AlphaDistribution,
    ),
    (Table::Engine, "mass", DefinitionKind::MassItem),
    (Table::Propeller, "mass", DefinitionKind::MassItem),
    (Table::NoseGear, "wheel", DefinitionKind::Point),
    (Table::NoseGear, "main_gear", DefinitionKind::Point),
    (Table::NoseGear, "main_gear_mass", DefinitionKind::MassItem),
    (Table::ConcentratedMasses, "at", DefinitionKind::Point),
    (Table::WingCases, "mass_case", DefinitionKind::MassCase),
    (Table::WingCases, "load_factor", DefinitionKind::LoadFactor),
    (Table::WingCases, "speed", DefinitionKind::Speed),
    (
        Table::WingCases,
        "distributions",
        DefinitionKind::AlphaDistribution,
    ),
    (Table::TailCases, "mass_case", DefinitionKind::MassCase),
    (Table::TailCases, "speed", DefinitionKind::Speed),
    (
        Table::FuselageCases,
        "segment",
        DefinitionKind::FuselageSegment,
    ),
    (
        Table::FuselageCases,
        "vertical_force_at",
        DefinitionKind::Point,
    ),
    (
        Table::FuselageCases,
        "horizontal_force_at",
        DefinitionKind::Point,
    ),
];

/// The type definitions of a schema.
type Types = Map<String, Value>;

/// The definition behind a `$ref` and the alternatives (`anyOf`, `oneOf`) of
/// a schema, itself first.
fn alternatives<'a>(types: &'a Types, schema: &'a Value) -> Vec<&'a Value> {
    let mut list = vec![schema];
    let target = schema
        .get("$ref")
        .and_then(Value::as_str)
        .and_then(|r| types.get(r.rsplit('/').next()?));
    let parts = ["anyOf", "oneOf"]
        .into_iter()
        .filter_map(|key| schema.get(key)?.as_array())
        .flatten();
    for next in target.into_iter().chain(parts) {
        list.extend(alternatives(types, next));
    }
    list
}

/// The schema of the property at a dotted key and the object that has it.
fn property<'a>(types: &'a Types, owner: &'a Value, key: &str) -> Option<(&'a Value, &'a Value)> {
    let (first, rest) = match key.split_once('.') {
        Some((first, rest)) => (first, Some(rest)),
        None => (key, None),
    };
    alternatives(types, owner).into_iter().find_map(|object| {
        let schema = object.get("properties")?.get(first)?;
        match rest {
            Some(rest) => property(types, schema, rest),
            None => Some((schema, object)),
        }
    })
}

/// The texts a schema allows (constants of its alternatives; a list, if the
/// variants of the model have no description).
fn constants(types: &Types, schema: &Value) -> Vec<String> {
    let parts = alternatives(types, schema).into_iter();
    let values = parts.flat_map(|part| {
        let list = part.get("enum").and_then(Value::as_array);
        part.get("const")
            .into_iter()
            .chain(list.into_iter().flatten())
    });
    values
        .filter_map(|value| value.as_str().map(String::from))
        .collect()
}

/// Type of a field from its schema; None: a form that no table has.
fn type_of(types: &Types, schema: &Value) -> Option<FieldType> {
    let choices = constants(types, schema);
    if !choices.is_empty() {
        return Some(FieldType::Choice(choices));
    }
    alternatives(types, schema).into_iter().find_map(|part| {
        let name = match part.get("type")? {
            Value::Array(names) => names.iter().find(|n| *n != "null")?.as_str()?,
            name => name.as_str()?,
        };
        match name {
            "string" => Some(FieldType::Text),
            "number" => Some(FieldType::Number),
            "integer" => Some(FieldType::Integer),
            "boolean" => Some(FieldType::Bool),
            "array" => {
                let choices = constants(types, part.get("items")?);
                (!choices.is_empty()).then_some(FieldType::ChoiceList(choices))
            }
            _ => None,
        }
    })
}

/// Type of a field that names definitions of a kind, from its schema.
fn reference_type(types: &Types, schema: &Value, kind: DefinitionKind) -> FieldType {
    if schema.get("additionalProperties").is_some() {
        return FieldType::NumberMap(kind);
    }
    if schema.get("type").is_some_and(|t| t == "array") {
        return FieldType::ReferenceList(kind);
    }
    let mut parts = alternatives(types, schema).into_iter();
    if parts.any(|part| part.get("type").is_some_and(|t| t == "number")) {
        return FieldType::ReferenceOrNumber(kind);
    }
    FieldType::Reference(kind)
}

fn info_of(types: &Types, table: Table, field: &Field) -> Option<FieldInfo> {
    let own = |field_type, optional| FieldInfo {
        field_type,
        optional,
        default: None,
        description: String::new(),
    };
    if !field.forms.is_empty() {
        return Some(own(FieldType::Forms, false));
    }
    if let Some(kind) = table.kind().filter(|_| field.key == table.name_key()) {
        return Some(own(FieldType::Name(kind), false));
    }
    let Some(row_type) = table.row_type() else {
        return (field.key == "value").then(|| own(FieldType::Number, false));
    };
    let (schema, object) = property(types, types.get(row_type)?, field.key)?;
    let reference = REFERENCES
        .iter()
        .find(|(t, key, _)| *t == table && *key == field.key);
    let field_type = match reference {
        Some((_, _, kind)) => reference_type(types, schema, *kind),
        None => type_of(types, schema)?,
    };
    let name = field.key.rsplit('.').next()?;
    let required = object.get("required").and_then(Value::as_array);
    // the forms of a centre of gravity are described at the object
    let mut descriptions = [schema, object].into_iter();
    let description = descriptions.find_map(|s| s.get("description")?.as_str());
    Some(FieldInfo {
        field_type,
        optional: !required.is_some_and(|list| list.iter().any(|r| r == name)),
        default: schema.get("default").cloned(),
        description: description.unwrap_or_default().to_string(),
    })
}

/// Type, default and description of the field with exactly this key; None:
/// the table has no such field.
pub fn info(table: Table, key: &str) -> Option<&'static FieldInfo> {
    static INFO: OnceLock<Vec<(Table, &'static str, FieldInfo)>> = OnceLock::new();
    let all = INFO.get_or_init(|| {
        let schema = super::schema_value();
        let none = Types::new();
        let types = schema["$defs"].as_object().unwrap_or(&none);
        let fields = Table::ALL
            .into_iter()
            .flat_map(|table| all_fields(table).map(move |f| (table, f)));
        fields
            .filter_map(|(table, f)| Some((table, f.key, info_of(types, table, f)?)))
            .collect()
    });
    let mut all = all.iter();
    all.find(|(t, k, _)| *t == table && *k == key)
        .map(|(_, _, info)| info)
}

// ---------------------------------------------------------------------
// reading
// ---------------------------------------------------------------------

/// The map of a table whose rows are entries of one.
fn entries(project: &Project, table: Table) -> Option<&BTreeMap<String, f64>> {
    match table {
        Table::Speeds => Some(&project.speeds_kmh),
        Table::LoadFactors => Some(&project.load_factors),
        _ => None,
    }
}

fn entries_mut(project: &mut Project, table: Table) -> Option<&mut BTreeMap<String, f64>> {
    match table {
        Table::Speeds => Some(&mut project.speeds_kmh),
        Table::LoadFactors => Some(&mut project.load_factors),
        _ => None,
    }
}

/// The rows of a table as objects of the project file; the entries of a map
/// as `{"name": .., "value": ..}`. Without a mass breakdown the tables of it
/// have no rows, without an input of the load generator those of that.
pub fn rows(project: &Project, table: Table) -> Vec<Value> {
    fn objects<T: Serialize>(list: &[T]) -> Vec<Value> {
        let objects = list.iter().map(serde_json::to_value);
        objects
            .map(|o| o.expect("the project serializes"))
            .collect()
    }
    let breakdown = project.mass_breakdown.as_ref();
    match table {
        Table::Points => objects(&project.reference_points),
        Table::Speeds | Table::LoadFactors => {
            let entries = entries(project, table).into_iter().flatten();
            entries
                .map(|(name, value)| json!({ "name": name, "value": value }))
                .collect()
        }
        Table::CgLimits => match &project.cg_limits {
            None => Vec::new(),
            Some(CgLimits::Constant(limits)) => objects(std::slice::from_ref(limits)),
            Some(CgLimits::ByMass(list)) => objects(list),
        },
        Table::MassCases => objects(&project.mass_cases),
        Table::MassSummary => objects(breakdown.map_or(&[], std::slice::from_ref)),
        Table::MassItems => objects(breakdown.map_or(&[], |b| &b.items)),
        Table::Finish => {
            let finish = breakdown.and_then(|b| b.finish.as_ref());
            objects(finish.map_or(&[], std::slice::from_ref))
        }
        Table::LoadSource => vec![json!({ "source": project.load_cases.source })],
        Table::Regulation => objects(regulation(project).map_or(&[], std::slice::from_ref)),
        Table::Engine => objects(engine(project).map_or(&[], std::slice::from_ref)),
        Table::Propeller => {
            let propeller = engine(project).and_then(|e| e.propeller.as_ref());
            objects(propeller.map_or(&[], std::slice::from_ref))
        }
        Table::NoseGear => {
            let gear = regulation(project).and_then(|r| r.nose_gear.as_ref());
            objects(gear.map_or(&[], std::slice::from_ref))
        }
        Table::ConcentratedMasses => {
            let regulation = regulation(project).filter(|_| breakdown.is_none());
            objects(regulation.map_or(&[], |r| &r.concentrated_masses))
        }
        Table::WingCases => objects(&project.load_cases.wing),
        Table::TailCases => objects(&project.load_cases.horizontal_tail),
        Table::FuselageCases => objects(&project.load_cases.fuselage),
    }
}

/// Does the project have the block the table belongs to? The rows of the
/// mass breakdown and the load generator need theirs, see [`rows`].
pub fn has_block(project: &Project, table: Table) -> bool {
    match table {
        Table::MassItems | Table::Finish => project.mass_breakdown.is_some(),
        Table::Engine | Table::NoseGear => regulation(project).is_some(),
        Table::Propeller => engine(project).is_some(),
        Table::ConcentratedMasses => {
            regulation(project).is_some() && project.mass_breakdown.is_none()
        }
        _ => true,
    }
}

/// The input of the load generator.
fn regulation(project: &Project) -> Option<&RegulationLoadInput> {
    project.load_cases.regulation.as_ref()
}

fn engine(project: &Project) -> Option<&EngineInput> {
    regulation(project)?.engine.as_ref()
}

/// The value at a dotted key of a row of [`rows`]; None: absent. The name
/// after the key of a [`FieldType::NumberMap`] can have dots.
pub fn value<'a>(row: &'a Value, key: &str) -> Option<&'a Value> {
    row.get(key).or_else(|| {
        let (first, rest) = key.split_once('.')?;
        value(row.get(first)?, rest)
    })
}

/// Index of the (first) row with a name, e.g. after renaming an entry of a map.
pub fn row_named(project: &Project, table: Table, name: &str) -> Option<usize> {
    rows(project, table)
        .iter()
        .position(|row| value(row, table.name_key()).and_then(Value::as_str) == Some(name))
}

/// The form a row of [`rows`] has the quantity `field` in; None: in none of
/// them (an item without a position) or a plain field.
pub fn form_of(row: &Value, field: &Field) -> Option<&'static Form> {
    let mut entered = field.forms.iter().filter(|f| !f.marker.is_empty());
    entered
        .find(|f| value(row, f.marker).is_some())
        .or_else(|| field.forms.iter().find(|f| f.marker.is_empty()))
}

/// The fields a row of [`rows`] has, those of its forms after the field with
/// the forms. Limits for every mass have no mass.
pub fn fields_of(table: Table, row: &Value) -> Vec<&'static Field> {
    let mut list = Vec::new();
    for field in fields(table) {
        let plain = field.forms.is_empty();
        let required = info(table, field.key).is_some_and(|i| !i.optional);
        if plain && required && value(row, field.key).is_none() {
            continue;
        }
        list.push(field);
        list.extend(form_of(row, field).into_iter().flat_map(|f| f.fields));
    }
    list
}

/// Can the field be absent ([`set`] with null)? Not one that stands for the
/// form of a quantity: without its point an item has no position.
pub fn can_clear(table: Table, key: &str) -> bool {
    let mut forms = fields(table).iter().flat_map(|f| f.forms);
    info(table, key).is_some_and(|i| i.optional) && !forms.any(|form| form.marker == key)
}

/// Path of a field in the project file, as in the messages of the
/// validation. An empty key, or that of a quantity with several forms that is
/// not in the file: the row.
pub fn path(project: &Project, table: Table, row: usize, key: &str) -> String {
    let row_path = match table {
        Table::Points => format!("reference_points[{row}]"),
        Table::Speeds | Table::LoadFactors => {
            let list = match table {
                Table::Speeds => "speeds_kmh",
                _ => "load_factors",
            };
            let names = entries(project, table).and_then(|e| e.keys().nth(row));
            return names.map_or(list.to_string(), |name| format!("{list}.{name}"));
        }
        Table::CgLimits => match &project.cg_limits {
            Some(CgLimits::ByMass(_)) => format!("cg_limits[{row}]"),
            _ => "cg_limits".to_string(),
        },
        Table::MassCases => format!("mass_cases[{row}]"),
        Table::MassSummary => "mass_breakdown".to_string(),
        Table::MassItems => format!("mass_breakdown.items[{row}]"),
        Table::Finish => "mass_breakdown.finish".to_string(),
        Table::LoadSource => "load_cases".to_string(),
        Table::Regulation => "load_cases.regulation".to_string(),
        Table::Engine => "load_cases.regulation.engine".to_string(),
        Table::Propeller => "load_cases.regulation.engine.propeller".to_string(),
        Table::NoseGear => "load_cases.regulation.nose_gear".to_string(),
        Table::ConcentratedMasses => {
            format!("load_cases.regulation.concentrated_masses[{row}]")
        }
        Table::WingCases => format!("load_cases.wing[{row}]"),
        Table::TailCases => format!("load_cases.horizontal_tail[{row}]"),
        Table::FuselageCases => format!("load_cases.fuselage[{row}]"),
    };
    if key.is_empty() || matches!(key, "place" | "extended_place" | "inertia") {
        row_path
    } else {
        format!("{row_path}.{key}")
    }
}

/// A value to choose.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Choice {
    pub value: String,
    /// German label; for a name the name.
    pub label: String,
}

fn choice_label(project: &Project, value: &str) -> &'static str {
    match value {
        "empty" => "Leermasse",
        "payload" => "Zuladung",
        "fuel" => "Kraftstoff",
        "fuselage" => "Rumpf",
        "wing" => "Flügel",
        "horizontal_tail" => project.horizontal_surface_role().label(),
        "vertical_tail" => "Seitenleitwerk",
        "explicit" => "eingegeben",
        "regulation" => "nach Bauvorschrift erzeugt",
        "cs23" => "CS-23 / FAR 23",
        "normal" => "Normalflugzeug",
        "utility" => "Nutzflugzeug",
        "acrobatic" => "Kunstflugzeug",
        _ => "",
    }
}

/// The values a field can have: the keys of a choice (components: those of
/// the project), the names of a reference, the names that can be entries of a
/// [`FieldType::NumberMap`] (loading: payload and fuel items; speeds of a
/// mass case with generated load cases: VA only; mass items: those that can
/// be the engine, the propeller, the main gear). A [`FieldType::ReferenceOrNumber`]
/// takes a number besides. Empty for other fields.
pub fn choices(project: &Project, table: Table, key: &str) -> Vec<Choice> {
    let Some(info) = info(table, key) else {
        return Vec::new();
    };
    let names: Vec<String> = match &info.field_type {
        FieldType::Choice(keys) | FieldType::ChoiceList(keys) => {
            let components = &project.components;
            let exists = |key: &str| match key {
                "horizontal_tail" => components.horizontal_tail.is_some(),
                "vertical_tail" => components.vertical_tail.is_some(),
                "fuselage" => components.fuselage.is_some(),
                _ => true,
            };
            let keys = keys.iter().filter(|key| exists(key));
            let choice = |key: &String| Choice {
                value: key.clone(),
                label: choice_label(project, key).to_string(),
            };
            return keys.map(choice).collect();
        }
        FieldType::NumberMap(DefinitionKind::MassItem) => {
            let items = project.mass_breakdown.iter().flat_map(|b| &b.items);
            let loaded = items.filter(|i| i.category != MassCategory::Empty);
            loaded.map(|i| i.name.clone()).collect()
        }
        FieldType::NumberMap(DefinitionKind::Speed) => {
            if project.load_cases.source == LoadSource::Regulation {
                vec![super::regulation::speed_names::VA.to_string()]
            } else {
                let mut names = names_of(project, DefinitionKind::Speed);
                names.extend(
                    entry_names(project, Table::Speeds)
                        .iter()
                        .map(|n| n.to_string()),
                );
                names
            }
        }
        FieldType::Reference(DefinitionKind::MassItem) => mass_items_for(project, table),
        FieldType::Reference(kind)
        | FieldType::ReferenceOrNumber(kind)
        | FieldType::ReferenceList(kind)
        | FieldType::NumberMap(kind) => names_of(project, *kind),
        _ => Vec::new(),
    };
    let choice = |name: String| Choice {
        label: name.clone(),
        value: name,
    };
    names.into_iter().map(choice).collect()
}

/// The mass items a table of the load generator can name. The generator
/// looks for the propeller and the main gear in the mass breakdown only; it
/// needs the item of a main gear on the fuselage.
fn mass_items_for(project: &Project, table: Table) -> Vec<String> {
    let Some(breakdown) = &project.mass_breakdown else {
        return match table {
            Table::Engine => names_of(project, DefinitionKind::MassItem),
            _ => Vec::new(),
        };
    };
    let fits = |item: &&MassItem| match table {
        Table::Engine => can_be_engine(item),
        Table::NoseGear => {
            item.category == MassCategory::Empty && item.attached_to == MassAttachment::Fuselage
        }
        _ => item.category == MassCategory::Empty,
    };
    let items = breakdown.items.iter().filter(fits);
    items.map(|item| item.name.clone()).collect()
}

/// The names a reference to a kind can have.
fn names_of(project: &Project, kind: DefinitionKind) -> Vec<String> {
    let options = definition_edit::options(project, kind).into_iter();
    options.map(|option| option.name).collect()
}

/// What uses the name of a row; empty for a row without a name.
pub fn uses(project: &Project, table: Table, row: usize) -> Vec<Reference> {
    match (table.kind(), name_of(project, table, row)) {
        (Some(kind), Some(name)) => definition_edit::used_by(project, kind, &name),
        _ => Vec::new(),
    }
}

/// How the load generator reads a speed or load factor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GeneratorUse {
    /// Without it the computation stops.
    Required,
    /// Without it the cases or gust lines at this speed are left out.
    IfPresent,
    /// The VA of a mass case: without it the VA of the aircraft holds.
    ReplacesAircraftSpeed,
}

/// Does the load generator read the speed or load factor of a row, or the
/// speed of a mass case with the key "speeds_kmh.VA"? To be said before it is
/// deleted: it is no reference, [`uses`] does not have it. None: not read, or
/// the load cases are entered.
pub fn generator_use(
    project: &Project,
    table: Table,
    row: usize,
    key: &str,
) -> Option<GeneratorUse> {
    let input = regulation(project)?;
    if project.load_cases.source != LoadSource::Regulation {
        return None;
    }
    let with_flaps = input.wing.flap_distribution.is_some();
    let own_va = |case: &MassCase| case.speeds_kmh.contains_key(speed_names::VA);
    let required = match table {
        Table::Speeds => match name_of(project, table, row)?.as_str() {
            speed_names::VC | speed_names::VD => true,
            speed_names::VA => !project.mass_cases.iter().all(own_va),
            speed_names::VF => with_flaps,
            speed_names::VB => return Some(GeneratorUse::IfPresent),
            speed_names::VMC if engine_on_wing(project) => return Some(GeneratorUse::IfPresent),
            _ => false,
        },
        Table::LoadFactors => match name_of(project, table, row)?.as_str() {
            load_factor_names::MANEUVER_POSITIVE | load_factor_names::MANEUVER_NEGATIVE => true,
            load_factor_names::FLAPS_POSITIVE => with_flaps,
            _ => false,
        },
        Table::MassCases => {
            let is_va = key.strip_prefix("speeds_kmh.") == Some(speed_names::VA);
            if !is_va || !own_va(project.mass_cases.get(row)?) {
                return None;
            }
            if project.speeds_kmh.contains_key(speed_names::VA) {
                return Some(GeneratorUse::ReplacesAircraftSpeed);
            }
            true
        }
        _ => false,
    };
    required.then_some(GeneratorUse::Required)
}

fn name_of(project: &Project, table: Table, row: usize) -> Option<String> {
    let rows = rows(project, table);
    let name = value(rows.get(row)?, table.name_key())?.as_str()?;
    Some(name.to_string())
}

/// Values that load but are not usable yet, with the path of the field; for
/// display. An engine without power (a new one) computes without its torque.
/// A title of an entered load case that is too long for the decks stops the
/// computation, which does not shorten it; [`definition_edit::rename`]
/// refuses one, so it can only come from the file.
pub fn hints(project: &Project) -> Vec<InputError> {
    let mut hints = Vec::new();
    if engine(project).is_some_and(|e| e.power_kw == 0.0) {
        hints.push(InputError::new(
            path(project, Table::Engine, 0, "power_kw"),
            "Leistung fehlt: Mit 0 kW fehlt das Triebwerksmoment in den Lasten",
        ));
    }
    for table in Table::LOAD_CASES {
        let Some(limit) = table.max_title_length() else {
            continue;
        };
        for row in 0..rows(project, table).len() {
            let title = name_of(project, table, row).unwrap_or_default();
            let length = title.chars().count();
            if length > limit {
                hints.push(InputError::new(
                    path(project, table, row, table.name_key()),
                    format!(
                        "Titel mit {length} Zeichen, möglich sind höchstens {limit}: Er wird \
                         nicht gekürzt, die Berechnung bricht mit einem Fehler ab"
                    ),
                ));
            }
        }
    }
    hints
}

// ---------------------------------------------------------------------
// changing a value
// ---------------------------------------------------------------------

/// Changes the JSON object of an item and reads it back; None: `change` or
/// the model refuses, the item is unchanged.
fn change_object<T: Serialize + DeserializeOwned>(
    item: &mut T,
    change: impl FnOnce(&mut Value) -> Option<()>,
) -> Option<()> {
    let mut object = serde_json::to_value(&*item).ok()?;
    change(&mut object)?;
    *item = serde_json::from_value(object).ok()?;
    Some(())
}

/// [`change_object`] of a row.
fn change_row(
    project: &mut Project,
    table: Table,
    row: usize,
    change: impl FnOnce(&mut Value) -> Option<()>,
) -> Option<()> {
    let breakdown = project.mass_breakdown.as_mut();
    match table {
        Table::Points => change_object(project.reference_points.get_mut(row)?, change),
        Table::MassCases => change_object(project.mass_cases.get_mut(row)?, change),
        Table::MassItems => change_object(breakdown?.items.get_mut(row)?, change),
        Table::Finish if row == 0 => change_object(breakdown?.finish.as_mut()?, change),
        Table::MassSummary if row == 0 => change_object(breakdown?, change),
        Table::CgLimits => match project.cg_limits.as_mut()? {
            CgLimits::Constant(limits) if row == 0 => change_object(limits, change),
            CgLimits::Constant(_) => None,
            CgLimits::ByMass(list) => change_object(list.get_mut(row)?, change),
        },
        Table::Speeds | Table::LoadFactors => {
            let entry = entries_mut(project, table)?.values_mut().nth(row)?;
            let mut object = json!({ "value": *entry });
            change(&mut object)?;
            *entry = object.get("value")?.as_f64()?;
            Some(())
        }
        Table::ConcentratedMasses => {
            let masses = &mut project.load_cases.regulation.as_mut()?.concentrated_masses;
            change_object(masses.get_mut(row).filter(|_| breakdown.is_none())?, change)
        }
        Table::WingCases => change_object(project.load_cases.wing.get_mut(row)?, change),
        Table::TailCases => change_object(project.load_cases.horizontal_tail.get_mut(row)?, change),
        Table::FuselageCases => change_object(project.load_cases.fuselage.get_mut(row)?, change),
        Table::Regulation | Table::Engine | Table::Propeller | Table::NoseGear if row == 0 => {
            let regulation = project.load_cases.regulation.as_mut()?;
            match table {
                Table::Regulation => change_object(regulation, change),
                Table::Engine => change_object(regulation.engine.as_mut()?, change),
                Table::Propeller => {
                    change_object(regulation.engine.as_mut()?.propeller.as_mut()?, change)
                }
                _ => change_object(regulation.nose_gear.as_mut()?, change),
            }
        }
        // the source has its own function
        Table::LoadSource
        | Table::Regulation
        | Table::Engine
        | Table::Propeller
        | Table::NoseGear
        | Table::Finish
        | Table::MassSummary => None,
    }
}

/// Writes a value at a dotted key; null removes it.
fn put(object: &mut Value, key: &str, new: Value) -> Option<()> {
    let object = object.as_object_mut()?;
    match key.split_once('.') {
        Some((first, rest)) => put(object.get_mut(first)?, rest, new),
        None if new.is_null() => {
            object.remove(key);
            Some(())
        }
        None => {
            object.insert(key.to_string(), new);
            Some(())
        }
    }
}

/// Sets a field of a row; null removes an optional one (back to its default)
/// or an entry of a [`FieldType::NumberMap`], a blank optional text too.
/// False, with the project unchanged: the row does not have the field (in its
/// present form), the value does not fit or names nothing. The name of the
/// row and the form of a quantity have their own functions
/// ([`definition_edit::rename`], [`set_form`]). The source of the load cases
/// is set as by [`set_load_source`], but not if that deletes entered cases.
pub fn set(project: &mut Project, table: Table, row: usize, key: &str, new: Value) -> bool {
    set_value(project, table, row, key, new).is_some()
}

fn set_value(
    project: &mut Project,
    table: Table,
    row: usize,
    key: &str,
    mut new: Value,
) -> Option<()> {
    let present = rows(project, table);
    let present = present.get(row)?;
    // the field itself or the map with the entry `key`
    let (field, entry) = fields_of(table, present).into_iter().find_map(|f| {
        if f.key == key {
            return Some((f, None));
        }
        let entry = key.strip_prefix(f.key)?.strip_prefix('.')?;
        let info = info(table, f.key)?;
        matches!(info.field_type, FieldType::NumberMap(_)).then_some((f, Some(entry)))
    })?;
    let info = info(table, field.key)?;
    if let Some(entry) = entry {
        let known = value(present, field.key).is_some_and(|map| map.get(entry).is_some())
            || choices(project, table, field.key)
                .iter()
                .any(|c| c.value == entry);
        if entry.is_empty() || !known || !(new.is_number() || new.is_null()) {
            return None;
        }
        return change_row(project, table, row, |object| {
            let map = object.as_object_mut()?.entry(field.key);
            let map = map.or_insert_with(|| json!({})).as_object_mut()?;
            if new.is_null() {
                map.remove(entry);
            } else {
                map.insert(entry.to_string(), new);
            }
            Some(())
        });
    }
    if table == Table::LoadSource {
        let source = serde_json::from_value(new).ok()?;
        let deletes = source == LoadSource::Regulation && has_entered_cases(project);
        return (!deletes && set_load_source(project, source)).then_some(());
    }
    let blank = new.as_str().is_some_and(|text| text.trim().is_empty());
    // a blank text of the file is written back as it is
    if info.optional && blank && value(present, key) != Some(&new) {
        new = Value::Null;
    }
    let known = |name: &Value| {
        let choices = choices(project, table, key);
        choices.iter().any(|c| *name == c.value.as_str())
    };
    let fits = match &info.field_type {
        FieldType::Name(_) | FieldType::Forms | FieldType::NumberMap(_) => false,
        _ if new.is_null() => can_clear(table, key),
        FieldType::Reference(_) => known(&new),
        FieldType::ReferenceOrNumber(_) => new.is_number() || known(&new),
        FieldType::ReferenceList(_) => new.as_array().is_some_and(|list| list.iter().all(known)),
        FieldType::Text => new.is_string(),
        FieldType::Number => new.is_number(),
        FieldType::Integer => new.is_u64(),
        FieldType::Bool => new.is_boolean(),
        // the model knows the keys
        FieldType::Choice(_) | FieldType::ChoiceList(_) => true,
    };
    if !fits {
        return None;
    }
    let y_beside_point =
        table == Table::MassItems && key == "position.y_m" && value(present, "at").is_some();
    change_row(project, table, row, |object| {
        if y_beside_point {
            // x and z come from the point, only y is entered
            let y = new.as_f64().filter(|y| *y != 0.0);
            let position = y.map_or(Value::Null, |y| json!({ "x_m": 0.0, "y_m": y }));
            return put(object, "position", position);
        }
        put(object, key, new)
    })
}

// ---------------------------------------------------------------------
// forms
// ---------------------------------------------------------------------

/// The derived quantities of the project as it is now.
fn derived(project: &Project) -> Derived {
    let fraction = super::params(project).model.neutral_point_chord_fraction;
    derive(project, fraction)
}

fn round_coordinate(x: f64) -> f64 {
    round_decimals(x, COORDINATE_DECIMALS)
}

/// Gives a quantity of a row another of its [`Field::forms`]. A centre of
/// gravity and the inertia of a cuboid keep their value (rounded); a position
/// goes from a point to its coordinates and from coordinates to the nearest
/// point. The products of inertia of a tensor have no cuboid. A centre of
/// gravity that was not entered starts with the computed one. The flap in
/// fast flight starts with the first distribution of a flap that is turned up,
/// from the largest VA on. False: no such form or no value to start with; the
/// project is unchanged then.
pub fn set_form(project: &mut Project, table: Table, row: usize, key: &str, form: &str) -> bool {
    change_form(project, table, row, key, form).is_some()
}

fn change_form(
    project: &mut Project,
    table: Table,
    row: usize,
    key: &str,
    form: &str,
) -> Option<()> {
    let field = fields(table).iter().find(|f| f.key == key)?;
    if !field.forms.iter().any(|f| f.key == form) {
        return None;
    }
    let present = rows(project, table);
    let present = present.get(row)?;
    if form_of(present, field).is_some_and(|f| f.key == form) {
        return Some(());
    }
    if table == Table::MassItems {
        let derived = derived(project);
        let item = project.mass_breakdown.as_mut()?.items.get_mut(row)?;
        return match key {
            "place" => set_place(item, form, &derived),
            "extended_place" => {
                item.extended_position = match form {
                    FORM_NONE => None,
                    _ => Some(coordinates(item, &derived)?),
                };
                Some(())
            }
            _ => {
                set_inertia_form(item, form);
                Some(())
            }
        };
    }
    let new = if form == FORM_NONE {
        Value::Null
    } else if key == HIGH_SPEED_FLAP {
        serde_json::to_value(turned_up_flap(project)?).ok()?
    } else {
        // a centre of gravity
        let derived = derived(project);
        let entered = value(present, key).cloned();
        let entered = entered.and_then(|p| serde_json::from_value::<CgPosition>(p).ok());
        let x_m = match (entered, table) {
            (Some(position), _) => derived.cg_x_m(position),
            (None, Table::MassCases) => derived.mass_cases.get(row)?.cg_x_m,
            (None, _) => derived.mass_breakdown.as_ref()?.empty_cg_m?[0],
        };
        let position = match form {
            FORM_X => CgPosition::XM(round_coordinate(x_m)),
            _ => CgPosition::MacPct(round_decimals(derived.mac_pct(x_m), MAC_PCT_DECIMALS)),
        };
        // null for a number that is not finite: refused by the model
        serde_json::to_value(position).ok()?
    };
    change_row(project, table, row, |object| put(object, key, new))
}

/// The start of the flap in fast flight ([`set_form`]).
fn turned_up_flap(project: &Project) -> Option<HighSpeedFlap> {
    let input = &regulation(project)?.wing;
    let ailerons = [
        &input.aileron_va_distribution,
        &input.aileron_vd_distribution,
    ];
    let wing = &project.components.wing;
    let symmetric = |name: &str| {
        let mut surfaces = wing.control_surfaces.iter();
        surfaces.any(|s| s.name == name && s.motion == SurfaceMotion::Symmetric)
    };
    let mut distributions = wing.alpha_distributions.iter();
    let flap = distributions.find(|d| {
        let surfaces = d.control_surface.as_ref().map(SurfaceNames::names);
        d.effective_angle_deg.is_some_and(|angle| angle < 0.0)
            && surfaces.is_some_and(|names| names.iter().all(|name| symmetric(name)))
            && !ailerons.contains(&&Some(d.name.clone()))
    })?;
    let cases = project.mass_cases.iter();
    let va_kmh = largest(cases.filter_map(|c| c.speeds_kmh.get(speed_names::VA).copied()));
    (va_kmh > 0.0).then(|| HighSpeedFlap {
        distribution: flap.name.clone(),
        above_speed_kmh: va_kmh,
    })
}

/// The position of an item in flight as coordinates.
fn coordinates(item: &MassItem, derived: &Derived) -> Option<ItemPosition> {
    let position = item_position(item, derived)?;
    if !position.iter().all(|x| x.is_finite()) {
        return None;
    }
    let [x_m, y_m, z_m] = position.map(round_coordinate);
    Some(ItemPosition { x_m, y_m, z_m })
}

/// An item without a position starts at the wing neutral point.
fn set_place(item: &mut MassItem, form: &str, derived: &Derived) -> Option<()> {
    let present = coordinates(item, derived);
    if form == FORM_COORDINATES {
        let start = derived.points.get(point_names::WING_NEUTRAL_POINT);
        let start = start.map(|p| ItemPosition {
            x_m: round_coordinate(p.x_m),
            y_m: 0.0,
            z_m: round_coordinate(p.z_m),
        });
        item.position = Some(present.or(start)?);
        item.at = None;
        return Some(());
    }
    let nearest = present.and_then(|from| {
        let distance = |p: &NamedPoint| (p.x_m - from.x_m).hypot(p.z_m - from.z_m);
        let points = derived.points.iter();
        points.min_by(|a, b| distance(a.1).total_cmp(&distance(b.1)))
    });
    let name = nearest.map_or(point_names::WING_NEUTRAL_POINT, |(name, _)| name);
    item.at = Some(name.to_string());
    // x and z come from the point
    item.position = present.filter(|p| p.y_m != 0.0).map(|p| ItemPosition {
        x_m: 0.0,
        y_m: p.y_m,
        z_m: 0.0,
    });
    Some(())
}

/// Without an inertia the new form has zeros: still a point mass.
fn set_inertia_form(item: &mut MassItem, form: &str) {
    let [[xx, xy, xz], [_, yy, yz], [_, _, zz]] = item_inertia(item, item.mass_kg);
    let had_inertia = item.inertia_box.is_some() || item.inertia_kg_m2.is_some();
    (item.inertia_box, item.inertia_kg_m2) = (None, None);
    match form {
        FORM_BOX => {
            // I_xx + I_yy - I_zz = m l_z^2 / 6 and cyclic
            let edge = |sum: f64| {
                let square = sum * CUBOID_INERTIA_DIVISOR / 2.0 / item.mass_kg;
                if had_inertia && square > 0.0 && square.is_finite() {
                    round_coordinate(square.sqrt())
                } else {
                    0.0
                }
            };
            item.inertia_box = Some(InertiaBox {
                x_m: edge(yy + zz - xx),
                y_m: edge(xx + zz - yy),
                z_m: edge(xx + yy - zz),
            });
        }
        FORM_TENSOR => {
            item.inertia_kg_m2 = Some(InertiaTensor {
                xx,
                yy,
                zz,
                xy,
                xz,
                yz,
            });
        }
        _ => {}
    }
}

fn has_entered_cases(project: &Project) -> bool {
    let cases = &project.load_cases;
    !(cases.wing.is_empty() && cases.horizontal_tail.is_empty() && cases.fuselage.is_empty())
}

/// Sets where the load cases come from. Generated cases exclude entered ones:
/// the entered lists are DELETED, so ask first if [`rows`] has any (environments
/// and stiffness targets with their titles then name nothing). A missing input
/// of the generator is created as by [`add`]; entered cases do not start with
/// the generated ones, and the input of the generator stays. False: the input
/// cannot be created; the project is unchanged then.
pub fn set_load_source(project: &mut Project, source: LoadSource) -> bool {
    if source == LoadSource::Regulation {
        if regulation(project).is_none() && add(project, Table::Regulation).is_none() {
            return false;
        }
        let cases = &mut project.load_cases;
        cases.wing.clear();
        cases.horizontal_tail.clear();
        cases.fuselage.clear();
    }
    project.load_cases.source = source;
    true
}

/// How the centre-of-gravity limits are entered.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CgLimitsForm {
    /// No limits.
    None,
    /// One pair for every mass.
    Constant,
    /// Pairs by mass.
    ByMass,
}

impl CgLimitsForm {
    pub const ALL: [Self; 3] = [Self::None, Self::Constant, Self::ByMass];

    /// German label.
    pub fn label(self) -> &'static str {
        match self {
            Self::None => "nicht angegeben",
            Self::Constant => "für alle Massen gleich",
            Self::ByMass => "je Masse",
        }
    }
}

pub fn cg_limits_form(project: &Project) -> CgLimitsForm {
    match &project.cg_limits {
        None => CgLimitsForm::None,
        Some(CgLimits::Constant(_)) => CgLimitsForm::Constant,
        Some(CgLimits::ByMass(_)) => CgLimitsForm::ByMass,
    }
}

/// Changes the form of the centre-of-gravity limits. New limits start with
/// the range of the mass cases, outward to whole % MAC. One pair becomes the
/// pair of the largest mass, which holds for every mass too; of pairs by mass
/// the outermost limits stay. False: no centre of gravity to start with; the
/// project is unchanged then.
pub fn set_cg_limits_form(project: &mut Project, form: CgLimitsForm) -> bool {
    if cg_limits_form(project) == form {
        return true;
    }
    if form == CgLimitsForm::None {
        project.cg_limits = None;
        return true;
    }
    let Some(pair) = constant_limits(project) else {
        return false;
    };
    project.cg_limits = Some(match form {
        CgLimitsForm::ByMass => CgLimits::ByMass(vec![CgLimitPoint {
            mass_kg: largest(project.mass_cases.iter().map(|c| c.mass_kg)),
            forward: pair.forward,
            aft: pair.aft,
        }]),
        _ => CgLimits::Constant(pair),
    });
    true
}

fn largest(masses: impl Iterator<Item = f64>) -> f64 {
    masses.fold(0.0, f64::max)
}

/// The present limits as one pair, else the range of the mass cases.
fn constant_limits(project: &Project) -> Option<ConstantCgLimits> {
    if let Some(CgLimits::Constant(pair)) = &project.cg_limits {
        return Some(*pair);
    }
    let derived = derived(project);
    if let Some(CgLimits::ByMass(list)) = &project.cg_limits {
        let by_x = |a: &CgPosition, b: &CgPosition| {
            let (a, b) = (derived.cg_x_m(*a), derived.cg_x_m(*b));
            a.total_cmp(&b)
        };
        let forward = list.iter().map(|p| p.forward).min_by(by_x);
        let aft = list.iter().map(|p| p.aft).max_by(by_x);
        if let (Some(forward), Some(aft)) = (forward, aft) {
            return Some(ConstantCgLimits { forward, aft });
        }
    }
    let cases = derived.mass_cases.iter().map(|c| c.cg_mac_pct);
    let cases: Vec<f64> = cases.filter(|pct| pct.is_finite()).collect();
    let forward = cases.iter().copied().reduce(f64::min)?;
    let aft = cases.iter().copied().reduce(f64::max)?;
    Some(ConstantCgLimits {
        forward: CgPosition::MacPct(forward.floor()),
        aft: CgPosition::MacPct(aft.ceil()),
    })
}

// ---------------------------------------------------------------------
// rows
// ---------------------------------------------------------------------

/// The fixed names of the program that an entry of a map does not have yet,
/// to be offered for [`add_entry`].
pub fn entry_names(project: &Project, table: Table) -> Vec<&'static str> {
    let Some(kind) = table.kind().filter(|_| table.is_map()) else {
        return Vec::new();
    };
    let taken = definition_edit::names(project, kind);
    let mut names = definition_edit::fixed_names(project, kind);
    names.retain(|name| !taken.contains(name));
    names
}

/// Adds an entry of a map ([`Table::is_map`]); its row. None: the name is
/// blank or taken (a speed also by a mass case), the value not finite, or the
/// table is no map.
pub fn add_entry(project: &mut Project, table: Table, name: &str, value: f64) -> Option<usize> {
    let kind = table.kind().filter(|_| table.is_map())?;
    let name = name.trim();
    let taken = definition_edit::names(project, kind).contains(&name);
    if name.is_empty() || taken || !value.is_finite() {
        return None;
    }
    entries_mut(project, table)?.insert(name.to_string(), value);
    row_named(project, table, name)
}

/// Adds a row; its index. It changes no result by itself where that is
/// possible: an item without mass, a finish without mass, limits that follow
/// the present ones. A new mass breakdown starts with an assumed empty mass
/// (said in its note) and takes over the concentrated masses of the load
/// generator as items. A new mass case has the empty mass and no loading,
/// without a breakdown mass and centre of gravity of the first one.
///
/// The input of the load generator starts with the twist in every case, the
/// strictest category whose load factor the project has and the elevator angle
/// of the thin airfoil; flap and aileron cases need their distributions. A new
/// engine is the heaviest item it can be, without power, speed and number of
/// cylinders, a propeller has no diameter: the computation stops until they
/// are entered. The nose gear starts with the two lowest points. A new load
/// case is level flight or has no load; there is none beside generated cases.
///
/// None: the table has its only row, is a map or has nothing to start with.
pub fn add(project: &mut Project, table: Table) -> Option<usize> {
    match table {
        Table::Speeds | Table::LoadFactors => None,
        Table::Points => {
            let derived = derived(project);
            let start = derived.points.get(point_names::WING_NEUTRAL_POINT)?;
            let name = definition_edit::free_name(project, DefinitionKind::Point, NEW_POINT_NAME);
            project.reference_points.push(ReferencePoint {
                name,
                label: None,
                x_m: round_coordinate(start.x_m),
                z_m: round_coordinate(start.z_m),
            });
            Some(project.reference_points.len() - 1)
        }
        Table::MassCases => {
            let name = new_mass_case_name(project);
            let empty = project.mass_breakdown.as_ref().map(|b| b.empty_mass_kg);
            let (mass_kg, cg) = match empty {
                Some(mass_kg) => (mass_kg, None),
                None => {
                    let first = project.mass_cases.first()?;
                    (first.mass_kg, first.cg)
                }
            };
            project.mass_cases.push(MassCase {
                name,
                title: None,
                mass_kg,
                fuel_kg: 0.0,
                cg,
                loading_kg: BTreeMap::new(),
                speeds_kmh: BTreeMap::new(),
            });
            Some(project.mass_cases.len() - 1)
        }
        Table::MassItems => {
            let name = definition_edit::free_name(project, DefinitionKind::MassItem, NEW_ITEM_NAME);
            let items = &mut project.mass_breakdown.as_mut()?.items;
            let at = point_names::WING_NEUTRAL_POINT.to_string();
            items.push(empty_fuselage_item(name, 0.0, Some(at), None));
            Some(items.len() - 1)
        }
        Table::Finish => {
            let finish = &mut project.mass_breakdown.as_mut()?.finish;
            if finish.is_some() {
                return None;
            }
            *finish = Some(Finish {
                label: None,
                areal_mass_kg_per_m2: 0.0,
                components: Vec::new(),
                source: None,
                note: None,
            });
            Some(0)
        }
        Table::MassSummary => add_breakdown(project),
        Table::CgLimits => add_cg_limits(project),
        Table::LoadSource => None,
        Table::Regulation => add_regulation(project),
        Table::Engine => {
            let mass = heaviest_engine_item(project)?;
            let engine = &mut project.load_cases.regulation.as_mut()?.engine;
            if engine.is_some() {
                return None;
            }
            *engine = Some(EngineInput {
                mass,
                power_kw: 0.0,
                propeller_rpm: 0.0,
                takeoff_power_kw: None,
                takeoff_propeller_rpm: None,
                cylinders: CYLINDERS_TO_ENTER,
                stoppage_torque_n_m: None,
                axis_toe_deg: None,
                propeller: None,
            });
            Some(0)
        }
        Table::Propeller => {
            let engine = project.load_cases.regulation.as_mut()?.engine.as_mut()?;
            if engine.propeller.is_some() {
                return None;
            }
            engine.propeller = Some(PropellerInput {
                diameter_m: 0.0,
                mass: None,
                windmilling_drag_thrust_ratio: None,
                blades: None,
                efficiency: None,
                disc_x_m: None,
                axis_z_m: None,
            });
            Some(0)
        }
        Table::NoseGear => add_nose_gear(project),
        Table::ConcentratedMasses => {
            if project.mass_breakdown.is_some() {
                return None;
            }
            let name = definition_edit::free_name(project, DefinitionKind::MassItem, NEW_ITEM_NAME);
            let masses = &mut project.load_cases.regulation.as_mut()?.concentrated_masses;
            masses.push(ConcentratedMass {
                name,
                mass_kg: 0.0,
                at: ValueRef::Name(point_names::WING_NEUTRAL_POINT.into()),
            });
            Some(masses.len() - 1)
        }
        Table::WingCases | Table::TailCases | Table::FuselageCases => add_load_case(project, table),
    }
}

/// The wing distributions of every load case: the symmetric polygons (twist).
fn twist_distributions(project: &Project) -> Vec<String> {
    let distributions = project.components.wing.alpha_distributions.iter();
    let twist =
        distributions.filter(|d| d.points.is_some() && d.symmetry != Some(Symmetry::Antisymmetric));
    twist.map(|d| d.name.clone()).collect()
}

fn add_regulation(project: &mut Project) -> Option<usize> {
    if regulation(project).is_some() {
        return None;
    }
    let load_factors = &project.load_factors;
    let entered = load_factors.get(load_factor_names::MANEUVER_POSITIVE);
    let entered = entered.copied().unwrap_or(0.0);
    let mass_kg = largest(project.mass_cases.iter().map(|c| c.mass_kg));
    let strictest = [AirplaneCategory::Acrobatic, AirplaneCategory::Utility]
        .into_iter()
        .find(|c| entered >= cs23::minimum_positive_load_factor(*c, mass_kg));
    let elevator_deg = elevator_start_deg(project)?;
    project.load_cases.regulation = Some(RegulationLoadInput {
        code: AirworthinessCode::Cs23,
        category: strictest.unwrap_or(AirplaneCategory::Normal),
        wing: RegulationWingInput {
            base_distributions: twist_distributions(project),
            flap_distribution: None,
            high_speed_flap: None,
            aileron_va_distribution: None,
            aileron_vd_distribution: None,
        },
        elevator_full_effective_deg: round_decimals(elevator_deg, ANGLE_DECIMALS),
        max_operating_altitude_m: None,
        pitch_gyration_ratio: NEW_PITCH_GYRATION_RATIO,
        yaw_gyration_ratio: NEW_YAW_GYRATION_RATIO,
        fin_aspect_ratio_factor: None,
        downwash_factor: None,
        vertical_tail_center_of_pressure_height_m: None,
        concentrated_masses: Vec::new(),
        engine: None,
        nose_gear: None,
        landing_inertia_load_factor: None,
        landing_mass_kg: None,
    });
    Some(0)
}

fn heaviest_engine_item(project: &Project) -> Option<String> {
    let choices = mass_items_for(project, Table::Engine);
    let items = project.mass_breakdown.iter().flat_map(|b| &b.items);
    let items = items.map(|i| (&i.name, i.mass_kg));
    let concentrated = regulation(project)?.concentrated_masses.iter();
    let masses = items.chain(concentrated.map(|m| (&m.name, m.mass_kg)));
    let masses = masses.filter(|(name, _)| choices.contains(*name));
    let heaviest = masses.max_by(|a, b| a.1.total_cmp(&b.1))?;
    Some(heaviest.0.clone())
}

/// The wheels stand on the ground: the two lowest entered points.
fn add_nose_gear(project: &mut Project) -> Option<usize> {
    if regulation(project)?.nose_gear.is_some() {
        return None;
    }
    let mut points: Vec<&ReferencePoint> = project.reference_points.iter().collect();
    points.sort_by(|a, b| a.z_m.total_cmp(&b.z_m));
    points.truncate(2);
    points.sort_by(|a, b| a.x_m.total_cmp(&b.x_m));
    let [nose, main] = points[..] else {
        return None;
    };
    let gear = NoseGearInput {
        wheel: nose.name.clone(),
        main_gear: main.name.clone(),
        main_gear_mass: None,
    };
    project.load_cases.regulation.as_mut()?.nose_gear = Some(gear);
    Some(0)
}

/// A free title for a load case of the table, as long as it can have.
fn free_title(project: &Project, table: Table, base: &str) -> String {
    let limit = table.max_title_length().unwrap_or(usize::MAX);
    definition_edit::free_name_within(project, DefinitionKind::LoadCaseTitle, base, limit)
}

fn add_load_case(project: &mut Project, table: Table) -> Option<usize> {
    if project.load_cases.source == LoadSource::Regulation {
        return None;
    }
    let title = free_title(project, table, NEW_LOAD_CASE_TITLE);
    if table == Table::FuselageCases {
        let fuselage = project.components.fuselage.as_ref()?;
        let segment = fuselage.segments.first()?.name.clone();
        let at = match project.components.horizontal_tail {
            Some(_) => point_names::HORIZONTAL_TAIL_NEUTRAL_POINT,
            None => point_names::WING_NEUTRAL_POINT,
        };
        project.load_cases.fuselage.push(FuselageLoadCase {
            segment,
            title,
            vertical_force_n: 0.0,
            horizontal_force_n: 0.0,
            torsion_moment_n_m: 0.0,
            vertical_force_at: ValueRef::Name(at.into()),
            horizontal_force_at: None,
        });
        return Some(project.load_cases.fuselage.len() - 1);
    }
    let mass_case = project.mass_cases.first()?.name.clone();
    // the cruising speed, else one that the mass case has
    let names = std::iter::once(speed_names::VC.to_string());
    let names = names.chain(names_of(project, DefinitionKind::Speed));
    let mut speeds = names.map(ValueRef::Name);
    let speed = speeds.find(|speed| resolve_speed(project, 0, speed, "").is_ok())?;
    if table == Table::WingCases {
        let distributions = twist_distributions(project);
        project.load_cases.wing.push(WingLoadCase {
            title,
            mass_case,
            load_factor: ValueRef::Value(NEW_CASE_LOAD_FACTOR),
            speed,
            distributions,
            tail_correction: false,
        });
        return Some(project.load_cases.wing.len() - 1);
    }
    // the loads of a V-tail are always generated
    let tail = project.components.horizontal_tail.as_ref();
    tail.filter(|tail| !tail.role.is_v_tail())?;
    project.load_cases.horizontal_tail.push(TailLoadCase {
        title,
        mass_case,
        speed,
        tail_load_n: 0.0,
        elevator_effective_deg: 0.0,
        new_block: false,
    });
    Some(project.load_cases.horizontal_tail.len() - 1)
}

fn empty_fuselage_item(
    name: String,
    mass_kg: f64,
    at: Option<String>,
    position: Option<ItemPosition>,
) -> MassItem {
    MassItem {
        name,
        label: None,
        category: MassCategory::Empty,
        mass_kg,
        attached_to: MassAttachment::Fuselage,
        at,
        position,
        mirrored: false,
        extended_position: None,
        inertia_kg_m2: None,
        inertia_box: None,
        source: None,
        note: None,
    }
}

/// The first free capital letter: the titles of the generated load cases
/// contain the name and have a limited length.
fn new_mass_case_name(project: &Project) -> String {
    let letter = ('A'..='Z').map(String::from).find(|letter| {
        let mut cases = project.mass_cases.iter();
        !cases.any(|c| c.name == *letter)
    });
    letter.unwrap_or_else(|| {
        definition_edit::free_name(project, DefinitionKind::MassCase, NEW_MASS_CASE_NAME)
    })
}

fn add_breakdown(project: &mut Project) -> Option<usize> {
    // the derived fuselage structure needs the outline
    if project.mass_breakdown.is_some() || project.components.fuselage.is_none() {
        return None;
    }
    let empty = project.mass_cases.iter().map(|c| c.mass_kg - c.fuel_kg);
    let empty_mass_kg = largest(empty);
    if empty_mass_kg <= 0.0 {
        return None;
    }
    let concentrated = project.load_cases.regulation.as_mut();
    let concentrated = concentrated.map(|r| std::mem::take(&mut r.concentrated_masses));
    let item = |mass: ConcentratedMass| {
        let (at, position) = match mass.at {
            ValueRef::Name(point) => (Some(point), None),
            ValueRef::Value(x_m) => {
                let position = ItemPosition {
                    x_m,
                    y_m: 0.0,
                    z_m: 0.0,
                };
                (None, Some(position))
            }
        };
        empty_fuselage_item(mass.name, mass.mass_kg, at, position)
    };
    project.mass_breakdown = Some(MassBreakdown {
        empty_mass_kg,
        source: None,
        note: Some(NEW_EMPTY_MASS_NOTE.into()),
        empty_cg: None,
        items: concentrated.into_iter().flatten().map(item).collect(),
        finish: None,
    });
    Some(0)
}

/// Another pair of limits by mass: at the mass of a mass case without one,
/// else at half the smallest mass, with the limits that hold there now.
fn add_cg_limits(project: &mut Project) -> Option<usize> {
    if project.cg_limits.is_none() {
        return set_cg_limits_form(project, CgLimitsForm::Constant).then_some(0);
    }
    let Some(CgLimits::ByMass(list)) = &project.cg_limits else {
        return None;
    };
    if list.is_empty() {
        project.cg_limits = None;
        return set_cg_limits_form(project, CgLimitsForm::ByMass).then_some(0);
    }
    let taken = |mass_kg: &f64| list.iter().any(|p| p.mass_kg == *mass_kg);
    let smallest = list.iter().map(|p| p.mass_kg).fold(f64::INFINITY, f64::min);
    let mut masses = project.mass_cases.iter().map(|c| c.mass_kg);
    let mass_kg = masses
        .find(|mass| !taken(mass))
        .or_else(|| Some(smallest / 2.0).filter(|mass| !taken(mass)))?;
    let derived = derived(project);
    let envelope = derived.cg_limits.as_ref()?;
    // a limit that is entered in % MAC everywhere is so in the new pair too
    let in_x = |p: &CgPosition| matches!(p, CgPosition::XM(_));
    let position = |x_m: f64, by_x: bool| match by_x {
        true => CgPosition::XM(round_coordinate(x_m)),
        false => CgPosition::MacPct(round_decimals(derived.mac_pct(x_m), MAC_PCT_DECIMALS)),
    };
    let [forward, aft] = envelope.at(mass_kg);
    let point = CgLimitPoint {
        mass_kg,
        forward: position(forward, list.iter().any(|p| in_x(&p.forward))),
        aft: position(aft, list.iter().any(|p| in_x(&p.aft))),
    };
    let heavier = list.iter().position(|p| p.mass_kg > mass_kg);
    let index = heavier.unwrap_or(list.len());
    if let Some(CgLimits::ByMass(list)) = &mut project.cg_limits {
        list.insert(index, point);
    }
    Some(index)
}

/// Copies a named row under a free name (a mass case under a free letter, as
/// a new one; a load case follows its original); the row of the copy. None:
/// the row does not exist or has no name.
pub fn copy(project: &mut Project, table: Table, row: usize) -> Option<usize> {
    if table == Table::MassCases {
        let mut case = project.mass_cases.get(row)?.clone();
        case.name = new_mass_case_name(project);
        project.mass_cases.push(case);
        return Some(project.mass_cases.len() - 1);
    }
    let name = name_of(project, table, row)?;
    if table.is_load_cases() {
        let title = free_title(project, table, &name);
        let cases = &mut project.load_cases;
        match table {
            Table::WingCases => {
                let mut case = cases.wing.get(row)?.clone();
                case.title = title;
                cases.wing.insert(row + 1, case);
            }
            Table::TailCases => {
                let mut case = cases.horizontal_tail.get(row)?.clone();
                case.title = title;
                cases.horizontal_tail.insert(row + 1, case);
            }
            _ => {
                let mut case = cases.fuselage.get(row)?.clone();
                case.title = title;
                cases.fuselage.insert(row + 1, case);
            }
        }
        return Some(row + 1);
    }
    let copy = definition_edit::copy(project, table.kind()?, &name)?;
    row_named(project, table, &copy)
}

/// Can the row be deleted? Not while something [`uses`] it (a load case: and
/// no other one has its title). A table with tables below it goes after them:
/// the mass breakdown without items and finish, the engine without a
/// propeller. The input of the load generator stays while the load cases come
/// from it, the propeller while the performance needs it.
pub fn can_remove(project: &Project, table: Table, row: usize) -> bool {
    if row >= rows(project, table).len() {
        return false;
    }
    match (table, &project.mass_breakdown) {
        (Table::MassSummary, Some(b)) => b.items.is_empty() && b.finish.is_none(),
        (Table::LoadSource, _) => false,
        (Table::Regulation, _) => {
            let empty = |r: &RegulationLoadInput| {
                r.engine.is_none() && r.nose_gear.is_none() && r.concentrated_masses.is_empty()
            };
            project.load_cases.source == LoadSource::Explicit
                && regulation(project).is_some_and(empty)
        }
        (Table::Engine, _) => engine(project).is_some_and(|e| e.propeller.is_none()),
        (Table::Propeller, _) => {
            let performance = project.performance.as_ref();
            !performance.is_some_and(|p| p.runway.is_some() || p.propeller.is_some())
        }
        (Table::WingCases | Table::TailCases | Table::FuselageCases, _) => {
            let title = name_of(project, table, row);
            let cases = Table::LOAD_CASES.into_iter().flat_map(|table| {
                let count = rows(project, table).len();
                (0..count).map(move |row| (table, row))
            });
            let same = cases.filter(|(table, row)| name_of(project, *table, *row) == title);
            same.count() > 1 || uses(project, table, row).is_empty()
        }
        _ => uses(project, table, row).is_empty(),
    }
}

/// Deletes a row that [`can_remove`] allows; false: the project is
/// unchanged. The last pair of limits by mass goes with the limits.
pub fn remove(project: &mut Project, table: Table, row: usize) -> bool {
    if !can_remove(project, table, row) {
        return false;
    }
    if let Some(kind) = table.kind().filter(|_| !table.is_load_cases()) {
        return name_of(project, table, row)
            .is_some_and(|name| definition_edit::remove(project, kind, &name).is_ok());
    }
    let regulation = project.load_cases.regulation.as_mut();
    match table {
        Table::WingCases => {
            project.load_cases.wing.remove(row);
        }
        Table::TailCases => {
            project.load_cases.horizontal_tail.remove(row);
        }
        Table::FuselageCases => {
            project.load_cases.fuselage.remove(row);
        }
        Table::Regulation => project.load_cases.regulation = None,
        Table::Engine | Table::Propeller | Table::NoseGear => {
            if let Some(regulation) = regulation {
                match (table, &mut regulation.engine) {
                    (Table::NoseGear, _) => regulation.nose_gear = None,
                    (Table::Propeller, Some(engine)) => engine.propeller = None,
                    (_, engine) => *engine = None,
                }
            }
        }
        Table::MassSummary => project.mass_breakdown = None,
        Table::Finish => {
            if let Some(breakdown) = &mut project.mass_breakdown {
                breakdown.finish = None;
            }
        }
        _ => match &mut project.cg_limits {
            Some(CgLimits::ByMass(list)) if list.len() > 1 => {
                list.remove(row);
            }
            limits => *limits = None,
        },
    }
    true
}

/// Moves a row to another index; false: the table has no order of the user
/// ([`Table::can_move`]) or one of the rows does not exist.
pub fn move_row(project: &mut Project, table: Table, from: usize, to: usize) -> bool {
    fn shift<T>(list: &mut Vec<T>, from: usize, to: usize) -> bool {
        let exists = from < list.len() && to < list.len();
        if exists {
            let item = list.remove(from);
            list.insert(to, item);
        }
        exists
    }
    match table {
        Table::Points => shift(&mut project.reference_points, from, to),
        Table::MassCases => shift(&mut project.mass_cases, from, to),
        Table::MassItems => project
            .mass_breakdown
            .as_mut()
            .is_some_and(|b| shift(&mut b.items, from, to)),
        Table::ConcentratedMasses if project.mass_breakdown.is_none() => project
            .load_cases
            .regulation
            .as_mut()
            .is_some_and(|r| shift(&mut r.concentrated_masses, from, to)),
        Table::WingCases => shift(&mut project.load_cases.wing, from, to),
        Table::TailCases => shift(&mut project.load_cases.horizontal_tail, from, to),
        Table::FuselageCases => shift(&mut project.load_cases.fuselage, from, to),
        _ => false,
    }
}
