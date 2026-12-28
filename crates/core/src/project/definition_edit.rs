//! The named definitions of a project (stacks, airfoils, materials, fuselage
//! cross sections, cap profiles, mass cases, mass items, points, speeds, load
//! factors, load cases) and everything that names them. One walk over the
//! model visits every such reference; "used by", renaming and deleting all
//! rest on it. Speeds and load factors are keys of tables, and tables also
//! refer by their keys ([`KeyTable`]).
//!
//! A new reference field is added to the walk below, a new kind of
//! definition also to [`DefinitionKind`] and `definition_names!`. The test
//! `core/tests/definition_edit.rs` compares the walk with the schema: a new
//! text field fails it until the field is classified.
//!
//! Material conditions are renamed in [`super::condition_edit`].

use super::build::LOAD_CASE_TITLE_LENGTH;
use super::derive::point_names;
use super::layup::{MAX_CORE_NAME_LENGTH, MAX_PLY_NAME_LENGTH};
use super::loads::{mass_case_index, resolve_speed};
use super::model::*;
use super::regulation::{load_factor_names, speed_names, va_path};
use super::InputError;
use std::collections::{BTreeMap, BTreeSet};

/// Number of plies of the one layer of a new stack.
const NEW_STACK_PLIES: u32 = 1;
/// Orientation of that layer if no stack of the project has a layer to copy
/// [deg].
const NEW_STACK_ANGLE_DEG: f64 = 0.0;
/// Name of a new stack (with a number if taken).
const NEW_STACK_NAME: &str = "stack";

/// Longest title of a fuselage load case [characters]
/// ([`FuselageLoadCase::title`]): card columns 6-40.
pub(super) const FUSELAGE_CASE_TITLE_LENGTH: usize = 35;

/// What a name defines.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum DefinitionKind {
    Stack,
    Airfoil,
    Ply,
    Core,
    /// Cross section of the fuselage.
    CrossSection,
    /// Cross-section of a cap (sill longeron) or a frame.
    SectionProfile,
    /// Fuselage frame; references only.
    Frame,
    /// Crippling curve; references only.
    CripplingCurve,
    MassCase,
    /// Item of the mass breakdown; without one a concentrated mass of the
    /// load generator.
    MassItem,
    /// Entered reference point. [`options`] adds the derived ones.
    Point,
    /// Speed of the aircraft or only of mass cases. A mass-case value of an
    /// aircraft speed is a reference to it.
    Speed,
    LoadFactor,
    /// Title of entered load cases; several cases can share one. Renamed
    /// here, but not copied or deleted: a title does not tell the cases apart.
    LoadCaseTitle,
    /// Alpha distribution of the wing; references only.
    AlphaDistribution,
    /// Fuselage segment; references only.
    FuselageSegment,
}

impl DefinitionKind {
    /// The kinds with a content editor on the page "Definitionen"; copied,
    /// renamed and deleted here.
    pub const MANAGED: &'static [Self] = &[
        Self::Stack,
        Self::Airfoil,
        Self::Ply,
        Self::Core,
        Self::CrossSection,
        Self::SectionProfile,
    ];

    /// The kinds that are rows of the input tables (masses, speeds, points,
    /// load cases); renamed here and, but for the load-case titles, copied and
    /// deleted.
    pub const TABLE_ROWS: &'static [Self] = &[
        Self::MassCase,
        Self::MassItem,
        Self::Point,
        Self::Speed,
        Self::LoadFactor,
        Self::LoadCaseTitle,
    ];

    /// Singular (German).
    pub fn label(self) -> &'static str {
        match self {
            Self::Stack => "Stapel",
            Self::Airfoil => "Profil",
            Self::Ply => "Lagenwerkstoff",
            Self::Core => "Kernwerkstoff",
            Self::CrossSection => "Rumpfquerschnitt",
            Self::SectionProfile => "Gurt- oder Spantprofil",
            Self::Frame => "Spant",
            Self::CripplingCurve => "Crippling-Kurve",
            Self::MassCase => "Massenfall",
            Self::MassItem => "Massenposten",
            Self::Point => "Bezugspunkt",
            Self::Speed => "Geschwindigkeit",
            Self::LoadFactor => "Lastvielfaches",
            Self::LoadCaseTitle => "Lastfall",
            Self::AlphaDistribution => "Alpha-Verteilung",
            Self::FuselageSegment => "Rumpfsegment",
        }
    }

    /// Singular (English) for messages.
    fn noun(self) -> &'static str {
        match self {
            Self::Stack => "stack",
            Self::Airfoil => "airfoil",
            Self::Ply => "ply material",
            Self::Core => "core material",
            Self::CrossSection => "cross section",
            Self::SectionProfile => "cap or frame profile",
            Self::Frame => "frame",
            Self::CripplingCurve => "crippling curve",
            Self::MassCase => "mass case",
            Self::MassItem => "mass item",
            Self::Point => "point",
            Self::Speed => "speed",
            Self::LoadFactor => "load factor",
            Self::LoadCaseTitle => "load case",
            Self::AlphaDistribution => "alpha distribution",
            Self::FuselageSegment => "fuselage segment",
        }
    }

    /// Can definitions of the kind be renamed here?
    pub fn is_managed(self) -> bool {
        Self::MANAGED.contains(&self) || Self::TABLE_ROWS.contains(&self)
    }

    /// Longest name [characters].
    fn max_name_length(self) -> usize {
        match self {
            Self::Ply => MAX_PLY_NAME_LENGTH,
            Self::Core => MAX_CORE_NAME_LENGTH,
            _ => usize::MAX,
        }
    }
}

/// How far a change of a shared definition reaches.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Scope {
    /// The definition itself: everything that uses it changes.
    All,
    /// Only the place being edited: it gets a copy of the definition if
    /// something else uses it too, and the copy changes.
    OnlyHere,
}

/// Where a definition is referenced.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Place {
    /// Lay-up zone of a surface, a control surface or an entered fuselage
    /// segment: owner key ([`super::layup::zone_owners`]) and zone name.
    Zone {
        component: String,
        zone: String,
    },
    /// Lay-up zone of a fuselage structure range.
    RangeZone {
        range: usize,
        zone: String,
    },
    /// `carry_through.floor_stack` of the wing.
    CarryThroughFloor,
    WindowPosts,
    BulkheadStack {
        aft: bool,
    },
    BulkheadFrame {
        aft: bool,
    },
    /// Flange stack of the own profile of a sill longeron (not of a named
    /// one).
    CapFlange {
        cutout: usize,
    },
    /// Crippling curve of the own profile of a sill longeron.
    CapCripplingCurve {
        cutout: usize,
    },
    AirfoilStation {
        component: ParentComponent,
        index: usize,
    },
    ControlSurfaceSection {
        component: ParentComponent,
        index: usize,
    },
    /// Base airfoil of the airfoil `airfoil` with a Fowler flap.
    FowlerBase {
        airfoil: String,
    },
    /// Material of a layer (index from the outside).
    StackLayer {
        stack: String,
        layer: usize,
    },
    /// A reference that is not assigned at an element of its own: list and
    /// name of the row, e.g. ("load_cases.wing", "VA n1").
    Row {
        list: &'static str,
        name: String,
    },
}

/// One use of a definition.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Reference {
    pub kind: DefinitionKind,
    /// The referenced name.
    pub name: String,
    /// Path of the field in the project file.
    pub path: String,
    pub place: Place,
}

/// Why a definition cannot be renamed or deleted. `Display` is English; the
/// GUI words it itself.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum DefinitionError {
    MissingName,
    NameTaken {
        name: String,
    },
    NameTooLong {
        max_characters: usize,
    },
    InUse {
        uses: Vec<Reference>,
    },
    Unknown {
        name: String,
    },
    /// The kind does not allow the change here.
    NotManaged {
        kind: DefinitionKind,
    },
    /// One of the [`fixed_names`]: neither given up nor taken by renaming.
    FixedName {
        name: String,
    },
}

impl std::fmt::Display for DefinitionError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::MissingName => write!(f, "The name is missing."),
            Self::NameTaken { name } => write!(f, "\"{name}\" exists already."),
            Self::NameTooLong { max_characters } => {
                write!(f, "at most {max_characters} characters")
            }
            Self::InUse { uses } => {
                let paths: Vec<&str> = uses.iter().map(|r| r.path.as_str()).collect();
                write!(f, "is used by: {}", paths.join(", "))
            }
            Self::Unknown { name } => write!(f, "\"{name}\" does not exist."),
            Self::NotManaged { kind } => {
                write!(f, "a {} cannot be changed here", kind.noun())
            }
            Self::FixedName { name } => {
                write!(f, "\"{name}\" is a fixed name of the program")
            }
        }
    }
}

impl std::error::Error for DefinitionError {}

// ---------------------------------------------------------------------
// the walk
// ---------------------------------------------------------------------

/// Where the walk stands.
struct Position {
    path: String,
    place: Place,
    /// Copy in a derived fuselage segment; the original is in the structure
    /// range.
    derived_copy: bool,
}

impl Position {
    fn new(path: String, place: Place) -> Position {
        Position {
            path,
            place,
            derived_copy: false,
        }
    }
}

/// A row of a list whose fields are references.
struct Row {
    list: &'static str,
    name: String,
}

impl Row {
    /// The field `field` of the row at `path`.
    fn at(&self, path: &str, field: &str) -> Position {
        let place = Place::Row {
            list: self.list,
            name: self.name.clone(),
        };
        Position::new(format!("{path}.{field}"), place)
    }
}

// The macros below exist once for `&` and once for `&mut` (`$access` is
// absent or `mut`). They call `$visit(kind, &[mut] String, Position)`.

/// The zones of one owner; `$place`: zone name to place.
macro_rules! walk_zones {
    ($path:expr, $zones:expr, $place:expr, $derived:expr, $visit:expr $(, $access:ident)?) => {
        for (i, zone) in (0usize..).zip(&$($access)? $zones) {
            let position = Position {
                path: format!("{}.layup_zones[{i}].stack", $path),
                place: $place(zone.name.clone()),
                derived_copy: $derived,
            };
            $visit(DefinitionKind::Stack, &$($access)? zone.stack, position);
        }
    };
}

/// A lifting surface or the vertical tail (two types with the same fields).
macro_rules! walk_surface {
    ($component:expr, $surface:expr, $visit:expr $(, $access:ident)?) => {{
        let component: ParentComponent = $component;
        let surface = $surface;
        let key = component.key();
        let path = format!("components.{key}");
        let place = |zone| Place::Zone { component: key.into(), zone };
        walk_zones!(path, surface.layup_zones, place, false, $visit $(, $access)?);
        for (index, station) in (0usize..).zip(&$($access)? surface.airfoil_stations) {
            let position = Position::new(
                format!("{path}.airfoil_stations[{index}].airfoil"),
                Place::AirfoilStation { component, index },
            );
            $visit(DefinitionKind::Airfoil, &$($access)? station.airfoil, position);
        }
        for (index, control) in (0usize..).zip(&$($access)? surface.control_surfaces) {
            let path = format!("{path}.control_surfaces[{index}]");
            let owner = format!("{key}/{}", control.name);
            let place = |zone| Place::Zone { component: owner.clone(), zone };
            walk_zones!(path, control.layup_zones, place, false, $visit $(, $access)?);
            if let Some(section) = &$($access)? control.section {
                let position = Position::new(
                    format!("{path}.section.airfoil"),
                    Place::ControlSurfaceSection { component, index },
                );
                $visit(DefinitionKind::Airfoil, &$($access)? section.airfoil, position);
            }
        }
    }};
}

macro_rules! walk_fuselage {
    ($fuselage:expr, $visit:expr $(, $access:ident)?) => {{
        let fuselage = $fuselage;
        let path = "components.fuselage";
        for (index, station) in (0usize..).zip(&$($access)? fuselage.height) {
            let place = Place::Row {
                list: "components.fuselage.height",
                name: format!("x = {} m", station.x_m),
            };
            for section in &$($access)? station.cross_section {
                let path = format!("{path}.height[{index}].cross_section");
                let position = Position::new(path, place.clone());
                $visit(DefinitionKind::CrossSection, section, position);
            }
        }
        for (index, frame) in (0usize..).zip(&$($access)? fuselage.frames) {
            let list = "components.fuselage.frames";
            let row = Row { list, name: frame.name.clone() };
            for (k, point) in (0usize..).zip(&$($access)? frame.carries) {
                let position = row.at(&format!("{list}[{index}]"), &format!("carries[{k}]"));
                $visit(DefinitionKind::Point, point, position);
            }
            for profile in &$($access)? frame.profile_name {
                let position = row.at(&format!("{list}[{index}]"), "profile_name");
                $visit(DefinitionKind::SectionProfile, profile, position);
            }
        }
        for structure in &$($access)? fuselage.structure {
            for (index, range) in (0usize..).zip(&$($access)? structure.ranges) {
                let path = format!("{path}.structure.ranges[{index}]");
                let place = |zone| Place::RangeZone { range: index, zone };
                walk_zones!(path, range.layup_zones, place, false, $visit $(, $access)?);
            }
        }
        for (index, segment) in (0usize..).zip(&$($access)? fuselage.segments) {
            let derived = segment.derived.is_some();
            let path = format!("{path}.segments[{index}]");
            let owner = format!("fuselage/{}", segment.name);
            let place = |zone| Place::Zone { component: owner.clone(), zone };
            walk_zones!(path, segment.layup_zones, place, derived, $visit $(, $access)?);
        }
        for posts in &$($access)? fuselage.window_posts {
            let position = Position::new(format!("{path}.window_posts.stack"), Place::WindowPosts);
            $visit(DefinitionKind::Stack, &$($access)? posts.stack, position);
        }
        for pressurization in &$($access)? fuselage.pressurization {
            for (aft, key, bulkhead) in [
                (false, "forward_bulkhead", &$($access)? pressurization.forward_bulkhead),
                (true, "aft_bulkhead", &$($access)? pressurization.aft_bulkhead),
            ] {
                let path = format!("{path}.pressurization.{key}");
                let position =
                    Position::new(format!("{path}.frame"), Place::BulkheadFrame { aft });
                $visit(DefinitionKind::Frame, &$($access)? bulkhead.frame, position);
                for stack in &$($access)? bulkhead.stack {
                    let position =
                        Position::new(format!("{path}.stack"), Place::BulkheadStack { aft });
                    $visit(DefinitionKind::Stack, stack, position);
                }
            }
        }
        for (cutout, opening) in (0usize..).zip(&$($access)? fuselage.cutouts) {
            for sill in &$($access)? opening.sill_longeron {
                for profile in &$($access)? sill.profile {
                    let path = format!("{path}.cutouts[{cutout}].sill_longeron.profile");
                    for stack in &$($access)? profile.flange_stack {
                        let position = Position::new(
                            format!("{path}.flange_stack"),
                            Place::CapFlange { cutout },
                        );
                        $visit(DefinitionKind::Stack, stack, position);
                    }
                    for curve in &$($access)? profile.crippling_curve {
                        let position = Position::new(
                            format!("{path}.crippling_curve"),
                            Place::CapCripplingCurve { cutout },
                        );
                        $visit(DefinitionKind::CripplingCurve, curve, position);
                    }
                }
                for profile in &$($access)? sill.profile_name {
                    let place = Place::Row {
                        list: "components.fuselage.cutouts",
                        name: opening.name.clone(),
                    };
                    let path = format!("{path}.cutouts[{cutout}].sill_longeron.profile_name");
                    $visit(DefinitionKind::SectionProfile, profile, Position::new(path, place));
                }
            }
        }
    }};
}

/// The entered load cases with what they name.
macro_rules! walk_load_cases {
    ($load_cases:expr, $visit:expr $(, $access:ident)?) => {{
        let load_cases = $load_cases;
        for (i, case) in (0usize..).zip(&$($access)? load_cases.wing) {
            let list = "load_cases.wing";
            let row = Row { list, name: case.title.clone() };
            let path = format!("{list}[{i}]");
            $visit(DefinitionKind::MassCase, &$($access)? case.mass_case, row.at(&path, "mass_case"));
            if let ValueRef::Name(name) = &$($access)? case.load_factor {
                $visit(DefinitionKind::LoadFactor, name, row.at(&path, "load_factor"));
            }
            if let ValueRef::Name(name) = &$($access)? case.speed {
                $visit(DefinitionKind::Speed, name, row.at(&path, "speed"));
            }
            for (k, name) in (0usize..).zip(&$($access)? case.distributions) {
                let position = row.at(&path, &format!("distributions[{k}]"));
                $visit(DefinitionKind::AlphaDistribution, name, position);
            }
        }
        for (i, case) in (0usize..).zip(&$($access)? load_cases.horizontal_tail) {
            let list = "load_cases.horizontal_tail";
            let row = Row { list, name: case.title.clone() };
            let path = format!("{list}[{i}]");
            $visit(DefinitionKind::MassCase, &$($access)? case.mass_case, row.at(&path, "mass_case"));
            if let ValueRef::Name(name) = &$($access)? case.speed {
                $visit(DefinitionKind::Speed, name, row.at(&path, "speed"));
            }
        }
        for (i, case) in (0usize..).zip(&$($access)? load_cases.fuselage) {
            let list = "load_cases.fuselage";
            // the segments often have cases of the same title
            let row = Row { list, name: format!("{}: {}", case.segment, case.title) };
            let path = format!("{list}[{i}]");
            $visit(DefinitionKind::FuselageSegment, &$($access)? case.segment, row.at(&path, "segment"));
            if let ValueRef::Name(name) = &$($access)? case.vertical_force_at {
                $visit(DefinitionKind::Point, name, row.at(&path, "vertical_force_at"));
            }
            if let Some(ValueRef::Name(name)) = &$($access)? case.horizontal_force_at {
                $visit(DefinitionKind::Point, name, row.at(&path, "horizontal_force_at"));
            }
        }
        for regulation in &$($access)? load_cases.regulation {
            walk_regulation!(regulation, $visit $(, $access)?);
        }
    }};
}

/// The input of the load generator. Its blocks are no lists: the row is the
/// field.
macro_rules! walk_regulation {
    ($regulation:expr, $visit:expr $(, $access:ident)?) => {{
        let regulation = $regulation;
        let list = "load_cases.regulation.wing";
        let field = |field: &str| Row { list, name: field.to_string() }.at(list, field);
        let wing = &$($access)? regulation.wing;
        for (k, name) in (0usize..).zip(&$($access)? wing.base_distributions) {
            let position = field(&format!("base_distributions[{k}]"));
            $visit(DefinitionKind::AlphaDistribution, name, position);
        }
        for name in &$($access)? wing.flap_distribution {
            $visit(DefinitionKind::AlphaDistribution, name, field("flap_distribution"));
        }
        for flap in &$($access)? wing.high_speed_flap {
            let position = field("high_speed_flap.distribution");
            $visit(DefinitionKind::AlphaDistribution, &$($access)? flap.distribution, position);
        }
        for name in &$($access)? wing.aileron_va_distribution {
            $visit(DefinitionKind::AlphaDistribution, name, field("aileron_va_distribution"));
        }
        for name in &$($access)? wing.aileron_vd_distribution {
            $visit(DefinitionKind::AlphaDistribution, name, field("aileron_vd_distribution"));
        }
        for (i, mass) in (0usize..).zip(&$($access)? regulation.concentrated_masses) {
            let list = "load_cases.regulation.concentrated_masses";
            let row = Row { list, name: mass.name.clone() };
            if let ValueRef::Name(name) = &$($access)? mass.at {
                $visit(DefinitionKind::Point, name, row.at(&format!("{list}[{i}]"), "at"));
            }
        }
        let list = "load_cases.regulation.engine";
        let field = |field: &str| Row { list, name: field.to_string() }.at(list, field);
        for engine in &$($access)? regulation.engine {
            $visit(DefinitionKind::MassItem, &$($access)? engine.mass, field("mass"));
            for propeller in &$($access)? engine.propeller {
                for name in &$($access)? propeller.mass {
                    $visit(DefinitionKind::MassItem, name, field("propeller.mass"));
                }
            }
        }
        let list = "load_cases.regulation.nose_gear";
        let field = |field: &str| Row { list, name: field.to_string() }.at(list, field);
        for gear in &$($access)? regulation.nose_gear {
            $visit(DefinitionKind::Point, &$($access)? gear.wheel, field("wheel"));
            $visit(DefinitionKind::Point, &$($access)? gear.main_gear, field("main_gear"));
            for name in &$($access)? gear.main_gear_mass {
                $visit(DefinitionKind::MassItem, name, field("main_gear_mass"));
            }
        }
    }};
}

macro_rules! walk_project {
    ($project:expr, $visit:expr $(, $access:ident)?) => {{
        let project = $project;
        // before anything changes
        let titles = load_case_titles(project);
        let components = &$($access)? project.components;
        walk_surface!(ParentComponent::Wing, &$($access)? components.wing, $visit $(, $access)?);
        for carry_through in &$($access)? components.wing.carry_through {
            for stack in &$($access)? carry_through.floor_stack {
                let position = Position::new(
                    "components.wing.carry_through.floor_stack".into(),
                    Place::CarryThroughFloor,
                );
                $visit(DefinitionKind::Stack, stack, position);
            }
        }
        for tail in &$($access)? components.horizontal_tail {
            walk_surface!(ParentComponent::HorizontalTail, tail, $visit $(, $access)?);
        }
        for tail in &$($access)? components.vertical_tail {
            walk_surface!(ParentComponent::VerticalTail, tail, $visit $(, $access)?);
        }
        for fuselage in &$($access)? components.fuselage {
            walk_fuselage!(fuselage, $visit $(, $access)?);
        }
        for (i, airfoil) in (0usize..).zip(&$($access)? project.airfoils) {
            for flap in &$($access)? airfoil.fowler_flap {
                let position = Position::new(
                    format!("airfoils[{i}].fowler_flap.airfoil"),
                    Place::FowlerBase { airfoil: airfoil.name.clone() },
                );
                $visit(DefinitionKind::Airfoil, &$($access)? flap.airfoil, position);
            }
        }
        for laminates in &$($access)? project.laminates {
            for (i, stack) in (0usize..).zip(&$($access)? laminates.stacks) {
                for (layer, content) in (0usize..).zip(&$($access)? stack.layers) {
                    let path = format!("laminates.stacks[{i}].layers[{layer}]");
                    let place = Place::StackLayer { stack: stack.name.clone(), layer };
                    for ply in &$($access)? content.ply {
                        let position = Position::new(format!("{path}.ply"), place.clone());
                        $visit(DefinitionKind::Ply, ply, position);
                    }
                    for core in &$($access)? content.core {
                        let position = Position::new(format!("{path}.core"), place.clone());
                        $visit(DefinitionKind::Core, core, position);
                    }
                }
            }
            for (i, definition) in (0usize..).zip(&$($access)? laminates.profiles) {
                let path = format!("laminates.profiles[{i}].profile");
                let place = Place::Row {
                    list: "laminates.profiles",
                    name: definition.name.clone(),
                };
                for stack in &$($access)? definition.profile.flange_stack {
                    let position = Position::new(format!("{path}.flange_stack"), place.clone());
                    $visit(DefinitionKind::Stack, stack, position);
                }
                for curve in &$($access)? definition.profile.crippling_curve {
                    let position = Position::new(format!("{path}.crippling_curve"), place.clone());
                    $visit(DefinitionKind::CripplingCurve, curve, position);
                }
                for stack in &$($access)? definition.stack {
                    let path = format!("laminates.profiles[{i}].stack");
                    $visit(DefinitionKind::Stack, stack, Position::new(path, place.clone()));
                }
            }
        }
        for breakdown in &$($access)? project.mass_breakdown {
            for (i, item) in (0usize..).zip(&$($access)? breakdown.items) {
                let list = "mass_breakdown.items";
                let row = Row { list, name: item.name.clone() };
                for point in &$($access)? item.at {
                    $visit(DefinitionKind::Point, point, row.at(&format!("{list}[{i}]"), "at"));
                }
            }
        }
        walk_load_cases!(&$($access)? project.load_cases, $visit $(, $access)?);
        for (i, environment) in (0usize..).zip(&$($access)? project.environments) {
            let list = "environments";
            let row = Row { list, name: environment.name.clone() };
            for cases in &$($access)? environment.load_cases {
                for (k, entry) in (0usize..).zip(cases) {
                    // else a paragraph or the title of a generated case
                    if titles.contains(entry.as_str()) {
                        let field = format!("load_cases[{k}]");
                        let position = row.at(&format!("{list}[{i}]"), &field);
                        $visit(DefinitionKind::LoadCaseTitle, entry, position);
                    }
                }
            }
        }
        for (i, target) in (0usize..).zip(&$($access)? project.stiffness_targets) {
            let list = "stiffness_targets";
            let row = Row { list, name: target.name.clone() };
            for title in &$($access)? target.load_case {
                let position = row.at(&format!("{list}[{i}]"), "load_case");
                $visit(DefinitionKind::LoadCaseTitle, title, position);
            }
        }
        for optimizer in &$($access)? project.optimizer {
            for limits in &$($access)? optimizer.frequency_limits {
                for name in &$($access)? limits.mass_case {
                    let list = "optimizer.frequency_limits";
                    let row = Row { list, name: "mass_case".into() };
                    $visit(DefinitionKind::MassCase, name, row.at(list, "mass_case"));
                }
            }
        }
    }};
}

/// The titles of the entered load cases.
fn load_case_titles(project: &Project) -> BTreeSet<String> {
    let titles = names(project, DefinitionKind::LoadCaseTitle);
    titles.into_iter().map(String::from).collect()
}

fn walk(project: &Project, visit: &mut dyn FnMut(DefinitionKind, &String, Position)) {
    walk_project!(project, visit);
}

fn walk_mut(project: &mut Project, visit: &mut dyn FnMut(DefinitionKind, &mut String, Position)) {
    walk_project!(project, visit, mut);
}

/// A table whose keys are references.
struct KeyTable<Table> {
    kind: DefinitionKind,
    /// List of the rows and name of the row with the table.
    row: (&'static str, String),
    path: String,
    table: Table,
}

/// The tables whose keys are references: the loading and the speeds of the
/// mass cases. A speed the aircraft does not have is defined there.
macro_rules! mass_case_tables {
    ($project:expr $(, $access:ident)?) => {{
        let mut tables = Vec::new();
        for (m, case) in (0usize..).zip(&$($access)? $project.mass_cases) {
            tables.push(KeyTable {
                kind: DefinitionKind::MassItem,
                row: ("mass_cases", case.name.clone()),
                path: format!("mass_cases[{m}].loading_kg"),
                table: &$($access)? case.loading_kg,
            });
            tables.push(KeyTable {
                kind: DefinitionKind::Speed,
                row: ("mass_cases", case.name.clone()),
                path: format!("mass_cases[{m}].speeds_kmh"),
                table: &$($access)? case.speeds_kmh,
            });
        }
        tables
    }};
}

fn key_tables(project: &Project) -> Vec<KeyTable<&BTreeMap<String, f64>>> {
    mass_case_tables!(project)
}

/// [`key_tables`] to change.
fn key_tables_mut(project: &mut Project) -> Vec<KeyTable<&mut BTreeMap<String, f64>>> {
    mass_case_tables!(project, mut)
}

/// The table of the aircraft whose keys are the definitions of a kind.
macro_rules! aircraft_table {
    ($project:expr, $kind:expr $(, $access:ident)?) => {
        match $kind {
            DefinitionKind::Speed => Some(&$($access)? $project.speeds_kmh),
            DefinitionKind::LoadFactor => Some(&$($access)? $project.load_factors),
            _ => None,
        }
    };
}

/// Gives the entry `old` of a table the key `new`.
fn rename_key(table: &mut BTreeMap<String, f64>, old: &str, new: &str) {
    if let Some(value) = table.remove(old) {
        table.insert(new.to_string(), value);
    }
}

/// The names of the definitions of a kind in file order, without those that
/// are keys of tables. A kind defined in several places adds all of them to
/// the list.
macro_rules! definition_names {
    ($project:expr, $kind:expr $(, $access:ident)?) => {{
        let project = $project;
        let mut names = Vec::new();
        macro_rules! add {
            ($list:expr) => {
                for definition in $list {
                    names.push(&$($access)? definition.name);
                }
            };
        }
        let laminates = &$($access)? project.laminates;
        match $kind {
            DefinitionKind::Airfoil => add!(&$($access)? project.airfoils),
            DefinitionKind::Frame => {
                for fuselage in &$($access)? project.components.fuselage {
                    add!(&$($access)? fuselage.frames);
                }
            }
            DefinitionKind::CrossSection => {
                for fuselage in &$($access)? project.components.fuselage {
                    add!(&$($access)? fuselage.cross_sections);
                }
            }
            DefinitionKind::Stack => {
                for l in laminates {
                    add!(&$($access)? l.stacks);
                }
            }
            DefinitionKind::Ply => {
                for l in laminates {
                    add!(&$($access)? l.ply_materials);
                }
            }
            DefinitionKind::Core => {
                for l in laminates {
                    add!(&$($access)? l.core_materials);
                }
            }
            DefinitionKind::SectionProfile => {
                for l in laminates {
                    add!(&$($access)? l.profiles);
                }
            }
            DefinitionKind::CripplingCurve => {
                for l in laminates {
                    add!(&$($access)? l.crippling_curves);
                }
            }
            DefinitionKind::MassCase => add!(&$($access)? project.mass_cases),
            DefinitionKind::MassItem => {
                if let Some(breakdown) = &$($access)? project.mass_breakdown {
                    add!(&$($access)? breakdown.items);
                } else if let Some(regulation) = &$($access)? project.load_cases.regulation {
                    add!(&$($access)? regulation.concentrated_masses);
                }
            }
            DefinitionKind::Point => add!(&$($access)? project.reference_points),
            // keys: `aircraft_table!` and `mass_case_tables!`
            DefinitionKind::Speed | DefinitionKind::LoadFactor => {}
            DefinitionKind::LoadCaseTitle => {
                for case in &$($access)? project.load_cases.wing {
                    names.push(&$($access)? case.title);
                }
                for case in &$($access)? project.load_cases.horizontal_tail {
                    names.push(&$($access)? case.title);
                }
                for case in &$($access)? project.load_cases.fuselage {
                    names.push(&$($access)? case.title);
                }
            }
            DefinitionKind::AlphaDistribution => {
                add!(&$($access)? project.components.wing.alpha_distributions);
            }
            DefinitionKind::FuselageSegment => {
                for fuselage in &$($access)? project.components.fuselage {
                    add!(&$($access)? fuselage.segments);
                }
            }
        }
        names
    }};
}

fn names_mut(project: &mut Project, kind: DefinitionKind) -> Vec<&mut String> {
    definition_names!(project, kind, mut)
}

// ---------------------------------------------------------------------
// questions
// ---------------------------------------------------------------------

/// The names of the definitions of a kind in file order. A speed of several
/// mass cases and a title of several load cases stand there once.
pub fn names(project: &Project, kind: DefinitionKind) -> Vec<&str> {
    let mut names: Vec<&String> = definition_names!(project, kind);
    names.extend(
        aircraft_table!(project, kind)
            .into_iter()
            .flat_map(BTreeMap::keys),
    );
    if kind == DefinitionKind::Speed {
        let cases = project.mass_cases.iter();
        names.extend(cases.flat_map(|case| case.speeds_kmh.keys()));
    }
    if matches!(kind, DefinitionKind::Speed | DefinitionKind::LoadCaseTitle) {
        let mut seen = BTreeSet::new();
        names.retain(|name| seen.insert(*name));
    }
    names.into_iter().map(String::as_str).collect()
}

/// The names of a kind that the program reads or derives by itself: the
/// speeds and load factors of the load generator, the derived points (those
/// of the tails only with the tail). Renaming neither gives one up nor makes
/// one. A new row can have one.
pub fn fixed_names(project: &Project, kind: DefinitionKind) -> Vec<&'static str> {
    match kind {
        DefinitionKind::Speed => vec![
            speed_names::VA,
            speed_names::VB,
            speed_names::VC,
            speed_names::VD,
            speed_names::VF,
            speed_names::VMC,
        ],
        DefinitionKind::LoadFactor => vec![
            load_factor_names::MANEUVER_POSITIVE,
            load_factor_names::MANEUVER_NEGATIVE,
            load_factor_names::FLAPS_POSITIVE,
        ],
        DefinitionKind::Point => {
            let mut points = vec![
                point_names::WING_MAC_LEADING_EDGE,
                point_names::WING_NEUTRAL_POINT,
            ];
            if project.components.horizontal_tail.is_some() {
                points.push(point_names::HORIZONTAL_TAIL_NEUTRAL_POINT);
            }
            if project.components.vertical_tail.is_some() {
                points.push(point_names::VERTICAL_TAIL_CENTER_OF_PRESSURE);
            }
            points
        }
        _ => Vec::new(),
    }
}

/// A name a reference can have.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NameOption {
    pub name: String,
    /// One of the [`fixed_names`]: it cannot be renamed.
    pub fixed: bool,
}

/// The names a reference to a kind can have: the [`names`] in file order,
/// then the derived points.
pub fn options(project: &Project, kind: DefinitionKind) -> Vec<NameOption> {
    let fixed = fixed_names(project, kind);
    let mut list = names(project, kind);
    if kind == DefinitionKind::Point {
        for point in &fixed {
            if !list.contains(point) {
                list.push(point);
            }
        }
    }
    let option = |name: &str| NameOption {
        name: name.to_string(),
        fixed: fixed.contains(&name),
    };
    list.into_iter().map(option).collect()
}

/// All references of the project. The zones of a derived fuselage segment
/// are those of its structure range and are not listed again.
pub fn references(project: &Project) -> Vec<Reference> {
    let mut list = Vec::new();
    walk(project, &mut |kind, name, position| {
        if !position.derived_copy {
            list.push(Reference {
                kind,
                name: name.clone(),
                path: position.path,
                place: position.place,
            });
        }
    });
    for entry in key_tables(project) {
        for name in entry.table.keys() {
            // a speed the aircraft does not have is defined here
            if entry.kind == DefinitionKind::Speed && !project.speeds_kmh.contains_key(name) {
                continue;
            }
            list.push(Reference {
                kind: entry.kind,
                name: name.clone(),
                path: format!("{}.{name}", entry.path),
                place: Place::Row {
                    list: entry.row.0,
                    name: entry.row.1.clone(),
                },
            });
        }
    }
    list
}

/// Everything that references the definition `name`.
pub fn used_by(project: &Project, kind: DefinitionKind, name: &str) -> Vec<Reference> {
    let mut list = references(project);
    list.retain(|r| r.kind == kind && r.name == name);
    list
}

/// References to names that do not exist, with the path of the field; for
/// display only. Not part of `validate`: a file with such a name in a block
/// that is not used loads and computes. Also a mass case without the VA that
/// the load generator reads.
pub fn problems(project: &Project) -> Vec<InputError> {
    let fuselage = project.components.fuselage.as_ref();
    let segments_missing = fuselage.is_some_and(|f| f.structure.is_some() && f.segments.is_empty());
    let mut known: BTreeMap<DefinitionKind, Vec<String>> = BTreeMap::new();
    let mut list = Vec::new();
    for reference in references(project) {
        let kind = reference.kind;
        let not_checked = match kind {
            // below: it depends on the mass case
            DefinitionKind::Speed => true,
            // the titles of generated cases are not known here
            DefinitionKind::LoadCaseTitle => project.load_cases.source == LoadSource::Regulation,
            // not derived yet
            DefinitionKind::FuselageSegment => segments_missing,
            _ => false,
        };
        if not_checked {
            continue;
        }
        let known = known.entry(kind).or_insert_with(|| {
            let options = options(project, kind).into_iter();
            options.map(|option| option.name).collect()
        });
        if !known.contains(&reference.name) {
            list.push(InputError::new(
                reference.path,
                format!(
                    "unknown {} \"{}\"; known: {}",
                    kind.noun(),
                    reference.name,
                    known.join(", ")
                ),
            ));
        }
    }
    let cases = &project.load_cases;
    let wing = (0usize..).zip(&cases.wing);
    let wing = wing.map(|(i, c)| (format!("load_cases.wing[{i}]"), &c.mass_case, &c.speed));
    let tail = (0usize..).zip(&cases.horizontal_tail);
    let tail = tail.map(|(i, c)| {
        let path = format!("load_cases.horizontal_tail[{i}]");
        (path, &c.mass_case, &c.speed)
    });
    for (path, mass_case, speed) in wing.chain(tail) {
        // an unknown mass case is in the list already
        if let Ok(index) = mass_case_index(project, mass_case, &path) {
            let speed = resolve_speed(project, index, speed, &format!("{path}.speed"));
            list.extend(speed.err());
        }
    }
    if cases.source == LoadSource::Regulation {
        // the load generator reads the VA of every mass case
        let va = ValueRef::Name(speed_names::VA.into());
        for m in 0..project.mass_cases.len() {
            list.extend(resolve_speed(project, m, &va, &va_path(m)).err());
        }
    }
    list
}

/// `base` if no definition of the kind has that name, else "<base>_2",
/// "<base>_3", ...; shortened to the longest allowed name.
pub fn free_name(project: &Project, kind: DefinitionKind, base: &str) -> String {
    free_name_within(project, kind, base, kind.max_name_length())
}

/// [`free_name`] of at most `limit` characters.
pub(super) fn free_name_within(
    project: &Project,
    kind: DefinitionKind,
    base: &str,
    limit: usize,
) -> String {
    let mut taken = names(project, kind);
    if kind == DefinitionKind::Point {
        // a derived point hides an entered one of its name
        taken.extend(fixed_names(project, kind));
    }
    let shortened = |length: usize| base.chars().take(length).collect::<String>();
    let plain = shortened(limit);
    if !taken.contains(&plain.as_str()) {
        return plain;
    }
    (2..)
        .map(|number| {
            let suffix = format!("_{number}");
            shortened(limit.saturating_sub(suffix.chars().count())) + &suffix
        })
        .find(|candidate| !taken.contains(&candidate.as_str()))
        .expect("an unbounded range finds a free name")
}

// ---------------------------------------------------------------------
// changes
// ---------------------------------------------------------------------

/// The tables whose keys are the names of a kind: that of the aircraft, for
/// the speeds also those of the mass cases.
fn defining_tables_mut(
    project: &mut Project,
    kind: DefinitionKind,
) -> Vec<&mut BTreeMap<String, f64>> {
    let mut tables: Vec<_> = aircraft_table!(project, kind, mut).into_iter().collect();
    if kind == DefinitionKind::Speed {
        tables.extend(project.mass_cases.iter_mut().map(|c| &mut c.speeds_kmh));
    }
    tables
}

/// Copies a definition under a free name to the end of its list; the name of
/// the copy. A speed is copied wherever it has a value. None: unknown name or
/// a kind that is not copied here.
pub fn copy(project: &mut Project, kind: DefinitionKind, name: &str) -> Option<String> {
    fn append<T: Clone>(list: &mut Vec<T>, index: usize, set_name: impl Fn(&mut T)) -> Option<()> {
        let mut copy = list.get(index)?.clone();
        set_name(&mut copy);
        list.push(copy);
        Some(())
    }
    let index = names(project, kind).iter().position(|n| *n == name)?;
    let new = free_name(project, kind, name);
    let laminates = project.laminates.as_mut();
    match kind {
        DefinitionKind::Airfoil => append(&mut project.airfoils, index, |a| a.name = new.clone()),
        DefinitionKind::Stack => append(&mut laminates?.stacks, index, |s| s.name = new.clone()),
        DefinitionKind::Ply => append(&mut laminates?.ply_materials, index, |p| {
            p.name = new.clone();
        }),
        DefinitionKind::Core => append(&mut laminates?.core_materials, index, |c| {
            c.name = new.clone();
        }),
        DefinitionKind::SectionProfile => append(&mut laminates?.profiles, index, |p| {
            p.name = new.clone();
        }),
        DefinitionKind::CrossSection => {
            let fuselage = project.components.fuselage.as_mut()?;
            append(&mut fuselage.cross_sections, index, |s| {
                s.name = new.clone();
            })
        }
        DefinitionKind::MassCase => append(&mut project.mass_cases, index, |c| {
            c.name = new.clone();
        }),
        DefinitionKind::MassItem => match (
            project.mass_breakdown.as_mut(),
            project.load_cases.regulation.as_mut(),
        ) {
            (Some(breakdown), _) => append(&mut breakdown.items, index, |i| {
                i.name = new.clone();
            }),
            (None, Some(regulation)) => append(&mut regulation.concentrated_masses, index, |m| {
                m.name = new.clone();
            }),
            (None, None) => None,
        },
        DefinitionKind::Point => append(&mut project.reference_points, index, |p| {
            p.name = new.clone();
        }),
        DefinitionKind::Speed | DefinitionKind::LoadFactor => {
            for table in defining_tables_mut(project, kind) {
                if let Some(&value) = table.get(name) {
                    table.insert(new.clone(), value);
                }
            }
            Some(())
        }
        DefinitionKind::Frame
        | DefinitionKind::CripplingCurve
        | DefinitionKind::LoadCaseTitle
        | DefinitionKind::AlphaDistribution
        | DefinitionKind::FuselageSegment => None,
    }?;
    Some(new)
}

/// A new stack of one ply; its name. The layer has the material and angle of
/// the first ply group of the project, because every deck lists the
/// materials of all stacks and their number is limited. None: the project
/// has no ply material.
pub fn new_stack(project: &mut Project) -> Option<String> {
    let name = free_name(project, DefinitionKind::Stack, NEW_STACK_NAME);
    let laminates = project.laminates.as_mut()?;
    let known = |layer: &&StackLayer| {
        layer.count.is_some()
            && layer.ply.as_ref().is_some_and(|ply| {
                let mut materials = laminates.ply_materials.iter();
                materials.any(|material| material.name == *ply)
            })
    };
    let mut layers = laminates.stacks.iter().flat_map(|s| &s.layers);
    let (ply, angle_deg) = match layers.find(known) {
        Some(layer) => (layer.ply.clone()?, layer.angle_deg),
        None => (
            laminates.ply_materials.first()?.name.clone(),
            Some(NEW_STACK_ANGLE_DEG),
        ),
    };
    laminates.stacks.push(Stack {
        name: name.clone(),
        label: None,
        source: None,
        layers: vec![StackLayer {
            ply: Some(ply),
            angle_deg,
            count: Some(NEW_STACK_PLIES),
            thickness_distribution: None,
            core: None,
            thickness_mm: None,
            fixed: false,
            relaxed_count: None,
        }],
    });
    Some(name)
}

/// Appends an airfoil under a free name; the name.
pub fn add_airfoil(project: &mut Project, mut airfoil: Airfoil) -> String {
    let name = free_name(project, DefinitionKind::Airfoil, &airfoil.name);
    airfoil.name = name.clone();
    project.airfoils.push(airfoil);
    name
}

/// The definition exists and its kind is managed here.
fn check_known(project: &Project, kind: DefinitionKind, name: &str) -> Result<(), DefinitionError> {
    if !kind.is_managed() {
        return Err(DefinitionError::NotManaged { kind });
    }
    if !names(project, kind).contains(&name) {
        return Err(DefinitionError::Unknown { name: name.into() });
    }
    Ok(())
}

/// Longest title [characters] the load cases called `title` can have: a
/// longer one is an error of the computation.
fn title_length(project: &Project, title: &str) -> usize {
    let cases = &project.load_cases;
    if cases.wing.iter().any(|c| c.title == title)
        || cases.horizontal_tail.iter().any(|c| c.title == title)
    {
        LOAD_CASE_TITLE_LENGTH
    } else {
        FUSELAGE_CASE_TITLE_LENGTH
    }
}

/// Renames a definition; every reference follows, also the copies in derived
/// fuselage segments. Blanks around `new` are dropped. A load-case title
/// changes in every case that has it. With an error the project is unchanged.
///
/// The titles of generated load cases contain the name of the mass case: an
/// environment or stiffness target with such a title does not follow, and a
/// long name can make them too long for the decks.
pub fn rename(
    project: &mut Project,
    kind: DefinitionKind,
    old: &str,
    new: &str,
) -> Result<(), DefinitionError> {
    check_known(project, kind, old)?;
    let new = new.trim();
    if new == old {
        return Ok(());
    }
    let fixed = fixed_names(project, kind);
    if fixed.contains(&old) {
        return Err(DefinitionError::FixedName { name: old.into() });
    }
    if new.is_empty() {
        return Err(DefinitionError::MissingName);
    }
    let max_characters = match kind {
        DefinitionKind::LoadCaseTitle => title_length(project, old),
        _ => kind.max_name_length(),
    };
    if new.chars().count() > max_characters {
        return Err(DefinitionError::NameTooLong { max_characters });
    }
    // also the key of a table that refers to nothing: its value would be lost
    let key_taken = |entry: &KeyTable<&BTreeMap<String, f64>>| {
        entry.kind == kind && entry.table.contains_key(old) && entry.table.contains_key(new)
    };
    if names(project, kind).contains(&new) || key_tables(project).iter().any(key_taken) {
        return Err(DefinitionError::NameTaken { name: new.into() });
    }
    if fixed.contains(&new) {
        return Err(DefinitionError::FixedName { name: new.into() });
    }
    walk_mut(project, &mut |found, name, _| {
        if found == kind && name == old {
            *name = new.to_string();
        }
    });
    for entry in key_tables_mut(project) {
        if entry.kind == kind {
            rename_key(entry.table, old, new);
        }
    }
    if let Some(table) = aircraft_table!(project, kind, mut) {
        rename_key(table, old, new);
    }
    for name in names_mut(project, kind) {
        if name == old {
            *name = new.to_string();
        }
    }
    Ok(())
}

/// Deletes a definition that nothing references. With an error the project
/// is unchanged.
pub fn remove(
    project: &mut Project,
    kind: DefinitionKind,
    name: &str,
) -> Result<(), DefinitionError> {
    check_known(project, kind, name)?;
    if kind == DefinitionKind::LoadCaseTitle {
        return Err(DefinitionError::NotManaged { kind });
    }
    let uses = used_by(project, kind, name);
    if !uses.is_empty() {
        return Err(DefinitionError::InUse { uses });
    }
    let laminates = project.laminates.as_mut();
    match kind {
        DefinitionKind::Airfoil => project.airfoils.retain(|a| a.name != name),
        DefinitionKind::CrossSection => {
            if let Some(fuselage) = project.components.fuselage.as_mut() {
                fuselage.cross_sections.retain(|s| s.name != name);
            }
        }
        DefinitionKind::Stack => {
            if let Some(laminates) = laminates {
                laminates.stacks.retain(|s| s.name != name);
            }
        }
        DefinitionKind::Ply => {
            if let Some(laminates) = laminates {
                laminates.ply_materials.retain(|p| p.name != name);
            }
        }
        DefinitionKind::Core => {
            if let Some(laminates) = laminates {
                laminates.core_materials.retain(|c| c.name != name);
            }
        }
        DefinitionKind::SectionProfile => {
            if let Some(laminates) = laminates {
                laminates.profiles.retain(|p| p.name != name);
            }
        }
        DefinitionKind::MassCase => project.mass_cases.retain(|c| c.name != name),
        DefinitionKind::MassItem => {
            if let Some(breakdown) = project.mass_breakdown.as_mut() {
                breakdown.items.retain(|i| i.name != name);
            } else if let Some(regulation) = project.load_cases.regulation.as_mut() {
                regulation.concentrated_masses.retain(|m| m.name != name);
            }
        }
        DefinitionKind::Point => project.reference_points.retain(|p| p.name != name),
        DefinitionKind::Speed | DefinitionKind::LoadFactor => {
            for table in defining_tables_mut(project, kind) {
                table.remove(name);
            }
        }
        // refused above
        DefinitionKind::Frame
        | DefinitionKind::CripplingCurve
        | DefinitionKind::LoadCaseTitle
        | DefinitionKind::AlphaDistribution
        | DefinitionKind::FuselageSegment => {}
    }
    Ok(())
}

// ---------------------------------------------------------------------
// assignments
// ---------------------------------------------------------------------

/// The kind [`assign`] sets at a place; None for the places with an editor
/// of their own (zones, airfoil stations, layers) and those nothing assigns.
fn assigned_kind(place: &Place) -> Option<DefinitionKind> {
    match place {
        Place::CarryThroughFloor
        | Place::WindowPosts
        | Place::BulkheadStack { .. }
        | Place::CapFlange { .. } => Some(DefinitionKind::Stack),
        Place::BulkheadFrame { .. } => Some(DefinitionKind::Frame),
        Place::ControlSurfaceSection { .. } => Some(DefinitionKind::Airfoil),
        Place::Zone { .. }
        | Place::RangeZone { .. }
        | Place::CapCripplingCurve { .. }
        | Place::AirfoilStation { .. }
        | Place::FowlerBase { .. }
        | Place::StackLayer { .. }
        | Place::Row { .. } => None,
    }
}

/// The names that [`assign`] takes at a place, in file order; none for a
/// place it does not serve. Stacks with a thickness distribution are left
/// out: these places have no span the distribution could run along. The
/// [`current`] name can therefore be missing here.
pub fn choices(project: &Project, place: &Place) -> Vec<String> {
    let Some(kind) = assigned_kind(place) else {
        return Vec::new();
    };
    let tapered = |name: &str| {
        let mut stacks = project.laminates.iter().flat_map(|l| &l.stacks);
        kind == DefinitionKind::Stack
            && stacks.any(|s| {
                let mut layers = s.layers.iter();
                s.name == name && layers.any(|l| l.thickness_distribution.is_some())
            })
    };
    let mut list = names(project, kind);
    list.retain(|name| !tapered(name));
    list.into_iter().map(String::from).collect()
}

/// The name a place holds; None: it holds none or does not exist.
pub fn current(project: &Project, place: &Place) -> Option<String> {
    let mut list = references(project).into_iter();
    list.find(|r| r.place == *place).map(|r| r.name)
}

/// Can the place be without a name ([`assign`] with None)?
pub fn is_optional(place: &Place) -> bool {
    matches!(
        place,
        Place::CarryThroughFloor
            | Place::WindowPosts
            | Place::BulkheadStack { .. }
            | Place::CapFlange { .. }
    )
}

/// Gives a place another definition, or none if it [`is_optional`]. Window
/// posts are created with their stack and go with it, with their note. False:
/// the place does not exist or the name is none of its [`choices`]; the
/// project is unchanged then.
pub fn assign(project: &mut Project, place: &Place, name: Option<&str>) -> bool {
    let allowed = match name {
        None => is_optional(place),
        Some(name) => {
            assigned_kind(place).is_some()
                && (current(project, place).as_deref() == Some(name)
                    || choices(project, place).iter().any(|c| c == name))
        }
    };
    allowed && set_name(project, place, name.map(String::from)).is_some()
}

fn bulkhead_mut(fuselage: &mut Fuselage, aft: bool) -> Option<&mut PressureBulkhead> {
    let [forward, rear] = fuselage.pressurization.as_mut()?.bulkheads_mut();
    Some(if aft { rear } else { forward })
}

/// [`assign`] without a look at the name.
fn set_name(project: &mut Project, place: &Place, name: Option<String>) -> Option<()> {
    let components = &mut project.components;
    match place {
        Place::CarryThroughFloor => {
            let block = &mut components.wing.carry_through;
            if name.is_some() {
                block.get_or_insert_default().floor_stack = name;
            } else if block
                .as_mut()
                .is_some_and(|c| c.floor_stack.take().is_some())
                && *block == Some(CarryThrough::default())
            {
                *block = None;
            }
        }
        Place::WindowPosts => {
            let posts = &mut components.fuselage.as_mut()?.window_posts;
            match (posts.as_mut(), name) {
                (Some(posts), Some(stack)) => posts.stack = stack,
                (_, name) => *posts = name.map(|stack| WindowPosts { stack, note: None }),
            }
        }
        Place::BulkheadStack { aft } => {
            bulkhead_mut(components.fuselage.as_mut()?, *aft)?.stack = name;
        }
        Place::BulkheadFrame { aft } => {
            bulkhead_mut(components.fuselage.as_mut()?, *aft)?.frame = name?;
        }
        Place::CapFlange { cutout } => {
            let cutout = components.fuselage.as_mut()?.cutouts.get_mut(*cutout)?;
            let profile = cutout.sill_longeron.as_mut()?.profile.as_mut()?;
            profile.flange_stack = name;
        }
        Place::ControlSurfaceSection { component, index } => {
            let surfaces = match component {
                ParentComponent::Wing => &mut components.wing.control_surfaces,
                ParentComponent::HorizontalTail => {
                    &mut components.horizontal_tail.as_mut()?.control_surfaces
                }
                ParentComponent::VerticalTail => {
                    &mut components.vertical_tail.as_mut()?.control_surfaces
                }
            };
            surfaces.get_mut(*index)?.section.as_mut()?.airfoil = name?;
        }
        _ => return None,
    }
    Some(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn key_of_a_table_is_renamed() {
        let mut table = BTreeMap::from([("fuel".to_string(), 80.0), ("pilot".to_string(), 90.0)]);
        rename_key(&mut table, "pilot", "crew");
        rename_key(&mut table, "baggage", "freight");
        let expected = [("crew".to_string(), 90.0), ("fuel".to_string(), 80.0)];
        assert_eq!(table, BTreeMap::from(expected));
    }
}
