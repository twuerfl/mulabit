//! Types of the aircraft project file (serde + JSON Schema).
//!
//! The project is the single source of truth of an aircraft: every
//! quantity is entered exactly once. Shared data (mass cases, speeds, load
//! factors, materials, strength settings) lives at the top level; the
//! components (wing, horizontal tail, vertical tail, fuselage) carry their
//! placement in the global aircraft axes and their own data. Quantities
//! that follow from others (tail arm, MAC, centre of gravity in % MAC,
//! LADA masses, LSTB data, ...) are derived by [`super::derive`] and never
//! entered. See docs/PROJECT.md.
//!
//! Global aircraft axes (all positions in metres):
//! * x aft from the datum (fuselage station FS, x = FS [in] * 0.0254),
//! * y to the right (butt line BL),
//! * z up (water line WL).

use crate::input::json::{AlphaPoint, HalfWidthPoint, Step, Symmetry, WingGeometry};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Value of `format` (identifies a project file).
pub const FORMAT_NAME: &str = "mulabit-project";

/// Version of the project format (semantic versioning).
pub const SCHEMA_VERSION: &str = "1.0.0";

/// MULABIT aircraft project: one file from which the component decks
/// (wing, horizontal tail, fuselage segments) are generated. Every quantity
/// is entered once; derived quantities are computed. Global axes: x aft
/// from the datum (FS), y right, z up [m]. All loads are LIMIT loads.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
#[schemars(title = "MULABIT project")]
pub struct Project {
    /// Always "mulabit-project".
    pub format: String,
    /// Version of this project format (semantic versioning), currently
    /// "1.0.0".
    pub schema_version: String,
    /// Aircraft name.
    pub name: String,
    /// Free text (sources, disclaimers); written into the header of every
    /// generated deck.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub description: Vec<String>,
    /// Named points in global coordinates (engine centre of gravity, wheels,
    /// ...): drawn in the three-view and referenced by load cases.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub reference_points: Vec<ReferencePoint>,
    /// Named flight speeds valid for all mass cases (equivalent air speed
    /// [km/h]), e.g. "VC", "VD", "VF". Mass-dependent speeds (VA) belong to
    /// the mass case.
    #[serde(default)]
    pub speeds_kmh: BTreeMap<String, f64>,
    /// Named LIMIT load factors, e.g. "maneuver_positive": 4.4.
    #[serde(default)]
    pub load_factors: BTreeMap<String, f64>,
    /// Centre-of-gravity limits (forward, aft).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cg_limits: Option<CgLimits>,
    /// Mass cases (masses, centre of gravity, fuel, mass-dependent speeds).
    pub mass_cases: Vec<MassCase>,
    /// Explicit mass breakdown (empty mass, mass items, derived fuselage
    /// structure); absent: the mass cases carry mass and centre of gravity
    /// alone (stick model: fuselage remainder mass).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass_breakdown: Option<MassBreakdown>,
    /// Aircraft-level aerodynamic data (longitudinal stability).
    #[serde(default)]
    pub aerodynamics: AircraftAerodynamics,
    /// Propeller, fuel consumption and cruise altitude of the performance
    /// (`mulabit project performance`, docs/PROJECT.md "Performance");
    /// absent: no performance, flight modes at sea level.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub performance: Option<PerformanceInput>,
    /// Material library shared by all components (SCHI cards of every
    /// generated deck, numbered 1, 2, ... in this order; after the
    /// materials generated from `laminates`).
    pub materials: MaterialLibrary,
    /// Ply and core materials and the named lay-up stacks of the zones
    /// (`layup_zones` of the components); absent: smeared library
    /// materials only.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub laminates: Option<Laminates>,
    /// Environments the strength and stability are shown in (docs/PROJECT.md
    /// "Material data per condition"): each selects the material data set
    /// of every zone and the load cases it applies to. The decks of every
    /// environment are run; the reported smallest margins are their
    /// envelope, the first environment gives the detailed listing. Absent:
    /// one run with the base values of the materials (condition "rt_dry").
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub environments: Vec<Environment>,
    /// Stiffness targets (maximum tip deflection, minimum torsional
    /// stiffness), evaluated against the computed decks.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub stiffness_targets: Vec<StiffnessTarget>,
    /// Strength evaluation (safety factor j, RF or MoS) for `project run`.
    #[serde(default)]
    pub strength: StrengthSettings,
    /// Buckling analysis of the skin and web panels (edge condition);
    /// absent: simply supported edges.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub buckling: Option<BucklingSettings>,
    /// Lay-up optimizer settings (`mulabit project optimize`,
    /// docs/OPTIMIZER.md); absent: the defaults.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub optimizer: Option<OptimizerSettings>,
    /// Settings of the stick model (normal modes, docs/MODES.md); absent:
    /// the defaults (hinged control surfaces).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub modes: Option<ModesSettings>,
    /// The airfoils, each contour once; the surfaces name them in
    /// `airfoil_stations`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub airfoils: Vec<Airfoil>,
    /// The components of the aircraft with their placement.
    pub components: Components,
    /// The load cases of all components (LIMIT loads).
    pub load_cases: LoadCases,
    /// Section polars already computed (docs/PROJECT.md "Kept polars"): not
    /// input, written on saving, never part of a comparison of projects.
    #[serde(default, skip_serializing_if = "PolarCache::is_empty")]
    pub polar_cache: PolarCache,
}

/// Computed section polars kept in the project file. Two projects that
/// differ only here are equal: the values are those the solver gives again.
#[derive(Clone, Debug, Default, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PolarCache {
    pub polars: Vec<StoredPolar>,
}

impl PartialEq for PolarCache {
    fn eq(&self, _: &PolarCache) -> bool {
        true
    }
}

impl PolarCache {
    pub fn is_empty(&self) -> bool {
        self.polars.is_empty()
    }
}

/// One kept polar.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct StoredPolar {
    /// Name and version of the section solver.
    pub solver: String,
    /// Key of the contour (hexadecimal; FNV-1a of its coordinates).
    pub contour: String,
    /// Control surface: hinge [chord fraction], deflection [rad].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flap: Option<[f64; 2]>,
    pub reynolds: f64,
    pub mach: f64,
    /// Per angle: alpha [deg], c_l, c_m (quarter chord), c_d, reliable (1/0).
    pub states: Vec<[f64; 5]>,
}

/// Name of the condition of the values given directly on a ply or core
/// material: room temperature, dry (MIL-HDBK-17-1F "RTD").
pub const BASE_CONDITION: &str = "rt_dry";

/// An environment of the substantiation: which material data set every
/// zone takes and which load cases it applies to. It is a choice of
/// material data, not a factor.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Environment {
    /// Name in the results (unique).
    pub name: String,
    /// Condition of every zone without an entry in `zones`: "rt_dry" (the
    /// base values of the materials) or the `condition` of a data set of
    /// the materials, e.g. "hot_wet".
    pub condition: String,
    /// Zones with another condition.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub zones: Vec<ZoneCondition>,
    /// Load cases of this environment: paragraphs of the airworthiness
    /// code ("23.473" includes "23.473(d)") or exact case titles; absent:
    /// all load cases.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub load_cases: Option<Vec<String>>,
}

/// The condition of one lay-up zone in an environment.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ZoneCondition {
    /// Component of the zone as in the results: "wing", "wing/<control
    /// surface>", "horizontal_tail", "vertical_tail", "fuselage/<segment>",
    /// or "fuselage" for the zone of this name in every segment.
    pub component: String,
    /// Name of the lay-up zone.
    pub zone: String,
    /// Condition of the zone.
    pub condition: String,
}

/// Moisture state of a material data set.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum MoistureState {
    /// As fabricated or dried.
    Dry,
    /// Conditioned to the moisture content of the data source.
    Wet,
}

impl MoistureState {
    /// German label.
    pub fn label(self) -> &'static str {
        match self {
            MoistureState::Dry => "trocken",
            MoistureState::Wet => "feucht",
        }
    }
}

/// The values of a ply material in one condition (complete set; density
/// and ply thickness are those of the material).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PlyCondition {
    /// Name of the condition, as a rule "hot_wet" or "hot_dry" ("rt_dry"
    /// is the material itself); at most 12 characters.
    pub condition: String,
    /// Test temperature [deg C].
    pub temperature_c: f64,
    /// Moisture state.
    pub moisture: MoistureState,
    /// Source of the values.
    pub source: String,
    /// Young's modulus along 1 [MPa].
    pub e1_mpa: f64,
    /// Young's modulus along 2 [MPa].
    pub e2_mpa: f64,
    /// In-plane shear modulus [MPa].
    pub g12_mpa: f64,
    /// Major Poisson's ratio nu12 [-].
    pub nu12: f64,
    /// Design strengths (allowables without safety factor) [MPa].
    pub strength: PlyStrengths,
}

/// The values of a core material in one condition (complete set: the
/// optional values must be given exactly where the material gives them;
/// density and cell size are those of the material).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CoreCondition {
    /// Name of the condition, as a rule "hot_wet" or "hot_dry" ("rt_dry"
    /// is the material itself); at most 12 characters.
    pub condition: String,
    /// Test temperature [deg C].
    pub temperature_c: f64,
    /// Moisture state.
    pub moisture: MoistureState,
    /// Source of the values.
    pub source: String,
    /// Transverse shear modulus G_xz [MPa].
    pub shear_modulus_xz_mpa: f64,
    /// Transverse shear modulus G_yz [MPa].
    pub shear_modulus_yz_mpa: f64,
    /// In-plane Young's modulus [MPa]; absent: 0 (only where the material
    /// has 0).
    #[serde(default)]
    pub e_in_plane_mpa: f64,
    /// In-plane shear modulus [MPa]; absent: 0 (only where the material
    /// has 0).
    #[serde(default)]
    pub g_in_plane_mpa: f64,
    /// Transverse shear strength [MPa] along the ribbon of a honeycomb (L,
    /// tau_xz); absent: the value across it (isotropic foam, or only the
    /// weaker value known).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shear_strength_xz_mpa: Option<f64>,
    /// Transverse shear strength [MPa] across the ribbon (W, tau_yz), the
    /// weaker direction.
    /// The single value `shear_strength_mpa` of older files is read as this one
    /// ([`read_former_core_fields`]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shear_strength_yz_mpa: Option<f64>,
    /// Compressive strength [MPa].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub compressive_strength_mpa: Option<f64>,
    /// Through-thickness compression modulus E_z [MPa].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub e_through_thickness_mpa: Option<f64>,
}

/// A named point in global coordinates.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ReferencePoint {
    /// Name used by references (e.g. "engine_cg").
    pub name: String,
    /// Label in the drawings; absent: the name.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    /// x [m] (aft from the datum).
    pub x_m: f64,
    /// z [m] (up).
    #[serde(default)]
    pub z_m: f64,
}

/// A centre-of-gravity position: absolute x or percent of the wing MAC.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum CgPosition {
    /// x [m] in global axes.
    #[serde(rename = "x_m")]
    XM(f64),
    /// Percent of the wing mean aerodynamic chord (from its leading edge).
    MacPct(f64),
}

/// Centre-of-gravity limits: one pair for every mass
/// (`{"forward": .., "aft": ..}`) or a list of pairs by mass
/// (`[{"mass_kg": .., "forward": .., "aft": ..}, ..]`), linear between the
/// masses and constant beyond them (docs/PROJECT.md "Centre-of-gravity
/// limits").
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(
    untagged,
    expecting = "cg_limits: {\"forward\": .., \"aft\": ..} or a list of {\"mass_kg\": .., \"forward\": .., \"aft\": ..} (positions {\"x_m\": ..} or {\"mac_pct\": ..})"
)]
pub enum CgLimits {
    /// The same limits at every mass.
    Constant(ConstantCgLimits),
    /// Limits that depend on the mass.
    ByMass(Vec<CgLimitPoint>),
}

/// Forward and aft centre-of-gravity limits valid for every mass.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ConstantCgLimits {
    /// Forward limit.
    pub forward: CgPosition,
    /// Aft limit.
    pub aft: CgPosition,
}

/// Forward and aft centre-of-gravity limits at one aircraft mass.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CgLimitPoint {
    /// Aircraft mass of this point [kg].
    pub mass_kg: f64,
    /// Forward limit at this mass.
    pub forward: CgPosition,
    /// Aft limit at this mass.
    pub aft: CgPosition,
}

/// A mass case.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MassCase {
    /// Name used by load cases (e.g. "A").
    pub name: String,
    /// Description.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub title: Option<String>,
    /// Total aircraft mass including fuel [kg].
    pub mass_kg: f64,
    /// Fuel in the wing tank [kg] (part of `mass_kg`; carried as ballast
    /// distribution by the wing deck).
    #[serde(default)]
    pub fuel_kg: f64,
    /// Centre of gravity. Without `mass_breakdown` it is required and
    /// used. With a mass breakdown the centre of gravity is derived from
    /// the mass items; an entered value is then only a check (deviation
    /// reported, docs/PROJECT.md "Mass breakdown").
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cg: Option<CgPosition>,
    /// Loaded payload and fuel items of the mass breakdown in this case:
    /// item name -> mass [kg] (per side for a mirrored item). Items not
    /// listed are empty in this case. The wing tank fuel is `fuel_kg`.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub loading_kg: BTreeMap<String, f64>,
    /// Mass-dependent named speeds (equivalent air speed [km/h]), e.g. "VA";
    /// they override the aircraft speeds of the same name.
    #[serde(default)]
    pub speeds_kmh: BTreeMap<String, f64>,
}

/// Explicit mass breakdown of the aircraft (docs/PROJECT.md "Mass
/// breakdown"): the empty mass is entered once, every modelled part of it
/// is a component mass (wing, horizontal tail with their control surfaces),
/// a mass balance or an `empty` item; the fuselage structure is the only
/// derived quantity (empty mass minus everything modelled). Each mass case
/// adds its loaded payload/fuel items and the wing tank fuel and must sum
/// to its `mass_kg`; its centre of gravity follows from the items.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MassBreakdown {
    /// Empty mass of the aircraft [kg] (structure, engine group, systems,
    /// landing gear, unusable fuel and oil as defined by the source).
    pub empty_mass_kg: f64,
    /// Source of the empty mass (document, page).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
    /// Free text (assumptions).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
    /// Centre of gravity of the empty aircraft (weighing). Given: the
    /// centre of gravity of the derived fuselage structure follows from it
    /// (its distribution proportional to the perimeter times a linear
    /// ramp); absent: the structure is distributed proportional to the
    /// perimeter alone and the empty CG follows.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub empty_cg: Option<CgPosition>,
    /// The mass items (empty-mass parts, payload, fuel outside the wing
    /// tank).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub items: Vec<MassItem>,
    /// Non-structural exterior finish (paint system: filler, primer,
    /// topcoat) on the outer skin: an areal mass without stiffness or
    /// strength. It adds to the section mass per length (stick model,
    /// fuselage line mass) and never enters a deck. Wing, horizontal and
    /// vertical tail: part of their component mass (only its spanwise
    /// shape changes); fuselage: a modelled part of the empty mass that
    /// reduces the derived fuselage structure. Absent: no finish.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub finish: Option<Finish>,
}

/// Non-structural exterior finish (docs/PROJECT.md "Mass breakdown").
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Finish {
    /// Label in tables; absent: "Lackierung".
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    /// Mass per wetted area [kg/m^2] (all coats together).
    pub areal_mass_kg_per_m2: f64,
    /// Components whose exterior skin carries the finish; absent or empty:
    /// every component present (wing, horizontal tail, vertical tail,
    /// fuselage outside the engine compartment).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub components: Vec<MassAttachment>,
    /// Source of the value (document, page).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
    /// Free text (assumptions, estimates).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

impl Finish {
    /// Areal mass on the given component [kg/m^2] (0 if not listed).
    pub fn areal_mass_on(&self, component: MassAttachment) -> f64 {
        if self.components.is_empty() || self.components.contains(&component) {
            self.areal_mass_kg_per_m2
        } else {
            0.0
        }
    }
}

impl Project {
    /// Role of `components.horizontal_tail` (default without one: aft
    /// tail).
    pub fn horizontal_surface_role(&self) -> HorizontalSurfaceRole {
        self.components
            .horizontal_tail
            .as_ref()
            .map_or(HorizontalSurfaceRole::Tail, |t| t.role)
    }

    /// Areal mass of the exterior finish on a component [kg/m^2]: 0
    /// without a mass breakdown, without a finish or if the component is
    /// not listed.
    pub fn finish_areal_mass_kg_per_m2(&self, component: MassAttachment) -> f64 {
        self.mass_breakdown
            .as_ref()
            .and_then(|b| b.finish.as_ref())
            .map_or(0.0, |f| f.areal_mass_on(component))
    }
}

/// Category of a mass item.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum MassCategory {
    /// Part of the empty mass: present in every mass case with `mass_kg`.
    Empty,
    /// Payload (occupants, baggage): present only in the mass cases that
    /// list it in `loading_kg`.
    Payload,
    /// Fuel outside the wing tank: as payload.
    Fuel,
}

/// The structural component carrying a mass item (stick model, loads).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum MassAttachment {
    /// Fuselage beam (and the fuselage segments' concentrated masses).
    Fuselage,
    /// Wing beam at the item's span station |y|.
    Wing,
    /// Horizontal-tail beam at |y|.
    HorizontalTail,
    /// Vertical tail (no beam: carried by the fuselage). The item includes
    /// the vertical-tail control-surface masses (not their mass balances),
    /// as a wing or tail component mass includes its control surfaces.
    VerticalTail,
}

/// A position in global axes [m].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ItemPosition {
    /// x [m] (aft from the datum).
    pub x_m: f64,
    /// y [m] (right); a mirrored item gives its right-hand side.
    #[serde(default)]
    pub y_m: f64,
    /// z [m] (up).
    #[serde(default)]
    pub z_m: f64,
}

/// Inertia tensor about the item's own centre of gravity in global axes
/// [kg m^2] (I_xy = -INT x y dm etc., the tensor convention of the stick
/// model's point masses).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct InertiaTensor {
    pub xx: f64,
    pub yy: f64,
    pub zz: f64,
    #[serde(default)]
    pub xy: f64,
    #[serde(default)]
    pub xz: f64,
    #[serde(default)]
    pub yz: f64,
}

/// Edge lengths of a homogeneous cuboid along x, y, z [m] (an estimate
/// of an item's inertia: I_xx = m (l_y^2 + l_z^2)/12, ...).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct InertiaBox {
    pub x_m: f64,
    pub y_m: f64,
    pub z_m: f64,
}

/// A mass item of the mass breakdown.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MassItem {
    /// Name (unique; referenced by `mass_cases[].loading_kg` and by
    /// `load_cases.regulation.engine.mass`).
    pub name: String,
    /// Label in tables and drawings; absent: the name.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    pub category: MassCategory,
    /// Mass [kg] (per side for a mirrored item). `empty`: the mass in every
    /// case; `payload`/`fuel`: the largest loadable mass (a larger loading
    /// is a warning).
    pub mass_kg: f64,
    /// The structural component carrying the item.
    pub attached_to: MassAttachment,
    /// Position of the centre of gravity in flight (retracted landing
    /// gear) as a named point (x, z of a reference or derived point; y from
    /// `position.y_m` if given); give `at` or `position`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub at: Option<String>,
    /// Position of the centre of gravity in flight (retracted landing
    /// gear) [m].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub position: Option<ItemPosition>,
    /// Item on both sides at +y and -y (mass, loading and inertia per
    /// side; the left one mirrored).
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub mirrored: bool,
    /// Position with the landing gear extended: used by the ground cases
    /// of the load generator (23.473(g), 23.499(c) inertia of the fuselage
    /// segment masses); not by flight cases and the normal modes.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub extended_position: Option<ItemPosition>,
    /// Inertia about the own centre of gravity [kg m^2]; absent (and no
    /// `inertia_box`): a point mass. Scales with the loaded mass of a
    /// payload/fuel item.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inertia_kg_m2: Option<InertiaTensor>,
    /// Inertia estimated as a homogeneous cuboid of the item's mass (not
    /// together with `inertia_kg_m2`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inertia_box: Option<InertiaBox>,
    /// Source of the values (document, page).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
    /// Free text (assumptions, estimates).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// Aircraft-level aerodynamic data.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct AircraftAerodynamics {
    /// Forward shift of the neutral point of wing and fuselage against the
    /// wing [% of the wing MAC]. Absent: calculated with the slender body in
    /// the vortex lattice, without it from the widths of the fuselage
    /// (Multhopp, NACA TM 1036); 0 without `components.fuselage`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fuselage_neutral_point_shift_mac_pct: Option<f64>,
    /// Downwash parameter beta_L of the LSTB card; absent: program default.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub downwash_parameter: Option<f64>,
    /// Maximum lift coefficient of the aircraft, flaps retracted [-]: the
    /// primary stall input. The 1-g stall speed of every mass case is
    /// derived, VS = sqrt(2 m g / (rho0 S CL_max)) (rho0 ISA sea level,
    /// EAS), and gives the stall curve of the V-n diagram (CS 23.333(d)),
    /// the check VA >= VS sqrt(n_max) (CS 23.335(c)(1)) and VF >= 1.4 VS
    /// (CS 23.345(b)). Absent: VS = VA / sqrt(n_max) is assumed.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cl_max_clean: Option<f64>,
    /// Maximum lift coefficient, flaps fully extended [-] (VSF of the flap
    /// envelope, check VF >= 1.8 VSF of CS 23.345(b)); absent: the clean
    /// value.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cl_max_flaps: Option<f64>,
    /// Minimum (negative) lift coefficient, flaps retracted [-]: negative
    /// stall curve VS_neg = sqrt(2 m g / (rho0 S |CL_min|)); absent:
    /// VS_neg = VS.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cl_min: Option<f64>,
    /// Upwash factor at the canard 1 + d eps_u/d alpha [-] (wing upwash
    /// ahead of the wing; only with `components.horizontal_tail.role`
    /// `canard`, must be >= 1), for the regulation loads: canard gust
    /// increments (23.425(d)), elevator angles and the canard share of the
    /// airplane lift slope (23.341(c)). Absent: from the vortex lattice of
    /// the airplane. Enter it with its source in `canard_upwash_note`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub canard_upwash_factor: Option<f64>,
    /// Source / derivation of `canard_upwash_factor` (free text).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub canard_upwash_note: Option<String>,
    /// Number of panels of the vortex lattice; absent: the defaults.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lattice: Option<LatticePanels>,
    /// The fuselage in the vortex lattice; absent: from its outline.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub slender_body: Option<SlenderBodyInput>,
    /// Drag polar of the airplane in cruise, for the flight modes
    /// (`mulabit project stability`); absent: they are computed without
    /// drag, the damping of the phugoid is then not given.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drag: Option<DragPolar>,
    /// Empirical drag of what the computed drag leaves out (docs/PROJECT.md
    /// "Drag polar"); absent: none, the computed drag is then a lower bound.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drag_penalty: Option<DragPenalty>,
}

/// Empirical drag of the parts the computed drag leaves out.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct DragPenalty {
    /// Share of the computed parasite drag (sections, fins, fuselage)
    /// added for interference, cooling, gaps, leakage and protuberances
    /// [-].
    #[serde(default)]
    pub fraction: f64,
    /// Drag area D/q of the landing gear in flight [m^2]; 0 when it is
    /// retracted. Complete fixed gears of a 1360 kg airplane: 0.05 to
    /// 0.36 m^2 (NACA Report 485).
    #[serde(default)]
    pub landing_gear_area_m2: f64,
    /// Drag area D/q of anything else [m^2] (antennas, nacelles, ...).
    #[serde(default)]
    pub other_area_m2: f64,
    /// Source of the values (or "assumption").
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// Input of the performance of a propeller airplane.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PerformanceInput {
    /// Efficiency of the propeller, thrust power over shaft power [-],
    /// one value for every speed.
    pub propeller_efficiency: f64,
    /// Specific fuel consumption at the shaft [kg/kWh].
    pub fuel_consumption_kg_per_kwh: f64,
    /// Power of the engine at altitude against that at sea level.
    pub power_lapse: PowerLapse,
    /// Altitude of the cruise [m], ISA: range and endurance, and the
    /// flight modes at VC.
    pub cruise_altitude_m: f64,
    /// Fuel reserve [min] of flight at the maximum continuous power at the
    /// cruise altitude, kept out of range and endurance; absent: none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reserve_min: Option<f64>,
    /// Take-off and landing distance; absent: not computed. Needs the
    /// propeller diameter (`load_cases.regulation.engine.propeller`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub runway: Option<RunwayInput>,
    /// Blade data of the propeller: thrust and efficiency over the speed by
    /// blade elements instead of the constant `propeller_efficiency`.
    /// Needs diameter and number of blades
    /// (`load_cases.regulation.engine.propeller`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub propeller: Option<PropellerModelInput>,
    /// Source of the values (or "assumption").
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// Runway of the take-off and landing distance: level, dry, no wind, ISA.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct RunwayInput {
    /// Altitude of the airfield [m].
    pub altitude_m: f64,
    /// Rolling friction coefficient of the take-off roll [-].
    pub rolling_friction: f64,
    /// Braking friction coefficient of the landing roll [-], the mean over
    /// the roll with the full weight on the wheels.
    pub braking_friction: f64,
    /// Drag area D/q [m^2] of the extended landing gear and flaps, added to
    /// the drag of the clean airplane.
    #[serde(default)]
    pub extended_drag_area_m2: f64,
    /// Source of the values (or "assumption").
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

impl RunwayInput {
    /// Assumption for a new entry in the GUI: sea level, dry paved runway,
    /// moderate braking.
    pub fn dry_paved() -> RunwayInput {
        RunwayInput {
            altitude_m: 0.0,
            rolling_friction: 0.04,
            braking_friction: 0.3,
            extended_drag_area_m2: 0.0,
            note: Some("assumption: dry paved runway, moderate braking".into()),
        }
    }
}

/// Blades of the propeller for the performance (docs/PROJECT.md
/// "Propeller").
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PropellerModelInput {
    /// Fixed pitch or constant speed.
    pub pitch: PitchControl,
    /// Chord at 0.75 R over the diameter [-]; scales the blade. Absent: as
    /// the blade form has it (standard blade: 0.061).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chord_diameter_ratio: Option<f64>,
    /// Form of the blade from the root to the tip; absent: the blade 5868-9
    /// of NACA Report 640 (Clark Y).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub blade_stations: Vec<BladeStation>,
    /// Thrust on the airplane over that of the free propeller [-]: drag of
    /// the parts in the slipstream, blockage of the fuselage.
    pub installation_factor: f64,
    /// Source of the values (or "assumption").
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// Blade angle, at 0.75 R against the flat lower side of the section.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum PitchControl {
    /// Fixed blade angle.
    Fixed {
        /// Blade angle [deg].
        angle_deg: f64,
    },
    /// Constant speed: the governor sets the angle between the stops.
    ConstantSpeed {
        /// Low-pitch stop [deg].
        least_deg: f64,
        /// High-pitch stop [deg].
        largest_deg: f64,
    },
}

impl PitchControl {
    /// Assumptions for a new entry in the GUI: usual angles of light
    /// airplanes.
    pub const ASSUMED_FIXED: PitchControl = PitchControl::Fixed { angle_deg: 22.0 };
    pub const ASSUMED_CONSTANT_SPEED: PitchControl = PitchControl::ConstantSpeed {
        least_deg: 14.0,
        largest_deg: 45.0,
    };
}

impl PropellerModelInput {
    /// Assumption for a new entry in the GUI: constant speed, the standard
    /// blade; the installation factor is the measured efficiency with a
    /// nacelle over the computed one (NACA Report 640).
    pub fn assumed() -> PropellerModelInput {
        PropellerModelInput {
            pitch: PitchControl::ASSUMED_CONSTANT_SPEED,
            chord_diameter_ratio: None,
            blade_stations: Vec::new(),
            installation_factor: 0.96,
            note: Some("assumption: constant speed, standard blade".into()),
        }
    }
}

/// One radius of the propeller blade.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct BladeStation {
    /// r/R [-], rising.
    pub radius_ratio: f64,
    /// Chord over the diameter [-].
    pub chord_diameter_ratio: f64,
    /// Thickness over the chord [-].
    pub thickness_ratio: f64,
    /// Geometric pitch over the diameter [-], pi r/R tan(blade angle), at
    /// any one setting: only the twist is used.
    pub pitch_diameter_ratio: f64,
}

/// Power at altitude P / P0 over the density ratio sigma = rho / rho0.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum PowerLapse {
    /// Piston engine without supercharger: 1.132 sigma - 0.132
    /// (Gagg and Farrar 1934).
    NaturallyAspirated,
    /// sigma^n with the exponent n (turbine, supercharged engine above its
    /// critical altitude).
    DensityPower(f64),
}

/// Drag polar C_D = C_D0 + C_L^2 / (pi A e).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct DragPolar {
    /// Drag coefficient without lift, with the wing area [-].
    pub zero_lift: f64,
    /// Oswald factor e of the induced drag [-].
    pub oswald_factor: f64,
}

/// The fuselage in the vortex lattice (docs/PROJECT.md "Fuselage in the
/// lattice"), in the terms of the CAERO2 and PAERO2 cards: a straight slender
/// body that carries the force inside a tube of interference elements that
/// keeps the flow of the surfaces out of it. Everything absent comes from the
/// outline `components.fuselage`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields, default)]
pub struct SlenderBodyInput {
    /// `false`: the surfaces go through the plane of symmetry as if there
    /// were no fuselage, the neutral point is shifted after Multhopp.
    pub active: bool,
    /// Height of the straight axis, global z [m] (CAERO2 Z1).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub axis_z_m: Option<f64>,
    /// Height / width of all sections, which are ellipses [-] (PAERO2 AR).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub height_to_width: Option<f64>,
    /// Slender-body elements of equal length from nose to tail, 2 to 80 [-]
    /// (CAERO2 NSB).
    pub slender_elements: u32,
    /// Instead: limits of the elements with the half width of the body there
    /// (CAERO2 LSB, PAERO2 LRSB).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub slender_stations: Vec<HalfWidthPoint>,
    /// Interference elements along fuselage and surfaces, 1 to 80 [-]
    /// (CAERO2 NINT); absent: each as long as half the width of the tube.
    /// Much shorter ones make the equations badly conditioned.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tube_elements: Option<u32>,
    /// Instead: limits of the elements with the half width of the tube there
    /// (CAERO2 LINT, PAERO2 LRIB). A surface ends at the skin of the tube.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub tube_stations: Vec<HalfWidthPoint>,
    /// Points around the skin of the tube at which the flow is asked, 8 to 72
    /// [-]. They keep clear of the roots of the surfaces.
    pub skin_points: u32,
    /// Instead: their angles from the side (+y) upward [deg], rising within
    /// one turn, at least 4 (PAERO2 LTH1). None may lie at a root.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub skin_angles_deg: Vec<f64>,
    /// Surfaces whose vortices are mirrored in the tube (PAERO1 B1).
    pub surfaces: Vec<BodySurface>,
}

/// Lifting surface that belongs to the fuselage.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum BodySurface {
    /// Wing with the fins on its tips.
    Wing,
    /// Tail, canard or V-tail.
    HorizontalTail,
}

impl Default for SlenderBodyInput {
    fn default() -> Self {
        SlenderBodyInput {
            active: true,
            axis_z_m: None,
            height_to_width: None,
            slender_elements: 40,
            slender_stations: Vec::new(),
            tube_elements: None,
            tube_stations: Vec::new(),
            skin_points: 24,
            skin_angles_deg: Vec::new(),
            surfaces: vec![BodySurface::Wing, BodySurface::HorizontalTail],
        }
    }
}

impl SlenderBodyInput {
    /// Allowed elements [-]; above, only the time grows.
    pub const SLENDER_ELEMENTS: std::ops::RangeInclusive<u32> = 2..=80;
    pub const TUBE_ELEMENTS: std::ops::RangeInclusive<u32> = 1..=80;
    /// Allowed points around the skin [-].
    pub const SKIN_POINTS: std::ops::RangeInclusive<u32> = 8..=72;

    pub fn counts_valid(&self) -> bool {
        Self::SLENDER_ELEMENTS.contains(&self.slender_elements)
            && self
                .tube_elements
                .is_none_or(|n| Self::TUBE_ELEMENTS.contains(&n))
            && Self::SKIN_POINTS.contains(&self.skin_points)
    }
}

/// Panels of the vortex lattice of the airplane (docs/PROJECT.md "Vortex
/// lattice"). Their limits follow the planform, the ends of the control
/// surfaces and the hinge lines; entered is only how many there are.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields, default)]
pub struct LatticePanels {
    /// Strips across one half of the wing, 4 to 60 [-].
    pub wing_strips: u32,
    /// Strips across one half of the tail, canard or V-tail, 4 to 60 [-].
    pub horizontal_strips: u32,
    /// Strips of a fin on the wing tip, 4 to 60 [-].
    pub tip_fin_strips: u32,
    /// Rows along the chord of every surface, 3 to 16 [-].
    pub chord_rows: u32,
}

impl Default for LatticePanels {
    fn default() -> Self {
        LatticePanels {
            wing_strips: 30,
            horizontal_strips: 16,
            tip_fin_strips: 10,
            chord_rows: 8,
        }
    }
}

impl LatticePanels {
    /// Allowed strips [-]. Below the lower limit the span distribution is
    /// not resolved, above the upper one the time grows (third power)
    /// without a change of the result.
    pub const STRIPS: std::ops::RangeInclusive<u32> = 4..=60;
    /// Allowed rows [-]: a control surface needs two and the part ahead of
    /// its hinge line one.
    pub const ROWS: std::ops::RangeInclusive<u32> = 3..=16;

    /// Are all numbers inside their limits?
    pub fn valid(&self) -> bool {
        [
            self.wing_strips,
            self.horizontal_strips,
            self.tip_fin_strips,
        ]
        .iter()
        .all(|n| Self::STRIPS.contains(n))
            && Self::ROWS.contains(&self.chord_rows)
    }
}

/// Force unit of the material values.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ForceUnit {
    /// Newton (N/cm^2).
    #[default]
    Newton,
    /// Kilogram-force (kgf/cm^2, the original unit).
    Kgf,
}

/// The shared material library.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MaterialLibrary {
    /// Force unit of the moduli and allowables (per cm^2).
    #[serde(default)]
    pub force_unit: ForceUnit,
    /// The materials; number k (1-based) in the shells is entry k. The
    /// first one is the reference modulus of the printed bending stresses.
    pub items: Vec<LibraryMaterial>,
}

/// A material of the library (card SCHI).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LibraryMaterial {
    /// Name (at most 35 characters).
    pub name: String,
    /// Spanwise Young's modulus [force unit/cm^2].
    pub e_spanwise_per_cm2: f64,
    /// Chordwise Young's modulus [force unit/cm^2].
    pub e_chordwise_per_cm2: f64,
    /// Shear modulus [force unit/cm^2].
    pub shear_modulus_per_cm2: f64,
    /// Density [g/cm^3].
    pub density_g_per_cm3: f64,
    /// Allowable normal stress (design value without safety factor) [force
    /// unit/cm^2].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sigma_allowable_per_cm2: Option<f64>,
    /// Allowable shear stress [force unit/cm^2].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tau_allowable_per_cm2: Option<f64>,
}

/// Strength evaluation settings (`[strength]` of the run parameters).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct StrengthSettings {
    /// Safety factor j applied to the limit loads.
    pub safety_factor: f64,
    /// Reported margin: "rf" (reserve factor) or "mos" (margin of safety).
    pub margin: MarginSetting,
}

impl Default for StrengthSettings {
    fn default() -> Self {
        let params = crate::strength::StrengthParams::default();
        StrengthSettings {
            safety_factor: params.safety_factor,
            margin: MarginSetting::Rf,
        }
    }
}

/// Settings of the stick model (docs/MODES.md).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ModesSettings {
    /// Model of the control surfaces; absent: hinged.
    #[serde(default)]
    pub control_surfaces: ControlSurfaceModel,
}

/// How the control surfaces enter the stick model.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ControlSurfaceModel {
    /// Rigid point masses on the nearest node of the parent (no hinge
    /// rotation).
    Rigid,
    /// Beams of their own along the hinge line, joined to the parent at
    /// the two hinges with the rotation about the hinge axis released and
    /// held by the actuator (spring or rigid).
    #[default]
    Hinged,
}

/// Settings of the panel buckling analysis (docs/BUCKLING.md).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct BucklingSettings {
    /// Edge condition of every panel at spars/webs, ribs and frames.
    #[serde(default)]
    pub edges: BucklingEdges,
    /// Spar-cap crippling (optional, default: none): names of the lay-up
    /// zones that are spar caps. Their strips at a web junction (narrower
    /// than 10 stack thicknesses) are checked as a column on the elastic
    /// foundation of the web, pinned at the ribs (docs/BUCKLING.md
    /// "Spar-cap crippling").
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cap_crippling_zones: Vec<String>,
}

/// Settings of the lay-up optimizer (docs/OPTIMIZER.md). The optimizer
/// sizes the ply groups (`count` layers) and cores of the lay-up zones for
/// minimum mass under the strength, buckling, minimum lay-up, stiffness
/// and manufacturing constraints. Every field has a default.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct OptimizerSettings {
    /// Optional manufacturing rules (all off by default).
    #[serde(default)]
    pub rules: ManufacturingRules,
    /// Step of the core thickness [mm] (available sheet thicknesses);
    /// default 1.
    #[serde(default = "default_core_thickness_step_mm")]
    pub core_thickness_step_mm: f64,
    /// Smallest core thickness the optimizer may choose [mm] (the zone's
    /// minimum lay-up may require more); default 2.
    #[serde(default = "default_core_thickness_min_mm")]
    pub core_thickness_min_mm: f64,
    /// Largest core thickness [mm]; default 30.
    #[serde(default = "default_core_thickness_max_mm")]
    pub core_thickness_max_mm: f64,
    /// Largest number of plies of one ply group (stack layer); default 20.
    #[serde(default = "default_max_plies_per_group")]
    pub max_plies_per_group: u32,
    /// Iteration limit of the continuous stage per component; default 25.
    /// Reached without convergence: the report says so and the search can
    /// go on.
    #[serde(default = "default_max_iterations")]
    pub max_iterations: u32,
    /// Iteration limit of the discrete search per component; default 100
    /// (the Starship canard needs more than 25).
    #[serde(default = "default_max_search_iterations")]
    pub max_search_iterations: u32,
    /// Limit of the design evaluations per component (both stages);
    /// default 1500.
    #[serde(default = "default_max_evaluations")]
    pub max_evaluations: u32,
    /// Zones kept as they are, as "<component>/<zone>" (e.g.
    /// "wing/spar_web", "wing/aileron/skin", "fuselage/rear/skin"), or all
    /// zones of a component ("wing", "wing/aileron", "fuselage/rear"); the
    /// web of a fixed web zone also keeps its position.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub fixed_zones: Vec<String>,
    /// Design variables kept at their input value (still counted in the
    /// constraints and the mass), as ids: "<component>/<zone>/plies/<layer>",
    /// "<component>/<zone>/taper/<layer>",
    /// "<component>/<zone>/core_thickness/<layer>",
    /// "<component>/<zone>/core_material/<layer>" (layer: 1-based in the
    /// zone's stack), "<component>/<zone>/topology" (ply groups added or
    /// removed), "<component>/<zone>/construction" (solid laminate tried in
    /// place of a sandwich), "<surface>/web/<number>" (web position of wing,
    /// horizontal_tail, vertical_tail). Absent: every variable active.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub inactive_variables: Vec<String>,
    /// Checks the optimizer leaves out of its constraints (default: none):
    /// "section_strength", "ply_strength", "panel_buckling", "wrinkling",
    /// "dimpling", "crimping", "column_buckling", "crippling",
    /// "damage_tolerance". Only
    /// the optimization changes: `project run` evaluates every check, and
    /// the report of the optimizer shows the margins left out
    /// (docs/OPTIMIZER.md "Checks left out").
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub excluded_checks: Vec<super::critical::MarginCheck>,
    /// Web positions of the lifting surfaces as design variables (main
    /// spar ± `spar_position_range_pct`, auxiliary webs within their
    /// bounds; control-surface hinge spars stay); default true.
    #[serde(default = "default_true")]
    pub move_webs: bool,
    /// Range of the main spar (first web) around its input position [%
    /// chord]; default 5.
    #[serde(default = "default_spar_position_range_pct")]
    pub spar_position_range_pct: f64,
    /// Grid step of the web positions [% chord]; default 0.5.
    #[serde(default = "default_web_position_step_pct")]
    pub web_position_step_pct: f64,
    /// Smallest distance of an auxiliary web ahead of the most forward
    /// hinge line of the component's control surfaces [% chord] (hinge
    /// fittings, control-surface nose); default 3.
    #[serde(default = "default_web_control_surface_clearance_pct")]
    pub web_control_surface_clearance_pct: f64,
    /// Smallest distance between two webs [% chord]; default 10.
    #[serde(default = "default_min_web_spacing_pct")]
    pub min_web_spacing_pct: f64,
    /// Ply groups may be removed and added (project ply materials, angles
    /// 0/±45/90) and the core material may change (project core
    /// materials); a sandwich may lose its core, a solid laminate gets none;
    /// default true.
    #[serde(default = "default_true")]
    pub change_topology: bool,
    /// Largest number of ply groups added to one zone; default 2.
    #[serde(default = "default_max_added_groups_per_zone")]
    pub max_added_groups_per_zone: u32,
    /// Tapered ply groups (LIVT thickness distributions, spar caps) as
    /// ply counts per computed station; default true.
    #[serde(default = "default_true")]
    pub taper: bool,
    /// Length of the ramp of one dropped ply [ply thicknesses]; default
    /// 20.
    #[serde(default = "default_ply_drop_spacing_plies")]
    pub ply_drop_spacing_plies: f64,
    /// Largest number of plies dropped at one station; default 4.
    #[serde(default = "default_max_plies_dropped_per_station")]
    pub max_plies_dropped_per_station: u32,
    /// Optional frequency constraints of the stick model (off when
    /// absent).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub frequency_limits: Option<FrequencyLimits>,
    /// Sensitivities of the continuous stage (docs/OPTIMIZER.md,
    /// "Sensitivities"): "finite_difference" (default: one full evaluation
    /// per variable) or "analytic" (faster: buckling from the eigenvalue
    /// sensitivity of the Ritz modes, the other responses from a re-run of
    /// the section analysis; may end at a heavier design).
    #[serde(default, skip_serializing_if = "SensitivityMethod::is_default")]
    pub sensitivities: SensitivityMethod,
    /// Design the search starts from (docs/OPTIMIZER.md, "Starting
    /// design"): "input" (default, the entered lay-up) or "generic" (the same
    /// number of plies in every group and the same core in every zone, as much
    /// as the component needs).
    #[serde(default, skip_serializing_if = "StartDesign::is_default")]
    pub start: StartDesign,
    /// Solution of the MMA subproblem in the continuous stage
    /// (docs/OPTIMIZER.md, "Subproblem"): "interior_point" (default,
    /// robust with many active taper rules) or "dual".
    #[serde(default, skip_serializing_if = "SubproblemMethod::is_default")]
    pub subproblem: SubproblemMethod,
}

/// Where the search of the optimizer starts.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum StartDesign {
    /// The lay-up of the project.
    #[default]
    Input,
    /// A uniform lay-up: the entered ply counts and core thicknesses do not
    /// matter, only which plies a zone has.
    Generic,
}

impl StartDesign {
    fn is_default(&self) -> bool {
        *self == StartDesign::default()
    }
}

/// How the continuous stage solves the subproblem of an MMA step.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum SubproblemMethod {
    /// Dual Newton method of the MMA code; with many active rows it can
    /// give up early, the step is then rejected.
    Dual,
    /// Primal-dual interior-point method.
    #[default]
    InteriorPoint,
}

impl SubproblemMethod {
    fn is_default(&self) -> bool {
        *self == SubproblemMethod::default()
    }
}

/// How the continuous stage of the optimizer computes its sensitivities.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum SensitivityMethod {
    /// Semi-analytic: per variable the section analysis is re-run and the
    /// plate buckling factors follow from the recorded Ritz modes.
    Analytic,
    /// One full evaluation (all buckling solves) per variable.
    #[default]
    FiniteDifference,
}

impl SensitivityMethod {
    fn is_default(&self) -> bool {
        *self == SensitivityMethod::default()
    }
}

/// Frequency constraints of the optimizer from the stick model
/// (docs/MODES.md): every given limit is a constraint; the mass case is
/// the first one unless named.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FrequencyLimits {
    /// Smallest ratio f(1st wing torsion) / f(1st wing bending), the
    /// smaller of the symmetric and the antisymmetric pair.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_wing_torsion_bending_ratio: Option<f64>,
    /// Smallest frequency of the first wing torsion mode (symmetric or
    /// antisymmetric) [Hz].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_wing_torsion_frequency_hz: Option<f64>,
    /// Mass case of the modes; absent: the first.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass_case: Option<String>,
}

fn default_core_thickness_step_mm() -> f64 {
    1.0
}
fn default_core_thickness_min_mm() -> f64 {
    2.0
}
fn default_core_thickness_max_mm() -> f64 {
    30.0
}
fn default_max_plies_per_group() -> u32 {
    20
}
fn default_max_iterations() -> u32 {
    25
}
fn default_max_search_iterations() -> u32 {
    100
}
fn default_max_evaluations() -> u32 {
    1500
}
fn default_true() -> bool {
    true
}
fn default_spar_position_range_pct() -> f64 {
    5.0
}
fn default_web_position_step_pct() -> f64 {
    0.5
}
fn default_web_control_surface_clearance_pct() -> f64 {
    3.0
}
fn default_min_web_spacing_pct() -> f64 {
    10.0
}
fn default_max_added_groups_per_zone() -> u32 {
    2
}
fn default_ply_drop_spacing_plies() -> f64 {
    20.0
}
fn default_max_plies_dropped_per_station() -> u32 {
    4
}

impl Default for OptimizerSettings {
    fn default() -> Self {
        OptimizerSettings {
            rules: ManufacturingRules::default(),
            core_thickness_step_mm: default_core_thickness_step_mm(),
            core_thickness_min_mm: default_core_thickness_min_mm(),
            core_thickness_max_mm: default_core_thickness_max_mm(),
            max_plies_per_group: default_max_plies_per_group(),
            max_iterations: default_max_iterations(),
            max_search_iterations: default_max_search_iterations(),
            max_evaluations: default_max_evaluations(),
            fixed_zones: Vec::new(),
            inactive_variables: Vec::new(),
            excluded_checks: Vec::new(),
            move_webs: true,
            spar_position_range_pct: default_spar_position_range_pct(),
            web_position_step_pct: default_web_position_step_pct(),
            web_control_surface_clearance_pct: default_web_control_surface_clearance_pct(),
            min_web_spacing_pct: default_min_web_spacing_pct(),
            change_topology: true,
            max_added_groups_per_zone: default_max_added_groups_per_zone(),
            taper: true,
            ply_drop_spacing_plies: default_ply_drop_spacing_plies(),
            max_plies_dropped_per_station: default_max_plies_dropped_per_station(),
            frequency_limits: None,
            sensitivities: SensitivityMethod::default(),
            start: StartDesign::default(),
            subproblem: SubproblemMethod::default(),
        }
    }
}

/// Optional manufacturing rules of the optimizer (default: none; lay-ups
/// may be unsymmetric and unbalanced).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ManufacturingRules {
    /// Mirror-symmetric stacks: mirrored ply groups get the same count
    /// (the stack must be built mirror-wise).
    #[serde(default)]
    pub symmetric: bool,
    /// Balanced stacks: every +theta group has a -theta partner of the
    /// same count (A16 = A26 = 0).
    #[serde(default)]
    pub balanced: bool,
    /// Largest number of consecutive plies of the same material and
    /// angle.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_consecutive_plies: Option<u32>,
    /// Largest difference of the total ply count between adjacent zones
    /// of a component (ply drop at the zone boundary).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_ply_drop: Option<u32>,
    /// Smallest total thickness of a zone [mm].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_thickness_mm: Option<f64>,
}

/// Edge condition of the buckling panels.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum BucklingEdges {
    /// Simply supported (conservative; sine series).
    #[default]
    SimplySupported,
    /// Clamped (rotation restrained; beam functions).
    Clamped,
}

/// Reported strength margin.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum MarginSetting {
    /// RF = 1 / (j J).
    Rf,
    /// MoS = RF - 1.
    Mos,
}

/// The components.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Components {
    /// Wing (generates a wing deck).
    pub wing: LiftingSurface,
    /// Horizontal tail (generates a wing deck with unit mass; its data
    /// enters the LADA/LSTB cards of the wing deck).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub horizontal_tail: Option<LiftingSurface>,
    /// Vertical tail (geometry for the three-view and load points; with
    /// `deck_name` and `structure` also a generated fin deck).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vertical_tail: Option<VerticalTail>,
    /// Fuselage (outline; one deck per structural segment).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fuselage: Option<Fuselage>,
}

/// Parent component of a control surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ParentComponent {
    Wing,
    HorizontalTail,
    VerticalTail,
}

impl ParentComponent {
    /// Key in `components` (and diagnostic component name).
    pub fn key(self) -> &'static str {
        match self {
            ParentComponent::Wing => "wing",
            ParentComponent::HorizontalTail => "horizontal_tail",
            ParentComponent::VerticalTail => "vertical_tail",
        }
    }

    /// German label (GUI, listing).
    pub fn label(self) -> &'static str {
        match self {
            ParentComponent::Wing => "Flügel",
            ParentComponent::HorizontalTail => "Höhenleitwerk",
            ParentComponent::VerticalTail => "Seitenleitwerk",
        }
    }
}

impl VerticalTail {
    /// The wing-tip placement; None for a fin on the fuselage.
    pub fn wing_tips(&self) -> Option<&WingTipFins> {
        match &self.attachment {
            FinAttachment::Fuselage => None,
            FinAttachment::WingTips(tips) => Some(tips),
        }
    }

    /// Number of fins: 1 on the fuselage, 2 on the wing tips.
    pub fn count(&self) -> usize {
        if self.wing_tips().is_some() {
            2
        } else {
            1
        }
    }
}

impl Components {
    /// The fins on the wing tips, if the vertical tail is such a pair.
    pub fn wing_tip_fins(&self) -> Option<(&VerticalTail, &WingTipFins)> {
        let fin = self.vertical_tail.as_ref()?;
        Some((fin, fin.wing_tips()?))
    }

    /// How often the aircraft has the modelled part of a lay-up owner (its
    /// key, "wing/aileron"): 2 for the half wing and half tail and their
    /// control surfaces, the number of fins, 1 for the fuselage.
    pub fn part_count(&self, owner_key: &str) -> usize {
        match owner_key.split('/').next() {
            Some("wing" | "horizontal_tail") => 2,
            Some("vertical_tail") => self.vertical_tail.as_ref().map_or(1, VerticalTail::count),
            _ => 1,
        }
    }

    /// Does the fuselage carry what is attached to this component (key of
    /// a mass row)? The fuselage itself and a fin standing on it.
    pub fn carried_by_fuselage(&self, attached_to: &str) -> bool {
        attached_to == "fuselage"
            || attached_to == "vertical_tail" && self.wing_tip_fins().is_none()
    }

    /// The control-surface lists of all parents (wing, horizontal tail,
    /// vertical tail), in this order.
    pub fn control_surface_lists(&self) -> Vec<(ParentComponent, &[ControlSurface])> {
        let mut lists = vec![(ParentComponent::Wing, self.wing.control_surfaces.as_slice())];
        if let Some(tail) = &self.horizontal_tail {
            lists.push((ParentComponent::HorizontalTail, &tail.control_surfaces));
        }
        if let Some(fin) = &self.vertical_tail {
            lists.push((ParentComponent::VerticalTail, &fin.control_surfaces));
        }
        lists
    }
}

/// Placement of a lifting surface: root leading edge in global axes.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Placement {
    /// x of the root leading edge (y = 0) [m].
    pub root_leading_edge_x_m: f64,
    /// z of the root leading edge [m].
    pub root_leading_edge_z_m: f64,
    /// Incidence of the root chord [deg] (nose up positive); the difference
    /// wing minus horizontal tail is Delta alpha_H of LADA/LSTB.
    #[serde(default)]
    pub incidence_deg: f64,
    /// Dihedral [deg]. Wing, tail and canard: three-view, masses and stick
    /// model; the load computation is flat and the planform is the
    /// projected one. V-tail
    /// (`horizontal_tail.role = "v_tail"`): the angle Gamma of both panels
    /// to the horizontal, part of the loads; the planform is the panel in
    /// its own plane (true lengths).
    #[serde(default)]
    pub dihedral_deg: f64,
}

/// Role of the horizontal (pitch) surface (`components.horizontal_tail.role`).
///
/// It selects what depends on the side of the wing the surface is on:
/// the sign of the tail arm accepted by the checks, the wash at the
/// surface (downwash of an aft tail, upwash of a canard), its share of the airplane lift
/// slope in the gust formula (CS 23.341(c)) and the labels. The loads
/// themselves are routed by position (docs/PROJECT.md, "Regulation
/// loads"), not by the role.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum HorizontalSurfaceRole {
    /// Aft tail behind the wing (tail arm L_H > 0, in the wing downwash).
    #[default]
    Tail,
    /// Canard ahead of the wing (tail arm L_H < 0, in the wing upwash).
    Canard,
    /// V-tail behind the wing: two panels at the dihedral
    /// `placement.dihedral_deg` take the loads of the horizontal and of
    /// the vertical tail (FAA AC 23-9, NACA Report 823; docs/PROJECT.md
    /// "V-tail"). No `vertical_tail` beside it; one control surface
    /// (ruddervator) per panel.
    VTail,
}

impl HorizontalSurfaceRole {
    /// True for the default role (serde: not written).
    pub fn is_tail(&self) -> bool {
        *self == HorizontalSurfaceRole::Tail
    }

    /// True for a canard.
    pub fn is_canard(&self) -> bool {
        *self == HorizontalSurfaceRole::Canard
    }

    /// True for a V-tail.
    pub fn is_v_tail(&self) -> bool {
        *self == HorizontalSurfaceRole::VTail
    }

    /// German name of the surface.
    pub fn label(&self) -> &'static str {
        match self {
            HorizontalSurfaceRole::Tail => "Höhenleitwerk",
            HorizontalSurfaceRole::Canard => "Canard",
            HorizontalSurfaceRole::VTail => "V-Leitwerk",
        }
    }

    /// English name of the surface (listings).
    pub fn english_label(&self) -> &'static str {
        match self {
            HorizontalSurfaceRole::Tail => "horizontal tail",
            HorizontalSurfaceRole::Canard => "canard",
            HorizontalSurfaceRole::VTail => "V-tail",
        }
    }

    /// German name of the control surface of the surface.
    pub fn control_surface_label(&self) -> &'static str {
        match self {
            HorizontalSurfaceRole::Tail => "Höhenruder",
            HorizontalSurfaceRole::Canard => "Höhenruder am Canard",
            HorizontalSurfaceRole::VTail => "V-Leitwerksruder",
        }
    }

    /// Short German name of the surface in diagnostics ("HLW", "Canard",
    /// "VLW").
    pub fn short_label(&self) -> &'static str {
        match self {
            HorizontalSurfaceRole::Tail => "HLW",
            HorizontalSurfaceRole::Canard => "Canard",
            HorizontalSurfaceRole::VTail => "VLW",
        }
    }
}

/// Chords at the two ends of a control surface [m].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct EndChords {
    /// At the inner end (`y_start_m`).
    pub inner: f64,
    /// At the outer end (`y_end_m`).
    pub outer: f64,
}

/// Samples of the area integral of [`ControlSurface::mean_chord_ratio`]
/// [-]: trapezoids over linear pieces, exact but for planform kinks.
const CHORD_RATIO_SAMPLES: usize = 100;

impl ControlSurface {
    /// Chord of the surface as a fraction of the local parent chord.
    pub fn chord_ratio(&self, y_m: f64, parent_chord_m: f64) -> f64 {
        match self.chord_m {
            Some(ends) if parent_chord_m > 0.0 => {
                let span = self.y_end_m - self.y_start_m;
                let t = if span > 0.0 {
                    ((y_m - self.y_start_m) / span).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                (ends.inner + (ends.outer - ends.inner) * t) / parent_chord_m
            }
            Some(_) => 0.0,
            None => self.chord_pct.unwrap_or(0.0) / crate::consts::PERCENT_PER_UNIT,
        }
    }

    /// Leading edge or hinge line as a fraction of the local parent chord.
    pub fn hinge_fraction(&self, y_m: f64, parent_chord_m: f64) -> f64 {
        1.0 - self.chord_ratio(y_m, parent_chord_m)
    }

    /// Area of the surface over the area of the parent in its span: the
    /// chord ratio of the formulas with one value for the whole surface
    /// (effectiveness, normal force).
    pub fn mean_chord_ratio(&self, parent_chord_m: &dyn Fn(f64) -> f64) -> f64 {
        if self.chord_m.is_none() {
            return self.chord_ratio(self.y_start_m, 1.0);
        }
        let (mut surface, mut parent) = (0.0, 0.0);
        for k in 0..=CHORD_RATIO_SAMPLES {
            let y = self.y_start_m
                + (self.y_end_m - self.y_start_m) * k as f64 / CHORD_RATIO_SAMPLES as f64;
            let weight = if k == 0 || k == CHORD_RATIO_SAMPLES {
                0.5
            } else {
                1.0
            };
            let chord = parent_chord_m(y);
            surface += weight * self.chord_ratio(y, chord) * chord;
            parent += weight * chord;
        }
        if parent > 0.0 {
            surface / parent
        } else {
            0.0
        }
    }

    /// Wording of the chord for the comments of the decks.
    pub fn chord_text(&self) -> String {
        match self.chord_m {
            Some(ends) => format!("chord {} .. {} m", ends.inner, ends.outer),
            None => format!("{} % chord", self.chord_pct.unwrap_or(0.0)),
        }
    }
}

/// Motion of a control surface.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum SurfaceMotion {
    /// Both sides deflect the same way (flap, elevator; the rudder): ALS.
    #[default]
    Symmetric,
    /// Opposite deflection (aileron): ALA.
    Antisymmetric,
}

/// A control surface (flap, aileron, elevator, rudder) of its parent
/// component (wing, horizontal tail, vertical tail). All positions are
/// local to the parent: span station y [m] from the parent root (the
/// vertical tail: height above its root), chord fractions of the local
/// parent chord; the global position follows from the parent's placement
/// (`SurfaceGeometry::global_point`). The kind follows from parent and
/// motion: wing symmetric = flap, wing antisymmetric = aileron, horizontal
/// tail = elevator, vertical tail = rudder.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ControlSurface {
    /// Name used by alpha distributions (e.g. "flap").
    pub name: String,
    /// Label in the drawings; absent: the name.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    /// Inner end [m] (span station).
    pub y_start_m: f64,
    /// Outer end [m].
    pub y_end_m: f64,
    /// Chord of the control surface [% of the local chord] (hinge line at
    /// 100 - chord_pct). Either this or `chord_m`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chord_pct: Option<f64>,
    /// Chord at both ends [m], linear in between: surfaces that do not
    /// taper with the wing. Either this or `chord_pct`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chord_m: Option<EndChords>,
    /// The retracted surface lies under (or in) its wing ahead of the rear
    /// web: Fowler or slotted flap on tracks. Its leading edge takes the
    /// place of the hinge line; only for a wing flap.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub nested: bool,
    /// Symmetric (ALS) or antisymmetric (ALA) deflection; absent:
    /// symmetric (vertical tail: not used).
    #[serde(default)]
    pub motion: SurfaceMotion,
    /// Flap moment term -(dc_m/dalpha) per degree of effective angle
    /// [1/deg]; absent: none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cm_slope_per_deg: Option<f64>,
    /// The supports: two or more hinges, or two or more tracks (not mixed);
    /// overhangs on both sides allowed. Two hinges are a statically
    /// determinate beam; any other arrangement is indeterminate and takes
    /// the stiffness of the surface, of its parent and of the fittings into
    /// account (docs/PROJECT.md "More than two supports"). Absent: geometry
    /// only, no control-surface loads.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub hinges: Vec<Hinge>,
    /// The actuator (control horn); absent: at the inner hinge without a
    /// horn arm (the hinge moment is reported as a moment). On tracks: the
    /// station of the drive only, the tracks take the moment.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub actuator: Option<Actuator>,
    /// Rotational stiffness of the actuator and control circuit about the
    /// hinge line at the actuator station [N m/rad] (stick model, hinged
    /// control surfaces). Absent: rigid (the hinge rotation is locked at
    /// the actuator station; the surface rotates only by its own torsion).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub actuator_stiffness_n_m_per_rad: Option<f64>,
    /// Deflection limits; absent: no deflection cases (aileron, flap,
    /// rudder).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub deflection_limits_deg: Option<DeflectionLimits>,
    /// Mass of the surface (one side) and its centre of gravity; absent:
    /// no inertia loads of the surface.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass: Option<SurfaceMass>,
    /// Mass balance (concentrated, ahead of the hinge line).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass_balance: Option<MassBalance>,
    /// Pilot control of the surface (limit pilot forces CS 23.397(b)
    /// for the control-system loads); absent: 125 % of the hinge moments
    /// only (CS 23.395(a)).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pilot_control: Option<PilotControl>,
    /// Control surface of a V-tail panel: the limits as elevator and as
    /// rudder. Required there and only there; `deflection_limits_deg` is
    /// the combined travel of the surface.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ruddervator: Option<Ruddervator>,
    /// Cross section with one hinge spar, by airfoil name and thickness.
    /// Shell 1 is the skin, shell 2 the hinge spar.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub section: Option<ControlSurfaceSection>,
    /// Cross-section steps of the surface box (`profile`,
    /// `linear_distributions`, `shell`, `webs`, `partition`; same format as
    /// the parent's structure, profile in % of the surface chord from its
    /// nose at the hinge line, LIVT stations in parent span y). With
    /// `section` only `linear_distributions` and `shell`. Neither of both:
    /// loads and reactions only, no section analysis.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub structure: Vec<Step>,
    /// Lay-up zones of the surface structure (shells from named stacks).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub layup_zones: Vec<LayupZone>,
}

/// Cross section of a control surface (docs/PROJECT.md "Control-surface and
/// fuselage sections").
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ControlSurfaceSection {
    /// Name in `airfoils`; chord 1 from the nose at the hinge line.
    pub airfoil: String,
    /// Largest thickness [chord of the control surface]. Absent: as in
    /// `airfoils`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thickness_ratio: Option<f64>,
    /// Hinge spar behind the nose [% of the chord of the control surface].
    pub hinge_spar_pct: f64,
}

/// Kind of a support of a control surface.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum SupportKind {
    /// Spherical hinge on the hinge line: forces, no moments. The actuator
    /// holds the rotation about the hinge line.
    #[default]
    Hinge,
    /// Track with a front and a rear roller (Fowler or slotted flap): the
    /// force normal to the surface and the moment about the span axis. The
    /// actuator only moves the surface along the track.
    Track,
}

impl SupportKind {
    /// Name of the kind (German, user-visible).
    pub fn noun(self) -> &'static str {
        match self {
            SupportKind::Hinge => "Scharnier",
            SupportKind::Track => "Schiene",
        }
    }

    /// Name of the support at position `k` (from 0) of the input.
    pub fn station_label(self, k: usize) -> String {
        format!("{} {}", self.noun(), k + 1)
    }

    /// The default (a hinge) is not written.
    fn is_hinge(&self) -> bool {
        *self == SupportKind::Hinge
    }
}

/// A support of a control surface: a hinge or a track.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Hinge {
    /// Span station [m] (parent axes).
    pub y_m: f64,
    /// Hinge (absent) or track.
    #[serde(default, skip_serializing_if = "SupportKind::is_hinge")]
    pub support: SupportKind,
    /// Stiffness of the fitting normal to the surface [N/m]: bracket, rib
    /// and bearing in series. Absent: rigid, which gives the largest
    /// reactions from the bending of the parent. Without effect on two
    /// hinges (statically determinate).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stiffness_n_per_m: Option<f64>,
    /// Track: stiffness of the fitting about the span axis [N m/rad].
    /// Absent: rigid.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rotation_stiffness_n_m_per_rad: Option<f64>,
}

/// The actuator (control horn / pushrod attachment) of a control surface.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Actuator {
    /// Span station [m]; absent: the inner hinge.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub y_m: Option<f64>,
    /// Horn arm: distance of the pushrod attachment from the hinge line
    /// [m]; actuator force = hinge moment / arm. Absent: the hinge moment
    /// is reported as a moment.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub horn_arm_m: Option<f64>,
}

/// Deflection limits of a control surface (magnitudes).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct DeflectionLimits {
    /// Trailing edge down (rudder: to one side) [deg].
    pub trailing_edge_down_deg: f64,
    /// Trailing edge up (rudder: to the other side) [deg].
    pub trailing_edge_up_deg: f64,
}

/// Inputs of a ruddervator (control surface of a V-tail panel). Both
/// panels deflect equally as elevator and oppositely as rudder; the sum is
/// limited by the surface's `deflection_limits_deg`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Ruddervator {
    /// Travel of full elevator input alone [deg].
    pub elevator_limits_deg: DeflectionLimits,
    /// Travel of full rudder input alone, one panel down and the other up
    /// [deg].
    pub rudder_limit_deg: f64,
    /// Pilot control of the rudder axis (pedals). The elevator axis is the
    /// surface's `pilot_control`. Both act unreduced at the same time (FAA
    /// AC 23-9, par. 5f).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rudder_pilot_control: Option<PilotControl>,
}

/// Mass of a control surface (one side), distributed along the span in
/// proportion to the surface chord.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SurfaceMass {
    /// Mass [kg] (without the mass balance).
    pub mass_kg: f64,
    /// Centre of gravity behind the hinge line [fraction of the surface
    /// chord].
    pub cg_chord_fraction: f64,
}

/// A concentrated mass balance of a control surface.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MassBalance {
    /// Mass [kg].
    pub mass_kg: f64,
    /// Span station [m].
    pub y_m: f64,
    /// Distance ahead of the hinge line [m].
    pub ahead_of_hinge_m: f64,
}

/// The pilot's control of a primary control surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum PilotControlKind {
    /// Stick.
    Stick,
    /// Control wheel (pilot force = rim force of the couple, couple /
    /// wheel diameter).
    Wheel,
    /// Rudder pedals.
    Pedals,
}

/// Pilot control of a surface (CS 23.397(b)).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PilotControl {
    /// Kind of control.
    pub kind: PilotControlKind,
    /// Gearing: hinge moment of the surface per unit pilot force [N m / N].
    pub hinge_moment_per_pilot_force_m: f64,
    /// Dual controls: a second, interconnected control of this kind for a
    /// second pilot; adds the loads of 14 CFR 23.399 (pilots against each
    /// other and together). Default false.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub dual: bool,
}

/// One control surface or several that move together.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(untagged)]
pub enum SurfaceNames {
    One(String),
    Several(Vec<String>),
}

impl SurfaceNames {
    pub fn names(&self) -> &[String] {
        match self {
            SurfaceNames::One(name) => std::slice::from_ref(name),
            SurfaceNames::Several(names) => names,
        }
    }

    /// The named surfaces of `list` as one surface over their common span
    /// (the first one with the outer end of the last one). Err (English,
    /// input error): an unknown name, or surfaces that do not adjoin or do
    /// not move alike.
    pub fn joined(&self, list: &[ControlSurface]) -> Result<ControlSurface, String> {
        let mut joined: Option<ControlSurface> = None;
        for name in self.names() {
            let surface = list
                .iter()
                .find(|s| &s.name == name)
                .ok_or_else(|| format!("unknown control surface \"{name}\""))?;
            match &mut joined {
                None => joined = Some(surface.clone()),
                Some(all) => {
                    let gap = (surface.y_start_m - all.y_end_m).abs();
                    if gap > crate::tolerance::SAME_POSITION_M || surface.motion != all.motion {
                        return Err(format!(
                            "\"{name}\" must start where \"{}\" ends and move in the same way",
                            all.name
                        ));
                    }
                    all.name = surface.name.clone();
                    all.y_end_m = surface.y_end_m;
                    if let (Some(ends), Some(last)) = (&mut all.chord_m, surface.chord_m) {
                        ends.outer = last.outer;
                    }
                }
            }
        }
        joined.ok_or_else(|| "no control surface named".into())
    }
}

/// A named alpha distribution of the wing: either a polygon (twist) or a
/// control surface with its effective angle tau*eta*delta.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct NamedAlphaDistribution {
    /// Name used by load cases (e.g. "washout").
    pub name: String,
    /// Polygon points (twist); give either `points` or `control_surface`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub points: Option<Vec<AlphaPoint>>,
    /// Symmetry of a polygon distribution; absent: symmetric.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub symmetry: Option<Symmetry>,
    /// Flap moment term [1/deg] of a polygon distribution; with a control
    /// surface it replaces the `cm_slope_per_deg` of the surface (a flap
    /// that moves unlike a plain flap, e.g. a Fowler flap).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flap_cm_slope_per_deg: Option<f64>,
    /// Name of the deflected control surface, or the names of surfaces that
    /// adjoin each other and move together (divided flap), inner first.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub control_surface: Option<SurfaceNames>,
    /// Effective angle-of-attack change on the control-surface span
    /// tau*eta*delta [deg].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub effective_angle_deg: Option<f64>,
}

/// Spanwise shape of the fuel mass per length.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum TankShape {
    /// Proportional to the chord squared (box volume), linear between the
    /// tank ends.
    #[default]
    ChordSquared,
    /// Constant.
    Uniform,
}

impl TankShape {
    fn is_default(&self) -> bool {
        *self == TankShape::default()
    }
}

/// A wing fuel tank, one per side (docs/PROJECT.md "Fuel tanks"). The fuel of a
/// mass case is distributed over the tanks (card BALL).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FuelTank {
    /// Name in the reports.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    /// Inner end [m].
    pub y_start_m: f64,
    /// Outer end [m].
    pub y_end_m: f64,
    /// Front wall: a line of `box_layout`. Absent: the leading edge.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub front_line: Option<String>,
    /// Rear wall: a line of `box_layout`. Absent: the trailing edge.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rear_line: Option<String>,
    /// Used share of the volume between the walls within the outer contour [-];
    /// the rest is skin, ribs, expansion space and unusable fuel. With
    /// `fuel_density_kg_per_m3` it gives the fuel in the full tank. Absent: 0.8.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub volume_use: Option<f64>,
    /// Known fuel in the full tank of one side [kg] in place of `volume_use`.
    /// A tank without walls has no volume: there it is needed, except for the
    /// last tank, which then takes all the rest.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub capacity_kg: Option<f64>,
    /// Fuel centre of gravity [fraction of the local chord behind the
    /// leading edge]. Absent: centre of the section area between the walls.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cg_chord_fraction: Option<f64>,
    /// Spanwise shape of the mass per length of a tank without walls; between
    /// walls it follows the section area.
    #[serde(default, skip_serializing_if = "TankShape::is_default")]
    pub shape: TankShape,
}

impl FuelTank {
    /// The walls are given.
    pub fn between_lines(&self) -> bool {
        self.front_line.is_some() || self.rear_line.is_some()
    }
}

/// An airfoil with the chord 1.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Airfoil {
    /// Name the surfaces refer to; stands on the PROF card.
    pub name: String,
    /// Where the coordinates come from.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
    /// Contour from the trailing edge over the upper side to the nose and
    /// back to the same point. Empty for an airfoil split by a
    /// `fowler_flap`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub points: Vec<AirfoilPoint>,
    /// Instead of `points`: another airfoil split into a main element and
    /// an extended Fowler flap (docs/PROJECT.md "Split airfoils"). Its
    /// structure keeps the contour of the other airfoil.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fowler_flap: Option<FowlerFlapAirfoil>,
}

/// An airfoil split into a main element and an extended Fowler flap, all
/// lengths in per cent of the retracted chord.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FowlerFlapAirfoil {
    /// Name of the airfoil that is split, in `airfoils` (one with `points`).
    pub airfoil: String,
    /// Chord of the flap on the retracted airfoil: the part behind
    /// 100 - `flap_chord_pct` [%].
    pub flap_chord_pct: f64,
    /// Trailing edge of the shroud, the upper skin of the main element over
    /// the flap, behind the thickest point of the flap (0.3 flap chords
    /// behind its leading edge) [%].
    pub lip_pct: f64,
    /// Trailing edge down [deg].
    pub deflection_deg: f64,
    /// Shortest distance from the shroud trailing edge to the flap [%].
    pub gap_pct: f64,
    /// Length by which the flap nose lies ahead of the shroud trailing edge
    /// [%].
    pub overlap_pct: f64,
}

/// A contour point [chord].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct AirfoilPoint {
    /// Behind the leading edge.
    pub x: f64,
    /// Above the chord line.
    pub y: f64,
}

/// Airfoil of a surface at a span station.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct AirfoilStation {
    /// Span station [m] (fin: height above its root).
    pub y_m: f64,
    /// Name in `airfoils`.
    pub airfoil: String,
    /// Largest thickness [chord]; the contour is scaled about its camber
    /// line. Absent: as in `airfoils`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thickness_ratio: Option<f64>,
}

impl AirfoilStation {
    /// Both stations have the same contour.
    pub fn same_section(&self, other: &AirfoilStation) -> bool {
        self.airfoil == other.airfoil && self.thickness_ratio == other.thickness_ratio
    }
}

fn is_zero(value: &f64) -> bool {
    *value == 0.0
}

/// Spar lines of a surface and the shells of its webs and skin
/// (docs/PROJECT.md "Spar lines").
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct BoxLayout {
    /// Lines along the span: the webs and other borders of the skin.
    pub lines: Vec<SparLine>,
    /// Shells from a span station on, from the root to the tip.
    pub ranges: Vec<LayoutRange>,
}

/// A line along the span.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SparLine {
    /// Name used in `ranges`.
    pub name: String,
    /// One point: the same share of the chord over the whole span. Several, from
    /// the root to the tip: straight in the planform in between, i.e. a point at
    /// every kink of the spar.
    pub points: Vec<SparLinePoint>,
}

/// A point of a line.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SparLinePoint {
    /// Span station [m] (fin: height above its root).
    pub y_m: f64,
    /// Distance behind the leading edge [% of the local chord].
    pub chord_pct: f64,
}

/// Shells of webs and skin from a span station to the next range.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LayoutRange {
    /// First span station [m].
    pub y_start_m: f64,
    /// Webs, numbered from 1 in this order; the first one is the main spar.
    pub webs: Vec<WebOnLine>,
    /// Skin of the upper side from the trailing edge to the leading edge.
    pub upper: Vec<ShellRegion>,
    /// Skin of the lower side from the leading edge to the trailing edge.
    pub lower: Vec<ShellRegion>,
}

/// A web on a line.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct WebOnLine {
    /// Name of the line.
    pub line: String,
    /// Shell number of the web.
    pub shell: i64,
}

/// A piece of the skin with one shell.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ShellRegion {
    /// Shell number.
    pub shell: i64,
    /// Line at which the piece ends; absent for the last one of a side, which
    /// ends at the leading or trailing edge.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub to_line: Option<String>,
    /// End behind the line [% of the local chord]; negative: ahead of it.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub offset_pct: f64,
    /// End behind the line [cm]; negative: ahead of it (half a spar cap).
    #[serde(default, skip_serializing_if = "is_zero")]
    pub offset_cm: f64,
}

/// Origin of section values computed from the contour.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SectionValuesBasis {
    /// Section solver with its version.
    pub solver: String,
    /// Reynolds number (VC at sea level, mean of the sections) [-].
    pub reynolds_number: f64,
    /// Every state behind the values is reliable.
    pub reliable: bool,
}

/// A lifting surface (wing or horizontal tail): placement, planform,
/// aerodynamic and mass data, control surfaces and the cross-section
/// steps of the existing input model.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LiftingSurface {
    /// File name stem of the generated deck (e.g. "LEGACY").
    pub deck_name: String,
    /// Title of the UMR card (at most 16 characters).
    pub title: String,
    /// Role of the horizontal surface in pitch (horizontal tail only):
    /// `tail` (aft tail, the default), `canard` (ahead of the wing) or
    /// `v_tail` (two panels with dihedral, no vertical tail).
    /// The wing must not set it. Absent: `tail`.
    #[serde(default, skip_serializing_if = "HorizontalSurfaceRole::is_tail")]
    pub role: HorizontalSurfaceRole,
    /// Placement of the root leading edge in global axes.
    pub placement: Placement,
    /// Planform in local axes (origin root leading edge, x aft, y along the
    /// right half span), as in the `planform` input step.
    pub planform: WingGeometry,
    /// Profile lift slope as a fraction of 2 pi (MLTH c = fraction * pi).
    pub lift_slope_fraction_of_2pi: f64,
    /// Where the section values come from, if they were computed from the
    /// contour (`mulabit project sections --apply`); only a note. Delete it
    /// after entering other values.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub section_values: Option<SectionValuesBasis>,
    /// Profile neutral point [fraction of chord]; absent: program default.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub neutral_point_chord_fraction: Option<f64>,
    /// Not used (kept for older files): the sweep follows from the planform
    /// (docs/PROJECT.md "Sweep in the lift distribution").
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sweep_deg: Option<f64>,
    /// Mass of the surface (both halves) [kg], including its control
    /// surfaces (not their mass balances). Wing: subtracted from the mass
    /// cases as lifting mass (G_ntr = G - wing - fuel).
    pub mass_kg: f64,
    /// Centre of gravity of the surface structure (mass without the
    /// control surfaces) [fraction of the local chord]; used by the mass
    /// breakdown (spanwise distribution proportional to chord^2). Absent:
    /// [`super::masses::DEFAULT_STRUCTURE_CG_CHORD_FRACTION`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass_cg_chord_fraction: Option<f64>,
    /// Spacing of the output stations (LADA) [m].
    pub output_station_step_m: f64,
    /// Prescribed shear-centre line [fraction of the local chord behind
    /// the leading edge]. Absent (the normal case): the line is computed
    /// from the cross-sections of `structure`. Prescribe it only for a
    /// surface without cross-sections or to reproduce another calculation;
    /// a distance from the real shear centre is a torsion error.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shear_center_chord_fraction: Option<f64>,
    /// Fuel tanks of one side (wing only), in the order in which they are
    /// filled.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub fuel_tanks: Vec<FuelTank>,
    /// Density of the fuel [kg/m^3], e.g. 720 for Avgas 100LL, 800 for Jet A;
    /// gives the capacity of the tanks from their volume.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fuel_density_kg_per_m3: Option<f64>,
    /// Control surfaces.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub control_surfaces: Vec<ControlSurface>,
    /// Named alpha distributions (wing only; the horizontal tail gets one
    /// elevator distribution per load case).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub alpha_distributions: Vec<NamedAlphaDistribution>,
    /// Airfoil and thickness along the span (names from `airfoils`), from the
    /// root to the tip; linear in between. They replace `profile` steps in
    /// `structure`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub airfoil_stations: Vec<AirfoilStation>,
    /// Spar lines and the shells between them; replaces the `webs` and
    /// `partition` steps in `structure`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub box_layout: Option<BoxLayout>,
    /// Cross-section steps of the input model: `profile`,
    /// `linear_distributions`, `shell`, `webs`, `partition`,
    /// `wing_sections`, `deflection` (materials come from the library).
    #[serde(default)]
    pub structure: Vec<Step>,
    /// Lay-up zones: the shells generated from named stacks (instead of a
    /// `shell` step with library materials).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub layup_zones: Vec<LayupZone>,
    /// Ribs (span stations); optional. They bound the skin panels.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub ribs: Vec<Rib>,
    /// Wing carry-through between the spar frames of the fuselage (wing
    /// only); optional, absent: the defaults of [`CarryThrough`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub carry_through: Option<CarryThrough>,
}

/// Wing carry-through (docs/PROJECT.md "Wing carry-through"): the wing box
/// between the fuselage sides is a beam of its own with the wing root
/// section, attached to the two `spar_attachment` frames by fittings; the
/// fuselage between the frames is a derived segment whose shell sits on
/// the box upper skin. Every field is optional.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CarryThrough {
    /// Lay-up stack of the box upper skin as the floor of the fuselage
    /// section between the frames; absent: the stack of the wing lay-up
    /// zone on the upper side midway between the first two webs.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub floor_stack: Option<String>,
    /// Stiffness of each main spar fitting per direction [N/m]; absent:
    /// rigid.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub main_fitting_stiffness_n_per_m: Option<f64>,
    /// Stiffness of each rear spar fitting per direction [N/m]; absent:
    /// rigid.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rear_fitting_stiffness_n_per_m: Option<f64>,
    /// Directions the main spar fittings transfer (stick model, torque
    /// split); absent: [`DEFAULT_MAIN_FITTING_DIRECTIONS`]. Must contain z;
    /// the side load reaction (y) is at the main spar frame.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub main_fitting_directions: Option<Vec<FittingDirection>>,
    /// Directions the rear spar fittings transfer; absent:
    /// [`DEFAULT_REAR_FITTING_DIRECTIONS`]. Must contain z, not y.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rear_fitting_directions: Option<Vec<FittingDirection>>,
    /// Source of the fitting arrangement (directions, stiffnesses).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fitting_note: Option<String>,
    /// Spar frame whose fittings react the side load (y); absent:
    /// [`DEFAULT_SIDE_LOAD_FRAME`]. The other frame's fittings must not
    /// transfer y (statically determinate in y).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub side_load_frame: Option<SparFrame>,
    /// The outer wings take part in reacting the fitting torque of the
    /// box (the static unit torque of the bay torque split holds the wing
    /// tips instead of the box centre); absent:
    /// [`DEFAULT_OUTER_WINGS_TAKE_FITTING_TORQUE`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub outer_wings_take_fitting_torque: Option<bool>,
    /// Share of the fuselage torque arriving at the main spar frame (the
    /// forward cases) that passes the bay between the spar frames to the
    /// rear spar frame [-], 0..1; the rest goes into the wing at the main
    /// spar fittings (docs/PROJECT.md "Torque between the spar frames");
    /// absent: computed from a static unit torque on the stick model
    /// (fallback [`DEFAULT_BAY_TORQUE_FRACTION`] when it cannot be
    /// computed). An input overrides the computed share.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bay_torque_fraction_main: Option<f64>,
    /// The same for the torque arriving at the rear spar frame (the rear
    /// cases), passed to the main spar frame [-].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bay_torque_fraction_rear: Option<f64>,
    /// Source or reasoning of the two shares (an estimate is labelled
    /// here).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bay_torque_note: Option<String>,
}

/// Share of the fuselage torque that passes the bay between the spar
/// frames when `bay_torque_fraction_main` / `_rear` is absent and the
/// share cannot be computed from the stick model [-]: the whole torque,
/// the upper bound for the bay; generic, no aircraft data.
pub const DEFAULT_BAY_TORQUE_FRACTION: f64 = 1.0;

/// One of the two spar-attachment frames of the wing carry-through.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum SparFrame {
    /// The forward (main spar) frame.
    #[default]
    Main,
    /// The aft (rear spar) frame.
    Rear,
}

/// Spar frame reacting the side load when `side_load_frame` is absent:
/// the main spar frame (the usual statically determinate two-frame
/// arrangement); generic, no aircraft data.
pub const DEFAULT_SIDE_LOAD_FRAME: SparFrame = SparFrame::Main;

/// Whether the outer wings take fitting torque when
/// `outer_wings_take_fitting_torque` is absent: no (their reactions act on
/// the elastic axis; the box between the fittings alone twists under the
/// fitting couples); generic.
pub const DEFAULT_OUTER_WINGS_TAKE_FITTING_TORQUE: bool = false;

/// A direction a spar fitting transfers (aircraft axes: x aft, y
/// starboard, z up).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum FittingDirection {
    /// Along the fuselage (drag, the moment about z as an x couple).
    X,
    /// Lateral (side load).
    Y,
    /// Vertical (lift, the torque about x as a z couple).
    Z,
}

impl FittingDirection {
    /// Unit vector of the direction.
    pub fn unit(self) -> [f64; 3] {
        match self {
            Self::X => [1.0, 0.0, 0.0],
            Self::Y => [0.0, 1.0, 0.0],
            Self::Z => [0.0, 0.0, 1.0],
        }
    }

    /// Lower-case axis letter.
    pub fn letter(self) -> &'static str {
        match self {
            Self::X => "x",
            Self::Y => "y",
            Self::Z => "z",
        }
    }
}

/// Main spar fittings when `main_fitting_directions` is absent: x, y, z
/// (the usual statically determinate two-frame arrangement: the main
/// spar fittings take the side load); generic, no aircraft data.
pub const DEFAULT_MAIN_FITTING_DIRECTIONS: [FittingDirection; 3] = [
    FittingDirection::X,
    FittingDirection::Y,
    FittingDirection::Z,
];

/// Rear spar fittings when `rear_fitting_directions` is absent: x, z (no
/// side load, free in y against thermal and bending strain); generic.
pub const DEFAULT_REAR_FITTING_DIRECTIONS: [FittingDirection; 2] =
    [FittingDirection::X, FittingDirection::Z];

impl CarryThrough {
    /// The spar frame reacting the side load (input or default).
    pub fn side_load_frame(&self) -> SparFrame {
        self.side_load_frame.unwrap_or(DEFAULT_SIDE_LOAD_FRAME)
    }

    /// Whether the outer wings take fitting torque (input or default).
    pub fn outer_wings_take_fitting_torque(&self) -> bool {
        self.outer_wings_take_fitting_torque
            .unwrap_or(DEFAULT_OUTER_WINGS_TAKE_FITTING_TORQUE)
    }

    /// The fitting directions (main, rear) of the input or their defaults
    /// (the side-load frame gets x, y, z, the other x, z).
    pub fn fitting_directions(&self) -> [Vec<FittingDirection>; 2] {
        let (main, rear) = match self.side_load_frame() {
            SparFrame::Main => (
                DEFAULT_MAIN_FITTING_DIRECTIONS.to_vec(),
                DEFAULT_REAR_FITTING_DIRECTIONS.to_vec(),
            ),
            SparFrame::Rear => (
                DEFAULT_REAR_FITTING_DIRECTIONS.to_vec(),
                DEFAULT_MAIN_FITTING_DIRECTIONS.to_vec(),
            ),
        };
        [
            self.main_fitting_directions.clone().unwrap_or(main),
            self.rear_fitting_directions.clone().unwrap_or(rear),
        ]
    }

    /// The input bay torque shares (torque at the main, at the rear spar
    /// frame); None where absent (computed).
    pub fn bay_torque_inputs(&self) -> [Option<f64>; 2] {
        [self.bay_torque_fraction_main, self.bay_torque_fraction_rear]
    }
}

/// Side of a cutout of the fuselage shell.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum CutoutSide {
    /// Only the left side wall (-y).
    Left,
    /// Only the right side wall (+y).
    Right,
    /// Both side walls.
    #[default]
    Both,
}

/// The posts between the side openings (docs/PROJECT.md "Side openings
/// with a carrying roof"): the strips of the side wall between neighbouring
/// openings.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct WindowPosts {
    /// Stack of the posts (`laminates.stacks`), 0 degrees along the post.
    pub stack: String,
    /// Source of the lay-up.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// A cutout of the fuselage shell between `x_start_m` and `x_end_m`.
/// Without `z_below_m` a canopy: the shell above the sill height
/// `z_above_m` is open, the canopy carries nothing. With `z_below_m` a side
/// opening (window, door): the side wall is open between the two heights,
/// the roof above it carries.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FuselageCutout {
    /// Name (diagnostics).
    pub name: String,
    /// Optional display label.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    /// Forward end [m].
    pub x_start_m: f64,
    /// Aft end [m].
    pub x_end_m: f64,
    /// Sill height, global z [m]: the shell above it is open. It may lie
    /// below the local fuselage axis (the edges then lie on the lower
    /// contour half), but above the bottom and any floor.
    pub z_above_m: f64,
    /// Upper edge of a side opening, global z [m]: the shell above it (the
    /// roof) carries; absent: a canopy, open to the top.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub z_below_m: Option<f64>,
    /// Side of a side opening (needs `z_below_m`); absent: `both`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub side: Option<CutoutSide>,
    /// Optional sill longerons: a left and a right cap along the lower
    /// edge of the cutout (docs/PROJECT.md "Sill longerons").
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sill_longeron: Option<SillLongeron>,
}

/// Sill longerons of a cutout: one cap on each side wall, from the sill
/// height down by `width_m`, between `x_start_m` and `x_end_m` (normally
/// the frames ahead of and behind the cutout). The lay-up is the lay-up
/// zone `zone` of the fuselage structure: every derived section in the x
/// range takes the caps (with the zone's shell and stack), open or closed.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SillLongeron {
    /// Name of the lay-up zone of the caps; every structure range (or
    /// explicit segment) with a section in the x range must have it.
    pub zone: String,
    /// Height of each cap on the side wall [m], measured down from the
    /// sill (the side wall is nearly vertical there).
    pub width_m: f64,
    /// Forward end [m].
    pub x_start_m: f64,
    /// Aft end [m].
    pub x_end_m: f64,
    /// Support of the side wall's lower edge (floor or bottom joint) in
    /// the crippling check of the cap at an opening (docs/BUCKLING.md
    /// "Sill longerons"); absent: `clamped`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wall_lower_edge: Option<WallEdgeSupport>,
    /// Cross-section of the cap (docs/BUCKLING.md "Sill longerons");
    /// absent: a flat rectangle (the zone's run alone).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub profile: Option<CapProfile>,
    /// Source or reasoning of the cap geometry and the edge support
    /// (estimates are labelled here).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// Cross-section of a cap (a sill longeron; the same description serves
/// spar caps later). The element in the wall (or skin) is the run of the
/// cap's lay-up zone in the section analysis; the other elements carry
/// the strain of that run: in the section their axial stiffness and mass
/// are smeared into the cap's shell (docs/PROJECT.md "Sill longerons"),
/// in column buckling and crippling they are elements of their own.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CapProfile {
    /// Shape of the cross-section.
    pub shape: ProfileShape,
    /// `angle`: width of the return flange at the free edge,
    /// perpendicular to the wall [m]; `hat`: depth of the two legs
    /// perpendicular to the wall [m]. Not used for `rectangle`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flange_width_m: Option<f64>,
    /// `hat`: width of the crown parallel to the wall [m]; absent: the
    /// cap width.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub crown_width_m: Option<f64>,
    /// Stack of the flange, legs and crown; absent: the stack of the
    /// cap's zone.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flange_stack: Option<String>,
    /// Height of the side wall next to the cap acting with it in column
    /// buckling [m] (its bending and axial stiffness join the profile's);
    /// absent: [`DEFAULT_EFFECTIVE_WALL_HEIGHT_M`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub effective_wall_height_m: Option<f64>,
    /// Name of the crippling curve (`laminates.crippling_curves`) of the
    /// profile's plate elements; absent: crippling not evaluated.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub crippling_curve: Option<String>,
}

impl CapProfile {
    /// Widths of the plate elements outside the wall [m] (`angle`: the
    /// flange; `hat`: both legs and the crown, the crown absent: the cap
    /// height `cap_width_m`); empty for `rectangle` or without a flange
    /// width.
    pub fn outside_widths_m(&self, cap_width_m: f64) -> Vec<f64> {
        let Some(flange) = self.flange_width_m.filter(|w| *w > 0.0) else {
            return Vec::new();
        };
        match self.shape {
            ProfileShape::Rectangle => Vec::new(),
            ProfileShape::Angle => vec![flange],
            ProfileShape::Hat => vec![flange, flange, self.crown_width_m.unwrap_or(cap_width_m)],
        }
    }
}

/// Wall height acting with a cap in column buckling when
/// `effective_wall_height_m` is absent [m]: none (conservative; the wall
/// still beds the cap as the foundation); generic.
pub const DEFAULT_EFFECTIVE_WALL_HEIGHT_M: f64 = 0.0;

/// Shape of a cap cross-section.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ProfileShape {
    /// The flat cap in the wall alone.
    Rectangle,
    /// The cap in the wall plus a return flange at its free edge,
    /// perpendicular to the wall (an L).
    Angle,
    /// The cap in the wall as the base, two legs perpendicular to the
    /// wall at its edges and a crown parallel to it (a closed hat).
    Hat,
}

/// Empirical crippling curve of a material class in the
/// non-dimensional form of MIL-HDBK-17-3F §5.7.2.3, Eq. 5.7.2.3(a):
/// y = (F_cc/F_cu)(E_xc/Ē) = alpha x^-beta with x = (b/t)(Ē/E_xc)
/// sqrt(F_cu/sqrt(E_xc E_yc)), per plate element by edge condition
/// (docs/BUCKLING.md "Crippling"). Absent coefficients: crippling is
/// not evaluated.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CripplingCurve {
    /// Name (referenced by `CapProfile.crippling_curve`).
    pub name: String,
    /// Source of the coefficients (document, section, figure, how read).
    pub source: String,
    /// Elements with one free edge.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub one_edge_free: Option<CripplingCoefficients>,
    /// Elements supported on both edges.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub no_edge_free: Option<CripplingCoefficients>,
    /// Free text (material class of the data, scope).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// Coefficients of one crippling curve y = alpha x^-beta (non-dimensional,
/// [`CripplingCurve`]) and the x range of its data.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CripplingCoefficients {
    /// Factor alpha [-].
    pub alpha: f64,
    /// Exponent beta [-].
    pub beta: f64,
    /// Smallest x of the data [-] (below: F_cc limited to F_cu).
    pub x_min: f64,
    /// Largest x of the data [-] (above: extrapolated, with a note).
    pub x_max: f64,
}

/// Support of a side wall's lower edge in the crippling check of a sill
/// cap.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum WallEdgeSupport {
    /// Rotation held (wall bonded into the floor or the bottom joint).
    #[default]
    Clamped,
    /// Rotation free (a hinge line).
    SimplySupported,
}

/// Placement of the vertical tail: root leading edge (y = 0).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct VerticalTailPlacement {
    /// x of the root leading edge [m].
    pub root_leading_edge_x_m: f64,
    /// z of the root leading edge [m].
    pub root_leading_edge_z_m: f64,
}

/// Motion of the rudders of two wing-tip fins.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum TipRudderMotion {
    /// Both rudders deflect to the same side (one yaws with, the other
    /// with the same side force).
    #[default]
    Together,
    /// A rudder deflects outboard only; a yaw input moves one of them.
    OutwardOnly,
}

/// Placement of a symmetric pair of fins on the wing tips: the root
/// leading edge lies in the chord plane of the wing at its tip, y = b/2.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct WingTipFins {
    /// Fin root leading edge behind the leading edge of the wing tip [m].
    pub leading_edge_offset_m: f64,
    /// Cant angle [deg]: 0 = vertical, positive = leaning outboard.
    #[serde(default)]
    pub cant_deg: f64,
    /// Toe angle [deg]: positive = leading edge turned inboard, which
    /// raises the inboard force.
    #[serde(default)]
    pub toe_in_deg: f64,
    /// Motion of the two rudders.
    #[serde(default)]
    pub rudder_motion: TipRudderMotion,
}

/// What carries the vertical tail.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum FinAttachment {
    /// One fin on the fuselage in the plane of symmetry (`placement`).
    #[default]
    Fuselage,
    /// One fin on each wing tip; every quantity of the component (area,
    /// mass, structure, rudder) is that of one fin.
    WingTips(WingTipFins),
}

impl FinAttachment {
    fn is_fuselage(&self) -> bool {
        *self == FinAttachment::Fuselage
    }
}

/// Vertical tail: trapezoidal geometry (three-view, centre of pressure)
/// and, optionally, the structural model of the fin: a single
/// (non-mirrored) lifting surface standing on the fuselage, span station =
/// height above the root. With `deck_name` the fin gets a generated deck
/// (the planform mirrored at the root, docs/PROJECT.md "Vertical tail");
/// `deck_name`, `title`, `lift_slope_fraction_of_2pi`,
/// `output_station_step_m` and `structure`
/// are then required together.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct VerticalTail {
    /// What carries the fin: `"fuselage"` (default) or
    /// `{"wing_tips": {...}}`.
    #[serde(default, skip_serializing_if = "FinAttachment::is_fuselage")]
    pub attachment: FinAttachment,
    /// Placement of the root leading edge of a fin on the fuselage (needed
    /// there); fins on the wing tips take it from the wing.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub placement: Option<VerticalTailPlacement>,
    /// Root chord [m].
    pub root_chord_m: f64,
    /// Tip chord [m].
    pub tip_chord_m: f64,
    /// Height root to tip [m].
    pub height_m: f64,
    /// x offset of the tip leading edge behind the root leading edge [m].
    pub tip_leading_edge_offset_m: f64,
    /// Rudder chord [% of the local chord] (geometry only, whole height);
    /// superseded by `control_surfaces` (do not give both).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rudder_chord_pct: Option<f64>,
    /// Control surfaces (the rudder); span station y = height above the
    /// root [m].
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub control_surfaces: Vec<ControlSurface>,
    /// Ribs (height above the root [m]); optional.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub ribs: Vec<Rib>,
    /// File name stem of the generated fin deck; absent: no fin deck
    /// (geometry only).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub deck_name: Option<String>,
    /// Title of the UMR card of the fin deck (at most 16 characters).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub title: Option<String>,
    /// Profile lift slope as a fraction of 2 pi (MLTH card of the fin
    /// deck).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lift_slope_fraction_of_2pi: Option<f64>,
    /// Where the section values come from, if they were computed from the
    /// contour (`mulabit project sections --apply`); only a note. Delete it
    /// after entering other values.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub section_values: Option<SectionValuesBasis>,
    /// Profile neutral point [fraction of chord]; absent: program default.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub neutral_point_chord_fraction: Option<f64>,
    /// Mass of the vertical tail including the rudder [kg] (stick model;
    /// inertia of the rear fuselage cases). Absent: not modelled
    /// separately (e.g. contained in a concentrated mass).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass_kg: Option<f64>,
    /// Spacing of the output stations of the fin deck (LADA) [m].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub output_station_step_m: Option<f64>,
    /// Prescribed shear-centre line [fraction of the local chord behind
    /// the leading edge]; absent: computed from the cross-sections (as for
    /// the wing).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shear_center_chord_fraction: Option<f64>,
    /// Airfoil and thickness along the span (names from `airfoils`), from the
    /// root to the tip; linear in between. They replace `profile` steps in
    /// `structure`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub airfoil_stations: Vec<AirfoilStation>,
    /// Spar lines and the shells between them; replaces the `webs` and
    /// `partition` steps in `structure`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub box_layout: Option<BoxLayout>,
    /// Cross-section steps of the fin (as for the horizontal tail:
    /// `profile`, `linear_distributions`, `shell`, `webs`, `partition`,
    /// `wing_sections`, `deflection`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub structure: Vec<Step>,
    /// Lay-up zones of the fin sections.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub layup_zones: Vec<LayupZone>,
}

/// A point of the fuselage side outline.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FuselageHeightPoint {
    /// Fuselage station x [m].
    pub x_m: f64,
    /// z of the section axis [m] (global).
    pub axis_z_m: f64,
    /// Upper half height b above the axis [m] (RUMP b).
    pub upper_m: f64,
    /// Lower half height b' below the axis [m] (RUMP b').
    pub lower_m: f64,
    /// Upper shape parameter at this station, s = factor * s_e (1 =
    /// ellipse, larger: fuller corners); absent: the value of the structure
    /// range or segment. Linear between the stations of this table.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub upper_shape_factor: Option<f64>,
    /// Lower shape parameter at this station, s' = factor * s_e'; absent as
    /// `upper_shape_factor`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lower_shape_factor: Option<f64>,
}

/// A computed fuselage cross section of a segment (card RUMP).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FuselageStation {
    /// Fuselage station x [m] (also a cut position of the segment).
    pub x_m: f64,
    /// Additional torsion / shear-force printout (*T / *TN); absent:
    /// unchanged.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub torsion_detail: Option<bool>,
    /// Straight contour pieces (*Q).
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub straight_contour: bool,
    /// Number of contour points (*P); absent: 37.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub contour_points: Option<i64>,
}

/// A structural segment of the fuselage: one fuselage deck (RULA/RUMP).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FuselageSegment {
    /// Name used by the fuselage load cases (e.g. "rear").
    pub name: String,
    /// File name stem of the generated deck.
    pub deck_name: String,
    /// Forward end of the segment [m]: the half-width table of the deck
    /// covers [x_start, x_end].
    pub x_start_m: f64,
    /// Aft end of the segment [m].
    pub x_end_m: f64,
    /// Upper shape parameter s = factor * s_e, s_e = sqrt((a^2 + b^2)/2)
    /// (1 = ellipse).
    pub upper_shape_factor: f64,
    /// Lower shape parameter s' = factor * s_e'.
    pub lower_shape_factor: f64,
    /// Computed cross sections (cut positions), forward to aft.
    pub sections: Vec<FuselageStation>,
    /// Print the fuselage summaries after the last section.
    #[serde(default)]
    pub summary: bool,
    /// Cross-section steps of the input model: `shell`, `webs`,
    /// `partition` (materials come from the library).
    #[serde(default)]
    pub structure: Vec<Step>,
    /// Lay-up zones of the segment shells (from named stacks).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub layup_zones: Vec<LayupZone>,
    /// Set when the segment was derived from the fuselage `structure`
    /// (never read from or written to the project file).
    #[serde(skip)]
    pub derived: Option<DerivedSegment>,
}

/// Which cantilever of the fuselage a derived segment is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CantileverEnd {
    /// Free at the nose (firewall), clamped at the forward spar frame.
    Forward,
    /// Free at the tail, clamped at the aft spar frame.
    Rear,
    /// Between the two spar frames: the fuselage on the wing
    /// carry-through, supported by the spar fittings.
    CarryThrough,
}

/// Origin of a segment derived from the fuselage `structure`.
#[derive(Clone, Debug, PartialEq)]
pub struct DerivedSegment {
    /// Index of the structure range (`structure.ranges[i]`) the segment
    /// takes its shells and lay-up zones from.
    pub range: usize,
    /// Forward or rear cantilever.
    pub end: CantileverEnd,
    /// Name of the spar-attachment frame the cantilever is clamped at.
    pub clamp_frame: String,
    /// Clamp station x [m] (always a computed section).
    pub clamp_x_m: f64,
}

impl FuselageSegment {
    /// Project-file path of the input the segment comes from: the manual
    /// segment `index`, or the structure range it was derived from.
    pub fn input_path(&self, index: usize) -> String {
        match &self.derived {
            Some(d) => format!("components.fuselage.structure.ranges[{}]", d.range),
            None => format!("components.fuselage.segments[{index}]"),
        }
    }

    /// Does the segment carry the forward-fuselage cases (engine, nose
    /// gear)? Derived segments know their end; a manual segment is forward
    /// when its centre lies ahead of the wing root leading edge.
    pub fn is_forward(&self, wing_root_leading_edge_x_m: f64) -> bool {
        match &self.derived {
            Some(d) => d.end == CantileverEnd::Forward,
            None => 0.5 * (self.x_start_m + self.x_end_m) < wing_root_leading_edge_x_m,
        }
    }

    /// Clamp station x [m]: the spar frame of a derived segment; of a
    /// manual segment its end on the clamp side (`x_end_m` forward,
    /// `x_start_m` rear).
    pub fn clamp_x_m(&self, forward: bool) -> f64 {
        match &self.derived {
            Some(d) => d.clamp_x_m,
            None if forward => self.x_end_m,
            None => self.x_start_m,
        }
    }
}

/// An x range of the fuselage structure: the shells and lay-up zones of
/// the derived segment lying in it (same format as a manual segment).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FuselageStructureRange {
    /// Forward end of the range [m].
    pub x_start_m: f64,
    /// Aft end of the range [m].
    pub x_end_m: f64,
    /// Upper shape parameter s = factor * s_e (1 = ellipse).
    pub upper_shape_factor: f64,
    /// Lower shape parameter s' = factor * s_e'.
    pub lower_shape_factor: f64,
    /// Longerons at the top and the bottom centre (shell 2) in the skin
    /// (shell 1); no webs.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub longerons: Option<LongeronWidths>,
    /// Cross-section steps: `shell`, `webs`, `partition` (the last two not
    /// together with `longerons`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub structure: Vec<Step>,
    /// Lay-up zones of the shells (from named stacks).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub layup_zones: Vec<LayupZone>,
}

/// Widths of the fuselage longerons along the contour's width; 0: none.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LongeronWidths {
    /// Top [cm].
    pub upper_cm: f64,
    /// Bottom [cm].
    pub lower_cm: f64,
}

/// The fuselage structure over its whole length. The two cantilever
/// segments (forward: free at the firewall, clamped at the forward spar
/// frame; rear: clamped at the aft spar frame, free at the tail) are
/// derived from it and the `spar_attachment` frames (docs/PROJECT.md).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FuselageStructure {
    /// Largest distance between generated cross sections [m]; absent:
    /// 0.5 m.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub section_spacing_m: Option<f64>,
    /// Additional cross sections (and print options of generated ones at
    /// the same station), forward to aft.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub sections: Vec<FuselageStation>,
    /// File name stem of the decks: rear `<stem>`, forward `<stem>_VORN`;
    /// absent: `<wing deck>_RUMPF`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub deck_name_stem: Option<String>,
    /// Structure ranges, forward to aft; each derived segment lies in one.
    pub ranges: Vec<FuselageStructureRange>,
}

/// Are the segments all derived (then they are not written)?
fn segments_derived(segments: &[FuselageSegment]) -> bool {
    !segments.is_empty() && segments.iter().all(|s| s.derived.is_some())
}

/// Fuselage: outline in global axes and structural segments.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Fuselage {
    /// Half width a(x) from nose to tail (top view; RULA a(x)).
    pub half_width: Vec<HalfWidthPoint>,
    /// Side outline: axis z and half heights b, b' over x (RUMP b, b').
    pub height: Vec<FuselageHeightPoint>,
    /// Structural segments (one deck each), entered by hand; absent with
    /// `structure`: derived from it (and then not written back).
    #[serde(default, skip_serializing_if = "segments_derived")]
    pub segments: Vec<FuselageSegment>,
    /// Structure over the whole length (alternative to `segments`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub structure: Option<FuselageStructure>,
    /// Frames and bulkheads (fuselage stations); optional. They bound the
    /// shell panels and are the load introduction points.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub frames: Vec<Frame>,
    /// Cutouts of the shell (canopy); optional. The derived sections in a
    /// cutout are open above its sill.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cutouts: Vec<FuselageCutout>,
    /// Posts between the side openings; absent: the strips between them
    /// transfer nothing from the roof to the lower shell.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub window_posts: Option<WindowPosts>,
    /// Engine compartment (x range without derived fuselage structure);
    /// absent: from the firewall to the fuselage end on the side of the
    /// engine (CG of the mass `load_cases.regulation.engine.mass` ahead of
    /// or aft of the firewall; without it: ahead, a tractor).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub engine_compartment: Option<EngineCompartment>,
    /// Cabin pressure between two pressure bulkheads; absent: the cabin is
    /// not pressurized.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pressurization: Option<Pressurization>,
}

/// Cabin pressure (docs/PROJECT.md "Cabin pressure"): superposed on every
/// load case, and as a case of its own without other loads.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Pressurization {
    /// Largest differential pressure, at the setting of the relief valve
    /// [kPa].
    pub max_differential_kpa: f64,
    /// Forward pressure bulkhead.
    pub forward_bulkhead: PressureBulkhead,
    /// Aft pressure bulkhead.
    pub aft_bulkhead: PressureBulkhead,
    /// Factor on the differential pressure in the pressure-only case, as
    /// LIMIT load; absent: [`DEFAULT_PRESSURE_ONLY_FACTOR`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pressure_only_factor: Option<f64>,
    /// Source of the values.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
}

/// A pressure bulkhead.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PressureBulkhead {
    /// Name of its frame (`components.fuselage.frames`).
    pub frame: String,
    /// Lay-up stack; absent: the bulkhead itself is not checked.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stack: Option<String>,
    /// Radius of a domed (spherical) bulkhead [m]; absent: flat.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dome_radius_m: Option<f64>,
}

/// Factor on the relief-valve pressure when the pressure acts alone
/// (14 CFR 23.365(d)), as LIMIT load; times the safety factor 1.5 the
/// shell is checked for twice the differential pressure.
pub const DEFAULT_PRESSURE_ONLY_FACTOR: f64 = 1.33;

impl Pressurization {
    /// Factor of the pressure-only case (input or default).
    pub fn only_factor(&self) -> f64 {
        self.pressure_only_factor
            .unwrap_or(DEFAULT_PRESSURE_ONLY_FACTOR)
    }

    /// The bulkheads, forward and aft.
    pub fn bulkheads(&self) -> [&PressureBulkhead; 2] {
        [&self.forward_bulkhead, &self.aft_bulkhead]
    }

    /// The bulkheads, forward and aft, to change them.
    pub fn bulkheads_mut(&mut self) -> [&mut PressureBulkhead; 2] {
        [&mut self.forward_bulkhead, &mut self.aft_bulkhead]
    }
}

/// Engine compartment of the fuselage: the x range that carries no
/// distributed fuselage structure (engine mount, cowling and accessories
/// are in the engine group). It must reach one end of the outline (nose
/// of a tractor, tail of a pusher).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct EngineCompartment {
    /// Start x [m].
    pub x_start_m: f64,
    /// End x [m].
    pub x_end_m: f64,
}

/// A number or the name of a value table entry (speed, load factor,
/// point).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(untagged)]
pub enum ValueRef {
    /// The value itself.
    Value(f64),
    /// Name of a table entry.
    Name(String),
}

/// Where the load cases come from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum LoadSource {
    /// Load cases as listed in this file (`wing`, `horizontal_tail`,
    /// `fuselage`).
    #[default]
    Explicit,
    /// Load cases generated from the airworthiness code in `regulation`
    /// (mass cases, speeds, load factors, derived geometry and the
    /// computed wing; docs/PROJECT.md "Load generation").
    Regulation,
}

/// The load cases (LIMIT loads).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LoadCases {
    /// Source of the load cases.
    #[serde(default)]
    pub source: LoadSource,
    /// Wing load cases (LAST), grouped by mass case in mass-case order.
    #[serde(default)]
    pub wing: Vec<WingLoadCase>,
    /// Horizontal-tail load cases (tail load and elevator angle).
    #[serde(default)]
    pub horizontal_tail: Vec<TailLoadCase>,
    /// Fuselage load cases (RULA) per segment.
    #[serde(default)]
    pub fuselage: Vec<FuselageLoadCase>,
    /// Input of the regulation load generator (`source: "regulation"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub regulation: Option<RegulationLoadInput>,
}

/// Airworthiness code of the regulation load generator.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum AirworthinessCode {
    /// CS-23 / 14 CFR Part 23 before Amdt. 23-64 (load paragraphs
    /// 23.321-23.499).
    Cs23,
}

/// Airplane category (CS/FAR 23.3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum AirplaneCategory {
    Normal,
    Utility,
    Acrobatic,
}

/// Input of the regulation load generator: what the airworthiness code
/// needs beyond the project data (geometry, masses, speeds and load
/// factors are taken from the project). All loads are LIMIT loads.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct RegulationLoadInput {
    /// Airworthiness code.
    pub code: AirworthinessCode,
    /// Airplane category (minimum load factors).
    pub category: AirplaneCategory,
    /// Alpha distributions of the wing cases.
    pub wing: RegulationWingInput,
    /// Effective elevator angle tau*eta*delta at full deflection [deg]
    /// (23.423(a) sudden full deflection).
    pub elevator_full_effective_deg: f64,
    /// Maximum operating altitude [m]. The gusts with flaps retracted act
    /// there, at most at 20 000 ft (23.333(c)(1), 23.321(b)(1)): density of
    /// the alleviation factor, compressibility in the lift slopes
    /// (23.321(c)). Absent: sea level, incompressible (not conservative for
    /// higher flight, reported by the consistency check).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_operating_altitude_m: Option<f64>,
    /// Pitch radius of gyration as a fraction of half the fuselage length,
    /// R_y = k_y / (L/2) (Raymer, Aircraft Design, ch. 16; 23.423(b)).
    pub pitch_gyration_ratio: f64,
    /// Yaw radius of gyration as a fraction of (b + L)/4,
    /// R_z = k_z / ((b + L)/4) (Raymer; 23.443 fin gust).
    pub yaw_gyration_ratio: f64,
    /// Effective aspect ratio of the vertical tail as a multiple of its
    /// geometric aspect ratio h^2/S_V (end-plate effect of fuselage and
    /// horizontal tail); absent: 1.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fin_aspect_ratio_factor: Option<f64>,
    /// Override of the wash factor at the horizontal surface (HT gust
    /// increments, elevator angles): aft tail the downwash factor
    /// 1 - d eps/d alpha in (0, 1]; canard the upwash factor
    /// 1 + d eps_u/d alpha >= 1; absent: from the vortex lattice, for a
    /// canard `aerodynamics.canard_upwash_factor` if entered. For a deliberately
    /// conservative calculation; reported as an info diagnostic.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub downwash_factor: Option<f64>,
    /// Override of the height of the vertical-tail centre of pressure
    /// above the fuselage axis [m] (lever of the fuselage torsion of the
    /// fin cases, 23.441/23.443); absent: derived from the VT geometry.
    /// Reported as an info diagnostic.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vertical_tail_center_of_pressure_height_m: Option<f64>,
    /// Concentrated masses carried by the fuselage segments as inertia
    /// loads (engine group, fin, tail cone, ...). The horizontal tail is
    /// not listed: its mass is a component mass.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub concentrated_masses: Vec<ConcentratedMass>,
    /// Engine (23.361 torque, 23.363 side load); absent: no engine cases.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub engine: Option<EngineInput>,
    /// Nose landing gear (23.499); absent: no nose-gear case.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nose_gear: Option<NoseGearInput>,
    /// Limit inertia load factor of the landing conditions n (23.473(g),
    /// at least 2.67; the wing landing cases 23.479/23.481 and the
    /// rear-fuselage landing case); absent: 2.67.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub landing_inertia_load_factor: Option<f64>,
}

/// Alpha distributions of the generated wing cases (names of
/// `components.wing.alpha_distributions`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct RegulationWingInput {
    /// Distributions of every wing case (e.g. the twist).
    #[serde(default)]
    pub base_distributions: Vec<String>,
    /// Flap distribution of the flaps-extended case (23.345); absent: no
    /// flap cases.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flap_distribution: Option<String>,
    /// Flap position of the fast flight (reflex); absent: the flap stays
    /// at 0 deg in every case with retracted flaps.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub high_speed_flap: Option<HighSpeedFlap>,
    /// Full aileron deflection at VA (23.349 / 23.455(a)(1)); absent: no
    /// rolling cases.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub aileron_va_distribution: Option<String>,
    /// One third of the full aileron deflection at VD (23.455(a)(3)).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub aileron_vd_distribution: Option<String>,
}

/// Flap turned up in fast flight: less nose-down moment of a cambered
/// profile and so less download on the tail, but more lift on the outer wing.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct HighSpeedFlap {
    /// Alpha distribution of the turned-up flap (name in
    /// `components.wing.alpha_distributions`), added to the base
    /// distributions. Its moment comes from `cm_slope_per_deg` of the flap:
    /// `profile_cm_half` is the value at 0 deg.
    pub distribution: String,
    /// The position belongs to every speed above this one (equivalent air
    /// speed [km/h]); up to it the flap is at 0 deg. The flap itself is
    /// loaded at `deflection_limits_deg.trailing_edge_up_deg`.
    pub above_speed_kmh: f64,
}

/// A concentrated mass (inertia load on the fuselage).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ConcentratedMass {
    /// Name (referenced by `engine.mass`).
    pub name: String,
    /// Mass [kg].
    pub mass_kg: f64,
    /// Position: x [m] or the name of a (reference or derived) point.
    pub at: ValueRef,
}

/// Engine data of 23.361 (and the propeller of 23.345(d)).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct EngineInput {
    /// Name of the concentrated mass of the engine group (engine,
    /// propeller, mount, ...). With a mass breakdown an empty item attached
    /// to the fuselage (one engine), or a mirrored one attached to the wing
    /// (one engine per side; power and torque are per engine).
    pub mass: String,
    /// Maximum continuous power [kW]: engine torque of 14 CFR 23.361(a)(2)
    /// and the slipstream of 75 % of it in 23.345(d)(1).
    pub power_kw: f64,
    /// Propeller speed at the maximum continuous power [1/min].
    pub propeller_rpm: f64,
    /// Take-off power [kW]: engine torque of 23.361(a)(1) (with 75 % of
    /// the flight condition A loads) and the slipstream of 23.345(d)(2).
    /// Absent: equal to `power_kw` (then 23.361(a)(1) is covered by
    /// (a)(2) and not generated). Must not be below `power_kw`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub takeoff_power_kw: Option<f64>,
    /// Propeller speed at the take-off power [1/min]; absent:
    /// `propeller_rpm`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub takeoff_propeller_rpm: Option<f64>,
    /// Number of cylinders (torque factor 23.361(c)); 0 = turbo-propeller
    /// (adds 23.361(a)(3), malfunction of the propeller control).
    pub cylinders: u32,
    /// Limit torque of a sudden engine stoppage [N m] (23.361(b), turbine
    /// engines): value of the engine manufacturer. Absent: not computed
    /// (info diagnostic for a turbine).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stoppage_torque_n_m: Option<f64>,
    /// Angle of the engine axis about the vertical axis [deg], positive:
    /// aft end inboard. Only for engines on the wing: direction of the
    /// thrust (side force on the mount, lever about the centre of gravity
    /// in 23.367).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub axis_toe_deg: Option<f64>,
    /// Propeller: thrust and gyroscopic loads (23.371); with a single
    /// tractor engine on the fuselage axis (y = 0) also the slipstream on
    /// the flaps of CS 23.345(d). Absent: neither (info diagnostic).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub propeller: Option<PropellerInput>,
}

/// Propeller data: thrust (actuator-disc momentum theory), slipstream
/// (CS 23.345(d)) and gyroscopic loads (23.371).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PropellerInput {
    /// Propeller diameter [m].
    pub diameter_m: f64,
    /// Name of the mass item of the propeller: its inertia about the x axis
    /// is the polar inertia of the gyroscopic loads, its mass counts on the
    /// mount of an engine on the wing. Absent: no gyroscopic loads (warning).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass: Option<String>,
    /// Drag of the windmilling propeller of a failed engine as a fraction
    /// of the thrust of the running one [-], the drag limiting system
    /// failed (23.367(a), engines on the wing). Absent: 0 (warning).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub windmilling_drag_thrust_ratio: Option<f64>,
    /// Number of blades [-]; documentation only (momentum theory does not
    /// use it).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub blades: Option<u32>,
    /// Propeller efficiency eta at the flap speed [-]: thrust T = eta P / V.
    /// Absent: the ideal efficiency of the actuator disc (all power into
    /// thrust, P = T (V + v_i)), the largest thrust of the momentum theory
    /// and therefore conservative. A value above the ideal efficiency is
    /// limited to it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub efficiency: Option<f64>,
    /// Global x of the propeller disc [m]; absent: the fuselage nose (first
    /// station of the fuselage outline; the spinner tip lies slightly ahead
    /// of the disc, which lengthens the contraction path: conservative).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub disc_x_m: Option<f64>,
    /// Global z of the thrust line [m]; absent: the fuselage axis z at the
    /// disc station (0 without a fuselage outline).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub axis_z_m: Option<f64>,
}

/// Nose landing gear of 23.499.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct NoseGearInput {
    /// Point of the nose wheel ground contact (x, z).
    pub wheel: String,
    /// Point of the main gear ground contact (x).
    pub main_gear: String,
}

/// A wing load case (LAST).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct WingLoadCase {
    /// Title (at most 26 characters).
    pub title: String,
    /// Mass case name.
    pub mass_case: String,
    /// LIMIT load factor: number or name in `load_factors`.
    pub load_factor: ValueRef,
    /// Speed: number [km/h EAS] or name (mass case speeds first, then the
    /// aircraft speeds).
    pub speed: ValueRef,
    /// Names of the superposed alpha distributions.
    #[serde(default)]
    pub distributions: Vec<String>,
    /// Tail correction (n = total load factor; LSTB trim cases).
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub tail_correction: bool,
}

/// A horizontal-tail load case: tail load (unit-mass convention: the deck
/// load factor is the tail load in kN) and elevator angle.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct TailLoadCase {
    /// Title (at most 26 characters).
    pub title: String,
    /// Mass case name (for its speeds).
    pub mass_case: String,
    /// Speed: number [km/h EAS] or name.
    pub speed: ValueRef,
    /// Net tail load [N] (lift minus the tail's own inertia force,
    /// positive up).
    pub tail_load_n: f64,
    /// Effective elevator angle tau*delta on the elevator span [deg].
    pub elevator_effective_deg: f64,
    /// Start a new planform block (UMRA) with this case; a new block also
    /// starts when a block would exceed the program's distribution limit.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub new_block: bool,
}

/// A fuselage load case (RULA): forces in N, moment in N m.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FuselageLoadCase {
    /// Name of the fuselage segment.
    pub segment: String,
    /// Title (at most 35 characters).
    pub title: String,
    /// Vertical force F_V [N] (up positive).
    pub vertical_force_n: f64,
    /// Horizontal force F_H [N].
    #[serde(default)]
    pub horizontal_force_n: f64,
    /// Torsion moment M_D [N m].
    #[serde(default)]
    pub torsion_moment_n_m: f64,
    /// Load point of F_V: x [m] or the name of a (reference or derived)
    /// point.
    pub vertical_force_at: ValueRef,
    /// Load point of F_H; absent: that of F_V.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub horizontal_force_at: Option<ValueRef>,
}

/// Ply materials, core materials and named stacks (classical lamination
/// theory, [`crate::laminate`]). Moduli and strengths in MPa. The names
/// are the stable ids (stacks and zones refer to them); the same structure
/// can serve as an external library file whose entries are copied into a
/// project (with `source` noting the origin).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Laminates {
    /// Ply materials (unidirectional tape, fabric).
    #[serde(default)]
    pub ply_materials: Vec<PlyMaterial>,
    /// Sandwich core materials (foam, honeycomb).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub core_materials: Vec<CoreMaterial>,
    /// Named stacks, reusable by several zones.
    #[serde(default)]
    pub stacks: Vec<Stack>,
    /// Empirical crippling curves (cap profiles).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub crippling_curves: Vec<CripplingCurve>,
}

/// Form of a ply material.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum PlyForm {
    /// Unidirectional tape (1 = fibre direction).
    Unidirectional,
    /// Woven fabric (1 = warp, 2 = weft).
    Fabric,
    /// Solid wood (1 = grain direction, 2 = across the grain); the ply
    /// thickness is a lamina of the board (library: 1 mm, so the count is
    /// the thickness in mm). Values per H. Winter, see library/README.md.
    SolidWood,
    /// Aircraft plywood, homogenized sheet (1 = face grain, 2 = across the
    /// face grain; the ply thickness is the sheet thickness).
    Plywood,
}

impl PlyForm {
    /// All forms in display order.
    pub const ALL: [PlyForm; 4] = [
        PlyForm::Unidirectional,
        PlyForm::Fabric,
        PlyForm::SolidWood,
        PlyForm::Plywood,
    ];

    /// German label.
    pub fn label(self) -> &'static str {
        match self {
            PlyForm::Unidirectional => "UD",
            PlyForm::Fabric => "Gewebe",
            PlyForm::SolidWood => "Vollholz",
            PlyForm::Plywood => "Sperrholz",
        }
    }

    /// Is the form a wood product (solid wood or plywood)?
    pub fn is_wood(self) -> bool {
        matches!(self, PlyForm::SolidWood | PlyForm::Plywood)
    }
}

/// A ply material: cured ply properties in its material axes.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PlyMaterial {
    /// Name used by stacks (at most 24 characters: the generated SCHI name
    /// appends the orientation).
    pub name: String,
    /// Description (product, source of the values).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    /// Where the entry came from (e.g. "library:<file>#<name>" when it was
    /// imported from a material/stack library); absent: entered here.
    /// Informational; the project stays self-contained.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
    /// Unidirectional or fabric.
    pub form: PlyForm,
    /// Young's modulus along 1 [MPa].
    pub e1_mpa: f64,
    /// Young's modulus along 2 [MPa].
    pub e2_mpa: f64,
    /// In-plane shear modulus [MPa].
    pub g12_mpa: f64,
    /// Major Poisson's ratio nu12 [-].
    pub nu12: f64,
    /// Density of the cured ply [g/cm^3].
    pub density_g_per_cm3: f64,
    /// Cured ply thickness [mm].
    pub ply_thickness_mm: f64,
    /// Design strengths (allowables without safety factor) [MPa].
    pub strength: PlyStrengths,
    /// No-growth strain of the damage-tolerance check; absent: no value
    /// known. Holds in every condition.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub no_growth_strain: Option<NoGrowthStrain>,
    /// Values in other conditions; the values above are those of "rt_dry".
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub conditions: Vec<PlyCondition>,
}

/// No-growth strain: fibre strain at LIMIT load (magnitudes) [1e-6] below
/// which a damage that may stay undetected does not grow under repeated
/// loads. Used by the damage-tolerance check of the zones marked `pse`
/// only, without safety factor ([`super::damage_tolerance`]).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct NoGrowthStrain {
    /// Tension [1e-6].
    pub tension_microstrain: f64,
    /// Compression [1e-6].
    pub compression_microstrain: f64,
}

/// Ply strengths in the material axes (magnitudes) [MPa].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PlyStrengths {
    /// Tension along 1 (X_t) [MPa].
    pub tension_1_mpa: f64,
    /// Compression along 1 (X_c) [MPa].
    pub compression_1_mpa: f64,
    /// Tension along 2 (Y_t) [MPa].
    pub tension_2_mpa: f64,
    /// Compression along 2 (Y_c) [MPa].
    pub compression_2_mpa: f64,
    /// In-plane shear (S) [MPa].
    pub shear_12_mpa: f64,
}

/// Kind of a core material.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum CoreKind {
    Foam,
    Honeycomb,
}

/// A sandwich core material.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CoreMaterial {
    /// Name used by stacks (at most 35 characters).
    pub name: String,
    /// Description (product, source of the values).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    /// Where the entry came from (e.g. "library:<file>#<name>" when it was
    /// imported from a material/stack library); absent: entered here.
    /// Informational; the project stays self-contained.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
    /// Foam or honeycomb.
    pub kind: CoreKind,
    /// Density [kg/m^3].
    pub density_kg_per_m3: f64,
    /// Adhesive between the core and one face [kg/m^2]; counted on both sides
    /// of the core. The film lies inside the surface of the core: it adds
    /// mass, no thickness. Absent: none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub adhesive_kg_per_m2: Option<f64>,
    /// Transverse shear modulus G_xz [MPa], x = ribbon direction of a
    /// honeycomb (L); the angle of the core layer turns it in the stack.
    pub shear_modulus_xz_mpa: f64,
    /// Transverse shear modulus G_yz [MPa], across the ribbon (W).
    pub shear_modulus_yz_mpa: f64,
    /// In-plane Young's modulus [MPa] (foam: its modulus; honeycomb: about
    /// 0); absent: 0.
    #[serde(default)]
    pub e_in_plane_mpa: f64,
    /// In-plane shear modulus [MPa]; absent: 0.
    #[serde(default)]
    pub g_in_plane_mpa: f64,
    /// Transverse shear strength [MPa] along the ribbon of a honeycomb (L,
    /// tau_xz); absent: the value across it (isotropic foam, or only the
    /// weaker value known).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shear_strength_xz_mpa: Option<f64>,
    /// Transverse shear strength [MPa] across the ribbon (W, tau_yz), the
    /// weaker direction; give it together with `compressive_strength_mpa`.
    /// The single value `shear_strength_mpa` of older files is read as this one
    /// ([`read_former_core_fields`]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shear_strength_yz_mpa: Option<f64>,
    /// Factors on both shear strengths over the thickness of the core layer,
    /// rising thickness (honeycomb: thick cores carry less shear stress than
    /// the tested one); linear between, constant beyond the entries; empty: 1.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub shear_strength_thickness_factors: Vec<CoreThicknessFactor>,
    /// Compressive strength [MPa] (also the normal allowable of the
    /// generated SCHI material).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub compressive_strength_mpa: Option<f64>,
    /// Through-thickness (stabilizing) compression modulus E_z [MPa] for
    /// the face-wrinkling check; absent: foam 2 (1 + 1/3) G (isotropic
    /// foam), honeycomb not evaluated.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub e_through_thickness_mpa: Option<f64>,
    /// Honeycomb cell size (inscribed circle) [mm] for the intracell
    /// dimpling check; absent: not evaluated.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cell_size_mm: Option<f64>,
    /// Values in other conditions; the values above are those of "rt_dry".
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub conditions: Vec<CoreCondition>,
}

/// Rename the single core shear strength of older project and library files,
/// `shear_strength_mpa`, to `shear_strength_yz_mpa` (the weaker direction, so
/// the value stays on the safe side) before the schema check. `laminates` is
/// the object that holds `core_materials`. A file that has both names keeps
/// them and is rejected by the schema.
pub(crate) fn read_former_core_fields(laminates: &mut serde_json::Value) {
    fn rename(set: &mut serde_json::Value) {
        let Some(fields) = set.as_object_mut() else {
            return;
        };
        if !fields.contains_key("shear_strength_yz_mpa") {
            if let Some(value) = fields.remove("shear_strength_mpa") {
                fields.insert("shear_strength_yz_mpa".into(), value);
            }
        }
    }
    let cores = laminates
        .get_mut("core_materials")
        .and_then(serde_json::Value::as_array_mut);
    for core in cores.into_iter().flatten() {
        rename(core);
        let sets = core
            .get_mut("conditions")
            .and_then(serde_json::Value::as_array_mut);
        for set in sets.into_iter().flatten() {
            rename(set);
        }
    }
}

/// Transverse shear strength of a core of another thickness than the tested
/// one, as a factor on the entered strengths (both directions, every data set).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CoreThicknessFactor {
    /// Thickness of one core layer [mm].
    pub thickness_mm: f64,
    /// Shear strength relative to the entered value [-].
    pub factor: f64,
}

impl CoreMaterial {
    /// Factor on the shear strengths of a core layer of this thickness [-]:
    /// linear between the entries of `shear_strength_thickness_factors`,
    /// constant beyond them; 1 without entries.
    pub fn shear_strength_factor(&self, thickness_mm: f64) -> f64 {
        let table = &self.shear_strength_thickness_factors;
        let Some(above) = table.iter().position(|e| e.thickness_mm >= thickness_mm) else {
            return table.last().map_or(1.0, |e| e.factor);
        };
        if above == 0 {
            return table[0].factor;
        }
        let (a, b) = (table[above - 1], table[above]);
        let share = (thickness_mm - a.thickness_mm) / (b.thickness_mm - a.thickness_mm);
        a.factor + share * (b.factor - a.factor)
    }

    /// Transverse shear strengths [L, W] = [tau_xz, tau_yz] [MPa].
    pub fn shear_strengths_mpa(&self) -> Option<[f64; 2]> {
        let across = self.shear_strength_yz_mpa?;
        Some([self.shear_strength_xz_mpa.unwrap_or(across), across])
    }

    /// Smallest transverse shear strength of all directions [MPa]: governs
    /// where the shear acts in every direction or the direction is unknown.
    pub fn smallest_shear_strength_mpa(&self) -> Option<f64> {
        self.shear_strengths_mpa().map(|[l, w]| l.min(w))
    }
}

/// A named stack: the layers from the outside to the inside. A stack with
/// a core layer is a sandwich, otherwise a solid laminate.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Stack {
    /// Name used by the zones.
    pub name: String,
    /// Description.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    /// Where the entry came from (e.g. "library:<file>#<name>" when it was
    /// imported from a material/stack library); absent: entered here.
    /// Informational; the project stays self-contained.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
    /// Layers from the outside to the inside.
    pub layers: Vec<StackLayer>,
}

/// A layer of a stack: `count` plies of one ply material at one angle, or
/// plies whose thickness follows a linear distribution of the component
/// (spar caps), or a core.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct StackLayer {
    /// Ply material name; give `ply` or `core`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ply: Option<String>,
    /// Ply orientation [deg] against the laminate x axis (span; fuselage:
    /// axis), -90..90; required for a ply. Core: direction of the honeycomb
    /// ribbon; absent: 0 (ribbon along the span or the fuselage axis).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub angle_deg: Option<f64>,
    /// Number of plies (each `ply_thickness_mm`); give `count` or
    /// `thickness_distribution`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub count: Option<u32>,
    /// Number of the component's linear distribution (LIVT) giving the
    /// thickness of this ply group [mm] over y (e.g. a tapered spar cap).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thickness_distribution: Option<i64>,
    /// Core material name.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub core: Option<String>,
    /// Core thickness [mm].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thickness_mm: Option<f64>,
    /// The optimizer leaves the layer as it is: the plies every zone with this
    /// stack must have (handling, impact), or a given core. It only adds plies
    /// to them, between the fixed ones.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub fixed: bool,
    /// Relaxed (fractional) ply count of the optimizer's continuous stage
    /// ([`super::optimizer`]); when set it replaces `count` in the layer
    /// thickness. Internal only: never read from or written to the file.
    #[serde(skip)]
    #[schemars(skip)]
    pub relaxed_count: Option<f64>,
}

impl StackLayer {
    /// Number of plies of a `count` layer (the relaxed count of the
    /// optimizer if set); None for a core or a thickness distribution.
    pub fn ply_count(&self) -> Option<f64> {
        self.relaxed_count.or(self.count.map(f64::from))
    }
}

/// A lay-up zone of a component: shell `shell` of its cross sections is
/// generated from the stack.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LayupZone {
    /// Name of the zone (unique within the component).
    pub name: String,
    /// Label in the drawings and tables; absent: the name.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    /// Shell number (SCHA) of the zone, used by the `webs` and `partition`
    /// steps; must not also be given as a `shell` step.
    pub shell: i64,
    /// Name of the stack.
    pub stack: String,
    /// Principal structural element: its failure would be catastrophic, so
    /// damage tolerance is shown for it ([`super::damage_tolerance`]).
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub pse: bool,
}

/// A rib of a lifting surface.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Rib {
    /// Span station [m] (vertical tail: height above the root).
    pub y_m: f64,
    /// Label (e.g. "hinge rib"); absent: none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
}

/// Purpose of a fuselage frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum FramePurpose {
    /// Firewall (engine mount attachment).
    Firewall,
    /// Engine mount attachment (without a firewall).
    EngineMount,
    /// Wing spar attachment.
    SparAttachment,
    /// Landing-gear attachment.
    Gear,
    /// Tail (stabilizer / fin) attachment.
    TailAttachment,
    /// Other frame or bulkhead (seat, stiffening).
    Other,
}

impl FramePurpose {
    /// German label (GUI, listing).
    pub fn label(self) -> &'static str {
        match self {
            FramePurpose::Firewall => "Brandschott",
            FramePurpose::EngineMount => "Motorträger",
            FramePurpose::SparAttachment => "Holmanschluss",
            FramePurpose::Gear => "Fahrwerk",
            FramePurpose::TailAttachment => "Leitwerksanschluss",
            FramePurpose::Other => "Spant",
        }
    }
}

/// A fuselage frame (bulkhead).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Frame {
    /// Name (unique).
    pub name: String,
    /// Fuselage station x [m].
    pub x_m: f64,
    /// What the frame carries.
    pub purpose: FramePurpose,
    /// Named points whose loads this frame introduces although they lie
    /// off its station (e.g. the nose-wheel contact point of a gear leg
    /// mounted on the firewall).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub carries: Vec<String>,
    /// Label in the drawings; absent: the name.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    /// The frame bounds the bays of a canopy cutout (it guides the side
    /// walls, docs/PROJECT.md "Torsion in the cutout bay"); absent:
    /// [`DEFAULT_FRAME_BOUNDS_CUTOUT_BAYS`]. false: the walls pass it (a
    /// partial frame under the opening).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bounds_cutout_bays: Option<bool>,
}

/// Whether a frame bounds cutout bays when `bounds_cutout_bays` is
/// absent: yes (every frame, the spar-attachment frames included, is
/// rigid in its plane and guides the side walls); generic.
pub const DEFAULT_FRAME_BOUNDS_CUTOUT_BAYS: bool = true;

impl Frame {
    /// Whether the frame bounds cutout bays (input or default).
    pub fn bounds_cutout_bays(&self) -> bool {
        self.bounds_cutout_bays
            .unwrap_or(DEFAULT_FRAME_BOUNDS_CUTOUT_BAYS)
    }
}

/// Kind of a stiffness target.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum StiffnessKind {
    /// Maximum tip deflection |w| [m] under a load case (or all computed
    /// cases) of the deflection step (BIEG).
    TipDeflection,
    /// Minimum torsional stiffness GJ [N m^2] at a station (linear between
    /// the computed cross sections).
    TorsionalStiffness,
}

/// A stiffness target (constraint), evaluated against the computed decks
/// (LIMIT loads, no safety factor).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct StiffnessTarget {
    /// Name of the target.
    pub name: String,
    /// Component: "wing", "horizontal_tail" or a fuselage segment name.
    pub component: String,
    /// What is limited.
    pub kind: StiffnessKind,
    /// Tip deflection: title of the load case; absent: the largest of all
    /// computed deflection cases.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub load_case: Option<String>,
    /// Tip deflection: largest allowed |w| [m].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_deflection_m: Option<f64>,
    /// Torsional stiffness: station [m] (span y; fuselage: x).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub station_m: Option<f64>,
    /// Torsional stiffness: smallest allowed GJ [N m^2].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_torsional_stiffness_n_m2: Option<f64>,
    /// Why (e.g. flutter, aileron effectiveness, ground clearance).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
}
