//! Masses: mass cases with their centre-of-gravity limits, the mass
//! breakdown with its items and finish, the fuel tanks.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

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
    /// they override the aircraft speeds of the same name. With generated
    /// load cases (source "regulation") only "VA": VC, VD, VF, VB and VMC
    /// hold for the whole aircraft and are an error here.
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
