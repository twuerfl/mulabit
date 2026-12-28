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
//!
//! The types lie in one submodule per subject; this module holds the
//! project itself with the components and re-exports all of them.

mod aerodynamics;
mod carry_through;
mod control_surfaces;
mod environment;
mod fuselage;
mod laminates;
mod lifting_surface;
mod load_input;
mod mass_input;
mod optimizer;
mod performance;
mod settings;
mod vertical_tail;

pub use aerodynamics::*;
pub use carry_through::*;
pub use control_surfaces::*;
pub use environment::*;
pub use fuselage::*;
pub use laminates::*;
pub use lifting_surface::*;
pub use load_input::*;
pub use mass_input::*;
pub use optimizer::*;
pub use performance::*;
pub use settings::*;
pub use vertical_tail::*;

// Only for the documentation: field descriptions link to these modules as
// `super::...`. They are also the descriptions in the generated schema and
// therefore keep their wording.
#[allow(unused_imports)]
use super::{damage_tolerance, masses};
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
    /// The component with the key `key`; None for any other key.
    pub fn from_key(key: &str) -> Option<ParentComponent> {
        [
            ParentComponent::Wing,
            ParentComponent::HorizontalTail,
            ParentComponent::VerticalTail,
        ]
        .into_iter()
        .find(|p| p.key() == key)
    }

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
