//! Conditions of the materials: temperature and moisture of the
//! environments, the zones they apply to and the material values in them.

use super::*;
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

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
