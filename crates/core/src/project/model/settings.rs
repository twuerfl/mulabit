//! Settings of the analyses: allowables, normal modes, buckling, and the
//! stiffness targets.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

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
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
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
    /// Coefficient k of the wrinkling stress of faces on a honeycomb core, k
    /// (E_f E_c t_f/t_c)^(1/2) [-]; the lower of this and of 0.5 (E_f E_c
    /// G_c)^(1/3) counts. Default 0.60, a design value for faces with
    /// imperfections (NASA/CR-1999-208994, table 3; tests on solid cores), no
    /// guaranteed lower bound; 0.33 for a conservative check. Foam cores do not
    /// use it (docs/BUCKLING.md "Sandwich").
    #[serde(default = "default_honeycomb_wrinkling_coefficient")]
    pub honeycomb_wrinkling_coefficient: f64,
}

fn default_honeycomb_wrinkling_coefficient() -> f64 {
    crate::buckling::sandwich::HONEYCOMB_WRINKLING_COEFFICIENT
}

impl Default for BucklingSettings {
    fn default() -> Self {
        BucklingSettings {
            edges: BucklingEdges::default(),
            cap_crippling_zones: Vec::new(),
            honeycomb_wrinkling_coefficient: default_honeycomb_wrinkling_coefficient(),
        }
    }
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
