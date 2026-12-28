//! Settings of the lay-up optimizer ([`crate::project::optimizer`]) with
//! their defaults.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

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
    /// Evaluate every neighbour of the final design (one step, swap or trade)
    /// before a component counts as converged, also those which the model of
    /// the search puts clearly outside the constraints (docs/OPTIMIZER.md,
    /// "Convergence and limits"); default false. Takes longer; the final design
    /// is solved completely either way.
    #[serde(default, skip_serializing_if = "is_false")]
    pub confirm_all_neighbours: bool,
    /// Zones kept as they are, as "<component>/<zone>" (e.g.
    /// "wing/spar_web", "wing/aileron/skin", "fuselage/rear/skin"), or all
    /// zones of a component ("wing", "wing/aileron", "fuselage/rear"); the
    /// web of a fixed web zone also keeps its position.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub fixed_zones: Vec<String>,
    /// Solid zones that may get a core, as "<component>/<zone>" (e.g.
    /// "wing/rear_web"): the optimizer tries a core of the project between
    /// their plies. Default: none, a solid zone stays solid. Needs
    /// `change_topology`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub core_allowed_zones: Vec<String>,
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
    pub excluded_checks: Vec<crate::project::critical::MarginCheck>,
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
    /// materials); a sandwich may lose its core, a solid laminate gets one
    /// only in `core_allowed_zones`;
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

fn is_false(value: &bool) -> bool {
    !value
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
            confirm_all_neighbours: false,
            fixed_zones: Vec::new(),
            core_allowed_zones: Vec::new(),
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
