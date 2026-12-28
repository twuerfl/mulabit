//! Lay-up optimizer (ROADMAP step 5, docs/OPTIMIZER.md): sizes the
//! lay-up zones, the tapered ply groups and the web positions of a project
//! for minimum mass.
//!
//! * **Design variables** per zone: the ply count of every ply group of
//!   its stack (one ply material at one angle; with `change_topology` a
//!   group may go to 0 = removed and groups of the project's ply materials
//!   at 0/±45/90° may be added after a sensitivity screening), the
//!   thickness and the material (project cores) of every core; per
//!   tapered group (LIVT) the ply count at every computed station; per
//!   lifting surface the web positions (main spar ± 5 % chord, auxiliary
//!   webs within bounds; control-surface hinge spars stay). With the
//!   symmetry or balance rule, mirrored or ±θ groups share one variable.
//! * **Objective**: mass of the zones, from the stacks and the wall
//!   lengths of the computed cross sections of the design (wing and tails:
//!   one half span).
//! * **Constraints**: strength and buckling RF >= 1 of every zone as
//!   p-norm aggregates of all wall points / panels (per station for a
//!   zone with tapered groups), the stiffness targets, optional frequency
//!   limits of the stick model, the fixed plies (never changed), the
//!   construction (every face keeps a ply: no sandwich/solid switch), the
//!   taper rules (thinner outboard, drops per station), the web spacing and
//!   the optional manufacturing rules.
//! * **Components are independent**: the masses are entered in the project
//!   and the empty mass is fixed; a zone only changes its own component
//!   (wing, tail, control surface, fuselage segment). Each component is
//!   optimized on its own with the loads of the initial build. Only the
//!   distribution of the fuselage mass, and with it its inertia loads,
//!   follows the lay-up: the load update covers it.
//! * **Two stages**: (1) continuous relaxation, MMA steps ([`mma`] behind
//!   [`step::ContinuousStep`]) with analytic or finite-difference sensitivities, exact
//!   linear rows and a trust region, then the admission of added ply
//!   groups and a second continuous pass; (2) rounding to the grid and a
//!   deterministic local search (single moves, station-wise taper moves,
//!   combined moves, swaps). Deterministic: no random numbers, ties broken
//!   by variable order.
//! * **Verification**: the optimized project is built and run completely
//!   (`project run`); the report takes its margins from that run.
//!   A design that violates a constraint under the loads of the
//!   optimized project is repaired on the grid (load update).
//!
//! The optimizer proposes: the project file changes only on request
//! (`--apply`, GUI button) through [`super::save`].

pub mod aggregate;
mod considered;
mod evaluate;
pub mod geometry;
mod interior;
pub mod mma;
pub(super) mod plan;
pub mod report;
mod search;
pub mod selection;
pub mod step;
pub mod zone_walls;

use super::critical::{deck_key, surface_key, MarginCheck};
use super::definition_edit::{self, DefinitionKind, Place};
use super::geometry_edit::control_surfaces;
use super::layup::{self, Construction, PlyRow};
use super::model::*;
use super::summary::{self, DeckRun, ProjectRun};
use super::{buckling, modes, Built};
use crate::aero::cards::RunOptions;
use crate::input::json::{InputError, SpanValue};
use crate::output::json::SectionOut;
use considered::Considered;
use evaluate::{Context, Evaluation, FrequencyLimit};
use plan::{OwnerPlan, VariableKind};
use schemars::JsonSchema;
use search::OwnerRun;
use serde::Serialize;
use std::collections::HashMap;
use std::time::Instant;

pub use evaluate::AGGREGATION_EXPONENT;
pub use plan::{ALLOWED_ANGLES_DEG, MIN_FACE_PLIES, MIN_GROUP_PLIES, MIN_RELAXED_PLIES};
pub use search::{ADMISSION_MARGIN, SCREENING_ACTIVE_RF, TAPER_FALLBACK_TRIES};

/// Value of `format` of the optimization document.
pub const FORMAT_NAME: &str = "mulabit-project-optimization";
/// Version of the optimization document (semantic versioning).
pub const SCHEMA_VERSION: &str = "1.3.0";
/// `$id` of the optimization-document schema.
pub const SCHEMA_ID: &str = "urn:mulabit:project-optimization-schema";

/// Finite-difference step of the sensitivities of plies and cores
/// [variable steps], forward (backward at the upper bound). Chosen by the
/// port: with a whole ply the secant of a thin face (buckling grows with
/// the second to third power) differs so much from the tangent that even
/// the smallest step violated the constraints and the continuous stage
/// stopped early (Legacy wing 12.2 instead of 11.1 kg); a tenth follows
/// the tangent and is far above the rounding of the decks.
pub const FINITE_DIFFERENCE_STEPS: f64 = 0.1;

/// Move limit of the first continuous iteration [variable steps]. Chosen
/// by the port: two plies are a typical correction of a hand lay-up.
pub const INITIAL_MOVE_STEPS: f64 = 2.0;
/// Largest move limit [variable steps]. Chosen by the port (the linear
/// model of ln RF is not trusted further).
pub const MAX_MOVE_STEPS: f64 = 4.0;
/// Move limit below which the continuous stage stops [variable steps].
/// Chosen by the port: finer than the rounding to whole plies matters.
pub const MIN_MOVE_STEPS: f64 = 0.05;
/// Growth of the move limit after an accepted step [-] (trust region).
pub const MOVE_GROWTH: f64 = 1.5;
/// Reduction of the move limit after a rejected step [-] (trust region).
pub const MOVE_REDUCTION: f64 = 0.5;
/// The continuous stage has converged when no variable moves more than
/// this [variable steps]. Chosen by the port: well below the rounding.
pub const CONVERGED_STEPS: f64 = 0.02;

/// A continuous design that finds no further step counts as converged up to
/// this violation [ln RF, plies, mm]; beyond it the stage is stuck. Chosen
/// by the port: 1 % of reserve factor is below the effect of one ply, the
/// rounding and the discrete search close it.
pub const CONVERGED_VIOLATION: f64 = 0.01;

/// How often the continuous stage starts again from the feasible design of
/// the discrete search after it got stuck outside the constraints [-].
/// Chosen by the port: from a feasible start it normally converges at once;
/// the second one is a reserve.
pub const MAX_RESTARTS: usize = 2;

/// Price of a constraint violation [kg per unit of ln RF, ply or mm], as
/// a multiple of the heaviest variable step of the component. Chosen by
/// the port: 1000 steps make every violation more expensive than any
/// feasible mass change, so the merit function and the elastic variables
/// of MMA restore feasibility first.
pub const PENALTY_STEPS: f64 = 1000.0;

/// Designs evaluated in parallel [-]. Each evaluation runs the buckling
/// panels on all cores again; with 4 a laptop with eight threads stays a
/// third idle. Chosen by the port (memory: one deck per thread, the
/// Starship model needs about 3 GB with 8).
pub const PARALLEL_EVALUATIONS: usize = 8;

/// Tolerance of the rounding to the grid of whole plies / core steps
/// [variable steps]: a relaxed value within this of a grid point counts as
/// that point. Absorbs the arithmetic of the continuous step only.
pub const GRID_TOLERANCE: f64 = 1e-6;

/// Violations below this value count as satisfied [ln RF, plies, mm]:
/// rounding of the linear rows only; the response constraints compare RF
/// against 1 exactly as `project run` does.
pub const VIOLATION_NOISE: f64 = 1e-9;

/// Largest number of load updates [-]. The loads depend on the lay-up
/// through the mass distribution (inertia loads of the fuselage masses),
/// the search holds those of the initial project; the repair of a design
/// that violates a constraint under its own loads changes them again, by
/// much less. Chosen by the port: the Legacy example needs one.
pub const LOAD_UPDATE_PASSES: usize = 3;

/// Evaluation limit of the repair of one component in a load update [-],
/// beyond `max_evaluations`. Chosen by the port: a step evaluates the eight
/// designs predicted best (more only if none improves) and the taper moves,
/// so the limit leaves room for some thirty steps; the largest repair seen
/// in the examples took about 150 evaluations, one of a violation of the
/// order of 1e-4 takes one step.
pub const LOAD_UPDATE_EVALUATIONS: usize = 600;

/// Coupling ratios (|B|/(|A| h), |A16|/A11) below this value count as
/// symmetric / balanced [-] (summation noise of CLT only).
pub const RULE_RATIO_NOISE: f64 = 1e-9;

/// What limits a zone.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Governing {
    /// Strength RF of a zone (one ply less: RF < 1).
    Strength,
    /// Buckling RF of a zone.
    Buckling,
    /// A stiffness target of the component.
    Stiffness,
    /// A frequency limit of the stick model.
    Frequency,
    /// A manufacturing rule.
    Manufacturing,
    /// The variable bounds and the construction (core thickness range,
    /// every face keeps a ply, web range and spacing).
    Bounds,
    /// Not optimized (fixed zone, no variables, or not in any section).
    Fixed,
}

impl Governing {
    /// German label (listing, GUI keys).
    pub fn label(self) -> &'static str {
        match self {
            Governing::Strength => "Festigkeit",
            Governing::Buckling => "Beulen",
            Governing::Stiffness => "Steifigkeit",
            Governing::Frequency => "Eigenfrequenz",
            Governing::Manufacturing => "Fertigung",
            Governing::Bounds => "Grenzen",
            Governing::Fixed => "fest",
        }
    }
}

/// Why a stage stopped.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum StopReason {
    /// Converged (continuous: steps below the tolerance, constraints held;
    /// discrete: no improving move left).
    Converged,
    /// Continuous stage: no further step although a constraint is
    /// violated; the discrete search takes over.
    Stalled,
    /// `max_iterations` reached.
    IterationLimit,
    /// `max_evaluations` reached.
    EvaluationLimit,
    /// Nothing to optimize.
    NoVariables,
}

/// Optimization of one component.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct ComponentOptimization {
    /// Owner key ("wing", "wing/aileron", "fuselage/rear", ...).
    pub component: String,
    /// Number of design variables (candidate groups included).
    pub variables: usize,
    /// Selectable design variables of the component that are active
    /// (`optimizer.inactive_variables`, `fixed_zones`, master switches;
    /// docs/OPTIMIZER.md, "Selection of the design variables").
    pub selection_active: usize,
    /// Selectable design variables of the component (hinge spars not
    /// counted).
    pub selection_total: usize,
    /// Iterations of the continuous stage.
    pub iterations: usize,
    /// Iterations of the discrete search.
    #[serde(default)]
    pub search_iterations: usize,
    /// Design evaluations (both stages, without the verification).
    pub evaluations: usize,
    /// Wall-clock time [s] spent on this component: initial evaluation,
    /// search, repair under the updated loads. The runs of the whole
    /// project before and after are only in the total `runtime_s`.
    pub runtime_s: f64,
    pub continuous_stop: StopReason,
    pub discrete_stop: StopReason,
    /// The design holds every constraint and no single step, combination or
    /// swap of steps makes it lighter. False: a stage ended at a limit (the
    /// search can go on, [`resume`]) or found no feasible design.
    #[serde(default)]
    pub converged: bool,
    /// How often the aircraft has this part: 2 for a half wing or half tail
    /// and its control surfaces, the number of fins, 1 for the fuselage.
    pub count: usize,
    /// Zone mass of the modelled part (one of `count`) [kg], initial and
    /// optimized.
    pub mass_initial_kg: f64,
    pub mass_optimized_kg: f64,
    /// Mass of the continuous optimum (lower bound of the discrete design)
    /// [kg]; null without variables.
    pub mass_continuous_kg: Option<f64>,
    /// Ply groups added by the screening (German labels).
    pub added_groups: Vec<String>,
    /// Smallest strength margin of the whole component (all shells, also
    /// those without zone) in the verification run; null = not evaluated.
    pub strength_margin_initial: Option<f64>,
    pub strength_margin_optimized: Option<f64>,
    /// Smallest margin of the owner's response constraints (section and
    /// ply strength of every zone, the shells without zone, buckling) as
    /// the optimizer evaluated its final design; equal to the smallest of
    /// these margins in the verification run (docs/OPTIMIZER.md); null:
    /// no response.
    #[serde(default)]
    pub constraint_margin_optimized: Option<f64>,
}

impl OptimizationReport {
    /// Components whose search ended at a limit, with the limits reached.
    /// [`resume`] goes on with them.
    pub fn limited_components(&self) -> Vec<(&str, Vec<String>)> {
        self.components
            .iter()
            .map(|c| (c.component.as_str(), c.limits_reached(&self.settings)))
            .filter(|(_, limits)| !limits.is_empty())
            .collect()
    }
}

impl ComponentOptimization {
    /// The limits that ended the search, as "<setting> = <value>".
    pub fn limits_reached(&self, settings: &OptimizerSettings) -> Vec<String> {
        let stops = [self.continuous_stop, self.discrete_stop];
        let mut limits = Vec::new();
        if self.continuous_stop == StopReason::IterationLimit {
            limits.push(format!("max_iterations = {}", settings.max_iterations));
        }
        if self.discrete_stop == StopReason::IterationLimit {
            let limit = settings.max_search_iterations;
            limits.push(format!("max_search_iterations = {limit}"));
        }
        if stops.contains(&StopReason::EvaluationLimit) {
            limits.push(format!("max_evaluations = {}", settings.max_evaluations));
        }
        limits
    }
}

/// A stiffness target before and after.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct StiffnessOptimization {
    pub name: String,
    pub component: String,
    /// Ratio (>= 1 fulfilled); null = not evaluated.
    pub ratio_initial: Option<f64>,
    pub ratio_optimized: Option<f64>,
    /// Margin of the optimized design (RF = ratio or MoS = ratio - 1).
    pub margin_optimized: Option<f64>,
}

/// Result of one zone.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct ZoneOptimization {
    pub component: String,
    pub zone: String,
    pub label: Option<String>,
    /// The zone had design variables.
    pub optimized: bool,
    pub stack_initial: String,
    pub stack_optimized: String,
    /// Sandwich or solid laminate (the same before and after).
    pub construction: Construction,
    /// Lay-up as text, outside to inside ("glass_fabric 0°×1 / pvc_h80
    /// 6 mm / ...").
    pub layup_initial: String,
    pub layup_optimized: String,
    /// Ply tables at the zone's reference station.
    pub plies_initial: Vec<PlyRow>,
    pub plies_optimized: Vec<PlyRow>,
    /// Total thickness at the reference station [mm].
    pub thickness_initial_mm: f64,
    pub thickness_optimized_mm: f64,
    /// Zone area of the modelled sections [m^2] (wing/tail: one half span).
    pub area_m2: f64,
    /// Zone mass [kg].
    pub mass_initial_kg: f64,
    pub mass_optimized_kg: f64,
    /// Strength margin of the zone (RF or MoS as `margin_kind`): the
    /// smaller of the section check and the per-ply check (first-ply
    /// failure); null = not evaluated (no allowables or no utilization).
    pub strength_margin_initial: Option<f64>,
    pub strength_margin_optimized: Option<f64>,
    /// Load case and station of the optimized strength margin.
    pub strength_load_case: Option<String>,
    pub strength_station_m: Option<f64>,
    /// Buckling margin (sandwich lambda/j, solid lambda; RF or MoS); null =
    /// no panel or no compression/shear.
    pub buckling_margin_initial: Option<f64>,
    pub buckling_margin_optimized: Option<f64>,
    pub buckling_load_case: Option<String>,
    pub buckling_station_m: Option<f64>,
    /// What limits the zone.
    pub governing: Governing,
    /// Per variable what stops one step less (German).
    pub governing_detail: Vec<String>,
    /// All constraints of the zone are met in the verification run.
    pub feasible: bool,
    /// Remarks (German).
    pub notes: Vec<String>,
}

/// A web position before and after.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct WebOptimization {
    pub component: String,
    /// Web number (STEG) and its shell.
    pub number: i64,
    pub shell: i64,
    /// Lay-up zone of the web shell; null: none.
    pub zone: Option<String>,
    /// Main spar (first web) or auxiliary web.
    pub main_spar: bool,
    /// Position of the upper end [% chord] (the lower end and the attached
    /// contour boundaries move by the same amount).
    pub position_initial_pct: f64,
    pub position_optimized_pct: f64,
    /// Range of the variable [% chord].
    pub lower_pct: f64,
    pub upper_pct: f64,
    /// What stops one step either way (German).
    pub governing_detail: Vec<String>,
    /// Remarks (German).
    pub notes: Vec<String>,
}

/// A tapered ply group (LIVT distribution) before and after.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct TaperOptimization {
    pub component: String,
    pub zone: String,
    /// Number of the distribution (LIVT, 1-based in the component).
    pub distribution: i64,
    pub ply: String,
    pub ply_thickness_mm: f64,
    /// Computed stations [m] (ply drops end at these stations).
    pub stations_m: Vec<f64>,
    /// Plies of the input distribution at the stations (thickness / ply
    /// thickness, may be fractional).
    pub plies_initial: Vec<f64>,
    pub plies_optimized: Vec<u32>,
    /// The proposed distribution (thickness [mm] over y, drops as ramps of
    /// `ply_drop_spacing_plies` ply thicknesses per ply ending at the
    /// stations).
    pub distribution_optimized: Vec<SpanValue>,
    /// What stops one ply less per station (German).
    pub governing_detail: Vec<String>,
}

/// A frequency limit before and after.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct FrequencyOptimization {
    /// "wing_torsion_bending_ratio" or "wing_torsion_frequency_hz".
    pub name: String,
    pub limit: f64,
    /// Value (ratio [-] or frequency [Hz]); null = not evaluated.
    pub value_initial: Option<f64>,
    pub value_optimized: Option<f64>,
    /// value / limit of the optimized design (>= 1 fulfilled).
    pub ratio_optimized: Option<f64>,
}

/// Smallest margin of a check left out of the optimization
/// (`optimizer.excluded_checks`) in one component.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct ExcludedCheck {
    pub check: MarginCheck,
    /// Owner key ("wing", "wing/aileron", ...).
    pub component: String,
    /// Lay-up zone of the smallest margin of the optimized design; null:
    /// a shell outside the zones.
    pub zone: Option<String>,
    /// Margin of the initial and of the optimized design (full runs);
    /// null: not evaluated.
    pub margin_initial: Option<f64>,
    pub margin_optimized: Option<f64>,
    pub sufficient: bool,
    pub station_m: Option<f64>,
    pub load_case: Option<String>,
}

/// A solid zone that got a core (`optimizer.core_allowed_zones`).
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct AddedCore {
    pub component: String,
    pub zone: String,
    /// Core material.
    pub core: String,
    pub thickness_mm: f64,
}

/// The optimization document (`mulabit project optimize --json`).
#[derive(Clone, Debug, Serialize, JsonSchema)]
#[schemars(title = "MULABIT project optimization")]
pub struct OptimizationReport {
    /// Always "mulabit-project-optimization".
    pub format: String,
    pub schema_version: String,
    pub project: String,
    pub file: String,
    /// Always "limit".
    pub load_basis: String,
    pub safety_factor: f64,
    /// "rf" or "mos" (all margins of this document).
    pub margin_kind: String,
    /// The settings used (defaults filled in).
    pub settings: OptimizerSettings,
    /// Zone mass of the whole aircraft [kg]: the component masses times
    /// their `count` (both halves of wing and tail).
    pub mass_initial_kg: f64,
    pub mass_optimized_kg: f64,
    /// Strength, buckling and stiffness met by the initial
    /// design (the manufacturing rules are not checked for it).
    pub feasible_initial: bool,
    /// Every constraint met by the optimized design (verification run);
    /// the checks of `excluded_checks` are no constraints.
    pub feasible: bool,
    /// Every component converged (see there).
    #[serde(default)]
    pub converged: bool,
    /// The checks left out of the optimization with their smallest margin
    /// per component; absent: every check is a constraint.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub excluded_checks: Vec<ExcludedCheck>,
    /// Solid zones of `settings.core_allowed_zones` that got a core; absent:
    /// none.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub added_cores: Vec<AddedCore>,
    /// Design evaluations of all components.
    pub evaluations: usize,
    /// Wall-clock time [s] (optimization and verification).
    pub runtime_s: f64,
    pub components: Vec<ComponentOptimization>,
    pub zones: Vec<ZoneOptimization>,
    pub stiffness_targets: Vec<StiffnessOptimization>,
    /// Frequency limits (empty when none are given).
    pub frequency_limits: Vec<FrequencyOptimization>,
    /// Web positions of the lifting surfaces (design variables).
    pub webs: Vec<WebOptimization>,
    /// Tapered ply groups (design variables).
    pub tapers: Vec<TaperOptimization>,
    /// Stacks of the optimized project that were changed or added (the
    /// proposal; `--apply` writes them with the zones' new stack names).
    pub stacks: Vec<Stack>,
    /// Remarks (German).
    pub notes: Vec<String>,
}

/// Progress of a running optimization.
#[derive(Clone, Debug)]
pub struct Progress {
    /// Component being optimized.
    pub component: String,
    /// "kontinuierlich", "diskret", "Nachrechnung".
    pub stage: &'static str,
    pub iteration: usize,
    /// Evaluations so far (all components).
    pub evaluations: usize,
    /// Current zone mass of the component [kg].
    pub mass_kg: f64,
}

/// Outcome of [`optimize`].
#[derive(Clone, Debug)]
pub struct Optimization {
    pub report: OptimizationReport,
    /// The optimized project (to be saved on request).
    pub project: Project,
    /// Full run of the optimized project (verification).
    pub verification: ProjectRun,
    /// What [`resume`] goes on from.
    state: SearchState,
}

/// The input and the component runs of an optimization.
#[derive(Clone, Debug)]
struct SearchState {
    input: Project,
    runs: Vec<OwnerRun>,
}

// ---------------------------------------------------------------------
// owners
// ---------------------------------------------------------------------

/// Where a component's results come from.
#[derive(Clone, Debug)]
enum Target {
    /// A generated deck (`ComponentDeck::name`).
    Deck(String),
    /// A control surface.
    Surface(ParentComponent, usize),
}

/// Owner key -> target and station range.
fn owner_target(
    project: &Project,
    derived: &super::derive::Derived,
    key: &str,
) -> Option<(Target, (f64, f64))> {
    let Some((parent_key, name)) = key.split_once('/') else {
        let geometry = derived.surface(ParentComponent::from_key(key)?)?;
        return Some((Target::Deck(key.into()), (0.0, geometry.half_span_m)));
    };
    if parent_key == "fuselage" {
        let segments = &project.components.fuselage.as_ref()?.segments;
        let s = segments.iter().find(|s| s.name == name)?;
        return Some((Target::Deck(s.name.clone()), (s.x_start_m, s.x_end_m)));
    }
    let parent = ParentComponent::from_key(parent_key)?;
    let surfaces = control_surfaces(project, parent_key);
    let index = surfaces.iter().position(|s| s.name == name)?;
    let s = &surfaces[index];
    Some((Target::Surface(parent, index), (s.y_start_m, s.y_end_m)))
}

// ---------------------------------------------------------------------
// result project and report
// ---------------------------------------------------------------------

fn fmt_value(value: f64) -> String {
    if (value - value.round()).abs() < 1e-9 {
        format!("{}", value.round())
    } else {
        format!("{value:.2}")
    }
}

/// Stack text "glass_fabric 0°×1 / pvc_h80 6 mm / carbon_ud 0° (LIVT 1)".
pub fn layup_text(stack: &Stack) -> String {
    stack
        .layers
        .iter()
        .map(|l| match (&l.ply, &l.core) {
            (Some(p), _) => match (l.count, l.thickness_distribution) {
                (Some(c), _) => format!("{p} {}°×{c}", l.angle_deg.unwrap_or(0.0)),
                (None, Some(d)) => format!("{p} {}° (LIVT {d})", l.angle_deg.unwrap_or(0.0)),
                _ => p.clone(),
            },
            (None, Some(c)) => format!("{c} {} mm", fmt_value(l.thickness_mm.unwrap_or(0.0))),
            _ => String::new(),
        })
        .collect::<Vec<_>>()
        .join(" / ")
}

/// A free stack name: `base`, `base_2`, ...
fn free_name(laminates: &Laminates, base: &str) -> String {
    let taken = |n: &str| laminates.stacks.iter().any(|s| s.name == n);
    if !taken(base) {
        return base.to_string();
    }
    (2..)
        .map(|k| format!("{base}_{k}"))
        .find(|n| !taken(n))
        .expect("a free name exists")
}

/// The optimized project: a zone whose stack is used only by itself (and
/// is used once) gets the new stack in place; otherwise a new stack
/// "<component>_<zone>" is added and the zone points to it. Uses that are no
/// zones (window posts, pressure bulkheads, cap flanges, the carry-through
/// floor) are not part of the search and keep the present stack; only the
/// floor follows the wing zone it is the skin of. The webs and
/// the tapered distributions go into the owner's structure.
fn optimized_project(
    project: &Project,
    owners: &[OwnerPlan],
    designs: &[Vec<f64>],
) -> (Project, Vec<Stack>, Vec<Vec<String>>) {
    let mut result = project.clone();
    let mut changed: Vec<Stack> = Vec::new();
    let mut names: Vec<Vec<String>> = Vec::new();
    let references = definition_edit::references(project);
    let uses = |name: &str, owner: &str| -> usize {
        let zones = layup::zone_owners(project)
            .iter()
            .flat_map(|o| o.zones.iter())
            .filter(|z| z.stack == name)
            .count();
        let others = references.iter().filter(|r| {
            r.kind == DefinitionKind::Stack
                && r.name == name
                && match r.place {
                    // counted above, there per derived segment
                    Place::Zone { .. } | Place::RangeZone { .. } => false,
                    // `redirect_floor` below
                    Place::CarryThroughFloor => owner != "wing",
                    _ => true,
                }
        });
        zones + others.count()
    };
    for (owner, x) in owners.iter().zip(designs) {
        let mut owner_names = Vec::new();
        for (z, zone) in owner.zones.iter().enumerate() {
            let mut stack = plan::realized_stack(owner, z, x, false, &zone.stack);
            stack.label = zone.base_stack.label.clone();
            stack.source = zone.base_stack.source.clone();
            if stack == zone.base_stack {
                owner_names.push(zone.stack.clone());
                continue;
            }
            let laminates = result.laminates.as_mut().expect("laminates present");
            if uses(&zone.stack, &owner.key) == 1 {
                if let Some(s) = laminates.stacks.iter_mut().find(|s| s.name == zone.stack) {
                    *s = stack.clone();
                }
                owner_names.push(zone.stack.clone());
                changed.push(stack);
            } else {
                let name = free_name(
                    laminates,
                    &format!("{}_{}", owner.key.replace('/', "_"), zone.name),
                );
                stack.name = name.clone();
                stack.source = None;
                stack.label = Some(format!(
                    "{} (optimiert)",
                    zone.base_stack
                        .label
                        .as_deref()
                        .unwrap_or(&zone.base_stack.name)
                ));
                laminates.stacks.push(stack.clone());
                changed.push(stack);
                if let Some(zones) = plan::owner_zones_mut(&mut result, &owner.key) {
                    if let Some(lz) = zones.iter_mut().find(|lz| lz.name == zone.name) {
                        lz.stack = name.clone();
                    }
                }
                owner_names.push(name);
            }
        }
        plan::apply_structure(owner, &mut result, x);
        if owner.key == "wing" {
            let names = owner.zones.iter().map(|z| &z.stack).zip(&owner_names);
            plan::redirect_floor(&mut result, names);
        }
        names.push(owner_names);
    }
    // a zone that has its core now needs no permission any more
    // (nor does the carry-through segment with the same zones)
    let mut cored = Vec::new();
    for c in added_cores(owners, designs) {
        let owner = owners.iter().find(|o| o.key == c.component);
        let same = owner.iter().flat_map(|o| &o.companions).map(|o| &o.key);
        cored.extend(
            same.chain([&c.component])
                .map(|k| format!("{k}/{}", c.zone)),
        );
    }
    if let Some(settings) = &mut result.optimizer {
        settings.core_allowed_zones.retain(|z| !cored.contains(z));
    }
    // derived fuselage segments follow their structure range
    let _ = super::fuselage_segments::resolve(&mut result);
    (result, changed, names)
}

/// The solid zones that have a core in the designs.
fn added_cores(owners: &[OwnerPlan], designs: &[Vec<f64>]) -> Vec<AddedCore> {
    let mut list = Vec::new();
    for (owner, x) in owners.iter().zip(designs) {
        for (z, zone) in owner.zones.iter().enumerate() {
            if zone.optional_core.is_none() {
                continue;
            }
            let stack = plan::realized_stack(owner, z, x, false, &zone.stack);
            let core = stack.layers.iter().find(|l| l.core.is_some());
            if let Some((core, thickness_mm)) =
                core.and_then(|l| Some((l.core.clone()?, l.thickness_mm?)))
            {
                list.push(AddedCore {
                    component: owner.key.clone(),
                    zone: zone.name.clone(),
                    core,
                    thickness_mm,
                });
            }
        }
    }
    list
}

/// A margin with its location.
#[derive(Clone, Debug)]
struct Margin {
    rf: f64,
    load_case: Option<String>,
    station_m: Option<f64>,
}

/// Strength margin of every zone from the sections of a component.
fn zone_strength(
    sections: &[SectionOut],
    owner: &OwnerPlan,
    safety_factor: f64,
    title: &dyn Fn(usize) -> Option<String>,
) -> Vec<Option<Margin>> {
    let mut worst: Vec<Option<(f64, Option<usize>, f64)>> = vec![None; owner.zones.len()];
    for section in sections {
        let Some(solution) = &section.solution else {
            continue;
        };
        for segment in solution.segments.iter().filter(|s| !s.connector) {
            let Some(z) = owner
                .zones
                .iter()
                .position(|z| z.shell == i64::from(segment.laminate))
            else {
                continue;
            };
            for (j, case) in segment.utilizations() {
                if worst[z].as_ref().is_none_or(|w| j > w.0) {
                    worst[z] = Some((j, case, section.position_m));
                }
            }
        }
    }
    worst
        .into_iter()
        .map(|w| {
            let (j, case, station) = w?;
            (j > 0.0).then(|| Margin {
                rf: 1.0 / (safety_factor * j),
                load_case: case.and_then(title),
                station_m: Some(station),
            })
        })
        .collect()
}

/// Buckling margin (as RF) of every zone of a report.
fn zone_buckling(
    report: &super::buckling::BucklingReport,
    owner: &OwnerPlan,
    safety_factor: f64,
) -> Vec<Option<Margin>> {
    owner
        .zones
        .iter()
        .map(|zone| {
            let own = |component: &str| {
                component == owner.key || owner.companions.iter().any(|c| c.key == component)
            };
            report
                .zones
                .iter()
                .filter(|b| own(&b.component) && b.zone == zone.name)
                .filter_map(|z| {
                    let lambda = z.load_factor?;
                    Some(Margin {
                        rf: match z.criterion {
                            super::buckling::Criterion::Ultimate => lambda / safety_factor,
                            super::buckling::Criterion::Limit => lambda,
                        },
                        load_case: z.load_case_title.clone(),
                        station_m: z.station_m,
                    })
                })
                .fold(None, |worst, m| worse(worst, Some(m)))
        })
        .collect()
}

/// Per-ply and damage-tolerance margin (as RF) of every zone of a report:
/// the owner's zones
/// and those of its carry-through decks.
fn zone_ply(
    run: &super::summary::ProjectRun,
    owner: &OwnerPlan,
    safety_factor: f64,
    considered: &Considered,
) -> Vec<Option<Margin>> {
    let own = |component: &str| {
        component == owner.key || owner.companions.iter().any(|c| c.key == component)
    };
    owner
        .zones
        .iter()
        .map(|zone| {
            let plies = run
                .ply_strength
                .zones
                .iter()
                .filter(|_| considered.has(MarginCheck::PlyStrength))
                .filter(|p| own(&p.component) && p.zone == zone.name)
                .filter_map(|p| {
                    Some(Margin {
                        rf: p.load_factor? / safety_factor,
                        load_case: p.load_case_title.clone(),
                        station_m: p.station_m,
                    })
                });
            let damage = run
                .damage_tolerance
                .iter()
                .filter(|_| considered.has(MarginCheck::DamageTolerance))
                .filter(|p| own(&p.component) && p.zone == zone.name)
                .filter_map(|p| {
                    Some(Margin {
                        rf: p.allowable_microstrain? / p.strain_microstrain?.abs(),
                        load_case: p.load_case_title.clone(),
                        station_m: p.station_m,
                    })
                });
            plies
                .chain(damage)
                .fold(None, |worst, m| worse(worst, Some(m)))
        })
        .collect()
}

/// The smaller of two margins.
fn worse(a: Option<Margin>, b: Option<Margin>) -> Option<Margin> {
    match (a, b) {
        (Some(a), Some(b)) => Some(if b.rf < a.rf { b } else { a }),
        (a, b) => a.or(b),
    }
}

/// Zone margins of a full project run.
struct RunMargins {
    /// (owner, zone) -> (strength, buckling)
    zones: HashMap<(String, String), (Option<Margin>, Option<Margin>)>,
    /// owner -> smallest strength RF of the component (all shells)
    components: HashMap<String, Option<f64>>,
    stiffness: HashMap<String, Option<f64>>,
    /// Value per frequency limit.
    frequencies: Vec<Option<f64>>,
}

fn run_margins(
    built: &Built,
    runs: &[DeckRun],
    run: &ProjectRun,
    owners: &[OwnerPlan],
    limits: &[FrequencyLimit],
    modes_options: &modes::ModesOptions,
    considered: &Considered,
) -> RunMargins {
    // the run reports the governing mode of every panel: with a mode left
    // out the panels are evaluated again without it
    let modes = considered.buckling_modes();
    let reduced = (modes != buckling::BucklingModes::ALL).then(|| {
        let runs: Vec<DeckRun> = runs
            .iter()
            .filter(|r| !built.is_not_evaluated(&deck_key(r.deck.kind, &r.deck.name)))
            .cloned()
            .collect();
        let surfaces: Vec<super::control::SurfaceResult> = built
            .surfaces
            .iter()
            .filter(|s| !built.is_not_evaluated(&surface_key(s)))
            .cloned()
            .collect();
        buckling::evaluate_parts_with(
            &built.project,
            &built.derived,
            &surfaces,
            &runs,
            buckling::PanelSolve::Full,
            modes,
        )
    });
    let buckling_report = reduced.as_ref().unwrap_or(&run.buckling);
    let j = built.project.strength.safety_factor;
    let mut zones = HashMap::new();
    let mut components = HashMap::new();
    for owner in owners {
        let (strength, component_rf) = match &owner.target {
            Target::Deck(name) => {
                let evaluated =
                    |r: &DeckRun| !built.is_not_evaluated(&deck_key(r.deck.kind, &r.deck.name));
                let runs: Vec<&DeckRun> = runs.iter().filter(|r| evaluated(r)).collect();
                if !runs.iter().any(|r| &r.deck.name == name) {
                    continue;
                }
                // the owner's deck and its carry-through decks
                let mut strength: Vec<Option<Margin>> = vec![None; owner.zones.len()];
                let mut rf: Option<f64> = None;
                let decks = std::iter::once(name).chain(owner.companions.iter().map(|c| &c.deck));
                for deck_run in decks.filter_map(|n| runs.iter().find(|r| &r.deck.name == n)) {
                    let output = &deck_run.output;
                    let title = |n: usize| summary::case_title(output, n);
                    if let Some(r) = output
                        .strength
                        .governing
                        .as_ref()
                        .and_then(|g| g.utilization)
                        .filter(|u| *u > 0.0)
                        .map(|u| 1.0 / (j * u))
                    {
                        rf = Some(rf.map_or(r, |old| old.min(r)));
                    }
                    for (slot, m) in
                        strength
                            .iter_mut()
                            .zip(zone_strength(&output.sections, owner, j, &title))
                    {
                        *slot = worse(slot.take(), m);
                    }
                }
                // the carry-through floor in its wing zone
                if let Some(floor) = &owner.floor {
                    if let Some(deck_run) = runs.iter().find(|r| r.deck.name == floor.deck) {
                        let output = &deck_run.output;
                        let m = evaluate::floor_points(&output.sections, &floor.segment_shells, j)
                            .into_iter()
                            .map(|(_, u, case, y)| Margin {
                                rf: 1.0 / u,
                                load_case: case.and_then(|n| summary::case_title(output, n)),
                                station_m: Some(y),
                            })
                            .fold(None, |worst, m| worse(worst, Some(m)));
                        strength[floor.zone] = worse(strength[floor.zone].take(), m);
                    }
                }
                (strength, rf)
            }
            Target::Surface(parent, index) => {
                let Some(surface) = built
                    .surfaces
                    .iter()
                    .find(|s| s.parent == *parent && s.index == *index)
                    .filter(|s| !built.is_not_evaluated(&surface_key(s)))
                else {
                    continue;
                };
                let sections: Vec<SectionOut> = surface
                    .sections
                    .iter()
                    .enumerate()
                    .map(|(i, s)| crate::output::json::section_output(i, s))
                    .collect();
                let title = |n: usize| {
                    n.checked_sub(1)
                        .and_then(|k| surface.cases.get(k))
                        .map(|c| c.case.title.clone())
                };
                (
                    zone_strength(&sections, owner, j, &title),
                    surface.min_reserve_factor(),
                )
            }
        };
        let section = considered.has(MarginCheck::SectionStrength);
        let component_rf = component_rf.filter(|_| section);
        let buckling = zone_buckling(buckling_report, owner, j);
        let plies = zone_ply(run, owner, j, considered);
        for (((zone, s), b), p) in owner.zones.iter().zip(strength).zip(buckling).zip(plies) {
            let s = s.filter(|_| section);
            zones.insert((owner.key.clone(), zone.name.clone()), (worse(s, p), b));
        }
        components.insert(owner.key.clone(), component_rf);
    }
    let stiffness = run
        .stiffness_targets
        .iter()
        .map(|s| (s.name.clone(), s.ratio))
        .collect();
    let frequencies = if limits.is_empty() {
        Vec::new()
    } else {
        let report = modes::evaluate(built, runs, modes_options);
        limits
            .iter()
            .map(|l| evaluate::frequency_value(&report, l))
            .collect()
    };
    RunMargins {
        zones,
        components,
        stiffness,
        frequencies,
    }
}

/// The smallest margin of every check left out, per owner, in the initial
/// and the optimized design.
fn excluded_margins(
    excluded: &[MarginCheck],
    owners: &[OwnerPlan],
    [initial, optimized]: [&FullRun; 2],
    modes_options: &modes::ModesOptions,
    setting: MarginSetting,
) -> Vec<ExcludedCheck> {
    // (zone, margin) of the smallest margin of an owner; the component
    // margin covers the shells outside the zones
    let smallest = |margins: &RunMargins, owner: &OwnerPlan| {
        let zones = owner.zones.iter().filter_map(|zone| {
            let key = (owner.key.clone(), zone.name.clone());
            let (strength, stability) = margins.zones.get(&key)?.clone();
            Some((Some(zone.name.clone()), worse(strength, stability)?))
        });
        let component = margins.components.get(&owner.key).copied().flatten();
        let shells = component.map(|rf| {
            let margin = Margin {
                rf,
                load_case: None,
                station_m: None,
            };
            (None, margin)
        });
        // the zones first: the component margin repeats theirs
        zones.chain(shells).min_by(|a, b| a.1.rf.total_cmp(&b.1.rf))
    };
    let mut out = Vec::new();
    for check in MarginCheck::ALL
        .into_iter()
        .filter(|c| excluded.contains(c))
    {
        let only = Considered::only(check);
        let [before, after] =
            [initial, optimized].map(|f| f.margins(owners, &[], modes_options, &only));
        for owner in owners {
            let first = smallest(&before, owner);
            let last = smallest(&after, owner);
            if first.is_none() && last.is_none() {
                continue;
            }
            let rf = last.as_ref().map(|(_, m)| m.rf);
            out.push(ExcludedCheck {
                check,
                component: owner.key.clone(),
                margin_initial: margin_of(first.map(|(_, m)| m.rf), setting),
                margin_optimized: margin_of(rf, setting),
                sufficient: rf.is_none_or(|r| r >= 1.0),
                station_m: last.as_ref().and_then(|(_, m)| m.station_m),
                load_case: last.as_ref().and_then(|(_, m)| m.load_case.clone()),
                zone: last.and_then(|(zone, _)| zone),
            });
        }
    }
    out
}

/// Margin value of an RF as configured.
fn margin_of(rf: Option<f64>, setting: MarginSetting) -> Option<f64> {
    rf.map(|r| match setting {
        MarginSetting::Rf => r,
        MarginSetting::Mos => r - 1.0,
    })
}

/// A full build and run of a project: the first environment and the deck
/// runs and documents of the further ones.
struct FullRun {
    built: Built,
    runs: Vec<DeckRun>,
    run: ProjectRun,
    others: Vec<(Vec<DeckRun>, ProjectRun)>,
}

impl FullRun {
    /// The zone margins as the envelope over the environments (the
    /// frequencies of the first one, as the modes of the run).
    fn margins(
        &self,
        owners: &[OwnerPlan],
        limits: &[FrequencyLimit],
        modes_options: &modes::ModesOptions,
        considered: &Considered,
    ) -> RunMargins {
        let mut all = run_margins(
            &self.built,
            &self.runs,
            &self.run,
            owners,
            limits,
            modes_options,
            considered,
        );
        let smaller = |a: Option<f64>, b: Option<f64>| match (a, b) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        };
        let builds = self.built.all_environments().skip(1);
        for (built, (runs, run)) in builds.zip(&self.others) {
            let next = run_margins(built, runs, run, owners, &[], modes_options, considered);
            for (key, (strength, buckling)) in next.zones {
                let slot = all.zones.entry(key).or_insert((None, None));
                slot.0 = worse(slot.0.take(), strength);
                slot.1 = worse(slot.1.take(), buckling);
            }
            for (key, rf) in next.components {
                let slot = all.components.entry(key).or_insert(None);
                *slot = smaller(*slot, rf);
            }
            for (key, ratio) in next.stiffness {
                let slot = all.stiffness.entry(key).or_insert(None);
                *slot = smaller(*slot, ratio);
            }
        }
        all
    }
}

/// Full build and run of a project.
fn full_run(project: &Project, source: &str) -> Result<FullRun, String> {
    let built = super::build(project, source).map_err(|e| e.to_string())?;
    let options = RunOptions {
        params: super::params(project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    let others = super::environment::run_others(&built);
    let (run, other_runs) = summary::summarize_environments(&built, &runs, &others, source);
    let others = others
        .into_iter()
        .map(|(_, runs)| runs)
        .zip(other_runs)
        .collect();
    Ok(FullRun {
        built,
        runs,
        run,
        others,
    })
}

/// The stations of the computed sections of an owner (taper stations).
fn owner_stations(evaluation: &Evaluation) -> Vec<f64> {
    evaluation.perimeters.iter().map(|(y, _)| *y).collect()
}

/// Optimize the lay-up of a project. `observer` gets the progress and
/// returns false to cancel. `source`: file name (deck headers, report).
pub fn optimize(
    project: &Project,
    source: &str,
    observer: &mut dyn FnMut(&Progress) -> bool,
) -> Result<Optimization, String> {
    search_project(project, source, None, observer)
}

/// Allow a core in further solid zones (`optimizer.core_allowed_zones`), as
/// "<component>/<zone>"; [`super::validate`] tells the wrong ones.
pub fn allow_cores(project: &mut Project, zones: &[String]) {
    if zones.is_empty() {
        return;
    }
    let settings = project.optimizer.get_or_insert_with(Default::default);
    for zone in zones {
        if !settings.core_allowed_zones.contains(zone) {
            settings.core_allowed_zones.push(zone.clone());
        }
    }
}

/// Go on with the components of `previous` that ended at a limit, from the
/// designs reached and with the full limits again; the others keep their
/// design. The project, its settings and the "before" of the report stay
/// those of the first call; evaluations and run times add up.
pub fn resume(
    previous: &Optimization,
    observer: &mut dyn FnMut(&Progress) -> bool,
) -> Result<Optimization, String> {
    let (input, source) = (&previous.state.input, &previous.report.file);
    search_project(input, source, Some(previous), observer)
}

fn search_project(
    project: &Project,
    source: &str,
    previous: Option<&Optimization>,
    observer: &mut dyn FnMut(&Progress) -> bool,
) -> Result<Optimization, String> {
    let start = Instant::now();
    let input = project;
    // derived fuselage segments from the current structure ranges
    let (resolved, errors) = super::fuselage_segments::resolved(project);
    if let Some(error) = errors.first() {
        return Err(error.to_string());
    }
    let project = resolved.as_ref();
    let settings = project.optimizer.clone().unwrap_or_default();
    let initial_full = full_run(project, source)?;
    let built = &initial_full.built;
    let Some(laminates) = project.laminates.clone() else {
        return Err("Projekt ohne laminates: nichts zu optimieren".into());
    };
    let (mut owners, working) = plan::plan(project, &built.derived, &settings);
    if owners.is_empty() {
        return Err("Projekt ohne Lagenzonen: nichts zu optimieren".into());
    }
    let options = RunOptions {
        params: super::params(project),
        ..Default::default()
    };
    let considered = Considered::without(&settings.excluded_checks);
    let limits = evaluate::frequency_limits(&settings);
    let modes_options = modes::ModesOptions {
        mass_case: settings
            .frequency_limits
            .as_ref()
            .and_then(|f| f.mass_case.clone()),
        ..Default::default()
    };
    let mut context = Context {
        base: built,
        input: working.clone(),
        working,
        options,
        source: source.to_string(),
        safety_factor: project.strength.safety_factor,
        runs: initial_full.runs.clone(),
        frequency_limits: limits.clone(),
        modes_options: modes_options.clone(),
        all_environments: false,
        considered: considered.clone(),
    };
    let catalog = selection::catalog(project);
    let mut notes: Vec<String> = Vec::new();
    let mut runs: Vec<OwnerRun> = Vec::new();
    let mut initials: Vec<Evaluation> = Vec::new();
    // wall-clock time per owner [s]
    let mut runtimes_s: Vec<f64> = Vec::new();
    let mut total_evaluations = previous.map_or(0, |p| p.report.evaluations);
    for (index, owner) in owners.iter_mut().enumerate() {
        // the plan of the same input is the same
        let earlier = previous.and_then(|p| p.state.runs.get(index));
        let owner_start = Instant::now();
        // initial evaluation (the stations, wall lengths and adjacency)
        let x0: Vec<f64> = owner.variables.iter().map(|v| v.initial).collect();
        let set = built.environments.as_ref();
        if let Some(set) = set.filter(|_| !owner.variables.is_empty()) {
            context.all_environments = true;
            owner.environment = context.evaluate(owner, &x0, false).environment;
            context.all_environments = false;
            total_evaluations += 1;
            notes.push(format!(
                "{}: Suche in der maßgebenden Umgebung „{}“, Nachrechnung und Nachbesserung in allen",
                owner.key, set.input.environments[owner.environment].name
            ));
        }
        let first = context.evaluate(owner, &x0, false);
        total_evaluations += 1;
        if let Some(reason) = &first.failed {
            notes.push(format!(
                "{}: Ausgangsentwurf nicht berechenbar ({reason})",
                owner.key
            ));
        }
        let structure = layup::zone_owners(project)
            .into_iter()
            .find(|o| o.key == owner.key)
            .map(|o| o.structure.to_vec())
            .unwrap_or_default();
        plan::plan_tapers(
            owner,
            &laminates,
            &structure,
            &settings,
            owner_stations(&first),
        );
        if owner.variables.is_empty() {
            notes.push(format!(
                "{}: keine aktiven Entwurfsvariablen; die Komponente wird nicht optimiert, nur nachgerechnet",
                owner.key
            ));
        }
        evaluate::set_masses(owner, &first.perimeters);
        plan::build_rows(owner, &laminates, &settings, &first.adjacent);
        // the initial design again with the taper stations (per-station
        // constraints of the tapered zones)
        let initial = if owner.tapers.is_empty() {
            first
        } else {
            total_evaluations += 1;
            let x0: Vec<f64> = owner.variables.iter().map(|v| v.initial).collect();
            context.evaluate(owner, &x0, false)
        };
        let mut observe = |p: &Progress| observer(p);
        let run = match earlier {
            Some(done) if !done.limited() => done.clone(),
            _ => search::optimize_owner(
                &context,
                owner,
                &initial,
                &settings,
                earlier,
                &mut observe,
                total_evaluations,
            )?,
        };
        total_evaluations += run.evaluations - earlier.map_or(0, |r| r.evaluations);
        // the next owners see this design (the carry-through floor is the
        // wing box skin; the verification run combines all designs)
        context.working = context.variant(owner, &run.x, false);
        // the frequency constraints of the next owners see this design
        if !limits.is_empty() {
            if let Target::Deck(name) = &owner.target {
                let e = context.evaluate(owner, &run.x, false);
                total_evaluations += 1;
                debug_assert!(e.runs.first().is_none_or(|r| &r.deck.name == name));
                for deck_run in e.runs {
                    if let Some(slot) = context
                        .runs
                        .iter_mut()
                        .find(|r| r.deck.name == deck_run.deck.name)
                    {
                        *slot = deck_run;
                    }
                }
            }
        }
        let mut initial = initial;
        initial.runs = Vec::new();
        initials.push(initial);
        runs.push(run);
        let before = previous.and_then(|p| p.report.components.get(index));
        runtimes_s.push(owner_start.elapsed().as_secs_f64() + before.map_or(0.0, |c| c.runtime_s));
    }
    let designs =
        |runs: &[OwnerRun]| -> Vec<Vec<f64>> { runs.iter().map(|r| r.x.clone()).collect() };
    let (mut optimized, mut stacks, mut stack_names) =
        optimized_project(project, &owners, &designs(&runs));
    if !observer(&Progress {
        component: String::new(),
        stage: "Nachrechnung",
        iteration: 0,
        evaluations: total_evaluations,
        mass_kg: runs.iter().map(|r| r.evaluation.mass_kg).sum(),
    }) {
        return Err("Optimierung abgebrochen".into());
    }
    let mut final_full = full_run(&optimized, source)?;
    // the search held the loads of the initial project; the mass
    // distribution of the optimized lay-up changes them slightly: check
    // every design under its own loads and repair it where it violates
    let mut working = context.working.clone();
    for _ in 0..LOAD_UPDATE_PASSES {
        let mut updated = context.rebased(&final_full, working, true);
        let mut changed = false;
        for ((owner, run), runtime_s) in owners.iter().zip(&mut runs).zip(&mut runtimes_s) {
            let owner_start = Instant::now();
            let mut observe = |p: &Progress| observer(p);
            if search::update_loads(&updated, owner, run, &mut observe, &mut total_evaluations)? {
                updated.working = updated.variant(owner, &run.x, false);
                changed = true;
                notes.push(format!(
                    "{}: Lasten mit der Massenverteilung des optimierten Entwurfs neu gerechnet{}, Entwurf nachgebessert",
                    owner.key,
                    if built.environments.is_some() {
                        " und alle Umgebungen geprüft"
                    } else {
                        ""
                    }
                ));
            }
            *runtime_s += owner_start.elapsed().as_secs_f64();
        }
        working = updated.working;
        if !changed {
            break;
        }
        (optimized, stacks, stack_names) = optimized_project(project, &owners, &designs(&runs));
        final_full = full_run(&optimized, source)?;
    }
    // what stops one step less, under the final loads
    let mut last = context.rebased(&final_full, working, false);
    for ((owner, run), runtime_s) in owners.iter().zip(&mut runs).zip(&mut runtimes_s) {
        let owner_start = Instant::now();
        search::explain(&mut last, owner, run, &mut total_evaluations);
        last.working = last.variant(owner, &run.x, false);
        *runtime_s += owner_start.elapsed().as_secs_f64();
    }
    // every check for the report, the considered ones for the judgement
    let margins_of = |full: &FullRun, considered: &Considered| {
        full.margins(&owners, &limits, &modes_options, considered)
    };
    let before = margins_of(&initial_full, &Considered::all());
    let after = margins_of(&final_full, &Considered::all());
    let judged = (!considered.is_all())
        .then(|| [&initial_full, &final_full].map(|f| margins_of(f, &considered)));
    let (judged_before, judged_after) = match &judged {
        Some([b, a]) => (b, a),
        None => (&before, &after),
    };
    let final_built = &final_full.built;
    let setting = project.strength.margin;
    let rf_ok = |m: &Option<Margin>| m.as_ref().is_none_or(|m| m.rf >= 1.0);
    let mut zones_out = Vec::new();
    let mut components = Vec::new();
    let mut webs_out = Vec::new();
    let mut tapers_out = Vec::new();
    let mut feasible = true;
    let mut feasible_initial = true;
    for ((((owner, run), names), initial), &runtime_s) in owners
        .iter()
        .zip(&runs)
        .zip(&stack_names)
        .zip(&initials)
        .zip(&runtimes_s)
    {
        let rows_ok = owner.row_violation(&run.x) <= VIOLATION_NOISE;
        for (z, zone) in owner.zones.iter().enumerate() {
            let key = (owner.key.clone(), zone.name.clone());
            let (s0, b0) = before.zones.get(&key).cloned().unwrap_or((None, None));
            let (s1, b1) = after.zones.get(&key).cloned().unwrap_or((None, None));
            let (judged_s0, judged_b0) = judged_before
                .zones
                .get(&key)
                .cloned()
                .unwrap_or((None, None));
            let (judged_s1, judged_b1) = judged_after
                .zones
                .get(&key)
                .cloned()
                .unwrap_or((None, None));
            let report0 = built
                .layup
                .iter()
                .find(|r| r.component == owner.key && r.zone == zone.name);
            let report1 = final_built
                .layup
                .iter()
                .find(|r| r.component == owner.key && r.zone == zone.name);
            let mut notes = zone.notes.clone();
            // the rules apply to the zones the optimizer sizes
            let sized = owner.variables.iter().any(|v| v.zone == Some(z));
            let mut rules_ok = !zone.rule_unsatisfiable;
            if let Some(r) = report1.filter(|_| sized) {
                if settings.rules.symmetric && r.abd.coupling_ratio > RULE_RATIO_NOISE {
                    rules_ok = false;
                }
                if settings.rules.balanced && r.abd.shear_extension_ratio > RULE_RATIO_NOISE {
                    rules_ok = false;
                }
            }
            let zone_rows_ok = owner
                .rows
                .iter()
                .filter(|r| r.zones.contains(&z))
                .all(|r| r.violation(&run.x) <= VIOLATION_NOISE);
            if !zone_rows_ok {
                notes.push("Mindestaufbau oder Fertigungsregel verletzt".into());
            }
            let zone_feasible = rf_ok(&judged_s1) && rf_ok(&judged_b1) && rules_ok && zone_rows_ok;
            feasible &= zone_feasible;
            feasible_initial &= rf_ok(&judged_s0) && rf_ok(&judged_b0);
            let optimized_stack =
                layup::stack(optimized.laminates.as_ref().expect("laminates"), &names[z])
                    .cloned()
                    .unwrap_or_else(|| zone.base_stack.clone());
            let (mut governing, details) = run.governing[z].clone();
            if zone.fixed || !sized {
                governing = Governing::Fixed;
            }
            // a violated response of the zone governs
            if !rf_ok(&judged_s1) {
                governing = Governing::Strength;
            } else if !rf_ok(&judged_b1) {
                governing = Governing::Buckling;
            }
            zones_out.push(ZoneOptimization {
                component: owner.key.clone(),
                zone: zone.name.clone(),
                label: zone.label.clone(),
                optimized: sized,
                stack_initial: zone.stack.clone(),
                stack_optimized: names[z].clone(),
                construction: zone.construction,
                layup_initial: layup_text(&zone.base_stack),
                layup_optimized: layup_text(&optimized_stack),
                plies_initial: report0.map(|r| r.plies.clone()).unwrap_or_default(),
                plies_optimized: report1.map(|r| r.plies.clone()).unwrap_or_default(),
                thickness_initial_mm: report0.map_or(0.0, |r| r.thickness_mm),
                thickness_optimized_mm: report1.map_or(0.0, |r| r.thickness_mm),
                area_m2: zone.area_m2,
                mass_initial_kg: initial.zone_masses_kg.get(z).copied().unwrap_or(0.0),
                mass_optimized_kg: run.evaluation.zone_masses_kg.get(z).copied().unwrap_or(0.0),
                strength_margin_initial: margin_of(s0.as_ref().map(|m| m.rf), setting),
                strength_margin_optimized: margin_of(s1.as_ref().map(|m| m.rf), setting),
                strength_load_case: s1.as_ref().and_then(|m| m.load_case.clone()),
                strength_station_m: s1.as_ref().and_then(|m| m.station_m),
                buckling_margin_initial: margin_of(b0.as_ref().map(|m| m.rf), setting),
                buckling_margin_optimized: margin_of(b1.as_ref().map(|m| m.rf), setting),
                buckling_load_case: b1.as_ref().and_then(|m| m.load_case.clone()),
                buckling_station_m: b1.as_ref().and_then(|m| m.station_m),
                governing,
                governing_detail: details,
                feasible: zone_feasible,
                notes,
            });
        }
        for (w, web) in owner.webs.iter().enumerate() {
            let value = owner
                .variables
                .iter()
                .zip(&run.x)
                .find(|(v, _)| matches!(v.kind, VariableKind::WebPosition { web: k } if k == w))
                .map_or(web.initial_pct, |(_, x)| *x);
            webs_out.push(WebOptimization {
                component: owner.key.clone(),
                number: web.number,
                shell: web.shell,
                zone: owner
                    .zones
                    .iter()
                    .find(|z| z.shell == web.shell)
                    .map(|z| z.name.clone()),
                main_spar: web.main,
                position_initial_pct: web.initial_pct,
                position_optimized_pct: value,
                lower_pct: web.lower_pct,
                upper_pct: web.upper_pct,
                governing_detail: run.web_details.get(w).cloned().unwrap_or_default(),
                notes: web.notes.clone(),
            });
        }
        for (t, taper) in owner.tapers.iter().enumerate() {
            let n = owner.stations_m.len();
            let counts = &run.x[taper.first_variable..taper.first_variable + n];
            let structure = layup::zone_owners(&optimized)
                .into_iter()
                .find(|o| o.key == owner.key)
                .map(|o| o.structure.to_vec())
                .unwrap_or_default();
            let distribution = layup::linear_distributions(&structure)
                .get(taper.distribution)
                .map(|d| d.to_vec())
                .unwrap_or_default();
            tapers_out.push(TaperOptimization {
                component: owner.key.clone(),
                zone: owner.zones[taper.zone].name.clone(),
                distribution: taper.distribution as i64 + 1,
                ply: taper.ply.clone(),
                ply_thickness_mm: taper.ply_thickness_mm,
                stations_m: owner.stations_m.clone(),
                plies_initial: taper.initial_counts.clone(),
                plies_optimized: counts.iter().map(|c| c.round().max(0.0) as u32).collect(),
                distribution_optimized: distribution,
                governing_detail: run.taper_details.get(t).cloned().unwrap_or_default(),
            });
        }
        feasible &= rows_ok;
        // every shell of the owner's decks (also those without zone, the
        // carry-through floor) holds
        let component_rf = after.components.get(&owner.key).copied().flatten();
        let judged_rf = judged_after.components.get(&owner.key).copied().flatten();
        feasible &= judged_rf.is_none_or(|r| r >= 1.0);
        feasible_initial &= judged_before
            .components
            .get(&owner.key)
            .copied()
            .flatten()
            .is_none_or(|r| r >= 1.0);
        let constraint_rf = run
            .evaluation
            .responses
            .iter()
            .filter(|r| r.id.is_margin() && r.g.is_finite())
            .map(|r| r.g.exp())
            .reduce(f64::min);
        let (selection_active, selection_total) = selection::component_counts(&catalog, &owner.key);
        components.push(ComponentOptimization {
            component: owner.key.clone(),
            variables: owner.variables.len(),
            selection_active,
            selection_total,
            iterations: run.iterations,
            search_iterations: run.search_iterations,
            evaluations: run.evaluations,
            runtime_s,
            continuous_stop: run.continuous_stop,
            discrete_stop: run.discrete_stop,
            converged: run.converged(owner),
            count: project.components.part_count(&owner.key),
            mass_initial_kg: initial.mass_kg,
            mass_optimized_kg: run.evaluation.mass_kg,
            mass_continuous_kg: run.mass_continuous_kg,
            added_groups: run
                .admitted
                .iter()
                .map(|&c| {
                    let v = &owner.variables[c];
                    let zone = v.zone.map_or("", |z| owner.zones[z].name.as_str());
                    format!("{zone}: {}", v.label)
                })
                .collect(),
            strength_margin_initial: margin_of(
                before.components.get(&owner.key).copied().flatten(),
                setting,
            ),
            strength_margin_optimized: margin_of(component_rf, setting),
            constraint_margin_optimized: margin_of(constraint_rf, setting),
        });
    }
    let excluded_checks = excluded_margins(
        &settings.excluded_checks,
        &owners,
        [&initial_full, &final_full],
        &modes_options,
        setting,
    );
    let stiffness_targets: Vec<StiffnessOptimization> = project
        .stiffness_targets
        .iter()
        .map(|t| {
            let r0 = before.stiffness.get(&t.name).copied().flatten();
            let r1 = after.stiffness.get(&t.name).copied().flatten();
            feasible &= r1.is_none_or(|r| r >= 1.0);
            feasible_initial &= r0.is_none_or(|r| r >= 1.0);
            StiffnessOptimization {
                name: t.name.clone(),
                component: t.component.clone(),
                ratio_initial: r0,
                ratio_optimized: r1,
                margin_optimized: margin_of(r1, setting),
            }
        })
        .collect();
    let frequency_limits: Vec<FrequencyOptimization> = limits
        .iter()
        .enumerate()
        .map(|(f, limit)| {
            let v0 = before.frequencies.get(f).copied().flatten();
            let v1 = after.frequencies.get(f).copied().flatten();
            let ratio = v1.map(|v| v / limit.limit);
            feasible &= ratio.is_none_or(|r| r >= 1.0);
            feasible_initial &= v0.is_none_or(|v| v >= limit.limit);
            FrequencyOptimization {
                name: limit.name.clone(),
                limit: limit.limit,
                value_initial: v0,
                value_optimized: v1,
                ratio_optimized: ratio,
            }
        })
        .collect();
    // empty mass fixed: a lighter wing or tail makes the derived fuselage
    // structure heavier; the loads are not iterated (docs/OPTIMIZER.md)
    for (owner, (run, initial)) in owners.iter().zip(runs.iter().zip(&initials)) {
        let lifting = matches!(owner.key.as_str(), "wing" | "horizontal_tail");
        let change = run.evaluation.mass_kg - initial.mass_kg;
        if lifting && change.abs() > 1e-6 {
            notes.push(format!(
                "{}: Zonenmasse je Hälfte {change:+.3} kg; bei fester Leermasse ändert die eingegebene Bauteilmasse ({:+.3} kg für beide Hälften) die abgeleitete Rumpfstruktur um {:+.3} kg; die Lasten werden nicht neu iteriert",
                owner.key,
                2.0 * change,
                -2.0 * change
            ));
        }
    }
    for c in components.iter().filter(|c| !c.converged) {
        let limits = c.limits_reached(&settings);
        notes.push(if limits.is_empty() {
            format!(
                "{}: kein zulässiger Entwurf gefunden (kein Schritt verringert die Verletzung)",
                c.component
            )
        } else {
            format!(
                "{}: nicht konvergiert, Grenze erreicht ({}); weiterrechnen oder die Grenze erhöhen",
                c.component,
                limits.join(", ")
            )
        });
    }
    if !feasible {
        notes.push(
            "Der optimierte Entwurf erfüllt nicht alle Nebenbedingungen (siehe Zonen)".into(),
        );
    }
    let report = OptimizationReport {
        format: FORMAT_NAME.into(),
        schema_version: SCHEMA_VERSION.into(),
        project: project.name.clone(),
        file: source.into(),
        load_basis: "limit".into(),
        safety_factor: project.strength.safety_factor,
        margin_kind: match setting {
            MarginSetting::Rf => "rf".into(),
            MarginSetting::Mos => "mos".into(),
        },
        settings,
        mass_initial_kg: aircraft_mass(&components, |c| c.mass_initial_kg),
        mass_optimized_kg: aircraft_mass(&components, |c| c.mass_optimized_kg),
        feasible_initial,
        feasible,
        converged: components.iter().all(|c| c.converged),
        excluded_checks,
        added_cores: added_cores(&owners, &designs(&runs)),
        evaluations: total_evaluations,
        runtime_s: start.elapsed().as_secs_f64() + previous.map_or(0.0, |p| p.report.runtime_s),
        components,
        zones: zones_out,
        stiffness_targets,
        frequency_limits,
        webs: webs_out,
        tapers: tapers_out,
        stacks,
        notes,
    };
    Ok(Optimization {
        report,
        project: optimized,
        verification: final_full.run,
        state: SearchState {
            input: input.clone(),
            runs,
        },
    })
}

/// Mass of the whole aircraft from that of every modelled part.
fn aircraft_mass(
    components: &[ComponentOptimization],
    mass: impl Fn(&ComponentOptimization) -> f64,
) -> f64 {
    components.iter().map(|c| c.count as f64 * mass(c)).sum()
}

/// JSON Schema of the optimization document.
pub fn schema() -> String {
    let value = crate::output::json::output_document_schema::<OptimizationReport>(SCHEMA_ID);
    let mut text = serde_json::to_string_pretty(&value).expect("schema serializes");
    text.push('\n');
    text
}

/// JSON text of the optimization document.
pub fn to_json(report: &OptimizationReport) -> String {
    let mut text = serde_json::to_string_pretty(report).expect("report serializes");
    text.push('\n');
    text
}

/// Semantic rules of the optimizer settings.
pub fn validate(project: &Project, errors: &mut Vec<InputError>) {
    let Some(settings) = &project.optimizer else {
        return;
    };
    let mut error = |path: &str, message: &str| {
        errors.push(InputError::new(
            format!("optimizer.{path}"),
            message.to_string(),
        ))
    };
    if settings.core_thickness_step_mm.is_nan() || settings.core_thickness_step_mm <= 0.0 {
        error("core_thickness_step_mm", "must be > 0");
    }
    if settings.core_thickness_min_mm.is_nan() || settings.core_thickness_min_mm <= 0.0 {
        error("core_thickness_min_mm", "must be > 0");
    }
    if settings.core_thickness_max_mm.is_nan()
        || settings.core_thickness_max_mm < settings.core_thickness_min_mm
    {
        error("core_thickness_max_mm", "must be >= core_thickness_min_mm");
    }
    if settings.max_plies_per_group < 1 {
        error("max_plies_per_group", "must be >= 1");
    }
    if settings.max_iterations < 1 {
        error("max_iterations", "must be >= 1");
    }
    if settings.max_search_iterations < 1 {
        error("max_search_iterations", "must be >= 1");
    }
    if settings.max_evaluations < 1 {
        error("max_evaluations", "must be >= 1");
    }
    for (key, value) in [
        ("spar_position_range_pct", settings.spar_position_range_pct),
        (
            "web_control_surface_clearance_pct",
            settings.web_control_surface_clearance_pct,
        ),
        ("min_web_spacing_pct", settings.min_web_spacing_pct),
    ] {
        if value.is_nan() || value < 0.0 {
            error(key, "must be >= 0");
        }
    }
    for (key, value) in [
        ("web_position_step_pct", settings.web_position_step_pct),
        ("ply_drop_spacing_plies", settings.ply_drop_spacing_plies),
    ] {
        if value.is_nan() || value <= 0.0 {
            error(key, "must be > 0");
        }
    }
    if settings.max_plies_dropped_per_station < 1 {
        error("max_plies_dropped_per_station", "must be >= 1");
    }
    if let Some(limits) = &settings.frequency_limits {
        for (key, value) in [
            (
                "frequency_limits.min_wing_torsion_bending_ratio",
                limits.min_wing_torsion_bending_ratio,
            ),
            (
                "frequency_limits.min_wing_torsion_frequency_hz",
                limits.min_wing_torsion_frequency_hz,
            ),
        ] {
            if value.is_some_and(|v| v.is_nan() || v <= 0.0) {
                error(key, "must be > 0");
            }
        }
        if let Some(name) = &limits.mass_case {
            if !project.mass_cases.iter().any(|c| &c.name == name) {
                error(
                    "frequency_limits.mass_case",
                    &format!("unknown mass case \"{name}\""),
                );
            }
        }
    }
    if settings.rules.max_consecutive_plies == Some(0) {
        error("rules.max_consecutive_plies", "must be >= 1");
    }
    if settings
        .rules
        .min_thickness_mm
        .is_some_and(|t| t.is_nan() || t <= 0.0)
    {
        error("rules.min_thickness_mm", "must be > 0");
    }
    let owners = layup::zone_owners(project);
    let zones = owners
        .iter()
        .flat_map(|o| o.zones.iter().map(move |z| format!("{}/{}", o.key, z.name)));
    let components = owners.iter().map(|o| o.key.clone());
    let keys: Vec<String> = zones.chain(components).collect();
    for (k, key) in settings.fixed_zones.iter().enumerate() {
        if !keys.contains(key) {
            error(
                &format!("fixed_zones[{k}]"),
                &format!("unknown zone \"{key}\" (give <component> or <component>/<zone>)"),
            );
        }
    }
    for (k, key) in settings.core_allowed_zones.iter().enumerate() {
        let mut found = owners.iter().flat_map(|o| {
            let zones = o.zones.iter().map(move |z| (o, z));
            zones.filter(|(o, z)| format!("{}/{}", o.key, z.name) == *key)
        });
        let problem = match found.next() {
            None => Some(format!(
                "unbekannte Zone \"{key}\" (Schreibweise: <Bauteil>/<Zone>)"
            )),
            Some((owner, zone)) => {
                let laminates = project.laminates.as_ref();
                let stack = laminates.and_then(|l| layup::stack(l, &zone.stack));
                let cored = stack.is_some_and(|s| s.layers.iter().any(|l| l.core.is_some()));
                if cored {
                    Some(format!(
                        "Zone \"{key}\" hat schon einen Kern; der Eintrag gilt nur für Volllaminate"
                    ))
                } else if selection::zone_fixed(settings, &owner.key, &zone.name) {
                    Some(format!(
                        "Zone \"{key}\" ist mit fixed_zones ausgenommen und kann keinen Kern bekommen"
                    ))
                } else {
                    None
                }
            }
        };
        if let Some(problem) = problem {
            error(&format!("core_allowed_zones[{k}]"), &problem);
        }
    }
    for (k, message) in selection::check(project) {
        error(&format!("inactive_variables[{k}]"), &message);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The Legacy example without fixed plies.
    pub(super) fn legacy() -> Project {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/legacy/LEGACY_PROJECT.json");
        let mut project: Project =
            super::super::from_json(&std::fs::read_to_string(path).unwrap()).unwrap();
        // every ply is a variable here
        let stacks = &mut project.laminates.as_mut().unwrap().stacks;
        for layer in stacks.iter_mut().flat_map(|s| &mut s.layers) {
            layer.fixed = false;
        }
        project
    }

    /// The context of the initial design and the planned owner `key`.
    fn with_owner(key: &str, check: impl FnOnce(Context, OwnerPlan)) {
        let mut project = legacy();
        project.optimizer = Some(OptimizerSettings::default());
        with_project(&project, key, check);
    }

    /// The same for any project.
    pub(super) fn with_project(
        project: &Project,
        key: &str,
        check: impl FnOnce(Context, OwnerPlan),
    ) {
        let settings = project.optimizer.clone().unwrap_or_default();
        let FullRun { built, runs, .. } = full_run(project, "test").unwrap();
        let (owners, working) = plan::plan(project, &built.derived, &settings);
        let owner = owners.into_iter().find(|o| o.key == key).unwrap();
        let context = Context {
            base: &built,
            input: working.clone(),
            working,
            options: RunOptions {
                params: super::super::params(project),
                ..Default::default()
            },
            source: "test".into(),
            safety_factor: project.strength.safety_factor,
            runs,
            frequency_limits: Vec::new(),
            modes_options: modes::ModesOptions::default(),
            all_environments: false,
            considered: Considered::all(),
        };
        check(context, owner);
    }

    const SPAR: &str = "vertical_tail/rudder/hinge_spar";
    const FABRIC: &str = "carbon_fabric";

    fn count_layer(ply: &str, angle_deg: f64, count: u32) -> StackLayer {
        StackLayer {
            ply: Some(ply.into()),
            angle_deg: Some(angle_deg),
            count: Some(count),
            thickness_distribution: None,
            core: None,
            thickness_mm: None,
            fixed: false,
            relaxed_count: None,
        }
    }

    /// The rudder with a solid hinge spar of `layers`, which alone is free
    /// and may get a core if `allowed`; fabric plies of `ply_mm`.
    fn rudder(layers: Vec<StackLayer>, ply_mm: f64, allowed: bool) -> Project {
        let mut project = legacy();
        project.environments.clear();
        let laminates = project.laminates.as_mut().unwrap();
        let mut thin = laminates
            .ply_materials
            .iter()
            .find(|p| p.name == FABRIC)
            .unwrap()
            .clone();
        thin.name = "thin_fabric".into();
        thin.ply_thickness_mm = ply_mm;
        laminates.ply_materials.push(thin);
        for core in &mut laminates.core_materials {
            core.adhesive_kg_per_m2 = Some(0.05);
        }
        let name = "vertical_tail_rudder_hinge_spar";
        let stack = laminates.stacks.iter_mut().find(|s| s.name == name);
        stack.unwrap().layers = layers;
        let mut settings = OptimizerSettings {
            core_thickness_min_mm: 3.0,
            core_thickness_max_mm: 12.0,
            max_added_groups_per_zone: 0,
            fixed_zones: vec!["vertical_tail/rudder/skin".into()],
            ..Default::default()
        };
        settings
            .core_allowed_zones
            .extend(allowed.then(|| SPAR.to_string()));
        project.optimizer = Some(settings);
        project
    }

    /// The planned rudder with masses and rows, as the search sees it.
    fn with_rudder(project: &Project, check: impl FnOnce(&Context, &OwnerPlan, &Evaluation)) {
        with_project(project, "vertical_tail/rudder", |context, mut owner| {
            let settings = project.optimizer.as_ref().unwrap();
            let laminates = project.laminates.as_ref().unwrap();
            let first = context.evaluate(&owner, &initial_design(&owner), false);
            evaluate::set_masses(&mut owner, &first.perimeters);
            plan::build_rows(&mut owner, laminates, settings, &first.adjacent);
            check(&context, &owner, &first);
        });
    }

    /// Search of the rudder.
    fn searched_rudder(project: &Project) -> (OwnerPlan, OwnerRun) {
        let mut result = None;
        with_rudder(project, |context, owner, first| {
            let settings = project.optimizer.as_ref().unwrap();
            let run =
                search::optimize_owner(context, owner, first, settings, None, &mut |_| true, 0)
                    .unwrap();
            assert!(run.converged(owner), "{:?}", run.discrete_stop);
            result = Some((owner.clone(), run));
        });
        result.unwrap()
    }

    /// The same: mass and stack of its hinge spar's design.
    fn sized_spar(project: &Project) -> (f64, Stack) {
        let (owner, run) = searched_rudder(project);
        let z = owner.zones.iter().position(|z| z.key == SPAR).unwrap();
        let stack = plan::realized_stack(&owner, z, &run.x, false, "spar");
        (run.evaluation.mass_kg, stack)
    }

    /// The lightest rudder that holds among all spars of up to 14 plies, solid
    /// or as a sandwich with 1 to 4 plies per face and every core material and
    /// thickness.
    fn enumerated_best(project: &Project) -> (f64, Option<f64>) {
        let mut best = (f64::INFINITY, None);
        with_rudder(project, |context, owner, first| {
            assert!(first.violation() > 1.0, "a start far from sufficient");
            let core = owner.zones.iter().find_map(|z| z.optional_core.as_ref());
            let core = core.expect("a core allowed");
            let is_ply = |v: &plan::Variable| matches!(v.kind, VariableKind::Plies { .. });
            let of_ply: Vec<usize> = (0..owner.variables.len())
                .filter(|&i| is_ply(&owner.variables[i]) && !owner.variables[i].candidate)
                .collect();
            let [outer, inner] = of_ply[..] else {
                panic!("two parts of one ply group: {of_ply:?}")
            };
            let mut designs = Vec::new();
            for plies in 1..=14 {
                let mut x = initial_design(owner);
                (x[outer], x[inner]) = (f64::from(plies), 0.0);
                designs.push(x);
            }
            for thickness_mm in 3..=8 {
                for material in 0..core.masses.len() {
                    for (a, b) in (1..=4).flat_map(|a| (1..=4).map(move |b| (a, b))) {
                        let mut x = initial_design(owner);
                        (x[outer], x[inner]) = (f64::from(a), f64::from(b));
                        x[core.thickness] = f64::from(thickness_mm);
                        x[core.material.unwrap()] = material as f64;
                        designs.push(x);
                    }
                }
            }
            for (x, e) in designs
                .iter()
                .zip(context.evaluate_many(owner, &designs, false))
            {
                if e.violation() <= VIOLATION_NOISE && e.mass_kg < best.0 {
                    let thickness = x[core.thickness];
                    best = (e.mass_kg, (thickness > 0.0).then_some(thickness));
                }
            }
        });
        best
    }

    fn core_mm(stack: &Stack) -> Option<f64> {
        let core = stack.layers.iter().find(|l| l.core.is_some());
        core.and_then(|l| l.thickness_mm)
    }

    /// A web of two plies of 0.1 mm buckles at RF 0.15. The stiffness grows with
    /// about the cube of the thickness: four plies reach 0.15 * 2^3 = 1.2, with
    /// 0.1 mm * 1.57 g/cm^3 = 0.157 kg/m^2 each 0.63 kg/m^2. The two plies with
    /// a core of 3 mm (32 kg/m^3) and its adhesive weigh 0.31 + 0.10 + 0.10 =
    /// 0.51 kg/m^2. The search finds the
    /// best of the enumeration from there, from a web that is too heavy and
    /// from the generic start. With an adhesive that weighs more than the
    /// plies it saves the web stays solid. Not switched on it gets no core
    /// from any start.
    #[test]
    fn a_switched_on_web_gets_the_enumerated_core() {
        let web = |plies: u32| vec![count_layer("thin_fabric", 45.0, plies)];
        let mut project = rudder(web(2), 0.1, true);
        let (best_kg, best_core) = enumerated_best(&project);
        assert!(best_core.is_some());
        let mut generic = project.clone();
        generic.optimizer.as_mut().unwrap().start = StartDesign::Generic;
        for start in [&project, &rudder(web(12), 0.1, true), &generic] {
            let (mass_kg, stack) = sized_spar(start);
            assert_eq!(core_mm(&stack), best_core, "{stack:?}");
            assert!((mass_kg - best_kg).abs() < 1e-9, "{mass_kg} {best_kg}");
            let ply = |l: Option<&StackLayer>| l.is_some_and(|l| l.ply.is_some());
            assert!(ply(stack.layers.first()) && ply(stack.layers.last()));
        }
        for start in [&project, &generic] {
            let mut off = start.clone();
            off.optimizer.as_mut().unwrap().core_allowed_zones.clear();
            let (mass_kg, stack) = sized_spar(&off);
            assert_eq!(core_mm(&stack), None);
            assert!(mass_kg > best_kg);
        }
        for core in &mut project.laminates.as_mut().unwrap().core_materials {
            core.adhesive_kg_per_m2 = Some(0.5);
        }
        let (solid_kg, none) = enumerated_best(&project);
        assert_eq!(none, None);
        let (mass_kg, stack) = sized_spar(&project);
        assert_eq!(core_mm(&stack), None, "{stack:?}");
        assert!((mass_kg - solid_kg).abs() < 1e-9, "{mass_kg} {solid_kg}");
    }

    /// The continuous stage starts from the better construction. The web of two
    /// plies of the test above does not hold: it gets its core before. As a
    /// solid laminate from the generic start, where a core costs 2 * 0.5 kg/m^2
    /// of adhesive or more and four plies weigh 0.63 kg/m^2, it has none, and
    /// the variables of the core that is not there rest.
    #[test]
    fn the_continuous_stage_starts_from_the_better_construction() {
        let web = vec![count_layer("thin_fabric", 45.0, 2)];
        let core_of = |project: &Project| {
            let (owner, run) = searched_rudder(project);
            let core = owner.zones.iter().find_map(|z| z.optional_core.clone());
            run.relaxed[core.unwrap().thickness]
        };
        let mut project = rudder(web, 0.1, true);
        assert!(core_of(&project) >= 3.0);
        project.optimizer.as_mut().unwrap().start = StartDesign::Generic;
        for core in &mut project.laminates.as_mut().unwrap().core_materials {
            core.adhesive_kg_per_m2 = Some(0.5);
        }
        assert_eq!(core_of(&project), 0.0);
        with_rudder(&project, |_, owner, _| {
            let active = vec![true; owner.variables.len()];
            let mut x = initial_design(owner);
            let core = owner.zones.iter().find_map(|z| z.optional_core.as_ref());
            let core = core.unwrap().thickness;
            let resting = |x: &[f64]| -> Vec<usize> {
                let moves = search::present(owner, &active, x);
                (0..x.len()).filter(|&i| !moves[i]).collect()
            };
            assert_eq!(resting(&x), [core]);
            x[core] = 3.0;
            assert!(resting(&x).is_empty());
        });
    }

    /// Where the core goes, by hand: of [fabric / 2 UD / fabric] two plies lie
    /// on each side of it, both surfaces stay fabric; a single fixed ply gets
    /// another one of its kind as inner face; three plies are symmetric with
    /// a middle ply alone, which goes with a core. Without a core the entered
    /// laminate comes back in one piece.
    #[test]
    fn a_new_core_goes_between_the_plies() {
        let fixed = |mut layer: StackLayer| {
            layer.fixed = true;
            layer
        };
        let fabric = |count| fixed(count_layer("thin_fabric", 45.0, count));
        let text = |stack: &Stack| -> Vec<String> {
            let layer = |l: &StackLayer| match (&l.ply, l.count) {
                (Some(ply), Some(count)) => format!("{ply} {count}"),
                _ => "core".to_string(),
            };
            stack.layers.iter().map(layer).collect()
        };
        let cases: [(Vec<StackLayer>, bool, &[&str]); 4] = [
            (
                vec![fabric(1), count_layer("carbon_ud", 0.0, 2), fabric(1)],
                false,
                &[
                    "thin_fabric 1",
                    "carbon_ud 1",
                    "core",
                    "carbon_ud 1",
                    "thin_fabric 1",
                ],
            ),
            (
                vec![fabric(3)],
                false,
                &["thin_fabric 2", "core", "thin_fabric 1"],
            ),
            (
                vec![fabric(1)],
                false,
                &["thin_fabric 1", "core", "thin_fabric 1"],
            ),
            (
                vec![count_layer("thin_fabric", 45.0, 3)],
                true,
                &["thin_fabric 1", "core", "thin_fabric 1"],
            ),
        ];
        for (layers, symmetric, expected) in cases {
            let mut project = rudder(layers.clone(), 0.05, true);
            project.optimizer.as_mut().unwrap().rules.symmetric = symmetric;
            with_rudder(&project, |_, owner, _| {
                let z = owner.zones.iter().position(|z| z.key == SPAR).unwrap();
                let core = owner.zones[z].optional_core.as_ref().unwrap();
                let mut x = initial_design(owner);
                let solid = plan::realized_stack(owner, z, &x, false, "spar");
                assert_eq!(solid.layers, layers);
                assert!(owner.row_violation(&x) <= VIOLATION_NOISE);
                x[core.thickness] = 5.0;
                if let Some(inner) = core.inner_face {
                    // a face without a ply is not allowed
                    assert!(owner.row_violation(&x) > 0.5);
                    x[inner] = 1.0;
                }
                if let Some(middle) = core.middle {
                    assert!(owner.row_violation(&x) > 0.5);
                    x[middle] = 0.0;
                }
                assert!(owner.row_violation(&x) <= VIOLATION_NOISE);
                let sandwich = plan::realized_stack(owner, z, &x, false, "spar");
                assert_eq!(text(&sandwich), expected);
            });
        }
    }

    /// No place for a core, by hand: a single UD ply at 30 degrees has no group
    /// of its kind that could become the inner face (groups are added at 0,
    /// +-45 and 90 degrees only). The zone is planned as one that is not listed:
    /// a remark, one laminate, and the entered design violates no row.
    #[test]
    fn a_laminate_without_an_inner_face_stays_one_laminate() {
        let project = rudder(vec![count_layer("carbon_ud", 30.0, 1)], 0.1, true);
        with_rudder(&project, |_, owner, _| {
            let zone = owner.zones.iter().find(|z| z.key == SPAR).unwrap();
            assert!(zone.optional_core.is_none());
            assert!(zone.notes.iter().any(|n| n.contains("kein Kern möglich")));
            assert_eq!(layup::faces(&zone.design_stack).len(), 1);
            assert_eq!(owner.row_violation(&initial_design(owner)), 0.0);
        });
    }

    /// The manufacturing rules with a core, by hand. `symmetric`: a single ply
    /// is its own mirror, the rule can be met, and with a core it becomes one
    /// ply on each side. `balanced`: [+45 x2 / -45 x2] is divided between the
    /// groups, which keep the same count. At most 3 equal plies in a row: 4 are
    /// one too many as a solid laminate and two groups of 2 with a core.
    #[test]
    fn the_rules_hold_with_and_without_a_new_core() {
        let planned = |layers: Vec<StackLayer>, rules: ManufacturingRules| {
            let mut project = rudder(layers, 0.1, true);
            project.optimizer.as_mut().unwrap().rules = rules;
            let mut planned = None;
            with_rudder(&project, |_, owner, _| planned = Some(owner.clone()));
            let owner = planned.unwrap();
            let z = owner.zones.iter().position(|z| z.key == SPAR).unwrap();
            assert!(!owner.zones[z].rule_unsatisfiable);
            let core = owner.zones[z].optional_core.clone().unwrap();
            (owner, z, core)
        };
        let counts =
            |stack: &Stack| -> Vec<Option<u32>> { stack.layers.iter().map(|l| l.count).collect() };

        let symmetric = ManufacturingRules {
            symmetric: true,
            ..Default::default()
        };
        let (owner, z, core) = planned(vec![count_layer("thin_fabric", 45.0, 1)], symmetric);
        let mut x = initial_design(&owner);
        assert_eq!(owner.row_violation(&x), 0.0);
        x[core.thickness] = 5.0;
        x[core.middle.unwrap()] = 0.0;
        x[core.inner_face.unwrap()] = 1.0;
        assert_eq!(owner.row_violation(&x), 0.0);
        let stack = plan::realized_stack(&owner, z, &x, false, "spar");
        assert_eq!(counts(&stack), [Some(1), None, Some(1)]);

        let balanced = ManufacturingRules {
            balanced: true,
            ..Default::default()
        };
        let ud = |angle| count_layer("carbon_ud", angle, 2);
        let (owner, z, core) = planned(vec![ud(45.0), ud(-45.0)], balanced);
        let mut x = initial_design(&owner);
        x[core.thickness] = 5.0;
        let entered = |v: &plan::Variable| {
            v.zone == Some(z) && !v.candidate && matches!(v.kind, VariableKind::Plies { .. })
        };
        let groups: Vec<usize> = (0..x.len())
            .filter(|&i| entered(&owner.variables[i]))
            .collect();
        assert_eq!(groups.len(), 1);
        x[groups[0]] = 3.0;
        let stack = plan::realized_stack(&owner, z, &x, false, "spar");
        assert_eq!(counts(&stack), [Some(3), None, Some(3)]);

        let consecutive = ManufacturingRules {
            max_consecutive_plies: Some(3),
            ..Default::default()
        };
        let (owner, _, core) = planned(vec![count_layer("thin_fabric", 45.0, 4)], consecutive);
        let mut x = initial_design(&owner);
        assert_eq!(owner.row_violation(&x), 1.0);
        x[core.thickness] = 5.0;
        assert_eq!(owner.row_violation(&x), 0.0);
    }

    /// The masses by which the move orders its designs (closed form: area times
    /// plies, core and adhesive) are those of the complete evaluation, also for
    /// tapered plies: the main web of the wing with its core taken out.
    #[test]
    fn a_new_core_is_weighed_like_in_the_evaluation() {
        const WEB: &str = "wing/spar_web";
        let mut project = legacy();
        project.environments.clear();
        let zones = &project.components.wing.layup_zones;
        let zone = zones.iter().find(|z| z.name == "spar_web").unwrap();
        let name = zone.stack.clone();
        let laminates = project.laminates.as_mut().unwrap();
        for core in &mut laminates.core_materials {
            core.adhesive_kg_per_m2 = Some(0.05);
        }
        let stack = laminates.stacks.iter_mut().find(|s| s.name == name);
        stack.unwrap().layers.retain(|l| l.core.is_none());
        project.optimizer = Some(OptimizerSettings {
            core_allowed_zones: vec![WEB.into()],
            ..Default::default()
        });
        with_project(&project, "wing", |context, mut owner| {
            let settings = project.optimizer.as_ref().unwrap();
            let laminates = project.laminates.as_ref().unwrap();
            let first = context.evaluate(&owner, &initial_design(&owner), false);
            let structure = &project.components.wing.structure;
            let stations = owner_stations(&first);
            plan::plan_tapers(&mut owner, laminates, structure, settings, stations);
            evaluate::set_masses(&mut owner, &first.perimeters);
            plan::build_rows(&mut owner, laminates, settings, &first.adjacent);
            let z = owner.zones.iter().position(|z| z.key == WEB).unwrap();
            assert!(owner.tapers.iter().any(|t| t.zone == z), "tapered plies");
            let core = owner.zones[z].optional_core.clone().unwrap();
            let x = initial_design(&owner);
            let key: Vec<i64> = (owner.variables.iter().zip(&x))
                .map(|(v, value)| search::to_grid(v, *value))
                .collect();
            let columns = search::new_cores(&owner, &core, &key, &vec![true; x.len()]);
            let column = columns.last().unwrap();
            let last = column.designs.len() - 1;
            assert!(last > 0, "plies to take");
            let designs: Vec<Vec<f64>> = [&key, &column.designs[0], &column.designs[last]]
                .map(|k| search::from_key(&owner, k))
                .to_vec();
            let e = context.evaluate_many(&owner, &designs, false);
            let of = |i: usize| e[i].mass_kg - e[0].mass_kg;
            let (all, least) = (column.masses[0], column.masses[last]);
            assert!((of(1) - all).abs() < 1e-6, "{} {all}", of(1));
            // the ramps between the stations are not in the closed form
            let plies = all - least;
            let difference = (of(1) - of(2) - plies).abs();
            assert!(difference < 0.01 * plies, "{difference} {plies}");
        });
    }

    /// Two derived fuselage segments of one structure range have the same
    /// zones. The core is allowed under either name, and applying the design
    /// takes both off the list: a listed zone with a core would be an error.
    #[test]
    fn a_core_is_allowed_by_the_name_of_the_carry_through() {
        let mut project = legacy();
        let fuselage = project.components.fuselage.as_mut().unwrap();
        let ranges = &mut fuselage.structure.as_mut().unwrap().ranges;
        ranges[0].x_end_m = ranges[1].x_end_m;
        ranges.remove(1);
        let errors = super::super::fuselage_segments::resolve(&mut project);
        assert_eq!(errors, []);
        let names = ["forward", "carry_through"].map(|s| format!("fuselage/{s}/sill_longeron"));
        for listed in [vec![names[1].clone()], names.to_vec()] {
            project.optimizer = Some(OptimizerSettings {
                core_allowed_zones: listed,
                ..Default::default()
            });
            let FullRun { built, .. } = full_run(&project, "test").unwrap();
            let settings = project.optimizer.clone().unwrap();
            let (owners, _) = plan::plan(&project, &built.derived, &settings);
            let mut designs: Vec<Vec<f64>> = owners.iter().map(initial_design).collect();
            let o = owners.iter().position(|o| o.key == "fuselage/forward");
            let o = o.unwrap();
            let zone = owners[o].zones.iter().find(|z| z.name == "sill_longeron");
            let core = zone.unwrap().optional_core.as_ref().expect("allowed");
            designs[o][core.thickness] = 5.0;
            let (applied, ..) = optimized_project(&project, &owners, &designs);
            assert_eq!(super::super::validate(&applied), []);
        }
    }

    /// A design without a core stays one on the grid (a repair after the load
    /// update brought the core back with its smallest thickness).
    #[test]
    fn a_removed_core_stays_removed_on_the_grid() {
        with_owner("vertical_tail/rudder", |_, owner| {
            let is_core = |v: &&plan::Variable| matches!(v.kind, VariableKind::Core { .. });
            let core = owner.variables.iter().find(is_core).unwrap();
            assert_eq!(search::to_grid(core, 0.0), 0);
            assert_eq!(search::to_grid(core, core.lower), 2);
        });
    }

    pub(super) fn initial_design(owner: &OwnerPlan) -> Vec<f64> {
        owner.variables.iter().map(|v| v.initial).collect()
    }

    /// A foam that carries load in its plane but has no strengths would take the
    /// wall out of the section check, and the result would not load any more: it
    /// is no choice for the core of a zone.
    #[test]
    fn core_without_strengths_is_no_option() {
        let mut project = legacy();
        let cores = &mut project.laminates.as_mut().unwrap().core_materials;
        let mut incomplete = cores[0].clone();
        incomplete.name = "incomplete".into();
        incomplete.g_in_plane_mpa = 10.0;
        incomplete.shear_strength_xz_mpa = None;
        incomplete.shear_strength_yz_mpa = None;
        incomplete.compressive_strength_mpa = None;
        incomplete.conditions.clear();
        let mut complete = cores[0].clone();
        complete.name = "complete".into();
        project.environments.clear();
        let blocked = |project: &Project| {
            let mut entries = selection::catalog(project).into_iter();
            let is_core =
                |e: &selection::SelectionEntry| e.kind == selection::SelectionKind::CoreMaterial;
            entries.find(is_core).unwrap().blocked.is_some()
        };
        project
            .laminates
            .as_mut()
            .unwrap()
            .core_materials
            .truncate(1);
        let only = project.laminates.as_ref().unwrap().core_materials[0]
            .name
            .clone();
        let stacks = &mut project.laminates.as_mut().unwrap().stacks;
        for layer in stacks.iter_mut().flat_map(|s| &mut s.layers) {
            if let Some(core) = &mut layer.core {
                *core = only.clone();
            }
        }
        let add = |project: &mut Project, core| {
            let laminates = project.laminates.as_mut().unwrap();
            laminates.core_materials.push(core);
        };
        add(&mut project, incomplete);
        assert!(super::super::validate(&project).is_empty());
        assert!(blocked(&project));
        add(&mut project, complete);
        assert!(!blocked(&project));
        let derived = super::super::build(&project, "test").unwrap().derived;
        let (owners, _) = plan::plan(&project, &derived, &OptimizerSettings::default());
        let mut variables = owners.iter().flat_map(|o| &o.variables);
        let options = variables.find_map(|v| match &v.kind {
            VariableKind::CoreMaterial { options } => Some(options.clone()),
            _ => None,
        });
        let mut options = options.unwrap();
        options.sort();
        let mut expected = vec!["complete".to_string(), only];
        expected.sort();
        assert_eq!(options, expected);
    }

    /// The walls from the project run give the mass the optimizer starts
    /// from, both halves counted; a thicker core changes it by its volume.
    #[test]
    fn mass_from_the_zone_walls_is_the_initial_mass() {
        let project = legacy();
        let FullRun { built, runs, .. } = full_run(&project, "test").unwrap();
        let walls = zone_walls::zone_walls(&built, &runs);
        for (key, count) in [("wing", 2), ("wing/flap", 2), ("fuselage/forward", 1)] {
            let walls = walls.iter().find(|w| w.is_of(key)).unwrap();
            let mass = walls.mass(&project);
            assert_eq!(mass.count, count, "{key}");
            assert!((mass.total_kg() - count as f64 * mass.part_kg()).abs() < 1e-12);
            with_owner(key, |context, owner| {
                let e = context.evaluate(&owner, &initial_design(&owner), false);
                let difference = mass.part_kg() / e.mass_kg - 1.0;
                assert!(difference.abs() < 1e-9, "{key}: {difference}");
            });
        }

        let of_wing = walls.iter().find(|w| w.is_of("wing")).unwrap();
        let mut thicker = project.clone();
        let stack = project.components.wing.layup_zones[0].stack.clone();
        let laminates = thicker.laminates.as_mut().unwrap();
        let stack = laminates.stacks.iter_mut().find(|s| s.name == stack);
        let core = stack.unwrap().layers.iter_mut();
        let core = core.into_iter().find(|l| l.core.is_some()).unwrap();
        *core.thickness_mm.as_mut().unwrap() += 1.0;
        let name = core.core.clone().unwrap();
        let material = laminates.core_materials.iter().find(|m| m.name == name);
        let density = material.unwrap().density_kg_per_m3;
        let (before, after) = (of_wing.mass(&project), of_wing.mass(&thicker));
        let added = after.total_kg() - before.total_kg();
        let zones = after.zones.iter().zip(&before.zones);
        let changed = zones.filter(|(a, b)| a.mass_kg != b.mass_kg);
        let area: f64 = changed.map(|(a, _)| a.area_m2).sum();
        let expected = 2.0 * area * 0.001 * density;
        assert!((added / expected - 1.0).abs() < 1e-9, "{added} {expected}");
    }

    /// The run of an owner that ended at the design `x`.
    fn sized(owner: &OwnerPlan, x: &[f64], evaluation: Evaluation) -> OwnerRun {
        OwnerRun {
            relaxed: x.to_vec(),
            move_steps: INITIAL_MOVE_STEPS,
            state: Default::default(),
            iterations: 0,
            search_iterations: 0,
            evaluations: 0,
            continuous_stop: StopReason::Converged,
            discrete_stop: StopReason::Converged,
            mass_continuous_kg: None,
            evaluation,
            governing: Vec::new(),
            web_details: Vec::new(),
            taper_details: Vec::new(),
            admitted: Vec::new(),
            movable: owner
                .variables
                .iter()
                .map(|v| v.kind.continuous() && v.upper > v.lower)
                .collect(),
            x: x.to_vec(),
            sensitivity: None,
        }
    }

    /// A step that holds in the environment of the search and violates in
    /// another one is reported with what stops it, not as permitted.
    #[test]
    fn governing_constraint_of_another_environment_is_named() {
        // the loads of the example decide which surface has such a step
        let checked = std::cell::Cell::new(false);
        let check = |mut context: Context, mut owner: OwnerPlan| {
            assert!(context.base.environments.is_some());
            let holds = |context: &Context, owner: &OwnerPlan, x: &[f64]| {
                context.evaluate(owner, x, false).violation() <= VIOLATION_NOISE
            };
            // the dry environment plays the one of the search
            owner.environment = 0;
            let x0 = initial_design(&owner);
            context.all_environments = true;
            assert!(holds(&context, &owner, &x0));
            // thin the surface step by step as long as it holds everywhere,
            // until a step holds in the dry environment only
            let mut x = x0.clone();
            let mut step = None;
            let mut moved = true;
            while moved && step.is_none() {
                moved = false;
                for (i, v) in owner.variables.iter().enumerate() {
                    if !v.kind.continuous() || x[i] - v.step < v.lower {
                        continue;
                    }
                    let mut less = x.clone();
                    less[i] -= v.step;
                    context.all_environments = true;
                    if holds(&context, &owner, &less) {
                        x = less;
                        moved = true;
                        continue;
                    }
                    context.all_environments = false;
                    if holds(&context, &owner, &less) {
                        step = Some((i, x.clone()));
                        break;
                    }
                }
            }
            context.all_environments = false;
            let Some((i, x)) = step else {
                return;
            };
            let evaluation = context.evaluate(&owner, &x, false);
            let mut run = sized(&owner, &x, evaluation);
            search::explain(&mut context, &owner, &mut run, &mut 0);
            let label = &owner.variables[i].label;
            let detail = run
                .governing
                .iter()
                .flat_map(|(_, details)| details)
                .find(|d| d.starts_with(label.as_str()))
                .unwrap();
            assert!(!detail.contains("zulässig"), "{detail}");
            // sized so by a search in the dry environment, the load update
            // repairs it until it holds in all of them
            let mut less = x.clone();
            less[i] -= owner.variables[i].step;
            context.all_environments = false;
            let evaluation = context.evaluate(&owner, &less, false);
            assert!(evaluation.violation() <= VIOLATION_NOISE);
            let mut run = sized(&owner, &less, evaluation);
            context.all_environments = true;
            assert!(!holds(&context, &owner, &less));
            let mut go = |_: &Progress| true;
            assert!(search::update_loads(&context, &owner, &mut run, &mut go, &mut 0).unwrap());
            assert!(holds(&context, &owner, &run.x));
            checked.set(true);
        };
        for key in [
            "wing/flap",
            "wing/aileron",
            "horizontal_tail/elevator",
            "vertical_tail/rudder",
            "vertical_tail",
            "horizontal_tail",
        ] {
            if !checked.get() {
                with_owner(key, check);
            }
        }
        assert!(
            checked.get(),
            "a step that only the other environment stops"
        );
    }

    /// A search that goes on after its discrete stage reached a limit keeps
    /// the sensitivities that order the neighbours.
    #[test]
    fn continued_search_keeps_its_sensitivities() {
        let mut project = legacy();
        let owners: Vec<String> = layup::zone_owners(&project)
            .into_iter()
            .map(|o| o.key)
            .collect();
        project.optimizer = Some(OptimizerSettings {
            fixed_zones: owners.into_iter().filter(|k| k != "wing/flap").collect(),
            max_search_iterations: 1,
            ..Default::default()
        });
        let first = optimize(&project, "test", &mut |_| true).unwrap();
        let index = first
            .report
            .components
            .iter()
            .position(|c| c.component == "wing/flap")
            .unwrap();
        let run = &first.state.runs[index];
        assert_eq!(run.discrete_stop, StopReason::IterationLimit);
        assert!(matches!(
            run.continuous_stop,
            StopReason::Converged | StopReason::Stalled
        ));
        assert!(run.sensitivity.is_some());
        let next = resume(&first, &mut |_| true).unwrap();
        assert!(next.state.runs[index].sensitivity.is_some());
    }

    /// A carry-through floor named in the input follows the design of its
    /// wing zone like the derived one, in the search and in the result.
    #[test]
    fn named_floor_stack_follows_the_wing_zone() {
        let mut project = legacy();
        let name = super::super::carry_through::floor_stack(&project.components.wing).unwrap();
        let carry_through = &mut project.components.wing.carry_through;
        carry_through.get_or_insert_default().floor_stack = Some(name);
        let FullRun { built, .. } = full_run(&project, "test").unwrap();
        let (owners, working) = plan::plan(
            &built.project,
            &built.derived,
            &OptimizerSettings::default(),
        );
        let wing = owners.iter().find(|o| o.key == "wing").unwrap();
        let zone = &wing.zones[wing.floor.as_ref().expect("the floor is linked").zone];
        let floor_of = |p: &Project| p.components.wing.carry_through.clone().unwrap().floor_stack;
        assert_eq!(floor_of(&working).as_ref(), Some(&zone.working_stack));

        let designs: Vec<Vec<f64>> = owners
            .iter()
            .map(|o| o.variables.iter().map(|v| v.initial + v.step).collect())
            .collect();
        let (result, _, names) = optimized_project(&project, &owners, &designs);
        let w = owners.iter().position(|o| o.key == "wing").unwrap();
        let z = wing.floor.as_ref().unwrap().zone;
        assert_eq!(floor_of(&result).as_ref(), Some(&names[w][z]));
    }

    /// The optimized project if every variable of every owner moves by one
    /// step, with the planned owners and the new stack names.
    fn moved(project: &Project) -> (Project, Vec<OwnerPlan>, Vec<Vec<String>>) {
        let built = super::super::build(project, "test").unwrap();
        let settings = OptimizerSettings::default();
        let (owners, _) = plan::plan(project, &built.derived, &settings);
        let up = |v: &plan::Variable| v.initial + v.step;
        let designs: Vec<Vec<f64>> = owners
            .iter()
            .map(|o| o.variables.iter().map(up).collect())
            .collect();
        let (result, _, names) = optimized_project(project, &owners, &designs);
        (result, owners, names)
    }

    /// A stack that something beside the zone uses keeps its lay-up; the zone
    /// gets a stack of its own.
    #[test]
    fn uses_beside_the_zones_keep_their_layup() {
        let mut plain = legacy();
        // a stack of its own for a zone of the wing and of the fin
        for (component, zone) in [("wing", 0), ("vertical_tail", 0)] {
            let zones = plan::owner_zones_mut(&mut plain, component).unwrap();
            let shared = zones[zone].stack.clone();
            let own = definition_edit::copy(&mut plain, DefinitionKind::Stack, &shared).unwrap();
            plan::owner_zones_mut(&mut plain, component).unwrap()[zone].stack = own;
        }
        let stack_of = |project: &Project, key: &str| {
            let owners = layup::zone_owners(project);
            let owner = owners.iter().find(|o| o.key == key).unwrap();
            owner.zones[0].stack.clone()
        };
        let layers = |project: &Project, name: &str| {
            let laminates = project.laminates.as_ref().unwrap();
            layup::stack(laminates, name).unwrap().layers.clone()
        };
        let (result, ..) = moved(&plain);
        for key in ["wing", "vertical_tail"] {
            let name = stack_of(&plain, key);
            assert_eq!(stack_of(&result, key), name);
            assert_ne!(layers(&result, &name), layers(&plain, &name));
        }

        let cutouts = &plain.components.fuselage.as_ref().unwrap().cutouts;
        let cutout = cutouts.iter().position(|c| {
            let sill = c.sill_longeron.as_ref();
            sill.is_some_and(|s| s.profile.is_some())
        });
        let flange = Place::CapFlange {
            cutout: cutout.unwrap(),
        };
        for (key, place) in [
            ("wing", Place::WindowPosts),
            ("wing", flange),
            ("vertical_tail", Place::CarryThroughFloor),
        ] {
            let name = stack_of(&plain, key);
            let mut project = plain.clone();
            assert!(
                definition_edit::assign(&mut project, &place, Some(&name)),
                "{place:?}"
            );
            let (result, ..) = moved(&project);
            let used = definition_edit::current(&result, &place);
            assert_eq!(used.as_ref(), Some(&name), "{place:?}");
            assert_eq!(layers(&result, &name), layers(&plain, &name), "{place:?}");
            let own = stack_of(&result, key);
            assert_ne!(own, name, "{place:?}");
            assert_ne!(layers(&result, &own), layers(&plain, &name), "{place:?}");
        }
    }

    /// The stack names of the optimized examples depend on the zones alone:
    /// none of them shares a stack of a zone with anything else.
    #[test]
    fn optimized_examples_keep_their_stack_names() {
        for file in [
            "legacy/LEGACY_PROJECT.json",
            "varieze/VARIEZE_PROJECT.json",
            "vtail4/VTAIL4_PROJECT.json",
            "starship/STARSHIP_PROJECT.json",
            "starship/STARSHIP_OPTIMIZED_PROJECT.json",
        ] {
            let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../examples")
                .join(file);
            let text = std::fs::read_to_string(path).unwrap();
            let project = super::super::from_json(&text).unwrap();
            // with derived segments, as the optimizer gets it
            let built = super::super::build(&project, "test").unwrap();
            let project = built.input_project();
            let (_, owners, names) = moved(project);
            let all = layup::zone_owners(project);
            for (owner, names) in owners.iter().zip(&names) {
                for (zone, name) in owner.zones.iter().zip(names) {
                    let zones = all.iter().flat_map(|o| o.zones);
                    let count = zones.filter(|z| z.stack == zone.stack).count();
                    if count == 1 {
                        assert_eq!(name, &zone.stack, "{file} {}", owner.key);
                    }
                }
            }
        }
    }

    /// A design is applied to the input structure, also when the working
    /// project already holds a (web-moving) design of the owner.
    #[test]
    fn variant_does_not_depend_on_the_working_design_of_the_owner() {
        with_owner("wing", |mut context, owner| {
            let x0 = initial_design(&owner);
            let mut moved = x0.clone();
            let web = owner
                .variables
                .iter()
                .position(|v| matches!(v.kind, VariableKind::WebPosition { .. }))
                .expect("a free web position");
            moved[web] += 4.0 * owner.variables[web].step;
            let json = super::super::to_json;
            let input = json(&context.variant(&owner, &x0, false));
            let first = context.variant(&owner, &moved, false);
            assert_ne!(json(&first), input);
            context.working = first.clone();
            assert_eq!(json(&context.variant(&owner, &moved, false)), json(&first));
            assert_eq!(json(&context.variant(&owner, &x0, false)), input);
        });
    }

    /// The decks of an evaluation (its own, the carry-through) are those of the
    /// complete build with the axis from all load cases, card by card.
    #[test]
    fn the_needed_decks_are_those_of_the_complete_build() {
        for key in [
            "wing",
            "horizontal_tail",
            "vertical_tail",
            "fuselage/forward",
        ] {
            with_owner(key, |mut context, owner| {
                // the panels do not matter here
                context.considered = Considered::only(MarginCheck::SectionStrength);
                let mut x = initial_design(&owner);
                for (x, v) in x.iter_mut().zip(&owner.variables) {
                    if v.kind.continuous() && !v.candidate && *x + v.step <= v.upper {
                        *x += v.step;
                    }
                }
                let Target::Deck(name) = &owner.target else {
                    panic!("a deck")
                };
                let project = context.variant(&owner, &x, false);
                let base = context.base;
                let all = |derived: &super::super::derive::Derived| {
                    super::super::build::build_decks(&project, derived, &base.loads, "test")
                        .unwrap()
                };
                let own = |decks: &[super::super::build::ComponentDeck]| {
                    let deck = decks.iter().find(|d| &d.name == name).unwrap();
                    summary::run_deck(deck, &context.options)
                };
                let start = all(&base.derived);
                let followed = super::super::shear_center::follow(&base.derived, &own(&start));
                assert_eq!(followed.is_some(), !key.starts_with("fuselage"), "{key}");
                let complete = followed.as_ref().map_or(start, all);
                let evaluation = context.evaluate(&owner, &x, false);
                assert_eq!(evaluation.failed, None);
                assert_eq!(evaluation.runs.len(), 1 + owner.companions.len());
                for run in &evaluation.runs {
                    let deck = complete.iter().find(|d| d.name == run.deck.name).unwrap();
                    assert!(run.deck.document == deck.document, "{key}: {}", deck.name);
                }
            });
        }
    }

    /// The panel record of the continuous stage is there for the admission.
    #[test]
    fn the_continuous_stage_keeps_the_panel_record() {
        with_owner("wing/flap", |context, mut owner| {
            let x0 = initial_design(&owner);
            let first = context.evaluate(&owner, &x0, false);
            evaluate::set_masses(&mut owner, &first.perimeters);
            let active: Vec<bool> = owner
                .variables
                .iter()
                .map(|v| v.kind.continuous() && !v.candidate && v.upper > v.lower)
                .collect();
            let settings = OptimizerSettings {
                max_iterations: 2,
                ..Default::default()
            };
            let run = search::continuous_stage(
                &context,
                &owner,
                &x0,
                &first,
                &settings,
                &active,
                0,
                INITIAL_MOVE_STEPS,
                None,
                &mut 0,
                &mut |_| true,
                0,
            )
            .unwrap();
            let report = run.evaluation.buckling.expect("the panel record");
            assert!(!report.linearizations.is_empty());
        });
    }

    /// What stops one step less is the same with the panels that cannot decide
    /// predicted as with all panels solved, reserve factors included.
    #[test]
    fn governing_constraints_name_solved_panels_only() {
        for key in ["horizontal_tail", "wing/flap"] {
            with_owner(key, |context, owner| {
                let x = initial_design(&owner);
                let key: Vec<i64> = owner
                    .variables
                    .iter()
                    .zip(&x)
                    .map(|(v, x)| search::to_grid(v, *x))
                    .collect();
                let x = search::from_key(&owner, &key);
                let movable: Vec<bool> =
                    owner.variables.iter().map(|v| v.upper > v.lower).collect();
                let [solved, predicted] =
                    [buckling::PanelSolve::Full, buckling::PanelSolve::Record].map(|solve| {
                        let evaluation = context.evaluate_with(&owner, &x, false, solve);
                        let mut discrete = search::Discrete {
                            context: &context,
                            owner: &owner,
                            cache: HashMap::from([(key.clone(), evaluation)]),
                            evaluations: 0,
                            limit: usize::MAX,
                            iterations: 0,
                            max_iterations: 0,
                            confirm_all: false,
                            hint: std::sync::atomic::AtomicUsize::new(0),
                            base: None,
                            gradient: None,
                        };
                        search::governing(&mut discrete, &key, &movable)
                    });
                assert_eq!(solved, predicted);
                let named = |(_, details): &(Governing, Vec<String>)| {
                    details.iter().any(|d| d.contains("Beulen"))
                };
                assert!(solved.0.iter().any(named), "{:?}", solved.0);
            });
        }
    }

    /// The design a search ends with has the margins of its complete solution,
    /// not predicted ones, and holds: a tail or canard of every example.
    #[test]
    fn the_final_design_is_solved_completely() {
        for (example, key) in [
            ("legacy/LEGACY_PROJECT", "horizontal_tail"),
            ("varieze/VARIEZE_PROJECT", "horizontal_tail"),
            ("vtail4/VTAIL4_PROJECT", "horizontal_tail"),
            ("starship/STARSHIP_PROJECT", "horizontal_tail"),
        ] {
            let path = format!(
                "{}/../../examples/{example}.json",
                env!("CARGO_MANIFEST_DIR")
            );
            let text = std::fs::read_to_string(path).unwrap();
            let mut project = super::super::from_json(&text).unwrap();
            // a few steps from a heavier design are enough
            let settings = OptimizerSettings {
                max_iterations: 3,
                max_search_iterations: 3,
                ..project.optimizer.take().unwrap_or_default()
            };
            project.optimizer = Some(settings.clone());
            with_project(&project, key, |context, mut owner| {
                for v in &mut owner.variables {
                    let heavier = v.initial + 2.0 * v.step;
                    let sizes = matches!(
                        v.kind,
                        VariableKind::Plies { .. } | VariableKind::Core { .. }
                    );
                    if sizes && !v.candidate && heavier <= v.upper {
                        v.initial = heavier;
                    }
                }
                let x0 = initial_design(&owner);
                let first = context.evaluate(&owner, &x0, false);
                evaluate::set_masses(&mut owner, &first.perimeters);
                let mut go = |_: &Progress| true;
                let run =
                    search::optimize_owner(&context, &owner, &first, &settings, None, &mut go, 0)
                        .unwrap();
                let solved = context.evaluate(&owner, &run.x, false);
                assert_ne!(run.x, x0);
                assert!(!run.evaluation.partial);
                assert_eq!(run.evaluation.constraints(), solved.constraints());
                assert_eq!(run.evaluation.mass_kg, solved.mass_kg);
                eprintln!(
                    "{example}: {:.3} -> {:.3} kg, violation {:.1e} -> {:.1e}",
                    first.mass_kg,
                    solved.mass_kg,
                    first.violation(),
                    solved.violation()
                );
                assert!(solved.violation() <= first.violation().max(VIOLATION_NOISE));
            });
        }
    }

    /// Screening tells holding designs from violated ones exactly as the
    /// complete evaluation does, wherever it starts looking and with or without
    /// a recorded design to predict from, and leaves the holding ones complete.
    #[test]
    fn screening_agrees_with_the_complete_evaluation() {
        for key in ["fuselage/forward", "wing/flap"] {
            with_owner(key, |context, owner| {
                let x0 = initial_design(&owner);
                let designs: Vec<Vec<f64>> = (0..x0.len())
                    .flat_map(|i| [-1.0, 1.0].map(|d| (i, d)))
                    .map(|(i, d)| {
                        let mut x = x0.clone();
                        x[i] += d * owner.variables[i].step;
                        x
                    })
                    .filter(|x| {
                        let mut pairs = x.iter().zip(&owner.variables);
                        pairs.all(|(x, v)| *x >= v.lower && *x <= v.upper)
                    })
                    .collect();
                let complete = context.evaluate_many(&owner, &designs, false);
                let holds = |e: &Evaluation| e.violation() <= VIOLATION_NOISE;
                assert!(complete.iter().any(holds) && !complete.iter().all(holds));
                let solve = buckling::PanelSolve::Record;
                let recorded = context.evaluate_with(&owner, &x0, false, solve);
                let base = recorded.buckling.as_deref();
                assert!(base.is_some());
                for (start, base) in [(0, None), (3, None), (0, base)] {
                    let hint = std::sync::atomic::AtomicUsize::new(start);
                    let screened = context.screen_many(&owner, &designs, &hint, base);
                    for (a, b) in complete.iter().zip(&screened) {
                        assert_eq!(holds(a), holds(b), "{key}");
                        assert_eq!(a.mass_kg, b.mass_kg);
                        assert_eq!(b.partial, !holds(b));
                        if !b.partial {
                            assert_eq!(a.constraints(), b.constraints());
                        }
                    }
                }
            });
        }
    }

    /// A design that was feasible when it was sized and violates a
    /// constraint under the loads of the context is repaired; the repaired
    /// design is left alone by the next pass.
    #[test]
    fn load_update_repairs_a_violated_design_once() {
        with_owner("wing/flap", |context, mut owner| {
            let x0 = initial_design(&owner);
            let first = context.evaluate(&owner, &x0, false);
            assert!(first.violation() <= VIOLATION_NOISE);
            evaluate::set_masses(&mut owner, &first.perimeters);
            // one step less of the first variable that this violates
            let (x, violated) = (0..x0.len())
                .filter(|&i| x0[i] >= owner.variables[i].step)
                .map(|i| {
                    let mut x = x0.clone();
                    x[i] -= owner.variables[i].step;
                    let e = context.evaluate(&owner, &x, false);
                    (x, e)
                })
                .find(|(_, e)| e.failed.is_none() && e.violation() > VIOLATION_NOISE)
                .expect("a design with a violated constraint");
            assert!(violated.violation().is_finite());
            // the margins under the old loads
            let mut run = sized(&owner, &x, first);
            let mut total = 0;
            let mut go = |_: &Progress| true;
            let changed =
                search::update_loads(&context, &owner, &mut run, &mut go, &mut total).unwrap();
            assert!(changed);
            assert_ne!(run.x, x);
            let repaired = context.evaluate(&owner, &run.x, false);
            assert!(repaired.violation() <= VIOLATION_NOISE);
            assert_eq!(repaired.mass_kg, run.evaluation.mass_kg);
            assert_eq!(run.evaluations, total);
            let kept = run.x.clone();
            assert!(
                !search::update_loads(&context, &owner, &mut run, &mut go, &mut total).unwrap()
            );
            assert_eq!(run.x, kept);
        });
    }
}
