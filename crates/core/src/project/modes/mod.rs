//! Stick model of the aircraft and its normal modes (ROADMAP step 7,
//! docs/MODES.md): beams along the elastic axes of wing, horizontal tail,
//! vertical tail and fuselage with the stiffness of the computed cross sections and the
//! mass distribution of a mass case, point masses (concentrated masses,
//! control surfaces, mass balances), rigid junctions; free-free, full or
//! half model. Frequencies, mode shapes, generalized masses, a
//! classification of every elastic mode and the wing torsion/bending
//! frequency ratio as a simple flutter indicator.
//!
//! `stick` builds the model, `classify` names the modes; this module
//! holds the options, the report types and the evaluation.

mod classify;
mod stick;

pub use classify::*;
pub use stick::*;
pub(super) use stick::{grid, section_stiffness};

use super::regulation::cs23_controls::SurfaceKindCode;
use super::summary::DeckRun;
use super::{model::*, Built};
use crate::modal::{BeamSection, MassFormulation, Model, DOFS_PER_NODE};
use schemars::JsonSchema;
use serde::Serialize;

/// A root below this frequency is a rigid-body mode [Hz]: the elastic
/// modes of an aircraft start above 1 Hz, the rigid-body roots of the
/// shifted dense solver come out below 1e-3 Hz. Chosen for MULABIT; it
/// only labels the modes, nothing is dropped.
pub const RIGID_BODY_FREQUENCY_HZ: f64 = 0.1;

/// Elastic modes reported by default.
pub const DEFAULT_ELASTIC_MODES: usize = 10;

/// Elastic modes searched for the first wing bending and torsion of each
/// symmetry (the torsion/bending frequency ratio) [-]: the ratio must not
/// depend on how many modes are reported — in the Legacy example the first
/// antisymmetric wing torsion is the 11th elastic mode. 40 elastic modes
/// reach well beyond the first wing torsion of a light aircraft; the dense
/// solver costs the same. Chosen for MULABIT; only the ratio and its mode
/// pair use the additional modes, they are not reported.
pub const RATIO_SEARCH_ELASTIC_MODES: usize = 40;

/// Position tolerance of the mirror pairs (symmetry classification) and of
/// the plane-of-symmetry nodes [m]. Chosen: far below the element length,
/// far above the rounding of the generated coordinates.
const MIRROR_TOLERANCE_M: f64 = 1e-6;

/// Full or half model.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum HalfModel {
    /// Both halves (6 rigid-body modes).
    #[default]
    Full,
    /// Right half, symmetric boundary conditions on the plane y = 0
    /// (u_y = theta_x = theta_z = 0; 3 rigid-body modes).
    Symmetric,
    /// Right half, antisymmetric boundary conditions on y = 0
    /// (u_x = u_z = theta_y = 0; 3 rigid-body modes).
    Antisymmetric,
}

/// Options of the normal-mode analysis.
#[derive(Clone, Debug, PartialEq)]
pub struct ModesOptions {
    /// Elastic modes to report (after the rigid-body modes).
    pub elastic_modes: usize,
    /// Mass case by name; None: the first.
    pub mass_case: Option<String>,
    pub half: HalfModel,
    pub mass_formulation: MassFormulation,
    /// Control-surface model; None: the project setting
    /// (`modes.control_surfaces`, default hinged).
    pub control_surfaces: Option<ControlSurfaceModel>,
    /// Nodes of the parent beams at the supports and actuators also with
    /// rigid control surfaces (motion of the supports with the parent,
    /// `control/parent.rs`).
    pub nodes_at_supports: bool,
}

impl Default for ModesOptions {
    fn default() -> Self {
        ModesOptions {
            elastic_modes: DEFAULT_ELASTIC_MODES,
            mass_case: None,
            half: HalfModel::Full,
            mass_formulation: MassFormulation::Consistent,
            control_surfaces: None,
            nodes_at_supports: false,
        }
    }
}

/// Component of a node of the stick model.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum StickComponent {
    Wing,
    /// The horizontal surface: aft tail, canard or V-tail (both panels),
    /// see `ModesReport::horizontal_surface_role`.
    HorizontalTail,
    Fuselage,
    VerticalTail,
    /// Hinged control surfaces (beams of their own on the hinge line).
    Aileron,
    Flap,
    /// Elevator, V-tail: ruddervator.
    Elevator,
    Rudder,
}

impl StickComponent {
    /// All components (index order of [`StickComponent::index`]).
    pub const ALL: [StickComponent; 8] = [
        StickComponent::Wing,
        StickComponent::HorizontalTail,
        StickComponent::Fuselage,
        StickComponent::VerticalTail,
        StickComponent::Aileron,
        StickComponent::Flap,
        StickComponent::Elevator,
        StickComponent::Rudder,
    ];

    /// A hinged control surface?
    pub fn is_control_surface(self) -> bool {
        matches!(
            self,
            StickComponent::Aileron
                | StickComponent::Flap
                | StickComponent::Elevator
                | StickComponent::Rudder
        )
    }

    /// The component of a control-surface kind.
    pub fn of_surface(kind: SurfaceKindCode) -> StickComponent {
        match kind {
            SurfaceKindCode::Aileron => StickComponent::Aileron,
            SurfaceKindCode::Flap => StickComponent::Flap,
            SurfaceKindCode::Elevator | SurfaceKindCode::Ruddervator => StickComponent::Elevator,
            SurfaceKindCode::Rudder => StickComponent::Rudder,
        }
    }

    fn index(self) -> usize {
        self as usize
    }

    /// German label; `role`: role of the horizontal surface (tail, canard,
    /// V-tail), it names the surface and its control surface.
    pub fn label(self, role: HorizontalSurfaceRole) -> &'static str {
        match self {
            StickComponent::Wing => "Flügel",
            StickComponent::HorizontalTail => role.label(),
            StickComponent::Fuselage => "Rumpf",
            StickComponent::VerticalTail => "Seitenleitwerk",
            StickComponent::Aileron => "Querruder",
            StickComponent::Flap => "Klappe",
            StickComponent::Elevator => role.control_surface_label(),
            StickComponent::Rudder => "Seitenruder",
        }
    }
}

/// Dominant deformation of a mode (local beam axes: vertical = local z,
/// in-plane = local y; the fuselage: vertical and lateral bending; the
/// vertical tail: "vertical" = out of its plane, i.e. lateral bending of
/// the fin, in-plane = fore-aft; a surface with dihedral, V-tail: normal to
/// and in the plane of each panel).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Deformation {
    /// Bending out of the component plane (wing: flapwise; fuselage:
    /// vertical).
    VerticalBending,
    /// Bending in the component plane (wing: chordwise / fore-aft;
    /// fuselage: lateral).
    InPlaneBending,
    Torsion,
    Axial,
    /// Rotation of a control surface about its hinge line: strain energy
    /// of the actuator spring and torsion of the surface beam.
    Rotation,
}

/// Symmetry of a mode about the plane y = 0.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Symmetry {
    Symmetric,
    Antisymmetric,
}

/// Classification of an elastic mode by its strain energy.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct ModeClass {
    /// Component with the largest strain energy.
    pub component: StickComponent,
    /// Largest strain-energy part of that component.
    pub deformation: Deformation,
    pub symmetry: Symmetry,
    /// Ordinal of this (component, deformation, symmetry) in frequency
    /// order (1 = first).
    pub order: usize,
    /// Share of the strain energy in the component and the deformation
    /// (of the whole model) [-].
    pub component_energy_share: f64,
    pub deformation_energy_share: f64,
}

/// One mode.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct ModeOut {
    /// 1-based, ascending frequency.
    pub number: usize,
    /// Natural frequency [Hz].
    pub frequency_hz: f64,
    /// Rigid-body mode (frequency below 0.1 Hz).
    pub rigid_body: bool,
    /// Generalized mass phi^T M phi of the shape scaled to a largest
    /// translation of 1 m [kg].
    pub generalized_mass_kg: f64,
    /// Classification; null for rigid-body modes.
    pub classification: Option<ModeClass>,
    /// Label (German), e.g. "1. Flügelbiegung symmetrisch".
    pub label: String,
    /// Shape per node: u_x, u_y, u_z [m], theta_x, theta_y, theta_z [rad]
    /// (global axes, largest translation 1 m).
    pub shape: Vec<[f64; 6]>,
}

/// How the section properties at a node were obtained.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum SectionSourceKind {
    /// At a computed cross section.
    Computed,
    /// Linear between two computed cross sections.
    Interpolated,
    /// Beyond the first or last computed cross section: constant
    /// continuation of it.
    Extrapolated,
}

/// Origin of the stiffness (and section mass shape) at a node.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct SectionSource {
    pub kind: SectionSourceKind,
    /// Deck(s) of the computed sections used.
    pub decks: Vec<String>,
    /// Coordinates of the computed sections used [m] (span y or fuselage
    /// x): the section itself, the two neighbours, or the end section that
    /// is continued.
    pub sections_m: Vec<f64>,
}

/// A node of the stick model.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct StickNode {
    /// Global position [m].
    pub position_m: [f64; 3],
    pub component: StickComponent,
    /// Station along the component [m]: span y (lifting surface, both
    /// halves positive; V-tail: along the panel) or x (fuselage).
    pub station_m: f64,
    /// Origin of the section properties; null if the node has none of its
    /// own.
    pub source: Option<SectionSource>,
}

/// Section properties at one end of a beam element as used by the model
/// (SI; per beam length; half model: the halved fuselage values).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, JsonSchema)]
pub struct StickSectionOut {
    /// Axial stiffness EA [N].
    pub ea_n: f64,
    /// Bending stiffness for the deflection along the local z axis [N m^2]
    /// (lifting surface: flapwise; fuselage: vertical bending).
    pub ei_vertical_bending_n_m2: f64,
    /// Bending stiffness for the deflection along the local y axis [N m^2]
    /// (lifting surface: chordwise; fuselage: lateral bending).
    pub ei_in_plane_bending_n_m2: f64,
    /// Product of the bending stiffness INT E y z dA in the local axes
    /// [N m^2] (couples both bending planes; 0 = principal axes).
    pub ei_product_n_m2: f64,
    /// Transverse shear stiffness k G A for the deflection along the
    /// local z axis [N]; null = rigid in shear (no section value).
    pub shear_stiffness_vertical_n: Option<f64>,
    /// Transverse shear stiffness k G A for the deflection along the
    /// local y axis [N]; null = rigid in shear (no section value).
    pub shear_stiffness_in_plane_n: Option<f64>,
    /// Torsional stiffness GJ [N m^2].
    pub gj_n_m2: f64,
    /// Mass per beam length [kg/m].
    pub mass_kg_per_m: f64,
    /// Torsional mass moment of inertia per length about the mass centre
    /// [kg m].
    pub torsional_inertia_kg_m: f64,
    /// Mass centre relative to the elastic axis in local y and z [m].
    pub mass_offset_y_m: f64,
    pub mass_offset_z_m: f64,
    /// Mass centre, global [m].
    pub mass_centre_m: [f64; 3],
}

/// A beam element of the model with its end sections.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct StickBeam {
    /// Node indices (end a, end b).
    pub nodes: [usize; 2],
    pub sections: [StickSectionOut; 2],
}

/// A point mass of the model.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct StickMass {
    pub name: String,
    pub mass_kg: f64,
    /// Node index and global position of the mass [m].
    pub node: usize,
    pub position_m: [f64; 3],
    /// Offset of the mass from its node, global [m].
    pub offset_m: [f64; 3],
    /// Inertia tensor about the own centre of gravity, global [kg m^2]
    /// (zero: the generated masses are point masses).
    pub inertia_kg_m2: [[f64; 3]; 3],
}

/// A support of a control surface in the model: a spherical hinge transmits
/// forces only (the rotations transverse to the axis are always free).
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct StickHinge {
    /// Parent node (independent) and surface node (dependent).
    pub parent_node: usize,
    pub surface_node: usize,
    /// Unit vector of the hinge axis, global.
    pub axis: [f64; 3],
    /// The rotation about the axis is free (false: locked, i.e. the
    /// actuator of a rigid control circuit sits at this hinge, or a half
    /// model with the hinge in the plane of symmetry, or a track).
    pub released: bool,
    /// The translation along the axis is free (the sliding, outer hinges;
    /// the inner one locates the surface axially).
    pub axial_released: bool,
}

/// A wing fitting on a spar frame (wing carry-through): the box node and
/// the fuselage node, joined at the fitting point by rigid arms
/// (docs/MODES.md "Wing carry-through").
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct StickFitting {
    /// Frame name.
    pub frame: String,
    /// Box node (wing beam) and fuselage node.
    pub box_node: usize,
    pub fuselage_node: usize,
    /// Fitting point [m] (global).
    pub point_m: [f64; 3],
    /// Transmitted directions: "xyz" (main spar) or "xz" (rear spar).
    pub directions: String,
    /// Spring stiffness per direction [N/m]; null: rigid.
    pub stiffness_n_per_m: Option<f64>,
}

/// An actuator spring of a control surface in the model.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct StickSpring {
    /// Surface node at the actuator station and parent node.
    pub surface_node: usize,
    pub parent_node: usize,
    /// Unit vector of the hinge axis, global.
    pub axis: [f64; 3],
    /// Rotational stiffness about the axis [N m/rad] (half model: halved
    /// for a surface in the plane of symmetry).
    pub stiffness_n_m_per_rad: f64,
}

/// Static balance of a control surface about its hinge line.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum StaticBalance {
    /// Centre of gravity behind the hinge line (static moment > 0).
    Underbalanced,
    /// Centre of gravity on the hinge line.
    Balanced,
    /// Centre of gravity ahead of the hinge line (static moment < 0).
    Overbalanced,
}

/// A control surface of the stick model (one side).
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct StickControlSurface {
    pub name: String,
    pub label: String,
    pub component: StickComponent,
    /// +1 right half (vertical tail: the plane), -1 left half.
    pub side: f64,
    /// Modelled as a hinged beam (false: rigid point masses on the
    /// parent).
    pub hinged: bool,
    /// Surface beam nodes from the inner to the outer end (hinged only).
    pub nodes: Vec<usize>,
    /// Trailing-edge point relative to each surface node, global [m]
    /// (drawings of the surface rotation).
    pub trailing_edge_offsets_m: Vec<[f64; 3]>,
    /// Surface mass and mass balance [kg] (as modelled: halved in a half
    /// model for a surface in the plane of symmetry).
    pub mass_kg: f64,
    pub mass_balance_kg: f64,
    /// Static moment of surface and mass balance about the hinge line
    /// [kg m]: positive with the centre of gravity behind the hinge line.
    pub static_moment_kg_m: f64,
    pub static_balance: StaticBalance,
    /// Mass moment of inertia about the hinge line [kg m^2] (surface mass
    /// as modelled, mass balance as a point mass).
    pub hinge_inertia_kg_m2: f64,
    /// Actuator stiffness [N m/rad] as modelled; null: rigid (or not
    /// hinged).
    pub actuator_stiffness_n_m_per_rad: Option<f64>,
    /// Rotation frequency of the rigid surface on the actuator spring with
    /// the parent held, sqrt(k / I_hinge) / (2 pi) [Hz]; null without a
    /// spring.
    pub uncoupled_rotation_frequency_hz: Option<f64>,
}

/// The first wing bending and wing torsion mode of one symmetry (the
/// pair of the torsion/bending frequency ratio).
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct WingModePair {
    /// Mode numbers (may be beyond the reported modes).
    pub bending_mode: usize,
    pub torsion_mode: usize,
    /// Frequencies [Hz].
    pub bending_frequency_hz: f64,
    pub torsion_frequency_hz: f64,
}

/// The normal modes of the aircraft (run JSON `modes`).
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct ModesReport {
    /// Mass case of the masses.
    pub mass_case: String,
    pub half_model: HalfModel,
    pub mass_formulation: MassFormulation,
    /// Role of the component `horizontal_tail` (aft tail, canard, V-tail):
    /// names the surface, its control surface and their modes.
    pub horizontal_surface_role: HorizontalSurfaceRole,
    /// Model mass [kg] and centre of gravity [m] (half model: one half).
    pub model_mass_kg: f64,
    pub model_cg_m: [f64; 3],
    /// Inertia tensor of the model about its centre of gravity [kg m^2],
    /// global axes (x aft, y right, z up; products negative: I_xz =
    /// -INT x z dm); half model: one half about its own centre of gravity.
    /// Null without a model.
    pub model_inertia_kg_m2: Option<[[f64; 3]; 3]>,
    /// Distributed fuselage mass [kg]: the derived fuselage structure of
    /// the mass breakdown, else the remainder closing the mass case (mass
    /// case minus all other masses); null without fuselage.
    pub fuselage_mass_kg: Option<f64>,
    pub nodes: Vec<StickNode>,
    /// Beam elements as node index pairs.
    pub beams: Vec<[usize; 2]>,
    /// Beam elements with their end sections (same order as `beams`).
    pub beam_sections: Vec<StickBeam>,
    /// Rigid junctions (independent, dependent node).
    pub rigid_links: Vec<[usize; 2]>,
    /// Wing fittings on the spar frames (carry-through); empty: the wing
    /// root rides on the fuselage node (rigid junction).
    pub fittings: Vec<StickFitting>,
    /// Control-surface model used.
    pub control_surface_model: ControlSurfaceModel,
    /// Control surfaces (both models): static moment, hinge inertia,
    /// actuator stiffness; hinged: their beam nodes.
    pub control_surfaces: Vec<StickControlSurface>,
    /// Control-surface hinges (hinged model).
    pub hinges: Vec<StickHinge>,
    /// Actuator springs (hinged model).
    pub actuator_springs: Vec<StickSpring>,
    pub point_masses: Vec<StickMass>,
    /// Independent DOFs of the eigenproblem.
    pub dof_count: usize,
    /// Rigid-body modes found (expected: 6 full, 3 half model).
    pub rigid_body_modes: usize,
    pub modes: Vec<ModeOut>,
    /// f(1st wing torsion) / f(1st wing vertical bending), symmetric and
    /// antisymmetric; null if one of them is not among the modes. A ratio
    /// near 1 (below about 1.5..2) is a classic indication to check
    /// bending-torsion flutter; no flutter analysis.
    pub wing_torsion_bending_ratio_symmetric: Option<f64>,
    pub wing_torsion_bending_ratio_antisymmetric: Option<f64>,
    /// The mode pairs of the ratios, searched among the first
    /// [`RATIO_SEARCH_ELASTIC_MODES`] elastic modes.
    pub wing_mode_pair_symmetric: Option<WingModePair>,
    pub wing_mode_pair_antisymmetric: Option<WingModePair>,
    /// Assumptions and gaps of the model (German).
    pub notes: Vec<String>,
}

/// Normal modes of the aircraft.
pub fn evaluate(built: &Built, runs: &[DeckRun], options: &ModesOptions) -> ModesReport {
    let mass_case_name = options
        .mass_case
        .clone()
        .or_else(|| built.project.mass_cases.first().map(|c| c.name.clone()))
        .unwrap_or_default();
    let stick = match build_model(built, runs, options) {
        Ok(stick) => stick,
        Err(note) => return failed(built, mass_case_name, options, note),
    };
    let model = &stick.model;
    let role = built.project.horizontal_surface_role();
    let expected_rigid = if options.half == HalfModel::Full {
        6
    } else {
        3
    };
    let reported = options.elastic_modes + expected_rigid;
    let searched = options
        .elastic_modes
        .max(RATIO_SEARCH_ELASTIC_MODES)
        .saturating_add(expected_rigid);
    let modes = match model.modes(Some(searched)) {
        Ok(modes) => modes,
        Err(e) => return failed(built, stick.mass_case, options, e.to_string()),
    };
    let (mass, cg) = model.mass_properties().unwrap_or((0.0, [0.0; 3]));
    let mirror = mirror_map(model);
    let mut notes = stick.notes.clone();
    let mut out = Vec::new();
    let mut counters: Vec<(StickComponent, Deformation, Symmetry, usize)> = Vec::new();
    let mut rigid_count = 0;
    // the strain energies of every elastic mode, then the surface
    // rotation modes by participation
    let tables: Vec<Option<EnergyTable>> = modes
        .frequencies_hz
        .iter()
        .zip(&modes.shapes)
        .map(|(&frequency, shape)| {
            (frequency >= RIGID_BODY_FREQUENCY_HZ)
                .then(|| energy_table(model, &stick.components, shape, &mirror, options.half))
                .flatten()
        })
        .collect();
    let rotations = rotation_modes(&tables);
    for (index, (&frequency, shape)) in modes.frequencies_hz.iter().zip(&modes.shapes).enumerate() {
        let rigid = frequency < RIGID_BODY_FREQUENCY_HZ;
        let classification = if rigid {
            rigid_count += 1;
            None
        } else {
            tables[index].as_ref().map(|table| {
                classify(
                    table,
                    rotations
                        .iter()
                        .find(|(mode, _)| *mode == index)
                        .map(|(_, c)| *c),
                    &mut counters,
                )
            })
        };
        let label = match &classification {
            Some(c) => label(c, role),
            None if rigid => "Starrkörperform".into(),
            None => "–".into(),
        };
        out.push(ModeOut {
            number: index + 1,
            frequency_hz: frequency.max(0.0),
            rigid_body: rigid,
            generalized_mass_kg: modes.generalized_mass_kg[index],
            classification,
            label,
            shape: (0..model.nodes.len())
                .map(|n| std::array::from_fn(|d| shape[DOFS_PER_NODE * n + d]))
                .collect(),
        });
    }
    if rigid_count != expected_rigid {
        notes.push(format!(
            "{rigid_count} Starrkörperformen gefunden, erwartet {expected_rigid} (Modell nicht frei-frei zusammenhängend?)"
        ));
    }
    let (_, reduced) = model.reduction().unwrap_or_default();
    // the ratio pairs from all searched modes, then only the requested
    // ones are reported
    let pair = |symmetry: Symmetry| -> Option<WingModePair> {
        let first = |deformation: Deformation| {
            out.iter().find_map(|m| {
                let c = m.classification.as_ref()?;
                (c.component == StickComponent::Wing
                    && c.deformation == deformation
                    && c.symmetry == symmetry)
                    .then_some((m.number, m.frequency_hz))
            })
        };
        let (bending_mode, bending_frequency_hz) = first(Deformation::VerticalBending)?;
        let (torsion_mode, torsion_frequency_hz) = first(Deformation::Torsion)?;
        Some(WingModePair {
            bending_mode,
            torsion_mode,
            bending_frequency_hz,
            torsion_frequency_hz,
        })
    };
    let ratio = |pair: &Option<WingModePair>| -> Option<f64> {
        let pair = pair.as_ref()?;
        (pair.bending_frequency_hz > 0.0)
            .then(|| pair.torsion_frequency_hz / pair.bending_frequency_hz)
    };
    let pair_symmetric = pair(Symmetry::Symmetric);
    let pair_antisymmetric = pair(Symmetry::Antisymmetric);
    out.truncate(reported);
    let beam_sections = model
        .beams
        .iter()
        .enumerate()
        .map(|(index, beam)| {
            let axes = model.beam_axes(index).map(|(axes, _)| axes).ok();
            let end = |section: &BeamSection, node: usize| -> StickSectionOut {
                let p = model.nodes[node].position_m;
                let mass_centre_m = match axes {
                    Some(axes) => std::array::from_fn(|k| {
                        p[k] + section.mass_offset_y_m * axes[1][k]
                            + section.mass_offset_z_m * axes[2][k]
                    }),
                    None => p,
                };
                StickSectionOut {
                    ea_n: section.ea_n,
                    ei_vertical_bending_n_m2: section.ei_w_n_m2,
                    ei_in_plane_bending_n_m2: section.ei_v_n_m2,
                    ei_product_n_m2: section.ei_12_n_m2,
                    shear_stiffness_vertical_n: section.shear_stiffness_w_n,
                    shear_stiffness_in_plane_n: section.shear_stiffness_v_n,
                    gj_n_m2: section.gj_n_m2,
                    mass_kg_per_m: section.mass_kg_per_m,
                    torsional_inertia_kg_m: section.torsional_inertia_kg_m,
                    mass_offset_y_m: section.mass_offset_y_m,
                    mass_offset_z_m: section.mass_offset_z_m,
                    mass_centre_m,
                }
            };
            StickBeam {
                nodes: [beam.node_a, beam.node_b],
                sections: [
                    end(&beam.section_a, beam.node_a),
                    end(&beam.section_b, beam.node_b),
                ],
            }
        })
        .collect();
    ModesReport {
        mass_case: stick.mass_case.clone(),
        half_model: options.half,
        mass_formulation: options.mass_formulation,
        horizontal_surface_role: role,
        model_mass_kg: mass,
        model_cg_m: cg,
        model_inertia_kg_m2: model.inertia_about_cg().ok(),
        fuselage_mass_kg: stick.fuselage_mass_kg,
        nodes: model
            .nodes
            .iter()
            .zip(&stick.components)
            .zip(&stick.node_info)
            .map(|((n, &c), (station_m, source))| StickNode {
                position_m: n.position_m,
                component: c,
                station_m: *station_m,
                source: source.clone(),
            })
            .collect(),
        beams: model.beams.iter().map(|b| [b.node_a, b.node_b]).collect(),
        beam_sections,
        rigid_links: model
            .rigid_links
            .iter()
            .map(|l| [l.independent, l.dependent])
            .collect(),
        fittings: stick.fittings.clone(),
        point_masses: stick.masses.clone(),
        control_surface_model: stick.control_surface_model,
        control_surfaces: stick.control_surfaces.clone(),
        hinges: stick.hinges.clone(),
        actuator_springs: stick.springs.clone(),
        dof_count: reduced,
        rigid_body_modes: rigid_count,
        wing_torsion_bending_ratio_symmetric: ratio(&pair_symmetric),
        wing_torsion_bending_ratio_antisymmetric: ratio(&pair_antisymmetric),
        wing_mode_pair_symmetric: pair_symmetric,
        wing_mode_pair_antisymmetric: pair_antisymmetric,
        modes: out,
        notes,
    }
}

/// A report without modes (the model could not be built or solved).
fn failed(built: &Built, mass_case: String, options: &ModesOptions, note: String) -> ModesReport {
    ModesReport {
        mass_case,
        half_model: options.half,
        mass_formulation: options.mass_formulation,
        horizontal_surface_role: built.project.horizontal_surface_role(),
        model_mass_kg: 0.0,
        model_cg_m: [0.0; 3],
        model_inertia_kg_m2: None,
        fuselage_mass_kg: None,
        nodes: Vec::new(),
        beams: Vec::new(),
        beam_sections: Vec::new(),
        rigid_links: Vec::new(),
        fittings: Vec::new(),
        point_masses: Vec::new(),
        control_surface_model: options.control_surfaces.unwrap_or_default(),
        control_surfaces: Vec::new(),
        hinges: Vec::new(),
        actuator_springs: Vec::new(),
        dof_count: 0,
        rigid_body_modes: 0,
        modes: Vec::new(),
        wing_torsion_bending_ratio_symmetric: None,
        wing_torsion_bending_ratio_antisymmetric: None,
        wing_mode_pair_symmetric: None,
        wing_mode_pair_antisymmetric: None,
        notes: vec![note],
    }
}

/// Text listing of the modes (block of `project run`, `project modes`).
pub fn to_listing(report: &ModesReport) -> String {
    use std::fmt::Write as _;
    let mut out = String::new();
    let _ = writeln!(
        out,
        " Normal modes (stick model, mass case {}, {}, {} mass):",
        report.mass_case,
        match report.half_model {
            HalfModel::Full => "full model, free-free",
            HalfModel::Symmetric => "half model, symmetric",
            HalfModel::Antisymmetric => "half model, antisymmetric",
        },
        match report.mass_formulation {
            MassFormulation::Consistent => "consistent",
            MassFormulation::Lumped => "lumped",
        }
    );
    if !report.modes.is_empty() {
        let _ = writeln!(
            out,
            "   mass {:.1} kg, CG x = {:.3} m; {} nodes, {} beams, {} DOFs",
            report.model_mass_kg,
            report.model_cg_m[0],
            report.nodes.len(),
            report.beams.len(),
            report.dof_count
        );
        if let Some(i) = &report.model_inertia_kg_m2 {
            let _ = writeln!(
                out,
                "   inertia about the CG [kg m^2]: Ixx {:.1}, Iyy {:.1}, Izz {:.1}, Ixz {:.1}",
                i[0][0], i[1][1], i[2][2], i[0][2]
            );
        }
        let _ = writeln!(out, "   mode    f [Hz]  gen. mass [kg]  shape");
        for m in &report.modes {
            let name = match &m.classification {
                Some(c) => english_name(c, report.horizontal_surface_role),
                None if m.rigid_body => "rigid body".to_string(),
                None => "-".to_string(),
            };
            let _ = writeln!(
                out,
                "   {:>4} {:>9.3} {:>15.3}  {name}",
                m.number, m.frequency_hz, m.generalized_mass_kg
            );
        }
        let ratio = |r: Option<f64>, pair: &Option<WingModePair>| match (r, pair) {
            (Some(r), Some(p)) => format!("{r:.2} (modes {}/{})", p.torsion_mode, p.bending_mode),
            _ => "n.a.".to_string(),
        };
        let _ = writeln!(
            out,
            "   wing f_torsion/f_bending: symmetric {}, antisymmetric {}",
            ratio(
                report.wing_torsion_bending_ratio_symmetric,
                &report.wing_mode_pair_symmetric
            ),
            ratio(
                report.wing_torsion_bending_ratio_antisymmetric,
                &report.wing_mode_pair_antisymmetric
            )
        );
        let surfaces: Vec<&StickControlSurface> = report
            .control_surfaces
            .iter()
            .filter(|s| s.side > 0.0)
            .collect();
        if !surfaces.is_empty() {
            let _ = writeln!(
                out,
                "   control surfaces ({}): static moment S about the hinge line, inertia I_h, actuator k, f0 = sqrt(k/I_h)/2pi",
                match report.control_surface_model {
                    ControlSurfaceModel::Hinged => "hinged",
                    ControlSurfaceModel::Rigid => "rigid masses",
                }
            );
            for s in surfaces {
                let balance = match s.static_balance {
                    StaticBalance::Underbalanced => "underbalanced",
                    StaticBalance::Balanced => "balanced",
                    StaticBalance::Overbalanced => "overbalanced",
                };
                let actuator = match (s.hinged, s.actuator_stiffness_n_m_per_rad) {
                    (false, _) => "rigid mass".to_string(),
                    (true, None) => "actuator rigid".to_string(),
                    (true, Some(k)) => format!(
                        "k = {k:.0} N m/rad, f0 = {:.2} Hz",
                        s.uncoupled_rotation_frequency_hz.unwrap_or(f64::NAN)
                    ),
                };
                let _ = writeln!(
                    out,
                    "     {:<14} S = {:+.4} kg m ({balance}), I_h = {:.5} kg m^2, {actuator}",
                    s.name, s.static_moment_kg_m, s.hinge_inertia_kg_m2
                );
            }
        }
    }
    for note in &report.notes {
        let _ = writeln!(out, "   note: {note}");
    }
    out
}
