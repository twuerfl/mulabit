//! Stick model of the aircraft and its normal modes (ROADMAP step 7,
//! docs/MODES.md): beams along the elastic axes of wing, horizontal tail,
//! vertical tail and fuselage with the stiffness of the computed cross sections and the
//! mass distribution of a mass case, point masses (concentrated masses,
//! control surfaces, mass balances), rigid junctions; free-free, full or
//! half model. Frequencies, mode shapes, generalized masses, a
//! classification of every elastic mode and the wing torsion/bending
//! frequency ratio as a simple flutter indicator.

use super::control::{self, supports::Supports, ParentFrame};
use super::derive::{SurfaceGeometry, VerticalTailGeometry};
use super::regulation::cs23_controls::SurfaceKindCode;
use super::summary::DeckRun;
use super::{build::ComponentKind, model::*, Built};
use crate::consts::CM_PER_M;
use crate::modal::{
    self, BeamElement, BeamSection, HingeLink, HingeTranslation, MassFormulation, Model, PointMass,
    RigidLink, RotationalSpring, DOFS_PER_NODE, FIRST_ROTATION_DOF,
};
use crate::output::json::{PointCm, SectionOut, SectionRun};
use schemars::JsonSchema;
use serde::Serialize;

/// Longest beam element [m]: the section stations are subdivided so that
/// no element is longer. 0.25 m gives 15 to 30 elements per wing half of
/// a light aircraft — the first ten modes converge to well below 1 %
/// (cubic elements); shorter elements only cost time. Chosen for MULABIT.
pub const MAX_ELEMENT_LENGTH_M: f64 = 0.25;

/// Breaks of the node grid closer than this merge into one node [m]: an
/// element of a few millimetres between 0.25 m elements makes the
/// stiffness matrix so ill-conditioned that the dense solver returns
/// mixed mode shapes (e.g. a section station 5 mm from the wing-root
/// junction). The junctions ride on the nearest node, so the merged break
/// costs nothing. Chosen for MULABIT: a tenth of the longest element.
pub const MIN_BREAK_DISTANCE_M: f64 = 0.025;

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

/// Torsional radius of gyration of the fuselage shell relative to the half
/// width/height [-]: a thin elliptic shell with the half axes a, b has
/// I_x = m (a^2 + b^2)/2 per length, i.e. r^2 = (a^2 + b^2)/2. Thin-shell
/// formula; used as the torsional inertia of the distributed fuselage
/// mass.
const FUSELAGE_GYRATION_FACTOR: f64 = 0.5;

/// Centre-of-gravity deviation of the model from the mass case above which
/// a note is written [m]. Chosen: 1 cm, the resolution of CG data.
const CG_DEVIATION_NOTE_M: f64 = 0.01;

/// Static moment of a control surface about its hinge line below which it
/// counts as statically balanced [kg m]. Chosen: 1e-4 kg m (1 g at 10 cm),
/// the resolution of the mass input; only the label uses it.
const STATIC_BALANCE_TOLERANCE_KG_M: f64 = 1e-4;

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

/// Section data of one station along a component beam (SI).
#[derive(Clone, Copy, Debug)]
struct Station {
    /// Span y [m] (lifting surface) or x [m] (fuselage).
    coordinate_m: f64,
    /// Elastic axis: chord fraction and height above the chord [m]
    /// (lifting surface); fuselage: height of the neutral axis above the
    /// fuselage axis [m] (chord fraction unused).
    axis_chord_fraction: f64,
    axis_height_m: f64,
    /// Stiffness and mass per length; EI_12 still in the section axes
    /// (x aft, y up), turned into the element axes by [`local_product`].
    section: BeamSection,
    /// Mass centre relative to the elastic axis: aft (global x) and up [m].
    mass_aft_m: f64,
    mass_up_m: f64,
    /// Index of the deck run of the section.
    deck: usize,
}

fn lerp(a: f64, b: f64, t: f64) -> f64 {
    a + (b - a) * t
}

/// Station data at a coordinate: linear between the stations, constant
/// outside.
fn station_at(stations: &[Station], s: f64) -> Station {
    let first = stations[0];
    let last = stations[stations.len() - 1];
    if s <= first.coordinate_m {
        return Station {
            coordinate_m: s,
            ..first
        };
    }
    if s >= last.coordinate_m {
        return Station {
            coordinate_m: s,
            ..last
        };
    }
    let i = stations
        .windows(2)
        .position(|w| s <= w[1].coordinate_m)
        .unwrap_or(stations.len() - 2);
    let (a, b) = (stations[i], stations[i + 1]);
    let span = b.coordinate_m - a.coordinate_m;
    let t = if span > 0.0 {
        (s - a.coordinate_m) / span
    } else {
        0.0
    };
    Station {
        coordinate_m: s,
        axis_chord_fraction: lerp(a.axis_chord_fraction, b.axis_chord_fraction, t),
        axis_height_m: lerp(a.axis_height_m, b.axis_height_m, t),
        section: BeamSection::lerp(&a.section, &b.section, t),
        mass_aft_m: lerp(a.mass_aft_m, b.mass_aft_m, t),
        mass_up_m: lerp(a.mass_up_m, b.mass_up_m, t),
        deck: a.deck,
    }
}

/// Origin of the station data at a coordinate (see [`station_at`]):
/// computed section, interpolated between two, or the end section
/// continued.
fn section_source(stations: &[Station], s: f64, deck_names: &[String]) -> SectionSource {
    let deck_of = |list: &[&Station]| -> Vec<String> {
        let mut decks: Vec<String> = Vec::new();
        for station in list {
            let name = deck_names.get(station.deck).cloned().unwrap_or_default();
            if !decks.contains(&name) {
                decks.push(name);
            }
        }
        decks
    };
    if let Some(station) = stations
        .iter()
        .find(|st| (st.coordinate_m - s).abs() < MIRROR_TOLERANCE_M)
    {
        return SectionSource {
            kind: SectionSourceKind::Computed,
            decks: deck_of(&[station]),
            sections_m: vec![station.coordinate_m],
        };
    }
    let first = &stations[0];
    let last = &stations[stations.len() - 1];
    let end = if s < first.coordinate_m {
        Some(first)
    } else if s > last.coordinate_m {
        Some(last)
    } else {
        None
    };
    if let Some(end) = end {
        return SectionSource {
            kind: SectionSourceKind::Extrapolated,
            decks: deck_of(&[end]),
            sections_m: vec![end.coordinate_m],
        };
    }
    let i = stations
        .windows(2)
        .position(|w| s <= w[1].coordinate_m)
        .unwrap_or(stations.len() - 2);
    let (a, b) = (&stations[i], &stations[i + 1]);
    SectionSource {
        kind: SectionSourceKind::Interpolated,
        decks: deck_of(&[a, b]),
        sections_m: vec![a.coordinate_m, b.coordinate_m],
    }
}

/// Node coordinates from `start` to `end` through all `breaks`, no
/// interval longer than [`MAX_ELEMENT_LENGTH_M`].
pub(super) fn grid(start: f64, end: f64, breaks: &[f64]) -> Vec<f64> {
    let mut points: Vec<f64> = breaks
        .iter()
        .copied()
        .filter(|&b| b > start && b < end)
        .collect();
    points.push(start);
    points.push(end);
    points.sort_by(f64::total_cmp);
    // merge close breaks; the ends stay
    let mut merged: Vec<f64> = Vec::with_capacity(points.len());
    for &p in &points {
        match merged.last() {
            Some(&last) if p - last < MIN_BREAK_DISTANCE_M => {
                if p == end {
                    if merged.len() > 1 {
                        *merged.last_mut().expect("non-empty") = p;
                    } else if p > last {
                        merged.push(p);
                    }
                }
            }
            _ => merged.push(p),
        }
    }
    let points = merged;
    let mut out = vec![points[0]];
    for w in points.windows(2) {
        let pieces = ((w[1] - w[0]) / MAX_ELEMENT_LENGTH_M).ceil().max(1.0) as usize;
        for k in 1..=pieces {
            out.push(w[0] + (w[1] - w[0]) * k as f64 / pieces as f64);
        }
    }
    out
}

/// Stiffness of a computed section (SI), without mass. EI_12 is the
/// product SUM EA (x-xs)(y-ys) in the section axes (x aft, y up), turned
/// into the local element axes by [`local_product`]; the transverse shear
/// stiffness w is the section's vertical, v its horizontal one (None where
/// not evaluable: rigid in shear there).
pub(super) fn section_stiffness(section: &SectionOut) -> Option<(BeamSection, f64)> {
    let s = section.solution.as_ref()?;
    let cm2_per_m2 = CM_PER_M * CM_PER_M;
    let positive = |v: Option<f64>| v.filter(|v| v.is_finite() && *v > 0.0);
    let stiffness = BeamSection {
        ea_n: s.axial_stiffness_n,
        // window row: lower shell and roof coupled by the posts
        ei_w_n_m2: s
            .window_bay
            .as_ref()
            .map_or(s.bending_stiffness_chord_axis_n_cm2 / cm2_per_m2, |w| {
                w.effective_bending_stiffness_n_m2
            }),
        ei_v_n_m2: s.bending_stiffness_vertical_axis_n_cm2 / cm2_per_m2,
        ei_12_n_m2: s.bending_stiffness_product_n_cm2 / cm2_per_m2,
        gj_n_m2: s.torsional_stiffness_n_cm2 / cm2_per_m2,
        shear_stiffness_w_n: positive(s.shear_stiffness_vertical_n),
        shear_stiffness_v_n: positive(s.shear_stiffness_horizontal_n),
        ..Default::default()
    };
    let valid = [
        stiffness.ea_n,
        stiffness.ei_w_n_m2,
        stiffness.ei_v_n_m2,
        stiffness.gj_n_m2,
    ]
    .iter()
    .all(|v| v.is_finite() && *v > 0.0)
        && stiffness.ei_12_n_m2.is_finite()
        && stiffness.bending_is_positive_definite();
    valid.then_some((stiffness, s.mass_kg_per_m))
}

/// Chord direction (section x axis, aft) of every surface and fuselage
/// section, global.
const SECTION_AFT: [f64; 3] = [1.0, 0.0, 0.0];

/// Reference direction of the section height (section y axis) of wing and
/// fuselage, global z.
const GLOBAL_UP: [f64; 3] = [0.0, 0.0, 1.0];

/// EI_12 [N m^2] in the local element axes from the product
/// `section_product` in the section axes x (`aft`, global) and y (`up`,
/// global): the section axes map onto the nearest local axes +-e_y,
/// +-e_z, as EI_w (about the chord) and EI_v do; the small turn of the
/// streamwise section against the element (dihedral, sweep) is neglected
/// for all three alike.
fn local_product(section_product: f64, axes: &[[f64; 3]; 3], aft: [f64; 3], up: [f64; 3]) -> f64 {
    let sign = modal::beam::dot(aft, axes[1]).signum() * modal::beam::dot(up, axes[2]).signum();
    sign * section_product
}

/// Note on the sections without transverse shear stiffness (rigid in shear
/// there, Euler-Bernoulli); None if all have it.
fn shear_note(label: &str, stations: &[Station]) -> Option<String> {
    let missing = stations
        .iter()
        .filter(|s| {
            s.section.shear_stiffness_w_n.is_none() || s.section.shear_stiffness_v_n.is_none()
        })
        .count();
    (missing > 0).then(|| {
        format!(
            "{label}: {missing} von {} Querschnitt(en) ohne Schubsteifigkeit k G A, dort schubstarr (Euler-Bernoulli)",
            stations.len()
        )
    })
}

/// Twelfth: polar inertia of a thin straight segment about its middle,
/// m L^2/12.
const SEGMENT_INERTIA_DIVISOR: f64 = 12.0;

/// Exterior finish of a section (non-structural, `mass_breakdown.finish`)
/// on the closed profile contour `outline` [cm]: mass per length [kg/m],
/// centre x, y [m] in section coordinates and polar inertia about that
/// centre per length [kg m]. None without finish or contour.
fn finish_on_outline(outline: &[PointCm], areal_kg_per_m2: f64) -> Option<(f64, f64, f64, f64)> {
    let n = outline.len();
    if areal_kg_per_m2 <= 0.0 || n < 3 {
        return None;
    }
    let point = |i: usize| {
        let p = outline[i % n];
        [p.x_cm / CM_PER_M, p.y_cm / CM_PER_M]
    };
    // straight segments of the closed contour: (length, middle)
    let segments: Vec<(f64, [f64; 2])> = (0..n)
        .map(|i| {
            let (a, b) = (point(i), point(i + 1));
            (
                (b[0] - a[0]).hypot(b[1] - a[1]),
                [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])],
            )
        })
        .collect();
    let length: f64 = segments.iter().map(|s| s.0).sum();
    if length <= 0.0 {
        return None;
    }
    let centre = [0, 1].map(|d| segments.iter().map(|s| s.0 * s.1[d]).sum::<f64>() / length);
    let polar: f64 = segments
        .iter()
        .map(|(l, m)| {
            l * ((m[0] - centre[0]).powi(2)
                + (m[1] - centre[1]).powi(2)
                + l * l / SEGMENT_INERTIA_DIVISOR)
        })
        .sum();
    Some((
        areal_kg_per_m2 * length,
        centre[0],
        centre[1],
        areal_kg_per_m2 * polar,
    ))
}

/// The surface stations from a wing-type deck output: elastic axis at the
/// shear centre (fallback: the project's shear-centre line), structural
/// mass shape, mass centre, gyration. `finish_kg_per_m2`: the areal mass
/// of the exterior finish on this surface (part of the mass shape: shells
/// and webs of the section plus the finish on its contour).
fn surface_stations(
    run: &DeckRun,
    deck: usize,
    geometry: &SurfaceGeometry,
    finish_kg_per_m2: f64,
    notes: &mut Vec<String>,
) -> Vec<Station> {
    let mut stations = Vec::new();
    let mut fallback = 0;
    for section in &run.output.sections {
        if !matches!(section.run, SectionRun::Wing) {
            continue;
        }
        let Some((stiffness, mass_shape)) = section_stiffness(section) else {
            continue;
        };
        let s = section
            .solution
            .as_ref()
            .expect("checked by section_stiffness");
        let chord = section.chord_m;
        if chord <= 0.0 || section.x_factor <= 0.0 {
            continue;
        }
        let (axis_x_m, axis_z_m) = match (s.shear_centre_x_cm, s.shear_centre_y_cm) {
            (Some(x), Some(z)) => (x / CM_PER_M, z / CM_PER_M),
            _ => {
                fallback += 1;
                // in the section plane like the computed ones
                let offset = geometry.shear_center_offset_at(section.position_m);
                (offset * section.x_factor, 0.0)
            }
        };
        // a massless section has no mass centre: it carries no mass, so
        // the offsets do not matter (0 = on the axis)
        let r_g = s.radius_of_gyration_cm.unwrap_or(0.0) / CM_PER_M;
        let structure = (
            mass_shape.max(0.0),
            s.mass_centre_x_cm.map_or(0.0, |x| x / CM_PER_M - axis_x_m),
            s.mass_centre_y_cm.map_or(0.0, |y| y / CM_PER_M - axis_z_m),
            mass_shape.max(0.0) * r_g * r_g,
        );
        // the finish adds mass only: the stiffness is the deck's
        let (mass, aft, up, inertia) = match finish_on_outline(&s.outline, finish_kg_per_m2) {
            Some((m, x, y, polar)) => combine(&[structure, (m, x - axis_x_m, y - axis_z_m, polar)]),
            None => structure,
        };
        stations.push(Station {
            coordinate_m: section.position_m,
            // the section lies normal to the beam axis: its x is the
            // streamwise one times the x_factor
            axis_chord_fraction: axis_x_m / (section.x_factor * chord),
            axis_height_m: axis_z_m,
            section: BeamSection {
                mass_kg_per_m: mass,
                torsional_inertia_kg_m: inertia,
                ..stiffness
            },
            mass_aft_m: aft,
            mass_up_m: up,
            deck,
        });
    }
    stations.sort_by(|a, b| a.coordinate_m.total_cmp(&b.coordinate_m));
    stations.dedup_by(|a, b| (a.coordinate_m - b.coordinate_m).abs() < MIRROR_TOLERANCE_M);
    if fallback > 0 {
        notes.push(format!(
            "{}: {fallback} Station(en) ohne Schubmittelpunkt, elastische Achse auf der Schubmittelpunktslinie der Eingabe",
            run.deck.deck_name
        ));
    }
    notes.extend(shear_note(&run.deck.deck_name, &stations));
    stations
}

/// Mass parts at a station: (mass per length, aft, up, inertia per length
/// about the own mass centre); combined into one mass with centre and
/// inertia about it (parallel axes).
fn combine(parts: &[(f64, f64, f64, f64)]) -> (f64, f64, f64, f64) {
    let mass: f64 = parts.iter().map(|p| p.0).sum();
    if mass <= 0.0 {
        return (0.0, 0.0, 0.0, 0.0);
    }
    let aft = parts.iter().map(|p| p.0 * p.1).sum::<f64>() / mass;
    let up = parts.iter().map(|p| p.0 * p.2).sum::<f64>() / mass;
    let inertia = parts
        .iter()
        .map(|p| p.3 + p.0 * ((p.1 - aft).powi(2) + (p.2 - up).powi(2)))
        .sum();
    (mass, aft, up, inertia)
}

/// Built beam of one lifting-surface half: node indices from root to tip.
struct SurfaceBeam {
    nodes: Vec<usize>,
}

/// Generator state.
#[derive(Default)]
struct Generator {
    model: Model,
    components: Vec<StickComponent>,
    /// Station and section origin of every node.
    node_info: Vec<(f64, Option<SectionSource>)>,
    /// Deck names of the runs (index = `Station::deck`).
    deck_names: Vec<String>,
    masses: Vec<StickMass>,
    notes: Vec<String>,
    /// Control-surface model of this build.
    surface_model: ControlSurfaceModel,
    /// Nodes of the parent beams at the supports of the surfaces.
    nodes_at_supports: bool,
    /// Half model with symmetric conditions (hinges on the plane locked).
    symmetric_half: bool,
    /// Half model with antisymmetric conditions (slides on the plane
    /// locked).
    antisymmetric_half: bool,
    control_surfaces: Vec<StickControlSurface>,
    hinges: Vec<StickHinge>,
    springs: Vec<StickSpring>,
    fittings: Vec<StickFitting>,
}

/// A control surface to be placed: its parent, index, geometry and the
/// parent's beam.
struct SurfacePlacement<'a> {
    parent: ParentComponent,
    index: usize,
    surface: &'a ControlSurface,
    frame: ParentFrame<'a>,
    /// +1 right (vertical tail: the plane), -1 left.
    side: f64,
    /// Nodes of the parent beam (masters of the hinges).
    parent_nodes: &'a [usize],
    /// Section stations of the parent (stiffness fallback of a surface
    /// without own sections).
    parent_stations: &'a [Station],
    /// 1/2 for a surface in the plane of symmetry of a half model.
    factor: f64,
    /// Up vector of the surface beam (as its parent's).
    up: [f64; 3],
}

impl SurfacePlacement<'_> {
    /// Global point at a station and chord fraction of the parent (chord
    /// plane), mirrored to the side.
    fn point(&self, y: f64, chord_fraction: f64) -> [f64; 3] {
        let mut p = self.frame.global_point(y, chord_fraction);
        p[1] *= self.side;
        p
    }
}

/// Can a control surface be modelled hinged (supports and a mass)?
fn hingeable(surface: &ControlSurface) -> bool {
    surface.mass.is_some_and(|m| m.mass_kg > 0.0) && Supports::of(surface).is_some()
}

/// Support and actuator stations of the control surfaces of a parent:
/// breaks of the parent grid, so that every support has its parent node.
/// None when they are not `wanted` (rigid control surfaces).
fn support_breaks(surfaces: &[ControlSurface], wanted: bool) -> Vec<f64> {
    surfaces
        .iter()
        .filter(|s| wanted && hingeable(s))
        .flat_map(|s| {
            let supports = Supports::of(s).map(|s| s.stations()).unwrap_or_default();
            let actuator = control::actuator_station(s);
            supports.into_iter().chain(actuator)
        })
        .collect()
}

/// Gauss integral over one element of a linear quantity product:
/// INT_0^1 f(t) dt with the 4-point rule (exact to degree 7).
fn gauss(f: impl Fn(f64) -> f64) -> f64 {
    modal::beam::GAUSS_POINTS_4
        .iter()
        .map(|&(xi, w)| w * f(xi))
        .sum()
}

/// Component of `v` normal to the unit vector `axis`.
fn normal_part(v: [f64; 3], axis: [f64; 3]) -> [f64; 3] {
    let along = modal::beam::dot(v, axis);
    std::array::from_fn(|i| v[i] - along * axis[i])
}

/// Suffix of the point-mass name of a mass balance (after the surface's
/// label; the GUI translates it).
pub const MASS_BALANCE_SUFFIX: &str = "Massenausgleich";

/// Static balance from the static moment [kg m].
fn static_balance(moment_kg_m: f64) -> StaticBalance {
    if moment_kg_m > STATIC_BALANCE_TOLERANCE_KG_M {
        StaticBalance::Underbalanced
    } else if moment_kg_m < -STATIC_BALANCE_TOLERANCE_KG_M {
        StaticBalance::Overbalanced
    } else {
        StaticBalance::Balanced
    }
}

impl Generator {
    fn add_node(
        &mut self,
        position: [f64; 3],
        component: StickComponent,
        station_m: f64,
        source: Option<SectionSource>,
    ) -> usize {
        self.components.push(component);
        self.node_info.push((station_m, source));
        self.model.add_node(position, component.index())
    }

    /// Point mass at the nearest node of `candidates` (global position).
    fn add_point_mass(&mut self, name: &str, mass: f64, at: [f64; 3], candidates: &[usize]) {
        self.add_point_mass_with_inertia(name, mass, at, [[0.0; 3]; 3], candidates);
    }

    /// Point mass with an inertia tensor about its own centre of gravity
    /// (global axes) at the nearest node of `candidates`.
    fn add_point_mass_with_inertia(
        &mut self,
        name: &str,
        mass: f64,
        at: [f64; 3],
        inertia: [[f64; 3]; 3],
        candidates: &[usize],
    ) {
        if mass <= 0.0 || candidates.is_empty() {
            return;
        }
        let node = *candidates
            .iter()
            .min_by(|&&a, &&b| {
                let d = |n: usize| {
                    let p = self.model.nodes[n].position_m;
                    modal::beam::dot(modal::beam::sub(at, p), modal::beam::sub(at, p))
                };
                d(a).total_cmp(&d(b))
            })
            .expect("candidates not empty");
        let offset = modal::beam::sub(at, self.model.nodes[node].position_m);
        self.model.point_masses.push(PointMass {
            node,
            name: name.into(),
            mass_kg: mass,
            offset_m: offset,
            inertia_kg_m2: inertia,
        });
        self.masses.push(StickMass {
            name: name.into(),
            mass_kg: mass,
            node,
            position_m: at,
            offset_m: offset,
            inertia_kg_m2: inertia,
        });
    }

    /// Beam of a lifting surface (one half, side = +1 right, -1 left).
    /// `distributed_kg` is the structural mass of both halves; `fuel` the
    /// fuel mass of both halves (wing only).
    #[allow(clippy::too_many_arguments)]
    fn surface_beam(
        &mut self,
        component: StickComponent,
        geometry: &SurfaceGeometry,
        stations: &[Station],
        distributed_kg: f64,
        fuel: Option<(&FuelTank, f64)>,
        tank: Option<&FuelTank>,
        side: f64,
        root_node: Option<usize>,
        extra_breaks: &[f64],
        carry_through_y: Option<f64>,
    ) -> SurfaceBeam {
        // Tail, canard, V-tail: beam axis, section axes and mass offsets in
        // the plane of the panel. The wing keeps its nodes at the projected
        // span stations with the global z axis as reference (joined to the
        // carry-through box at y = const): its small dihedral turns the
        // section axes only by dihedral times sweep.
        let in_panel = component == StickComponent::HorizontalTail;
        let up = if in_panel {
            geometry.panel_normal(side)
        } else {
            GLOBAL_UP
        };
        // the tank ends are nodes (the same mesh in every mass case), so
        // that the fuel, which starts and ends with a jump, is integrated
        // exactly; the hinges of hinged control surfaces too; the fuselage
        // side (end of the carry-through box) too
        let mut breaks: Vec<f64> = stations.iter().map(|s| s.coordinate_m).collect();
        breaks.extend(tank.iter().flat_map(|t| [t.y_start_m, t.y_end_m]));
        breaks.extend_from_slice(extra_breaks);
        breaks.extend(carry_through_y);
        let ys = grid(0.0, geometry.half_span_m, &breaks);
        // the carry-through box between the fuselage sides: the root
        // section on its elements
        let in_box = |mid: f64| carry_through_y.is_some_and(|y| mid < y);
        // structural mass scale: INT shape dy over one half = distributed/2
        let shape_integral: f64 = ys
            .windows(2)
            .map(|w| {
                let mass = |y: f64| {
                    let at = if in_box(0.5 * (w[0] + w[1])) { 0.0 } else { y };
                    station_at(stations, at).section.mass_kg_per_m
                };
                0.5 * (mass(w[0]) + mass(w[1])) * (w[1] - w[0])
            })
            .sum();
        let scale = if shape_integral > 0.0 {
            0.5 * distributed_kg / shape_integral
        } else {
            0.0
        };
        // the BALL shape, scaled back to the exact fuel mass (the card
        // values are rounded)
        let fuel_line = fuel.map(|(tank, fuel_kg)| {
            let (m0, m1) = super::build::fuel_distribution(tank, geometry, fuel_kg);
            let per_side = 0.5 * (m0 + m1) * (tank.y_end_m - tank.y_start_m);
            let exact = if per_side > 0.0 {
                0.5 * fuel_kg / per_side
            } else {
                0.0
            };
            (*tank, m0 * exact, m1 * exact)
        });
        // mass centre from aft (global x) and height in the section
        let offset_of = |aft: f64, height: f64| [aft, height * up[1], height * up[2]];
        let mut nodes = Vec::with_capacity(ys.len());
        // per node: the section without and with fuel
        let mut node_stations = Vec::with_capacity(ys.len());
        for (k, &y) in ys.iter().enumerate() {
            let st = station_at(stations, y);
            let (chord, _) = geometry.chord_at(y);
            let point = if in_panel {
                // both halves meet on y = 0 and mirror exactly
                let p = geometry.axis_point(y, st.axis_chord_fraction, st.axis_height_m);
                [p[0], side * p[1], p[2]]
            } else {
                // the node sits at the span station itself (the dihedral
                // tilt of the section would shift it laterally by
                // z sin(Gamma)), so that the halves meet on y = 0
                let p = geometry.global_point(y, st.axis_chord_fraction, st.axis_height_m);
                [p[0], side * y, p[2]]
            };
            let node = match (k, root_node) {
                (0, Some(root)) => root,
                _ => {
                    let source = section_source(stations, y, &self.deck_names);
                    self.add_node(point, component, y, Some(source))
                }
            };
            // structure (scaled shape) and fuel
            let structure = st.section.mass_kg_per_m * scale;
            let mut parts = vec![(
                structure,
                st.mass_aft_m,
                st.mass_up_m,
                st.section.torsional_inertia_kg_m * scale,
            )];
            let at_node = |parts: &[(f64, f64, f64, f64)]| {
                let (mass, aft, up, inertia) = combine(parts);
                let mut section = st.section;
                section.mass_kg_per_m = mass;
                section.torsional_inertia_kg_m = inertia;
                (section, offset_of(aft, up))
            };
            let dry = at_node(&parts);
            if let Some((tank, m0, m1)) = fuel_line {
                if y >= tank.y_start_m && y <= tank.y_end_m && tank.y_end_m > tank.y_start_m {
                    let t = (y - tank.y_start_m) / (tank.y_end_m - tank.y_start_m);
                    let fuel_aft = (tank.cg_chord_fraction - st.axis_chord_fraction) * chord;
                    parts.push((lerp(m0, m1, t), fuel_aft, -st.axis_height_m, 0.0));
                }
            }
            nodes.push(node);
            node_stations.push((dry, at_node(&parts)));
        }
        for k in 0..nodes.len() - 1 {
            let (a, b) = (nodes[k], nodes[k + 1]);
            let (pa, pb) = (
                self.model.nodes[a].position_m,
                self.model.nodes[b].position_m,
            );
            let Some((axes, length)) = modal::beam::local_axes(pa, pb, up) else {
                continue;
            };
            // the distributions are per span station y; the beam runs along
            // the elastic axis (sweep, dihedral of a projected span): mass
            // per beam length = per y times dy/ds
            let per_length = (ys[k + 1] - ys[k]) / length;
            let localize = |(section, offset): (BeamSection, [f64; 3])| BeamSection {
                ei_12_n_m2: local_product(section.ei_12_n_m2, &axes, SECTION_AFT, up),
                mass_offset_y_m: modal::beam::dot(offset, axes[1]),
                mass_offset_z_m: modal::beam::dot(offset, axes[2]),
                mass_kg_per_m: section.mass_kg_per_m * per_length,
                torsional_inertia_kg_m: section.torsional_inertia_kg_m * per_length,
                ..section
            };
            // fuel only on the elements inside the tank (both ends with it)
            let mid = 0.5 * (ys[k] + ys[k + 1]);
            let wet =
                fuel_line.is_some_and(|(tank, _, _)| mid > tank.y_start_m && mid < tank.y_end_m);
            // inside the box both ends take the root node's section
            let pick = |n: usize| {
                let n = if in_box(mid) { 0 } else { n };
                if wet {
                    node_stations[n].1
                } else {
                    node_stations[n].0
                }
            };
            self.model.beams.push(BeamElement {
                node_a: a,
                node_b: b,
                up,
                section_a: localize(pick(k)),
                section_b: localize(pick(k + 1)),
            });
        }
        SurfaceBeam { nodes }
    }

    /// The mass items of the breakdown carried by one component, as point
    /// masses: a mirrored item on every modelled side (mass and inertia
    /// per side), any other with `half_factor` of its mass. `beams`: the
    /// candidate nodes per side (+1 right, -1 left).
    fn add_items(
        &mut self,
        items: &[(MassItem, f64, [f64; 3])],
        beams: &[(f64, Vec<usize>)],
        half_factor: f64,
    ) {
        for (item, mass, position) in items {
            let inertia = super::masses::item_inertia(item, *mass);
            let label = item.label.clone().unwrap_or_else(|| item.name.clone());
            if item.mirrored {
                for (side, nodes) in beams {
                    let at = [position[0], side * position[1], position[2]];
                    let tensor = if *side > 0.0 {
                        inertia
                    } else {
                        super::masses::mirror_inertia(inertia)
                    };
                    self.add_point_mass_with_inertia(&label, *mass, at, tensor, nodes);
                }
            } else {
                let side = if position[1] < 0.0 { -1.0 } else { 1.0 };
                let nodes = beams
                    .iter()
                    .find(|(s, _)| *s == side)
                    .or(beams.first())
                    .map(|b| b.1.as_slice())
                    .unwrap_or(&[]);
                let tensor = inertia.map(|row| row.map(|v| v * half_factor));
                self.add_point_mass_with_inertia(
                    &label,
                    half_factor * mass,
                    *position,
                    tensor,
                    nodes,
                );
            }
        }
    }
}

impl Generator {
    /// Beam of the vertical tail along its elastic axis from the root (a
    /// node of its own, joined rigidly to the fuselage or the wing tip by
    /// the caller) to the tip; `side` -1 mirrors a wing-tip fin to the left. Local axes: e_x up the fin, e_z the
    /// profile normal (global -y, [`VerticalTailGeometry::global_point_normal`]),
    /// so the flapwise stiffness (EI about the chord axis) is the lateral
    /// bending of the fin. `distributed_kg`: structural mass of the fin
    /// (without the rudder); `stiffness_factor` 1/2 in a half model (the
    /// fin lies in the plane of symmetry, as the fuselage). The rudder and
    /// its mass balance are point masses on the fin nodes.
    #[allow(clippy::too_many_arguments)]
    fn fin_beam(
        &mut self,
        fin: &VerticalTail,
        placement: &VerticalTailGeometry,
        side: f64,
        stations: &[Station],
        distributed_kg: f64,
        stiffness_factor: f64,
        extra_breaks: &[f64],
    ) -> SurfaceBeam {
        let mut breaks: Vec<f64> = stations.iter().map(|s| s.coordinate_m).collect();
        breaks.extend_from_slice(extra_breaks);
        let hs = grid(0.0, fin.height_m, &breaks);
        let shape_integral: f64 = hs
            .windows(2)
            .map(|w| {
                0.5 * (station_at(stations, w[0]).section.mass_kg_per_m
                    + station_at(stations, w[1]).section.mass_kg_per_m)
                    * (w[1] - w[0])
            })
            .sum();
        let scale = if shape_integral > 0.0 {
            distributed_kg / shape_integral
        } else {
            0.0
        };
        let normal = placement.frame.normal();
        let up = [0.0, side * normal[1], normal[2]];
        let mut nodes = Vec::with_capacity(hs.len());
        let mut node_stations = Vec::with_capacity(hs.len());
        for &h in &hs {
            let st = station_at(stations, h);
            let mut point =
                placement.global_point_normal(fin, h, st.axis_chord_fraction, st.axis_height_m);
            // the beam lies in the plane of symmetry (the shear centre of a
            // symmetric fin section is on the chord)
            if fin.wing_tips().is_none() {
                point[1] = 0.0;
            }
            point[1] *= side;
            let source = section_source(stations, h, &self.deck_names);
            nodes.push(self.add_node(point, StickComponent::VerticalTail, h, Some(source)));
            let mut section = st.section;
            section.scale_stiffness(stiffness_factor);
            section.mass_kg_per_m *= scale;
            section.torsional_inertia_kg_m *= scale;
            // mass centre: aft along x, "up" along the profile normal (-y)
            node_stations.push((
                section,
                [st.mass_aft_m, st.mass_up_m * up[1], st.mass_up_m * up[2]],
            ));
        }
        for k in 0..nodes.len().saturating_sub(1) {
            let (a, b) = (nodes[k], nodes[k + 1]);
            let (pa, pb) = (
                self.model.nodes[a].position_m,
                self.model.nodes[b].position_m,
            );
            let Some((axes, length)) = modal::beam::local_axes(pa, pb, up) else {
                continue;
            };
            // distributions per height; mass per beam length = per height
            // times dh/ds (tip leading-edge sweep of the elastic axis)
            let per_length = (hs[k + 1] - hs[k]).abs() / length;
            let localize = |(section, offset): (BeamSection, [f64; 3])| BeamSection {
                ei_12_n_m2: local_product(section.ei_12_n_m2, &axes, SECTION_AFT, up),
                mass_offset_y_m: modal::beam::dot(offset, axes[1]),
                mass_offset_z_m: modal::beam::dot(offset, axes[2]),
                mass_kg_per_m: section.mass_kg_per_m * per_length,
                torsional_inertia_kg_m: section.torsional_inertia_kg_m * per_length,
                ..section
            };
            self.model.beams.push(BeamElement {
                node_a: a,
                node_b: b,
                up,
                section_a: localize(node_stations[k]),
                section_b: localize(node_stations[k + 1]),
            });
        }
        SurfaceBeam { nodes }
    }
}

impl Generator {
    /// The control surfaces of a lifting-surface half (`results`: the
    /// control-surface analysis with the surface sections).
    #[allow(clippy::too_many_arguments)]
    fn lifting_control_surfaces(
        &mut self,
        parent: ParentComponent,
        surface: &LiftingSurface,
        geometry: &SurfaceGeometry,
        side: f64,
        nodes: &[usize],
        stations: &[Station],
        results: &[control::SurfaceResult],
    ) {
        for (index, cs) in surface.control_surfaces.iter().enumerate() {
            let placement = SurfacePlacement {
                parent,
                index,
                surface: cs,
                frame: ParentFrame::Lifting(geometry),
                side,
                parent_nodes: nodes,
                parent_stations: stations,
                factor: 1.0,
                // in the plane of its parent panel (as the parent beam)
                up: match parent {
                    ParentComponent::HorizontalTail => geometry.panel_normal(side),
                    _ => GLOBAL_UP,
                },
            };
            self.place_control_surface(&placement, results, true);
        }
    }

    /// The rudders of the fin (`factor` 1/2 in a half model); `hinged`:
    /// on a fin beam (false: rigid masses on the fuselage).
    #[allow(clippy::too_many_arguments)]
    fn fin_control_surfaces(
        &mut self,
        fin: &VerticalTail,
        placement: &VerticalTailGeometry,
        side: f64,
        nodes: &[usize],
        stations: &[Station],
        factor: f64,
        results: &[control::SurfaceResult],
        hinged: bool,
    ) {
        let normal = placement.frame.normal();
        for (index, cs) in fin.control_surfaces.iter().enumerate() {
            let placement = SurfacePlacement {
                parent: ParentComponent::VerticalTail,
                index,
                surface: cs,
                frame: ParentFrame::Fin(fin, placement),
                side,
                parent_nodes: nodes,
                parent_stations: stations,
                factor,
                up: [0.0, side * normal[1], normal[2]],
            };
            self.place_control_surface(&placement, results, hinged);
        }
    }

    /// One control surface: a hinged beam (hinged model with two hinges
    /// and a mass) or rigid point masses on the parent nodes.
    fn place_control_surface(
        &mut self,
        p: &SurfacePlacement,
        results: &[control::SurfaceResult],
        allow_hinged: bool,
    ) {
        let cs = p.surface;
        let component = StickComponent::of_surface(control::kind(p.parent, cs));
        let label = cs.label.clone().unwrap_or_else(|| cs.name.clone());
        if self.surface_model == ControlSurfaceModel::Hinged && allow_hinged {
            if hingeable(cs) {
                let result = results
                    .iter()
                    .find(|r| r.parent == p.parent && r.index == p.index);
                self.hinged_surface(p, component, &label, result);
                return;
            }
            if p.side > 0.0 {
                self.notes.push(format!(
                    "{label}: ohne Lagerung und Masse starr als Punktmassen am Mutterbauteil"
                ));
            }
        }
        self.rigid_surface(p, component, &label);
    }

    /// Hinge axis of a surface: through the hinge points (else the ends)
    /// on the hinge line.
    fn hinge_axis(p: &SurfacePlacement) -> [f64; 3] {
        let cs = p.surface;
        let hf = |y: f64| control::hinge_line_fraction(cs, &p.frame, y);
        let supports = Supports::of(cs).map(|s| s.stations()).unwrap_or_default();
        let a = supports.first().copied().unwrap_or(cs.y_start_m);
        let b = supports.last().copied().unwrap_or(cs.y_end_m);
        let d = modal::beam::sub(p.point(b, hf(b)), p.point(a, hf(a)));
        let length = modal::beam::dot(d, d).sqrt();
        if length > 0.0 {
            d.map(|v| v / length)
        } else {
            [0.0, p.side, 0.0]
        }
    }

    /// Mass balance of a surface as a point mass at the nearest of `nodes`;
    /// returns its mass as placed and its position relative to the hinge
    /// line at its station.
    fn mass_balance(&mut self, p: &SurfacePlacement, nodes: &[usize]) -> Option<(f64, [f64; 3])> {
        let cs = p.surface;
        let balance = cs.mass_balance?;
        let hf = control::hinge_line_fraction(cs, &p.frame, balance.y_m);
        let chord = p.frame.chord_at(balance.y_m);
        let fraction = if chord > 0.0 {
            hf - balance.ahead_of_hinge_m / chord
        } else {
            hf
        };
        let at = p.point(balance.y_m, fraction);
        let before = self.model.point_masses.len();
        self.add_point_mass(
            &format!(
                "{} {MASS_BALANCE_SUFFIX}",
                cs.label.as_deref().unwrap_or(&cs.name)
            ),
            p.factor * balance.mass_kg,
            at,
            nodes,
        );
        let added = self.model.point_masses.get(before)?;
        Some((
            added.mass_kg,
            modal::beam::sub(at, p.point(balance.y_m, hf)),
        ))
    }

    /// The surface mass and its mass balance as rigid point masses on the
    /// parent nodes (mass ∝ surface chord, centre of gravity
    /// `cg_chord_fraction` behind the hinge line).
    fn rigid_surface(&mut self, p: &SurfacePlacement, component: StickComponent, label: &str) {
        let cs = p.surface;
        let hf = |y: f64| control::hinge_line_fraction(cs, &p.frame, y);
        let axis = Self::hinge_axis(p);
        let (mut moment, mut inertia, mut surface_kg) = (0.0, 0.0, 0.0);
        if let Some(mass) = cs.mass {
            let ys = grid(cs.y_start_m, cs.y_end_m, &[]);
            let chord_of = |y: f64| p.frame.chord_at(y) * cs.chord_ratio(y, p.frame.chord_at(y));
            let total: f64 = ys
                .windows(2)
                .map(|w| 0.5 * (chord_of(w[0]) + chord_of(w[1])) * (w[1] - w[0]))
                .sum();
            if total > 0.0 {
                let fraction = |y: f64| hf(y) + mass.cg_chord_fraction * (1.0 - hf(y));
                for w in ys.windows(2) {
                    let piece = p.factor
                        * mass.mass_kg
                        * 0.5
                        * (chord_of(w[0]) + chord_of(w[1]))
                        * (w[1] - w[0])
                        / total;
                    let y = 0.5 * (w[0] + w[1]);
                    let at = p.point(y, fraction(y));
                    self.add_point_mass(&cs.name, piece, at, p.parent_nodes);
                    let r = normal_part(modal::beam::sub(at, p.point(y, hf(y))), axis);
                    let d = modal::beam::dot(r, r).sqrt();
                    moment += piece * d;
                    inertia += piece * d * d;
                    surface_kg += piece;
                }
            }
        }
        let mut balance_kg = 0.0;
        if let Some((m, arm)) = self.mass_balance(p, p.parent_nodes) {
            let r = normal_part(arm, axis);
            let d = modal::beam::dot(r, r).sqrt();
            moment -= m * d;
            inertia += m * d * d;
            balance_kg = m;
        }
        self.control_surfaces.push(StickControlSurface {
            name: cs.name.clone(),
            label: label.into(),
            component,
            side: p.side,
            hinged: false,
            nodes: Vec::new(),
            trailing_edge_offsets_m: Vec::new(),
            mass_kg: surface_kg,
            mass_balance_kg: balance_kg,
            static_moment_kg_m: moment,
            static_balance: static_balance(moment),
            hinge_inertia_kg_m2: inertia,
            actuator_stiffness_n_m_per_rad: None,
            uncoupled_rotation_frequency_hz: None,
        });
    }

    /// The nearest node of `candidates` to a point.
    fn nearest_node(&self, at: [f64; 3], candidates: &[usize]) -> Option<usize> {
        candidates.iter().copied().min_by(|&a, &b| {
            let d = |n: usize| {
                let r = modal::beam::sub(at, self.model.nodes[n].position_m);
                modal::beam::dot(r, r)
            };
            d(a).total_cmp(&d(b))
        })
    }

    /// A hinged control surface: a beam of its own on the hinge line with
    /// the surface sections' stiffness (else the parent's, noted), mass ∝
    /// surface chord at `cg_chord_fraction` behind the hinge line (mass
    /// offset of the beam), the mass balance as a point mass; joined at the
    /// spherical hinges to the nearest parent node by the translations only
    /// (all but the inner one sliding along the axis), every rotation
    /// released (tracks: the rotation about the axis held); the rotation about the hinge axis held at the actuator
    /// station by the actuator spring (or locked: that rotation only).
    fn hinged_surface(
        &mut self,
        p: &SurfacePlacement,
        component: StickComponent,
        label: &str,
        result: Option<&control::SurfaceResult>,
    ) {
        let cs = p.surface;
        let Some(mass) = cs.mass else { return };
        let Some(supports) = Supports::of(cs) else {
            return;
        };
        let hinges = supports.stations();
        let on_tracks = supports.hold_rotation();
        let actuator_y = control::actuator_station(cs).unwrap_or(hinges[0]);
        let hf = |y: f64| control::hinge_line_fraction(cs, &p.frame, y);
        // stiffness stations: the surface's own sections
        let mut own = Vec::new();
        if let Some(r) = result {
            let deck = self.deck_names.len();
            for (i, (station, section)) in r.stations.iter().zip(&r.sections).enumerate() {
                let out = crate::output::json::section_output(i, section);
                if let Some((stiffness, _)) = section_stiffness(&out) {
                    own.push(Station {
                        coordinate_m: station.y_m,
                        axis_chord_fraction: hf(station.y_m),
                        axis_height_m: 0.0,
                        section: stiffness,
                        mass_aft_m: 0.0,
                        mass_up_m: 0.0,
                        deck,
                    });
                }
            }
            if !own.is_empty() {
                self.deck_names.push(format!("{label} (Ruderquerschnitte)"));
                if p.side > 0.0 {
                    self.notes.extend(shear_note(label, &own));
                }
            }
        }
        own.sort_by(|a, b| a.coordinate_m.total_cmp(&b.coordinate_m));
        own.dedup_by(|a, b| (a.coordinate_m - b.coordinate_m).abs() < MIRROR_TOLERANCE_M);
        let stations: Vec<Station> = if own.is_empty() {
            if p.side > 0.0 {
                self.notes.push(format!(
                    "{label}: keine gerechneten Ruderquerschnitte, Steifigkeit des Mutterbauteils angenommen"
                ));
            }
            p.parent_stations.to_vec()
        } else {
            own
        };
        if stations.is_empty() {
            return;
        }
        let mut breaks = hinges.clone();
        breaks.push(actuator_y);
        breaks.extend(cs.mass_balance.map(|b| b.y_m));
        breaks.extend(stations.iter().map(|s| s.coordinate_m));
        let ys = grid(cs.y_start_m, cs.y_end_m, &breaks);
        let chord_of = |y: f64| (1.0 - hf(y)) * p.frame.chord_at(y);
        let total: f64 = ys
            .windows(2)
            .map(|w| 0.5 * (chord_of(w[0]) + chord_of(w[1])) * (w[1] - w[0]))
            .sum();
        if total <= 0.0 {
            return;
        }
        let per_station = |y: f64| p.factor * mass.mass_kg * chord_of(y) / total;
        let cg_fraction = |y: f64| hf(y) + mass.cg_chord_fraction * (1.0 - hf(y));
        let offset = |y: f64| modal::beam::sub(p.point(y, cg_fraction(y)), p.point(y, hf(y)));
        let nodes: Vec<usize> = ys
            .iter()
            .map(|&y| {
                let source = section_source(&stations, y, &self.deck_names);
                self.add_node(p.point(y, hf(y)), component, y, Some(source))
            })
            .collect();
        let stiffness_at = |y: f64| {
            let mut s = station_at(&stations, y).section;
            s.scale_stiffness(p.factor);
            BeamSection {
                mass_kg_per_m: 0.0,
                torsional_inertia_kg_m: 0.0,
                mass_offset_y_m: 0.0,
                mass_offset_z_m: 0.0,
                ..s
            }
        };
        let (mut moment, mut inertia) = (0.0, 0.0);
        for k in 0..nodes.len().saturating_sub(1) {
            let (a, b) = (nodes[k], nodes[k + 1]);
            let (pa, pb) = (
                self.model.nodes[a].position_m,
                self.model.nodes[b].position_m,
            );
            let Some((axes, length)) = modal::beam::local_axes(pa, pb, p.up) else {
                continue;
            };
            let dy = ys[k + 1] - ys[k];
            let per_length = dy.abs() / length;
            let end = |y: f64| {
                let stiffness = stiffness_at(y);
                BeamSection {
                    ei_12_n_m2: local_product(stiffness.ei_12_n_m2, &axes, SECTION_AFT, p.up),
                    mass_kg_per_m: per_station(y) * per_length,
                    mass_offset_y_m: modal::beam::dot(offset(y), axes[1]),
                    mass_offset_z_m: modal::beam::dot(offset(y), axes[2]),
                    ..stiffness
                }
            };
            let (sa, sb) = (end(ys[k]), end(ys[k + 1]));
            // static moment and inertia about the beam axis (the hinge line)
            let arm = |t: f64| {
                let s = BeamSection::lerp(&sa, &sb, t);
                (s.mass_offset_y_m.powi(2) + s.mass_offset_z_m.powi(2)).sqrt()
            };
            let m = |t: f64| lerp(per_station(ys[k]), per_station(ys[k + 1]), t);
            moment += dy * gauss(|t| m(t) * arm(t));
            inertia += dy * gauss(|t| m(t) * arm(t).powi(2));
            self.model.beams.push(BeamElement {
                node_a: a,
                node_b: b,
                up: p.up,
                section_a: sa,
                section_b: sb,
            });
        }
        let axis = {
            let node_at = |y: f64| {
                let i = (0..ys.len())
                    .min_by(|&i, &j| (ys[i] - y).abs().total_cmp(&(ys[j] - y).abs()))
                    .expect("grid not empty");
                nodes[i]
            };
            let (h0, h1) = (node_at(hinges[0]), node_at(hinges[hinges.len() - 1]));
            let d = modal::beam::sub(
                self.model.nodes[h1].position_m,
                self.model.nodes[h0].position_m,
            );
            let l = modal::beam::dot(d, d).sqrt();
            if l > 0.0 {
                d.map(|v| v / l)
            } else {
                Self::hinge_axis(p)
            }
        };
        let mut balance_kg = 0.0;
        if let Some((m, r)) = self.mass_balance(p, &nodes) {
            let r = normal_part(r, axis);
            let d = modal::beam::dot(r, r).sqrt();
            moment -= m * d;
            inertia += m * d * d;
            balance_kg = m;
        }
        // hinges and actuator
        let node_at = |y: f64| {
            let i = (0..ys.len())
                .min_by(|&i, &j| (ys[i] - y).abs().total_cmp(&(ys[j] - y).abs()))
                .expect("grid not empty");
            nodes[i]
        };
        let actuator_node = node_at(actuator_y);
        let stiffness = cs
            .actuator_stiffness_n_m_per_rad
            .filter(|&k| k > 0.0 && !on_tracks)
            .map(|k| k * p.factor);
        // spherical hinges (forces only): the inner one (nearer the parent
        // root; rudder: the lower one) locates the surface axially, the
        // others slide along the axis; every rotation of the surface is
        // free at all of them, the one about the axis is held by the
        // actuator; tracks hold the rotation about the axis each
        let actuator_at_hinge = hinges.iter().any(|&h| node_at(h) == actuator_node);
        for (k, &h) in hinges.iter().enumerate() {
            let surface_node = node_at(h);
            let at = self.model.nodes[surface_node].position_m;
            let Some(parent_node) = self.nearest_node(at, p.parent_nodes) else {
                continue;
            };
            let on_plane = at[1].abs() < MIRROR_TOLERANCE_M;
            let sliding = k > 0;
            // a slide along an axis in the plane of symmetry is antisymmetric
            // motion only under symmetric conditions (u_x, u_z free)
            let axial_released = sliding && !(self.antisymmetric_half && on_plane);
            // a locked actuator at this hinge (only one hinge takes it)
            let locked = on_tracks
                || stiffness.is_none()
                    && surface_node == actuator_node
                    && hinges[..k].iter().all(|&o| node_at(o) != actuator_node);
            self.model.hinge_links.push(HingeLink {
                independent: parent_node,
                dependent: surface_node,
                axis,
                translation: if axial_released {
                    HingeTranslation::Sliding
                } else {
                    HingeTranslation::Located
                },
                axis_rotation_locked: locked,
            });
            self.hinges.push(StickHinge {
                parent_node,
                surface_node,
                axis,
                released: !(locked || (self.symmetric_half && on_plane)),
                axial_released,
            });
        }
        let at = self.model.nodes[actuator_node].position_m;
        if let Some(parent_node) = self.nearest_node(at, p.parent_nodes) {
            match stiffness {
                Some(k) => {
                    self.model.springs.push(RotationalSpring {
                        node_a: actuator_node,
                        node_b: parent_node,
                        axis,
                        stiffness_n_m_per_rad: k,
                    });
                    self.springs.push(StickSpring {
                        surface_node: actuator_node,
                        parent_node,
                        axis,
                        stiffness_n_m_per_rad: k,
                    });
                }
                // a locked actuator between the hinges: the rotation about
                // the axis only (the hinges carry the forces)
                None if !actuator_at_hinge && !on_tracks => {
                    self.model.hinge_links.push(HingeLink {
                        independent: parent_node,
                        dependent: actuator_node,
                        axis,
                        translation: HingeTranslation::Free,
                        axis_rotation_locked: true,
                    });
                }
                None => {}
            }
        }
        if stiffness.is_none() && !on_tracks && p.side > 0.0 {
            self.notes.push(format!(
                "{label}: keine Stellsystemsteifigkeit (actuator_stiffness_n_m_per_rad) angegeben, Stellsystem starr"
            ));
        }
        let trailing_edge_offsets_m = ys
            .iter()
            .map(|&y| modal::beam::sub(p.point(y, 1.0), p.point(y, hf(y))))
            .collect();
        self.control_surfaces.push(StickControlSurface {
            name: cs.name.clone(),
            label: label.into(),
            component,
            side: p.side,
            hinged: true,
            nodes,
            trailing_edge_offsets_m,
            mass_kg: p.factor * mass.mass_kg,
            mass_balance_kg: balance_kg,
            static_moment_kg_m: moment,
            static_balance: static_balance(moment),
            hinge_inertia_kg_m2: inertia,
            actuator_stiffness_n_m_per_rad: stiffness,
            uncoupled_rotation_frequency_hz: stiffness
                .filter(|_| inertia > 0.0)
                .map(|k| (k / inertia).sqrt() / (2.0 * std::f64::consts::PI)),
        });
    }
}

impl Generator {
    /// The vertical tail on its `carriers` (side, nodes): the fuselage, or
    /// the wing tip node of each side for wing-tip fins (`half_factor` 1:
    /// they do not lie in the plane of symmetry). With a computed fin deck a beam from the fin
    /// sections, its root joined rigidly to the nearest fuselage node, the
    /// fin mass (`mass_kg` minus the rudder) distributed with the section
    /// mass shape and the rudder as point masses on the fin; without a fin
    /// deck the rudder masses ride rigidly on the fuselage (and a note
    /// says so).
    #[allow(clippy::too_many_arguments)]
    fn vertical_tail(
        &mut self,
        fin: &VerticalTail,
        placement: &VerticalTailGeometry,
        geometry: Option<&SurfaceGeometry>,
        runs: &[DeckRun],
        carriers: &[(f64, Vec<usize>)],
        half_factor: f64,
        results: &[control::SurfaceResult],
        finish_kg_per_m2: f64,
    ) {
        let stations = match (geometry, deck_run(runs, ComponentKind::VerticalTail)) {
            (Some(geometry), Some((deck, run))) => {
                surface_stations(run, deck, geometry, finish_kg_per_m2, &mut self.notes)
            }
            _ => Vec::new(),
        };
        if stations.is_empty() {
            for (side, nodes) in carriers {
                self.fin_control_surfaces(
                    fin,
                    placement,
                    *side,
                    nodes,
                    &[],
                    half_factor,
                    results,
                    false,
                );
            }
            let note = if fin.wing_tips().is_some() {
                // the structure mass as a point mass on the tip
                let rest = fin.mass_kg.unwrap_or(0.0) - fin_control_surface_mass_kg(fin);
                for (side, nodes) in carriers {
                    let at = [
                        placement.mass_center_x_m,
                        side * placement.global_point(fin, placement.mac_height_m, 0.0)[1],
                        placement.mass_center_z_m,
                    ];
                    self.add_point_mass("Seitenleitwerk", rest.max(0.0), at, nodes);
                }
                "Seitenleitwerk: keine gerechneten Querschnitte; Flossen als Punktmassen starr an den Flügelspitzen".into()
            } else {
                "Seitenleitwerk: keine gerechneten Querschnitte; Rudermassen starr am Rumpf"
                    .to_string()
            };
            self.notes.push(note);
            return;
        }
        let rudder_kg = fin_control_surface_mass_kg(fin);
        let mass_kg = fin.mass_kg.unwrap_or(0.0);
        let distributed = mass_kg - rudder_kg;
        if fin.mass_kg.is_none() {
            self.notes.push(
                "Seitenleitwerk: keine Masse (mass_kg) angegeben; nur Steifigkeit und Rudermassen"
                    .into(),
            );
        } else if distributed < 0.0 {
            self.notes.push(format!(
                "Seitenleitwerk: Rudermassen ({rudder_kg:.1} kg) größer als die Leitwerksmasse ({mass_kg:.1} kg); verteilte Masse 0"
            ));
        }
        let breaks = support_breaks(&fin.control_surfaces, self.nodes_at_supports);
        for (side, carrier) in carriers {
            let beam = self.fin_beam(
                fin,
                placement,
                *side,
                &stations,
                half_factor * distributed.max(0.0),
                half_factor,
                &breaks,
            );
            self.fin_control_surfaces(
                fin,
                placement,
                *side,
                &beam.nodes,
                &stations,
                half_factor,
                results,
                true,
            );
            if let Some(&root) = beam.nodes.first() {
                let x = self.model.nodes[root].position_m[0];
                let nearest = carrier.iter().copied().min_by(|&a, &b| {
                    let d = |n: usize| (self.model.nodes[n].position_m[0] - x).abs();
                    d(a).total_cmp(&d(b))
                });
                if let Some(nearest) = nearest {
                    self.model.rigid_links.push(RigidLink {
                        independent: nearest,
                        dependent: root,
                    });
                }
            }
        }
        self.notes.push(format!(
            "Seitenleitwerk: Balken aus {} gerechneten Querschnitt(en), Wurzel starr {}",
            stations.len(),
            if fin.wing_tips().is_some() {
                "am Knoten der Flügelspitze (zwei Flossen)"
            } else {
                "am nächsten Rumpfknoten"
            }
        ));
    }
}

/// Rudder (control-surface) mass of the vertical tail [kg].
fn fin_control_surface_mass_kg(fin: &VerticalTail) -> f64 {
    fin.control_surfaces
        .iter()
        .filter_map(|c| c.mass.map(|m| m.mass_kg))
        .sum()
}

/// Control-surface mass of a lifting surface, both sides [kg] (part of the
/// component mass).
fn control_surface_mass_kg(surface: &LiftingSurface) -> f64 {
    2.0 * surface
        .control_surfaces
        .iter()
        .filter_map(|c| c.mass.map(|m| m.mass_kg))
        .sum::<f64>()
}

/// Fuselage stations from the fuselage segment decks (vertical runs).
fn fuselage_stations(runs: &[DeckRun]) -> Vec<Station> {
    let mut stations: Vec<Station> = runs
        .iter()
        .enumerate()
        .filter(|(_, r)| r.deck.kind == ComponentKind::FuselageSegment)
        .flat_map(|(deck, r)| r.output.sections.iter().map(move |s| (deck, s)))
        .filter(|(_, s)| matches!(s.run, SectionRun::FuselageVertical))
        .filter_map(|(deck, s)| {
            let (stiffness, _) = section_stiffness(s)?;
            // neutral axis (E-weighted centroid) above the section origin,
            // the fuselage axis of the height table
            let centroid_m = s.solution.as_ref()?.centroid_y_cm / CM_PER_M;
            Some(Station {
                coordinate_m: s.position_m,
                axis_chord_fraction: 0.0,
                axis_height_m: centroid_m,
                section: stiffness,
                mass_aft_m: 0.0,
                mass_up_m: 0.0,
                deck,
            })
        })
        .collect();
    stations.sort_by(|a, b| a.coordinate_m.total_cmp(&b.coordinate_m));
    stations.dedup_by(|a, b| (a.coordinate_m - b.coordinate_m).abs() < MIRROR_TOLERANCE_M);
    stations
}

/// Height z [m] of the fuselage beam at x: the neutral axis (E-weighted
/// centroid) of the computed fuselage sections, linear between them as
/// the stiffness; ahead of the first and behind the last computed section
/// the middle of the side outline shifted by the offset of that section
/// (constant continuation, so the beam follows the outline there, e.g.
/// the tail cone, without a jump). The section origin is the fuselage
/// axis of the height table (the RUMP contour heights are measured from
/// it). Without computed sections: the middle of the side outline.
fn fuselage_beam_z(fuselage: &Fuselage, stations: &[Station], x: f64) -> f64 {
    let outline_z = |x: f64| super::masses::fuselage_section(fuselage, x).2;
    let neutral_z = |s: &Station| {
        fuselage
            .height_at(s.coordinate_m)
            .map_or(0.0, |h| h.axis_z_m)
            + s.axis_height_m
    };
    let (Some(first), Some(last)) = (stations.first(), stations.last()) else {
        return outline_z(x);
    };
    if x <= first.coordinate_m {
        return outline_z(x) + neutral_z(first) - outline_z(first.coordinate_m);
    }
    if x >= last.coordinate_m {
        return outline_z(x) + neutral_z(last) - outline_z(last.coordinate_m);
    }
    stations
        .windows(2)
        .find(|w| w[0].coordinate_m <= x && x <= w[1].coordinate_m)
        .map_or_else(
            || outline_z(x),
            |w| {
                let span = w[1].coordinate_m - w[0].coordinate_m;
                let t = if span > 0.0 {
                    (x - w[0].coordinate_m) / span
                } else {
                    0.0
                };
                lerp(neutral_z(&w[0]), neutral_z(&w[1]), t)
            },
        )
}

/// The surface deck run of a kind and its index.
fn deck_run(runs: &[DeckRun], kind: ComponentKind) -> Option<(usize, &DeckRun)> {
    runs.iter().enumerate().find(|(_, r)| r.deck.kind == kind)
}

/// The stick model of a project with its computed decks.
pub struct StickModel {
    pub model: Model,
    /// Component of every node.
    pub components: Vec<StickComponent>,
    /// Station along the component [m] and section origin of every node.
    pub node_info: Vec<(f64, Option<SectionSource>)>,
    pub masses: Vec<StickMass>,
    /// The distributed fuselage mass [kg]: the fuselage structure of the
    /// mass breakdown plus its fuselage finish, else the remainder of the
    /// mass case.
    pub fuselage_mass_kg: Option<f64>,
    /// Name of the mass case.
    pub mass_case: String,
    pub notes: Vec<String>,
    /// Control-surface model used.
    pub control_surface_model: ControlSurfaceModel,
    /// Control surfaces (static moment, hinge inertia; hinged: nodes).
    pub control_surfaces: Vec<StickControlSurface>,
    pub hinges: Vec<StickHinge>,
    pub springs: Vec<StickSpring>,
    pub fittings: Vec<StickFitting>,
}

/// Build the stick model of a project with its computed decks.
pub fn build_model(
    built: &Built,
    runs: &[DeckRun],
    options: &ModesOptions,
) -> Result<StickModel, String> {
    let project = &built.project;
    let derived = &built.derived;
    let case_index = match &options.mass_case {
        Some(name) => project
            .mass_cases
            .iter()
            .position(|c| &c.name == name)
            .ok_or_else(|| format!("Massenfall \"{name}\" nicht vorhanden"))?,
        None => 0,
    };
    let mass_case = project
        .mass_cases
        .get(case_index)
        .ok_or("kein Massenfall im Projekt")?;
    let cg_x = derived.mass_cases[case_index].cg_x_m;
    let surface_model = options
        .control_surfaces
        .or(project.modes.as_ref().map(|m| m.control_surfaces))
        .unwrap_or_default();
    let mut g = Generator {
        deck_names: runs.iter().map(|r| r.deck.deck_name.clone()).collect(),
        surface_model,
        nodes_at_supports: options.nodes_at_supports
            || surface_model == ControlSurfaceModel::Hinged,
        symmetric_half: options.half == HalfModel::Symmetric,
        antisymmetric_half: options.half == HalfModel::Antisymmetric,
        ..Default::default()
    };
    let nodes_at_supports = g.nodes_at_supports;
    let breaks_of = |surfaces: &[ControlSurface]| support_breaks(surfaces, nodes_at_supports);
    g.model.mass_formulation = options.mass_formulation;
    let half = options.half != HalfModel::Full;
    let half_factor = if half { 0.5 } else { 1.0 };
    let sides: &[f64] = if half { &[1.0] } else { &[1.0, -1.0] };
    // mass items of the breakdown in this case: (item, mass per piece,
    // position); the vertical-tail items without the fin control surfaces
    // (placed at their own positions below)
    let breakdown = project.mass_breakdown.as_ref();
    let mut case_items: Vec<(MassItem, f64, [f64; 3])> = Vec::new();
    if let Some(b) = breakdown {
        let fin_surfaces = super::masses::fin_surfaces_in_items_kg(project, b);
        let fin_items: f64 = b
            .items
            .iter()
            .filter(|i| {
                i.category == MassCategory::Empty && i.attached_to == MassAttachment::VerticalTail
            })
            .map(|i| i.mass_kg * if i.mirrored { 2.0 } else { 1.0 })
            .sum();
        for item in &b.items {
            let mass = match item.category {
                MassCategory::Empty => item.mass_kg,
                _ => match mass_case.loading_kg.get(&item.name) {
                    Some(&m) => m,
                    None => continue,
                },
            };
            let mass = if item.attached_to == MassAttachment::VerticalTail
                && item.category == MassCategory::Empty
                && fin_items > 0.0
            {
                mass * (1.0 - fin_surfaces / fin_items)
            } else {
                mass
            };
            match super::masses::item_position(item, derived) {
                Some(p) => case_items.push((item.clone(), mass, p)),
                None => g.notes.push(format!(
                    "Massenposten {}: Lage unbekannt, nicht im Modell",
                    item.name
                )),
            }
        }
    }
    // the sill longerons of the breakdown: per piece a mirrored item with
    // the inertia of the cap as a slender cuboid along x
    if breakdown.is_some() {
        for piece in super::masses::sill_longeron_pieces(project) {
            let position = [
                0.5 * (piece.x_start_m + piece.x_end_m),
                piece.y_m,
                piece.z_m,
            ];
            let item = MassItem {
                name: format!(
                    "{}{}",
                    piece.cutout,
                    super::masses::SILL_LONGERON_ROW_SUFFIX
                ),
                label: Some(format!("Brüstungsgurt {}", piece.cutout)),
                category: MassCategory::Empty,
                mass_kg: 0.5 * piece.mass_kg,
                attached_to: MassAttachment::Fuselage,
                at: None,
                position: Some(ItemPosition {
                    x_m: position[0],
                    y_m: position[1],
                    z_m: position[2],
                }),
                mirrored: true,
                extended_position: None,
                inertia_kg_m2: None,
                inertia_box: Some(InertiaBox {
                    x_m: piece.x_end_m - piece.x_start_m,
                    y_m: 0.0,
                    z_m: piece.width_m,
                }),
                source: None,
                note: None,
            };
            case_items.push((item, 0.5 * piece.mass_kg, position));
        }
    }
    let items_on = |attachments: &[MassAttachment]| -> Vec<(MassItem, f64, [f64; 3])> {
        case_items
            .iter()
            .filter(|(i, _, _)| attachments.contains(&i.attached_to))
            .cloned()
            .collect()
    };

    // ---- wing ----
    let wing = &project.components.wing;
    let (wing_deck, wing_run) =
        deck_run(runs, ComponentKind::Wing).ok_or("Flügeldeck nicht gerechnet")?;
    let wing_stations = surface_stations(
        wing_run,
        wing_deck,
        &built.derived.wing,
        project.finish_areal_mass_kg_per_m2(MassAttachment::Wing),
        &mut g.notes,
    );
    if wing_stations.is_empty() {
        return Err("Flügel: keine gerechneten Querschnitte (STRT) mit Steifigkeiten".into());
    }
    let wing_cs_kg = control_surface_mass_kg(wing);
    let wing_distributed = wing.mass_kg - wing_cs_kg;
    if wing_distributed < 0.0 {
        g.notes.push(format!(
            "Flügel: Rudermassen ({wing_cs_kg:.1} kg) größer als die Flügelmasse ({:.1} kg); verteilte Masse 0",
            wing.mass_kg
        ));
    }
    let fuel = wing
        .fuel_tank
        .as_ref()
        .filter(|_| mass_case.fuel_kg > 0.0)
        .map(|tank| (tank, mass_case.fuel_kg));
    // wing carry-through: the box ends at the fuselage side (the main
    // fitting), fittings on the two spar frames
    let fitting_points = if project.components.fuselage.is_some() {
        super::carry_through::fitting_points(project, &derived.wing)
    } else {
        Vec::new()
    };
    let carry_through_y = fitting_points.iter().find(|f| f.main).map(|f| f.point_m[1]);
    let mut wing_root = None;
    let mut wing_beams = Vec::new();
    for &side in sides {
        let beam = g.surface_beam(
            StickComponent::Wing,
            &derived.wing,
            &wing_stations,
            wing_distributed.max(0.0),
            fuel,
            wing.fuel_tank.as_ref(),
            side,
            wing_root,
            &breaks_of(&wing.control_surfaces),
            carry_through_y,
        );
        wing_root = beam.nodes.first().copied();
        g.lifting_control_surfaces(
            ParentComponent::Wing,
            wing,
            &derived.wing,
            side,
            &beam.nodes,
            &wing_stations,
            &built.surfaces,
        );
        wing_beams.push((side, beam.nodes));
    }
    g.add_items(&items_on(&[MassAttachment::Wing]), &wing_beams, half_factor);
    // fins on the wing tips: rigidly on the tip node of each wing beam
    if let Some((fin, placement)) = project
        .components
        .vertical_tail
        .as_ref()
        .zip(derived.vertical_tail.as_ref())
        .filter(|(fin, _)| fin.wing_tips().is_some())
    {
        let tips: Vec<(f64, Vec<usize>)> = wing_beams
            .iter()
            .filter_map(|(side, nodes)| Some((*side, vec![*nodes.last()?])))
            .collect();
        g.vertical_tail(
            fin,
            placement,
            derived.vertical_tail_surface.as_ref(),
            runs,
            &tips,
            1.0,
            &built.surfaces,
            project.finish_areal_mass_kg_per_m2(MassAttachment::VerticalTail),
        );
    }
    let wing_root = wing_root.expect("the wing beam has nodes");

    // ---- horizontal tail ----
    let tail_name = project.horizontal_surface_role().label();
    let mut tail_root = None;
    if let (Some(surface), Some(geometry)) = (
        project.components.horizontal_tail.as_ref(),
        derived.horizontal_tail.as_ref(),
    ) {
        match deck_run(runs, ComponentKind::HorizontalTail) {
            Some((deck, run)) => {
                let stations = surface_stations(
                    run,
                    deck,
                    geometry,
                    project.finish_areal_mass_kg_per_m2(MassAttachment::HorizontalTail),
                    &mut g.notes,
                );
                if stations.is_empty() {
                    g.notes.push(format!(
                        "{tail_name}: keine gerechneten Querschnitte, nicht im Modell"
                    ));
                } else {
                    let cs_kg = control_surface_mass_kg(surface);
                    let mut tail_beams = Vec::new();
                    for &side in sides {
                        let beam = g.surface_beam(
                            StickComponent::HorizontalTail,
                            geometry,
                            &stations,
                            (surface.mass_kg - cs_kg).max(0.0),
                            None,
                            None,
                            side,
                            tail_root,
                            &breaks_of(&surface.control_surfaces),
                            None,
                        );
                        tail_root = beam.nodes.first().copied();
                        g.lifting_control_surfaces(
                            ParentComponent::HorizontalTail,
                            surface,
                            geometry,
                            side,
                            &beam.nodes,
                            &stations,
                            &built.surfaces,
                        );
                        tail_beams.push((side, beam.nodes));
                    }
                    g.add_items(
                        &items_on(&[MassAttachment::HorizontalTail]),
                        &tail_beams,
                        half_factor,
                    );
                }
            }
            None => g.notes.push(format!(
                "{tail_name}: Deck nicht gerechnet, nicht im Modell"
            )),
        }
    }

    // ---- fuselage ----
    let stations = fuselage_stations(runs);
    let fuselage = project
        .components
        .fuselage
        .as_ref()
        .filter(|_| !stations.is_empty());
    if project.components.fuselage.is_some() && fuselage.is_none() {
        g.notes
            .push("Rumpf: keine gerechneten Querschnitte, nicht im Modell".into());
    }
    let mut fuselage_nodes = Vec::new();
    let mut fuselage_outline = Vec::new();
    if let Some(fuselage) = fuselage {
        let (x_start, x_end) = fuselage.x_range_m().ok_or("Rumpf: keine Umrisstabellen")?;
        let mut breaks: Vec<f64> = stations.iter().map(|s| s.coordinate_m).collect();
        let mut junctions = if fitting_points.is_empty() {
            vec![g.model.nodes[wing_root].position_m[0]]
        } else {
            fitting_points.iter().map(|f| f.point_m[0]).collect()
        };
        if let Some(root) = tail_root {
            junctions.push(g.model.nodes[root].position_m[0]);
        }
        // the fin root on its shear-centre line (node of the junction)
        if let Some((fin, fraction)) = project
            .components
            .vertical_tail
            .as_ref()
            .filter(|fin| fin.wing_tips().is_none())
            .zip(built.derived.vertical_tail_surface.as_ref())
            .map(|(f, g)| (f, g.shear_center_offset_at(0.0) / g.chord_at(0.0).0))
        {
            let (chord, x_le) = fin.chord_at(0.0);
            let root_x = fin.placement.map_or(0.0, |p| p.root_leading_edge_x_m);
            junctions.push(root_x + x_le + fraction * chord);
        }
        // the start of the fuselage structure (firewall) is a node: the
        // shell mass begins there
        // (and so is its end ahead of the tail: engine compartment of a
        // pusher)
        if breakdown.is_some() {
            if let Some(range) = super::masses::fuselage_structure_range(project) {
                junctions.push(range.start_m);
                if fuselage
                    .x_range_m()
                    .is_some_and(|(_, tail)| range.end_m < tail)
                {
                    junctions.push(range.end_m);
                }
            }
        }
        // a junction next to a computed section rides on the section node
        // (no millimetre element, the section keeps its node)
        for x in junctions {
            if stations
                .iter()
                .all(|s| (s.coordinate_m - x).abs() >= MIN_BREAK_DISTANCE_M)
            {
                breaks.push(x);
            }
        }
        let xs = grid(x_start, x_end, &breaks);
        g.notes.push(format!(
            "Rumpf: Steifigkeiten aus {} Querschnitt(en) x = {:.2} … {:.2} m, davor/dahinter konstant fortgesetzt, dazwischen linear",
            stations.len(),
            stations[0].coordinate_m,
            stations[stations.len() - 1].coordinate_m
        ));
        g.notes.extend(shear_note("Rumpf", &stations));
        // open sections in a canopy cutout: GJ_eq of the side-wall couple
        let mut bays: Vec<(f64, f64)> = runs
            .iter()
            .filter(|r| r.deck.kind == ComponentKind::FuselageSegment)
            .flat_map(|r| r.output.sections.iter())
            .filter(|s| matches!(s.run, SectionRun::FuselageVertical))
            .filter_map(|s| {
                let w = s.solution.as_ref()?.cutout_walls.as_ref()?;
                Some((s.position_m, w.torsional_stiffness_n_m2))
            })
            .collect();
        bays.sort_by(|a, b| a.0.total_cmp(&b.0));
        if !bays.is_empty() {
            g.notes.push(format!(
                "Rumpf: offene Querschnitte im Ausschnitt ({}): Torsionssteifigkeit GJ_eq = b² L / (c_l + c_r), c = L³/(12 EI) + L/(G A) aus der Differenzbiegung der Seitenwände zwischen den Feldspanten statt Saint-Venant",
                bays.iter()
                    .map(|(x, gj)| format!("x = {x:.3} m: {gj:.3e} N m²"))
                    .collect::<Vec<_>>()
                    .join(", ")
            ));
        }
        for &x in &xs {
            // beam on the neutral axis of the computed sections; Ramanujan's
            // perimeter of the elliptic section; the shell mass stays at
            // the middle of the side outline (offset from the beam)
            let (perimeter, axes_squared, outline_z) = super::masses::fuselage_section(fuselage, x);
            let z = fuselage_beam_z(fuselage, &stations, x);
            fuselage_outline.push((
                perimeter,
                FUSELAGE_GYRATION_FACTOR * axes_squared,
                outline_z - z,
            ));
            let source = section_source(&stations, x, &g.deck_names);
            let node = g.add_node([x, 0.0, z], StickComponent::Fuselage, x, Some(source));
            fuselage_nodes.push(node);
        }
        for k in 0..xs.len() - 1 {
            let section = |x: f64| {
                let mut s = station_at(&stations, x).section;
                s.scale_stiffness(half_factor);
                // fuselage section x lateral (+y global), y up; local axes
                // e_x = +x, e_y = +y, e_z = +z: the product stays
                s
            };
            g.model.beams.push(BeamElement {
                node_a: fuselage_nodes[k],
                node_b: fuselage_nodes[k + 1],
                up: GLOBAL_UP,
                section_a: section(xs[k]),
                section_b: section(xs[k + 1]),
            });
        }
        // the wing on its fittings (carry-through), else its root rides on
        // the fuselage node at its x like the tail root
        let nearest_at = |g: &Generator, x: f64, candidates: &[usize]| -> usize {
            *candidates
                .iter()
                .min_by(|&&a, &&b| {
                    (g.model.nodes[a].position_m[0] - x)
                        .abs()
                        .total_cmp(&(g.model.nodes[b].position_m[0] - x).abs())
                })
                .expect("fuselage nodes")
        };
        let stiffness = |main: bool| {
            wing.carry_through.as_ref().and_then(|c| {
                if main {
                    c.main_fitting_stiffness_n_per_m
                } else {
                    c.rear_fitting_stiffness_n_per_m
                }
            })
        };
        let directions_of = wing
            .carry_through
            .clone()
            .unwrap_or_default()
            .fitting_directions();
        let letters = |d: &[super::model::FittingDirection]| -> String {
            d.iter().map(|a| a.letter()).collect()
        };
        let listed = |d: &[super::model::FittingDirection]| -> String {
            d.iter().map(|a| a.letter()).collect::<Vec<_>>().join(", ")
        };
        for (side, wing_nodes) in &wing_beams {
            for point in &fitting_points {
                // the node at the fuselage side (a break of the wing grid;
                // the nearest one if it merged with a section station)
                let Some(&box_node) = wing_nodes.iter().min_by(|&&a, &&b| {
                    let off = |n: usize| {
                        (g.model.nodes[n].position_m[1] - side * carry_through_y.unwrap_or(0.0))
                            .abs()
                    };
                    off(a).total_cmp(&off(b))
                }) else {
                    continue;
                };
                let fuselage_node = nearest_at(&g, point.point_m[0], &fuselage_nodes);
                let at = [point.point_m[0], side * point.point_m[1], point.point_m[2]];
                let axes = &directions_of[usize::from(!point.main)];
                let directions: Vec<[f64; 3]> = axes.iter().map(|a| a.unit()).collect();
                let label = letters(axes);
                g.model.fittings.push(modal::Fitting {
                    node_a: box_node,
                    node_b: fuselage_node,
                    point_m: at,
                    directions,
                    stiffness_n_per_m: stiffness(point.main),
                });
                g.fittings.push(StickFitting {
                    frame: point.frame.clone(),
                    box_node,
                    fuselage_node,
                    point_m: at,
                    directions: label,
                    stiffness_n_per_m: stiffness(point.main),
                });
            }
        }
        if !fitting_points.is_empty() {
            g.notes.push(format!(
                "Flügel-Durchgang: Kasten bis y = ±{:.3} m mit dem Wurzelquerschnitt, Beschläge an {} \
                 (Hauptholm {}; Hilfsholm {}; {})",
                carry_through_y.unwrap_or(0.0),
                fitting_points
                    .iter()
                    .map(|f| format!("{} x = {:.3} m", f.frame, f.point_m[0]))
                    .collect::<Vec<_>>()
                    .join(", "),
                listed(&directions_of[0]),
                listed(&directions_of[1]),
                if wing
                    .carry_through
                    .as_ref()
                    .is_some_and(|c| c.main_fitting_stiffness_n_per_m.is_some()
                        || c.rear_fitting_stiffness_n_per_m.is_some())
                {
                    "Federn"
                } else {
                    "starr"
                }
            ));
        }
        let wing_junction = fitting_points.is_empty().then_some(wing_root);
        for root in [wing_junction, tail_root].into_iter().flatten() {
            let x = g.model.nodes[root].position_m[0];
            let nearest = *fuselage_nodes
                .iter()
                .min_by(|&&a, &&b| {
                    (g.model.nodes[a].position_m[0] - x)
                        .abs()
                        .total_cmp(&(g.model.nodes[b].position_m[0] - x).abs())
                })
                .expect("fuselage nodes");
            g.model.rigid_links.push(RigidLink {
                independent: nearest,
                dependent: root,
            });
        }
        // mass items (breakdown) or the concentrated masses (regulation
        // input), and the rudder
        let fuselage_beams: Vec<(f64, Vec<usize>)> = sides
            .iter()
            .map(|&side| (side, fuselage_nodes.clone()))
            .collect();
        g.add_items(
            &items_on(&[MassAttachment::Fuselage, MassAttachment::VerticalTail]),
            &fuselage_beams,
            half_factor,
        );
        let concentrated = project
            .load_cases
            .regulation
            .as_ref()
            .filter(|_| breakdown.is_none())
            .map(|r| r.concentrated_masses.clone())
            .unwrap_or_default();
        for (i, c) in concentrated.iter().enumerate() {
            let path = format!("load_cases.regulation.concentrated_masses[{i}].at");
            let Ok(x) = derived.point_x_m(&c.at, &path) else {
                g.notes.push(format!(
                    "Einzelmasse {}: Lage unbekannt, nicht im Modell",
                    c.name
                ));
                continue;
            };
            let z = match &c.at {
                ValueRef::Name(name) => derived.points.get(name).map_or(0.0, |p| p.z_m),
                ValueRef::Value(_) => 0.0,
            };
            g.add_point_mass(
                &c.name,
                half_factor * c.mass_kg,
                [x, 0.0, z],
                &fuselage_nodes,
            );
        }
        if let Some((fin, placement)) = project
            .components
            .vertical_tail
            .as_ref()
            .zip(derived.vertical_tail.as_ref())
            .filter(|(fin, _)| fin.wing_tips().is_none())
        {
            g.vertical_tail(
                fin,
                placement,
                derived.vertical_tail_surface.as_ref(),
                runs,
                &[(1.0, fuselage_nodes.clone())],
                half_factor,
                &built.surfaces,
                project.finish_areal_mass_kg_per_m2(MassAttachment::VerticalTail),
            );
        }
    } else if tail_root.is_some() {
        g.notes.push(format!(
            "{tail_name} ohne Rumpf nicht verbunden: nicht im Modell"
        ));
        return Err(format!(
            "{tail_name} ohne Rumpf: keine Verbindung zum Flügel"
        ));
    }

    // ---- distributed fuselage mass: the fuselage structure of the mass
    // breakdown, else the remainder of the mass case ----
    let (placed, placed_cg) = g.model.mass_properties().map_err(|e| e.to_string())?;
    // breakdown: its fuselage structure, weighted to the CG required by an
    // entered empty CG (else proportional to the perimeter alone)
    let structure = derived.mass_breakdown.as_ref().map(|b| {
        (
            b.fuselage_structure_kg,
            b.fuselage_structure_target_x_m,
            b.fuselage_structure_cg_m.map_or(cg_x, |p| p[0]),
        )
    });
    let (remainder, remainder_x, ramp) = match structure {
        Some((kg, target, x)) => {
            if kg < 0.0 {
                g.notes.push(format!(
                    "Rumpfstruktur der Massenaufstellung negativ ({kg:.1} kg): nicht im Modell"
                ));
            }
            (
                half_factor * kg.max(0.0),
                target.unwrap_or(x),
                target.is_some(),
            )
        }
        None => {
            let target = half_factor * mass_case.mass_kg;
            let remainder = target - placed;
            if remainder < 0.0 {
                g.notes.push(format!(
                    "Massenfall {}: modellierte Massen ({:.1} kg) größer als die Gesamtmasse ({:.1} kg); keine Restmasse",
                    mass_case.name,
                    placed / half_factor,
                    mass_case.mass_kg
                ));
            }
            let remainder = remainder.max(0.0);
            let remainder_x = if remainder > 0.0 {
                (target * cg_x - placed * placed_cg[0]) / remainder
            } else {
                cg_x
            };
            (remainder, remainder_x, true)
        }
    };
    // the fuselage finish of the breakdown (distributed with the shell)
    let fuselage_finish_kg = derived
        .mass_breakdown
        .as_ref()
        .and_then(|b| b.finish.as_ref())
        .and_then(|f| f.components.iter().find(|c| c.component == "fuselage"))
        .map_or(0.0, |c| c.mass_kg);
    let structure_range = structure
        .is_some()
        .then(|| super::masses::fuselage_structure_range(project))
        .flatten();
    let mut fuselage_mass_kg = None;
    if !fuselage_nodes.is_empty() {
        let xs: Vec<f64> = fuselage_nodes
            .iter()
            .map(|&n| g.model.nodes[n].position_m[0])
            .collect();
        // the structure of the breakdown lies outside the engine
        // compartment (the engine group covers mount and cowling): zero
        // weight outside the nodes nearest to its range; the remainder of
        // a mass case without a breakdown spans the whole length
        let nearest = |x: f64| {
            (0..xs.len())
                .min_by(|&i, &j| (xs[i] - x).abs().total_cmp(&(xs[j] - x).abs()))
                .expect("fuselage nodes")
        };
        let first = structure_range.map_or(0, |r| nearest(r.start_m));
        let last = structure_range.map_or(xs.len() - 1, |r| nearest(r.end_m).max(first));
        let perimeter: Vec<f64> = fuselage_outline.iter().map(|o| o.0).collect();
        let inside = if ramp {
            super::masses::fuselage_weights(
                &xs[first..=last],
                &perimeter[first..=last],
                remainder_x,
            )
        } else {
            perimeter[first..=last].to_vec()
        };
        let weights: Vec<f64> = std::iter::repeat_n(0.0, first)
            .chain(inside)
            .chain(std::iter::repeat_n(0.0, xs.len() - 1 - last))
            .collect();
        // weights at both ends of element k (none outside `first` …
        // `last`: a step)
        let element_weights = |k: usize| {
            if k < first || k >= last {
                [0.0, 0.0]
            } else {
                [weights[k], weights[k + 1]]
            }
        };
        // mass per length at the nodes: weights scaled to the remainder
        let integral: f64 = (0..xs.len() - 1)
            .map(|k| {
                let [wa, wb] = element_weights(k);
                0.5 * (wa + wb) * (xs[k + 1] - xs[k])
            })
            .sum();
        let scale = if integral > 0.0 {
            remainder / integral
        } else {
            0.0
        };
        // the exterior finish of the fuselage: the same shell, not
        // weighted to an entered empty CG
        let finish_kg = half_factor * fuselage_finish_kg;
        let shell_integral: f64 = (first..last)
            .map(|k| 0.5 * (perimeter[k] + perimeter[k + 1]) * (xs[k + 1] - xs[k]))
            .sum();
        let finish_scale = if finish_kg > 0.0 && shell_integral > 0.0 {
            finish_kg / shell_integral
        } else {
            0.0
        };
        let element_finish = |k: usize| {
            if k < first || k >= last {
                [0.0, 0.0]
            } else {
                [perimeter[k], perimeter[k + 1]].map(|p| finish_scale * p)
            }
        };
        let fuselage_beams: Vec<usize> = (0..g.model.beams.len())
            .filter(|&b| g.components[g.model.beams[b].node_a] == StickComponent::Fuselage)
            .collect();
        for (k, &b) in fuselage_beams.iter().enumerate() {
            // weights per x; mass per beam length = per x times dx/ds
            let per_length = match g.model.beam_axes(b) {
                Ok((_, length)) => (xs[k + 1] - xs[k]).abs() / length,
                Err(_) => 0.0,
            };
            let [wa, wb] = element_weights(k);
            let [fa, fb] = element_finish(k);
            let beam = &mut g.model.beams[b];
            for (section, node, w, f) in [
                (&mut beam.section_a, k, wa, fa),
                (&mut beam.section_b, k + 1, wb, fb),
            ] {
                section.mass_kg_per_m = (scale * w + f) * per_length;
                section.mass_offset_z_m = fuselage_outline[node].2;
                section.torsional_inertia_kg_m = section.mass_kg_per_m * fuselage_outline[node].1;
            }
        }
        fuselage_mass_kg = Some((remainder + finish_kg) / half_factor);
        if finish_kg > 0.0 {
            g.notes.push(format!(
                "Rumpf: Lackierung {fuselage_finish_kg:.1} kg (nichttragend) wie die Schale verteilt, ohne Gewichtung"
            ));
        }
        let structure_span = |a: f64, b: f64| {
            structure_range.map_or_else(|| "über die ganze Länge".to_string(), |r| r.describe(a, b))
        };
        g.notes.push(if structure.is_none() {
            format!(
                "Rumpf: Restmasse {:.1} kg (Massenfall {} abzüglich aller modellierten Massen) längs verteilt proportional zum Umfang, linear gewichtet auf den Schwerpunkt des Massenfalls (keine Massenaufstellung im Projekt)",
                remainder / half_factor,
                mass_case.name
            )
        } else if ramp {
            format!(
                "Rumpf: Rumpfstruktur {:.1} kg aus der Massenaufstellung (Leermasse abzüglich aller modellierten Posten) {} längs verteilt proportional zum Umfang, linear gewichtet auf ihren Schwerpunkt x = {remainder_x:.3} m (aus dem eingegebenen Leermassenschwerpunkt)",
                remainder / half_factor,
                structure_span(xs[first], xs[last])
            )
        } else {
            format!(
                "Rumpf: Rumpfstruktur {:.1} kg aus der Massenaufstellung (Leermasse abzüglich aller modellierten Posten) {} längs verteilt proportional zum Umfang",
                remainder / half_factor,
                structure_span(xs[first], xs[last])
            )
        });
    } else if remainder > 0.0 {
        // no fuselage: the remainder as a point mass at the wing root
        let root = g.model.nodes[wing_root].position_m;
        g.add_point_mass(
            if structure.is_none() {
                "Restmasse"
            } else {
                "Rumpfstruktur"
            },
            remainder,
            [remainder_x, 0.0, root[2]],
            &[wing_root],
        );
        g.notes.push(format!(
            "ohne Rumpf: {} {:.1} kg als Punktmasse an der Flügelwurzel",
            if structure.is_none() {
                "Restmasse"
            } else {
                "Rumpfstruktur"
            },
            remainder / half_factor
        ));
    }
    if structure.is_some() {
        if let Ok((model_mass, _)) = g.model.mass_properties() {
            let model_mass = model_mass / half_factor;
            if (model_mass - mass_case.mass_kg).abs() > super::masses::MASS_SUM_TOLERANCE_KG {
                g.notes.push(format!(
                    "Massenfall {}: Modellmasse {model_mass:.1} kg ≠ Masse des Massenfalls {:.1} kg (Massenaufstellung prüfen)",
                    mass_case.name, mass_case.mass_kg
                ));
            }
        }
    }

    // ---- plane of symmetry ----
    if half {
        let fixed: &[usize] = match options.half {
            HalfModel::Symmetric => &[1, 3, 5],
            _ => &[0, 2, 4],
        };
        // dependent nodes of the junctions follow their fuselage node (a
        // constraint on them would be redundant, NASTRAN rejects it); the
        // hinged nodes keep their own DOFs (rotations, a free translation)
        // and take the constraints on those
        let dependent: Vec<usize> = g.model.rigid_links.iter().map(|l| l.dependent).collect();
        let own_dofs = |node: usize| -> std::ops::Range<usize> {
            match g.model.hinge_links.iter().find(|l| l.dependent == node) {
                Some(l) if l.translation != HingeTranslation::Free => {
                    FIRST_ROTATION_DOF..DOFS_PER_NODE
                }
                _ => 0..DOFS_PER_NODE,
            }
        };
        let mut constraints = Vec::new();
        for node in 0..g.model.nodes.len() {
            if g.model.nodes[node].position_m[1].abs() < MIRROR_TOLERANCE_M
                && !dependent.contains(&node)
            {
                let own = own_dofs(node);
                for &dof in fixed.iter().filter(|d| own.contains(d)) {
                    constraints.push((node, dof));
                }
            }
        }
        g.model.constraints.extend(constraints);
    }
    if let Ok((_, cg)) = g.model.mass_properties() {
        if (cg[0] - cg_x).abs() > CG_DEVIATION_NOTE_M {
            g.notes.push(format!(
                "Schwerpunkt des Modells x = {:.3} m weicht vom Massenfall ({cg_x:.3} m) ab: {}",
                cg[0],
                if structure.is_some() {
                    "Verteilung der Bauteilmassen im Modell (Querschnitte) gegenüber der Massenaufstellung"
                } else {
                    "Restmasse reicht nicht aus"
                }
            ));
        }
    }
    Ok(StickModel {
        model: g.model,
        components: g.components,
        node_info: g.node_info,
        masses: g.masses,
        fuselage_mass_kg,
        mass_case: mass_case.name.clone(),
        notes: g.notes,
        control_surface_model: surface_model,
        control_surfaces: g.control_surfaces,
        hinges: g.hinges,
        springs: g.springs,
        fittings: g.fittings,
    })
}

/// Mirror partner of every node (itself on the plane y = 0); None without
/// a partner.
fn mirror_map(model: &Model) -> Vec<Option<usize>> {
    let nodes = &model.nodes;
    (0..nodes.len())
        .map(|i| {
            let [x, y, z] = nodes[i].position_m;
            (0..nodes.len()).find(|&j| {
                let p = nodes[j].position_m;
                (p[0] - x).abs() < MIRROR_TOLERANCE_M
                    && (p[1] + y).abs() < MIRROR_TOLERANCE_M
                    && (p[2] - z).abs() < MIRROR_TOLERANCE_M
            })
        })
        .collect()
}

/// Symmetry of a mode shape: the mirror image of a symmetric mode is the
/// mode itself (u_x, u_z, theta_y even; u_y, theta_x, theta_z odd).
fn symmetry_of(shape: &[f64], mirror: &[Option<usize>]) -> Symmetry {
    const PARITY: [f64; 6] = [1.0, -1.0, 1.0, -1.0, 1.0, -1.0];
    let (mut even, mut odd) = (0.0, 0.0);
    for (i, partner) in mirror.iter().enumerate() {
        let Some(j) = *partner else { continue };
        for d in 0..3 {
            // translations only (the rotations have other units)
            let a = shape[DOFS_PER_NODE * i + d];
            let b = PARITY[d] * shape[DOFS_PER_NODE * j + d];
            even += (a - b).powi(2);
            odd += (a + b).powi(2);
        }
    }
    if even <= odd {
        Symmetry::Symmetric
    } else {
        Symmetry::Antisymmetric
    }
}

/// German label of a symmetry.
fn symmetry_label(symmetry: Symmetry) -> &'static str {
    match symmetry {
        Symmetry::Symmetric => "symmetrisch",
        Symmetry::Antisymmetric => "antisymmetrisch",
    }
}

/// German label of a classification; `role`: role of the horizontal
/// surface.
pub fn label(class: &ModeClass, role: HorizontalSurfaceRole) -> String {
    let deformation = match class.deformation {
        Deformation::VerticalBending => "Biegung",
        Deformation::InPlaneBending => "Schwenkbiegung",
        Deformation::Torsion => "Torsion",
        Deformation::Axial => "längs",
        Deformation::Rotation => "Drehschwingung",
    };
    let tail_label = |short: &str| match class.deformation {
        Deformation::Axial => format!("{short} längs"),
        _ => format!("{short}-{deformation}"),
    };
    let what = match (class.component, class.deformation) {
        (StickComponent::Wing, Deformation::VerticalBending) => "Flügelbiegung".into(),
        (StickComponent::Wing, Deformation::InPlaneBending) => "Flügel-Schwenkbiegung".into(),
        (StickComponent::Wing, Deformation::Torsion) => "Flügeltorsion".into(),
        (StickComponent::Wing, Deformation::Axial) => "Flügel längs".into(),
        // both panels of a V-tail bend normal to their own plane
        (StickComponent::HorizontalTail, Deformation::VerticalBending) if role.is_v_tail() => {
            format!("{}-Flächenbiegung", role.short_label())
        }
        (StickComponent::HorizontalTail, _) => tail_label(role.short_label()),
        (StickComponent::Fuselage, Deformation::VerticalBending) => "Rumpf-Vertikalbiegung".into(),
        (StickComponent::Fuselage, Deformation::InPlaneBending) => "Rumpf-Seitenbiegung".into(),
        (StickComponent::Fuselage, Deformation::Torsion) => "Rumpftorsion".into(),
        (StickComponent::Fuselage, Deformation::Axial) => "Rumpf längs".into(),
        (StickComponent::VerticalTail, _) => tail_label("SLW"),
        (component, _) => format!("{}-{deformation}", component.label(role)),
    };
    format!("{}. {what} {}", class.order, symmetry_label(class.symmetry))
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

/// Strain energies of an elastic mode by stick component and kind
/// (columns: axial, w-bending, v-bending, torsion, rotation; the rotation
/// of a control surface is its torsion and its actuator spring), their
/// total and the symmetry of the mode.
struct EnergyTable {
    rows: [[f64; 5]; StickComponent::ALL.len()],
    total: f64,
    symmetry: Symmetry,
}

impl EnergyTable {
    /// Share of the hinge rotation of a control surface in the mode's
    /// strain energy.
    fn rotation_share(&self, component: StickComponent) -> f64 {
        self.rows[component.index()][4] / self.total
    }
}

fn energy_table(
    model: &Model,
    components: &[StickComponent],
    shape: &[f64],
    mirror: &[Option<usize>],
    half: HalfModel,
) -> Option<EnergyTable> {
    let energies = model.element_energies(shape).ok()?;
    let mut rows = [[0.0; 5]; StickComponent::ALL.len()];
    for (beam, e) in model.beams.iter().zip(&energies) {
        let component = components[beam.node_a];
        let c = component.index();
        for k in 0..4 {
            let column = if k == 3 && component.is_control_surface() {
                4
            } else {
                k
            };
            rows[c][column] += e[k];
        }
    }
    for (spring, e) in model.springs.iter().zip(model.spring_energies(shape)) {
        rows[components[spring.node_a].index()][4] += e;
    }
    let total: f64 = rows.iter().flatten().sum();
    if total.is_nan() || total <= 0.0 {
        return None;
    }
    let symmetry = match half {
        HalfModel::Full => symmetry_of(shape, mirror),
        HalfModel::Symmetric => Symmetry::Symmetric,
        HalfModel::Antisymmetric => Symmetry::Antisymmetric,
    };
    Some(EnergyTable {
        rows,
        total,
        symmetry,
    })
}

/// Smallest share of a control surface's hinge rotation in the strain
/// energy of a mode for it to be named that surface's rotation mode when
/// no mode is dominated by the rotation [-]: the rotation is then the
/// largest single participation of the surface (in a dense spectrum the
/// rotation couples with surface and fuselage bending and rarely holds
/// the majority); a generic classification threshold, no aircraft data.
pub const SURFACE_ROTATION_PARTICIPATION: f64 = 0.25;

/// The rotation modes by participation (mode index, surface): for every
/// control surface and symmetry without a mode whose dominant
/// deformation is its rotation, the mode with the largest rotation share
/// of that surface among the modes whose largest component energy is
/// that surface's, if at least [`SURFACE_ROTATION_PARTICIPATION`].
fn rotation_modes(tables: &[Option<EnergyTable>]) -> Vec<(usize, StickComponent)> {
    let mut out = Vec::new();
    for surface in StickComponent::ALL
        .iter()
        .copied()
        .filter(|c| c.is_control_surface())
    {
        for symmetry in [Symmetry::Symmetric, Symmetry::Antisymmetric] {
            let candidates = || {
                tables
                    .iter()
                    .enumerate()
                    .filter_map(|(i, t)| t.as_ref().map(|t| (i, t)))
                    .filter(|(_, t)| t.symmetry == symmetry)
            };
            let dominated = candidates().any(|(_, t)| {
                let (component, kind) = dominant(t);
                component == surface && kind == Deformation::Rotation
            });
            if dominated {
                continue;
            }
            // only modes dominated by the surface itself (a mode of the
            // main structure keeps its name, e.g. the wing torsion with
            // the flap rotation in it)
            let best = candidates()
                .filter(|(i, _)| !out.iter().any(|(m, _)| m == i))
                .filter(|(_, t)| dominant(t).0 == surface)
                .map(|(i, t)| (i, t.rotation_share(surface)))
                .max_by(|a, b| a.1.total_cmp(&b.1));
            if let Some((mode, share)) = best {
                if share >= SURFACE_ROTATION_PARTICIPATION {
                    out.push((mode, surface));
                }
            }
        }
    }
    out
}

const KINDS: [Deformation; 5] = [
    Deformation::Axial,
    Deformation::VerticalBending,
    Deformation::InPlaneBending,
    Deformation::Torsion,
    Deformation::Rotation,
];

/// The component with the most strain energy and its largest kind.
fn dominant(table: &EnergyTable) -> (StickComponent, Deformation) {
    let component = *StickComponent::ALL
        .iter()
        .max_by(|a, b| {
            let sum = |c: &StickComponent| table.rows[c.index()].iter().sum::<f64>();
            sum(a).total_cmp(&sum(b))
        })
        .expect("components");
    let row = table.rows[component.index()];
    let k = (0..KINDS.len())
        .max_by(|&a, &b| row[a].total_cmp(&row[b]))
        .expect("five kinds");
    (component, KINDS[k])
}

/// Classification of an elastic mode: the dominant component and kind,
/// or the rotation of `rotation_of` (participation, [`rotation_modes`]).
fn classify(
    table: &EnergyTable,
    rotation_of: Option<StickComponent>,
    counters: &mut Vec<(StickComponent, Deformation, Symmetry, usize)>,
) -> ModeClass {
    let (component, kind) = match rotation_of {
        Some(surface) => (surface, Deformation::Rotation),
        None => dominant(table),
    };
    let row = table.rows[component.index()];
    let k = KINDS.iter().position(|d| *d == kind).expect("a kind");
    let key = (component, kind, table.symmetry);
    let order = match counters.iter_mut().find(|c| (c.0, c.1, c.2) == key) {
        Some(c) => {
            c.3 += 1;
            c.3
        }
        None => {
            counters.push((key.0, key.1, key.2, 1));
            1
        }
    };
    ModeClass {
        component,
        deformation: kind,
        symmetry: table.symmetry,
        order,
        component_energy_share: row.iter().sum::<f64>() / table.total,
        deformation_energy_share: row[k] / table.total,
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

/// English name of a classification (listing).
fn english_name(class: &ModeClass, role: HorizontalSurfaceRole) -> String {
    let component = match class.component {
        StickComponent::Wing => "wing",
        StickComponent::HorizontalTail => role.english_label(),
        StickComponent::Fuselage => "fuselage",
        StickComponent::VerticalTail => "vertical tail",
        StickComponent::Aileron => "aileron",
        StickComponent::Flap => "flap",
        StickComponent::Elevator if role.is_v_tail() => "ruddervator",
        StickComponent::Elevator => "elevator",
        StickComponent::Rudder => "rudder",
    };
    let deformation = match (class.component, class.deformation) {
        (StickComponent::Fuselage, Deformation::VerticalBending) => "vertical bending",
        (StickComponent::Fuselage, Deformation::InPlaneBending) => "lateral bending",
        (StickComponent::HorizontalTail, Deformation::VerticalBending) if role.is_v_tail() => {
            "panel bending"
        }
        (_, Deformation::VerticalBending) => "bending",
        (_, Deformation::InPlaneBending) => "in-plane bending",
        (_, Deformation::Torsion) => "torsion",
        (_, Deformation::Axial) => "axial",
        (_, Deformation::Rotation) => "rotation",
    };
    let symmetry = match class.symmetry {
        Symmetry::Symmetric => "symmetric",
        Symmetry::Antisymmetric => "antisymmetric",
    };
    let ordinal = match class.order {
        1 => "1st".to_string(),
        2 => "2nd".to_string(),
        3 => "3rd".to_string(),
        n => format!("{n}th"),
    };
    format!("{ordinal} {component} {deformation}, {symmetry}")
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
