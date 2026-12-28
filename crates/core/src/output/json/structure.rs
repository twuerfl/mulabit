//! Output types of the structural part: section loads, cross-section
//! stations, strength margins, deflections, summaries, fuselage.

use super::{load_case_number, MarginKindOut};
use crate::aero::cards::Results;
use crate::consts::RAD_TO_DEG;
use crate::section::deflection::Deflection;
use crate::section::fuselage::{RulaCard, RumpResult};
use crate::section::station_input::{SectionLoads, SectionMode};
use crate::section::stress::SegmentPoint;
use crate::section::summary::{OldSummaryRecord, StationRecord, Summary};
use crate::section::{SectionSolution, SectionStation, ShellPrint};
use crate::strength::{self, MarginKind, StationAxis, StationMargin, StrengthParams};
use schemars::JsonSchema;
use serde::Serialize;

/// Coordinate axis of a station position.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Axis {
    /// Spanwise coordinate y of a wing/tail station [m]
    Span,
    /// Fuselage station x of a RULA/RUMP station [m]
    Fuselage,
}

/// Cut loads handed to the cross-section part. LIMIT loads.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct SectionLoadsOut {
    /// Axis of `position_m`.
    pub axis: Axis,
    /// Envelope per station: the signed value of largest magnitude over all
    /// load cases, with its load case.
    pub stations: Vec<EnvelopeStation>,
    /// Cut loads per load case and station.
    pub load_cases: Vec<LoadCaseCuts>,
}

/// Envelope of the cut loads at one station (LIMIT loads).
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
pub struct EnvelopeStation {
    /// Station index k (1-based).
    pub station: usize,
    /// Station coordinate along `axis` [m].
    pub position_m: f64,
    /// x factor F = cos(sweep of the reference axis).
    pub x_factor: f64,
    /// Shear force Q [N] and its load case.
    pub shear_force_n: f64,
    pub shear_force_load_case: Option<usize>,
    /// Bending moment MB [N m] and its load case.
    pub bending_moment_n_m: f64,
    pub bending_moment_load_case: Option<usize>,
    /// Torsion moment MD [N m] and its load case.
    pub torsion_moment_n_m: f64,
    pub torsion_moment_load_case: Option<usize>,
}

/// Cut loads of one load case at all stations (LIMIT loads).
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct LoadCaseCuts {
    /// Load-case number.
    pub load_case: usize,
    pub stations: Vec<CutLoadsOut>,
}

/// Cut loads at one station (LIMIT loads).
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
pub struct CutLoadsOut {
    /// Station coordinate [m].
    pub position_m: f64,
    /// Shear force Q [N].
    pub shear_force_n: f64,
    /// Bending moment MB [N m].
    pub bending_moment_n_m: f64,
    /// Torsion moment MD [N m].
    pub torsion_moment_n_m: f64,
}

/// One cross-section run (STRT station, or one of the two runs of a RUMP
/// card). Section coordinates: origin at the profile nose, x aft along the
/// chord, y up, in cm.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct SectionOut {
    /// Index of this entry in `sections` (0-based).
    pub index: usize,
    /// 1-based deck line of the STRT or RUMP card.
    pub card_line: usize,
    /// Station value as given on the card [m].
    pub card_value_m: f64,
    pub run: SectionRun,
    /// Axis of `position_m`.
    pub axis: Axis,
    /// Station coordinate of the cut [m] (span y or fuselage x).
    pub position_m: f64,
    /// Station index k of the section loads (1-based).
    pub station: usize,
    /// Chord (wing) or fuselage width (fuselage) [m].
    pub chord_m: f64,
    /// x of the leading edge in the planform [m].
    pub leading_edge_x_m: f64,
    /// x factor F of the reference axis.
    pub x_factor: f64,
    /// Envelope loads the stresses are computed for (LIMIT loads).
    pub loads: SectionLoadInput,
    /// Cut loads per load case at this station (LIMIT loads).
    pub load_case_loads: Vec<SectionLoadCase>,
    /// Shells homogenized for this station (laminate data).
    pub shells: Vec<ShellOut>,
    /// The contour walk succeeded and `solution` is present.
    pub computed: bool,
    /// Why the station could not be computed; null if computed.
    pub error: Option<String>,
    /// Section properties, stresses and utilization; null if not computed.
    pub solution: Option<SolutionOut>,
}

/// Kind of section run.
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum SectionRun {
    /// wing/tail station (STRT)
    Wing,
    /// fuselage RUMP card, vertical loading
    FuselageVertical,
    /// fuselage RUMP card, horizontal loading superposed with the vertical
    FuselageHorizontal,
}

/// Envelope loads at a section (LIMIT loads).
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
pub struct SectionLoadInput {
    /// Bending moment about the chord axis MX [N m].
    pub bending_moment_x_n_m: f64,
    /// Bending moment about the vertical axis MZ (fuselage) [N m].
    pub bending_moment_z_n_m: f64,
    /// Vertical shear force Q [N].
    pub shear_force_n: f64,
    /// Horizontal shear force QH (fuselage) [N].
    pub horizontal_shear_force_n: f64,
    /// Torsion moment MT = -MD [N m].
    pub torsion_moment_n_m: f64,
    /// Load cases of the MX, Q and MT envelope values.
    pub bending_moment_load_case: Option<usize>,
    pub shear_force_load_case: Option<usize>,
    pub torsion_moment_load_case: Option<usize>,
}

/// Cut loads of one load case at a section (LIMIT loads).
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
pub struct SectionLoadCase {
    pub load_case: usize,
    /// Shear force Q [N].
    pub shear_force_n: f64,
    /// Bending moment MX [N m].
    pub bending_moment_n_m: f64,
    /// Torsion moment MD [N m].
    pub torsion_moment_n_m: f64,
}

/// Homogenized shell (SCHA) at a station.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct ShellOut {
    /// Shell (laminate) number.
    pub shell: usize,
    /// Layers from the outside.
    pub layers: Vec<LayerOut>,
    /// Thickness [mm].
    pub thickness_mm: f64,
    /// Depth of the shear-stiffness centroid [mm]; null if the shell has no
    /// shear stiffness (G = 0, not evaluated).
    pub shear_centroid_depth_mm: Option<f64>,
    /// Depth of the reference (E-weighted) line [mm]; null if the shell has
    /// no spanwise stiffness (E = 0, not evaluated).
    pub reference_depth_mm: Option<f64>,
    /// Depth of the mass centroid [mm]; null for a massless shell (density
    /// 0, not evaluated).
    pub mass_line_depth_mm: Option<f64>,
    /// Density [g/cm^3].
    pub density_g_per_cm3: f64,
    /// Shear modulus G [N/cm^2].
    pub shear_modulus_n_per_cm2: f64,
    /// Allowable normal stress (design value, no safety factor) [N/cm^2].
    pub sigma_allow_n_per_cm2: f64,
    /// Allowable shear stress (design value, no safety factor) [N/cm^2].
    pub tau_allow_n_per_cm2: f64,
    /// Bending modulus from the spanwise moduli [N/cm^2]; null without
    /// spanwise stiffness.
    pub bending_modulus_span_n_per_cm2: Option<f64>,
    /// Bending modulus from the chordwise moduli [N/cm^2]; null without
    /// chordwise stiffness.
    pub bending_modulus_chord_n_per_cm2: Option<f64>,
    /// Buckling modulus [N/cm^2]; null if a bending modulus is null.
    pub buckling_modulus_n_per_cm2: Option<f64>,
    /// E / E_ref.
    pub modulus_ratio: f64,
}

/// Layer of a shell (SCHI material).
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
pub struct LayerOut {
    /// SCHI material number.
    pub material: i32,
    /// Thickness [mm].
    pub thickness_mm: f64,
    /// Young's modulus along the span [N/cm^2].
    pub e_span_n_per_cm2: f64,
    /// Shear modulus [N/cm^2].
    pub shear_modulus_n_per_cm2: f64,
    /// Allowable normal stress [N/cm^2].
    pub sigma_allow_n_per_cm2: f64,
    /// Allowable shear stress [N/cm^2].
    pub tau_allow_n_per_cm2: f64,
}

/// Side walls of an open section in a cutout bay.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct CutoutWallsOut {
    /// Lever arm of the section from the bay middle and bay length [m].
    pub arm_m: f64,
    pub length_m: f64,
    /// Section width b (wall to wall) [m]; couple force F = T/b.
    pub width_m: f64,
    /// Per wall [left, right]: bending stiffness in the wall plane EI
    /// [N m^2], shear stiffness G A [N], centroid height [cm].
    pub bending_stiffness_n_m2: [f64; 2],
    pub shear_stiffness_n: [f64; 2],
    pub centroid_y_cm: [f64; 2],
    /// Equivalent torsional stiffness of the bay [N m^2].
    pub torsional_stiffness_n_m2: f64,
}

/// Section in a window row: lower shell and roof joined by the posts
/// (docs/PROJECT.md "Side openings with a carrying roof").
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct WindowBayOut {
    /// Lever arm of the section from the middle of its post bay and length
    /// of the post bay [m].
    pub post_arm_m: f64,
    pub post_bay_length_m: f64,
    /// Axial stiffness [N], centroid height [cm] and own bending stiffness
    /// [N m^2] of [lower shell, roof].
    pub axial_stiffness_n: [f64; 2],
    pub centroid_y_cm: [f64; 2],
    pub bending_stiffness_n_m2: [f64; 2],
    /// EI of the two parts side by side, of the full section and the
    /// effective one of the bay [N m^2].
    pub separate_bending_stiffness_n_m2: f64,
    pub full_bending_stiffness_n_m2: f64,
    pub effective_bending_stiffness_n_m2: f64,
    /// Degree of composite action [-] (0 side by side, 1 full section).
    pub interaction: f64,
    /// Axial force of the roof (compression) per moment MX [1/m] and per
    /// shear force Q [-].
    pub roof_force_per_moment_per_m: f64,
    pub roof_force_per_shear: f64,
}

/// Solved cross-section.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct SolutionOut {
    /// Axial stiffness EA [N].
    pub axial_stiffness_n: f64,
    /// E-weighted centroid [cm].
    pub centroid_x_cm: f64,
    pub centroid_y_cm: f64,
    /// Bending stiffness about the centroidal chord-parallel axis,
    /// SUM EA (y-ys)^2 [N cm^2] (flap-wise bending).
    pub bending_stiffness_chord_axis_n_cm2: f64,
    /// Bending stiffness about the centroidal vertical axis,
    /// SUM EA (x-xs)^2 [N cm^2] (chord-wise bending).
    pub bending_stiffness_vertical_axis_n_cm2: f64,
    /// Product of inertia SUM EA (x-xs)(y-ys) [N cm^2].
    pub bending_stiffness_product_n_cm2: f64,
    /// Angle of the first (near-chord) principal axis against x [deg].
    pub principal_axis_angle_deg: f64,
    /// Principal bending stiffness about the first axis [N cm^2].
    pub principal_bending_stiffness_1_n_cm2: f64,
    /// Principal bending stiffness about the second axis [N cm^2].
    pub principal_bending_stiffness_2_n_cm2: f64,
    /// Torsional stiffness GJ = 4 SUM A_c x_c (Bredt) [N cm^2].
    pub torsional_stiffness_n_cm2: f64,
    /// Transverse shear stiffness k G A for a vertical shear force
    /// (along y) through the shear centre: 1 / INT q^2 ds/(G t) of the
    /// unit-force flow (open flow + zero-twist cell closure, G t as for
    /// GJ) [N]; null = not evaluable.
    pub shear_stiffness_vertical_n: Option<f64>,
    /// Transverse shear stiffness k G A for a horizontal shear force
    /// (along x) through the shear centre [N]; null = not evaluable.
    pub shear_stiffness_horizontal_n: Option<f64>,
    /// Open fuselage section in a cutout bay: the side walls carry the
    /// torsion as a couple (extension, docs/CARDS.md "Cutout bay");
    /// `torsional_stiffness_n_cm2` is then the bay's equivalent GJ. Null
    /// otherwise.
    #[serde(default)]
    pub cutout_walls: Option<CutoutWallsOut>,
    /// Section in a window row; `shear_stiffness_vertical_n` and
    /// `bending_compliance_per_n_cm2` then contain the posts. Null
    /// otherwise.
    #[serde(default)]
    pub window_bay: Option<WindowBayOut>,
    /// Mass per length [kg/m].
    pub mass_kg_per_m: f64,
    /// Mass centre [cm]; null = not evaluable (massless section).
    pub mass_centre_x_cm: Option<f64>,
    pub mass_centre_y_cm: Option<f64>,
    /// Radius of gyration [cm]; null = not evaluable (massless section).
    pub radius_of_gyration_cm: Option<f64>,
    /// Shear centre [cm]; null = not evaluable (reference shear force 0).
    pub shear_centre_x_cm: Option<f64>,
    pub shear_centre_y_cm: Option<f64>,
    /// Angle of the neutral axis [deg] and its distance from the origin
    /// [cm].
    pub neutral_axis_angle_deg: f64,
    pub neutral_axis_distance_cm: f64,
    /// Check: shear forces integrated from the shear flow [N].
    pub shear_force_check_n: f64,
    pub horizontal_shear_force_check_n: f64,
    /// Twist rate under the torsion envelope [deg/m].
    pub twist_deg_per_m: f64,
    /// Bending compliance 1/EI in the moment plane [1/(N cm^2)].
    pub bending_compliance_per_n_cm2: f64,
    /// Bending stress at the upper extreme fibre (largest signed distance
    /// v from the neutral axis, v positive upwards), reference modulus
    /// [N/cm^2].
    pub extreme_fibre_sigma_upper_n_per_cm2: f64,
    /// Bending stress at the lower extreme fibre (smallest signed distance
    /// v), reference modulus [N/cm^2].
    pub extreme_fibre_sigma_lower_n_per_cm2: f64,
    /// Largest utilization J = sqrt(JN^2 + JT^2) at LIMIT load (listing
    /// "MAXIMUM SAFETY FACTOR"; J > 1: allowable exceeded at limit load).
    /// null = not evaluated (no segment with allowables).
    pub max_utilization: Option<f64>,
    /// Load case of `max_utilization`; null if J = 0 or not evaluated.
    pub governing_load_case: Option<usize>,
    /// The original program would stop here (> 60 rows or > 10 design
    /// load cases).
    pub limit_exceeded: bool,
    /// Segments without allowables (not checked, J null there).
    pub segments_without_allowables: usize,
    /// Profile contour (outer skin) in PROF point order [cm].
    pub outline: Vec<PointCm>,
    pub cells: Vec<CellOut>,
    /// Contour segments in walk order (including rigid connectors).
    pub segments: Vec<SegmentOut>,
    /// The contour between the ends of every segment (panels of curved walls,
    /// [`crate::project::buckling`]); not part of the document.
    #[serde(skip)]
    #[schemars(skip)]
    pub segment_paths: Vec<SegmentPathOut>,
    /// Utilization per design load case (listing DESIGN LOADCASE).
    pub design_load_cases: Vec<DesignLoadCaseOut>,
}

/// The contour between the ends of a segment.
#[derive(Clone, Debug)]
pub struct SegmentPathOut {
    /// Contour points with their stresses.
    pub points: Vec<SegmentPoint>,
    /// Arc length on the outer contour [cm]; 0: a web or a connector.
    pub contour_arc_cm: f64,
}

/// Stresses at a point of a segment under the envelope loads.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PointStress {
    /// Fraction of the arc length from the start [-].
    pub fraction: f64,
    /// Normal stress of the bending moment, of the shear force and of the
    /// torsion [N/cm^2].
    pub sigma_n_per_cm2: f64,
    pub sigma_shear_n_per_cm2: f64,
    pub sigma_torsion_n_per_cm2: f64,
    /// Shear flow of the shear force [N/cm] (that of the torsion is constant
    /// over the segment).
    pub shear_flow_n_per_cm: f64,
}

impl SolutionOut {
    /// Stresses of a segment at its start, at the contour points of its path
    /// and at its end; between them they are nearly linear.
    pub fn point_stresses(&self, segment: usize) -> impl Iterator<Item = PointStress> + '_ {
        let s = &self.segments[segment];
        let end = |k: usize, sigma: f64, flow: f64| PointStress {
            fraction: k as f64,
            sigma_n_per_cm2: sigma,
            sigma_shear_n_per_cm2: s.sigma_shear_n_per_cm2.map_or(0.0, |v| v[k]),
            sigma_torsion_n_per_cm2: s.sigma_torsion_n_per_cm2.map_or(0.0, |v| v[k]),
            shear_flow_n_per_cm: flow,
        };
        let between = self
            .segment_paths
            .get(segment)
            .into_iter()
            .flat_map(|path| &path.points)
            .map(|p| PointStress {
                fraction: p.arc_length_cm / s.arc_length_cm,
                sigma_n_per_cm2: p.sigma_n_per_cm2,
                sigma_shear_n_per_cm2: p.sigma_shear_n_per_cm2,
                sigma_torsion_n_per_cm2: p.sigma_torsion_n_per_cm2,
                shear_flow_n_per_cm: p.shear_flow_n_per_cm,
            });
        std::iter::once(end(0, s.sigma_start_n_per_cm2, s.shear_flow_start_n_per_cm))
            .chain(between)
            .chain([end(1, s.sigma_end_n_per_cm2, s.shear_flow_end_n_per_cm)])
    }
}

/// A point of the section plane [cm].
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
pub struct PointCm {
    pub x_cm: f64,
    pub y_cm: f64,
}

/// Bredt cell.
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
pub struct CellOut {
    /// Cell number (1-based).
    pub cell: usize,
    /// Enclosed area [cm^2].
    pub area_cm2: f64,
    /// Torsion shear flow under the torsion envelope [N/cm].
    pub torsion_flow_n_per_cm: f64,
    /// Closing shear flow of the shear force [N/cm].
    pub closing_flow_n_per_cm: f64,
}

/// Contour segment with stresses under the envelope loads (LIMIT loads)
/// and the largest utilization over the load cases.
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
pub struct SegmentOut {
    /// Cell (1-based) and zone (listing column J).
    pub cell: usize,
    pub zone: usize,
    /// Laminate (shell) number.
    pub laminate: i32,
    /// Rigid connector (not a structural wall; not printed in the listing).
    pub connector: bool,
    /// Start point on the reference line [cm].
    pub x1_cm: f64,
    pub y1_cm: f64,
    /// End point on the reference line [cm].
    pub x2_cm: f64,
    pub y2_cm: f64,
    /// Arc length [cm].
    pub arc_length_cm: f64,
    /// Wall thickness [cm].
    pub thickness_cm: f64,
    /// Shear modulus of the laminate [N/cm^2].
    pub shear_modulus_n_per_cm2: f64,
    /// Density of the laminate [g/cm^3].
    pub density_g_per_cm3: f64,
    /// Normal stress from the bending envelope at start/end [N/cm^2].
    pub sigma_start_n_per_cm2: f64,
    pub sigma_end_n_per_cm2: f64,
    /// Shear stress from the shear-force envelope at start/end [N/cm^2].
    pub tau_shear_start_n_per_cm2: f64,
    pub tau_shear_end_n_per_cm2: f64,
    /// Shear stress from the torsion envelope [N/cm^2].
    pub tau_torsion_n_per_cm2: f64,
    /// Shear flow from the shear force at start/end [N/cm].
    pub shear_flow_start_n_per_cm: f64,
    pub shear_flow_end_n_per_cm: f64,
    /// Shear flow from torsion [N/cm].
    pub torsion_flow_n_per_cm: f64,
    /// Normal stress from the torsion envelope at start/end [N/cm^2]: the
    /// side-wall couple of an open section in a cutout bay; null
    /// otherwise.
    #[serde(default)]
    pub sigma_torsion_n_per_cm2: Option<[f64; 2]>,
    /// Normal stress from the shear-force envelope at start/end [N/cm^2]:
    /// bending of roof and lower shell between the posts of a window row;
    /// null otherwise.
    #[serde(default)]
    pub sigma_shear_n_per_cm2: Option<[f64; 2]>,
    /// Largest utilization J over the load cases at the start (null = not
    /// evaluated: no allowables, or connector) and its load case (null if
    /// J = 0 or not evaluated).
    pub utilization_start: Option<f64>,
    pub load_case_start: Option<usize>,
    /// Largest utilization J over the load cases at the end and its load
    /// case (as at the start).
    pub utilization_end: Option<f64>,
    pub load_case_end: Option<usize>,
    /// Largest utilization J at the contour points between the ends and its
    /// load case, given only where it exceeds that of both ends (a fuselage
    /// skin from crown to belly has its largest shear flow at the side).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub utilization_between: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub load_case_between: Option<usize>,
}

impl SegmentOut {
    /// Largest utilization J with its load case at the start, at the end and,
    /// where it exceeds both, between them; empty: not evaluated.
    pub fn utilizations(&self) -> impl Iterator<Item = (f64, Option<usize>)> {
        [
            (self.utilization_start, self.load_case_start),
            (self.utilization_end, self.load_case_end),
            (self.utilization_between, self.load_case_between),
        ]
        .into_iter()
        .filter_map(|(utilization, case)| Some((utilization?, case)))
    }
}

/// Utilization of one design load case at a section (LIMIT load).
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
pub struct DesignLoadCaseOut {
    pub load_case: usize,
    /// Utilization J = sqrt(JN^2 + JT^2).
    pub utilization: f64,
    /// Normal part JN = sigma / sigma_allow.
    pub utilization_normal: f64,
    /// Shear part JT = tau / tau_allow.
    pub utilization_shear: f64,
}

/// Strength margins: the safety factor j is applied to the LIMIT-load
/// utilization J. Exactly one of `rf` / `mos` is present per station,
/// according to `margin_kind`.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct StrengthOut {
    /// Safety factor j.
    pub safety_factor: f64,
    /// Reported margin kind (the field name in `stations`: `rf` or `mos`).
    pub margin_kind: MarginKindOut,
    /// Defining formula of the margin.
    pub formula: String,
    /// One entry per computed station (a RUMP card's two runs combined:
    /// the larger J).
    pub stations: Vec<StrengthStation>,
    /// Station with the smallest margin (largest J); null if no station
    /// carries a utilization.
    pub governing: Option<StrengthStation>,
    /// Stations that could not be computed (no entry in `stations`).
    pub stations_not_computed: usize,
    /// Segments without allowables over all stations (not checked).
    pub segments_without_allowables: usize,
}

/// Margin of one station.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct StrengthStation {
    /// Index into `sections` (RUMP: the run that carries J).
    pub section_index: usize,
    /// 1-based deck line of the STRT or RUMP card.
    pub card_line: usize,
    /// Axis of `position_m`.
    pub axis: Axis,
    /// Station coordinate [m].
    pub position_m: f64,
    /// Utilization J at LIMIT load; null = not evaluated (no segment with
    /// allowables).
    pub utilization: Option<f64>,
    /// Load case of J; null if J = 0 or not evaluated.
    pub governing_load_case: Option<usize>,
    /// Strength sufficient (RF >= 1, i.e. MoS >= 0); null = not evaluated.
    pub sufficient: Option<bool>,
    #[serde(flatten)]
    pub margin: MarginOut,
}

/// The configured margin: `rf` or `mos` (exactly one of them).
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
#[serde(untagged)]
#[schemars(transform = exactly_one_variant)]
pub enum MarginOut {
    Rf {
        /// Reserve factor RF = 1 / (j J); null = infinite (J = 0: unloaded)
        /// or not evaluated (`utilization` null: no allowables).
        rf: Option<f64>,
    },
    Mos {
        /// Margin of safety MoS = 1 / (j J) - 1; null = infinite (J = 0) or
        /// not evaluated (`utilization` null).
        mos: Option<f64>,
    },
}

/// Schema of an untagged enum: exactly one variant matches (`oneOf`
/// instead of `anyOf`).
fn exactly_one_variant(schema: &mut schemars::Schema) {
    if let Some(variants) = schema.remove("anyOf") {
        schema.insert("oneOf".to_string(), variants);
    }
}

/// Result of a BIEG card (LIMIT loads).
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct DeflectionOut {
    /// 1-based deck line of the BIEG card.
    pub card_line: usize,
    /// Design load cases (largest J over the stations, with its station).
    pub design_load_cases: Vec<DeflectionDesignEntry>,
    /// Station without a computed cross-section that prevents the
    /// calculation; null if none.
    pub missing_station: Option<MissingStation>,
    /// Deflection per load case.
    pub load_cases: Vec<DeflectionCaseOut>,
}

/// Design load case of a BIEG card.
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
pub struct DeflectionDesignEntry {
    pub load_case: usize,
    /// Span station of the largest J [m].
    pub y_m: f64,
    /// Utilization J.
    pub utilization: f64,
}

/// Station without a cross-section.
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
pub struct MissingStation {
    pub station: usize,
    pub y_m: f64,
}

/// Deflection of one load case.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct DeflectionCaseOut {
    pub load_case: usize,
    pub stations: Vec<DeflectionStation>,
}

/// Deflection at one station.
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
pub struct DeflectionStation {
    /// Span station y [m].
    pub y_m: f64,
    /// Bending moment MB [N m].
    pub bending_moment_n_m: f64,
    /// Torsion moment MD [N m].
    pub torsion_moment_n_m: f64,
    /// Slope w'.
    pub slope: f64,
    /// Deflection w [cm].
    pub deflection_cm: f64,
    /// Twist [deg].
    pub twist_deg: f64,
}

/// Cross-section summaries after the last station of a STRT/RUMP group.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct SummaryOut {
    /// 1-based deck line of the STRT or RUMP card.
    pub card_line: usize,
    /// Axis of the station coordinates.
    pub axis: Axis,
    /// Total mass of the structure (trapezoid over the mass per length up
    /// to `end_position_m`) [kg].
    pub total_mass_kg: f64,
    /// End coordinate of the mass integral (half span, or fuselage load
    /// point) [m].
    pub end_position_m: f64,
    /// OLD SUMMARY rows (fuselage: two rows per station, vertical and
    /// horizontal run).
    pub envelope_rows: Vec<SummaryEnvelopeRow>,
    /// CROSS SECTION SUMMARY rows.
    pub stations: Vec<SummaryStation>,
}

/// OLD SUMMARY row: envelopes and extreme-fibre stresses (LIMIT loads).
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct SummaryEnvelopeRow {
    pub station: usize,
    /// Station coordinate [m].
    pub position_m: f64,
    /// Shear force envelope Q [N] and its load case.
    pub shear_force_n: f64,
    pub shear_force_load_case: Option<usize>,
    /// Bending moment envelope MB [N m] and its load case.
    pub bending_moment_n_m: f64,
    pub bending_moment_load_case: Option<usize>,
    /// Torsion moment envelope MD [N m] and its load case.
    pub torsion_moment_n_m: f64,
    pub torsion_moment_load_case: Option<usize>,
    /// Stresses of the computed cross-section; null if none.
    pub section: Option<SummaryStresses>,
}

/// Extreme-fibre stresses and Bredt values of a summary row.
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
pub struct SummaryStresses {
    /// Bending stress at the upper extreme fibre (largest signed distance
    /// from the neutral axis) [N/cm^2].
    pub extreme_fibre_sigma_upper_n_per_cm2: f64,
    /// Bending stress at the lower extreme fibre [N/cm^2].
    pub extreme_fibre_sigma_lower_n_per_cm2: f64,
    /// Twist rate [deg/m].
    pub twist_deg_per_m: f64,
    /// Mass per length of the Bredt part [kg/m].
    pub bredt_mass_kg_per_m: f64,
}

/// CROSS SECTION SUMMARY row.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct SummaryStation {
    pub station: usize,
    /// Station coordinate [m].
    pub position_m: f64,
    /// Section values; null if the station has no computed cross-section.
    pub section: Option<SummarySection>,
}

/// Stored section values of a summary row.
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
pub struct SummarySection {
    /// Chord [m].
    pub chord_m: f64,
    /// Centroid [cm].
    pub centroid_x_cm: f64,
    pub centroid_y_cm: f64,
    /// Bending stiffness about the chord-parallel axis E*JX [N cm^2].
    pub bending_stiffness_chord_axis_n_cm2: f64,
    /// Bending stiffness about the vertical axis E*JY [N cm^2].
    pub bending_stiffness_vertical_axis_n_cm2: f64,
    /// Product E*JXY [N cm^2].
    pub bending_stiffness_product_n_cm2: f64,
    /// Neutral-axis angle [deg].
    pub neutral_axis_angle_deg: f64,
    /// Shear centre [cm]; null = not evaluable (reference shear force 0).
    pub shear_centre_x_cm: Option<f64>,
    pub shear_centre_y_cm: Option<f64>,
    /// Mass centre [cm]; null = not evaluable (massless section).
    pub mass_centre_x_cm: Option<f64>,
    pub mass_centre_y_cm: Option<f64>,
    /// Mass per length [kg/m].
    pub mass_kg_per_m: f64,
    /// Radius of gyration [cm]; null = not evaluable (massless section).
    pub radius_of_gyration_cm: Option<f64>,
    /// Bending compliance [1/(N cm^2)].
    pub bending_compliance_per_n_cm2: f64,
    /// Twist rate per torsion moment [(deg/m)/(N m)].
    pub twist_per_torsion_moment_deg_per_m_per_n_m: f64,
}

/// Fuselage part (RULA/RUMP).
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct FuselageOut {
    /// RULA cards: each line gives a vertical and a horizontal load case
    /// (LIMIT loads).
    pub load_cases: Vec<RulaOut>,
    /// Fuselage cut loads at the end of the run (axis = fuselage x).
    pub section_loads: SectionLoadsOut,
    /// RUMP cards.
    pub stations: Vec<RumpOut>,
}

/// A RULA card.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct RulaOut {
    /// 1-based deck line.
    pub card_line: usize,
    /// Load-case numbers of the vertical and the horizontal load case.
    pub load_case_vertical: usize,
    pub load_case_horizontal: usize,
    pub title: String,
    /// Vertical force [N] at fuselage x [m].
    pub force_vertical_n: f64,
    pub force_vertical_x_m: f64,
    /// Horizontal force [N] at fuselage x [m].
    pub force_horizontal_n: f64,
    pub force_horizontal_x_m: f64,
    /// Torsion moment [N m].
    pub torsion_moment_n_m: f64,
    /// Point loads of RUPL cards (extension of the card format) taken by
    /// this card; empty without RUPL cards.
    pub point_loads: Vec<FuselagePointLoadOut>,
}

/// A RUPL point load of a RULA card (LIMIT, N).
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
pub struct FuselagePointLoadOut {
    /// 1-based deck line of the RUPL card.
    pub card_line: usize,
    /// Fuselage station of the load [m].
    pub x_m: f64,
    /// Vertical force [N] (vertical load case).
    pub vertical_force_n: f64,
    /// Horizontal force [N] and torsion moment [N m] (horizontal load
    /// case).
    pub horizontal_force_n: f64,
    pub torsion_moment_n_m: f64,
    /// Clamp side [m]: the load acts on the cuts between x_m and clamp_x_m.
    pub clamp_x_m: f64,
}

/// A RUMP card (fuselage cross-section).
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct RumpOut {
    /// 1-based deck line.
    pub card_line: usize,
    /// Fuselage station x_R of the card [m].
    pub card_x_m: f64,
    /// Station used: index k and x_k <= x_R [m].
    pub station: usize,
    pub x_m: f64,
    /// Half fuselage width a(x_k) [m].
    pub half_width_m: f64,
    /// Upper half height b and shape parameter s [m].
    pub height_upper_m: f64,
    pub shape_upper_m: f64,
    /// Lower half height b' and shape parameter s' [m].
    pub height_lower_m: f64,
    pub shape_lower_m: f64,
    /// Contour (x, y in % of the fuselage width 2a, normal angle).
    pub contour: Vec<ContourPoint>,
    /// Indices into `sections` of the vertical and horizontal run.
    pub section_index_vertical: Option<usize>,
    pub section_index_horizontal: Option<usize>,
}

/// Contour point of a fuselage section.
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
pub struct ContourPoint {
    /// x [% of 2a].
    pub x_pct: f64,
    /// y [% of 2a].
    pub y_pct: f64,
    /// Normal angle [deg].
    pub normal_angle_deg: f64,
}

fn axis_of(axis: StationAxis) -> Axis {
    match axis {
        StationAxis::Span => Axis::Span,
        StationAxis::Fuselage => Axis::Fuselage,
    }
}

pub(super) fn section_loads(loads: &SectionLoads, axis: Axis) -> SectionLoadsOut {
    let count = loads.station_count();
    let stations = (1..=count)
        .map(|k| EnvelopeStation {
            station: k,
            position_m: loads.y_m[k],
            x_factor: loads.x_factor[k],
            shear_force_n: loads.env_shear_force_n[k],
            shear_force_load_case: load_case_number(loads.env_shear_force_lc[k]),
            bending_moment_n_m: loads.env_bending_moment_n_m[k],
            bending_moment_load_case: load_case_number(loads.env_bending_moment_lc[k]),
            torsion_moment_n_m: loads.env_torsion_moment_n_m[k],
            torsion_moment_load_case: load_case_number(loads.env_torsion_moment_lc[k]),
        })
        .collect();
    let load_cases = loads
        .per_load_case
        .iter()
        .enumerate()
        .skip(1)
        .filter(|(_, row)| row.len() > 1)
        .map(|(load_case, row)| LoadCaseCuts {
            load_case,
            stations: row
                .iter()
                .enumerate()
                .skip(1)
                .map(|(k, cut)| CutLoadsOut {
                    position_m: loads.y_m.get(k).copied().unwrap_or_default(),
                    shear_force_n: cut.shear_force_n,
                    bending_moment_n_m: cut.bending_moment_n_m,
                    torsion_moment_n_m: cut.torsion_moment_n_m,
                })
                .collect(),
        })
        .collect();
    SectionLoadsOut {
        axis,
        stations,
        load_cases,
    }
}

/// Output record of a computed station (e.g. a control-surface station
/// computed outside a deck run), `index` as in `sections`.
pub fn section_output(index: usize, station: &SectionStation) -> SectionOut {
    section((index, station))
}

pub(super) fn section((index, station): (usize, &SectionStation)) -> SectionOut {
    let input = &station.input;
    let load_case_loads = (1..input.lc_shear_force_n.len())
        .map(|load_case| SectionLoadCase {
            load_case,
            shear_force_n: input.lc_shear_force_n[load_case],
            bending_moment_n_m: input.lc_moment_x_n_m[load_case],
            torsion_moment_n_m: input.lc_torsion_moment_n_m[load_case],
        })
        .collect();
    SectionOut {
        index,
        card_line: station.card_line,
        card_value_m: station.card_value_m,
        run: match input.mode {
            SectionMode::Wing => SectionRun::Wing,
            SectionMode::Vertical => SectionRun::FuselageVertical,
            SectionMode::Horizontal => SectionRun::FuselageHorizontal,
        },
        axis: axis_of(StationAxis::of(station)),
        position_m: input.y_m,
        station: input.station,
        chord_m: input.chord_m,
        leading_edge_x_m: input.leading_edge_x_m,
        x_factor: input.x_factor,
        loads: SectionLoadInput {
            bending_moment_x_n_m: input.moment_x_n_m,
            bending_moment_z_n_m: input.moment_z_n_m,
            shear_force_n: input.shear_force_n,
            horizontal_shear_force_n: input.horizontal_shear_force_n,
            torsion_moment_n_m: input.torsion_moment_n_m,
            bending_moment_load_case: load_case_number(input.env_lc_moment_x),
            shear_force_load_case: load_case_number(input.env_lc_shear_force),
            torsion_moment_load_case: load_case_number(input.env_lc_torsion),
        },
        load_case_loads,
        shells: station.shells.iter().map(shell).collect(),
        computed: station.result.is_ok(),
        error: station.result.as_ref().err().map(|error| error.to_string()),
        solution: station.result.as_ref().ok().map(solution),
    }
}

fn shell(print: &ShellPrint) -> ShellOut {
    ShellOut {
        shell: print.shell,
        layers: print
            .layers
            .iter()
            .map(|layer| LayerOut {
                material: layer.material,
                thickness_mm: layer.thickness_mm,
                e_span_n_per_cm2: layer.e_span_n_per_cm2,
                shear_modulus_n_per_cm2: layer.shear_modulus_n_per_cm2,
                sigma_allow_n_per_cm2: layer.sigma_allow_n_per_cm2,
                tau_allow_n_per_cm2: layer.tau_allow_n_per_cm2,
            })
            .collect(),
        thickness_mm: print.thickness_mm,
        shear_centroid_depth_mm: print.shear_centroid_depth_mm,
        reference_depth_mm: print.reference_depth_mm,
        mass_line_depth_mm: print.mass_line_depth_mm,
        density_g_per_cm3: print.density_g_per_cm3,
        shear_modulus_n_per_cm2: print.shear_modulus_n_per_cm2,
        sigma_allow_n_per_cm2: print.sigma_allow_n_per_cm2,
        tau_allow_n_per_cm2: print.tau_allow_n_per_cm2,
        bending_modulus_span_n_per_cm2: print.homogenization.bending_modulus_span_n_per_cm2,
        bending_modulus_chord_n_per_cm2: print.homogenization.bending_modulus_chord_n_per_cm2,
        buckling_modulus_n_per_cm2: print.homogenization.buckling_modulus_n_per_cm2,
        modulus_ratio: print.homogenization.modulus_ratio,
    }
}

fn solution(solution: &SectionSolution) -> SolutionOut {
    let (props, stress) = (&solution.props, &solution.stress);
    let [upper, lower] = stress.extreme_fibre_sigma_n_per_cm2;
    SolutionOut {
        axial_stiffness_n: props.axial_stiffness_n,
        centroid_x_cm: props.centroid_x_cm,
        centroid_y_cm: props.centroid_y_cm,
        bending_stiffness_chord_axis_n_cm2: props.bending_stiffness_yy_n_cm2,
        bending_stiffness_vertical_axis_n_cm2: props.bending_stiffness_xx_n_cm2,
        bending_stiffness_product_n_cm2: props.bending_stiffness_xy_n_cm2,
        principal_axis_angle_deg: props.principal_angle_rad * RAD_TO_DEG,
        principal_bending_stiffness_1_n_cm2: props.principal_stiffness_1_n_cm2,
        principal_bending_stiffness_2_n_cm2: props.principal_stiffness_2_n_cm2,
        torsional_stiffness_n_cm2: stress.torsion.torsional_stiffness_n_cm2,
        shear_stiffness_vertical_n: stress.shear_stiffness_vertical_n,
        shear_stiffness_horizontal_n: stress.shear_stiffness_horizontal_n,
        cutout_walls: stress.cutout_walls.map(|w| CutoutWallsOut {
            arm_m: w.arm_m,
            length_m: w.length_m,
            width_m: w.width_m,
            bending_stiffness_n_m2: w
                .bending_stiffness_n_cm2
                .map(|ei| ei / (crate::consts::CM_PER_M * crate::consts::CM_PER_M)),
            shear_stiffness_n: w.shear_stiffness_n,
            centroid_y_cm: w.centroid_y_cm,
            torsional_stiffness_n_m2: w.torsional_stiffness_n_m2,
        }),
        window_bay: stress.window_bay.map(|w| WindowBayOut {
            post_arm_m: w.bay.post_arm_m,
            post_bay_length_m: w.bay.post_bay_length_m,
            axial_stiffness_n: w.chords.map(|c| c.axial_stiffness_n),
            centroid_y_cm: w.chords.map(|c| c.centroid_y_m * crate::consts::CM_PER_M),
            bending_stiffness_n_m2: w.chords.map(|c| c.bending_stiffness_n_m2),
            separate_bending_stiffness_n_m2: w.separate_bending_stiffness_n_m2,
            full_bending_stiffness_n_m2: w.full_bending_stiffness_n_m2,
            effective_bending_stiffness_n_m2: w.effective_bending_stiffness_n_m2,
            interaction: w.interaction,
            roof_force_per_moment_per_m: w.axial_per_moment_per_m,
            roof_force_per_shear: w.axial_per_shear,
        }),
        mass_kg_per_m: props.mass_kg_per_m,
        mass_centre_x_cm: props.mass_centre_x_cm,
        mass_centre_y_cm: props.mass_centre_y_cm,
        radius_of_gyration_cm: props.radius_of_gyration_cm,
        shear_centre_x_cm: stress.shear_centre_x_cm,
        shear_centre_y_cm: stress.shear_centre_y_cm,
        neutral_axis_angle_deg: stress.neutral_axis_angle_rad * RAD_TO_DEG,
        neutral_axis_distance_cm: stress.neutral_axis_distance_cm,
        shear_force_check_n: stress.shear_force_check_n,
        horizontal_shear_force_check_n: stress.horizontal_shear_force_check_n,
        twist_deg_per_m: stress.torsion.twist_deg_per_m,
        bending_compliance_per_n_cm2: stress.bending_compliance_per_n_cm2,
        extreme_fibre_sigma_upper_n_per_cm2: upper,
        extreme_fibre_sigma_lower_n_per_cm2: lower,
        max_utilization: stress.max_utilization,
        governing_load_case: stress
            .max_utilization
            .is_some_and(|u| u > 0.0)
            .then_some(stress.max_utilization_load_case),
        limit_exceeded: stress.limit_exceeded,
        segments_without_allowables: stress.zero_allowable_segments,
        outline: solution
            .outline_cm
            .iter()
            .map(|&(x_cm, y_cm)| PointCm { x_cm, y_cm })
            .collect(),
        cells: stress
            .cells
            .iter()
            .map(|cell| CellOut {
                cell: cell.number,
                area_cm2: cell.area_cm2,
                torsion_flow_n_per_cm: cell.torsion_flow_n_per_cm,
                closing_flow_n_per_cm: cell.closing_flow_n_per_cm,
            })
            .collect(),
        segments: stress
            .segments
            .iter()
            .map(|segment| SegmentOut {
                cell: segment.cell,
                zone: segment.zone,
                laminate: segment.laminate,
                connector: segment.connector,
                x1_cm: segment.x1_cm,
                y1_cm: segment.y1_cm,
                x2_cm: segment.x2_cm,
                y2_cm: segment.y2_cm,
                arc_length_cm: segment.arc_length_cm,
                thickness_cm: segment.thickness_cm,
                shear_modulus_n_per_cm2: segment.shear_modulus_n_per_cm2,
                density_g_per_cm3: segment.density_g_per_cm3,
                sigma_start_n_per_cm2: segment.sigma_start_n_per_cm2,
                sigma_end_n_per_cm2: segment.sigma_end_n_per_cm2,
                tau_shear_start_n_per_cm2: segment.tau_shear_start_n_per_cm2,
                tau_shear_end_n_per_cm2: segment.tau_shear_end_n_per_cm2,
                tau_torsion_n_per_cm2: segment.tau_torsion_n_per_cm2,
                shear_flow_start_n_per_cm: segment.shear_flow_start_n_per_cm,
                shear_flow_end_n_per_cm: segment.shear_flow_end_n_per_cm,
                torsion_flow_n_per_cm: segment.torsion_flow_n_per_cm,
                sigma_torsion_n_per_cm2: (segment.sigma_torsion_start_n_per_cm2 != 0.0
                    || segment.sigma_torsion_end_n_per_cm2 != 0.0)
                    .then_some([
                        segment.sigma_torsion_start_n_per_cm2,
                        segment.sigma_torsion_end_n_per_cm2,
                    ]),
                sigma_shear_n_per_cm2: stress.window_bay.map(|_| {
                    [
                        segment.sigma_shear_start_n_per_cm2,
                        segment.sigma_shear_end_n_per_cm2,
                    ]
                }),
                utilization_start: segment.utilization_start,
                load_case_start: segment
                    .utilization_start
                    .is_some_and(|u| u > 0.0)
                    .then_some(segment.load_case_start),
                utilization_end: segment.utilization_end,
                load_case_end: segment
                    .utilization_end
                    .is_some_and(|u| u > 0.0)
                    .then_some(segment.load_case_end),
                utilization_between: segment.utilization_between,
                load_case_between: segment
                    .utilization_between
                    .map(|_| segment.load_case_between),
            })
            .collect(),
        segment_paths: stress
            .segments
            .iter()
            .map(|segment| SegmentPathOut {
                points: segment.path.clone(),
                contour_arc_cm: segment.contour_arc_cm,
            })
            .collect(),
        design_load_cases: stress
            .design_load_cases
            .iter()
            .map(|design| DesignLoadCaseOut {
                load_case: design.load_case,
                utilization: design.utilization,
                utilization_normal: design.utilization_normal,
                utilization_shear: design.utilization_shear,
            })
            .collect(),
    }
}

fn strength_station(margin: &StationMargin, params: &StrengthParams) -> StrengthStation {
    let value = margin.margin.filter(|value| value.is_finite());
    StrengthStation {
        section_index: margin.section_index,
        card_line: margin.card_line,
        axis: axis_of(margin.axis),
        position_m: margin.position_m,
        utilization: margin.utilization,
        governing_load_case: margin
            .utilization
            .is_some_and(|u| u > 0.0)
            .then_some(margin.governing_load_case),
        sufficient: margin.utilization.map(|u| params.sufficient(u)),
        margin: match params.margin {
            MarginKind::Rf => MarginOut::Rf { rf: value },
            MarginKind::Mos => MarginOut::Mos { mos: value },
        },
    }
}

pub(super) fn strength(results: &Results, params: &StrengthParams) -> StrengthOut {
    let margins = &results.margins;
    let run_count = results.sections.len()
        - results
            .sections
            .windows(2)
            .filter(|pair| {
                pair[0].input.mode == SectionMode::Vertical
                    && pair[1].input.mode == SectionMode::Horizontal
                    && pair[0].card_line == pair[1].card_line
            })
            .count();
    StrengthOut {
        safety_factor: params.safety_factor,
        margin_kind: match params.margin {
            MarginKind::Rf => MarginKindOut::Rf,
            MarginKind::Mos => MarginKindOut::Mos,
        },
        formula: params.margin.formula().to_string(),
        stations: margins
            .iter()
            .map(|margin| strength_station(margin, params))
            .collect(),
        governing: strength::governing_station(margins)
            .map(|margin| strength_station(margin, params)),
        stations_not_computed: run_count.saturating_sub(margins.len()),
        segments_without_allowables: margins
            .iter()
            .map(|margin| margin.segments_without_allowables)
            .sum(),
    }
}

pub(super) fn deflection(deflection: &Deflection) -> DeflectionOut {
    DeflectionOut {
        card_line: deflection.line,
        design_load_cases: deflection
            .design
            .iter()
            .map(|entry| DeflectionDesignEntry {
                load_case: entry.load_case,
                y_m: entry.y_m,
                utilization: entry.utilization,
            })
            .collect(),
        missing_station: deflection
            .missing
            .map(|(station, y_m)| MissingStation { station, y_m }),
        load_cases: deflection
            .cases
            .iter()
            .map(|case| DeflectionCaseOut {
                load_case: case.load_case,
                stations: case
                    .rows
                    .iter()
                    .map(|row| DeflectionStation {
                        y_m: row.y_m,
                        bending_moment_n_m: row.bending_moment_n_m,
                        torsion_moment_n_m: row.torsion_moment_n_m,
                        slope: row.slope,
                        deflection_cm: row.deflection_cm,
                        twist_deg: row.twist_deg,
                    })
                    .collect(),
            })
            .collect(),
    }
}

fn summary_stresses(record: &OldSummaryRecord) -> SummaryStresses {
    let [upper, lower] = record.extreme_fibre_sigma_n_per_cm2;
    SummaryStresses {
        extreme_fibre_sigma_upper_n_per_cm2: upper,
        extreme_fibre_sigma_lower_n_per_cm2: lower,
        twist_deg_per_m: record.twist_deg_per_m,
        bredt_mass_kg_per_m: record.bredt_mass_kg_per_m,
    }
}

fn summary_section(record: &StationRecord) -> SummarySection {
    SummarySection {
        chord_m: record.chord_m,
        centroid_x_cm: record.centroid_x_cm,
        centroid_y_cm: record.centroid_y_cm,
        bending_stiffness_chord_axis_n_cm2: record.bending_stiffness_x_n_cm2,
        bending_stiffness_vertical_axis_n_cm2: record.bending_stiffness_y_n_cm2,
        bending_stiffness_product_n_cm2: record.bending_stiffness_xy_n_cm2,
        neutral_axis_angle_deg: record.neutral_axis_angle_deg,
        shear_centre_x_cm: record.shear_centre_x_cm,
        shear_centre_y_cm: record.shear_centre_y_cm,
        mass_centre_x_cm: record.mass_centre_x_cm,
        mass_centre_y_cm: record.mass_centre_y_cm,
        mass_kg_per_m: record.mass_kg_per_m,
        radius_of_gyration_cm: record.radius_of_gyration_cm,
        bending_compliance_per_n_cm2: record.bending_compliance_per_n_cm2,
        twist_per_torsion_moment_deg_per_m_per_n_m: record.twist_per_torsion_moment,
    }
}

pub(super) fn summary(summary: &Summary) -> SummaryOut {
    // the fuselage summary has two OLD SUMMARY rows per station
    let fuselage = summary.old_rows.len() > summary.rows.len();
    SummaryOut {
        card_line: summary.line,
        axis: if fuselage { Axis::Fuselage } else { Axis::Span },
        total_mass_kg: summary.total_mass_kg,
        end_position_m: summary.end_m,
        envelope_rows: summary
            .old_rows
            .iter()
            .map(|row| SummaryEnvelopeRow {
                station: row.station,
                position_m: row.y_m,
                shear_force_n: row.shear_force_n,
                shear_force_load_case: load_case_number(row.shear_force_lc),
                bending_moment_n_m: row.bending_moment_n_m,
                bending_moment_load_case: load_case_number(row.bending_moment_lc),
                torsion_moment_n_m: row.torsion_moment_n_m,
                torsion_moment_load_case: load_case_number(row.torsion_moment_lc),
                section: row.record.as_ref().map(summary_stresses),
            })
            .collect(),
        stations: summary
            .rows
            .iter()
            .map(|row| SummaryStation {
                station: row.station,
                position_m: row.y_m,
                section: row.record.as_ref().map(summary_section),
            })
            .collect(),
    }
}

fn rula(card: &RulaCard) -> RulaOut {
    RulaOut {
        card_line: card.line,
        load_case_vertical: card.load_case_vertical,
        load_case_horizontal: card.load_case_horizontal,
        title: card.title.trim().to_string(),
        force_vertical_n: card.force_vertical_n,
        force_vertical_x_m: card.force_vertical_x_m,
        force_horizontal_n: card.force_horizontal_n,
        force_horizontal_x_m: card.force_horizontal_x_m,
        torsion_moment_n_m: card.torsion_moment_n_m,
        point_loads: card
            .point_loads
            .iter()
            .map(|p| FuselagePointLoadOut {
                card_line: p.line,
                x_m: p.x_m,
                vertical_force_n: p.vertical_force_n,
                horizontal_force_n: p.horizontal_force_n,
                torsion_moment_n_m: p.torsion_moment_n_m,
                clamp_x_m: p.clamp_x_m,
            })
            .collect(),
    }
}

fn rump(result: &RumpResult, sections: &[SectionStation]) -> RumpOut {
    let find = |mode: SectionMode| {
        sections
            .iter()
            .position(|station| station.card_line == result.card.line && station.input.mode == mode)
    };
    RumpOut {
        card_line: result.card.line,
        card_x_m: result.card.x_m,
        station: result.station,
        x_m: result.x_m,
        half_width_m: result.half_width_m,
        height_upper_m: result.card.height_upper_m,
        shape_upper_m: result.card.shape_upper_m,
        height_lower_m: result.card.height_lower_m,
        shape_lower_m: result.card.shape_lower_m,
        contour: result
            .contour
            .iter()
            .map(|&(x_pct, y_pct, angle_rad)| ContourPoint {
                x_pct,
                y_pct,
                normal_angle_deg: angle_rad * RAD_TO_DEG,
            })
            .collect(),
        section_index_vertical: find(SectionMode::Vertical),
        section_index_horizontal: find(SectionMode::Horizontal),
    }
}

pub(super) fn fuselage(results: &Results) -> FuselageOut {
    FuselageOut {
        load_cases: results.rula_cards.iter().map(rula).collect(),
        section_loads: section_loads(&results.fuselage_loads, Axis::Fuselage),
        stations: results
            .rump_results
            .iter()
            .map(|result| rump(result, &results.sections))
            .collect(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::section::tables::HomogenizationReport;

    /// A shell without shear stiffness (G = 0) has no G-weighted centroid
    /// DS, a massless one no mass line DSS: JSON null, like the other
    /// not-evaluated values.
    #[test]
    fn shell_without_shear_stiffness_has_null_ds() {
        let print = ShellPrint {
            shell: 3,
            layers: Vec::new(),
            thickness_mm: 1.0,
            shear_centroid_depth_mm: None,
            reference_depth_mm: Some(0.5),
            mass_line_depth_mm: None,
            density_g_per_cm3: 1.5,
            homogenization: HomogenizationReport::default(),
            shear_modulus_n_per_cm2: 0.0,
            sigma_allow_n_per_cm2: 0.0,
            tau_allow_n_per_cm2: 0.0,
        };
        let value = serde_json::to_value(shell(&print)).unwrap();
        assert!(value["shear_centroid_depth_mm"].is_null(), "{value}");
        assert_eq!(value["reference_depth_mm"], 0.5);
        assert!(value["mass_line_depth_mm"].is_null(), "{value}");
    }
}
