//! Panel buckling of the project (ROADMAP step 4, docs/BUCKLING.md):
//! panels from the computed cross sections and lay-up zones, membrane
//! loads per load case from the section stresses (LIMIT loads), Ritz
//! eigenvalue ([`crate::buckling::ritz`]) and the sandwich face checks,
//! the criterion per construction and the margin (RF or MoS).
//!
//! Panels: within one wall zone of the section (the wall between two web
//! junctions), every run of consecutive segments of the same shell is a
//! panel (a change of shell, e.g. skin -> spar cap or longeron, is a panel
//! edge; rigid connectors are transparent). Panels narrower than
//! [`MIN_PANEL_WIDTH_PER_THICKNESS`] thicknesses (caps, flanges) and
//! shells without a lay-up zone are not panels. Along the span the panel
//! ends at ribs/frames ([`super::frames::panel_boundaries`]); without them
//! it is a long panel (wavelength from the solution).

pub(crate) mod crippling;
mod faces;
mod membrane;
mod worker_slots;

pub use crippling::CANTILEVER_SPRING_FACTOR;

use super::build::ComponentKind;
use super::checks::{CheckDiagnostic, CheckSeverity};
use super::frames::{panel_boundaries, PanelAxis, PanelBoundaries};
use super::layup::{self, Construction};
use super::model::*;
use super::summary::DeckRun;
use super::Built;
use crate::buckling::local_wave::local_wave_factor;
use crate::buckling::ritz::{
    self, Along, Edges, LoadDistribution, Panel, PanelPiece, PieceLoad, Terms,
};
use crate::buckling::{imperfection, sandwich, stiffness_from_abd};
use crate::consts::{CM_PER_M, MM_PER_CM, PI};
use crate::input::json::{InputError, SpanValue};
use crate::laminate::{self, Lamina};
use crate::output::json::{SectionOut, SectionRun, SegmentOut};
use crippling::{crippling, sill_crippling, sill_run};
use faces::{closed_form_outcome, face_check, smallest_crimping, FaceCheck};
use membrane::{membrane_loads, piece_spans, section_depth_cm, segment_curvature};
use schemars::JsonSchema;
use serde::Serialize;
use worker_slots::WorkerSlot;

/// Millimetres per metre.
const MM_PER_M: f64 = MM_PER_CM * CM_PER_M;

/// Smallest panel width in multiples of the stack thickness [-]: narrower
/// runs (spar caps, longerons, short flanges between connectors) are
/// stiffeners or edges, not plates. Chosen by the port: plate theory needs
/// b/t >~ 10; smaller values would report caps as panels with huge
/// lambda, larger ones could skip narrow real skin fields.
pub const MIN_PANEL_WIDTH_PER_THICKNESS: f64 = 10.0;

/// Aspect ratio a/b above which a panel between ribs/frames is treated
/// as infinitely long [-]: the long-panel solution is then within a few
/// percent in compression (k = 4.00 vs 4.04 at a/b = 3) and conservative
/// in shear (5.35 vs 5.9), while the finite double series would need many
/// terms along the panel. Chosen by the port.
pub const LONG_PANEL_ASPECT: f64 = 3.0;

/// Series terms across the panel of the finite model (and along it per
/// unit aspect ratio) [-]; at most [`MAX_FINITE_TERMS`]. Chosen by the
/// port: with 6 terms the square-plate shear coefficient is within 1 %
/// of 9.34 (validation tests use more); the convergence check adds
/// [`CONVERGENCE_EXTRA_TERMS`].
pub const FINITE_TERMS: usize = 6;
/// Upper bound of the terms per direction of a flat finite panel [-]
/// (cost ~ (terms^2)^3 per load case). Chosen by the port: 6 x 8 terms are
/// within 0.5 % of 8 x 30 up to an aspect ratio of 6, in compression as in
/// shear (validation tests).
pub const MAX_FINITE_TERMS: usize = 8;
/// Upper bounds of the terms of a curved panel [-], per direction and of their
/// product (the unknowns of w): first of the solution over all load cases, then
/// of its check with the governing case. Chosen by the port for the run time,
/// which grows with the third power of the product; what the second bound cuts
/// off shows in the convergence check.
pub const CURVED_TERM_LIMITS: [(usize, usize); 2] = [(12, 96), (24, 240)];
/// Terms of a curved panel per natural half-wave of its shell
/// ([`shell_half_wave_mm`]) along and across the panel [-]. Under axial
/// compression the shell buckles in these waves along the panel, so the series
/// must reach them with a reserve; the waves across the panel (shear) are
/// longer. Chosen by the port: with them a sandwich panel of R = 1 m is within
/// 0.5 % of 30 terms; 8 terms gave 38 % too much in shear at b/a = 4 and 7 %
/// too much in compression at a/b = 3.
pub const CURVED_TERMS_PER_WAVE: [f64; 2] = [1.15, 0.85];
/// Series terms across a long panel [-] (shear: k = 5.35 within 1 %).
pub const LONG_TERMS: usize = 8;
/// Additional terms of the convergence check of the governing case [-], at
/// least.
pub const CONVERGENCE_EXTRA_TERMS: usize = 2;
/// Up to this multiple of the governing face mode the plate factor of a panel
/// is checked for convergence too [-]: a value that falls with more terms may
/// govern then. Chosen by the port; larger values cost time.
pub const CONVERGENCE_REACH: f64 = 1.25;
/// Relative change of lambda with more terms above which the series goes on
/// ([`REFINEMENT_GROWTH`]) and, at its limit, is not converged [-]. Chosen by the
/// port: 2 % is below the scatter of the stiffness data; the larger-series
/// value (the Ritz value converges from above) is reported in any case.
pub const CONVERGENCE_TOLERANCE: f64 = 0.02;

/// Growth of the terms per direction in every further step of a series that
/// still changes by more than [`CONVERGENCE_TOLERANCE`] [-]. Chosen by the port:
/// smaller steps hide a slow convergence, larger ones cost time.
const REFINEMENT_GROWTH: f64 = 1.25;
/// Upper bound of the products of a finite panel and of the terms across a long
/// panel in these steps [-]. Chosen by the port for the run time: 400 products
/// take about 0.1 s, 600 three times as long, and the panels that are not
/// converged by then (buckles close to shear crimping, error ~ 1/terms) are not
/// converged with 1000 either.
const REFINEMENT_LIMITS: [usize; 2] = [400, 32];
/// Terms per direction of the flat panel without core shear deformation in the
/// value from below ([`Conservative`]) [-]: its series converges fast, 8 terms
/// are within 0.3 % of 20 for the panels of the examples. Chosen by the port.
const BENDING_TERMS: usize = 12;
/// Terms across a bay that is short and wide, per natural wave length a
/// (D22/D11)^(1/4) of a buckle across it [-]: under shear it has a row of oblique
/// waves that [`BENDING_TERMS`] do not reach (width = 20 lengths: 32 % too
/// much). Along the bay [`FINITE_TERMS`] are enough there. Chosen by the port:
/// within 1 % of 48 terms.
const BENDING_TERMS_PER_WAVE: f64 = 1.5;

/// A chord shorter than the arc by less than this fraction counts as a
/// straight segment (curvature 0) [-]: 1 - c/s = s^2/(24 R^2) = 1e-4 is
/// R = 20 s. The curvature parameter Z = s^2/(R t) is then s/(20 t): below 1,
/// without effect on lambda, up to s/t = 20, and a small gain left out
/// (conservative) for thinner walls. Chosen by the port.
pub const FLAT_ARC_CHORD: f64 = 1e-4;

/// Criterion of a construction.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Criterion {
    /// Sandwich: no buckling up to ULTIMATE load, RF = lambda/j.
    Ultimate,
    /// Thin solid laminate: no buckling up to LIMIT load, RF = lambda
    /// (post-buckling beyond limit allowed; strength via the stress RF).
    Limit,
}

/// Governing instability.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum BucklingMode {
    /// Panel buckling (Ritz).
    Panel,
    /// Face wrinkling (sandwich).
    Wrinkling,
    /// Intracell dimpling (honeycomb sandwich).
    Dimpling,
    /// Shear crimping: the faces shift against each other, only the core
    /// resists (sandwich).
    Crimping,
    /// Column buckling of a cap on the elastic foundation of the web or
    /// wall ("Gurtknicken").
    ColumnBuckling,
    /// Local crippling of the plate elements of a cap profile (empirical
    /// curve).
    Crippling,
}

impl BucklingMode {
    /// German label (listing, diagnostics).
    pub fn label(self) -> &'static str {
        match self {
            BucklingMode::Panel => "Plattenbeulen",
            BucklingMode::Wrinkling => "Knittern",
            BucklingMode::Dimpling => "Dimpling",
            BucklingMode::Crimping => "Crimping",
            BucklingMode::ColumnBuckling => "Gurtknicken",
            BucklingMode::Crippling => "Crippling",
        }
    }
}

/// The buckling modes an evaluation covers (default: all). A mode that is
/// left out is not computed, so every panel reports the governing load
/// case of the remaining modes (filtering a finished report would keep the
/// load case of the mode left out).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BucklingModes {
    /// Panel buckling (Ritz).
    pub panel: bool,
    /// Face wrinkling.
    pub wrinkling: bool,
    /// Intracell dimpling.
    pub dimpling: bool,
    /// Shear crimping.
    pub crimping: bool,
    /// Column buckling of caps.
    pub column_buckling: bool,
    /// Crippling of cap profiles. Without it the column check also omits
    /// the interaction with the crippling stress, which is never above the
    /// crippling load.
    pub crippling: bool,
}

impl BucklingModes {
    pub const ALL: BucklingModes = BucklingModes {
        panel: true,
        wrinkling: true,
        dimpling: true,
        crimping: true,
        column_buckling: true,
        crippling: true,
    };
}

/// Buckling result of one panel at one station (governing load case).
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct PanelResult {
    /// Owner key ("wing", "wing/aileron", "fuselage/rear", ...).
    pub component: String,
    pub zone: String,
    pub stack: String,
    pub construction: Construction,
    pub criterion: Criterion,
    pub axis: PanelAxis,
    /// Station of the cross section [m].
    pub station_m: f64,
    /// Index of the cross section: into `sections` of the component's
    /// deck result (fuselage: the horizontal run), or into the stations of
    /// the control surface.
    pub section_index: usize,
    /// First and last contour segment of the panel (indices into the
    /// section's `segments`; first > last: the panel wraps around the
    /// start of a closed contour).
    pub segments: [usize; 2],
    /// Width along the contour [mm].
    pub width_mm: f64,
    /// Length between ribs/frames [mm]; null: long panel.
    pub length_mm: Option<f64>,
    /// Smallest radius of curvature across the panel [mm]; null: flat.
    pub radius_mm: Option<f64>,
    /// Governing load case and title; null if no load case loads the
    /// panel in compression or shear.
    pub load_case: Option<usize>,
    pub load_case_title: Option<String>,
    pub mode: Option<BucklingMode>,
    /// Critical load factor lambda of the governing case relative to the
    /// LIMIT load (all modes); null: no instability.
    pub load_factor: Option<f64>,
    /// Panel-buckling factor of the governing case (Ritz).
    pub panel_factor: Option<f64>,
    /// Half-wavelength of a long panel [mm].
    pub half_wavelength_mm: Option<f64>,
    /// Classical (perfect-shell) plate factor of the governing case when
    /// the imperfection knock-down was applied; null otherwise.
    pub classical_panel_factor: Option<f64>,
    /// SP-8007 knock-down factor gamma applied to the curvature gain of
    /// the governing case (curved panel under axial compression: the
    /// axial factor, with shear between it and 0.67 where it is above
    /// 0.67; under shear without compression: 0.67); null: flat panel,
    /// tension only, or no gain from the curvature.
    pub knock_down: Option<f64>,
    /// Face wrinkling and dimpling factors of the governing case (null:
    /// not a sandwich, no compression, or not evaluable).
    pub wrinkling_factor: Option<f64>,
    pub dimpling_factor: Option<f64>,
    /// Shear crimping with its own smallest margin over all load cases
    /// (null: not a sandwich or no compression).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub crimping: Option<CrimpingResult>,
    /// Membrane loads of the governing case: smallest N_x and largest
    /// |N_xy| over the panel [N/mm] (LIMIT, tension positive).
    pub nx_min_n_per_mm: Option<f64>,
    pub nxy_max_n_per_mm: Option<f64>,
    /// RF or MoS (see `margin_kind` of the run); null = no instability.
    pub margin: Option<f64>,
    /// Criterion fulfilled (null = no instability = fulfilled).
    pub sufficient: Option<bool>,
    /// The Ritz value changed by less than 2 % with more terms, or it cannot
    /// govern (checked where the panel mode governs or is close to the
    /// governing one). False: `panel_factor` is a conservative value from below
    /// (docs/BUCKLING.md "What does not converge"), not the Ritz value.
    pub converged: bool,
    /// Spar-cap crippling details (mode "crippling" only).
    pub cap: Option<CapCrippling>,
    /// German notes (not evaluated parts, assumptions).
    pub notes: Vec<String>,
}

/// Shear crimping of a sandwich panel: the load case with the smallest
/// margin ([`sandwich::crimping_factor`]).
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CrimpingResult {
    pub load_case: usize,
    pub load_case_title: Option<String>,
    /// Critical load factor relative to the LIMIT load.
    pub load_factor: f64,
    /// RF or MoS (see `margin_kind` of the run).
    pub margin: f64,
    pub sufficient: bool,
}

/// Spar-cap crippling: the cap strip as a column on the elastic
/// (Winkler) foundation of the web ([`crate::buckling::foundation`]).
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct CapCrippling {
    /// Bending stiffness of the cap out of the skin plane, D*11 b
    /// [N mm^2] (D* = D - B A^-1 B of the cap stack, b = cap width).
    pub bending_stiffness_n_mm2: f64,
    /// Web height carrying the cap [mm] (a sill cap: width of the side
    /// wall panel below it).
    pub web_height_mm: f64,
    /// Foundation modulus k = (1/a22)/h of the web (a sill cap: 3 D22*/h^3
    /// of the side wall) [N/mm^2]; null: the web or wall has no lay-up
    /// zone (spar cap: not evaluated; sill cap: Euler column).
    pub foundation_modulus_n_per_mm2: Option<f64>,
    /// Critical compressive force of the cap [N]; null: not evaluated.
    pub critical_force_n: Option<f64>,
    /// Compressive force of the cap in the governing case [N] (LIMIT).
    pub compressive_force_n: Option<f64>,
    /// Axial stiffness EA of a sill cap profile [N] (its force is the
    /// section run's force times EA / EA of the run); null: spar caps.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub axial_stiffness_n: Option<f64>,
}

impl PanelResult {
    /// Reserve factor of the governing case (lambda/j for sandwich, lambda
    /// for solid laminates); None: no instability.
    pub fn reserve_factor(&self, safety_factor: f64) -> Option<f64> {
        self.load_factor.map(|f| match self.criterion {
            Criterion::Ultimate => f / safety_factor,
            Criterion::Limit => f,
        })
    }

    /// The contour segment `index` of the section belongs to the panel
    /// (range from the first to the last segment, wrapping around the
    /// start of a closed contour; connectors inside included).
    pub fn contains_segment(&self, index: usize) -> bool {
        let [first, last] = self.segments;
        if first <= last {
            (first..=last).contains(&index)
        } else {
            index >= first || index <= last
        }
    }
}

/// Governing panel of a zone.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct ZoneBuckling {
    pub component: String,
    pub zone: String,
    pub stack: String,
    pub construction: Construction,
    pub criterion: Criterion,
    /// Panels evaluated (all stations).
    pub panel_count: usize,
    /// Station, load case, mode and margin of the smallest margin; null if
    /// no panel of the zone has an instability.
    pub station_m: Option<f64>,
    pub load_case_title: Option<String>,
    pub mode: Option<BucklingMode>,
    pub load_factor: Option<f64>,
    pub margin: Option<f64>,
    pub sufficient: Option<bool>,
    /// Per mode with an instability (panel, wrinkling, dimpling, column
    /// buckling, crippling) its smallest margin: a sill cap reports column
    /// buckling and crippling separately (docs/BUCKLING.md "Sill
    /// longerons").
    pub modes: Vec<ModeBuckling>,
    /// Smallest margin against shear crimping of all panels and load cases,
    /// also where another mode governs; null: no compressed sandwich.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub crimping: Option<ModeBuckling>,
}

/// The smallest margin of one buckling mode in a zone.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct ModeBuckling {
    pub mode: BucklingMode,
    pub criterion: Criterion,
    /// Panels with this mode as their governing instability.
    pub panel_count: usize,
    pub station_m: f64,
    pub load_case_title: Option<String>,
    pub load_factor: Option<f64>,
    pub margin: Option<f64>,
    pub sufficient: Option<bool>,
}

impl BucklingMode {
    /// Whether the mode belongs to a cap (column buckling, crippling).
    pub fn is_cap(self) -> bool {
        matches!(self, BucklingMode::ColumnBuckling | BucklingMode::Crippling)
    }

    /// Name in the listing and the run JSON (snake case).
    pub fn key(self) -> &'static str {
        match self {
            BucklingMode::Panel => "panel",
            BucklingMode::Wrinkling => "wrinkling",
            BucklingMode::Dimpling => "dimpling",
            BucklingMode::Crimping => "crimping",
            BucklingMode::ColumnBuckling => "column_buckling",
            BucklingMode::Crippling => "crippling",
        }
    }
}

/// Buckling section of the run document.
#[derive(Clone, Debug, Default, PartialEq, Serialize, JsonSchema)]
pub struct BucklingReport {
    /// "simply_supported" or "clamped".
    pub edges: String,
    /// Per zone the governing panel.
    pub zones: Vec<ZoneBuckling>,
    /// Every panel at every computed station.
    pub panels: Vec<PanelResult>,
    /// Zones with strips too narrow for a plate, and what is checked there.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub narrow_zones: Vec<NarrowZone>,
    /// Bays between two ribs or frames without a computed station, or with
    /// one only at the end with the smaller bending moment: the panels have no
    /// result, or none under the largest load of the bay.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub bays_without_station: Vec<UncheckedBay>,
    /// First-order models of the plate factors ([`PanelSolve::Record`];
    /// the optimizer's sensitivities, not part of the document).
    #[serde(skip)]
    #[schemars(skip)]
    pub linearizations: Vec<PanelLinearization>,
}

/// The strips of a zone narrower than [`MIN_PANEL_WIDTH_PER_THICKNESS`]
/// thicknesses, over all stations and without the caps checked as columns.
/// Slivers narrower than the wall itself (where two walls meet at a corner) are
/// neither listed nor checked.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct NarrowZone {
    pub component: String,
    pub zone: String,
    /// A sandwich: wrinkling, dimpling and crimping of its faces are checked.
    /// A solid strip has no stability check.
    pub faces_checked: bool,
    /// Number of strips (one per station and side).
    pub strips: usize,
    /// Smallest and largest width [mm].
    pub width_range_mm: [f64; 2],
}

/// A bay without a computed station at its more loaded end or inside.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct UncheckedBay {
    pub component: String,
    pub axis: PanelAxis,
    pub start_m: f64,
    pub end_m: f64,
}

/// How the plate factors of the panels are computed.
#[derive(Clone, Copy, Default)]
pub enum PanelSolve<'a> {
    /// The Ritz solution over all load cases (the run).
    #[default]
    Full,
    /// As `Full`, and the linearization of every plate factor is recorded
    /// in [`BucklingReport::linearizations`].
    Record,
    /// The plate factor of a panel of the base report predicted to first
    /// order from its linearization (same geometry, other lay-up and
    /// membrane loads; governing case of the base): ln lambda changes by
    /// the eigenvalue sensitivity ([`ritz::ModeSensitivity`]) times the
    /// stiffness change (analytic ABD derivative,
    /// [`laminate::abd_derivative`]) and the load change. The closed-form
    /// modes (wrinkling, dimpling, crippling, column buckling) are
    /// evaluated exactly; a panel without a linearization is solved.
    Linearized(&'a BucklingReport),
    /// As `Linearized` where only the loads of the panel changed; a panel with
    /// another lay-up than in the base report is solved. A step of one zone
    /// so costs the panels of that zone, not those of the whole component.
    /// A panel whose record was kept there ([`PanelSolve::Decide`]) stays
    /// predicted: its value in the base is a prediction too, and the
    /// difference of a solution to it would be the error of the prediction.
    Redistributed(&'a BucklingReport),
    /// As `Full`, but a panel far from its limit keeps the prediction from its
    /// linearization in `base`, whatever changed: predicted reserve factor
    /// above [`DECIDED_RF`], plate factor within [`DECIDED_CHANGE`] of the
    /// solution it was recorded at, no layer gone or new. Recorded as with
    /// `Record`; a predicted panel keeps its record. For the way to a design,
    /// never for the design itself, and not for a base of other geometry (moved
    /// webs).
    Decide(&'a BucklingReport),
    /// As `Redistributed`, but a panel near its limit (as in `Decide`) is
    /// solved too: every reserve factor reported below [`DECIDED_RF`] is that of
    /// a solution. For the report of what stops a step.
    Explain(&'a BucklingReport),
    /// As `Full`, but the remaining cuts are left out as soon as the panels
    /// of one are rejected: the report is complete only if none is. For a
    /// search that only asks whether a design holds.
    Screen(Screen<'a>),
}

impl PanelSolve<'_> {
    /// Is the report the base of further predictions?
    pub(super) fn records(&self) -> bool {
        matches!(self, PanelSolve::Record | PanelSolve::Decide(_))
    }
}

/// Predicted reserve factor above which a panel does not decide about a design
/// [-]. The prediction keeps the governing case and mode, so it is too high
/// where another one takes over: measured with one ply more or less on the
/// Legacy box skin, up to 1.41 times the solution. With 1.5 none of these panels
/// is below 1 in the solution. About 70 % of the panels lie above it.
const DECIDED_RF: f64 = 1.5;

/// Largest change of ln(plate factor) since the panel was solved [-]. Chosen by
/// the port: the prediction is first order, its error in the mode kept grows with
/// the square of the change (0.02 at 0.2); steps that add up beyond it lead to a
/// new solution.
const DECIDED_CHANGE: f64 = 0.2;

/// See [`PanelSolve::Screen`].
#[derive(Clone, Copy)]
pub struct Screen<'a> {
    /// Are the panels of a cut rejected?
    pub reject: &'a (dyn Fn(&[PanelResult]) -> bool + Sync),
    /// The cut rejected last, looked at first next time (similar designs
    /// fail at the same place); only the run time depends on it.
    pub hint: &'a std::sync::atomic::AtomicUsize,
    /// Panels with the lay-up of this report are predicted as in
    /// [`PanelSolve::Redistributed`].
    pub base: Option<&'a BucklingReport>,
}

/// First-order model of the plate factor of one panel at its governing
/// load case ([`PanelSolve::Linearized`]).
#[derive(Clone, Debug, PartialEq)]
pub struct PanelLinearization {
    component: String,
    zone: String,
    section_index: usize,
    segments: [usize; 2],
    case: usize,
    shear_sign: f64,
    /// Layers of the stack at the station and the core layer index.
    layers: Vec<Lamina>,
    core_index: Option<usize>,
    /// Layers in the design of the report, where the panel was not solved but
    /// predicted from this older record ([`PanelSolve::Decide`]).
    predicted_layers: Option<Vec<Lamina>>,
    /// Stiffness and curvature of every piece and the membrane load of
    /// the case.
    stiffness: ritz::PanelStiffness,
    curvatures: Vec<f64>,
    load: LoadDistribution,
    /// Length of the panel (long panel: the start of its half-wave).
    along: Along,
    /// Classical plate factor (curved panel) and its sensitivity.
    curved_value: f64,
    curved: ritz::ModeSensitivity,
    /// Knock-down applied: plate factor of the flat twin and its
    /// sensitivity.
    flat: Option<(f64, ritz::ModeSensitivity)>,
    /// The series did not converge: the value is that of [`Conservative`], with
    /// the factor of its flat panel without core shear deformation and the
    /// sensitivity of it (None: that panel does not buckle).
    conservative: Option<Option<(f64, ritz::ModeSensitivity)>>,
}

/// Validate the buckling inputs: the cap-crippling zone names and the
/// core materials.
pub fn validate(project: &Project, errors: &mut Vec<InputError>) {
    if let Some(settings) = &project.buckling {
        let k = settings.honeycomb_wrinkling_coefficient;
        if !(k.is_finite() && k > 0.0) {
            errors.push(InputError::new(
                "buckling.honeycomb_wrinkling_coefficient",
                format!("must be > 0 (found {k})"),
            ));
        }
        let owners = layup::zone_owners(project);
        for (i, name) in settings.cap_crippling_zones.iter().enumerate() {
            if !owners
                .iter()
                .any(|o| o.zones.iter().any(|z| &z.name == name))
            {
                errors.push(InputError::new(
                    format!("buckling.cap_crippling_zones[{i}]"),
                    format!("unknown lay-up zone \"{name}\""),
                ));
            }
        }
    }
    let Some(laminates) = &project.laminates else {
        return;
    };
    for (i, core) in laminates.core_materials.iter().enumerate() {
        let base = [
            (
                "e_through_thickness_mpa".to_string(),
                core.e_through_thickness_mpa,
            ),
            ("cell_size_mm".to_string(), core.cell_size_mm),
        ];
        let sets = core.conditions.iter().enumerate().map(|(k, set)| {
            let name = format!("conditions[{k}].e_through_thickness_mpa");
            (name, set.e_through_thickness_mpa)
        });
        for (name, value) in base.into_iter().chain(sets) {
            if let Some(value) = value {
                if !(value.is_finite() && value > 0.0) {
                    errors.push(InputError::new(
                        format!("laminates.core_materials[{i}].{name}"),
                        format!("must be > 0 (found {value})"),
                    ));
                }
            }
        }
    }
}

/// Load basis of a section run with its coefficients per load case.
pub(super) struct RunBasis<'a> {
    pub(super) section: &'a SectionOut,
    /// Per case: [N_x factor, shear-force factor, torsion factor].
    pub(super) factors: Vec<[f64; 3]>,
}

/// A load case of a cut: title and per run factors.
pub(super) struct CutCase {
    pub(super) number: usize,
    pub(super) title: Option<String>,
}

/// A cross section with its load cases (wing: one run; fuselage: the
/// vertical and the horizontal run superposed per load-case pair).
pub(super) struct Cut<'a> {
    pub(super) section_index: usize,
    pub(super) position_m: f64,
    pub(super) runs: Vec<RunBasis<'a>>,
    pub(super) cases: Vec<CutCase>,
}

impl Cut<'_> {
    /// Resultant of the envelope bending moments of the runs [N m].
    fn bending_moment_n_m(&self) -> f64 {
        let moment = |section: &SectionOut| match section.run {
            SectionRun::FuselageHorizontal => section.loads.bending_moment_z_n_m,
            _ => section.loads.bending_moment_x_n_m,
        };
        let moments = self.runs.iter().map(|run| moment(run.section));
        moments.fold(0.0, f64::hypot)
    }
}

fn ratio(value: f64, reference: f64) -> f64 {
    if reference == 0.0 {
        0.0
    } else {
        value / reference
    }
}

/// Factors of load case `lc` in a run (the scaling of the section
/// stresses in the strength evaluation: MX/MX_ref, Q/Q_ref, -MD/MT).
fn run_factors(section: &SectionOut, lc: usize) -> [f64; 3] {
    let Some(row) = section.load_case_loads.iter().find(|r| r.load_case == lc) else {
        return [0.0; 3];
    };
    let loads = &section.loads;
    let horizontal = matches!(section.run, SectionRun::FuselageHorizontal);
    let (mx_ref, q_ref) = if horizontal {
        (loads.bending_moment_z_n_m, loads.horizontal_shear_force_n)
    } else {
        (loads.bending_moment_x_n_m, loads.shear_force_n)
    };
    [
        ratio(row.bending_moment_n_m, mx_ref),
        ratio(row.shear_force_n, q_ref),
        ratio(-row.torsion_moment_n_m, loads.torsion_moment_n_m),
    ]
}

/// Cuts of a wing/tail deck or of a control surface (sections already as
/// output records): one run, every load case.
fn wing_cuts<'a>(
    sections: &'a [SectionOut],
    title: &dyn Fn(usize) -> Option<String>,
) -> Vec<Cut<'a>> {
    sections
        .iter()
        .enumerate()
        .filter(|(_, s)| s.solution.is_some())
        .map(|(index, section)| {
            let numbers: Vec<usize> = section
                .load_case_loads
                .iter()
                .map(|r| r.load_case)
                .collect();
            Cut {
                section_index: index,
                position_m: section.position_m,
                runs: vec![RunBasis {
                    section,
                    factors: numbers.iter().map(|&n| run_factors(section, n)).collect(),
                }],
                cases: numbers
                    .iter()
                    .map(|&n| CutCase {
                        number: n,
                        title: title(n),
                    })
                    .collect(),
            }
        })
        .collect()
}

/// Cuts of a fuselage deck: per RUMP card the vertical and horizontal run,
/// per RULA card the pair (vertical case, horizontal case).
fn fuselage_cuts(output: &crate::output::json::Output) -> Vec<Cut<'_>> {
    let sections = &output.sections;
    output
        .fuselage
        .stations
        .iter()
        .filter_map(|station| {
            let horizontal = sections.get(station.section_index_horizontal?)?;
            horizontal.solution.as_ref()?;
            let vertical = station
                .section_index_vertical
                .and_then(|i| sections.get(i))
                .filter(|v| {
                    v.solution.as_ref().map(|s| s.segments.len())
                        == horizontal.solution.as_ref().map(|s| s.segments.len())
                });
            let pairs = &output.fuselage.load_cases;
            let mut runs = vec![RunBasis {
                section: horizontal,
                factors: pairs
                    .iter()
                    .map(|p| run_factors(horizontal, p.load_case_horizontal))
                    .collect(),
            }];
            if let Some(vertical) = vertical {
                runs.push(RunBasis {
                    section: vertical,
                    factors: pairs
                        .iter()
                        .map(|p| {
                            let [nx, q, _] = run_factors(vertical, p.load_case_vertical);
                            [nx, q, 0.0]
                        })
                        .collect(),
                });
            }
            Some(Cut {
                section_index: station.section_index_horizontal?,
                position_m: horizontal.position_m,
                runs,
                cases: pairs
                    .iter()
                    .map(|p| CutCase {
                        number: p.load_case_horizontal,
                        title: Some(p.title.trim().to_string()),
                    })
                    .collect(),
            })
        })
        .collect()
}

/// A panel: segment indices (connectors excluded) of one zone and shell.
struct SegmentRun {
    shell: i32,
    segments: Vec<usize>,
    /// The run starts / ends at an opening of the contour (a free edge).
    open_start: bool,
    open_end: bool,
}

impl SegmentRun {
    /// Width along the contour [mm]; `segments`: the contour of the cut.
    fn width_mm(&self, segments: &[SegmentOut]) -> f64 {
        self.segments
            .iter()
            .map(|&i| segments[i].arc_length_cm * MM_PER_CM)
            .sum()
    }
}

/// Two contour points [cm] of the section result count as the same point
/// when closing a contour. Chosen by the port: the end of the last and
/// the start of the first segment come from the same profile point (up to
/// the sign of zero and rounding of the walk, ~1e-12 cm); 1e-6 cm is far
/// below any segment length.
const CONTOUR_CLOSE_CM: f64 = 1e-6;

/// Smallest gap [cm] between two walls that is an opening of the contour
/// (EINT shell 0): far above the rounding of the walk, far below a
/// canopy cutout.
const OPENING_GAP_CM: f64 = 0.1;

fn same_point(a: (f64, f64), b: (f64, f64)) -> bool {
    (a.0 - b.0).abs() < CONTOUR_CLOSE_CM && (a.1 - b.1).abs() < CONTOUR_CLOSE_CM
}

/// Runs of consecutive segments of the same zone and shell; a gap in the
/// contour (an opening, EINT shell 0: the next wall starts away from the
/// end of the previous one by more than the connectors between them
/// bridge) ends a run.
fn segment_runs(segments: &[SegmentOut]) -> Vec<SegmentRun> {
    let mut runs: Vec<(usize, SegmentRun)> = Vec::new();
    let mut previous_end: Option<(f64, f64)> = None;
    let mut bridged = 0.0;
    for (i, s) in segments.iter().enumerate() {
        if s.connector {
            bridged += (s.x2_cm - s.x1_cm).hypot(s.y2_cm - s.y1_cm);
            continue;
        }
        let gap = previous_end
            .is_some_and(|(x, y)| (s.x1_cm - x).hypot(s.y1_cm - y) > bridged + OPENING_GAP_CM);
        previous_end = Some((s.x2_cm, s.y2_cm));
        bridged = 0.0;
        if gap {
            if let Some((_, previous)) = runs.last_mut() {
                previous.open_end = true;
            }
        }
        match runs.last_mut() {
            Some((zone, run)) if !gap && *zone == s.zone && run.shell == s.laminate => {
                run.segments.push(i)
            }
            _ => runs.push((
                s.zone,
                SegmentRun {
                    shell: s.laminate,
                    segments: vec![i],
                    open_start: gap,
                    open_end: false,
                },
            )),
        }
    }
    // an opening over the contour start: the contour does not close
    if let (Some(first), Some(last)) = (
        segments.iter().find(|s| !s.connector),
        segments.iter().rev().find(|s| !s.connector),
    ) {
        if (first.x1_cm - last.x2_cm).hypot(first.y1_cm - last.y2_cm) > OPENING_GAP_CM {
            if let Some((_, run)) = runs.first_mut() {
                run.open_start = true;
            }
            if let Some((_, run)) = runs.last_mut() {
                run.open_end = true;
            }
        }
    }
    // a closed contour starting inside a panel: join the last and the first
    if runs.len() > 1 {
        let (first, last) = (&runs[0], &runs[runs.len() - 1]);
        let start = &segments[first.1.segments[0]];
        let end = &segments[*last.1.segments.last().expect("non-empty run")];
        if first.0 == last.0
            && first.1.shell == last.1.shell
            && same_point((end.x2_cm, end.y2_cm), (start.x1_cm, start.y1_cm))
        {
            let (_, last) = runs.pop().expect("two runs");
            let mut joined = last.segments;
            joined.extend(&runs[0].1.segments);
            runs[0].1.segments = joined;
            runs[0].1.open_start = last.open_start;
        }
    }
    runs.into_iter().map(|(_, run)| run).collect()
}

/// Curvature 1/R [1/mm] of a segment from its arc length s and chord c
/// (circular arc: c = 2 R sin(s/(2 R))); 0 for a straight segment.
pub fn arc_curvature(arc_mm: f64, chord_mm: f64) -> f64 {
    if arc_mm <= 0.0 || chord_mm >= arc_mm * (1.0 - FLAT_ARC_CHORD) {
        return 0.0;
    }
    let target = (chord_mm / arc_mm).max(0.0);
    // sin(t)/t = target for the half angle t in (0, pi]
    let (mut low, mut high) = (0.0_f64, PI);
    for _ in 0..100 {
        let mid = 0.5 * (low + high);
        if mid.sin() / mid > target {
            low = mid;
        } else {
            high = mid;
        }
    }
    let half_angle = 0.5 * (low + high);
    2.0 * half_angle / arc_mm
}

/// Lay-up of a zone at a station: laminas and the sandwich parts.
struct ZoneLayup {
    layers: Vec<Lamina>,
    construction: Construction,
    /// (outer face, inner face, core thickness [mm], core material).
    sandwich: Option<(Vec<Lamina>, Vec<Lamina>, f64, CoreMaterial)>,
    /// Index of the core layer.
    core_index: Option<usize>,
    /// Transverse shear moduli of the core in the laminate axes [MPa]: the
    /// ribbon runs at the angle of the core layer.
    core_shear_mpa: [f64; 3],
}

fn zone_layup(
    laminates: &Laminates,
    stack: &Stack,
    distributions: &[&[SpanValue]],
    y_m: f64,
) -> Option<ZoneLayup> {
    let laminas = layup::stack_laminas(laminates, stack, distributions, y_m)?;
    let layers: Vec<Lamina> = laminas.iter().map(|(l, _)| *l).collect();
    let construction = layup::construction(stack);
    let core_position = stack.layers.iter().position(|l| l.core.is_some());
    let parts = core_position.and_then(|c| {
        let core = laminates
            .core_materials
            .iter()
            .find(|m| Some(&m.name) == stack.layers[c].core.as_ref())?
            .clone();
        let core_mm = layers[c].thickness_mm;
        let outer: Vec<Lamina> = layers[..c]
            .iter()
            .filter(|l| l.strength.is_some())
            .copied()
            .collect();
        let inner: Vec<Lamina> = layers[c + 1..]
            .iter()
            .filter(|l| l.strength.is_some())
            .copied()
            .collect();
        Some((outer, inner, core_mm, core))
    });
    let core_shear_mpa =
        core_position
            .zip(parts.as_ref())
            .map_or([0.0; 3], |(c, (_, _, _, core))| {
                sandwich::turned_shear_moduli(
                    core.shear_modulus_xz_mpa,
                    core.shear_modulus_yz_mpa,
                    stack.layers[c].angle_deg.unwrap_or(0.0),
                )
            });
    Some(ZoneLayup {
        core_shear_mpa,
        layers,
        construction,
        sandwich: parts,
        core_index: core_position,
    })
}

fn thickness(layers: &[Lamina]) -> f64 {
    layers.iter().map(|l| l.thickness_mm).sum()
}

/// One evaluated panel: model and loads.
struct PanelModel {
    panel: Panel,
    /// Load distributions: per run [N_x, N_xy from Q, N_xy from MT].
    loads: Vec<LoadDistribution>,
}

impl PanelModel {
    fn coefficients(&self, cut: &Cut, case: usize, shear_sign: f64) -> Vec<f64> {
        let mut c = Vec::with_capacity(self.loads.len());
        for run in &cut.runs {
            let f = run.factors[case];
            c.extend([f[0], shear_sign * f[1], shear_sign * f[2]]);
        }
        c
    }

    /// Membrane load (N_x, N_y, N_xy) at the start and end of every piece.
    fn point_loads(&self, coefficients: &[f64]) -> Vec<[f64; 3]> {
        let pieces = self.panel.pieces.len();
        let mut out = vec![[0.0; 3]; 2 * pieces];
        for (dist, &c) in self.loads.iter().zip(coefficients) {
            for (p, load) in dist.pieces.iter().enumerate() {
                for end in 0..2 {
                    out[2 * p + end][0] += c * load.nx[end];
                    out[2 * p + end][1] += c * load.ny[end];
                    out[2 * p + end][2] += c * load.nxy[end];
                }
            }
        }
        out
    }
}

/// Knock-down of a curved panel: SP-8007 axial factor gamma (None: not
/// evaluable) and the same panel without curvature
/// ([`crate::buckling::imperfection`]); the factor of a load case follows
/// from [`imperfection::load_case_factor`].
struct KnockDown<'a> {
    axial_gamma: Option<f64>,
    flat: &'a PanelModel,
}

/// Natural half-wave of a curved wall under axial compression [mm]: the
/// axisymmetric buckle of a cylinder, a wall strip D = D11 on the elastic
/// foundation C = 1/(a22 R^2) of the hoops. The minimum of N = D k^2/(1 + D
/// k^2/S) + C/k^2 over the wave number k is at pi/k = pi (D/C)^(1/4) sqrt(1 -
/// N0/(2 S)), N0 = 2 sqrt(D C) (isotropic: 1.73 sqrt(R t)). A soft core
/// (transverse shear stiffness S) shortens the wave down to shear crimping; the
/// square root is limited to 1/2, where the load is already within 7 % of the
/// crimping load S that has its own check. None: a flat piece.
fn shell_half_wave_mm(piece: &PanelPiece) -> Option<f64> {
    let stiffness = &piece.stiffness;
    let bending = stiffness.d[0][0];
    let hoops = piece.curvature_per_mm.powi(2) / laminate::invert3(&stiffness.a)?[1][1];
    let load = 2.0 * (bending * hoops).sqrt();
    let core = stiffness
        .transverse_shear
        .map_or(0.0, |s| load / (2.0 * s[0].min(s[1])));
    let wave = PI * (bending / hoops).powf(0.25) * (1.0 - core).max(0.25).sqrt();
    (wave > 0.0 && wave.is_finite()).then_some(wave)
}

/// Series terms a panel needs: those of a flat one and, if it is curved, those
/// for the half-waves of its shell (along the panel for the shortest one).
fn needed_terms(along: Along, panel: &Panel) -> Terms {
    let width = panel.width_mm();
    let waves: Vec<(f64, f64)> = panel
        .pieces
        .iter()
        .filter_map(|p| Some((shell_half_wave_mm(p)?, p.width_mm)))
        .collect();
    let shortest = waves.iter().map(|w| w.0).fold(f64::INFINITY, f64::min);
    let [per_wave_along, per_wave_across] = CURVED_TERMS_PER_WAVE;
    let across = per_wave_across * waves.iter().map(|(wave, b)| b / wave).sum::<f64>();
    let flat = |ratio: f64| {
        ((FINITE_TERMS as f64 * ratio).ceil() as usize).clamp(FINITE_TERMS, MAX_FINITE_TERMS)
    };
    match along {
        Along::Finite { length_mm } => Terms {
            along: flat(length_mm / width)
                .max((per_wave_along * length_mm / shortest).ceil() as usize),
            across: flat(width / length_mm).max(across.ceil() as usize),
        },
        Along::Wave { .. } => Terms {
            along: 1,
            across: LONG_TERMS.max(across.ceil() as usize),
        },
    }
}

/// `terms` within the bounds (per direction, product) of
/// [`CURVED_TERM_LIMITS`]; the terms of a flat panel always fit.
fn limited(terms: Terms, (each, product): (usize, usize)) -> Terms {
    let along = terms.along.min(each);
    let across = terms.across.min(each);
    if along * across <= product {
        return Terms { along, across };
    }
    // both are above the flat bound or one is far above it: keep the ratio,
    // but not less than a flat panel gets
    let shrink = (product as f64 / (along * across) as f64).sqrt();
    let part = |count: usize| ((count as f64 * shrink) as usize).max(MAX_FINITE_TERMS.min(count));
    let along = part(along).min(product / MAX_FINITE_TERMS.min(across));
    Terms {
        along,
        across: across.min(product / along),
    }
}

/// Series terms of the first solution of a panel over all load cases.
fn base_terms(along: Along, panel: &Panel) -> Terms {
    limited(needed_terms(along, panel), CURVED_TERM_LIMITS[0])
}

/// Series terms of the convergence check: all a curved panel needs within the
/// second bound of [`CURVED_TERM_LIMITS`], and more than the `first` ones.
fn check_terms(along: Along, panel: &Panel, first: Terms) -> Terms {
    let limited = limited(needed_terms(along, panel), CURVED_TERM_LIMITS[1]);
    Terms {
        along: match along {
            Along::Finite { .. } => limited.along.max(first.along + CONVERGENCE_EXTRA_TERMS),
            Along::Wave { .. } => first.along,
        },
        across: limited.across.max(first.across + CONVERGENCE_EXTRA_TERMS),
    }
}

/// The terms of the next step of a series that has not converged with `terms`;
/// None beyond [`REFINEMENT_LIMITS`].
fn further_terms(along: Along, terms: Terms) -> Option<Terms> {
    let more = |count: usize| {
        (count + CONVERGENCE_EXTRA_TERMS).max((count as f64 * REFINEMENT_GROWTH).round() as usize)
    };
    let across = more(terms.across);
    let [products, long] = REFINEMENT_LIMITS;
    match along {
        Along::Finite { .. } => {
            let along = more(terms.along);
            (along * across <= products).then_some(Terms { along, across })
        }
        Along::Wave { .. } => (across <= long).then_some(Terms { across, ..terms }),
    }
}

/// Limit of a series that converges slowly, from its last step from `before` to
/// `after` terms and values: an error proportional to 1/(terms per direction),
/// as buckles close to shear crimping have it, leaves
/// (v_before - v_after) n_before/(n_after - n_before) to go; a faster
/// convergence leaves less, so the value is on the safe side. It says nothing
/// where the terms do not resolve the waves ([`Conservative::resolved`]).
fn extrapolated(along: Along, before: (Terms, f64), after: (Terms, f64)) -> Option<f64> {
    let size = |t: Terms| match along {
        Along::Finite { .. } => ((t.along * t.across) as f64).sqrt(),
        Along::Wave { .. } => t.across as f64,
    };
    let (n0, n1) = (size(before.0), size(after.0));
    let limit = after.1 - (before.1 - after.1).max(0.0) * n0 / (n1 - n0);
    (n1 > n0 && limit > 0.0).then_some(limit)
}

/// Value from below for a panel whose series does not converge
/// (docs/BUCKLING.md "What does not converge").
///
/// * Curved: the smallest factor of a plane wave under the local load
///   ([`local_wave_factor`]).
/// * Flat (also the flat twin of the knock-down): shear deformation of the core
///   and bending in series, 1/lambda = 1/lambda_bending + 1/lambda_crimping,
///   with the Ritz value of the panel without shear deformation, whose series
///   converges fast, and the smallest crimping factor of all points. The sum
///   lets the faces slide in the direction of the slope only, which is too
///   stiff if D or S differ along and across; the same sum for the plane wave,
///   whose exact factor is known, gives the reduction for that. So the value is
///   exact in uniform compression and nowhere below the plane wave.
struct Conservative<'a> {
    model: &'a PanelModel,
    along: Along,
    /// Load of the case.
    load: LoadDistribution,
}

impl Conservative<'_> {
    /// The panel flat and without core shear deformation.
    fn bending_panel(&self) -> Panel {
        let mut panel = self.model.panel.clone();
        for piece in &mut panel.pieces {
            piece.curvature_per_mm = 0.0;
            piece.stiffness.transverse_shear = None;
        }
        panel
    }

    /// Series terms of [`Self::bending_panel`].
    fn bending_terms(&self) -> Terms {
        let Along::Finite { length_mm } = self.along else {
            return Terms {
                along: 1,
                across: BENDING_TERMS,
            };
        };
        let waves: f64 = self
            .model
            .panel
            .pieces
            .iter()
            .map(|p| {
                let d = &p.stiffness.d;
                p.width_mm / length_mm * (d[0][0] / d[1][1]).powf(0.25)
            })
            .sum();
        let across = (BENDING_TERMS_PER_WAVE * waves).ceil() as usize;
        if across <= BENDING_TERMS {
            return Terms {
                along: BENDING_TERMS,
                across: BENDING_TERMS,
            };
        }
        Terms {
            along: FINITE_TERMS,
            across: across.min(REFINEMENT_LIMITS[0] / FINITE_TERMS),
        }
    }

    /// Load factor of [`Self::bending_panel`] and its half-wave (long panel);
    /// None: it does not buckle.
    fn bending(&self) -> Option<(f64, Along)> {
        let (panel, loads) = (self.bending_panel(), std::slice::from_ref(&self.load));
        match self.along {
            Along::Finite { .. } => {
                let terms = self.bending_terms();
                ritz::single_critical_factor(&panel, loads, &[1.0], self.along, terms)
                    .map(|value| (value, self.along))
            }
            Along::Wave { .. } => {
                let long = ritz::prepare_long(&panel, loads, self.bending_terms());
                let (value, half_wavelength_mm) = ritz::long_critical_factor(&long, &[1.0])?;
                Some((value, Along::Wave { half_wavelength_mm }))
            }
        }
    }

    /// [`Self::bending`] with its sensitivity.
    fn bending_sensitivity(&self) -> Option<(f64, ritz::ModeSensitivity)> {
        let (value, along) = self.bending()?;
        let terms = self.bending_terms();
        let loads = std::slice::from_ref(&self.load);
        let sensitivity =
            ritz::mode_sensitivity(&self.bending_panel(), loads, &[1.0], along, terms)?;
        Some((value, sensitivity))
    }

    /// Longest half-waves of the panel along and across [mm].
    fn longest_waves_mm(&self) -> [f64; 2] {
        let width = self.model.panel.width_mm();
        match self.along {
            Along::Finite { length_mm } => [length_mm, width],
            Along::Wave { .. } => [ritz::LONG_PANEL_LONGEST_WAVE * width, width],
        }
    }

    /// Smallest shear-crimping factor of all points [-]; infinite: none.
    fn crimping(&self) -> f64 {
        let pieces = self.model.panel.pieces.iter().zip(&self.load.pieces);
        pieces
            .filter_map(|(piece, l)| Some((piece.stiffness.transverse_shear?, l)))
            .flat_map(|(shear, l)| {
                [0, 1].map(|e| sandwich::crimping_factor(shear, [l.nx[e], l.ny[e], l.nxy[e]]))
            })
            .flatten()
            .fold(f64::INFINITY, f64::min)
    }

    /// Whether a series of `terms` with the plate factor `value` sees the waves
    /// that can govern: it has the terms needed ([`needed_terms`]), or no plane
    /// wave shorter than it resolves ([`CURVED_TERMS_PER_WAVE`]) buckles below
    /// `value` under the local load. Waves at shear crimping do not count, it
    /// has its own check.
    fn resolved(&self, terms: Terms, value: f64) -> bool {
        let panel = &self.model.panel;
        let needed = needed_terms(self.along, panel);
        let finite = matches!(self.along, Along::Finite { .. });
        if terms.across >= needed.across && (!finite || terms.along >= needed.along) {
            return true;
        }
        let longest = self.longest_waves_mm();
        let [per_wave_along, per_wave_across] = CURVED_TERMS_PER_WAVE;
        let shorter = [
            finite.then(|| [longest[0] * per_wave_along / terms.along as f64, longest[1]]),
            Some([
                longest[0],
                longest[1] * per_wave_across / terms.across as f64,
            ]),
        ];
        let least = value.min(self.crimping()) / (1.0 + CONVERGENCE_TOLERANCE);
        shorter
            .into_iter()
            .flatten()
            .filter_map(|longest| local_wave_factor(panel, &self.load, longest))
            .all(|wave| wave >= least)
    }

    /// Set the plate factor of `outcome` to the value from below, with the
    /// knock-down `gamma` of the load case and the factor `bending` of
    /// [`Self::bending`]. False: no such value.
    fn apply(&self, outcome: &mut PanelOutcome, bending: Option<f64>, gamma: Option<f64>) -> bool {
        let panel = &self.model.panel;
        let (longest, crimping) = (self.longest_waves_mm(), self.crimping());
        let wave = |panel: &Panel| {
            local_wave_factor(panel, &self.load, longest)
                .unwrap_or(f64::INFINITY)
                .min(crimping)
        };
        let curved_panel = panel.pieces.iter().any(|p| p.curvature_per_mm != 0.0);
        let flat = || {
            let mut flat = panel.clone();
            for piece in &mut flat.pieces {
                piece.curvature_per_mm = 0.0;
            }
            let exact = wave(&flat);
            // no buckling in bending: the wave alone
            let Some(bending) = bending else {
                return exact;
            };
            let in_series = |bending: f64| 1.0 / (1.0 / bending + 1.0 / crimping);
            let without_shear = local_wave_factor(&self.bending_panel(), &self.load, longest);
            let reduction = without_shear.map_or(1.0, |w| exact / in_series(w));
            (in_series(bending) * reduction.min(1.0)).max(exact)
        };
        let value = if curved_panel { wave(panel) } else { flat() };
        if !value.is_finite() {
            return false;
        }
        outcome.curved_panel = Some(value);
        outcome.panel = Some(value);
        outcome.knock_down = None;
        if let Some(gamma) = gamma.filter(|_| curved_panel) {
            let flat = flat();
            if value > flat {
                outcome.panel = Some(imperfection::knocked_down(flat, value, gamma));
                outcome.knock_down = Some((gamma, flat));
            }
        }
        outcome.settle();
        true
    }
}

/// Governing load case and mode of a panel over all cases; `plate_mode`:
/// with panel buckling (else only the face checks).
fn evaluate_panel(
    model: &PanelModel,
    cut: &Cut,
    along: Along,
    face: Option<&FaceCheck>,
    knock_down: Option<KnockDown>,
    plate_mode: bool,
) -> (PanelOutcome, bool) {
    let width = model.panel.width_mm();
    let terms = base_terms(along, &model.panel);
    enum Prepared {
        Finite(Option<ritz::Prepared>),
        Long(ritz::LongPanel),
    }
    let prepare = |m: &PanelModel| match along {
        _ if !plate_mode => Prepared::Finite(None),
        Along::Finite { .. } => Prepared::Finite(ritz::prepare(&m.panel, &m.loads, along, terms)),
        Along::Wave { .. } => Prepared::Long(ritz::prepare_long(&m.panel, &m.loads, terms)),
    };
    let plate_of = |prepared: &Prepared, coefficients: &[f64]| -> Option<(f64, Option<f64>)> {
        match prepared {
            Prepared::Finite(p) => {
                ritz::critical_factor(p.as_ref()?, coefficients).map(|l| (l, None))
            }
            Prepared::Long(long) => {
                ritz::long_critical_factor(long, coefficients).map(|(l, w)| (l, Some(w)))
            }
        }
    };
    let lower_of = |prepared: &Prepared, coefficients: &[f64]| -> Option<f64> {
        match prepared {
            Prepared::Finite(p) => p.as_ref()?.lower_bound(coefficients),
            Prepared::Long(long) => ritz::long_lower_bound(long, coefficients),
        }
    };
    let prepared = prepare(model);
    // the flat twin of a curved panel (knock-down of the curvature gain)
    let flat = knock_down
        .as_ref()
        .map(|k| (k.axial_gamma, prepare(k.flat)));
    // knock-down factor of a load case from its compression and shear
    let case_factor = |nx_min: f64, nxy_max: f64| {
        flat.as_ref()
            .and_then(|(axial, _)| imperfection::load_case_factor(*axial, nx_min, nxy_max))
    };
    let plate = |coefficients: &[f64]| plate_of(&prepared, coefficients);
    // lower bound of the (knocked-down) plate factor: the knocked value
    // lies between the flat and the curved one
    let lower = |coefficients: &[f64], knocked: bool| -> Option<f64> {
        let curved = lower_of(&prepared, coefficients);
        match (&flat, knocked) {
            (Some((_, flat)), true) => {
                let flat = lower_of(flat, coefficients);
                [curved, flat].into_iter().flatten().reduce(f64::min)
            }
            _ => curved,
        }
    };
    let symmetric = model.panel.shear_direction_symmetric();
    let signs: &[f64] = if symmetric { &[1.0] } else { &[1.0, -1.0] };
    // per case: loads, face checks and a lower bound of the plate factor
    let mut candidates: Vec<(f64, PanelOutcome)> = (0..cut.cases.len())
        .map(|case| {
            let mut outcome = closed_form_outcome(model, cut, case, face);
            let knocked = case_factor(outcome.nx_min, outcome.nxy_max).is_some();
            let plate_lower = signs
                .iter()
                .filter_map(|&sign| lower(&model.coefficients(cut, case, sign), knocked))
                .min_by(f64::total_cmp);
            outcome.settle();
            let bound = [plate_lower, outcome.factor]
                .into_iter()
                .flatten()
                .fold(f64::INFINITY, f64::min);
            outcome.panel_possible = plate_lower.is_some();
            (bound, outcome)
        })
        .filter(|(bound, _)| bound.is_finite())
        .collect();
    // exact plate factors in the order of the bounds, until no case can
    // undercut the best one (Weyl bound)
    candidates.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut best: Option<PanelOutcome> = None;
    for (bound, mut outcome) in candidates {
        if best
            .as_ref()
            .and_then(|b| b.factor)
            .is_some_and(|f| bound >= f)
        {
            break;
        }
        if outcome.panel_possible {
            for &sign in signs {
                let c = model.coefficients(cut, outcome.case, sign);
                if let Some((curved, w)) = plate(&c) {
                    // curved panel in compression or shear: SP-8007
                    // knock-down of the curvature gain over the flat twin
                    let knocked = flat
                        .as_ref()
                        .zip(case_factor(outcome.nx_min, outcome.nxy_max))
                        .and_then(|((_, flat), gamma)| {
                            let (flat_value, flat_wave) = plate_of(flat, &c)?;
                            (curved > flat_value).then_some((gamma, flat_value, flat_wave))
                        });
                    let l = knocked.map_or(curved, |(gamma, flat_value, _)| {
                        imperfection::knocked_down(flat_value, curved, gamma)
                    });
                    if outcome.panel.is_none_or(|p| l < p) {
                        outcome.panel = Some(l);
                        outcome.curved_panel = Some(curved);
                        outcome.knock_down = knocked.map(|(g, f, _)| (g, f));
                        outcome.flat_half_wavelength = knocked.and_then(|k| k.2);
                        outcome.half_wavelength = w;
                        outcome.shear_sign = sign;
                        outcome.terms = Some(terms);
                    }
                }
            }
        }
        outcome.settle();
        if outcome.factor.is_some()
            && best.as_ref().is_none_or(|b| {
                b.factor
                    .is_none_or(|f| outcome.factor.is_some_and(|o| o < f))
            })
        {
            best = Some(outcome);
        }
    }
    let Some(mut best) = best else {
        return (PanelOutcome::default(), true);
    };
    // convergence: the governing case with more terms, where the plate mode
    // governs or nearly does (otherwise its accuracy does not change the
    // margin)
    let mut converged = true;
    let near = best
        .panel
        .zip(best.factor)
        .is_some_and(|(plate, governing)| plate <= CONVERGENCE_REACH * governing);
    if let Some(first) = best.curved_panel.filter(|_| near) {
        let c = model.coefficients(cut, best.case, best.shear_sign);
        let solve = |more: Terms, half_wavelength: Option<f64>| match along {
            Along::Finite { .. } => {
                ritz::single_critical_factor(&model.panel, &model.loads, &c, along, more)
                    .map(|l| (l, None))
            }
            Along::Wave { .. } => ritz::long_refined_near(
                &model.panel,
                &model.loads,
                &c,
                more,
                half_wavelength.unwrap_or(width),
            )
            .map(|(l, w)| (l, Some(w))),
        };
        let conservative = Conservative {
            model,
            along,
            load: ritz::combined_load(&model.loads, &c),
        };
        let gamma = case_factor(best.nx_min, best.nxy_max);
        // the value from below, computed once
        let mut lower: Option<Option<PanelOutcome>> = None;
        let (mut value, mut next) = (first, Some(check_terms(along, &model.panel, terms)));
        let (mut last, mut limit) = ((terms, first), None);
        while let Some(more) = next {
            let Some((refined, wave)) = solve(more, best.half_wavelength) else {
                break;
            };
            let resolved = conservative.resolved(more, refined);
            converged = resolved && (value - refined).abs() <= CONVERGENCE_TOLERANCE * refined;
            limit = extrapolated(along, last, (more, refined)).filter(|_| resolved);
            last = (more, refined);
            if refined < value {
                value = refined;
                best.curved_panel = Some(value);
                best.terms = Some(more);
                best.panel = Some(match best.knock_down {
                    Some((gamma, flat_value)) => {
                        imperfection::knocked_down(flat_value, value, gamma)
                    }
                    None => value,
                });
                if wave.is_some() {
                    best.half_wavelength = wave;
                }
            }
            best.settle();
            if converged {
                break;
            }
            let lower = lower.get_or_insert_with(|| {
                let mut lower = best.clone();
                let bending = conservative.bending().map(|b| b.0);
                conservative
                    .apply(&mut lower, bending, gamma)
                    .then_some(lower)
            });
            // a local mode is below the plate factor whatever its exact value,
            // or both values enclose it
            let reach = |factor: f64| factor / (1.0 + CONVERGENCE_TOLERANCE);
            if let Some(lowest) = lower.as_ref().and_then(|l| l.panel) {
                let local = [best.wrinkling, best.dimpling, best.crimping]
                    .into_iter()
                    .flatten()
                    .chain(best.panel)
                    .fold(f64::INFINITY, f64::min);
                if lowest >= reach(local) {
                    converged = true;
                    break;
                }
            }
            next = further_terms(along, more);
        }
        if !converged {
            // the larger of the two values from below
            let knocked = |value: f64| match best.knock_down {
                Some((gamma, flat)) => imperfection::knocked_down(flat, value, gamma),
                None => value,
            };
            let limit = limit.map(|l| (l, knocked(l)));
            let lower = lower
                .flatten()
                .filter(|l| l.panel < best.panel && l.panel > limit.map(|l| l.1));
            if let Some(lower) = lower {
                best = PanelOutcome {
                    conservative: true,
                    ..lower
                };
            } else if let Some((curved, panel)) = limit {
                best.curved_panel = Some(curved);
                best.panel = Some(panel);
                best.settle();
            }
        }
    }
    (best, converged)
}

/// The linearization of the plate factor of an evaluated panel
/// ([`PanelSolve::Record`]); None without a plate factor.
#[allow(clippy::too_many_arguments)]
fn linearize_panel(
    outcome: &PanelOutcome,
    model: &PanelModel,
    flat_panel: Option<&Panel>,
    cut: &Cut,
    along: Along,
    lay: &ZoneLayup,
    stiffness: ritz::PanelStiffness,
    key: (&str, &str, usize, [usize; 2]),
) -> Option<PanelLinearization> {
    let curved_value = outcome.curved_panel?;
    let terms = outcome.terms?;
    let c = model.coefficients(cut, outcome.case, outcome.shear_sign);
    let wave = |w: Option<f64>| match along {
        Along::Finite { .. } => Some(along),
        Along::Wave { .. } => w.map(|half_wavelength_mm| Along::Wave { half_wavelength_mm }),
    };
    let curved = ritz::mode_sensitivity(
        &model.panel,
        &model.loads,
        &c,
        wave(outcome.half_wavelength)?,
        terms,
    )?;
    let conservative = outcome.conservative.then(|| {
        Conservative {
            model,
            along,
            load: ritz::combined_load(&model.loads, &c),
        }
        .bending_sensitivity()
    });
    let flat = match outcome.knock_down.filter(|_| !outcome.conservative) {
        Some((_, flat_value)) => {
            // the flat twin's value is the one of the first series terms
            let sens = ritz::mode_sensitivity(
                flat_panel?,
                &model.loads,
                &c,
                wave(outcome.flat_half_wavelength)?,
                base_terms(along, &model.panel),
            )?;
            Some((flat_value, sens))
        }
        None => None,
    };
    Some(PanelLinearization {
        component: key.0.to_string(),
        zone: key.1.to_string(),
        section_index: key.2,
        segments: key.3,
        case: outcome.case,
        shear_sign: outcome.shear_sign,
        layers: lay.layers.clone(),
        core_index: lay.core_index,
        predicted_layers: None,
        stiffness,
        curvatures: model
            .panel
            .pieces
            .iter()
            .map(|p| p.curvature_per_mm)
            .collect(),
        load: ritz::combined_load(&model.loads, &c),
        along,
        curved_value,
        curved,
        flat,
        conservative,
    })
}

/// Do the layers of the record and of the lay-up correspond one to one, but for
/// their thicknesses?
fn same_layers(base: &PanelLinearization, lay: &ZoneLayup) -> bool {
    let mut layers = base.layers.iter().zip(&lay.layers);
    base.layers.len() == lay.layers.len()
        && base.core_index == lay.core_index
        && layers.all(|(a, b)| a.elastic == b.elastic && a.angle_deg == b.angle_deg)
}

/// Stiffness change of a panel from the base linearization to the lay-up
/// `lay` (analytic derivative when the layers correspond one to one, else
/// the difference of the stiffnesses).
fn stiffness_change(
    base: &PanelLinearization,
    lay: &ZoneLayup,
    stack_abd: &laminate::Abd,
) -> ritz::PanelStiffness {
    if !same_layers(base, lay) {
        let shear = base
            .stiffness
            .transverse_shear
            .zip(transverse_shear_of(lay));
        let sub = |a: &laminate::Matrix3, b: &laminate::Matrix3| {
            let mut out = *a;
            for i in 0..3 {
                for j in 0..3 {
                    out[i][j] -= b[i][j];
                }
            }
            out
        };
        return ritz::PanelStiffness {
            a: sub(&stack_abd.a, &base.stiffness.a),
            b: sub(&stack_abd.b, &base.stiffness.b),
            d: sub(&stack_abd.d, &base.stiffness.d),
            transverse_shear: base
                .stiffness
                .transverse_shear
                .map(|_| shear.map_or([0.0; 3], |(old, new)| [0, 1, 2].map(|i| new[i] - old[i]))),
        };
    }
    let dt: Vec<f64> = base
        .layers
        .iter()
        .zip(&lay.layers)
        .map(|(a, b)| b.thickness_mm - a.thickness_mm)
        .collect();
    let derivative = laminate::abd_derivative(&base.layers, &dt);
    let transverse_shear = base.stiffness.transverse_shear.map(|_| {
        let Some(c) = base.core_index.filter(|_| lay.sandwich.is_some()) else {
            return [0.0; 3];
        };
        let face = |range: &mut dyn Iterator<Item = usize>| -> (f64, f64) {
            range
                .filter(|&k| base.layers[k].strength.is_some())
                .fold((0.0, 0.0), |(t, d), k| {
                    (t + base.layers[k].thickness_mm, d + dt[k])
                })
        };
        let (outer, d_outer) = face(&mut (0..c));
        let (inner, d_inner) = face(&mut (c + 1..base.layers.len()));
        let core_mm = base.layers[c].thickness_mm;
        let distance = core_mm + 0.5 * (outer + inner);
        let d_distance = dt[c] + 0.5 * (d_outer + d_inner);
        lay.core_shear_mpa
            .map(|g| sandwich::shear_stiffness_derivative(g, distance, core_mm, d_distance, dt[c]))
    });
    ritz::PanelStiffness {
        a: derivative.a,
        b: derivative.b,
        d: derivative.d,
        transverse_shear,
    }
}

/// Transverse shear stiffness [xz, yz, coupling] of a sandwich lay-up
/// [N/mm].
fn transverse_shear_of(lay: &ZoneLayup) -> Option<[f64; 3]> {
    lay.sandwich.as_ref().map(|(outer, inner, core_mm, _)| {
        let d = core_mm + 0.5 * (thickness(outer) + thickness(inner));
        lay.core_shear_mpa
            .map(|g| sandwich::shear_stiffness(g, d, *core_mm))
    })
}

/// The plate factor of a panel predicted from the base linearization
/// ([`PanelSolve::Linearized`]) at the base's governing case, with the
/// exact closed-form modes of that case; None if the case or the model
/// does not match.
fn predict_panel(
    base: &PanelLinearization,
    model: &PanelModel,
    cut: &Cut,
    lay: &ZoneLayup,
    stack_abd: &laminate::Abd,
    face: Option<&FaceCheck>,
) -> Option<PanelOutcome> {
    if base.case >= cut.cases.len() || model.panel.pieces.len() != base.load.pieces.len() {
        return None;
    }
    let change = stiffness_change(base, lay, stack_abd);
    let changes = vec![change; model.panel.pieces.len()];
    let c = model.coefficients(cut, base.case, base.shear_sign);
    let load = ritz::combined_load(&model.loads, &c);
    let load_change = LoadDistribution {
        pieces: load
            .pieces
            .iter()
            .zip(&base.load.pieces)
            .map(|(new, old)| PieceLoad {
                nx: [new.nx[0] - old.nx[0], new.nx[1] - old.nx[1]],
                ny: [new.ny[0] - old.ny[0], new.ny[1] - old.ny[1]],
                nxy: [new.nxy[0] - old.nxy[0], new.nxy[1] - old.nxy[1]],
            })
            .collect(),
    };
    let predict = |value: f64, sens: &ritz::ModeSensitivity| {
        // Rayleigh quotient with the recorded mode: the work of the loads
        // enters as a quotient, exact for a proportional load change
        let load = sens.load_log_change(&load_change);
        let load_factor = if load < 0.5 {
            1.0 / (1.0 - load)
        } else {
            load.exp()
        };
        value * sens.stiffness_log_change(&changes).exp() * load_factor
    };
    // the contour, and with it the curvature, follows the wall thickness
    let curvature_change: Vec<f64> = model
        .panel
        .pieces
        .iter()
        .zip(&base.curvatures)
        .map(|(p, k)| p.curvature_per_mm - k)
        .collect();
    let curved = predict(base.curved_value, &base.curved)
        * base.curved.curvature_log_change(&curvature_change).exp();
    let mut outcome = closed_form_outcome(model, cut, base.case, face);
    outcome.shear_sign = base.shear_sign;
    outcome.curved_panel = Some(curved);
    outcome.panel = Some(curved);
    let max_curvature = model
        .panel
        .pieces
        .iter()
        .map(|p| p.curvature_per_mm)
        .fold(0.0, f64::max);
    // the factor of the load case as in `evaluate_panel`: the prediction at the
    // unchanged design is the solution
    let (a, d) = (&stack_abd.a, &stack_abd.d);
    let axial_gamma = (max_curvature > 0.0)
        .then(|| {
            imperfection::knock_down_factor(1.0 / max_curvature, a[0][0], a[1][1], d[0][0], d[1][1])
        })
        .flatten();
    let gamma = imperfection::load_case_factor(axial_gamma, outcome.nx_min, outcome.nxy_max);
    if let Some(bending) = &base.conservative {
        // the value from below: exact but for the factor in bending
        let bending = bending.as_ref().map(|(value, sens)| predict(*value, sens));
        outcome.conservative = Conservative {
            model,
            along: base.along,
            load,
        }
        .apply(&mut outcome, bending, gamma.filter(|_| max_curvature > 0.0));
        return Some(outcome);
    }
    if let Some((flat_value, sens)) = &base.flat {
        let flat = predict(*flat_value, sens);
        if let Some(gamma) = gamma {
            outcome.panel = Some(imperfection::knocked_down(flat, curved, gamma));
            outcome.knock_down = Some((gamma, flat));
        }
    }
    outcome.settle();
    Some(outcome)
}

/// Is the predicted panel far enough from its limit, and near enough to its
/// solution, to keep the prediction ([`PanelSolve::Decide`])? `required`: the
/// load factor of RF 1.
fn cannot_decide(predicted: &PanelOutcome, base: &PanelLinearization, required: f64) -> bool {
    let change = |f: f64| (f / base.curved_value).ln().abs();
    predicted.factor.is_some_and(|f| f > DECIDED_RF * required)
        && predicted
            .curved_panel
            .is_some_and(|f| change(f) < DECIDED_CHANGE)
}

/// Result of the load-case loop of a panel.
#[derive(Clone, Debug, Default)]
struct PanelOutcome {
    case: usize,
    /// Plate factor (knocked down for a curved panel in compression or shear).
    panel: Option<f64>,
    /// Classical plate factor of the (curved) panel.
    curved_panel: Option<f64>,
    /// Applied knock-down: (gamma, plate factor of the flat twin).
    knock_down: Option<(f64, f64)>,
    half_wavelength: Option<f64>,
    shear_sign: f64,
    wrinkling: Option<f64>,
    dimpling: Option<f64>,
    crimping: Option<f64>,
    nx_min: f64,
    nxy_max: f64,
    factor: Option<f64>,
    mode: Option<BucklingMode>,
    /// The Weyl bound admits panel buckling under this case.
    panel_possible: bool,
    /// Series terms of `curved_panel` (more after the convergence check).
    terms: Option<Terms>,
    /// Half-wavelength of the flat twin's value (long panel).
    flat_half_wavelength: Option<f64>,
    /// `panel` is the value of [`Conservative`].
    conservative: bool,
}

impl PanelOutcome {
    fn settle(&mut self) {
        let candidates = [
            (self.panel, BucklingMode::Panel),
            (self.wrinkling, BucklingMode::Wrinkling),
            (self.dimpling, BucklingMode::Dimpling),
            (self.crimping, BucklingMode::Crimping),
        ];
        let governing = candidates
            .iter()
            .filter_map(|(v, m)| v.map(|v| (v, *m)))
            .min_by(|a, b| a.0.total_cmp(&b.0));
        self.factor = governing.map(|g| g.0);
        self.mode = governing.map(|g| g.1);
    }
}

/// Margin of a load factor: RF = lambda/j (sandwich, ultimate) or lambda
/// (solid, limit); MoS = RF - 1.
pub fn margin(
    load_factor: f64,
    criterion: Criterion,
    safety_factor: f64,
    setting: MarginSetting,
) -> (f64, bool) {
    let rf = match criterion {
        Criterion::Ultimate => load_factor / safety_factor,
        Criterion::Limit => load_factor,
    };
    let value = match setting {
        MarginSetting::Rf => rf,
        MarginSetting::Mos => rf - 1.0,
    };
    (value, rf >= 1.0)
}

/// An owner's sections with titles (deck run or control surface).
pub(super) struct OwnerCuts<'a> {
    pub(super) owner: String,
    pub(super) axis: PanelAxis,
    pub(super) cuts: Vec<Cut<'a>>,
    /// Index of the deck run; None: a control surface.
    pub(super) run_index: Option<usize>,
}

/// Sections of the control surfaces as output records: (owner key,
/// sections, case titles).
pub(super) type SurfaceSections = Vec<(String, Vec<SectionOut>, Vec<String>)>;

/// The control-surface sections as output records.
pub(super) fn surface_sections(surfaces: &[super::control::SurfaceResult]) -> SurfaceSections {
    surfaces
        .iter()
        .map(|s| {
            (
                format!("{}/{}", s.parent.key(), s.name),
                s.sections
                    .iter()
                    .enumerate()
                    .map(|(i, st)| crate::output::json::section_output(i, st))
                    .collect(),
                s.cases.iter().map(|c| c.case.title.clone()).collect(),
            )
        })
        .collect()
}

/// The cuts of every deck run and control surface.
pub(super) fn owner_cuts<'a>(
    runs: &'a [DeckRun],
    surface_sections: &'a SurfaceSections,
) -> Vec<OwnerCuts<'a>> {
    let mut all: Vec<OwnerCuts> = Vec::new();
    for (run_index, run) in runs.iter().enumerate() {
        let output = &run.output;
        let (owner, axis, cuts) = match run.deck.kind {
            ComponentKind::Wing | ComponentKind::HorizontalTail | ComponentKind::VerticalTail => {
                (run.deck.kind.key().to_string(), PanelAxis::Span, None)
            }
            ComponentKind::FuselageSegment => (
                format!("fuselage/{}", run.deck.name),
                PanelAxis::Fuselage,
                Some(fuselage_cuts(output)),
            ),
        };
        let cuts = cuts.unwrap_or_else(|| {
            wing_cuts(&output.sections, &|n| super::summary::case_title(output, n))
        });
        all.push(OwnerCuts {
            owner,
            axis,
            cuts,
            run_index: Some(run_index),
        });
    }
    for (owner, sections, titles) in surface_sections {
        let cuts = wing_cuts(sections, &|n| titles.get(n.wrapping_sub(1)).cloned());
        all.push(OwnerCuts {
            owner: owner.clone(),
            axis: PanelAxis::Span,
            cuts,
            run_index: None,
        });
    }
    all
}

/// Evaluate all panels of a built and run project.
pub fn evaluate(built: &Built, runs: &[DeckRun]) -> BucklingReport {
    evaluate_parts(&built.project, &built.derived, &built.surfaces, runs)
}

/// Evaluate the panels of the given deck runs and control surfaces (the
/// optimizer evaluates one component at a time).
pub fn evaluate_parts(
    project: &Project,
    derived: &super::derive::Derived,
    surfaces: &[super::control::SurfaceResult],
    runs: &[DeckRun],
) -> BucklingReport {
    evaluate_parts_with(
        project,
        derived,
        surfaces,
        runs,
        PanelSolve::Full,
        BucklingModes::ALL,
    )
}

/// [`evaluate_parts`] with the plate factors computed as `solve` says and
/// only the given `modes`.
pub fn evaluate_parts_with(
    project: &Project,
    derived: &super::derive::Derived,
    surfaces: &[super::control::SurfaceResult],
    runs: &[DeckRun],
    solve: PanelSolve,
    modes: BucklingModes,
) -> BucklingReport {
    let settings = project.buckling.clone().unwrap_or_default();
    let edges = match settings.edges {
        BucklingEdges::SimplySupported => Edges::SimplySupported,
        BucklingEdges::Clamped => Edges::Clamped,
    };
    let mut report = BucklingReport {
        edges: match settings.edges {
            BucklingEdges::SimplySupported => "simply_supported".into(),
            BucklingEdges::Clamped => "clamped".into(),
        },
        ..Default::default()
    };
    let Some(laminates) = &project.laminates else {
        return report;
    };
    let boundaries = panel_boundaries(project, derived);
    let owners = layup::zone_owners(project);
    // zones of the sill longerons (fuselage owners only)
    let sill_zones: Vec<String> = project
        .components
        .fuselage
        .iter()
        .flat_map(|f| &f.cutouts)
        .filter_map(|c| c.sill_longeron.as_ref().map(|s| s.zone.clone()))
        .collect();
    let surface_sections = surface_sections(surfaces);
    let all = owner_cuts(runs, &surface_sections);
    // jobs: every cut of every owner with zones; evaluated in parallel
    // (independent), results in job order
    let mut jobs = Vec::new();
    for owner_cuts in &all {
        let Some(owner) = owners.iter().find(|o| o.key == owner_cuts.owner) else {
            continue;
        };
        if owner.zones.is_empty() {
            continue;
        }
        let distributions = layup::linear_distributions(owner.structure);
        let bounds = boundaries.iter().find(|b| b.owner == owner_cuts.owner);
        if let Some(bounds) = bounds {
            let stations: Vec<(f64, f64)> = owner_cuts
                .cuts
                .iter()
                .map(|cut| (cut.position_m, cut.bending_moment_n_m()))
                .collect();
            let bays = bays_without_station(bounds, &stations);
            report.bays_without_station.extend(bays);
        }
        for cut in &owner_cuts.cuts {
            for bay_length_mm in bay_lengths_mm(bounds, cut.position_m) {
                jobs.push(CutJob {
                    project,
                    laminates,
                    owner,
                    distributions: distributions.clone(),
                    bay_length_mm,
                    axis: owner_cuts.axis,
                    cut,
                });
            }
        }
    }
    let cut_settings = CutSettings {
        edges,
        cap_zones: &settings.cap_crippling_zones,
        sill_zones: &sill_zones,
        honeycomb_wrinkling_coefficient: settings.honeycomb_wrinkling_coefficient,
        solve,
        modes,
    };
    let next = std::sync::atomic::AtomicUsize::new(0);
    let rejected = std::sync::atomic::AtomicBool::new(false);
    let first = match solve {
        PanelSolve::Screen(s) => s.hint.load(std::sync::atomic::Ordering::Relaxed),
        _ => 0,
    };
    let threads = std::thread::available_parallelism()
        .map_or(1, |n| n.get())
        .min(jobs.len().max(1));
    let mut results: Vec<(usize, CutResult)> = std::thread::scope(|scope| {
        let open = || next.load(std::sync::atomic::Ordering::Relaxed) < jobs.len();
        let workers: Vec<_> = (0..threads)
            .map_while(|_| {
                // no further worker once the others have taken all jobs
                let slot = open().then(WorkerSlot::wait)?;
                open().then_some(slot)
            })
            .map(|slot| {
                scope.spawn(|| {
                    let _slot = slot;
                    let mut done = Vec::new();
                    loop {
                        if rejected.load(std::sync::atomic::Ordering::Relaxed) {
                            break;
                        }
                        let turn = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                        if turn >= jobs.len() {
                            break;
                        }
                        let i = (first + turn) % jobs.len();
                        let result = evaluate_cut(&jobs[i], cut_settings);
                        if let PanelSolve::Screen(screen) = solve {
                            if (screen.reject)(&result.panels) {
                                let order = std::sync::atomic::Ordering::Relaxed;
                                rejected.store(true, order);
                                screen.hint.store(i, order);
                            }
                        }
                        done.push((i, result));
                    }
                    done
                })
            })
            .collect();
        workers
            .into_iter()
            .flat_map(|w| w.join().expect("buckling worker"))
            .collect()
    });
    results.sort_by_key(|(i, _)| *i);
    // a cut on a rib or frame has a job for each of its two bays: the worse
    // of both counts, panel by panel
    let same_cut = |a: usize, b: usize| std::ptr::eq(jobs[a].cut, jobs[b].cut);
    let mut per_cut: Vec<(usize, CutResult)> = Vec::new();
    for (i, result) in results {
        match per_cut.last_mut() {
            Some((k, first)) if same_cut(*k, i) => first.keep_the_worse(result),
            _ => per_cut.push((i, result)),
        }
    }
    for (_, result) in per_cut {
        report.panels.extend(result.panels);
        report.linearizations.extend(result.linearizations);
        for strip in result.narrow {
            let known = report
                .narrow_zones
                .iter_mut()
                .find(|z| z.component == strip.component && z.zone == strip.zone);
            match known {
                Some(zone) => {
                    zone.strips += strip.strips;
                    let ([low, high], [a, b]) = (zone.width_range_mm, strip.width_range_mm);
                    zone.width_range_mm = [low.min(a), high.max(b)];
                }
                None => report.narrow_zones.push(strip),
            }
        }
    }
    report.zones = zone_summary(project, &report.panels);
    report
}

/// Ribs or frames divide the owner into bays (else its panels are long).
fn has_bays(bounds: &PanelBoundaries) -> bool {
    bounds.stations_m.len() > 2 || (bounds.stations_m.len() == 2 && bounds.ends_on_frames)
}

/// Indices of the bays of a station; empty: a long panel without bays. A
/// station on a rib or frame is the end of two bays: the loads may grow in
/// either direction (wing: inwards, forward fuselage: aft), so it belongs to
/// both. A station beyond the ends belongs to the last bay.
fn bays_of(bounds: &PanelBoundaries, position_m: f64) -> Vec<usize> {
    if !has_bays(bounds) {
        return Vec::new();
    }
    let stations = &bounds.stations_m;
    let tolerance = crate::tolerance::DERIVED_POSITION_M;
    let touches = |w: &[f64]| position_m >= w[0] - tolerance && position_m <= w[1] + tolerance;
    let bays: Vec<usize> = (0..stations.len() - 1)
        .filter(|&i| touches(&stations[i..=i + 1]))
        .collect();
    if bays.is_empty() {
        return vec![stations.len() - 2];
    }
    bays
}

/// The panel lengths [mm] to evaluate at a station, one per bay of a
/// different length; None: a long panel.
fn bay_lengths_mm(bounds: Option<&PanelBoundaries>, position_m: f64) -> Vec<Option<f64>> {
    let mut lengths: Vec<f64> = Vec::new();
    if let Some(bounds) = bounds {
        for i in bays_of(bounds, position_m) {
            let length = (bounds.stations_m[i + 1] - bounds.stations_m[i]) * MM_PER_M;
            let tolerance = crate::tolerance::DERIVED_POSITION_M * MM_PER_M;
            if !lengths.iter().any(|l| (l - length).abs() < 2.0 * tolerance) {
                lengths.push(length);
            }
        }
    }
    if lengths.is_empty() {
        return vec![None];
    }
    lengths.into_iter().map(Some).collect()
}

/// The bays of an owner without a computed station, or with one only at the
/// less loaded of their two ends. `stations`: position [m] and bending moment
/// [N m] of the computed stations. The loads at the end without a station are
/// not known; the next station beyond it tells in which direction they grow.
fn bays_without_station(bounds: &PanelBoundaries, stations: &[(f64, f64)]) -> Vec<UncheckedBay> {
    if !has_bays(bounds) {
        return Vec::new();
    }
    let tolerance = crate::tolerance::DERIVED_POSITION_M;
    let checked = |bay: usize, start: f64, end: f64| {
        let own: Vec<&(f64, f64)> = stations
            .iter()
            .filter(|(position, _)| bays_of(bounds, *position).contains(&bay))
            .collect();
        let at = |rib: f64| own.iter().find(|(p, _)| (p - rib).abs() <= tolerance);
        let (moment, beyond) = match (at(start), at(end)) {
            (Some((_, moment)), None) if own.len() == 1 => {
                let behind = stations.iter().filter(|(p, _)| *p > end);
                (*moment, behind.min_by(|a, b| a.0.total_cmp(&b.0)))
            }
            (None, Some((_, moment))) if own.len() == 1 => {
                let before = stations.iter().filter(|(p, _)| *p < start);
                (*moment, before.max_by(|a, b| a.0.total_cmp(&b.0)))
            }
            // a station inside or at both ends, or none
            _ => return !own.is_empty(),
        };
        beyond.is_none_or(|(_, next)| *next <= moment)
    };
    let bays = bounds.stations_m.windows(2).enumerate();
    bays.filter(|(i, ends)| !checked(*i, ends[0], ends[1]))
        .map(|(_, ends)| UncheckedBay {
            component: bounds.owner.clone(),
            axis: bounds.axis,
            start_m: ends[0],
            end_m: ends[1],
        })
        .collect()
}

/// One cross section to evaluate with the length of one of its bays, the
/// owner and its lay-up zones.
struct CutJob<'a> {
    project: &'a Project,
    laminates: &'a Laminates,
    owner: &'a layup::ZoneOwner<'a>,
    /// Linear thickness distributions of the owner's structure.
    distributions: Vec<&'a [SpanValue]>,
    /// Length of the bay at the cut [mm]; None: long panels.
    bay_length_mm: Option<f64>,
    axis: PanelAxis,
    cut: &'a Cut<'a>,
}

impl<'a> CutJob<'a> {
    /// The lay-up zone of a shell and its lay-up at the cut; None: a shell
    /// without a zone or without a valid stack.
    fn lay_of(&self, shell: i32) -> Option<(&'a LayupZone, ZoneLayup)> {
        let zone = self
            .owner
            .zones
            .iter()
            .find(|z| z.shell == i64::from(shell))?;
        Some((zone, self.lay_of_stack(&zone.stack)?))
    }

    /// The lay-up of the named stack at the cut.
    fn lay_of_stack(&self, name: &str) -> Option<ZoneLayup> {
        let stack = layup::stack(self.laminates, name)?;
        zone_layup(
            self.laminates,
            stack,
            &self.distributions,
            self.cut.position_m,
        )
    }
}

/// What is evaluated at every cut, the same for all jobs.
#[derive(Clone, Copy)]
struct CutSettings<'a> {
    edges: Edges,
    /// Zones of the spar caps checked for column buckling.
    cap_zones: &'a [String],
    /// Zones of the sill longerons.
    sill_zones: &'a [String],
    /// `buckling.honeycomb_wrinkling_coefficient` [-].
    honeycomb_wrinkling_coefficient: f64,
    solve: PanelSolve<'a>,
    modes: BucklingModes,
}

/// The results of one cut.
#[derive(Default)]
struct CutResult {
    panels: Vec<PanelResult>,
    linearizations: Vec<PanelLinearization>,
    /// One entry per narrow strip.
    narrow: Vec<NarrowZone>,
}

impl CutResult {
    /// Take over every panel of `other` (the same cut with the length of its
    /// other bay) that has the smaller load factor, with its linearization.
    fn keep_the_worse(&mut self, other: CutResult) {
        // the lay-up and the segments of the cut are the same, so the panels
        // of both results are the same ones in the same order
        debug_assert_eq!(self.panels.len(), other.panels.len());
        let worse = |a: &PanelResult, b: &PanelResult| {
            b.load_factor.unwrap_or(f64::INFINITY) < a.load_factor.unwrap_or(f64::INFINITY)
        };
        let of_panel = |l: &PanelLinearization, p: &PanelResult| {
            l.component == p.component && l.zone == p.zone && l.segments == p.segments
        };
        let mut linearizations = other.linearizations;
        for (panel, candidate) in self.panels.iter_mut().zip(other.panels) {
            if panel.segments != candidate.segments || !worse(panel, &candidate) {
                continue;
            }
            self.linearizations.retain(|l| !of_panel(l, &candidate));
            if let Some(i) = linearizations.iter().position(|l| of_panel(l, &candidate)) {
                self.linearizations.push(linearizations.swap_remove(i));
            }
            *panel = candidate;
        }
    }
}

/// Evaluate the panels and caps of one cut.
fn evaluate_cut(job: &CutJob, settings: CutSettings) -> CutResult {
    let mut result = CutResult::default();
    let CutJob {
        project,
        owner,
        axis,
        cut,
        ..
    } = *job;
    let CutSettings {
        edges,
        cap_zones,
        sill_zones,
        honeycomb_wrinkling_coefficient,
        solve,
        modes,
    } = settings;
    let primary = cut.runs[0].section;
    let Some(solution) = &primary.solution else {
        return result;
    };
    let segments = &solution.segments;
    let runs = segment_runs(segments);
    let depth_cm = section_depth_cm(solution);
    // a sill cap with a free edge at the opening: a column whatever its
    // thickness (as a plate its free edge would count as supported, and a
    // thinner cap would pass more easily)
    let is_sill = |r: &SegmentRun| sill_run(owner, r, sill_zones) && (r.open_start || r.open_end);
    let layups: Vec<Option<(&LayupZone, ZoneLayup)>> =
        runs.iter().map(|run| job.lay_of(run.shell)).collect();
    // narrow runs (spar caps, longerons): candidates of the cap checks
    let narrow: Vec<usize> = (0..runs.len())
        .filter(|&i| {
            layups[i].as_ref().is_some_and(|(_, lay)| {
                let least = MIN_PANEL_WIDTH_PER_THICKNESS * thickness(&lay.layers);
                runs[i].width_mm(segments) < least || is_sill(&runs[i])
            })
        })
        .collect();
    let mut caps = Vec::new();
    if !cap_zones.is_empty() {
        crippling(job, &runs, &narrow, cap_zones, &mut caps);
    }
    for (run_index, run) in runs.iter().enumerate() {
        let Some((zone, lay)) = &layups[run_index] else {
            continue;
        };
        let width = run.width_mm(segments);
        let run_ends = [run.segments[0], *run.segments.last().expect("non-empty")];
        let is_narrow = narrow.contains(&run_index);
        if is_narrow {
            // checked as a column, or no strip but a corner between two walls
            let is_cap = is_sill(run) || caps.iter().any(|cap| cap.segments == run_ends);
            if is_cap || width < thickness(&lay.layers) {
                continue;
            }
            result.narrow.push(NarrowZone {
                component: owner.key.clone(),
                zone: zone.name.clone(),
                faces_checked: lay.sandwich.is_some(),
                strips: 1,
                width_range_mm: [width; 2],
            });
            // the local modes of the faces do not depend on the width; a
            // solid strip has none
            if lay.sandwich.is_none() {
                continue;
            }
        }
        let mut notes = Vec::new();
        let neighbour = |offset: isize| {
            let n = runs.len() as isize;
            &runs[(run_index as isize + offset).rem_euclid(n) as usize]
        };
        if is_narrow {
            notes.push(format!(
                "schmaler als {MIN_PANEL_WIDTH_PER_THICKNESS:.0} Dicken: nur Knittern, Dimpling \
                 und Crimping, kein Plattenbeulen"
            ));
        } else if run.open_start || run.open_end {
            notes.push(
                "freier Rand am Ausschnitt gelenkig angenommen (unkonservativ: kein Brüstungsgurt)"
                    .into(),
            );
        } else if is_sill(neighbour(-1)) || is_sill(neighbour(1)) {
            notes.push(
                "Rand am Brüstungsgurt gelenkig gestützt (Gurtknicken als eigener Nachweis)".into(),
            );
        }
        let stack_abd = laminate::abd(&lay.layers);
        let stiffness = stiffness_from_abd(&stack_abd, transverse_shear_of(lay));
        let spans = piece_spans(&run.segments, solution, depth_cm);
        let pieces: Vec<PanelPiece> = spans
            .iter()
            .map(|span| {
                let arc = segments[span.segment].arc_length_cm * MM_PER_CM;
                PanelPiece {
                    width_mm: arc * (span.to - span.from),
                    stiffness,
                    curvature_per_mm: segment_curvature(solution, span.segment),
                }
            })
            .collect();
        let max_curvature = pieces
            .iter()
            .map(|p| p.curvature_per_mm)
            .fold(0.0, f64::max);
        // loads: per run three distributions [N/mm]
        let loads: Vec<LoadDistribution> = cut
            .runs
            .iter()
            .filter_map(|basis| basis.section.solution.as_ref())
            .flat_map(|solution| membrane_loads(&spans, solution))
            .collect();
        let model = PanelModel {
            panel: Panel { pieces, edges },
            loads,
        };
        let length_mm = job.bay_length_mm;
        let along = match length_mm {
            Some(a) if a / width <= LONG_PANEL_ASPECT => Along::Finite { length_mm: a },
            _ => Along::Wave {
                half_wavelength_mm: width,
            },
        };
        let face = face_check(lay, modes, honeycomb_wrinkling_coefficient, &mut notes);
        let plate_mode = modes.panel && !is_narrow;
        let criterion = match lay.construction {
            Construction::Sandwich => Criterion::Ultimate,
            Construction::SolidLaminate => Criterion::Limit,
        };
        // curved panel: SP-8007 knock-down with the smallest radius and the
        // flat twin (same panel, curvature 0)
        let flat_model = (max_curvature > 0.0).then(|| PanelModel {
            panel: Panel {
                pieces: model
                    .panel
                    .pieces
                    .iter()
                    .map(|p| PanelPiece {
                        curvature_per_mm: 0.0,
                        ..*p
                    })
                    .collect(),
                edges,
            },
            loads: model.loads.clone(),
        });
        let gamma = flat_model.as_ref().and_then(|_| {
            let (a, d) = (&stack_abd.a, &stack_abd.d);
            imperfection::knock_down_factor(1.0 / max_curvature, a[0][0], a[1][1], d[0][0], d[1][1])
        });
        if flat_model.is_some() && gamma.is_none() {
            notes.push(
                "Imperfektionsabminderung unter Druck nicht bewertbar (A/D nicht positiv)".into(),
            );
        }
        let knock_down = flat_model.as_ref().map(|flat| KnockDown {
            axial_gamma: gamma,
            flat,
        });
        let key = (
            owner.key.as_str(),
            zone.name.as_str(),
            cut.section_index,
            run_ends,
        );
        let base = match solve {
            PanelSolve::Linearized(report)
            | PanelSolve::Redistributed(report)
            | PanelSolve::Decide(report)
            | PanelSolve::Explain(report)
            | PanelSolve::Screen(Screen {
                base: Some(report), ..
            }) => report.linearizations.iter().find(|l| {
                (
                    l.component.as_str(),
                    l.zone.as_str(),
                    l.section_index,
                    l.segments,
                ) == key
            }),
            _ => None,
        };
        let base = base.filter(|l| match solve {
            PanelSolve::Linearized(_) => true,
            PanelSolve::Decide(_) => same_layers(l, lay),
            PanelSolve::Redistributed(_) if l.predicted_layers.is_some() => true,
            _ => l.predicted_layers.as_ref().unwrap_or(&l.layers) == &lay.layers,
        });
        // a panel that has become too narrow for a plate has no plate factor
        let base = base.filter(|_| !is_narrow);
        let predicted =
            base.and_then(|base| predict_panel(base, &model, cut, lay, &stack_abd, face.as_ref()));
        let records = solve.records();
        let predicted = match (solve, base) {
            (PanelSolve::Decide(_) | PanelSolve::Explain(_), Some(base)) => {
                let required = match criterion {
                    Criterion::Ultimate => project.strength.safety_factor,
                    Criterion::Limit => 1.0,
                };
                let kept = predicted.filter(|p| cannot_decide(p, base, required));
                if kept.is_some() && records {
                    result.linearizations.push(PanelLinearization {
                        predicted_layers: Some(lay.layers.clone()),
                        ..base.clone()
                    });
                }
                kept
            }
            _ => predicted,
        };
        let (outcome, converged) = match predicted {
            Some(outcome) => (outcome, true),
            None => {
                let flat_panel = flat_model.as_ref().map(|f| f.panel.clone());
                let (outcome, converged) =
                    evaluate_panel(&model, cut, along, face.as_ref(), knock_down, plate_mode);
                if records {
                    result.linearizations.extend(linearize_panel(
                        &outcome,
                        &model,
                        flat_panel.as_ref(),
                        cut,
                        along,
                        lay,
                        stiffness,
                        key,
                    ));
                }
                (outcome, converged)
            }
        };
        if !converged {
            notes.push(
                "Ritz-Reihe nicht konvergiert (> 2 % mit mehr Gliedern): konservativer Wert \
                 von unten"
                    .into(),
            );
        }
        let evaluated = outcome.factor.is_some();
        let margin_value = outcome.factor.map(|f| {
            margin(
                f,
                criterion,
                project.strength.safety_factor,
                project.strength.margin,
            )
        });
        let case = evaluated.then(|| &cut.cases[outcome.case]);
        // the report names the crimping margin of every panel; the searches
        // of the optimizer need the governing mode only
        let crimping = matches!(solve, PanelSolve::Full)
            .then(|| smallest_crimping(&model, cut, face.as_ref()))
            .flatten()
            .map(|(case, load_factor)| {
                let (margin, sufficient) = margin(
                    load_factor,
                    criterion,
                    project.strength.safety_factor,
                    project.strength.margin,
                );
                CrimpingResult {
                    load_case: cut.cases[case].number,
                    load_case_title: cut.cases[case].title.clone(),
                    load_factor,
                    margin,
                    sufficient,
                }
            });
        result.panels.push(PanelResult {
            crimping,
            component: owner.key.clone(),
            zone: zone.name.clone(),
            stack: zone.stack.clone(),
            construction: lay.construction,
            criterion,
            axis,
            station_m: cut.position_m,
            section_index: cut.section_index,
            segments: run_ends,
            width_mm: width,
            length_mm: length_mm.filter(|a| a / width <= LONG_PANEL_ASPECT),
            radius_mm: (max_curvature > 0.0).then(|| 1.0 / max_curvature),
            load_case: case.map(|c| c.number),
            load_case_title: case.and_then(|c| c.title.clone()),
            mode: outcome.mode,
            load_factor: outcome.factor,
            panel_factor: outcome.panel.filter(|_| evaluated),
            half_wavelength_mm: outcome.half_wavelength.filter(|_| evaluated),
            classical_panel_factor: outcome
                .curved_panel
                .filter(|_| evaluated && outcome.knock_down.is_some()),
            knock_down: outcome.knock_down.filter(|_| evaluated).map(|k| k.0),
            wrinkling_factor: outcome.wrinkling.filter(|_| evaluated),
            dimpling_factor: outcome.dimpling.filter(|_| evaluated),
            nx_min_n_per_mm: evaluated.then_some(outcome.nx_min),
            nxy_max_n_per_mm: evaluated.then_some(outcome.nxy_max),
            margin: margin_value.map(|m| m.0),
            sufficient: margin_value.map(|m| m.1),
            converged,
            cap: None,
            notes,
        });
    }
    if modes.column_buckling {
        result.panels.append(&mut caps);
    }
    if !sill_zones.is_empty() && (modes.column_buckling || modes.crippling) {
        sill_crippling(job, &runs, &narrow, sill_zones, modes, &mut result.panels);
    }
    result
}

/// Governing panel per zone (zones in the order of the zone owners).
fn zone_summary(project: &Project, panels: &[PanelResult]) -> Vec<ZoneBuckling> {
    let mut zones = Vec::new();
    for owner in layup::zone_owners(project) {
        for zone in owner.zones {
            let own: Vec<&PanelResult> = panels
                .iter()
                .filter(|p| p.component == owner.key && p.zone == zone.name)
                .collect();
            let Some(first) = own.first() else {
                continue;
            };
            let governing = own.iter().filter(|p| p.margin.is_some()).min_by(|a, b| {
                a.margin
                    .unwrap_or(f64::INFINITY)
                    .total_cmp(&b.margin.unwrap_or(f64::INFINITY))
            });
            // per mode the panel with the smallest margin
            let mut modes: Vec<ModeBuckling> = Vec::new();
            for panel in own.iter().filter(|p| p.margin.is_some()) {
                let Some(mode) = panel.mode else { continue };
                let entry = ModeBuckling {
                    mode,
                    criterion: panel.criterion,
                    panel_count: 1,
                    station_m: panel.station_m,
                    load_case_title: panel.load_case_title.clone(),
                    load_factor: panel.load_factor,
                    margin: panel.margin,
                    sufficient: panel.sufficient,
                };
                match modes.iter_mut().find(|m| m.mode == mode) {
                    Some(m) => {
                        let count = m.panel_count + 1;
                        if panel.margin < m.margin {
                            *m = entry;
                        }
                        m.panel_count = count;
                    }
                    None => modes.push(entry),
                }
            }
            modes.sort_by_key(|m| m.mode as u8);
            let crimping = own
                .iter()
                .filter_map(|p| Some((p, p.crimping.as_ref()?)))
                .min_by(|a, b| a.1.margin.total_cmp(&b.1.margin))
                .map(|(p, c)| ModeBuckling {
                    mode: BucklingMode::Crimping,
                    criterion: p.criterion,
                    panel_count: own.iter().filter(|p| p.crimping.is_some()).count(),
                    station_m: p.station_m,
                    load_case_title: c.load_case_title.clone(),
                    load_factor: Some(c.load_factor),
                    margin: Some(c.margin),
                    sufficient: Some(c.sufficient),
                });
            zones.push(ZoneBuckling {
                crimping,
                modes,
                component: owner.key.clone(),
                zone: zone.name.clone(),
                stack: zone.stack.clone(),
                construction: first.construction,
                criterion: governing.map_or(first.criterion, |g| g.criterion),
                panel_count: own.len(),
                station_m: governing.map(|g| g.station_m),
                load_case_title: governing.and_then(|g| g.load_case_title.clone()),
                mode: governing.and_then(|g| g.mode),
                load_factor: governing.and_then(|g| g.load_factor),
                margin: governing.and_then(|g| g.margin),
                sufficient: governing.and_then(|g| g.sufficient),
            });
        }
    }
    zones
}

/// Diagnostics: a zone whose criterion is not met (warning), the
/// governing margin of every zone (info), non-converged series (info).
pub fn checks(report: &BucklingReport, setting: MarginSetting) -> Vec<CheckDiagnostic> {
    let label = match setting {
        MarginSetting::Rf => "RF",
        MarginSetting::Mos => "MoS",
    };
    let mut out = Vec::new();
    for zone in &report.zones {
        let criterion = match zone.criterion {
            Criterion::Ultimate => "kein Beulen bis Bruchlast",
            Criterion::Limit => "kein Beulen bis sichere Last",
        };
        let (Some(margin), Some(sufficient)) = (zone.margin, zone.sufficient) else {
            out.push(CheckDiagnostic {
                severity: CheckSeverity::Info,
                component: zone.component.clone(),
                check: "buckling".into(),
                message: format!(
                    "Zone {}: kein Lastfall erzeugt Druck oder Schub in den Feldern",
                    zone.zone
                ),
            });
            continue;
        };
        let message = |margin: f64,
                       sufficient: bool,
                       mode: Option<BucklingMode>,
                       x: f64,
                       case: Option<&str>| CheckDiagnostic {
            severity: if sufficient {
                CheckSeverity::Info
            } else {
                CheckSeverity::Warning
            },
            component: zone.component.clone(),
            check: "buckling".into(),
            message: format!(
                "Zone {} ({criterion}): {label} = {margin:.3} {}, {} bei {x:.3} m, Lastfall {}",
                zone.zone,
                if sufficient {
                    "(ausreichend)"
                } else {
                    "(nicht ausreichend)"
                },
                mode.map(|m| m.label()).unwrap_or("-"),
                case.unwrap_or("-"),
            ),
        };
        // a cap: column buckling and crippling each with its own margin
        if zone.modes.iter().any(|m| m.mode.is_cap()) {
            for m in &zone.modes {
                if let (Some(margin), Some(sufficient)) = (m.margin, m.sufficient) {
                    out.push(message(
                        margin,
                        sufficient,
                        Some(m.mode),
                        m.station_m,
                        m.load_case_title.as_deref(),
                    ));
                }
            }
            continue;
        }
        out.push(message(
            margin,
            sufficient,
            zone.mode,
            zone.station_m.unwrap_or_default(),
            zone.load_case_title.as_deref(),
        ));
    }
    for zone in &report.narrow_zones {
        let [low, high] = zone.width_range_mm;
        out.push(CheckDiagnostic {
            severity: CheckSeverity::Info,
            component: zone.component.clone(),
            check: "buckling_narrow".into(),
            message: format!(
                "Zone {}: {} Streifen mit {low:.0} … {high:.0} mm Breite, schmaler als \
                 {MIN_PANEL_WIDTH_PER_THICKNESS:.0} Dicken: {}",
                zone.zone,
                zone.strips,
                if zone.faces_checked {
                    "nur Knittern, Dimpling und Crimping geprüft, kein Plattenbeulen"
                } else {
                    "kein Stabilitätsnachweis"
                }
            ),
        });
    }
    if !report.bays_without_station.is_empty() {
        let mut owners: Vec<(&str, Vec<String>)> = Vec::new();
        for bay in &report.bays_without_station {
            let range = format!("{:.3} … {:.3} m", bay.start_m, bay.end_m);
            match owners.iter_mut().find(|(name, _)| *name == bay.component) {
                Some((_, ranges)) => ranges.push(range),
                None => owners.push((&bay.component, vec![range])),
            }
        }
        let list: Vec<String> = owners
            .iter()
            .map(|(owner, ranges)| format!("{owner}: {}", ranges.join(", ")))
            .collect();
        out.push(CheckDiagnostic {
            severity: CheckSeverity::Info,
            component: "buckling".into(),
            check: "buckling_bays".into(),
            message: format!(
                "{} Felder zwischen Rippen oder Spanten ohne gerechneten Schnitt oder nur mit \
                 einem am geringer belasteten Ende, dort kein vollständiger Beulnachweis: {}",
                report.bays_without_station.len(),
                list.join("; ")
            ),
        });
    }
    let not_converged = || report.panels.iter().filter(|p| !p.converged);
    let margin_of = |p: &PanelResult| p.margin.unwrap_or(f64::INFINITY);
    let least = not_converged().min_by(|a, b| margin_of(a).total_cmp(&margin_of(b)));
    if let Some(least) = least {
        out.push(CheckDiagnostic {
            // a sufficient margin is safe, an insufficient one may be the fault
            // of the value from below
            severity: if least.sufficient == Some(false) {
                CheckSeverity::Warning
            } else {
                CheckSeverity::Info
            },
            component: "buckling".into(),
            check: "buckling_convergence".into(),
            message: format!(
                "{} Beulfelder: Ritz-Reihe ändert sich mit mehr Gliedern noch um mehr als 2 %; \
                 dafür gilt ein konservativer Wert von unten (Grenzwert der Reihe bei \
                 langsamer Konvergenz oder ebene Welle unter der örtlichen Last); kleinster {label} darunter \
                 {:.3}: {} {} bei {:.3} m",
                not_converged().count(),
                margin_of(least),
                least.component,
                least.zone,
                least.station_m
            ),
        });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tolerance::{FLOAT_EXACT, ROUNDING_NOISE};

    #[test]
    fn arc_curvature_of_a_circle() {
        // quarter circle R = 100: arc 50 pi, chord 100 sqrt 2
        let k = arc_curvature(50.0 * PI, 100.0 * 2.0_f64.sqrt());
        assert!((k - 0.01).abs() < ROUNDING_NOISE);
        assert_eq!(arc_curvature(100.0, 100.0), 0.0);
    }

    /// Sandwich of the term tests: faces 0.25 mm each of E = 70 GPa, face
    /// distance 8 mm, core shear stiffness 480 N/mm.
    fn sandwich_panel(width_mm: f64, radius_mm: Option<f64>) -> Panel {
        let membrane = 70_000.0 * 0.5 / (1.0 - 0.09);
        let a = [
            [membrane, 0.3 * membrane, 0.0],
            [0.3 * membrane, membrane, 0.0],
            [0.0, 0.0, 0.35 * membrane],
        ];
        let stiffness = ritz::PanelStiffness {
            a,
            b: [[0.0; 3]; 3],
            d: a.map(|row| row.map(|v| v * 8.0 * 8.0 / 4.0)),
            transverse_shear: Some([480.0, 480.0, 0.0]),
        };
        Panel {
            pieces: vec![PanelPiece {
                width_mm,
                stiffness,
                curvature_per_mm: radius_mm.map_or(0.0, |r| 1.0 / r),
            }],
            edges: Edges::SimplySupported,
        }
    }

    fn factor(panel: &Panel, length_mm: f64, nx: f64, nxy: f64, terms: Option<Terms>) -> f64 {
        let along = Along::Finite { length_mm };
        let terms = terms.unwrap_or_else(|| check_terms(along, panel, base_terms(along, panel)));
        let load = LoadDistribution::uniform(1, nx, 0.0, nxy);
        ritz::single_critical_factor(panel, &[load], &[1.0], along, terms).unwrap()
    }

    /// Curved sandwich under axial compression. The energy of the buckle
    /// cos(k x) of a cylinder is N = D k^2/(1 + D k^2/S) + C/k^2 with the hoop
    /// foundation C = E t/R^2; its minimum over k is N0 - N0^2/(4 S) with N0 =
    /// 2 sqrt(D C): D = 16 * 38462 = 615385 N mm, C = 35000/1000^2 = 0.035
    /// N/mm^3, N0 = 293.52, S = 480: 293.52 - 44.87 = 248.65 N/mm. A wide or
    /// long panel of many half-waves (0.2 m) lies just above. With the 8 terms
    /// of a flat panel the long one gave 269.3 (a/b = 3) and 278.5 (4.1).
    #[test]
    fn terms_reach_the_short_waves_of_a_curved_panel() {
        let cylinder = 248.65;
        for (length, width) in [(2100.0, 700.0), (2870.0, 700.0), (700.0, 2870.0)] {
            let n = factor(
                &sandwich_panel(width, Some(1000.0)),
                length,
                -1.0,
                0.0,
                None,
            );
            assert!(
                (0.9999..1.02).contains(&(n / cylinder)),
                "{length} x {width}: {n}"
            );
        }
        // its half-wave: pi (D/C)^(1/4) = 203.4 mm, times sqrt(1 - 293.52/960)
        let wave = shell_half_wave_mm(&sandwich_panel(700.0, Some(1000.0)).pieces[0]);
        assert!((wave.unwrap() - 169.5).abs() < 0.2, "{wave:?}");
        assert_eq!(
            shell_half_wave_mm(&sandwich_panel(700.0, None).pieces[0]),
            None
        );
    }

    /// Wide panels in shear, side ratio 4.1. Flat (thin plate, no shear
    /// deformation): k = 5.35 + 4/4.1^2 = 5.59 on the short side (the usual
    /// approximation for simply supported edges, from memory), and the same
    /// with length and width exchanged. Curved: no closed form, so against a
    /// series of 8 x 30 terms; with 8 terms across it was 38 % above.
    #[test]
    fn wide_panels_in_shear() {
        let (short, wide) = (700.0, 2870.0);
        let flat = |width: f64| {
            let mut panel = sandwich_panel(width, None);
            panel.pieces[0].stiffness.transverse_shear = None;
            panel
        };
        let n = factor(&flat(wide), short, 0.0, 1.0, None);
        let k = n * short * short / (PI * PI * 615_384.6);
        assert!((k / 5.588 - 1.0).abs() < 0.03, "k = {k}");
        let exchanged = factor(&flat(short), wide, 0.0, 1.0, None);
        assert!((n / exchanged - 1.0).abs() < 0.01, "{n} {exchanged}");
        for width in [2100.0, wide, 4200.0] {
            let curved = sandwich_panel(width, Some(1000.0));
            let n = factor(&curved, short, 0.0, 1.0, None);
            let fine = Terms {
                along: 8,
                across: 30,
            };
            let reference = factor(&curved, short, 0.0, 1.0, Some(fine));
            assert!((n / reference - 1.0).abs() < 0.01, "{n} {reference}");
        }
    }

    /// Curved sandwich of R = 1 m in axial compression, 8.475 m x 4 m: a bay
    /// that long has 50 of the half-waves of 169.5 mm of
    /// `terms_reach_the_short_waves_of_a_curved_panel`, whose load 248.65 N/mm
    /// (closed form there) counts, while the largest series does not reach it.
    #[test]
    fn a_series_that_does_not_converge_is_not_taken() {
        let closed_form = 248.65;
        let model = PanelModel {
            panel: sandwich_panel(4000.0, Some(1000.0)),
            loads: [-1.0, 0.0, 0.0]
                .map(|nx| LoadDistribution::uniform(1, nx, 0.0, 0.0))
                .to_vec(),
        };
        let along = Along::Finite { length_mm: 8475.0 };
        // only the factors of the case count, not the section
        let [section, _] = membrane::tests::ring_runs(&[(1, 360.0)]);
        let cut = Cut {
            section_index: 0,
            position_m: 0.0,
            runs: vec![RunBasis {
                section: &section,
                factors: vec![[1.0, 0.0, 0.0]],
            }],
            cases: vec![CutCase {
                number: 1,
                title: None,
            }],
        };
        let (outcome, converged) = evaluate_panel(&model, &cut, along, None, None, true);
        let value = outcome.panel.unwrap();
        let largest = check_terms(along, &model.panel, base_terms(along, &model.panel));
        let c = [1.0, 0.0, 0.0];
        let series =
            ritz::single_critical_factor(&model.panel, &model.loads, &c, along, largest).unwrap();
        assert!((value / closed_form - 1.0).abs() < 3e-3, "{value}");
        assert!(!converged);
        assert!(series > 1.03 * closed_form, "{series}");
    }

    /// Value from below of the flat panel a x b [mm] with the bending stiffness
    /// `d` and the core `shear`, under the load (N_x, N_xy).
    fn value_from_below(
        [a, b]: [f64; 2],
        d: laminate::Matrix3,
        shear: Option<[f64; 3]>,
        [nx, nxy]: [f64; 2],
    ) -> f64 {
        let mut panel = sandwich_panel(b, None);
        panel.pieces[0].stiffness.d = d;
        panel.pieces[0].stiffness.transverse_shear = shear;
        let load = LoadDistribution::uniform(1, nx, 0.0, nxy);
        let model = PanelModel {
            panel,
            loads: vec![load.clone()],
        };
        let conservative = Conservative {
            model: &model,
            along: Along::Finite { length_mm: a },
            load,
        };
        let mut outcome = PanelOutcome::default();
        let bending = conservative.bending().map(|b| b.0);
        assert!(conservative.apply(&mut outcome, bending, None));
        outcome.panel.unwrap()
    }

    /// Flat orthotropic sandwich in compression with D12 = D66 = 0, so that
    /// bending and shear along x and across it are independent beams:
    /// N kx^2 = D11 kx^4/(1 + D11 kx^2/S_x) + D22 ky^4/(1 + D22 ky^2/S_y), ky =
    /// pi/b, smallest over kx. The softer core across the panel counts although
    /// the load does not crimp it.
    #[test]
    fn value_from_below_of_an_orthotropic_sandwich() {
        let (d11, d22, sx, sy) = (6.0e5, 6.0e6, 480.0, 290.0);
        let ky2 = (PI / 300.0_f64).powi(2);
        let beam = |d: f64, s: f64, k2: f64| d * k2 * k2 / (1.0 + d * k2 / s);
        let expected = (1..20_000)
            .map(|i| f64::from(i) * 1e-6)
            .filter(|kx2| *kx2 >= (PI / 900.0_f64).powi(2))
            .map(|kx2| (beam(d11, sx, kx2) + beam(d22, sy, ky2)) / kx2)
            .fold(f64::INFINITY, f64::min);
        let d = [[d11, 0.0, 0.0], [0.0, d22, 0.0], [0.0; 3]];
        let value = value_from_below([900.0, 300.0], d, Some([sx, sy, 0.0]), [-1.0, 0.0]);
        // the bending series has whole numbers of half-waves
        assert!(value >= expected * (1.0 - 1e-3), "{value} {expected}");
        assert!(value < 1.02 * expected, "{value} {expected}");
    }

    /// Solid bay of 150 mm between frames, 3 m wide, in shear: the infinitely
    /// long simply supported plate has k = 5.35, with 4 (a/b)^2 for the finite
    /// one 5.36 (Timoshenko & Gere).
    #[test]
    fn value_from_below_of_a_wide_bay_in_shear() {
        let bending = 6.0e5;
        let d = [
            [bending, 0.3 * bending, 0.0],
            [0.3 * bending, bending, 0.0],
            [0.0, 0.0, 0.35 * bending],
        ];
        let value = value_from_below([150.0, 3000.0], d, None, [0.0, 1.0]);
        let expected = 5.36 * PI * PI * bending / (150.0 * 150.0);
        assert!((value / expected - 1.0).abs() < 0.01, "{value} {expected}");
    }

    /// A series 10 + 20/n: 12 at 10 x 10 terms, 11.6667 at 12 x 12, so 0.3333 *
    /// 10/2 = 1.6667 to go: 10.
    #[test]
    fn limit_of_a_slow_series() {
        let terms = |n: usize| Terms {
            along: n,
            across: n,
        };
        let last = (terms(12), 10.0 + 20.0 / 12.0);
        let along = Along::Finite { length_mm: 700.0 };
        let limit = extrapolated(along, (terms(10), 12.0), last).unwrap();
        assert!((limit - 10.0).abs() < 1e-9, "{limit}");
    }

    /// Without any computed station every bay is named; a long panel has none.
    #[test]
    fn bays_of_an_owner_without_stations() {
        let mut bounds = PanelBoundaries {
            owner: "wing/flap".into(),
            axis: PanelAxis::Span,
            stations_m: vec![0.6, 0.9, 1.9],
            ends_on_frames: false,
        };
        let bays = bays_without_station(&bounds, &[]);
        let ends: Vec<_> = bays.iter().map(|b| (b.start_m, b.end_m)).collect();
        assert_eq!(ends, [(0.6, 0.9), (0.9, 1.9)]);
        bounds.stations_m = vec![0.6, 1.9];
        assert!(bays_without_station(&bounds, &[]).is_empty());
    }

    /// A wing (moment falls outwards) with stations on the ribs at 1 and 3 m
    /// and inside the last bay. Bay 0-1 has its station at the outer end, but no
    /// station further in tells that the moment grows; 1-2 has one at its
    /// loaded end; 2-3 only at the outer end, the station at 1 m carries more.
    /// With the moments of a forward fuselage (growing aft) it is 1-2 instead.
    #[test]
    fn a_station_at_the_less_loaded_end_does_not_check_a_bay() {
        let bounds = PanelBoundaries {
            owner: "wing".into(),
            axis: PanelAxis::Span,
            stations_m: vec![0.0, 1.0, 2.0, 3.0, 4.0],
            ends_on_frames: false,
        };
        let starts = |moments: [f64; 3]| -> Vec<f64> {
            let stations: Vec<_> = [1.0, 3.0, 3.5].into_iter().zip(moments).collect();
            let bays = bays_without_station(&bounds, &stations).into_iter();
            bays.map(|b| b.start_m).collect()
        };
        assert_eq!(starts([900.0, 100.0, 25.0]), [2.0]);
        assert_eq!(starts([100.0, 900.0, 1225.0]), [1.0]);
    }

    /// A station on a rib ends two bays, 0.3 m and 1.0 m long.
    #[test]
    fn a_station_on_a_rib_has_the_lengths_of_both_bays() {
        let bounds = PanelBoundaries {
            owner: "wing/flap".into(),
            axis: PanelAxis::Span,
            stations_m: vec![0.6, 0.9, 1.9],
            ends_on_frames: false,
        };
        let lengths = |y: f64| -> Vec<i64> {
            let lengths = bay_lengths_mm(Some(&bounds), y).into_iter();
            lengths.map(|l| l.unwrap().round() as i64).collect()
        };
        for (y, expected) in [
            (0.6, vec![300]),
            (0.7, vec![300]),
            (0.9, vec![300, 1000]),
            (1.0, vec![1000]),
            (1.9, vec![1000]),
        ] {
            assert_eq!(lengths(y), expected, "{y}");
        }
        assert_eq!(bay_lengths_mm(None, 0.9), [None]);
    }

    #[test]
    fn margins_by_criterion() {
        let (rf, ok) = margin(1.2, Criterion::Ultimate, 1.5, MarginSetting::Rf);
        assert!((rf - 0.8).abs() < FLOAT_EXACT && !ok);
        let (mos, ok) = margin(1.2, Criterion::Limit, 1.5, MarginSetting::Mos);
        assert!((mos - 0.2).abs() < FLOAT_EXACT && ok);
    }
}
