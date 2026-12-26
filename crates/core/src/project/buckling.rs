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

use super::build::ComponentKind;
use super::checks::{CheckDiagnostic, CheckSeverity};
use super::frames::{panel_boundaries, PanelAxis, PanelBoundaries};
use super::layup::{self, Construction};
use super::model::*;
use super::summary::DeckRun;
use super::Built;
use crate::buckling::ritz::{
    self, Along, Edges, LoadDistribution, Panel, PanelPiece, PieceLoad, Terms,
};
use crate::buckling::{foundation, imperfection, sandwich, stiffness_from_abd};
use crate::consts::{CM_PER_M, MM_PER_CM, PI};

/// Millimetres per metre.
const MM_PER_M: f64 = MM_PER_CM * CM_PER_M;
use crate::input::json::{InputError, SpanValue};
use crate::laminate::{self, Lamina};
use crate::output::json::{SectionOut, SectionRun, SegmentOut};
use schemars::JsonSchema;
use serde::Serialize;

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
/// Upper bound of the terms per direction of the finite model [-]
/// (cost ~ (terms^2)^3 per load case). Chosen by the port.
pub const MAX_FINITE_TERMS: usize = 8;
/// Series terms across a long panel [-] (shear: k = 5.35 within 1 %).
pub const LONG_TERMS: usize = 8;
/// Additional terms of the convergence check of the governing case [-].
pub const CONVERGENCE_EXTRA_TERMS: usize = 2;
/// Relative change of lambda with [`CONVERGENCE_EXTRA_TERMS`] more terms
/// above which the result is flagged as not converged [-]. Chosen by the
/// port: 2 % is below the scatter of the stiffness data; the larger-series
/// value (the Ritz value converges from above) is reported in any case.
pub const CONVERGENCE_TOLERANCE: f64 = 0.02;

/// A chord shorter than the arc by less than this fraction counts as a
/// straight segment (curvature 0) [-]: 1e-4 corresponds to R > ~40 b, where
/// the curvature parameter Z = b^2/(R t) stays below 1 for b/t < 40 --
/// no effect on lambda. Chosen by the port.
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
    /// axial factor; under shear without compression: 0.67); null: flat
    /// panel, tension only, or no gain from the curvature.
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
    /// The Ritz value changed by less than 2 % with more terms (checked
    /// where the panel mode governs).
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
    /// First-order models of the plate factors ([`PanelSolve::Record`];
    /// the optimizer's sensitivities, not part of the document).
    #[serde(skip)]
    #[schemars(skip)]
    pub linearizations: Vec<PanelLinearization>,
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
    Redistributed(&'a BucklingReport),
    /// As `Full`, but the remaining cuts are left out as soon as the panels
    /// of one are rejected: the report is complete only if none is. For a
    /// search that only asks whether a design holds.
    Screen(Screen<'a>),
}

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
    /// Stiffness and curvature of every piece and the membrane load of
    /// the case.
    stiffness: ritz::PanelStiffness,
    curvatures: Vec<f64>,
    load: LoadDistribution,
    /// Classical plate factor (curved panel) and its sensitivity.
    curved_value: f64,
    curved: ritz::ModeSensitivity,
    /// Knock-down applied: plate factor of the flat twin and its
    /// sensitivity.
    flat: Option<(f64, ritz::ModeSensitivity)>,
}

/// Validate the buckling inputs: the cap-crippling zone names and the
/// core materials.
pub fn validate(project: &Project, errors: &mut Vec<InputError>) {
    if let Some(settings) = &project.buckling {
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
        for (name, value) in [
            ("e_through_thickness_mpa", core.e_through_thickness_mpa),
            ("cell_size_mm", core.cell_size_mm),
        ] {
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

/// One face of a sandwich with its own allowable stresses.
struct Face {
    /// A matrix [N/mm] and thickness [mm].
    a: laminate::Matrix3,
    thickness_mm: f64,
    wrinkling_mpa: Option<f64>,
    dimpling_mpa: Option<f64>,
}

/// Local face checks of a sandwich.
struct FaceCheck {
    faces: Vec<Face>,
    /// Transverse shear stiffness for the crimping check [N/mm].
    crimping_stiffness: Option<[f64; 3]>,
    /// Inverse of the A matrix of the whole stack.
    a_inverse: laminate::Matrix3,
}

fn face_check(layup: &ZoneLayup, notes: &mut Vec<String>) -> Option<FaceCheck> {
    let (outer, inner, _, core) = layup.sandwich.as_ref()?;
    let a_inverse = laminate::invert3(&laminate::abd(&layup.layers).a)?;
    let g_c = core.shear_modulus_xz_mpa.min(core.shear_modulus_yz_mpa);
    let e_c = core.e_through_thickness_mpa.or(match core.kind {
        CoreKind::Foam => Some(2.0 * (1.0 + sandwich::FOAM_POISSON) * g_c),
        CoreKind::Honeycomb => None,
    });
    let mut faces = Vec::new();
    for face in [outer, inner] {
        if face.is_empty() {
            continue;
        }
        let stack = laminate::abd(face);
        let t = thickness(face);
        let constants = stack.membrane_constants();
        let e_f = constants.as_ref().map(|c| c.e_x_mpa.min(c.e_y_mpa));
        let cell = core
            .cell_size_mm
            .filter(|_| core.kind == CoreKind::Honeycomb);
        faces.push(Face {
            wrinkling_mpa: e_f
                .zip(e_c)
                .map(|(e_f, e_c)| sandwich::wrinkling_stress(e_f, e_c, g_c)),
            dimpling_mpa: constants
                .zip(e_f)
                .zip(cell)
                .map(|((c, e_f), cell)| sandwich::dimpling_stress(e_f, c.nu_xy, t, cell)),
            a: stack.a,
            thickness_mm: t,
        });
    }
    if faces.is_empty() {
        return None;
    }
    if e_c.is_none() {
        notes.push(format!(
            "Knittern nicht bewertet: Wabenkern {} ohne e_through_thickness_mpa",
            core.name
        ));
    }
    if core.kind == CoreKind::Honeycomb && core.cell_size_mm.is_none() {
        notes.push(format!(
            "Dimpling nicht bewertet: Wabenkern {} ohne cell_size_mm",
            core.name
        ));
    }
    Some(FaceCheck {
        faces,
        crimping_stiffness: transverse_shear_of(layup),
        a_inverse,
    })
}

/// Smallest factors [wrinkling, dimpling] of the faces under the membrane
/// load n [N/mm]: every face with its own principal compressive stress
/// (strains from the whole stack, face share A_f eps) and its own
/// allowable. None: no compression or not evaluated.
fn face_factors(check: &FaceCheck, n: [f64; 3]) -> [Option<f64>; 2] {
    let eps: [f64; 3] =
        [0, 1, 2].map(|i| (0..3).map(|j| check.a_inverse[i][j] * n[j]).sum::<f64>());
    let mut factors = [None, None];
    for face in &check.faces {
        let s: [f64; 3] = [0, 1, 2]
            .map(|i| (0..3).map(|j| face.a[i][j] * eps[j]).sum::<f64>() / face.thickness_mm);
        let compression = sandwich::principal_compression(s[0], s[1], s[2]);
        if compression > 0.0 {
            factors[0] = smaller(factors[0], face.wrinkling_mpa.map(|a| a / compression));
            factors[1] = smaller(factors[1], face.dimpling_mpa.map(|a| a / compression));
        }
    }
    factors
}

/// The smaller of two factors that may be missing.
fn smaller(a: Option<f64>, b: Option<f64>) -> Option<f64> {
    a.into_iter().chain(b).min_by(f64::total_cmp)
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

/// The load extremes and the face checks (wrinkling, dimpling) of a load
/// case; the plate factor is not set.
fn closed_form_outcome(
    model: &PanelModel,
    cut: &Cut,
    case: usize,
    face: Option<&FaceCheck>,
) -> PanelOutcome {
    let mut outcome = PanelOutcome {
        case,
        shear_sign: 1.0,
        ..Default::default()
    };
    let c = model.coefficients(cut, case, 1.0);
    let points = model.point_loads(&c);
    outcome.nx_min = points.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
    outcome.nxy_max = points.iter().map(|p| p[2].abs()).fold(0.0, f64::max);
    if let Some(face) = face {
        for &n in &points {
            let [wrinkling, dimpling] = face_factors(face, n);
            outcome.wrinkling = smaller(outcome.wrinkling, wrinkling);
            outcome.dimpling = smaller(outcome.dimpling, dimpling);
        }
        outcome.crimping = face.crimping_stiffness.and_then(|s| {
            points
                .iter()
                .filter_map(|&n| sandwich::crimping_factor(s, n))
                .reduce(f64::min)
        });
    }
    outcome
}

/// Load case (index) and factor of the smallest crimping factor of a panel.
fn smallest_crimping(
    model: &PanelModel,
    cut: &Cut,
    face: Option<&FaceCheck>,
) -> Option<(usize, f64)> {
    face?.crimping_stiffness?;
    (0..cut.cases.len())
        .filter_map(|case| Some((case, closed_form_outcome(model, cut, case, face).crimping?)))
        .min_by(|a, b| a.1.total_cmp(&b.1))
}

/// Knock-down of a curved panel: SP-8007 axial factor gamma (None: not
/// evaluable) and the same panel without curvature
/// ([`crate::buckling::imperfection`]); the factor of a load case follows
/// from [`imperfection::load_case_factor`].
struct KnockDown<'a> {
    axial_gamma: Option<f64>,
    flat: &'a PanelModel,
}

/// Series terms of the first solution of a panel of width `width` [mm].
fn base_terms(along: Along, width: f64) -> Terms {
    match along {
        Along::Finite { length_mm } => Terms {
            along: ((FINITE_TERMS as f64 * length_mm / width).ceil() as usize)
                .clamp(FINITE_TERMS, MAX_FINITE_TERMS),
            across: ((FINITE_TERMS as f64 * width / length_mm).ceil() as usize)
                .clamp(FINITE_TERMS, MAX_FINITE_TERMS),
        },
        Along::Wave { .. } => Terms {
            along: 1,
            across: LONG_TERMS,
        },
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
    let terms = base_terms(along, width);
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
    // knock-down factor of a load case (compression: axial gamma, shear
    // without compression: SP-8007 torsion)
    let case_factor = |nx_min: f64, nxy_max: f64| {
        flat.as_ref().and_then(|(axial, _)| {
            imperfection::load_case_factor(*axial, nx_min < 0.0, nxy_max > 0.0)
        })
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
    // convergence: the governing case with more terms, where the plate
    // mode governs (otherwise its accuracy does not change the margin)
    let mut converged = true;
    if let Some(panel_factor) = best
        .curved_panel
        .filter(|_| best.mode == Some(BucklingMode::Panel))
    {
        let more = Terms {
            along: if matches!(along, Along::Finite { .. }) {
                terms.along + CONVERGENCE_EXTRA_TERMS
            } else {
                1
            },
            across: terms.across + CONVERGENCE_EXTRA_TERMS,
        };
        let c = model.coefficients(cut, best.case, best.shear_sign);
        let refined = match along {
            Along::Finite { .. } => {
                ritz::single_critical_factor(&model.panel, &model.loads, &c, along, more)
                    .map(|l| (l, None))
            }
            Along::Wave { .. } => ritz::long_refined_near(
                &model.panel,
                &model.loads,
                &c,
                more,
                best.half_wavelength.unwrap_or(width),
            )
            .map(|(l, w)| (l, Some(w))),
        };
        if let Some((value, wave)) = refined {
            converged = (panel_factor - value).abs() <= CONVERGENCE_TOLERANCE * value;
            if value < panel_factor {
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
    let flat = match outcome.knock_down {
        Some((_, flat_value)) => {
            // the flat twin's value is the one of the first series terms
            let sens = ritz::mode_sensitivity(
                flat_panel?,
                &model.loads,
                &c,
                wave(outcome.flat_half_wavelength)?,
                base_terms(along, model.panel.width_mm()),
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
        stiffness,
        curvatures: model
            .panel
            .pieces
            .iter()
            .map(|p| p.curvature_per_mm)
            .collect(),
        load: ritz::combined_load(&model.loads, &c),
        curved_value,
        curved,
        flat,
    })
}

/// Stiffness change of a panel from the base linearization to the lay-up
/// `lay` (analytic derivative when the layers correspond one to one, else
/// the difference of the stiffnesses).
fn stiffness_change(
    base: &PanelLinearization,
    lay: &ZoneLayup,
    stack_abd: &laminate::Abd,
) -> ritz::PanelStiffness {
    let aligned = base.layers.len() == lay.layers.len()
        && base.core_index == lay.core_index
        && base
            .layers
            .iter()
            .zip(&lay.layers)
            .all(|(a, b)| a.elastic == b.elastic && a.angle_deg == b.angle_deg);
    if !aligned {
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
    if let Some((flat_value, sens)) = &base.flat {
        let flat = predict(*flat_value, sens);
        let (a, d) = (&stack_abd.a, &stack_abd.d);
        let gamma = (max_curvature > 0.0)
            .then(|| {
                imperfection::knock_down_factor(
                    1.0 / max_curvature,
                    a[0][0],
                    a[1][1],
                    d[0][0],
                    d[1][1],
                )
            })
            .flatten();
        if let Some(gamma) = gamma {
            outcome.panel = Some(imperfection::knocked_down(flat, curved, gamma));
            outcome.knock_down = Some((gamma, flat));
        }
    }
    outcome.settle();
    Some(outcome)
}

/// Result of the load-case loop of a panel.
#[derive(Clone, Debug, Default)]
struct PanelOutcome {
    case: usize,
    /// Plate factor (knocked down for a curved panel in compression).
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
        for cut in &owner_cuts.cuts {
            jobs.push((owner, distributions.clone(), bounds, owner_cuts.axis, cut));
        }
    }
    let next = std::sync::atomic::AtomicUsize::new(0);
    let rejected = std::sync::atomic::AtomicBool::new(false);
    let first = match solve {
        PanelSolve::Screen(s) => s.hint.load(std::sync::atomic::Ordering::Relaxed),
        _ => 0,
    };
    let threads = std::thread::available_parallelism()
        .map_or(1, |n| n.get())
        .min(jobs.len().max(1));
    #[allow(clippy::type_complexity)]
    let mut results: Vec<(usize, Vec<PanelResult>, Vec<PanelLinearization>)> =
        std::thread::scope(|scope| {
            let workers: Vec<_> = (0..threads)
                .map(|_| {
                    scope.spawn(|| {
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
                            let (owner, distributions, bounds, axis, cut) = &jobs[i];
                            let mut panels = Vec::new();
                            let mut linearizations = Vec::new();
                            evaluate_cut(
                                project,
                                laminates,
                                owner,
                                distributions,
                                *bounds,
                                *axis,
                                cut,
                                edges,
                                &settings.cap_crippling_zones,
                                &sill_zones,
                                solve,
                                modes,
                                &mut panels,
                                &mut linearizations,
                            );
                            if let PanelSolve::Screen(screen) = solve {
                                if (screen.reject)(&panels) {
                                    let order = std::sync::atomic::Ordering::Relaxed;
                                    rejected.store(true, order);
                                    screen.hint.store(i, order);
                                }
                            }
                            done.push((i, panels, linearizations));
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
    results.sort_by_key(|(i, _, _)| *i);
    for (_, panels, linearizations) in results {
        report.panels.extend(panels);
        report.linearizations.extend(linearizations);
    }
    report.zones = zone_summary(project, &report.panels);
    report
}

/// Length of the bay at `position` [mm]; None: long panel.
fn bay_length_mm(bounds: Option<&PanelBoundaries>, position_m: f64) -> Option<f64> {
    let bounds = bounds?;
    let stations = &bounds.stations_m;
    if stations.len() < 2 || (stations.len() == 2 && !bounds.ends_on_frames) {
        return None;
    }
    let i = stations
        .windows(2)
        .position(|w| {
            position_m >= w[0] - crate::tolerance::DERIVED_POSITION_M && position_m < w[1]
        })
        .unwrap_or(stations.len() - 2);
    Some((stations[i + 1] - stations[i]) * 1000.0)
}

#[allow(clippy::too_many_arguments)]
fn evaluate_cut(
    project: &Project,
    laminates: &Laminates,
    owner: &layup::ZoneOwner,
    distributions: &[&[SpanValue]],
    bounds: Option<&PanelBoundaries>,
    axis: PanelAxis,
    cut: &Cut,
    edges: Edges,
    cap_zones: &[String],
    sill_zones: &[String],
    solve: PanelSolve,
    modes: BucklingModes,
    out: &mut Vec<PanelResult>,
    linearizations: &mut Vec<PanelLinearization>,
) {
    let primary = cut.runs[0].section;
    let Some(solution) = &primary.solution else {
        return;
    };
    let segments = &solution.segments;
    let runs = segment_runs(segments);
    // narrow runs (spar caps, longerons): candidates of the cap crippling
    let mut narrow: Vec<usize> = Vec::new();
    for (run_index, run) in runs.iter().enumerate() {
        let Some(zone) = owner.zones.iter().find(|z| z.shell == i64::from(run.shell)) else {
            continue;
        };
        let Some(stack) = layup::stack(laminates, &zone.stack) else {
            continue;
        };
        let Some(lay) = zone_layup(laminates, stack, distributions, cut.position_m) else {
            continue;
        };
        let total_thickness = thickness(&lay.layers);
        let width: f64 = run
            .segments
            .iter()
            .map(|&i| segments[i].arc_length_cm * MM_PER_CM)
            .sum();
        // a sill cap with a free edge at the opening
        let is_sill =
            |r: &SegmentRun| sill_run(owner, r, sill_zones) && (r.open_start || r.open_end);
        // it is a column whatever its thickness: as a plate its free edge
        // would count as supported, and a thinner cap would pass more easily
        if width < MIN_PANEL_WIDTH_PER_THICKNESS * total_thickness || is_sill(run) {
            narrow.push(run_index);
            continue;
        }
        let mut notes = Vec::new();
        let neighbour = |offset: isize| {
            let n = runs.len() as isize;
            &runs[(run_index as isize + offset).rem_euclid(n) as usize]
        };
        if run.open_start || run.open_end {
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
        let stiffness = stiffness_from_abd(&stack_abd, transverse_shear_of(&lay));
        let pieces: Vec<PanelPiece> = run
            .segments
            .iter()
            .map(|&i| {
                let s = &segments[i];
                let arc = s.arc_length_cm * MM_PER_CM;
                let chord = (s.x2_cm - s.x1_cm).hypot(s.y2_cm - s.y1_cm) * MM_PER_CM;
                PanelPiece {
                    width_mm: arc,
                    stiffness,
                    curvature_per_mm: arc_curvature(arc, chord),
                }
            })
            .collect();
        let max_curvature = pieces
            .iter()
            .map(|p| p.curvature_per_mm)
            .fold(0.0, f64::max);
        // loads: per run three distributions [N/mm]
        let mut loads = Vec::new();
        for basis in &cut.runs {
            let Some(sol) = &basis.section.solution else {
                continue;
            };
            let per_cm_to_per_mm = 1.0 / MM_PER_CM;
            let make = |pick: &dyn Fn(&SegmentOut) -> [f64; 2]| LoadDistribution {
                pieces: run
                    .segments
                    .iter()
                    .map(|&i| {
                        let [start, end] = pick(&sol.segments[i]);
                        [start, end]
                    })
                    .map(|v| PieceLoad {
                        nx: v,
                        ..Default::default()
                    })
                    .collect(),
            };
            let nx = make(&|s| {
                [
                    s.sigma_start_n_per_cm2 * s.thickness_cm * per_cm_to_per_mm,
                    s.sigma_end_n_per_cm2 * s.thickness_cm * per_cm_to_per_mm,
                ]
            });
            let to_shear = |d: LoadDistribution| LoadDistribution {
                pieces: d
                    .pieces
                    .into_iter()
                    .map(|p| PieceLoad {
                        nxy: p.nx,
                        ..Default::default()
                    })
                    .collect(),
            };
            let mut q = to_shear(make(&|s| {
                [
                    s.shear_flow_start_n_per_cm * per_cm_to_per_mm,
                    s.shear_flow_end_n_per_cm * per_cm_to_per_mm,
                ]
            }));
            // window row: the normal flow of the shear force
            let q_normal = make(&|s| {
                s.sigma_shear_n_per_cm2
                    .unwrap_or_default()
                    .map(|sigma| sigma * s.thickness_cm * per_cm_to_per_mm)
            });
            for (piece, normal) in q.pieces.iter_mut().zip(q_normal.pieces) {
                piece.nx = normal.nx;
            }
            // torsion: its shear flow and, in a cutout bay, the normal
            // flow of the side-wall couple (same load-case factor)
            let mut t = to_shear(make(&|s| [s.torsion_flow_n_per_cm * per_cm_to_per_mm; 2]));
            let t_normal = make(&|s| {
                s.sigma_torsion_n_per_cm2.map_or([0.0; 2], |[a, b]| {
                    [
                        a * s.thickness_cm * per_cm_to_per_mm,
                        b * s.thickness_cm * per_cm_to_per_mm,
                    ]
                })
            });
            for (piece, normal) in t.pieces.iter_mut().zip(t_normal.pieces) {
                piece.nx = normal.nx;
            }
            loads.extend([nx, q, t]);
        }
        let model = PanelModel {
            panel: Panel { pieces, edges },
            loads,
        };
        let length_mm = bay_length_mm(bounds, cut.position_m);
        let along = match length_mm {
            Some(a) if a / width <= LONG_PANEL_ASPECT => Along::Finite { length_mm: a },
            _ => Along::Wave {
                half_wavelength_mm: width,
            },
        };
        let face = face_check(&lay, &mut notes).map(|mut f| {
            for face in &mut f.faces {
                face.wrinkling_mpa = face.wrinkling_mpa.filter(|_| modes.wrinkling);
                face.dimpling_mpa = face.dimpling_mpa.filter(|_| modes.dimpling);
            }
            f.crimping_stiffness = f.crimping_stiffness.filter(|_| modes.crimping);
            f
        });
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
            [run.segments[0], *run.segments.last().expect("non-empty")],
        );
        let base = match solve {
            PanelSolve::Linearized(report)
            | PanelSolve::Redistributed(report)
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
        let base =
            base.filter(|l| matches!(solve, PanelSolve::Linearized(_)) || l.layers == lay.layers);
        let predicted =
            base.and_then(|base| predict_panel(base, &model, cut, &lay, &stack_abd, face.as_ref()));
        let (outcome, converged) = match predicted {
            Some(outcome) => (outcome, true),
            None => {
                let flat_panel = flat_model.as_ref().map(|f| f.panel.clone());
                let (outcome, converged) =
                    evaluate_panel(&model, cut, along, face.as_ref(), knock_down, modes.panel);
                if matches!(solve, PanelSolve::Record) {
                    linearizations.extend(linearize_panel(
                        &outcome,
                        &model,
                        flat_panel.as_ref(),
                        cut,
                        along,
                        &lay,
                        stiffness,
                        key,
                    ));
                }
                (outcome, converged)
            }
        };
        if !converged {
            notes.push("Ritz-Reihe nicht konvergiert (> 2 % mit mehr Gliedern)".into());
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
        out.push(PanelResult {
            crimping,
            component: owner.key.clone(),
            zone: zone.name.clone(),
            stack: zone.stack.clone(),
            construction: lay.construction,
            criterion,
            axis,
            station_m: cut.position_m,
            section_index: cut.section_index,
            segments: [run.segments[0], *run.segments.last().expect("non-empty")],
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
    if !cap_zones.is_empty() && modes.column_buckling {
        crippling(
            project,
            laminates,
            owner,
            distributions,
            bounds,
            axis,
            cut,
            &runs,
            &narrow,
            cap_zones,
            out,
        );
    }
    if !sill_zones.is_empty() && (modes.column_buckling || modes.crippling) {
        sill_crippling(
            project,
            laminates,
            owner,
            distributions,
            bounds,
            axis,
            cut,
            &runs,
            &narrow,
            sill_zones,
            modes,
            out,
        );
    }
}

/// The run is a cap of a sill longeron zone of the owner.
fn sill_run(owner: &layup::ZoneOwner, run: &SegmentRun, sill_zones: &[String]) -> bool {
    owner
        .zones
        .iter()
        .any(|z| z.shell == i64::from(run.shell) && sill_zones.contains(&z.name))
}

/// Smallest compression (LIMIT, per load case) and its factor against
/// `critical_n`: (case, lambda, force [N]) of the cap made of `members`.
fn governing_compression(
    cut: &Cut,
    runs: &[SegmentRun],
    members: &[usize],
    critical_n: f64,
) -> Option<(usize, f64, f64)> {
    // compressive force per load case [N]: -SUM sigma t s over the cap,
    // the bending stresses and, in a cutout bay, the normal stresses of
    // the side-wall couple (the axial kick loads, torsion factor) and of
    // the shear force (window row)
    let force_of = |basis: &RunBasis| -> [f64; 3] {
        let Some(sol) = &basis.section.solution else {
            return [0.0; 3];
        };
        members
            .iter()
            .flat_map(|&r| &runs[r].segments)
            .map(|&i| {
                let s = &sol.segments[i];
                let area = s.thickness_cm * s.arc_length_cm;
                let couple = s
                    .sigma_torsion_n_per_cm2
                    .map_or(0.0, |[a, b]| 0.5 * (a + b));
                [
                    0.5 * (s.sigma_start_n_per_cm2 + s.sigma_end_n_per_cm2) * area,
                    couple * area,
                    0.5 * s.sigma_shear_n_per_cm2.map_or(0.0, |[a, b]| a + b) * area,
                ]
            })
            .fold([0.0; 3], |acc, f| {
                [acc[0] + f[0], acc[1] + f[1], acc[2] + f[2]]
            })
    };
    let basis_forces: Vec<[f64; 3]> = cut.runs.iter().map(force_of).collect();
    let mut governing: Option<(usize, f64, f64)> = None;
    for case in 0..cut.cases.len() {
        let force: f64 = -cut
            .runs
            .iter()
            .zip(&basis_forces)
            .map(|(basis, f)| {
                let factors = basis.factors[case];
                factors[0] * f[0] + factors[2] * f[1] + factors[1] * f[2]
            })
            .sum::<f64>();
        if force > 0.0 {
            let lambda = critical_n / force;
            if governing.is_none_or(|g| lambda < g.1) {
                governing = Some((case, lambda, force));
            }
        }
    }
    governing
}

/// One plate element of a cap profile (column buckling, crippling).
#[derive(Clone, Debug)]
pub(crate) struct ProfileElement {
    /// Width b [mm].
    pub width_mm: f64,
    /// Lay-up properties of the element.
    pub lay: ElementLaminate,
    /// Bending stiffness of the element itself about the axis parallel
    /// to the wall [N mm^2]: D*11 b parallel to the wall, E_xc t b^3/12
    /// perpendicular to it.
    pub own_bending_n_mm2: f64,
    /// Distance of its centroid from the wall mid-plane [mm].
    pub offset_mm: f64,
    /// One edge free (else both edges supported).
    pub one_edge_free: bool,
    /// Element of the crippling check (not the acting wall).
    pub crippling: bool,
}

/// Laminate properties of a profile element (MIL-HDBK-17-3F §5.7.2).
#[derive(Clone, Copy, Debug)]
pub(crate) struct ElementLaminate {
    /// Thickness t [mm].
    pub thickness_mm: f64,
    /// Compressive (membrane) moduli E_xc = 1/(a11 t), E_yc = 1/(a22 t)
    /// [MPa].
    pub e_x_mpa: f64,
    pub e_y_mpa: f64,
    /// Effective bending modulus Ē = 12 (1 - nu_xy nu_yx) D*11 / t^3
    /// [MPa], Eq. 5.7.2.3(b) with D* = D - B A^-1 B (Eq. 5.7.2.1(b)).
    pub e_bar_mpa: f64,
    /// Bending stiffness per width D*11 [N mm].
    pub d11_n_mm: f64,
    /// Compressive strength F_cu (first-ply failure under N_x) [MPa].
    pub f_cu_mpa: Option<f64>,
}

impl ElementLaminate {
    /// Properties of a lay-up; None: A singular.
    pub fn of(layers: &[Lamina]) -> Option<Self> {
        let abd = laminate::abd(layers);
        let a = laminate::invert3(&abd.a)?;
        let d = crate::buckling::reduced_bending_stiffness(&abd)?;
        let t = thickness(layers);
        let (nu_xy, nu_yx) = (-a[0][1] / a[0][0], -a[0][1] / a[1][1]);
        let f_cu =
            laminate::first_ply_failure(layers, [-1.0, 0.0, 0.0], layup::SCHI_FAILURE_CRITERION)
                .map(|lambda| lambda / t);
        Some(ElementLaminate {
            thickness_mm: t,
            e_x_mpa: 1.0 / (a[0][0] * t),
            e_y_mpa: 1.0 / (a[1][1] * t),
            e_bar_mpa: 12.0 * (1.0 - nu_xy * nu_yx) * d[0][0] / t.powi(3),
            d11_n_mm: d[0][0],
            f_cu_mpa: f_cu,
        })
    }

    /// Axial stiffness per width E_xc t [N/mm].
    pub fn membrane_n_per_mm(&self) -> f64 {
        self.e_x_mpa * self.thickness_mm
    }
}

/// Axial stiffness EA [N] and lateral bending stiffness EI [N mm^2]
/// (out of the wall plane, about the profile's centroid) of the given
/// elements.
pub(crate) fn profile_stiffness<'a>(
    elements: impl Iterator<Item = &'a ProfileElement> + Clone,
) -> (f64, f64) {
    let ea_of = |e: &ProfileElement| e.lay.membrane_n_per_mm() * e.width_mm;
    let ea: f64 = elements.clone().map(ea_of).sum();
    if ea <= 0.0 {
        return (0.0, 0.0);
    }
    let first: f64 = elements.clone().map(|e| ea_of(e) * e.offset_mm).sum();
    let second: f64 = elements
        .map(|e| e.own_bending_n_mm2 + ea_of(e) * e.offset_mm.powi(2))
        .sum();
    (ea, second - first * first / ea)
}

/// Crippling stress of a profile (MIL-HDBK-17-3F §5.7.2): per element y =
/// alpha x^-beta of its edge condition (Eq. 5.7.2.3(a), Fig.
/// 5.7.2.4(a)/(b)), F_cc = y F_cu Ē/E_xc at most F_cu; the profile's
/// F_cc,st = SUM F_cc,i b_i t_i / SUM b_i t_i (Eq. 5.7.2.4). Ok: (F_cc,st
/// [MPa], area [mm^2], notes); Err: the German reason why it is not
/// evaluated.
pub(crate) fn crippling_stress(
    elements: &[ProfileElement],
    curve: &super::model::CripplingCurve,
) -> Result<(f64, f64, Vec<String>), String> {
    let mut force = 0.0;
    let mut area = 0.0;
    let mut notes = Vec::new();
    for e in elements.iter().filter(|e| e.crippling) {
        let edge = if e.one_edge_free {
            "einem freien Rand"
        } else {
            "keinem freien Rand"
        };
        let c = if e.one_edge_free {
            curve.one_edge_free
        } else {
            curve.no_edge_free
        }
        .ok_or_else(|| {
            format!(
                "Crippling-Beiwerte fehlen (MIL-HDBK-17 Bd. 3): Kurve „{}“ ohne Werte für \
                 Elemente mit {edge}",
                curve.name
            )
        })?;
        let lay = &e.lay;
        let f_cu = lay
            .f_cu_mpa
            .ok_or_else(|| "Crippling: Element ohne Druckfestigkeit".to_string())?;
        let x = e.width_mm / lay.thickness_mm * lay.e_bar_mpa / lay.e_x_mpa
            * (f_cu / (lay.e_x_mpa * lay.e_y_mpa).sqrt()).sqrt();
        if x > c.x_max {
            notes.push(format!(
                "Crippling: Element mit {edge}, x = {x:.2} außerhalb des Datenbereichs (bis {}), \
                 Kurve extrapoliert",
                c.x_max
            ));
        }
        let y = c.alpha * x.powf(-c.beta);
        let f_cc = (y * lay.e_bar_mpa / lay.e_x_mpa * f_cu).min(f_cu);
        let element_area = e.width_mm * lay.thickness_mm;
        force += f_cc * element_area;
        area += element_area;
    }
    if area <= 0.0 {
        return Err("Crippling: keine Profilelemente".into());
    }
    Ok((force / area, area, notes))
}

/// Crippling-slenderness interaction of MIL-HDBK-17-3F Eq. 5.7.2.6(a),
/// F_cr = F_cc [1 - F_cc (L'/rho)^2 / (4 pi^2 E_xc)], written with the
/// elastic critical load P_e = pi^2 E_xc A / (L'/rho)^2 of the column:
/// P_cr = P_cc (1 - P_cc / (4 P_e)) [N]. The equivalent length L' is that
/// of the elastic column (with its foundation), so the interaction also
/// holds for a bedded cap. The parabola meets the elastic load at P_e =
/// P_cc/2; below that the elastic load governs.
pub(crate) fn crippling_column_load(crippling_n: f64, elastic_n: f64) -> f64 {
    if elastic_n >= 0.5 * crippling_n {
        crippling_n * (1.0 - crippling_n / (4.0 * elastic_n))
    } else {
        elastic_n
    }
}

/// Column buckling ("Gurtknicken") and crippling of the sill caps at an
/// opening (docs/BUCKLING.md "Sill longerons"): a run of a sill
/// longeron zone with a free edge at the opening. Column buckling: the
/// profile (input `profile`, else the flat run) with the acting wall
/// height as a column bending out of the wall plane on the side wall's
/// Winkler foundation (cantilever spring 3 D22*/h^3 when the wall is
/// clamped below, none when simply supported), pinned at the frames
/// (bay of `frames::panel_boundaries`), else infinitely long; with a
/// crippling curve also the crippling-slenderness interaction of
/// MIL-HDBK-17-3F Eq. 5.7.2.6 over the half-wave, the smaller governs.
/// Crippling: the profile's plate elements on the curve named by the
/// profile (MIL-HDBK-17-3F §5.7.2). Both criterion ultimate
/// (lambda/j). Caps inside closed walls are bedded on both sides and not
/// checked.
#[allow(clippy::too_many_arguments)]
fn sill_crippling(
    project: &Project,
    laminates: &Laminates,
    owner: &layup::ZoneOwner,
    distributions: &[&[SpanValue]],
    bounds: Option<&PanelBoundaries>,
    axis: PanelAxis,
    cut: &Cut,
    runs: &[SegmentRun],
    narrow: &[usize],
    sill_zones: &[String],
    modes: BucklingModes,
    out: &mut Vec<PanelResult>,
) {
    use super::model::{ProfileShape, SillLongeron, DEFAULT_EFFECTIVE_WALL_HEIGHT_M};
    let Some(solution) = &cut.runs[0].section.solution else {
        return;
    };
    let sills: Vec<&SillLongeron> = project
        .components
        .fuselage
        .iter()
        .flat_map(|f| &f.cutouts)
        .filter_map(|c| c.sill_longeron.as_ref())
        .collect();
    let segments = &solution.segments;
    let lay_of_stack = |name: &str| {
        let stack = layup::stack(laminates, name)?;
        zone_layup(laminates, stack, distributions, cut.position_m)
    };
    let lay_of = |shell: i32| {
        let zone = owner.zones.iter().find(|z| z.shell == i64::from(shell))?;
        Some((zone, lay_of_stack(&zone.stack)?))
    };
    let width_of = |run: &SegmentRun| -> f64 {
        run.segments
            .iter()
            .map(|&i| segments[i].arc_length_cm * MM_PER_CM)
            .sum()
    };
    let length_mm = bay_length_mm(bounds, cut.position_m);
    let n = runs.len();
    for &r in narrow {
        let run = &runs[r];
        if !(sill_run(owner, run, sill_zones) && (run.open_start || run.open_end)) {
            continue;
        }
        let Some((zone, lay)) = lay_of(run.shell) else {
            continue;
        };
        let Some(cap_lay) = ElementLaminate::of(&lay.layers) else {
            continue;
        };
        let width_mm = width_of(run);
        let sill = sills.iter().find(|s| s.zone == zone.name);
        let profile = sill.and_then(|s| s.profile.as_ref());
        let shape = profile.map_or(ProfileShape::Rectangle, |p| p.shape);
        // the wall below: the run on the closed side of the cap
        let wall = &runs[if run.open_start {
            (r + 1) % n
        } else {
            (r + n - 1) % n
        }];
        let wall_height_mm = width_of(wall);
        let wall_lay = lay_of(wall.shell).and_then(|(_, l)| {
            let props = ElementLaminate::of(&l.layers)?;
            Some((l, props))
        });
        let edge = sill.and_then(|s| s.wall_lower_edge).unwrap_or_default();
        let mut notes = Vec::new();
        // the profile's elements: the cap in the wall (the section run)
        // first
        let mut elements = vec![ProfileElement {
            width_mm,
            lay: cap_lay,
            own_bending_n_mm2: cap_lay.d11_n_mm * width_mm,
            offset_mm: 0.0,
            one_edge_free: shape == ProfileShape::Rectangle,
            crippling: true,
        }];
        let flange_lay = match profile.and_then(|p| p.flange_stack.as_deref()) {
            Some(name) => lay_of_stack(name).and_then(|l| ElementLaminate::of(&l.layers)),
            None => Some(cap_lay),
        };
        if shape != ProfileShape::Rectangle {
            match (
                flange_lay,
                profile.and_then(|p| p.flange_width_m).map(|w| w * MM_PER_M),
            ) {
                (Some(f), Some(depth)) if depth > 0.0 => {
                    let perpendicular = ProfileElement {
                        width_mm: depth,
                        lay: f,
                        own_bending_n_mm2: f.membrane_n_per_mm() * depth.powi(3) / 12.0,
                        offset_mm: 0.5 * depth,
                        one_edge_free: shape == ProfileShape::Angle,
                        crippling: true,
                    };
                    elements.push(perpendicular.clone());
                    if shape == ProfileShape::Hat {
                        // the second leg and the crown at the depth
                        elements.push(perpendicular);
                        let crown = profile
                            .and_then(|p| p.crown_width_m)
                            .map_or(width_mm, |w| w * MM_PER_M);
                        elements.push(ProfileElement {
                            width_mm: crown,
                            lay: f,
                            own_bending_n_mm2: f.d11_n_mm * crown,
                            offset_mm: depth,
                            one_edge_free: false,
                            crippling: true,
                        });
                    }
                }
                _ => notes.push(
                    "Gurtprofil ohne Flanschbreite oder Flanschaufbau: nur der Gurt in der Wand"
                        .into(),
                ),
            }
        }
        let acting_mm = profile
            .and_then(|p| p.effective_wall_height_m)
            .unwrap_or(DEFAULT_EFFECTIVE_WALL_HEIGHT_M)
            * MM_PER_M;
        if acting_mm > 0.0 {
            if let Some((_, w)) = &wall_lay {
                elements.push(ProfileElement {
                    width_mm: acting_mm,
                    lay: *w,
                    own_bending_n_mm2: w.d11_n_mm * acting_mm,
                    offset_mm: 0.0,
                    one_edge_free: false,
                    crippling: false,
                });
            }
        }
        let (ea, ei) = profile_stiffness(elements.iter());
        let (ea_profile, _) = profile_stiffness(elements.iter().filter(|e| e.crippling));
        // the strain of the cap run carries every element: the column's
        // force is the run's force times EA / EA_run; the run's shell has
        // the profile elements outside the wall smeared in (its force is
        // the profile's, docs/PROJECT.md "Sill longerons")
        let in_section = super::layup::sill_profile_factors(project, &zone.name, &zone.stack)
            .map_or(1.0, |f| f.stiffness);
        let scale = ea / (cap_lay.membrane_n_per_mm() * width_mm * in_section);
        let foundation = match edge {
            WallEdgeSupport::Clamped => wall_lay
                .as_ref()
                .and_then(|(l, _)| {
                    crate::buckling::reduced_bending_stiffness(&laminate::abd(&l.layers))
                })
                .filter(|d| d[1][1] > 0.0 && wall_height_mm > 0.0)
                .map(|d| CANTILEVER_SPRING_FACTOR * d[1][1] / wall_height_mm.powi(3)),
            WallEdgeSupport::SimplySupported => None,
        };
        let k = foundation.unwrap_or(0.0);
        let elastic = match length_mm {
            Some(l) => crate::buckling::foundation::pinned(ei, k, l),
            None => crate::buckling::foundation::infinite(ei, k),
        };
        // the crippling stress of the profile (curve of the input)
        let curve_name = profile.and_then(|p| p.crippling_curve.as_deref());
        let crippling = match curve_name {
            None => {
                Err("Crippling nicht bewertet: kein Gurtprofil mit Crippling-Kurve".to_string())
            }
            Some(name) => laminates
                .crippling_curves
                .iter()
                .find(|c| c.name == name)
                .ok_or_else(|| {
                    format!("Crippling: Kurve „{name}“ nicht in laminates.crippling_curves")
                })
                .and_then(|curve| {
                    crippling_stress(&elements, curve).map(|(f, a, n)| (f, a, n, curve))
                }),
        };
        // column: the elastic foundation column and, with a crippling
        // stress, its interaction over the half-wave (Eq. 5.7.2.6); the
        // smaller
        let interaction = match (&crippling, elastic) {
            (Ok((f_cc, area, _, _)), Some((p_e, _))) if modes.crippling => {
                // the column force when the profile elements cripple
                let p_cc = f_cc * area * ea / ea_profile;
                Some(crippling_column_load(p_cc, p_e))
            }
            _ => None,
        };
        let column_critical = match (elastic.map(|c| c.0), interaction) {
            (Some(p), Some(q)) => Some(p.min(q)),
            (p, q) => p.or(q),
        };
        notes.push(format!(
            "Gurtknicken: Profil {} (EI = {ei:.3e} N mm², EA = {ea:.3e} N, mitwirkende Wandhöhe \
             {acting_mm:.0} mm) als Knickstab aus der Wandebene auf der Seitenwand (Wand unten {}, \
             Bettung {}), gelenkig an den Spanten{}; Kriterium Bruchlast",
            match shape {
                ProfileShape::Rectangle => "Rechteck",
                ProfileShape::Angle => "Winkel",
                ProfileShape::Hat => "Hut",
            },
            match edge {
                WallEdgeSupport::Clamped => "eingespannt",
                WallEdgeSupport::SimplySupported => "gelenkig",
            },
            foundation.map_or("keine".to_string(), |k| format!("{k:.3} N/mm²")),
            match (elastic, interaction) {
                (Some((p, _)), Some(q)) => format!(
                    "; elastisch {p:.0} N, mit Crippling-Interaktion (MIL-HDBK-17-3F Gl. \
                     5.7.2.6) {q:.0} N"
                ),
                _ => String::new(),
            }
        ));
        if wall_lay.is_none() {
            notes.push("Seitenwand ohne Lagenaufbau: keine Bettung".into());
        }
        let criterion = Criterion::Ultimate;
        // the governing case: the largest compression of the run
        let compression = governing_compression(cut, runs, &[r], 1.0);
        let force = compression.map(|g| (g.0, g.2 * scale));
        let column_lambda = column_critical.zip(force).map(|(p_cr, (_, p))| p_cr / p);
        let case = force.map(|(c, _)| &cut.cases[c]);
        let push = |mode: BucklingMode,
                    lambda: Option<f64>,
                    critical_n: Option<f64>,
                    half_wave: Option<f64>,
                    notes: Vec<String>,
                    out: &mut Vec<PanelResult>| {
            let margin_value = lambda.map(|l| {
                margin(
                    l,
                    criterion,
                    project.strength.safety_factor,
                    project.strength.margin,
                )
            });
            out.push(PanelResult {
                component: owner.key.clone(),
                zone: zone.name.clone(),
                stack: zone.stack.clone(),
                construction: lay.construction,
                criterion,
                axis,
                station_m: cut.position_m,
                section_index: cut.section_index,
                segments: [run.segments[0], *run.segments.last().expect("non-empty")],
                width_mm,
                length_mm,
                radius_mm: None,
                load_case: lambda.and(case).map(|c| c.number),
                load_case_title: lambda.and(case).and_then(|c| c.title.clone()),
                mode: lambda.map(|_| mode),
                load_factor: lambda,
                panel_factor: None,
                half_wavelength_mm: lambda.and(half_wave),
                classical_panel_factor: None,
                knock_down: None,
                wrinkling_factor: None,
                dimpling_factor: None,
                crimping: None,
                nx_min_n_per_mm: force.map(|(_, p)| -p / width_mm),
                nxy_max_n_per_mm: None,
                margin: margin_value.map(|m| m.0),
                sufficient: margin_value.map(|m| m.1),
                converged: true,
                cap: Some(CapCrippling {
                    bending_stiffness_n_mm2: ei,
                    web_height_mm: wall_height_mm,
                    foundation_modulus_n_per_mm2: foundation,
                    critical_force_n: critical_n,
                    compressive_force_n: force.map(|(_, p)| p),
                    axial_stiffness_n: Some(ea),
                }),
                notes,
            });
        };
        if modes.column_buckling {
            push(
                BucklingMode::ColumnBuckling,
                column_lambda,
                column_critical,
                elastic.map(|c| c.1),
                notes,
                out,
            );
        }
        if !modes.crippling {
            continue;
        }
        // crippling of the profile's plate elements: the force on them
        // against F_cc,st A
        let (lambda, critical_n, notes) = match crippling {
            Ok((f_cc, area, mut extra, curve)) => {
                let on_profile = force.map(|(_, p)| p * ea_profile / ea);
                let load = f_cc * area;
                let mut notes = vec![format!(
                    "Crippling der Profilelemente nach MIL-HDBK-17-3F §5.7.2 (Gl. 5.7.2.3(a), \
                     Abb. 5.7.2.4(a)/(b), flächengewichtet Gl. 5.7.2.4): F_cc = {f_cc:.0} MPa, \
                     Kurve „{}“; Kriterium Bruchlast",
                    curve.name
                )];
                if let Some(text) = &curve.note {
                    notes.push(format!("Kurve: {text}"));
                }
                notes.append(&mut extra);
                (on_profile.map(|p| load / p), Some(load), notes)
            }
            Err(reason) => (None, None, vec![reason]),
        };
        push(
            BucklingMode::Crippling,
            lambda,
            critical_n,
            None,
            notes,
            out,
        );
    }
}

/// Factor of the lateral spring of a plate strip clamped at one edge and
/// loaded at the free edge, k = 3 D22/h^3 per unit length (cantilever w =
/// F h^3/(3 D)): the side wall's bedding of a sill cap (Hetényi 1946).
pub const CANTILEVER_SPRING_FACTOR: f64 = 3.0;

/// End of a web run at a cap: the web's point, its height and foundation.
struct WebEnd {
    point_cm: (f64, f64),
    thickness_cm: f64,
    height_mm: f64,
    /// k = (1/a22)/h [N/mm^2]; None without a lay-up zone of the web.
    foundation: Option<f64>,
}

/// Spar-cap crippling of the narrow runs that sit on a web: the runs of
/// one shell touching the same web end form one cap (both sides of the
/// web), checked as a column on the web's Winkler foundation, pinned at
/// the ribs (infinitely long without ribs). Narrow runs away from webs
/// (longerons, flanges) are not checked.
#[allow(clippy::too_many_arguments)]
fn crippling(
    project: &Project,
    laminates: &Laminates,
    owner: &layup::ZoneOwner,
    distributions: &[&[SpanValue]],
    bounds: Option<&PanelBoundaries>,
    axis: PanelAxis,
    cut: &Cut,
    runs: &[SegmentRun],
    narrow: &[usize],
    cap_zones: &[String],
    out: &mut Vec<PanelResult>,
) {
    let Some(solution) = &cut.runs[0].section.solution else {
        return;
    };
    let segments = &solution.segments;
    let web_shells: Vec<i64> = owner.webs().iter().map(|w| w.1).collect();
    let zone_lay = |shell: i32| {
        let zone = owner.zones.iter().find(|z| z.shell == i64::from(shell))?;
        let stack = layup::stack(laminates, &zone.stack)?;
        Some((
            zone,
            zone_layup(laminates, stack, distributions, cut.position_m)?,
        ))
    };
    // both ends of every web run
    let mut web_ends: Vec<WebEnd> = Vec::new();
    for run in runs
        .iter()
        .filter(|r| web_shells.contains(&i64::from(r.shell.abs())))
    {
        let first = &segments[run.segments[0]];
        let last = &segments[*run.segments.last().expect("non-empty run")];
        let height_mm: f64 = run
            .segments
            .iter()
            .map(|&i| segments[i].arc_length_cm * MM_PER_CM)
            .sum();
        let foundation = zone_lay(run.shell.abs()).and_then(|(_, lay)| {
            let a_inverse = laminate::invert3(&laminate::abd(&lay.layers).a)?;
            let stiffness = 1.0 / a_inverse[1][1];
            (stiffness > 0.0 && height_mm > 0.0).then(|| stiffness / height_mm)
        });
        for point_cm in [(first.x1_cm, first.y1_cm), (last.x2_cm, last.y2_cm)] {
            web_ends.push(WebEnd {
                point_cm,
                thickness_cm: first.thickness_cm,
                height_mm,
                foundation,
            });
        }
    }
    // caps: narrow runs grouped by (web end, shell)
    let mut caps: Vec<(usize, i32, Vec<usize>)> = Vec::new();
    let is_cap = |shell: i32| {
        owner
            .zones
            .iter()
            .any(|z| z.shell == i64::from(shell) && cap_zones.contains(&z.name))
    };
    for &run_index in narrow {
        let run = &runs[run_index];
        if !is_cap(run.shell) {
            continue;
        }
        let first = &segments[run.segments[0]];
        let last = &segments[*run.segments.last().expect("non-empty run")];
        let ends = [(first.x1_cm, first.y1_cm), (last.x2_cm, last.y2_cm)];
        // the reference lines of cap and web are offset by up to the two
        // half thicknesses (plus connectors): the web end counts as
        // touching within the sum of both thicknesses
        let touching = web_ends.iter().position(|web| {
            ends.iter().any(|&(x, y)| {
                (x - web.point_cm.0).hypot(y - web.point_cm.1)
                    <= first.thickness_cm + web.thickness_cm
            })
        });
        let Some(web) = touching else {
            continue;
        };
        match caps
            .iter_mut()
            .find(|(w, shell, _)| *w == web && *shell == run.shell)
        {
            Some((_, _, members)) => members.push(run_index),
            None => caps.push((web, run.shell, vec![run_index])),
        }
    }
    let length_mm = bay_length_mm(bounds, cut.position_m);
    for (web_index, shell, members) in caps {
        let Some((zone, lay)) = zone_lay(shell) else {
            continue;
        };
        let web = &web_ends[web_index];
        let width_mm: f64 = members
            .iter()
            .flat_map(|&r| &runs[r].segments)
            .map(|&i| segments[i].arc_length_cm * MM_PER_CM)
            .sum();
        let cap_abd = laminate::abd(&lay.layers);
        let Some(d_star) = crate::buckling::reduced_bending_stiffness(&cap_abd) else {
            continue;
        };
        let ei = d_star[0][0] * width_mm;
        let mut notes = vec![
            "Gurt als Stab auf elastischer Bettung durch den Steg; Kriterium Bruchlast (kein Nachbeulen)"
                .to_string(),
        ];
        let critical = match web.foundation {
            Some(k) => match length_mm {
                Some(length) => foundation::pinned(ei, k, length),
                None => foundation::infinite(ei, k),
            },
            None => {
                notes.push("Steg ohne Lagenaufbau: Bettung unbekannt, nicht bewertet".into());
                None
            }
        };
        let governing = critical.and_then(|c| governing_compression(cut, runs, &members, c.0));
        let criterion = Criterion::Ultimate;
        let margin_value = governing.map(|g| {
            margin(
                g.1,
                criterion,
                project.strength.safety_factor,
                project.strength.margin,
            )
        });
        let case = governing.map(|g| &cut.cases[g.0]);
        let cap = CapCrippling {
            bending_stiffness_n_mm2: ei,
            web_height_mm: web.height_mm,
            foundation_modulus_n_per_mm2: web.foundation,
            critical_force_n: critical.map(|c| c.0),
            axial_stiffness_n: None,
            compressive_force_n: governing.map(|g| g.2),
        };
        for &r in &members {
            let run = &runs[r];
            out.push(PanelResult {
                component: owner.key.clone(),
                zone: zone.name.clone(),
                stack: zone.stack.clone(),
                construction: lay.construction,
                criterion,
                axis,
                station_m: cut.position_m,
                section_index: cut.section_index,
                segments: [run.segments[0], *run.segments.last().expect("non-empty")],
                width_mm,
                length_mm,
                radius_mm: None,
                load_case: case.map(|c| c.number),
                load_case_title: case.and_then(|c| c.title.clone()),
                mode: governing.map(|_| BucklingMode::ColumnBuckling),
                load_factor: governing.map(|g| g.1),
                panel_factor: None,
                half_wavelength_mm: governing.and(critical).map(|c| c.1),
                classical_panel_factor: None,
                knock_down: None,
                wrinkling_factor: None,
                dimpling_factor: None,
                crimping: None,
                nx_min_n_per_mm: governing.map(|g| -g.2 / width_mm),
                nxy_max_n_per_mm: None,
                margin: margin_value.map(|m| m.0),
                sufficient: margin_value.map(|m| m.1),
                converged: true,
                cap: Some(cap.clone()),
                notes: notes.clone(),
            });
        }
    }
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
    let not_converged = report.panels.iter().filter(|p| !p.converged).count();
    if not_converged > 0 {
        out.push(CheckDiagnostic {
            severity: CheckSeverity::Info,
            component: "buckling".into(),
            check: "buckling_convergence".into(),
            message: format!(
                "{not_converged} Beulfelder: Ritz-Reihe ändert sich mit mehr Gliedern um mehr als 2 % (kleinerer Wert verwendet)"
            ),
        });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tolerance::{FLOAT_EXACT, ROUNDING_NOISE};

    /// An isotropic element (E, nu = 0, F_cu) of width b and thickness t.
    fn isotropic(b: f64, t: f64, e: f64, f_cu: f64, one_edge_free: bool) -> ProfileElement {
        ProfileElement {
            width_mm: b,
            lay: ElementLaminate {
                thickness_mm: t,
                e_x_mpa: e,
                e_y_mpa: e,
                e_bar_mpa: e,
                d11_n_mm: e * t.powi(3) / 12.0,
                f_cu_mpa: Some(f_cu),
            },
            own_bending_n_mm2: e * t.powi(3) / 12.0 * b,
            offset_mm: 0.0,
            one_edge_free,
            crippling: true,
        }
    }

    /// Synthetic crippling coefficients (TEST DATA, not from a source).
    fn test_curve() -> CripplingCurve {
        CripplingCurve {
            name: "test".into(),
            source: "synthetic test data".into(),
            one_edge_free: Some(CripplingCoefficients {
                alpha: 0.5,
                beta: 1.0,
                x_min: 0.5,
                x_max: 5.0,
            }),
            no_edge_free: Some(CripplingCoefficients {
                alpha: 1.0,
                beta: 1.0,
                x_min: 1.0,
                x_max: 10.0,
            }),
            note: None,
        }
    }

    #[test]
    fn crippling_of_isotropic_elements() {
        // E = 10000, F_cu = 100: x = (b/t) sqrt(100/10000) = (b/t)/10
        let free = isotropic(20.0, 1.0, 1.0e4, 100.0, true);
        // x = 2: y = 0.5/2 = 0.25 = F_cc/F_cu
        let (f, area, notes) =
            crippling_stress(std::slice::from_ref(&free), &test_curve()).unwrap();
        assert!((f - 25.0).abs() < ROUNDING_NOISE, "{f}");
        assert!((area - 20.0).abs() < FLOAT_EXACT);
        assert!(notes.is_empty());
        // stocky: y above 1 is limited to F_cu
        let stocky = isotropic(5.0, 1.0, 1.0e4, 100.0, false);
        let (f, _, _) = crippling_stress(std::slice::from_ref(&stocky), &test_curve()).unwrap();
        assert!((f - 100.0).abs() < ROUNDING_NOISE);
        // area-weighted (Eq. 5.7.2.4): (25 * 20 + 100 * 5) / 25 = 40
        let (f, _, _) = crippling_stress(&[free, stocky], &test_curve()).unwrap();
        assert!((f - 40.0).abs() < ROUNDING_NOISE, "{f}");
        // beyond the data: extrapolated with a note
        let slender = isotropic(80.0, 1.0, 1.0e4, 100.0, true);
        let (_, _, notes) = crippling_stress(&[slender], &test_curve()).unwrap();
        assert!(notes[0].contains("Datenbereich"));
        // no coefficients: not evaluated
        let mut empty = test_curve();
        empty.one_edge_free = None;
        let err = crippling_stress(&[isotropic(20.0, 1.0, 1.0e4, 100.0, true)], &empty);
        assert!(err.unwrap_err().contains("Crippling-Beiwerte fehlen"));
    }

    #[test]
    fn angle_profile_stiffness() {
        // an L of two equal legs 20 x 1, E = 1: EA = 40; centroid 5 from
        // the wall; EI = 20/12 (wall leg, plate) + 20^3/12 + 20*10^2 - 40*5^2
        let e = 1.0;
        let wall = isotropic(20.0, 1.0, e, 1.0, false);
        let mut flange = isotropic(20.0, 1.0, e, 1.0, true);
        flange.own_bending_n_mm2 = 20.0_f64.powi(3) / 12.0;
        flange.offset_mm = 10.0;
        let (ea, ei) = profile_stiffness([wall, flange].iter());
        assert!((ea - 40.0).abs() < FLOAT_EXACT);
        let expected = 20.0 / 12.0 + 8000.0 / 12.0 + 2000.0 - 1000.0;
        assert!((ei - expected).abs() < ROUNDING_NOISE, "{ei} {expected}");
    }

    #[test]
    fn crippling_column_interaction() {
        // stocky: the crippling load; at P_e = P_cc/2 both branches meet;
        // slender: the elastic load
        assert!((crippling_column_load(100.0, 1.0e15) - 100.0).abs() < ROUNDING_NOISE);
        assert!((crippling_column_load(100.0, 50.0) - 50.0).abs() < FLOAT_EXACT);
        assert!((crippling_column_load(100.0, 100.0) - 75.0).abs() < FLOAT_EXACT);
        assert!((crippling_column_load(100.0, 20.0) - 20.0).abs() < FLOAT_EXACT);
    }

    #[test]
    fn arc_curvature_of_a_circle() {
        // quarter circle R = 100: arc 50 pi, chord 100 sqrt 2
        let k = arc_curvature(50.0 * PI, 100.0 * 2.0_f64.sqrt());
        assert!((k - 0.01).abs() < ROUNDING_NOISE);
        assert_eq!(arc_curvature(100.0, 100.0), 0.0);
    }

    #[test]
    fn margins_by_criterion() {
        let (rf, ok) = margin(1.2, Criterion::Ultimate, 1.5, MarginSetting::Rf);
        assert!((rf - 0.8).abs() < FLOAT_EXACT && !ok);
        let (mos, ok) = margin(1.2, Criterion::Limit, 1.5, MarginSetting::Mos);
        assert!((mos - 0.2).abs() < FLOAT_EXACT && ok);
    }

    /// Faces and core of the hand-calculated sandwich.
    const FACE_E_MPA: f64 = 6.0e4;
    const FACE_NU: f64 = 0.3;
    const INNER_MM: f64 = 0.2;
    const OUTER_PLIES: u32 = 2;
    const CORE_MM: f64 = 10.0;

    /// Isotropic faces of 0.4 mm (outside) and 0.2 mm on a core without
    /// in-plane stiffness; the ribbon along x (G_xz = 40, G_yz = 24 MPa).
    fn sandwich_layup(core: serde_json::Value) -> ZoneLayup {
        let strength = serde_json::json!({
            "tension_1_mpa": 500.0, "compression_1_mpa": 500.0,
            "tension_2_mpa": 500.0, "compression_2_mpa": 500.0, "shear_12_mpa": 300.0
        });
        let laminates: Laminates = serde_json::from_value(serde_json::json!({
            "ply_materials": [{
                "name": "face", "form": "fabric",
                "e1_mpa": FACE_E_MPA, "e2_mpa": FACE_E_MPA,
                "g12_mpa": FACE_E_MPA / (2.0 * (1.0 + FACE_NU)), "nu12": FACE_NU,
                "density_g_per_cm3": 1.5, "ply_thickness_mm": INNER_MM, "strength": strength
            }],
            "core_materials": [core],
            "stacks": [{"name": "panel", "layers": [
                {"ply": "face", "angle_deg": 0.0, "count": OUTER_PLIES},
                {"core": "core", "thickness_mm": CORE_MM},
                {"ply": "face", "angle_deg": 0.0, "count": 1}
            ]}]
        }))
        .unwrap();
        zone_layup(&laminates, &laminates.stacks[0], &[], 0.0).unwrap()
    }

    fn honeycomb() -> serde_json::Value {
        serde_json::json!({
            "name": "core", "kind": "honeycomb", "density_kg_per_m3": 48.0,
            "shear_modulus_xz_mpa": 40.0, "shear_modulus_yz_mpa": 24.0,
            "e_through_thickness_mpa": 138.0, "cell_size_mm": 4.8
        })
    }

    /// The closed-form modes of a panel of this lay-up under a uniform load
    /// (N_x, N_xy) [N/mm]. The panel carries half of it as reference load;
    /// the load case is twice the reference load.
    fn closed_form(lay: &ZoneLayup, nx: f64, nxy: f64) -> PanelOutcome {
        let zero = crate::output::json::SectionLoadInput {
            bending_moment_x_n_m: 0.0,
            bending_moment_z_n_m: 0.0,
            shear_force_n: 0.0,
            horizontal_shear_force_n: 0.0,
            torsion_moment_n_m: 0.0,
            bending_moment_load_case: None,
            shear_force_load_case: None,
            torsion_moment_load_case: None,
        };
        let section = SectionOut {
            index: 0,
            card_line: 1,
            card_value_m: 0.0,
            run: SectionRun::Wing,
            axis: crate::output::json::Axis::Span,
            position_m: 0.0,
            station: 1,
            chord_m: 1.0,
            leading_edge_x_m: 0.0,
            x_factor: 0.0,
            loads: zero,
            load_case_loads: Vec::new(),
            shells: Vec::new(),
            computed: false,
            error: None,
            solution: None,
        };
        let cut = Cut {
            section_index: 0,
            position_m: 0.0,
            runs: vec![RunBasis {
                section: &section,
                factors: vec![[2.0; 3]],
            }],
            cases: vec![CutCase {
                number: 1,
                title: None,
            }],
        };
        let uniform = |nx: f64, nxy: f64| LoadDistribution {
            pieces: vec![PieceLoad {
                nx: [nx; 2],
                nxy: [nxy; 2],
                ..Default::default()
            }],
        };
        let model = PanelModel {
            panel: Panel {
                pieces: vec![PanelPiece {
                    width_mm: 200.0,
                    stiffness: stiffness_from_abd(
                        &laminate::abd(&lay.layers),
                        transverse_shear_of(lay),
                    ),
                    curvature_per_mm: 0.0,
                }],
                edges: Edges::SimplySupported,
            },
            // from the normal force, the shear force and the torsion
            loads: vec![
                uniform(0.5 * nx, 0.0),
                uniform(0.0, 0.3 * nxy),
                uniform(0.0, 0.2 * nxy),
            ],
        };
        let face = face_check(lay, &mut Vec::new()).unwrap();
        closed_form_outcome(&model, &cut, 0, Some(&face))
    }

    fn assert_factor(factor: Option<f64>, expected: f64) {
        let factor = factor.unwrap();
        assert!(
            (factor / expected - 1.0).abs() < 1e-6,
            "{factor} {expected}"
        );
    }

    /// Faces of different moduli (120 GPa, 0.2 mm; 50 GPa, 0.4 mm): every
    /// face against its own stress. N_x = -60 N/mm gives the strain
    /// 60/(24000 + 20000) (equal Poisson's ratio), the stresses 163.6 and
    /// 68.2 MPa.
    #[test]
    fn faces_of_different_moduli_are_checked_separately() {
        let mut check = face_check(&sandwich_layup(honeycomb()), &mut Vec::new()).unwrap();
        let q = |e: f64, t: f64| {
            let k = e * t / (1.0 - FACE_NU * FACE_NU);
            [
                [k, FACE_NU * k, 0.0],
                [FACE_NU * k, k, 0.0],
                [0.0, 0.0, 0.5 * (1.0 - FACE_NU) * k],
            ]
        };
        let data = [(120e3, 0.2), (50e3, 0.4)];
        for (face, (e, t)) in check.faces.iter_mut().zip(data) {
            face.a = q(e, t);
            face.thickness_mm = t;
            face.wrinkling_mpa = Some(sandwich::wrinkling_stress(e, 138.0, 24.0));
            face.dimpling_mpa = Some(sandwich::dimpling_stress(e, FACE_NU, t, 4.8));
        }
        let total: laminate::Matrix3 =
            [0, 1, 2].map(|i| [0, 1, 2].map(|j| check.faces[0].a[i][j] + check.faces[1].a[i][j]));
        check.a_inverse = laminate::invert3(&total).unwrap();
        let strain = 60.0 / 44e3;
        let [wrinkling, dimpling] = face_factors(&check, [-60.0, 0.0, 0.0]);
        let least = |allowable: fn(&Face) -> Option<f64>| {
            let factor = |k: usize| allowable(&check.faces[k]).unwrap() / (data[k].0 * strain);
            factor(0).min(factor(1))
        };
        assert_factor(wrinkling, least(|f| f.wrinkling_mpa));
        assert_factor(dimpling, least(|f| f.dimpling_mpa));
        assert_eq!(face_factors(&check, [60.0, 18.0, 0.0]), [None, None]);
    }

    /// Compression N_x = -60 N/mm: with equal moduli both faces carry
    /// 60/(0.4 + 0.2) = 100 MPa.
    /// * wrinkling: 0.5 (E_f E_c G_c)^(1/3) with the smaller G_c = 24 MPa,
    /// * dimpling of the thinner face: 2 E_f/(1 - nu^2) (0.2/4.8)^2, where
    ///   (0.2/4.8)^2 = 1/576,
    /// * crimping in the load direction: G_xz d^2/c with d = 10 + 0.3 mm:
    ///   40 * 106.09/10 = 424.36 N/mm.
    #[test]
    fn sandwich_with_unequal_faces_in_compression_by_hand() {
        let lay = sandwich_layup(honeycomb());
        let outcome = closed_form(&lay, -60.0, 0.0);
        let wrinkling = 0.5 * (6.0e4 * 138.0 * 24.0_f64).cbrt();
        assert_factor(outcome.wrinkling, wrinkling / 100.0);
        assert_factor(outcome.dimpling, 2.0 * 6.0e4 / 0.91 / 576.0 / 100.0);
        assert_factor(outcome.crimping, 424.36 / 60.0);
        // tension: no local instability
        let outcome = closed_form(&lay, 60.0, 0.0);
        assert_eq!(
            (outcome.wrinkling, outcome.dimpling, outcome.crimping),
            (None, None, None)
        );
    }

    /// Pure shear N_xy = 60 N/mm: tau = 100 MPa in both faces, principal
    /// compression = tau, so the factors of wrinkling and dimpling are those
    /// of the compression; crimping: (S_x S_y)^(1/2) = d^2/c (40 * 24)^(1/2).
    #[test]
    fn sandwich_with_unequal_faces_in_shear_by_hand() {
        let lay = sandwich_layup(honeycomb());
        for nxy in [60.0, -60.0] {
            let outcome = closed_form(&lay, 0.0, nxy);
            let wrinkling = 0.5 * (6.0e4 * 138.0 * 24.0_f64).cbrt();
            assert_factor(outcome.wrinkling, wrinkling / 100.0);
            assert_factor(outcome.dimpling, 2.0 * 6.0e4 / 0.91 / 576.0 / 100.0);
            assert_factor(outcome.crimping, 10.609 * 960.0_f64.sqrt() / 60.0);
        }
    }

    /// Foam without E_c: E_c = 2 (1 + 1/3) G_c = 8/3 * 24 = 64 MPa, and no
    /// cells, so no dimpling. An entered E_c is used instead. A honeycomb
    /// without E_c is not evaluated.
    #[test]
    fn through_thickness_modulus_of_the_core() {
        let mut core = honeycomb();
        core["kind"] = "foam".into();
        let fields = core.as_object_mut().unwrap();
        fields.remove("cell_size_mm");
        fields.remove("e_through_thickness_mpa");
        let outcome = closed_form(&sandwich_layup(core.clone()), -60.0, 0.0);
        let stress = 0.5 * (6.0e4 * 64.0 * 24.0_f64).cbrt();
        assert_factor(outcome.wrinkling, stress / 100.0);
        assert_eq!(outcome.dimpling, None);
        core["e_through_thickness_mpa"] = 90.0.into();
        let outcome = closed_form(&sandwich_layup(core.clone()), -60.0, 0.0);
        let stress = 0.5 * (6.0e4 * 90.0 * 24.0_f64).cbrt();
        assert_factor(outcome.wrinkling, stress / 100.0);
        let mut core = honeycomb();
        core.as_object_mut()
            .unwrap()
            .remove("e_through_thickness_mpa");
        let outcome = closed_form(&sandwich_layup(core), -60.0, 0.0);
        assert_eq!(outcome.wrinkling, None);
        assert!(outcome.dimpling.is_some());
    }
}
