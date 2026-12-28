//! Aircraft (project) view: three-view drawing of all components at their
//! placement in the global axes (x aft from the datum, y right, z up),
//! equal scale, x grid; centre of gravity, neutral points, MAC, fuselage
//! segments with their sections and load points; consistency diagnostics
//! and the aircraft summary. A click on a component opens its generated
//! deck in the other views.

use crate::app::{MulabitApp, Nav};
use crate::i18n::tr;
use crate::trf;
use crate::views::aircraft_legend::{
    draw_grid_labels, draw_markers, draw_supports, legend, text_size, LegendColors, Marker,
};
use crate::views::canvas::{self, Hit};
use crate::views::conditions::wide_text_field;
use crate::views::project_editor::{command_bar, Problems};
use egui::{Color32, RichText, Stroke};
use egui_plot::{
    Line, LineStyle, MarkerShape, Plot, PlotPoint, PlotPoints, PlotUi, Points, Polygon, Text,
};
use mulabit_core::aero::cards::RunOptions;
use mulabit_core::consts::{CM_PER_M, PERCENT_PER_UNIT};
use mulabit_core::input::json::Step;
use mulabit_core::project::airfoils;
use mulabit_core::project::box_layout::structure_with_spars;
use mulabit_core::project::build::ComponentKind;
use mulabit_core::project::checks::CheckSeverity;
use mulabit_core::project::critical::{self, ComponentMargins, MarginRecord};
use mulabit_core::project::derive::SurfaceGeometry;
use mulabit_core::project::optimizer::zone_walls::{zone_walls, StructuralMass, ZoneWalls};
use mulabit_core::project::regulation::envelope::{vn_diagrams, VnDiagram};
use mulabit_core::project::summary::{self, ProjectRun};
use mulabit_core::project::{
    self, control, frames, Built, CantileverEnd, CutoutSide, HorizontalSurfaceRole, LiftingSurface,
    ParentComponent,
};
use mulabit_core::tolerance::SAME_POSITION_M;
use std::path::{Path, PathBuf};

/// An opened project: built decks, run summary, active deck.
pub struct ProjectState {
    pub path: PathBuf,
    pub built: Built,
    pub run: ProjectRun,
    /// Deck shown in the other views (index into `built.decks`).
    pub active_deck: Option<usize>,
    /// V-n diagram per mass case (envelope of the regulation generator,
    /// load cases as points).
    pub vn: Vec<VnDiagram>,
    /// Walls of the lay-up zones per component with the mass as computed.
    pub zone_walls: Vec<(ZoneWalls, StructuralMass)>,
    /// The project was edited in the GUI (lay-up, optimizer selection) since the
    /// last save.
    pub dirty: bool,
}

/// A fuselage frame with the outline at its station.
pub struct DrawnFrame<'a> {
    /// Index in the frames of the project.
    pub index: usize,
    pub frame: &'a project::Frame,
    pub half_width_m: f64,
    /// Heights above and below the section axis [m].
    pub upper_m: f64,
    pub lower_m: f64,
}

impl ProjectState {
    /// Load, build and run a project file.
    pub fn load(path: &Path) -> Result<ProjectState, String> {
        Self::of_built(project::load(path)?, path)
    }

    /// Build and run a project changed in the GUI, exactly as it would be
    /// read from its file.
    pub fn compute(project: &project::Project, path: &Path) -> Result<ProjectState, String> {
        let saved = project::from_json(&project::to_json(project)).map_err(|e| e.to_string())?;
        let source = path
            .file_name()
            .map_or_else(String::new, |n| n.to_string_lossy().into_owned());
        let built = project::build(&saved, &source).map_err(|e| e.to_string())?;
        let mut state = Self::of_built(built, path)?;
        state.dirty = true;
        Ok(state)
    }

    fn of_built(built: Built, path: &Path) -> Result<ProjectState, String> {
        let options = RunOptions {
            params: project::params(&built.project),
            ..Default::default()
        };
        let runs = summary::run_decks(&built, &options);
        let file = path.file_name().map_or_else(
            || path.display().to_string(),
            |n| n.to_string_lossy().into_owned(),
        );
        let run = summary::summarize(&built, &runs, &file);
        let vn = vn_diagrams(&built.project, &built.loads);
        let zone_walls = zone_walls(&built, &runs).into_iter();
        let zone_walls = zone_walls.map(|w| {
            let mass = w.mass(&built.project);
            (w, mass)
        });
        let zone_walls = zone_walls.collect();
        Ok(ProjectState {
            path: path.to_path_buf(),
            built,
            run,
            active_deck: None,
            vn,
            zone_walls,
            dirty: false,
        })
    }

    /// Owner key of the active deck in the lay-up and buckling results
    /// ("wing", "horizontal_tail", "vertical_tail", "fuselage/<segment>").
    pub fn active_owner(&self) -> Option<String> {
        let deck = &self.built.decks[self.active_deck?];
        Some(match deck.kind {
            ComponentKind::Wing => "wing".into(),
            ComponentKind::HorizontalTail => "horizontal_tail".into(),
            ComponentKind::VerticalTail => "vertical_tail".into(),
            ComponentKind::FuselageSegment => format!("fuselage/{}", deck.name),
        })
    }

    /// Buckling panels of the active deck at station `position_m`.
    pub fn active_buckling_panels(
        &self,
        position_m: f64,
    ) -> Vec<mulabit_core::project::buckling::PanelResult> {
        let Some(owner) = self.active_owner() else {
            return Vec::new();
        };
        self.run
            .buckling
            .panels
            .iter()
            .filter(|p| p.component == owner && (p.station_m - position_m).abs() < SAME_POSITION_M)
            .cloned()
            .collect()
    }

    /// The active fuselage segment as it is in `project`; None for other
    /// decks.
    pub fn active_segment<'a>(
        &self,
        project: &'a project::Project,
    ) -> Option<(&'a project::Fuselage, &'a project::FuselageSegment)> {
        let deck = &self.built.decks[self.active_deck?];
        let fuselage = project.components.fuselage.as_ref()?;
        if deck.kind != ComponentKind::FuselageSegment {
            return None;
        }
        let segment = fuselage.segments.iter().find(|s| s.name == deck.name)?;
        Some((fuselage, segment))
    }

    /// The part of the fuselage outline drawn with the active segment: the
    /// segment and what lies beside it up to the next segment or the end
    /// of the outline (cowling, tail cone) [m].
    pub fn drawn_outline_range(&self, project: &project::Project) -> Option<(f64, f64)> {
        let (fuselage, segment) = self.active_segment(project)?;
        let (nose, tail) = fuselage.x_range_m()?;
        let others = || fuselage.segments.iter();
        let start = others()
            .map(|s| s.x_end_m)
            .filter(|x| *x <= segment.x_start_m + SAME_POSITION_M)
            .fold(nose, f64::max);
        let end = others()
            .map(|s| s.x_start_m)
            .filter(|x| *x >= segment.x_end_m - SAME_POSITION_M)
            .fold(tail, f64::min);
        Some((start, end))
    }

    /// Cutouts of `project` reaching into the active fuselage segment
    /// (index, cutout), with the outline tables; None for other decks.
    pub fn active_cutouts<'a>(
        &self,
        project: &'a project::Project,
    ) -> Option<(
        &'a project::Fuselage,
        Vec<(usize, &'a project::FuselageCutout)>,
    )> {
        let (fuselage, segment) = self.active_segment(project)?;
        let inside = |(_, c): &(usize, &project::FuselageCutout)| {
            c.x_end_m > segment.x_start_m && c.x_start_m < segment.x_end_m
        };
        let cutouts = fuselage.cutouts.iter().enumerate().filter(inside);
        Some((fuselage, cutouts.collect()))
    }

    /// Frames of `project` inside the active fuselage segment.
    pub fn active_frames<'a>(&self, project: &'a project::Project) -> Vec<DrawnFrame<'a>> {
        let Some((fuselage, segment)) = self.active_segment(project) else {
            return Vec::new();
        };
        fuselage
            .frames
            .iter()
            .enumerate()
            .filter(|(_, f)| {
                f.x_m >= segment.x_start_m - SAME_POSITION_M
                    && f.x_m <= segment.x_end_m + SAME_POSITION_M
            })
            .filter_map(|(index, frame)| {
                let half_width_m = fuselage.half_width_at(frame.x_m)?;
                let h = fuselage.height_at(frame.x_m)?;
                Some(DrawnFrame {
                    index,
                    frame,
                    half_width_m,
                    upper_m: h.upper_m,
                    lower_m: h.lower_m,
                })
            })
            .collect()
    }

    /// `.dat` bytes of a deck.
    pub fn deck_bytes(&self, index: usize) -> Vec<u8> {
        mulabit_core::input::json::to_dat(&self.built.decks[index].document)
            .expect("built decks are writable")
    }

    /// Label of a deck (display language).
    pub fn deck_label(&self, index: usize) -> String {
        let deck = &self.built.decks[index];
        let role = self.built.project.horizontal_surface_role();
        match deck.kind {
            ComponentKind::FuselageSegment => {
                format!(
                    "{} „{}“ ({}.dat)",
                    tr(deck.kind.label()),
                    deck.name,
                    deck.deck_name
                )
            }
            _ => format!(
                "{} ({}.dat)",
                tr(deck.kind.label_with_role(role)),
                deck.deck_name
            ),
        }
    }
}

/// Clickable element of the drawing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AircraftKey {
    /// A generated deck (wing, horizontal tail, vertical tail, fuselage
    /// segment).
    Deck(usize),
    /// The vertical tail without a fin deck (geometry only).
    VerticalTail,
    Fuselage,
    /// Marker (CG, neutral point, reference point): tooltip only.
    Marker(usize),
    /// CG range bar: tooltip only.
    CgRange,
}

/// Gap between the three views in the common plot coordinates [m] (layout).
const VIEW_GAP_M: f64 = 1.3;
/// Corner of a ring that counts as straight: twice its triangle area [m²].
const CONVEX_TOLERANCE_M2: f64 = 1e-6;
/// Grid spacing of the x lines [m] (layout).
const GRID_STEP_M: f64 = 0.5;
/// Line width of the clamp bar of a derived fuselage segment [px].
const CLAMP_BAR_WIDTH: f32 = 3.5;
/// Number of hatch intervals along a clamp bar.
const CLAMP_HATCH_COUNT: usize = 6;
/// Length of a clamp hatch stroke in x and z (or y) [m].
const CLAMP_HATCH_M: f64 = 0.06;
/// Spacing of the labelled x grid lines [m] (a multiple of [`GRID_STEP_M`]).
const GRID_LABEL_STEPS_M: [f64; 4] = [1.0, 2.0, 5.0, 10.0];
/// Smallest distance of two x labels [px].
const GRID_LABEL_DISTANCE_PX: f64 = 55.0;
/// Samples along the span of a planform outline [-] (smoothness of the
/// elliptic tip in the drawing).
const SPAN_SAMPLES: usize = 48;
/// Points of the fuselage cross-section ellipse in the front view [-].
const ELLIPSE_POINTS: usize = 72;
/// Profile thickness ratio t/c used for the drawing without a PROF step
/// [-]; typical value for a placeholder outline, not used in any computation.
const DEFAULT_THICKNESS_RATIO: f64 = 0.12;
/// Half thickness of the vertical tail in top and front view [fraction of
/// the root chord] (schematic, for a fin without a profile in its
/// structure; drawing only).
const FIN_HALF_THICKNESS_FRACTION: f64 = 0.05;
/// Points of the top outline of a canopy cutout in the side view [-]
/// (drawing only).
const CUTOUT_OUTLINE_POINTS: usize = 12;
/// Points of a fin web line over the height in the side view [-]
/// (straight lines for a trapezoidal fin; a few points suffice).
const FIN_WEB_SAMPLES: usize = 8;
/// Mass-case CGs closer than this share one marker [m] (avoids overlapping
/// markers; well below the 3-view drawing resolution).
const CG_MERGE_M: f64 = 0.005;
/// Height of the end ticks of the CG-range dimension line (side view) /
/// their width (top view) [m]: a thin line with ticks, so that the range is
/// not read as a structural part (spar) or a filled blob.
const CG_RANGE_TICK_HALF_M: f64 = 0.05;
/// Offset of the CG-range dimension line below the fuselage axis / beside
/// the centre line [m], so that it does not cover the CG marker.
const CG_RANGE_OFFSET_M: f64 = 0.25;
/// Radius of the CG symbol on screen [px] (converted to drawing units with
/// the current plot scale, so the sign keeps its size when zooming): the
/// usual centre-of-gravity sign, a black circle with a cross and two
/// opposite quadrants filled.
const CG_SYMBOL_RADIUS_PX: f64 = 7.0;
/// Points per quadrant arc of the CG symbol [-] (smooth at drawing size).
const CG_SYMBOL_ARC_POINTS: usize = 8;
/// Smallest gap between the titles of the side and the front view [px].
const TITLE_GAP_PX: f32 = 20.0;
/// Font size of the view titles [pt].
pub const TITLE_SIZE: f32 = 13.0;
/// Font size of the component and grid labels [pt].
pub const LABEL_SIZE: f32 = 11.5;

/// Colors of the components (light, dark).
fn wing_color(dark: bool) -> Color32 {
    super::case_color(dark, 0)
}
fn tail_color(dark: bool) -> Color32 {
    super::case_color(dark, 2)
}
fn fin_color(dark: bool) -> Color32 {
    super::case_color(dark, 6)
}
fn fuselage_color(dark: bool) -> Color32 {
    if dark {
        Color32::from_gray(170)
    } else {
        Color32::from_gray(90)
    }
}
fn segment_color(dark: bool, index: usize) -> Color32 {
    super::case_color(dark, 1 + 2 * index)
}
fn cg_color(dark: bool) -> Color32 {
    super::case_color(dark, 5)
}
fn np_color(dark: bool) -> Color32 {
    super::status_critical(dark)
}
fn mac_color(dark: bool) -> Color32 {
    super::case_color(dark, 3)
}
pub fn frame_color(dark: bool) -> Color32 {
    if dark {
        Color32::from_rgb(230, 170, 90)
    } else {
        Color32::from_rgb(170, 95, 20)
    }
}
fn grid_color(dark: bool) -> Color32 {
    if dark {
        Color32::from_gray(60)
    } else {
        Color32::from_gray(215)
    }
}

/// Placement of the three views in the plot plane.
#[derive(Clone, Copy)]
struct Layout {
    x_min: f64,
    x_max: f64,
    z_min: f64,
    z_max: f64,
    half_span: f64,
    /// plot y of the top-view centre line (y = 0)
    top_center: f64,
    /// plot x of the front-view centre line (y = 0)
    front_center: f64,
}

impl Layout {
    fn side(&self, x: f64, z: f64) -> [f64; 2] {
        [x, z]
    }
    fn top(&self, x: f64, y: f64) -> [f64; 2] {
        // nose to the left, seen from above: the right wing points up
        [x, self.top_center + y]
    }
    fn front(&self, y: f64, z: f64) -> [f64; 2] {
        // seen from the front: the right wing appears on the left
        [self.front_center - y, z]
    }
}

/// Profile points (x/c, z/c) of a surface at its root.
fn profile_points(
    project: &mulabit_core::project::Project,
    surface: &LiftingSurface,
) -> Option<Vec<[f64; 2]>> {
    let points = airfoils::profile_at(project, surface, 0.0)?;
    (points.len() >= 3).then(|| {
        points
            .iter()
            .map(|p| [p.x_pct / PERCENT_PER_UNIT, p.y_pct / PERCENT_PER_UNIT])
            .collect()
    })
}

/// Thickness ratio of a profile.
fn thickness_ratio(points: Option<&Vec<[f64; 2]>>) -> f64 {
    points.map_or(DEFAULT_THICKNESS_RATIO, |points| {
        let max = points.iter().map(|p| p[1]).fold(f64::MIN, f64::max);
        let min = points.iter().map(|p| p[1]).fold(f64::MAX, f64::min);
        (max - min).max(0.0)
    })
}

/// Lower and upper profile ordinate (z/c) at chord position `xc` (x/c):
/// extreme crossings of the closed profile contour with the vertical line.
fn profile_z_range(points: &[[f64; 2]], xc: f64) -> Option<(f64, f64)> {
    let mut range: Option<(f64, f64)> = None;
    for pair in points.windows(2) {
        let ([x0, z0], [x1, z1]) = (pair[0], pair[1]);
        if (x0 - xc) * (x1 - xc) > 0.0 || x0 == x1 {
            continue;
        }
        let z = z0 + (z1 - z0) * (xc - x0) / (x1 - x0);
        range = Some(range.map_or((z, z), |(lo, hi)| (lo.min(z), hi.max(z))));
    }
    range
}

/// A web (STEG, upper end) of a surface; its chord position may change
/// along the span (several `webs` steps).
#[derive(Clone, Copy)]
struct WebPosition<'a> {
    structure: &'a [Step],
    number: i64,
}

impl WebPosition<'_> {
    /// Chord fraction at span station `y_m` with the local chord [m].
    fn fraction_at(self, y_m: f64, chord_m: f64) -> f64 {
        let webs = frames::webs_at(self.structure, y_m);
        let Some(web) = webs.iter().find(|w| w.number == self.number) else {
            return 0.0;
        };
        let fraction = web.upper_chord_pct / PERCENT_PER_UNIT;
        if chord_m > 0.0 {
            fraction + web.upper_offset_cm / CM_PER_M / chord_m
        } else {
            fraction
        }
    }
}

/// The webs of a surface at its root.
fn web_positions(structure: &[Step]) -> Vec<WebPosition<'_>> {
    frames::webs_at(structure, 0.0)
        .iter()
        .map(|w| WebPosition {
            structure,
            number: w.number,
        })
        .collect()
}

/// Ring of a panel between two edges with the same stations.
fn panel_ring(a: &[[f64; 2]], b: &[[f64; 2]]) -> Vec<[f64; 2]> {
    a.iter().chain(b.iter().rev()).copied().collect()
}

/// All corners of a closed ring turn the same way (rounding ignored).
fn is_convex(ring: &[[f64; 2]]) -> bool {
    let n = ring.len();
    let (mut left, mut right) = (false, false);
    for i in 0..n {
        let (p, q, r) = (ring[i], ring[(i + 1) % n], ring[(i + 2) % n]);
        let turn = (q[0] - p[0]) * (r[1] - q[1]) - (q[1] - p[1]) * (r[0] - q[0]);
        left |= turn > CONVEX_TOLERANCE_M2;
        right |= turn < -CONVEX_TOLERANCE_M2;
    }
    !(left && right)
}

/// Station ranges (inclusive indices) of a panel between two edges, each a
/// convex ring; one range for a convex panel.
fn convex_ranges(a: &[[f64; 2]], b: &[[f64; 2]]) -> Vec<(usize, usize)> {
    let last = a.len().min(b.len()).saturating_sub(1);
    let mut ranges = Vec::new();
    let mut start = 0;
    while start < last {
        let end = (start + 2..=last)
            .take_while(|&end| is_convex(&panel_ring(&a[start..=end], &b[start..=end])))
            .last()
            .unwrap_or(start + 1);
        ranges.push((start, end));
        start = end;
    }
    ranges
}

/// Fill and outline of a panel between two edges with the same stations.
/// The plot fills convex polygons only; a cranked planform is filled in
/// convex pieces. Returns the ring.
fn draw_panel(
    plot_ui: &mut PlotUi,
    name: impl Into<String>,
    a: &[[f64; 2]],
    b: &[[f64; 2]],
    fill: Color32,
    stroke: Stroke,
) -> Vec<[f64; 2]> {
    let name = name.into();
    let ring = panel_ring(a, b);
    let ranges = convex_ranges(a, b);
    if ranges.len() == 1 {
        plot_ui.polygon(
            Polygon::new(name, PlotPoints::new(ring.clone()))
                .fill_color(fill)
                .stroke(stroke),
        );
        return ring;
    }
    for (start, end) in ranges {
        plot_ui.polygon(
            Polygon::new(
                name.clone(),
                PlotPoints::new(panel_ring(&a[start..=end], &b[start..=end])),
            )
            .fill_color(fill)
            .stroke(Stroke::NONE),
        );
    }
    plot_ui.polygon(
        Polygon::new(name, PlotPoints::new(ring.clone()))
            .fill_color(Color32::TRANSPARENT)
            .stroke(stroke),
    );
    ring
}

/// Span samples of a planform (finer at the tip).
fn span_samples(geometry: &SurfaceGeometry) -> Vec<f64> {
    let b2 = geometry.half_span_m;
    let mut ys: Vec<f64> = (0..=SPAN_SAMPLES)
        .map(|i| {
            let t = i as f64 / SPAN_SAMPLES as f64;
            // denser near the tip (elliptic tip)
            b2 * (1.0 - (1.0 - t).powi(2))
        })
        .collect();
    ys.extend(geometry.planform.chord_pairs.chunks(2).map(|p| p[0]));
    ys.sort_by(f64::total_cmp);
    ys.dedup_by(|a, b| (*a - *b).abs() < SAME_POSITION_M);
    ys
}

/// Everything the drawing needs, in plot coordinates.
struct Drawing {
    layout: Layout,
    hits: Vec<Hit<AircraftKey>>,
}

/// Lifting surface drawn in the three views; returns its hit polygons.
/// Every point (outline, sections, webs, control surfaces) goes through
/// the placement transform of the core
/// ([`SurfaceGeometry::global_point`]: sweep and taper, incidence,
/// dihedral, root position), so the webs lie in the wing in all views.
#[allow(clippy::too_many_arguments)]
fn draw_surface(
    plot_ui: &mut PlotUi,
    hits: &mut Vec<Hit<AircraftKey>>,
    layout: &Layout,
    project: &mulabit_core::project::Project,
    surface: &LiftingSurface,
    geometry: &SurfaceGeometry,
    key: AircraftKey,
    name: &str,
    color: Color32,
    mac: Color32,
    tooltip: &str,
) {
    let ys = span_samples(geometry);
    let fill = color.gamma_multiply(0.18);
    let stroke = Stroke::new(1.6, color);
    let profile = profile_points(project, surface);
    let point = |y: f64, fraction: f64, z_m: f64| geometry.global_point(y, fraction, z_m);
    // top view of the right half mirrored by `sign`
    let top = |p: [f64; 3], sign: f64| layout.top(p[0], sign * p[1]);
    let side = |p: [f64; 3]| layout.side(p[0], p[2]);
    let front = |p: [f64; 3], sign: f64| layout.front(sign * p[1], p[2]);
    // webs: chord fraction and mid height between the profile contours at
    // span station y, from the root to the end of the straight part, i.e.
    // always inside the planform contour
    let y_end = geometry.half_span_m - geometry.planform.ellipse_length_m;
    let structure = structure_with_spars(surface);
    let webs = web_positions(&structure);
    let web_point = |web: WebPosition, y: f64| {
        let (chord, _) = geometry.chord_at(y);
        let fraction = web.fraction_at(y, chord);
        let mid = profile
            .as_ref()
            .and_then(|points| profile_z_range(points, fraction))
            .map_or(0.0, |(lower, upper)| 0.5 * (lower + upper) * chord);
        point(y, fraction, mid)
    };
    let web_line = |web: WebPosition| -> Vec<[f64; 3]> {
        ys.iter()
            .copied()
            .filter(|&y| y <= y_end + SAME_POSITION_M)
            .map(|y| web_point(web, y))
            .collect()
    };
    let web_name = trf!("{name}: Stege (STEG)", "{name}: webs (STEG)");
    // ---- top view: both halves
    for sign in [1.0, -1.0] {
        let leading: Vec<[f64; 2]> = ys.iter().map(|&y| top(point(y, 0.0, 0.0), sign)).collect();
        let trailing: Vec<[f64; 2]> = ys.iter().map(|&y| top(point(y, 1.0, 0.0), sign)).collect();
        let ring = draw_panel(plot_ui, name, &leading, &trailing, fill, stroke);
        hits.push(Hit::area(key, ring, tooltip.to_string(), None));
        // control surfaces
        for control in &surface.control_surfaces {
            let hinge = |y: f64| control.hinge_fraction(y, geometry.chord_at(y).0);
            let trailing_edge = |_: f64| 1.0;
            let span: Vec<f64> = ys
                .iter()
                .copied()
                .filter(|&y| y > control.y_start_m && y < control.y_end_m)
                .collect();
            let mut stations = vec![control.y_start_m];
            stations.extend(span);
            stations.push(control.y_end_m);
            let edge = |fraction: &dyn Fn(f64) -> f64| -> Vec<[f64; 2]> {
                stations
                    .iter()
                    .map(|&y| top(point(y, fraction(y), 0.0), sign))
                    .collect()
            };
            draw_panel(
                plot_ui,
                trf!("{name}: Ruder/Klappen", "{name}: control surfaces"),
                &edge(&hinge),
                &edge(&trailing_edge),
                color.gamma_multiply(0.38),
                Stroke::new(1.0, color),
            );
            let supports: Vec<_> = control
                .hinges
                .iter()
                .map(|h| (top(point(h.y_m, hinge(h.y_m), 0.0), sign), h.support))
                .collect();
            draw_supports(
                plot_ui,
                &supports,
                control::actuator_station(control).map(|y| top(point(y, hinge(y), 0.0), sign)),
                color,
            );
            // Fowler flap: the extended position, dashed (leading edge at
            // lip - overlap of the split airfoil, chord turned down by the
            // deflection, seen from above)
            let fowler = std::ptr::eq(surface, &project.components.wing)
                .then(|| {
                    let y_mid = 0.5 * (control.y_start_m + control.y_end_m);
                    control::fowler_leading_edge(project, ParentComponent::Wing, control).and(
                        airfoils::split_flap_at(project, &surface.airfoil_stations, y_mid),
                    )
                })
                .flatten();
            if let Some(split) = fowler {
                let front = split.lip - split.overlap;
                let cos = split.deflection_rad.cos();
                let leading = edge(&|_: f64| front);
                let trailing = edge(&|y: f64| front + (1.0 - hinge(y)) * cos);
                let mut outline = leading.clone();
                outline.extend(trailing.iter().rev());
                outline.extend(leading.first());
                plot_ui.line(
                    Line::new(
                        trf!("{name}: Klappe ausgefahren", "{name}: flap extended"),
                        PlotPoints::new(outline),
                    )
                    .color(color)
                    .style(LineStyle::dashed_loose())
                    .width(1.0),
                );
            }
        }
        for &web in &webs {
            let line: Vec<[f64; 2]> = web_line(web).into_iter().map(|p| top(p, sign)).collect();
            plot_ui.line(
                Line::new(web_name.clone(), PlotPoints::new(line))
                    .color(color.gamma_multiply(0.8))
                    .style(LineStyle::dashed_dense())
                    .width(1.2),
            );
        }
        // ribs: chord lines at their span stations
        for rib in &surface.ribs {
            plot_ui.line(
                Line::new(
                    trf!("{name}: Rippen", "{name}: ribs"),
                    PlotPoints::new(vec![
                        top(point(rib.y_m, 0.0, 0.0), sign),
                        top(point(rib.y_m, 1.0, 0.0), sign),
                    ]),
                )
                .color(color.gamma_multiply(0.7))
                .width(1.0),
            );
        }
        // MAC
        let mac_x = geometry.mac_leading_edge_x_m;
        plot_ui.line(
            Line::new(
                "MAC",
                PlotPoints::new(vec![
                    layout.top(mac_x, sign * geometry.global_y(geometry.mac_y_m)),
                    layout.top(
                        mac_x + geometry.mac_m,
                        sign * geometry.global_y(geometry.mac_y_m),
                    ),
                ]),
            )
            .color(mac)
            .width(2.2),
        );
    }
    // ---- side view: the panel of a V-tail and its control surface
    if surface.role.is_v_tail() {
        let mut ring: Vec<[f64; 2]> = ys.iter().map(|&y| side(point(y, 0.0, 0.0))).collect();
        ring.extend(ys.iter().rev().map(|&y| side(point(y, 1.0, 0.0))));
        plot_ui.polygon(
            Polygon::new(name, PlotPoints::new(ring.clone()))
                .fill_color(fill)
                .stroke(stroke),
        );
        hits.push(Hit::area(key, ring, tooltip.to_string(), None));
        for control in &surface.control_surfaces {
            let hinge = |y: f64| control.hinge_fraction(y, geometry.chord_at(y).0);
            let mut span = vec![control.y_start_m];
            span.extend(
                ys.iter()
                    .copied()
                    .filter(|&y| y > control.y_start_m && y < control.y_end_m),
            );
            span.push(control.y_end_m);
            let mut ring: Vec<[f64; 2]> = span
                .iter()
                .map(|&y| side(point(y, hinge(y), 0.0)))
                .collect();
            ring.extend(span.iter().rev().map(|&y| side(point(y, 1.0, 0.0))));
            plot_ui.polygon(
                Polygon::new(
                    trf!("{name}: Ruder/Klappen", "{name}: control surfaces"),
                    PlotPoints::new(ring),
                )
                .fill_color(color.gamma_multiply(0.38))
                .stroke(Stroke::new(1.0, color)),
            );
            let supports: Vec<_> = control
                .hinges
                .iter()
                .map(|h| (side(point(h.y_m, hinge(h.y_m), 0.0)), h.support))
                .collect();
            draw_supports(
                plot_ui,
                &supports,
                control::actuator_station(control).map(|y| side(point(y, hinge(y), 0.0))),
                color,
            );
        }
    }
    // ---- side view: root profile and tip section (incidence, dihedral)
    let section = |y: f64| -> Vec<[f64; 2]> {
        let (chord, _) = geometry.chord_at(y);
        profile
            .clone()
            .unwrap_or_else(|| vec![[0.0, 0.0], [1.0, 0.0]])
            .iter()
            .map(|p| side(point(y, p[0], p[1] * chord)))
            .collect()
    };
    let root = section(0.0);
    plot_ui.polygon(
        Polygon::new(name, PlotPoints::new(root.clone()))
            .fill_color(fill)
            .stroke(stroke),
    );
    hits.push(Hit::area(key, root, tooltip.to_string(), None));
    for &web in &webs {
        // root-section height at the web station (between the contours)
        if let Some(points) = profile.as_ref() {
            let (root_chord, _) = geometry.chord_at(0.0);
            let fraction = web.fraction_at(0.0, root_chord);
            if let Some((lower, upper)) = profile_z_range(points, fraction) {
                let height: Vec<[f64; 2]> = [lower, upper]
                    .iter()
                    .map(|&zc| side(point(0.0, fraction, zc * root_chord)))
                    .collect();
                plot_ui.line(
                    Line::new(web_name.clone(), PlotPoints::new(height))
                        .color(color)
                        .width(1.6),
                );
            }
        }
        // spar line along the span (rises with the dihedral)
        let line: Vec<[f64; 2]> = web_line(web).into_iter().map(side).collect();
        plot_ui.line(
            Line::new(web_name.clone(), PlotPoints::new(line))
                .color(color.gamma_multiply(0.8))
                .style(LineStyle::dashed_dense())
                .width(1.2),
        );
    }
    let tip = section(y_end);
    plot_ui.line(
        Line::new(name, PlotPoints::new(tip))
            .color(color)
            .style(LineStyle::dashed_loose())
            .width(1.0),
    );
    // ---- front view: thickness band root -> tip, both halves
    let t = thickness_ratio(profile.as_ref());
    for sign in [1.0, -1.0] {
        let mut upper = Vec::new();
        let mut lower = Vec::new();
        for &y in &ys {
            let (chord, _) = geometry.chord_at(y);
            let half = 0.5 * t * chord;
            upper.push(front(point(y, 0.0, half), sign));
            lower.push(front(point(y, 0.0, -half), sign));
        }
        let mut ring = upper;
        ring.extend(lower.into_iter().rev());
        plot_ui.polygon(
            Polygon::new(name, PlotPoints::new(ring.clone()))
                .fill_color(fill)
                .stroke(stroke),
        );
        hits.push(Hit::area(key, ring, tooltip.to_string(), None));
        for &web in &webs {
            let line: Vec<[f64; 2]> = web_line(web).into_iter().map(|p| front(p, sign)).collect();
            plot_ui.line(
                Line::new(web_name.clone(), PlotPoints::new(line))
                    .color(color.gamma_multiply(0.8))
                    .style(LineStyle::dashed_dense())
                    .width(1.2),
            );
        }
    }
}

/// Centre-of-gravity sign at `centre` (drawing units): circle, cross and the
/// first and third quadrant filled.
pub fn draw_cg_symbol(plot_ui: &mut PlotUi, centre: [f64; 2], color: Color32) {
    let r = CG_SYMBOL_RADIUS_PX * plot_ui.transform().dvalue_dpos()[0].abs();
    let arc = |from: f64| -> Vec<[f64; 2]> {
        (0..=CG_SYMBOL_ARC_POINTS)
            .map(|k| {
                let a = from + std::f64::consts::FRAC_PI_2 * k as f64 / CG_SYMBOL_ARC_POINTS as f64;
                [centre[0] + r * a.cos(), centre[1] + r * a.sin()]
            })
            .collect()
    };
    for quadrant in [0.0, std::f64::consts::PI] {
        let mut sector = vec![centre];
        sector.extend(arc(quadrant));
        plot_ui.polygon(
            Polygon::new("", PlotPoints::new(sector))
                .fill_color(color)
                .stroke(Stroke::new(1.0, color)),
        );
    }
    let mut circle = Vec::new();
    for k in 0..4 {
        circle.extend(arc(std::f64::consts::FRAC_PI_2 * k as f64));
    }
    plot_ui.line(
        Line::new("", PlotPoints::new(circle))
            .color(color)
            .width(1.5),
    );
    for line in [
        vec![[centre[0] - r, centre[1]], [centre[0] + r, centre[1]]],
        vec![[centre[0], centre[1] - r], [centre[0], centre[1] + r]],
    ] {
        plot_ui.line(Line::new("", PlotPoints::new(line)).color(color).width(1.0));
    }
}

/// The three-view drawing.
fn draw(app: &mut MulabitApp, ui: &mut egui::Ui, height: f32) -> Option<AircraftKey> {
    let dark = ui.visuals().dark_mode;
    let ui_background = ui.visuals().extreme_bg_color;
    let state = app.project.as_ref()?;
    let built = &state.built;
    let project = &built.project;
    let derived = &built.derived;
    let components = &project.components;
    // ---- extents
    let mut x_min = f64::INFINITY;
    let mut x_max = f64::NEG_INFINITY;
    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    let mut extend = |x: f64, z: f64| {
        x_min = x_min.min(x);
        x_max = x_max.max(x);
        z_min = z_min.min(z);
        z_max = z_max.max(z);
    };
    let mut half_span = derived.wing.half_span_m;
    for geometry in std::iter::once(&derived.wing).chain(derived.horizontal_tail.as_ref()) {
        half_span = half_span.max(geometry.global_y(geometry.half_span_m));
        for y in [0.0, geometry.half_span_m] {
            extend(geometry.global_x(y, 0.0), geometry.global_z(y));
            extend(geometry.global_x(y, 1.0), geometry.global_z(y));
        }
    }
    if let Some(fuselage) = &components.fuselage {
        for p in fuselage.outline_stations() {
            extend(p.x_m, p.axis_z_m + p.upper_m);
            extend(p.x_m, p.axis_z_m - p.lower_m);
        }
        half_span = half_span.max(
            fuselage
                .half_width_table()
                .iter()
                .map(|p| p.half_width_m)
                .fold(0.0, f64::max),
        );
    }
    if let (Some(fin), Some(geometry)) = (&components.vertical_tail, &derived.vertical_tail) {
        for (h, fraction) in [
            (0.0, 0.0),
            (0.0, 1.0),
            (fin.height_m, 0.0),
            (fin.height_m, 1.0),
        ] {
            let p = geometry.global_point(fin, h, fraction);
            extend(p[0], p[2]);
            half_span = half_span.max(p[1].abs());
        }
    }
    for point in derived.points.values() {
        extend(point.x_m, point.z_m);
    }
    if !x_min.is_finite() {
        return None;
    }
    let layout = Layout {
        x_min,
        x_max,
        z_min,
        z_max,
        half_span,
        top_center: z_min - VIEW_GAP_M - half_span,
        front_center: x_max + VIEW_GAP_M + half_span,
    };
    let mut drawing = Drawing {
        layout,
        hits: Vec::new(),
    };
    let fuselage_stroke = Stroke::new(1.6, fuselage_color(dark));
    let mut markers: Vec<Marker> = Vec::new();
    let deck_index = |kind: ComponentKind, name: &str| {
        built.decks.iter().position(|d| {
            d.kind == kind && (kind != ComponentKind::FuselageSegment || d.name == name)
        })
    };
    let summary_text = |index: Option<usize>| -> String {
        index
            .and_then(|i| state.run.components.get(i))
            .and_then(|c| critical_of(state, &critical::component_key(c)))
            .and_then(|c| c.critical.as_ref())
            .map(|m| {
                trf!(
                    "\n{} = {:.3} ({}) bei {} m, LF {}",
                    "\n{} = {:.3} ({}) at {} m, LC {}",
                    critical::margin_label(&state.run.margin_kind),
                    m.margin,
                    tr(m.check.label()),
                    m.station_m.map_or("–".to_string(), |x| format!("{x:.3}")),
                    m.load_case_title.clone().unwrap_or_default()
                )
            })
            .unwrap_or_default()
    };
    let response = Plot::new("flugzeug_dreiseitenansicht")
        .data_aspect(1.0)
        .height(height)
        .show_axes([false, false])
        .show_grid([false, false])
        .show_x(false)
        .show_y(false)
        .include_x(layout.x_min - 0.3)
        .include_x(layout.front_center + layout.half_span + 0.3)
        .include_y(layout.z_max + 0.5)
        .include_y(layout.top_center - layout.half_span - 0.6)
        .show(ui, |plot_ui| {
            let layout = drawing.layout;
            let hits = &mut drawing.hits;
            // ---- x grid (side and top view) with labels
            let grid = grid_color(dark);
            let mut x = (layout.x_min / GRID_STEP_M).floor() * GRID_STEP_M;
            let px_per_m = 1.0 / plot_ui.transform().dvalue_dpos()[0].abs();
            let label_step = GRID_LABEL_STEPS_M
                .into_iter()
                .find(|step| step * px_per_m >= GRID_LABEL_DISTANCE_PX)
                .unwrap_or(GRID_LABEL_STEPS_M[GRID_LABEL_STEPS_M.len() - 1]);
            let mut grid_labels = Vec::new();
            while x <= layout.x_max + SAME_POSITION_M {
                for (a, b) in [
                    (layout.side(x, layout.z_min - 0.15), layout.side(x, layout.z_max + 0.15)),
                    (
                        layout.top(x, -layout.half_span - 0.15),
                        layout.top(x, layout.half_span + 0.15),
                    ),
                ] {
                    plot_ui.line(Line::new("", PlotPoints::new(vec![a, b])).color(grid).width(0.8));
                }
                let labelled = ((x / label_step).round() * label_step - x).abs()
                    < SAME_POSITION_M;
                if labelled {
                    grid_labels.push(x);
                }
                x += GRID_STEP_M;
            }
            // centre lines
            for (a, b) in [
                (layout.top(layout.x_min - 0.2, 0.0), layout.top(layout.x_max + 0.2, 0.0)),
                (
                    layout.front(0.0, layout.z_min - 0.2),
                    layout.front(0.0, layout.z_max + 0.2),
                ),
                (layout.side(layout.x_min - 0.2, 0.0), layout.side(layout.x_max + 0.2, 0.0)),
            ] {
                plot_ui.line(
                    Line::new("", PlotPoints::new(vec![a, b]))
                        .color(grid.gamma_multiply(1.4))
                        .style(LineStyle::dashed_loose())
                        .width(0.8),
                );
            }
            // view titles
            let side_title = tr("Seitenansicht (von links, z nach oben)");
            // a short aircraft: the title of the front view stands behind it
            let side_title_end = layout.x_min
                + f64::from(text_size(plot_ui, side_title, TITLE_SIZE).x + TITLE_GAP_PX) / px_per_m;
            let titles = [
                ([layout.x_min, layout.z_max + 0.45], side_title),
                (
                    [layout.x_min, layout.top_center + layout.half_span + 0.35],
                    tr("Draufsicht (rechter Flügel oben)"),
                ),
                (
                    [
                        (layout.front_center - layout.half_span).max(side_title_end),
                        layout.z_max + 0.45,
                    ],
                    tr("Vorderansicht (rechter Flügel links)"),
                ),
            ];
            for (point, text) in titles {
                plot_ui.text(
                    Text::new("", PlotPoint::new(point[0], point[1]), RichText::new(text).size(TITLE_SIZE).strong())
                        .anchor(egui::Align2::LEFT_BOTTOM),
                );
            }
            // ---- fuselage
            if let Some(fuselage) = &components.fuselage {
                let color = fuselage_color(dark);
                let fill = color.gamma_multiply(0.10);
                let tooltip = trf!(
                    "Rumpf: Umriss a(x), b, b' (Projekt){}",
                    "Fuselage: outline a(x), b, b' (project){}",
                    if fuselage.segments.is_empty() {
                        String::new()
                    } else if fuselage.segments.iter().any(|s| s.derived.is_some()) {
                        trf!(
                            "\nein Strukturmodell über die ganze Länge; abgeleitete Segmente: {}\nzwischen den Holmanschlussspanten: Flügel-Durchgang auf den Beschlägen",
                            "\none structure over the whole length; derived segments: {}\nbetween the spar-attachment frames: wing carry-through on the fittings",
                            fuselage
                                .segments
                                .iter()
                                .filter_map(|s| s.derived.as_ref().map(|d| trf!(
                                    "„{}“ x = {} … {} m, eingespannt bei x = {} m",
                                    "„{}“ x = {} … {} m, clamped at x = {} m",
                                    s.name,
                                    s.x_start_m,
                                    s.x_end_m,
                                    d.clamp_x_m
                                )))
                                .collect::<Vec<_>>()
                                .join(", ")
                        )
                    } else {
                        trf!(
                            "\nberechnete Segmente: {}",
                            "\ncomputed segments: {}",
                            fuselage
                                .segments
                                .iter()
                                .map(|s| format!("„{}“ x = {} … {} m", s.name, s.x_start_m, s.x_end_m))
                                .collect::<Vec<_>>()
                                .join(", ")
                        )
                    }
                );
                // top view: quads between the half-width points
                let widths = fuselage.half_width_table();
                let mut upper = Vec::new();
                let mut lower = Vec::new();
                for w in widths.iter() {
                    upper.push(layout.top(w.x_m, w.half_width_m));
                    lower.push(layout.top(w.x_m, -w.half_width_m));
                }
                for pair in widths.windows(2) {
                    let ring = vec![
                        layout.top(pair[0].x_m, -pair[0].half_width_m),
                        layout.top(pair[1].x_m, -pair[1].half_width_m),
                        layout.top(pair[1].x_m, pair[1].half_width_m),
                        layout.top(pair[0].x_m, pair[0].half_width_m),
                    ];
                    plot_ui.polygon(Polygon::new(tr("Rumpf"), PlotPoints::new(ring)).fill_color(fill).stroke(Stroke::NONE));
                }
                let mut top_ring = upper.clone();
                top_ring.extend(lower.iter().rev().copied());
                plot_ui.line(Line::new(tr("Rumpf"), PlotPoints::new(upper)).stroke(fuselage_stroke));
                plot_ui.line(Line::new(tr("Rumpf"), PlotPoints::new(lower)).stroke(fuselage_stroke));
                hits.push(Hit::area(AircraftKey::Fuselage, top_ring, tooltip.clone(), None));
                // side view
                let heights = fuselage.outline_stations();
                let top_line: Vec<[f64; 2]> =
                    heights.iter().map(|h| layout.side(h.x_m, h.axis_z_m + h.upper_m)).collect();
                let bottom_line: Vec<[f64; 2]> =
                    heights.iter().map(|h| layout.side(h.x_m, h.axis_z_m - h.lower_m)).collect();
                for pair in heights.windows(2) {
                    let ring = vec![
                        layout.side(pair[0].x_m, pair[0].axis_z_m - pair[0].lower_m),
                        layout.side(pair[1].x_m, pair[1].axis_z_m - pair[1].lower_m),
                        layout.side(pair[1].x_m, pair[1].axis_z_m + pair[1].upper_m),
                        layout.side(pair[0].x_m, pair[0].axis_z_m + pair[0].upper_m),
                    ];
                    plot_ui.polygon(Polygon::new(tr("Rumpf"), PlotPoints::new(ring)).fill_color(fill).stroke(Stroke::NONE));
                }
                let mut side_ring = top_line.clone();
                side_ring.extend(bottom_line.iter().rev().copied());
                plot_ui.line(Line::new(tr("Rumpf"), PlotPoints::new(top_line)).stroke(fuselage_stroke));
                plot_ui.line(Line::new(tr("Rumpf"), PlotPoints::new(bottom_line)).stroke(fuselage_stroke));
                let axis: Vec<[f64; 2]> = heights.iter().map(|h| layout.side(h.x_m, h.axis_z_m)).collect();
                plot_ui.line(
                    Line::new(tr("Rumpfachse"), PlotPoints::new(axis))
                        .color(color.gamma_multiply(0.6))
                        .style(LineStyle::dashed_dense())
                        .width(0.8),
                );
                hits.push(Hit::area(AircraftKey::Fuselage, side_ring, tooltip.clone(), None));
                // canopy cutouts: the open top above the sill (side view)
                for cutout in &fuselage.cutouts {
                    let top = |x: f64| fuselage.height_at(x).map(|h| h.axis_z_m + h.upper_m);
                    let mut ring = vec![
                        layout.side(cutout.x_start_m, cutout.z_above_m),
                        layout.side(cutout.x_end_m, cutout.z_above_m),
                    ];
                    for k in (0..=CUTOUT_OUTLINE_POINTS).rev() {
                        let x = cutout.x_start_m
                            + (cutout.x_end_m - cutout.x_start_m) * k as f64 / CUTOUT_OUTLINE_POINTS as f64;
                        if let Some(z) = top(x) {
                            let z = cutout.z_below_m.map_or(z, |upper| z.min(upper));
                            ring.push(layout.side(x, z.max(cutout.z_above_m)));
                        }
                    }
                    let label = cutout.label.as_deref().unwrap_or(&cutout.name);
                    let name = tr("Ausschnitt");
                    plot_ui.polygon(
                        Polygon::new(name, PlotPoints::new(ring.clone()))
                            .fill_color(ui_background.gamma_multiply(0.85))
                            .stroke(Stroke::new(1.2, color))
                            .style(LineStyle::dashed_loose()),
                    );
                    hits.push(Hit::area(
                        AircraftKey::Fuselage,
                        ring,
                        match (cutout.z_below_m, cutout.side.unwrap_or_default()) {
                        (Some(upper), side) => trf!(
                            "Seitenöffnung {} ({}): x = {} … {} m, z = {} … {} m; das Dach darüber trägt",
                            "Side opening {} ({}): x = {} … {} m, z = {} … {} m; the roof above it carries",
                            label,
                            match side {
                                CutoutSide::Left => tr("links"),
                                CutoutSide::Right => tr("rechts"),
                                CutoutSide::Both => tr("beidseitig"),
                            },
                            cutout.x_start_m,
                            cutout.x_end_m,
                            cutout.z_above_m,
                            upper
                        ),
                        (None, _) => trf!(
                            "Ausschnitt {} (offen): x = {} … {} m, Brüstung z = {} m{}",
                            "Cutout {} (open): x = {} … {} m, sill z = {} m{}",
                            label,
                            cutout.x_start_m,
                            cutout.x_end_m,
                            cutout.z_above_m,
                            match &cutout.sill_longeron {
                                Some(l) => trf!(
                                    "\nBrüstungsgurte (Zone {}) {} m breit, x = {} … {} m",
                                    "\nsill longerons (zone {}) {} m wide, x = {} … {} m",
                                    l.zone,
                                    l.width_m,
                                    l.x_start_m,
                                    l.x_end_m
                                ),
                                None => String::new(),
                            }
                        ),
                        },
                        None,
                    ));
                    if let Some(l) = &cutout.sill_longeron {
                        plot_ui.line(
                            Line::new(
                                tr("Brüstungsgurt"),
                                PlotPoints::new(vec![
                                    layout.side(l.x_start_m, cutout.z_above_m - 0.5 * l.width_m),
                                    layout.side(l.x_end_m, cutout.z_above_m - 0.5 * l.width_m),
                                ]),
                            )
                            .color(color)
                            .width(2.5),
                        );
                    }
                }
                // front view: largest cross section
                if let Some(widest) = widths.iter().max_by(|a, b| a.half_width_m.total_cmp(&b.half_width_m)) {
                    if let Some(h) = fuselage.height_at(widest.x_m) {
                        let ring: Vec<[f64; 2]> = (0..=ELLIPSE_POINTS)
                            .map(|k| {
                                let phi = k as f64 / ELLIPSE_POINTS as f64 * std::f64::consts::TAU;
                                let b = if phi.sin() >= 0.0 { h.upper_m } else { h.lower_m };
                                layout.front(widest.half_width_m * phi.cos(), h.axis_z_m + b * phi.sin())
                            })
                            .collect();
                        plot_ui.polygon(
                            Polygon::new(tr("Rumpf"), PlotPoints::new(ring.clone()))
                                .fill_color(fill)
                                .stroke(fuselage_stroke),
                        );
                        hits.push(Hit::area(
                            AircraftKey::Fuselage,
                            ring,
                            trf!(
                                "{tooltip}\ngrößter Querschnitt bei x = {:.2} m",
                                "{tooltip}\nlargest cross section at x = {:.2} m",
                                widest.x_m
                            ),
                            None,
                        ));
                    }
                }
                // segments: shaded ranges, RUMP sections, RULA load points
                for (s, segment) in fuselage.segments.iter().enumerate() {
                    let Some(index) = deck_index(ComponentKind::FuselageSegment, &segment.name) else {
                        continue;
                    };
                    let color = segment_color(dark, s);
                    let label = trf!("Rumpfsegment „{}“", "Fuselage segment „{}“", segment.name);
                    let mut xs: Vec<f64> = vec![segment.x_start_m];
                    xs.extend(
                        widths
                            .iter()
                            .map(|w| w.x_m)
                            .chain(heights.iter().map(|h| h.x_m))
                            .filter(|&x| x > segment.x_start_m && x < segment.x_end_m),
                    );
                    xs.push(segment.x_end_m);
                    xs.sort_by(f64::total_cmp);
                    let a = |x: f64| fuselage.half_width_at(x).unwrap_or(0.0);
                    let mut top_ring: Vec<[f64; 2]> = xs.iter().map(|&x| layout.top(x, a(x))).collect();
                    top_ring.extend(xs.iter().rev().map(|&x| layout.top(x, -a(x))));
                    let h = |x: f64| fuselage.height_at(x);
                    let mut side_ring: Vec<[f64; 2]> = xs
                        .iter()
                        .filter_map(|&x| h(x).map(|h| layout.side(x, h.axis_z_m + h.upper_m)))
                        .collect();
                    side_ring.extend(
                        xs.iter()
                            .rev()
                            .filter_map(|&x| h(x).map(|h| layout.side(x, h.axis_z_m - h.lower_m))),
                    );
                    let tooltip = trf!(
                        "{label} ({}.dat): x = {} … {} m, {} Querschnitte (RUMP), {} Lastfälle (RULA){}\nKlick: Deck öffnen",
                        "{label} ({}.dat): x = {} … {} m, {} cross sections (RUMP), {} load cases (RULA){}\nClick: open deck",
                        segment.deck_name,
                        segment.x_start_m,
                        segment.x_end_m,
                        segment.sections.len(),
                        built.loads.fuselage.iter().filter(|c| c.segment == s).count(),
                        summary_text(Some(index))
                    );
                    for ring in [top_ring, side_ring] {
                        plot_ui.polygon(
                            Polygon::new(label.clone(), PlotPoints::new(ring.clone()))
                                .fill_color(color.gamma_multiply(0.22))
                                .stroke(Stroke::new(1.2, color)),
                        );
                        hits.push(Hit::area(AircraftKey::Deck(index), ring, tooltip.clone(), None));
                    }
                    for station in &segment.sections {
                        let x = station.x_m;
                        plot_ui.line(
                            Line::new(trf!("{label}: Querschnitte", "{label}: cross sections"), PlotPoints::new(vec![layout.top(x, -a(x)), layout.top(x, a(x))]))
                                .color(color)
                                .width(1.6),
                        );
                        if let Some(h) = h(x) {
                            plot_ui.line(
                                Line::new(
                                    trf!("{label}: Querschnitte", "{label}: cross sections"),
                                    PlotPoints::new(vec![
                                        layout.side(x, h.axis_z_m - h.lower_m),
                                        layout.side(x, h.axis_z_m + h.upper_m),
                                    ]),
                                )
                                .color(color)
                                .width(1.6),
                            );
                        }
                    }
                    for case in built.loads.fuselage.iter().filter(|c| c.segment == s) {
                        let z = h(case.vertical_force_x_m).map_or(0.0, |h| h.axis_z_m);
                        let arrow = 0.25 * case.vertical_force_n.signum();
                        plot_ui.line(
                            Line::new(
                                trf!("{label}: Lastpunkte (RULA)", "{label}: load points (RULA)"),
                                PlotPoints::new(vec![
                                    layout.side(case.vertical_force_x_m, z),
                                    layout.side(case.vertical_force_x_m, z + arrow),
                                ]),
                            )
                            .color(color)
                            .width(2.0),
                        );
                        plot_ui.points(
                            Points::new(
                                trf!("{label}: Lastpunkte (RULA)", "{label}: load points (RULA)"),
                                PlotPoints::new(vec![layout.side(case.vertical_force_x_m, z + arrow)]),
                            )
                            .shape(if arrow > 0.0 { MarkerShape::Up } else { MarkerShape::Down })
                            .radius(4.0)
                            .filled(true)
                            .color(color),
                        );
                    }
                    // derived segment: clamp marker (thick bar, hatch on the
                    // clamped side)
                    if let Some(d) = segment
                        .derived
                        .as_ref()
                        .filter(|d| d.end != CantileverEnd::CarryThrough)
                    {
                        let x = d.clamp_x_m;
                        let outward = match d.end {
                            CantileverEnd::Forward => 1.0,
                            _ => -1.0,
                        };
                        let name = tr("Einspannung");
                        let tooltip = trf!(
                            "Einspannung von {label} am Spant „{}“: x = {:.3} m (abgeleitet aus den Holmanschlussspanten)",
                            "Clamp of {label} at frame „{}“: x = {:.3} m (derived from the spar-attachment frames)",
                            d.clamp_frame,
                            x
                        );
                        let mut bars = vec![vec![layout.top(x, -a(x)), layout.top(x, a(x))]];
                        if let Some(h) = h(x) {
                            bars.push(vec![
                                layout.side(x, h.axis_z_m - h.lower_m),
                                layout.side(x, h.axis_z_m + h.upper_m),
                            ]);
                        }
                        for bar in bars {
                            plot_ui.line(Line::new(name, PlotPoints::new(bar.clone())).color(color).width(CLAMP_BAR_WIDTH));
                            let (from, to) = (bar[0], bar[1]);
                            for k in 0..=CLAMP_HATCH_COUNT {
                                let t = k as f64 / CLAMP_HATCH_COUNT as f64;
                                let p = [from[0] + t * (to[0] - from[0]), from[1] + t * (to[1] - from[1])];
                                plot_ui.line(
                                    Line::new(name, PlotPoints::new(vec![p, [p[0] + outward * CLAMP_HATCH_M, p[1] - CLAMP_HATCH_M]]))
                                        .color(color)
                                        .width(1.0),
                                );
                            }
                            hits.push(Hit::line(AircraftKey::Deck(index), bar, tooltip.clone(), None));
                        }
                    }
                }
            }
            // ---- frames: lines across the outline in side and top view
            if let Some(fuselage) = &components.fuselage {
                let color = frame_color(dark);
                for frame in &fuselage.frames {
                    let (Some(a), Some(h)) = (fuselage.half_width_at(frame.x_m), fuselage.height_at(frame.x_m)) else {
                        continue;
                    };
                    let name = tr("Spante");
                    let label = frame.label.as_deref().unwrap_or(&frame.name);
                    let tooltip = trf!(
                        "Spant {} ({}): x = {:.3} m{}",
                        "Frame {} ({}): x = {:.3} m{}",
                        label,
                        tr(frame.purpose.label()),
                        frame.x_m,
                        if frame.carries.is_empty() { String::new() } else { format!(" – {}", frame.carries.join(", ")) }
                    );
                    let side = vec![
                        layout.side(frame.x_m, h.axis_z_m - h.lower_m),
                        layout.side(frame.x_m, h.axis_z_m + h.upper_m),
                    ];
                    let top = vec![layout.top(frame.x_m, -a), layout.top(frame.x_m, a)];
                    for line in [side, top] {
                        plot_ui.line(Line::new(name, PlotPoints::new(line.clone())).color(color).width(2.0));
                        hits.push(Hit::line(AircraftKey::Fuselage, line, tooltip.clone(), None));
                    }
                }
            }
            // ---- wing and horizontal tail
            if let Some(index) = deck_index(ComponentKind::Wing, "") {
                let tooltip = trf!(
                    "Flügel ({}.dat): S = {:.3} m², b = {:.3} m, MAC = {:.3} m\nWurzel-Vorderkante x = {} m, z = {} m, Einstellwinkel {}°, V-Form {}°{}\nKlick: Deck öffnen",
                    "Wing ({}.dat): S = {:.3} m², b = {:.3} m, MAC = {:.3} m\nroot leading edge x = {} m, z = {} m, incidence {}°, dihedral {}°{}\nClick: open deck",
                    components.wing.deck_name,
                    derived.wing.area_m2,
                    2.0 * derived.wing.half_span_m,
                    derived.wing.mac_m,
                    components.wing.placement.root_leading_edge_x_m,
                    components.wing.placement.root_leading_edge_z_m,
                    components.wing.placement.incidence_deg,
                    components.wing.placement.dihedral_deg,
                    summary_text(Some(index))
                );
                draw_surface(
                    plot_ui,
                    hits,
                    &layout,
                    project,
                    &components.wing,
                    &derived.wing,
                    AircraftKey::Deck(index),
                    tr("Flügel"),
                    wing_color(dark),
                    mac_color(dark),
                    &tooltip,
                );
            }
            if let (Some(tail), Some(geometry)) = (&components.horizontal_tail, &derived.horizontal_tail) {
                let index = deck_index(ComponentKind::HorizontalTail, "");
                let key = index.map_or(AircraftKey::Fuselage, AircraftKey::Deck);
                let surface_name = tr(tail.role.label());
                let panels = if tail.role.is_v_tail() {
                    trf!(
                        "\nV-Stellung {}°, Fläche und Maße in der Flächenebene; als Höhenleitwerk wirksam S cos²Γ = {:.3} m²",
                        "\ndihedral {}°, area and dimensions in the panel plane; acting as horizontal tail S cos²Γ = {:.3} m²",
                        tail.placement.dihedral_deg,
                        geometry.horizontal_area_m2()
                    )
                } else {
                    String::new()
                };
                let tooltip = trf!(
                    "{surface_name} ({}.dat): F_H = {:.3} m², Λ_H = {:.2}, MAC = {:.3} m\nWurzel-Vorderkante x = {} m, z = {} m, Einstellwinkel {}°\nNeutralpunkt x = {:.3} m, Hebelarm L_H = {:.3} m, z_L = {:.3} m{}\nKlick: Deck öffnen",
                    "{surface_name} ({}.dat): S_H = {:.3} m², Λ_H = {:.2}, MAC = {:.3} m\nroot leading edge x = {} m, z = {} m, incidence {}°\nneutral point x = {:.3} m, tail arm L_H = {:.3} m, z_L = {:.3} m{}\nClick: open deck",
                    tail.deck_name,
                    geometry.area_m2,
                    geometry.aspect_ratio,
                    geometry.mac_m,
                    tail.placement.root_leading_edge_x_m,
                    tail.placement.root_leading_edge_z_m,
                    tail.placement.incidence_deg,
                    geometry.neutral_point_x_m,
                    derived.tail.as_ref().map_or(0.0, |t| t.tail_arm_m),
                    derived.tail.as_ref().map_or(0.0, |t| t.tail_height_m),
                    format!("{panels}{}", summary_text(index))
                );
                draw_surface(
                    plot_ui,
                    hits,
                    &layout,
                    project,
                    tail,
                    geometry,
                    key,
                    surface_name,
                    tail_color(dark),
                    mac_color(dark),
                    &tooltip,
                );
                markers.push(Marker { point: layout.side(geometry.neutral_point_x_m, geometry.global_z(geometry.mac_y_m)), label: "N_H".into(), color: tail_color(dark), shape: MarkerShape::Circle, tooltip: match tail.role {
                        HorizontalSurfaceRole::Canard => tr("Neutralpunkt des Canards (MAC × ξ_NP)"),
                        HorizontalSurfaceRole::VTail => tr("Neutralpunkt des V-Leitwerks (MAC × ξ_NP)"),
                        HorizontalSurfaceRole::Tail => {
                            tr("Neutralpunkt des Höhenleitwerks (MAC × ξ_NP)")
                        }
                    }
                    .into(), anchor: egui::Align2::LEFT_TOP});
            }
            // ---- vertical tail
            if let (Some(fin), Some(geometry)) = (&components.vertical_tail, derived.vertical_tail.as_ref()) {
                let color = fin_color(dark);
                let corners = [(0.0, 0.0), (fin.height_m, 0.0), (fin.height_m, 1.0), (0.0, 1.0)]
                    .map(|(h, fraction)| geometry.global_point(fin, h, fraction));
                let side: Vec<[f64; 2]> =
                    corners.iter().map(|p| layout.side(p[0], p[2])).collect();
                let fin_deck = deck_index(ComponentKind::VerticalTail, "");
                let fin_key = fin_deck.map_or(AircraftKey::VerticalTail, AircraftKey::Deck);
                let tooltip = match (fin_deck, fin.deck_name.as_deref()) {
                    (Some(index), Some(deck_name)) => trf!(
                        "Seitenleitwerk ({}.dat): S_V = {:.3} m², MAC = {:.3} m, Masse {} kg\nDruckpunkt (c/4 MAC) x = {:.3} m, z = {:.3} m{}\nKlick: Deck öffnen",
                        "Vertical tail ({}.dat): S_V = {:.3} m², MAC = {:.3} m, mass {} kg\ncentre of pressure (c/4 MAC) x = {:.3} m, z = {:.3} m{}\nClick: open deck",
                        deck_name,
                        geometry.area_m2,
                        geometry.mac_m,
                        fin.mass_kg.map_or("–".to_string(), |m| format!("{m}")),
                        geometry.center_of_pressure_x_m,
                        geometry.center_of_pressure_z_m,
                        summary_text(Some(index))
                    ),
                    _ => trf!(
                        "Seitenleitwerk (nur Geometrie, kein Deck): S_V = {:.3} m², MAC = {:.3} m\nDruckpunkt (c/4 MAC) x = {:.3} m, z = {:.3} m",
                        "Vertical tail (geometry only, no deck): S_V = {:.3} m², MAC = {:.3} m\ncentre of pressure (c/4 MAC) x = {:.3} m, z = {:.3} m",
                        geometry.area_m2, geometry.mac_m, geometry.center_of_pressure_x_m, geometry.center_of_pressure_z_m
                    ),
                };
                let fill = color.gamma_multiply(0.18);
                let stroke = Stroke::new(1.6, color);
                plot_ui.polygon(Polygon::new(tr("Seitenleitwerk"), PlotPoints::new(side.clone())).fill_color(fill).stroke(stroke));
                hits.push(Hit::area(fin_key, side, tooltip.clone(), None));
                // a pair on the wing tips: both fins from above and in front
                if fin.wing_tips().is_some() {
                    for sign in [1.0, -1.0] {
                        {
                            // the outline from above (a line without cant)
                            let outline =
                                corners.map(|p| layout.top(p[0], sign * p[1])).to_vec();
                            plot_ui.polygon(
                                Polygon::new(tr("Seitenleitwerk"), PlotPoints::new(outline.clone()))
                                    .fill_color(fill)
                                    .stroke(stroke),
                            );
                            hits.push(Hit::area(fin_key, outline, tooltip.clone(), None));
                        }
                    }
                }
                // rudder: the control surfaces, or the superseded
                // rudder_chord_pct as a hinge line over the whole height
                let fin_side = |h: f64, fraction: f64| {
                    let p = geometry.global_point(fin, h, fraction);
                    layout.side(p[0], p[2])
                };
                for rudder in &fin.control_surfaces {
                    let hinge = |h: f64| rudder.hinge_fraction(h, fin.chord_at(h).0);
                    let (h0, h1) = (rudder.y_start_m, rudder.y_end_m);
                    let ring = vec![
                        fin_side(h0, hinge(h0)),
                        fin_side(h1, hinge(h1)),
                        fin_side(h1, 1.0),
                        fin_side(h0, 1.0),
                    ];
                    plot_ui.polygon(
                        Polygon::new(
                            trf!("{}: Ruder", "{}: control surfaces", tr("Seitenleitwerk")),
                            PlotPoints::new(ring),
                        )
                        .fill_color(color.gamma_multiply(0.38))
                        .stroke(Stroke::new(1.0, color)),
                    );
                    draw_supports(
                        plot_ui,
                        &rudder.hinges.iter().map(|h| (fin_side(h.y_m, hinge(h.y_m)), h.support)).collect::<Vec<_>>(),
                        control::actuator_station(rudder).map(|h| fin_side(h, hinge(h))),
                        color,
                    );
                }
                // webs (STEG) of the fin structure: lines over the height in
                // the side view
                let fin_surface = fin.structural_surface();
                let fin_structure = fin_surface.as_ref().map(|s| structure_with_spars(s));
                let fin_webs = fin_structure
                    .as_ref()
                    .map(|s| web_positions(s))
                    .unwrap_or_default();
                for &web in &fin_webs {
                    let line: Vec<[f64; 2]> = (0..=FIN_WEB_SAMPLES)
                        .map(|i| {
                            let h = fin.height_m * i as f64 / FIN_WEB_SAMPLES as f64;
                            fin_side(h, web.fraction_at(h, fin.chord_at(h).0))
                        })
                        .collect();
                    plot_ui.line(
                        Line::new(trf!("{}: Stege (STEG)", "{}: webs (STEG)", tr("Seitenleitwerk")), PlotPoints::new(line))
                            .color(color.gamma_multiply(0.8))
                            .style(LineStyle::dashed_dense())
                            .width(1.2),
                    );
                }
                for rib in &fin.ribs {
                    plot_ui.line(
                        Line::new(
                            trf!("{}: Rippen", "{}: ribs", tr("Seitenleitwerk")),
                            PlotPoints::new(vec![fin_side(rib.y_m, 0.0), fin_side(rib.y_m, 1.0)]),
                        )
                        .color(color.gamma_multiply(0.7))
                        .width(1.0),
                    );
                }
                if let (Some(rudder), true) = (fin.rudder_chord_pct, fin.control_surfaces.is_empty()) {
                    let hinge = 1.0 - rudder / PERCENT_PER_UNIT;
                    plot_ui.line(
                        Line::new(
                            tr("Seitenleitwerk"),
                            PlotPoints::new(vec![fin_side(0.0, hinge), fin_side(fin.height_m, hinge)]),
                        )
                        .color(color)
                        .width(1.0),
                    );
                }
                let half = FIN_HALF_THICKNESS_FRACTION * fin.root_chord_m;
                // top view: the root profile of the fin structure (through
                // the fin placement), else a diamond
                let fin_profile = fin_surface.as_ref().and_then(|s| profile_points(project, s));
                let root = geometry.frame.origin_m;
                let top = match &fin_profile {
                    Some(points) => points
                        .iter()
                        .map(|q| {
                            let p = geometry.global_point_normal(fin, 0.0, q[0], q[1] * fin.root_chord_m);
                            layout.top(p[0], p[1])
                        })
                        .collect(),
                    None => vec![
                        layout.top(root[0], root[1]),
                        layout.top(root[0] + 0.3 * fin.root_chord_m, root[1] + half),
                        layout.top(root[0] + fin.root_chord_m, root[1]),
                        layout.top(root[0] + 0.3 * fin.root_chord_m, root[1] - half),
                    ],
                };
                if let Some(points) = &fin_profile {
                    for &web in &fin_webs {
                        let fraction = web.fraction_at(0.0, fin.root_chord_m);
                        if let Some((lower, upper)) = profile_z_range(points, fraction) {
                            let ends: Vec<[f64; 2]> = [lower, upper]
                                .iter()
                                .map(|&zc| {
                                    let p = geometry.global_point_normal(fin, 0.0, fraction, zc * fin.root_chord_m);
                                    layout.top(p[0], p[1])
                                })
                                .collect();
                            plot_ui.line(
                                Line::new(trf!("{}: Stege (STEG)", "{}: webs (STEG)", tr("Seitenleitwerk")), PlotPoints::new(ends))
                                    .color(color)
                                    .width(1.6),
                            );
                        }
                    }
                }
                // a section (height, profile ordinate) seen from the front
                let at_front = |h: f64, normal: f64| {
                    let p = geometry.global_point_normal(fin, h, 0.0, normal);
                    layout.front(p[1], p[2])
                };
                let front = vec![
                    at_front(0.0, half),
                    at_front(fin.height_m, 0.4 * half),
                    at_front(fin.height_m, -0.4 * half),
                    at_front(0.0, -half),
                ];
                // a pair on the wing tips: the left fin mirrored
                let mirrored = |ring: &[[f64; 2]], centre: [f64; 2], axis: usize| -> Vec<[f64; 2]> {
                    ring.iter()
                        .map(|q| {
                            let mut q = *q;
                            q[axis] = 2.0 * centre[axis] - q[axis];
                            q
                        })
                        .collect()
                };
                let mut rings = Vec::new();
                if fin.wing_tips().is_some() {
                    rings.push(mirrored(&top, layout.top(0.0, 0.0), 1));
                    rings.push(mirrored(&front, layout.front(0.0, 0.0), 0));
                }
                rings.extend([top, front]);
                for ring in rings {
                    plot_ui.polygon(Polygon::new(tr("Seitenleitwerk"), PlotPoints::new(ring.clone())).fill_color(fill).stroke(stroke));
                    hits.push(Hit::area(fin_key, ring, tooltip.clone(), None));
                }
                markers.push(Marker { point: layout.side(geometry.center_of_pressure_x_m, geometry.center_of_pressure_z_m), label: "D_S".into(), color, shape: MarkerShape::Circle, tooltip: tr("Druckpunkt des Seitenleitwerks (c/4 der MAC)").into(), anchor: egui::Align2::LEFT_BOTTOM});
            }
            // ---- centre of gravity, neutral points, reference points
            let cg = cg_color(dark);
            if let Some(limits) = &derived.cg_limits {
                let [forward, aft] = limits.outer_range();
                // short bars on the fuselage axis (side view) and on the
                // centre line (top view) -- not across the whole drawing
                let axis_z = |x: f64| {
                    components
                        .fuselage
                        .as_ref()
                        .and_then(|f| f.height_at(x))
                        .map_or(0.0, |h| h.axis_z_m)
                };
                let z = 0.5 * (axis_z(forward) + axis_z(aft)) - CG_RANGE_OFFSET_M;
                let t = CG_RANGE_TICK_HALF_M;
                let y = -CG_RANGE_OFFSET_M;
                let mut tooltip = trf!(
                    "Schwerpunktbereich x = {forward:.3} … {aft:.3} m",
                    "CG range x = {forward:.3} … {aft:.3} m"
                );
                for (mass, f, a) in limits.points_by_mass().unwrap_or_default() {
                    tooltip.push_str(&trf!(
                        "\nbei {mass:.0} kg: x = {f:.3} … {a:.3} m",
                        "\nat {mass:.0} kg: x = {f:.3} … {a:.3} m"
                    ));
                }
                // dimension line with end ticks: side view below the axis,
                // top view beside the centre line
                let side: [Vec<[f64; 2]>; 3] = [
                    vec![layout.side(forward, z), layout.side(aft, z)],
                    vec![layout.side(forward, z - t), layout.side(forward, z + t)],
                    vec![layout.side(aft, z - t), layout.side(aft, z + t)],
                ];
                let top: [Vec<[f64; 2]>; 3] = [
                    vec![layout.top(forward, y), layout.top(aft, y)],
                    vec![layout.top(forward, y - t), layout.top(forward, y + t)],
                    vec![layout.top(aft, y - t), layout.top(aft, y + t)],
                ];
                for line in side.iter().chain(top.iter()) {
                    plot_ui.line(
                        Line::new(tr("Schwerpunktbereich"), PlotPoints::new(line.clone()))
                            .color(cg)
                            .width(1.5),
                    );
                }
                for line in [&side[0], &top[0]] {
                    hits.push(Hit::line(AircraftKey::CgRange, line.clone(), tooltip.clone(), None));
                }
            }
            // mass cases with the same CG share one marker
            let mut groups: Vec<(f64, Vec<String>, Vec<String>)> = Vec::new();
            for (case, md) in project.mass_cases.iter().zip(&derived.mass_cases) {
                let tooltip = trf!(
                    "Massenfall {}: {} kg (Kraftstoff {} kg), Schwerpunkt x = {:.3} m = {:.1} % MAC",
                    "Mass case {}: {} kg (fuel {} kg), CG x = {:.3} m = {:.1} % MAC",
                    case.name, case.mass_kg, case.fuel_kg, md.cg_x_m, md.cg_mac_pct
                );
                match groups.iter_mut().find(|g| (g.0 - md.cg_x_m).abs() < CG_MERGE_M) {
                    Some(group) => {
                        group.1.push(case.name.clone());
                        group.2.push(tooltip);
                    }
                    None => groups.push((md.cg_x_m, vec![case.name.clone()], vec![tooltip])),
                }
            }
            // signs that would cover each other share one at their mean; the
            // tooltip has the single positions, zooming in separates them
            groups.sort_by(|a, b| a.0.total_cmp(&b.0));
            let sign_width = 2.0 * CG_SYMBOL_RADIUS_PX * plot_ui.transform().dvalue_dpos()[0].abs();
            let mut signs: Vec<(Vec<f64>, Vec<String>, Vec<String>)> = Vec::new();
            for (x, names, tooltips) in groups {
                match signs.last_mut().filter(|s| x - s.0[0] < sign_width) {
                    Some(sign) => {
                        sign.0.push(x);
                        sign.1.extend(names);
                        sign.2.extend(tooltips);
                    }
                    None => signs.push((vec![x], names, tooltips)),
                }
            }
            for (positions, mut names, tooltips) in signs {
                names.sort();
                let x = positions.iter().sum::<f64>() / positions.len() as f64;
                let z = components
                    .fuselage
                    .as_ref()
                    .and_then(|f| f.height_at(x))
                    .map_or(0.0, |h| h.axis_z_m);
                let label = trf!("SP {}", "CG {}", names.join(", "));
                let symbol_color = if dark { Color32::WHITE } else { Color32::BLACK };
                let tooltip = tooltips.join("\n");
                for point in [layout.side(x, z), layout.top(x, 0.0)] {
                    markers.push(Marker { point, label: label.clone(), color: symbol_color, shape: MarkerShape::Plus, tooltip: tooltip.clone(), anchor: egui::Align2::RIGHT_BOTTOM});
                }
            }
            if let (Some(x), Some(pct)) = (
                state.run.derived.aircraft_neutral_point_x_m,
                state.run.derived.aircraft_neutral_point_mac_pct,
            ) {
                let tooltip = trf!(
                    "Neutralpunkt des Flugzeugs (LSTB): x = {x:.3} m = {pct:.1} % MAC",
                    "Aircraft neutral point (LSTB): x = {x:.3} m = {pct:.1} % MAC"
                );
                for point in [layout.side(x, 0.0), layout.top(x, 0.0)] {
                    markers.push(Marker { point, label: "N₀".into(), color: np_color(dark), shape: MarkerShape::Asterisk, tooltip: tooltip.clone(), anchor: egui::Align2::LEFT_TOP});
                }
            }
            for point in derived.points.values().filter(|p| !p.derived) {
                markers.push(Marker { point: layout.side(point.x_m, point.z_m), label: point.label.clone(), color: fuselage_color(dark), shape: MarkerShape::Cross, tooltip: format!("{}: x = {:.3} m, z = {:.3} m", point.label, point.x_m, point.z_m), anchor: egui::Align2::LEFT_TOP});
            }
            // the front view stays free of the labels of the side view
            let front = [
                layout.front(-layout.half_span, layout.z_min),
                layout.front(layout.half_span, layout.z_max),
            ];
            let mut taken = draw_markers(plot_ui, &markers, &titles, &[front]);
            let below = layout.top_center - layout.half_span - 0.2;
            draw_grid_labels(plot_ui, &grid_labels, below, &mut taken);
            for (i, marker) in markers.iter().enumerate() {
                hits.push(Hit::line(AircraftKey::Marker(i), vec![marker.point], marker.tooltip.clone(), None));
            }
        });
    legend(
        ui,
        response.response.rect,
        project,
        state.run.derived.aircraft_neutral_point_x_m.is_some(),
        &LegendColors {
            surface: wing_color(dark),
            mac: mac_color(dark),
            cg_range: cg_color(dark),
            neutral_point: np_color(dark),
            reference: fuselage_color(dark),
        },
    );
    let interaction = canvas::interact(&drawing.hits, &response, |_, _| {});
    interaction.clicked
}

/// Show the aircraft view.
/// Critical margins of the component or control surface `key`.
fn critical_of<'a>(state: &'a ProjectState, key: &str) -> Option<&'a ComponentMargins> {
    state
        .run
        .critical_margins
        .iter()
        .find(|c| c.component == key)
}

/// The environments with their smallest margin (the summary above shows
/// the envelope; the detailed views belong to the first environment).
fn environments(ui: &mut egui::Ui, state: &ProjectState) {
    let Some(first) = state.run.environments.first() else {
        return;
    };
    ui.label(trf!(
        "Reserven: Umhüllende der Umgebungen [in Klammern]; Einzelansichten: {}",
        "Margins: envelope of the environments [in brackets]; detailed views: {}",
        first.environment.name
    ));
    egui::Grid::new("flugzeug_environments")
        .striped(true)
        .num_columns(4)
        .show(ui, |ui| {
            for header in [
                tr("Umgebung"),
                tr("Bedingung"),
                critical::margin_label(&state.run.margin_kind),
                tr("Bauteil"),
            ] {
                ui.strong(header);
            }
            ui.end_row();
            for e in &state.run.environments {
                let worst = critical::smallest(&e.critical_margins);
                ui.label(&e.environment.name);
                ui.label(&e.environment.condition);
                ui.label(worst.map_or("–".into(), |(_, m)| format!("{:.3}", m.margin)));
                ui.label(worst.map_or("–", |(component, _)| component));
                ui.end_row();
            }
        });
}

/// Damage tolerance of the principal structural elements: a substantiation
/// of its own below the table of strength and stability.
fn damage_tolerance(ui: &mut egui::Ui, state: &ProjectState, dark: bool) {
    let list: Vec<_> = state
        .run
        .critical_margins
        .iter()
        .filter_map(|c| Some((c.component.as_str(), c.damage_tolerance.as_ref()?)))
        .collect();
    if list.is_empty() {
        return;
    }
    ui.add_space(6.0);
    ui.strong(tr(
        "Schadenstoleranz der PSE (kein Schadenswachstum, sichere Last)",
    ));
    egui::Grid::new("schadenstoleranz")
        .striped(true)
        .num_columns(5)
        .show(ui, |ui| {
            for header in [
                tr("Bauteil"),
                critical::margin_label(&state.run.margin_kind),
                tr("Zone"),
                tr("Stelle [m]"),
                tr("maßgebender Lastfall"),
            ] {
                ui.strong(header);
            }
            ui.end_row();
            for (component, m) in list {
                ui.label(component);
                let color = if m.sufficient {
                    ui.visuals().text_color()
                } else {
                    super::status_critical(dark)
                };
                ui.label(RichText::new(format!("{:.3}", m.margin)).color(color));
                let mut zone = m.zone.clone().unwrap_or_else(|| "–".into());
                if let Some(environment) = &m.environment {
                    zone += &format!(" [{environment}]");
                }
                ui.label(zone);
                ui.label(m.station_m.map_or("–".to_string(), |x| format!("{x:.3}")));
                ui.label(m.load_case_title.as_deref().unwrap_or("–"));
                ui.end_row();
            }
        });
}

/// Table cells of the critical margin: value, check with its zone, station
/// and load case; the tooltip compares the smallest strength and stability
/// margins.
fn critical_cells(ui: &mut egui::Ui, state: &ProjectState, key: &str, dark: bool) {
    let margins = critical_of(state, key);
    let Some(m) = margins.and_then(|c| c.critical.as_ref()) else {
        ui.label("–");
        ui.label(tr("nicht bewertet"));
        ui.label("–");
        ui.label("–");
        return;
    };
    let color = if m.sufficient {
        ui.visuals().text_color()
    } else {
        super::status_critical(dark)
    };
    let describe = |m: &MarginRecord| {
        let mut text = tr(m.check.label()).to_string();
        if let Some(zone) = &m.zone {
            text += &format!(", {zone}");
        }
        if let Some(environment) = &m.environment {
            text += &format!(" [{environment}]");
        }
        text
    };
    let line = |title: &str, m: Option<&MarginRecord>| {
        m.map_or(format!("{title}: –"), |m| {
            format!("{title}: {:.3} ({})", m.margin, describe(m))
        })
    };
    let mut tooltip = format!(
        "{}\n{}",
        line(tr("Festigkeit"), margins.and_then(|c| c.strength.as_ref())),
        line(tr("Stabilität"), margins.and_then(|c| c.stability.as_ref()))
    );
    if let Some(m) = margins.and_then(|c| c.damage_tolerance.as_ref()) {
        tooltip += &format!("\n{}", line(tr("Schadenstoleranz"), Some(m)));
    }
    ui.label(RichText::new(format!("{:.3}", m.margin)).color(color))
        .on_hover_text(&tooltip);
    ui.label(describe(m)).on_hover_text(&tooltip);
    ui.label(m.station_m.map_or("–".into(), |x| format!("{x:.3}")));
    ui.label(m.load_case_title.as_deref().unwrap_or("–"));
}

/// Width of the fields of [`texts`] [px].
const TEXTS_WIDTH_PX: f32 = 640.0;
/// Height of the description, then it scrolls [px].
const DESCRIPTION_HEIGHT_PX: f32 = 110.0;

/// Name and description of the project. Both stand in the header of every
/// deck; the titles of the decks are entries of their own.
fn texts(app: &mut MulabitApp, ui: &mut egui::Ui) {
    let Some(state) = app.project.as_ref() else {
        return;
    };
    let project = state.built.input_project();
    let valid = Problems::of(app, project).valid();
    let (mut name, mut description) = (None, None);
    let free = app.project_locked().is_none();
    ui.add_enabled_ui(free, |ui| {
        ui.horizontal(|ui| {
            ui.label(tr("Name"));
            name = wide_text_field(ui, "name", &project.name, false, TEXTS_WIDTH_PX);
        });
        ui.label(tr("Beschreibung"))
            .on_hover_text(tr("Quellen und Annahmen; steht im Kopf jedes Decks"));
        egui::ScrollArea::vertical()
            .id_salt("aircraft_description")
            .max_height(DESCRIPTION_HEIGHT_PX)
            .show(ui, |ui| {
                let now = project.description.join("\n");
                description = wide_text_field(ui, "description", &now, true, TEXTS_WIDTH_PX);
            });
    });
    if let Some(name) = name {
        let name = name.trim().to_string();
        if name.is_empty() {
            app.message = Some((tr("Der Name darf nicht leer sein").into(), true));
        } else {
            app.edit_project(None, |project| {
                project.name = name;
                true
            });
        }
    }
    if let Some(text) = description {
        app.edit_project(None, |project| {
            project.description = text.trim_end().lines().map(str::to_string).collect();
            true
        });
    }
    command_bar(app, ui, valid);
    ui.separator();
}

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    let Some(state) = app.project.as_ref() else {
        ui.heading(tr("Flugzeug"));
        ui.label(tr("Kein Projekt geöffnet. Datei → Öffnen… und eine Projektdatei (JSON, \"format\": \"mulabit-project\") wählen."));
        return;
    };
    let mut open: Option<usize> = None;
    let mut open_surface: Option<usize> = None;
    let mut reload = false;
    let mut export = false;
    ui.horizontal_wrapped(|ui| {
        ui.heading(trf!(
            "Flugzeug: {}",
            "Aircraft: {}",
            state.built.input_project().name
        ));
        ui.toggle_value(
            &mut app.view_state.aircraft_texts_edit,
            tr("Name und Beschreibung"),
        );
        ui.weak(state.path.display().to_string());
        if ui
            .button(tr("Neu laden"))
            .on_hover_text(tr("Projektdatei neu lesen, Decks neu erzeugen und rechnen"))
            .clicked()
        {
            reload = true;
        }
        if ui
            .button(tr("Decks schreiben…"))
            .on_hover_text(tr(
                "Bauteil-Decks (.dat und .json) in ein Verzeichnis schreiben",
            ))
            .clicked()
        {
            export = true;
        }
    });
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Bauteile:"));
        for i in 0..state.built.decks.len() {
            let active = state.active_deck == Some(i);
            if ui.selectable_label(active, state.deck_label(i)).clicked() {
                open = Some(i);
            }
        }
    });
    if app.view_state.aircraft_texts_edit {
        texts(app, ui);
    }
    let height = (ui.available_height() - 230.0).max(260.0);
    let clicked = draw(app, ui, height);
    match clicked {
        Some(AircraftKey::Deck(i)) => open = Some(i),
        Some(AircraftKey::VerticalTail) => {
            app.message = Some((
                tr("Seitenleitwerk: nur Geometrie (kein Deck: deck_name und structure fehlen)")
                    .into(),
                false,
            ))
        }
        Some(AircraftKey::Fuselage) => {
            app.message = Some((
                tr("Rumpf: ein Segment anklicken, um sein Deck zu öffnen").into(),
                false,
            ))
        }
        _ => {}
    }
    let Some(state) = app.project.as_ref() else {
        return;
    };
    let dark = ui.visuals().dark_mode;
    let role = state.built.project.horizontal_surface_role();
    ui.columns(2, |columns| {
        let ui = &mut columns[0];
        ui.strong(tr("Zusammenfassung (sichere Lasten)"));
        egui::ScrollArea::both()
            .id_salt("flugzeug_summary")
            .show(ui, |ui| {
                egui::Grid::new("flugzeug_summary_grid")
                    .striped(true)
                    .num_columns(5)
                    .show(ui, |ui| {
                        let margin = critical::margin_label(&state.run.margin_kind);
                        for header in [
                            tr("Bauteil"),
                            margin,
                            tr("Nachweis"),
                            tr("Stelle [m]"),
                            tr("maßgebender Lastfall"),
                        ] {
                            ui.strong(header);
                        }
                        ui.end_row();
                        for (i, c) in state.run.components.iter().enumerate() {
                            if ui.link(state.deck_label(i)).clicked() {
                                open = Some(i);
                            }
                            critical_cells(ui, state, &critical::component_key(c), dark);
                            ui.end_row();
                        }
                        for (i, surface) in state.built.surfaces.iter().enumerate() {
                            let label = format!(
                                "{} ({})",
                                super::control_surface::nav_label_with_role(surface, role),
                                super::control_surface::parent_label_with_role(surface.parent, role)
                            );
                            if ui.link(label).clicked() {
                                open_surface = Some(i);
                            }
                            critical_cells(ui, state, &critical::surface_key(surface), dark);
                            ui.end_row();
                        }
                    });
                damage_tolerance(ui, state, dark);
                environments(ui, state);
                let d = &state.run.derived;
                ui.label(trf!(
                    "Flügel S = {:.3} m², b = {:.3} m, MAC = {:.3} m (Vorderkante x = {:.3} m)",
                    "Wing S = {:.3} m², b = {:.3} m, MAC = {:.3} m (leading edge x = {:.3} m)",
                    d.wing_area_m2, d.wing_span_m, d.wing_mac_m, d.wing_mac_leading_edge_x_m
                ));
                if let (Some(arm), Some(np)) = (d.tail_arm_m, d.horizontal_tail_neutral_point_x_m) {
                    ui.label(if role.is_canard() {
                        trf!(
                            "Canard-Neutralpunkt x = {np:.3} m, Hebelarm L_H = {arm:.3} m (abgeleitet, Canard vor dem Flügel)",
                            "Canard neutral point x = {np:.3} m, arm L_H = {arm:.3} m (derived, canard ahead of the wing)"
                        )
                    } else {
                        trf!(
                            "HLW-Neutralpunkt x = {np:.3} m, Hebelarm L_H = {arm:.3} m (abgeleitet)",
                            "Horizontal-tail neutral point x = {np:.3} m, tail arm L_H = {arm:.3} m (derived)"
                        )
                    });
                }
                if let (Some(x), Some(pct)) = (
                    d.aircraft_neutral_point_x_m,
                    d.aircraft_neutral_point_mac_pct,
                ) {
                    ui.label(trf!(
                        "Neutralpunkt Flugzeug (LSTB) x = {x:.3} m = {pct:.1} % MAC",
                        "Aircraft neutral point (LSTB) x = {x:.3} m = {pct:.1} % MAC"
                    ));
                }
                if let Some(report) = &state.built.loads.report {
                    generated_cases(ui, report, role);
                }
            });
        let ui = &mut columns[1];
        ui.strong(tr("Konsistenzprüfung"));
        egui::ScrollArea::vertical()
            .id_salt("flugzeug_checks")
            .show(ui, |ui| {
                for diagnostic in &state.run.diagnostics {
                    let color = match diagnostic.severity {
                        CheckSeverity::Error => super::status_critical(dark),
                        CheckSeverity::Warning => super::status_warning(dark),
                        CheckSeverity::Info => ui.visuals().weak_text_color(),
                    };
                    ui.label(
                        RichText::new(format!(
                            "{}: {}",
                            tr(diagnostic.severity.label()),
                            diagnostic.message
                        ))
                        .color(color),
                    )
                    .on_hover_text(format!("{}/{}", diagnostic.component, diagnostic.check));
                }
            });
    });
    if let Some(i) = open {
        app.open_project_deck(i);
    }
    if let Some(i) = open_surface {
        app.persistent.nav = Nav::ControlSurface(i);
        app.view_state.control_surface_case = 0;
    }
    if reload {
        app.request_action(crate::app::PendingAction::Reload, ui.ctx());
    }
    if export {
        let dialog = app.background.file_dialog();
        app.choose_path(
            dialog,
            crate::background::PathChoice::Folder,
            MulabitApp::write_project_decks,
        );
    }
}

/// Table of the load cases generated from the airworthiness code.
fn generated_cases(
    ui: &mut egui::Ui,
    report: &mulabit_core::project::loads::RegulationReport,
    role: HorizontalSurfaceRole,
) {
    let aero = &report.aero;
    // wash at the horizontal surface: downwash behind, upwash ahead of the wing
    let wash = if role.is_canard() {
        "1 + dε_u/dα"
    } else {
        "1 − dε/dα"
    };
    egui::CollapsingHeader::new(trf!(
        "Erzeugte Lastfälle: {} ({} Fälle)",
        "Generated load cases: {} ({} cases)",
        report.code,
        report.cases.len()
    ))
    .id_salt("flugzeug_generated_cases")
    .show(ui, |ui| {
        ui.label(trf!(
            "aus der Flügelrechnung: dCA/dα = {:.3}/rad, a_H = {:.3}/rad, {wash} = {:.3}, \
             cm0 = {:.3} (Klappen {:.3}); a_SLW = {:.3}/rad",
            "from the wing computation: dCA/dα = {:.3}/rad, a_H = {:.3}/rad, {wash} = {:.3}, \
             cm0 = {:.3} (flaps {:.3}); a_VT = {:.3}/rad",
            aero.wing_lift_slope_per_rad,
            aero.tail_lift_slope_per_rad,
            aero.wash_factor,
            aero.cm0_clean,
            aero.cm0_flaps,
            aero.fin_lift_slope_per_rad
        ));
        egui::Grid::new("flugzeug_generated_grid")
            .striped(true)
            .num_columns(6)
            .show(ui, |ui| {
                for header in [
                    tr("Bauteil"),
                    tr("Lastfall"),
                    "§",
                    "n",
                    "V [km/h]",
                    tr("Last [N]"),
                ] {
                    ui.strong(header);
                }
                ui.end_row();
                let number = |value: Option<f64>, decimals: usize| {
                    value.map_or("–".into(), |v| format!("{v:.decimals$}"))
                };
                for case in &report.cases {
                    ui.label(&case.component);
                    ui.label(&case.title).on_hover_text(&case.detail);
                    ui.label(&case.paragraph);
                    ui.label(number(case.load_factor, 2));
                    ui.label(number(case.speed_kmh, 1));
                    ui.label(number(case.force_n, 0));
                    ui.end_row();
                }
            });
    });
}

/// Navigation target of a deck kind.
pub fn nav_for(kind: ComponentKind) -> Nav {
    match kind {
        ComponentKind::FuselageSegment => Nav::Fuselage,
        _ => Nav::Planform,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A trapezoid stays one polygon; a wing whose sweep grows at a crank
    /// is split there, and every piece is convex.
    #[test]
    fn cranked_panel_is_filled_in_convex_pieces() {
        let trailing = [[2.0, 0.0], [2.0, 1.0], [2.0, 2.0], [2.0, 3.0]];
        let straight = [[0.0, 0.0], [0.2, 1.0], [0.4, 2.0], [0.6, 3.0]];
        assert_eq!(convex_ranges(&straight, &trailing), [(0, 3)]);
        let cranked = [[0.0, 0.0], [0.5, 1.0], [0.6, 2.0], [0.7, 3.0]];
        assert_eq!(convex_ranges(&cranked, &trailing), [(0, 1), (1, 3)]);
        for (start, end) in convex_ranges(&cranked, &trailing) {
            assert!(is_convex(&panel_ring(
                &cranked[start..=end],
                &trailing[start..=end]
            )));
        }
        assert!(!is_convex(&panel_ring(&cranked, &trailing)));
    }
}
