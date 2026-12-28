//! Fuselage (RULA/RUMP): top view of the half width a(x) (mirrored), the
//! RULA cut stations x_i and the RUMP section positions (click -> cross
//! section), a schematic side view from the RUMP heights b/b', the load
//! points x_FV/x_FH with force arrows of the selected RULA card, tables of
//! the RULA cards and RUMP sections.
//!
//! Both views share one plot (equal scale): the top view around z = 0,
//! the side view below it. Loads are LIMIT loads as given on the cards.

use super::aircraft::DrawnFrame;
use super::canvas::{self, Hit};
use super::geometry_drag::Mapping;
use crate::app::{MulabitApp, Nav};
use crate::compute::{CaseView, Station};
use crate::i18n::tr;
use crate::trf;
use egui::RichText;
use egui_plot::{
    Arrows, Legend, Line, LineStyle, Plot, PlotPoint, PlotPoints, Points, Polygon, Text,
};
use mulabit_core::project::geometry_drag::Plane;
use mulabit_core::project::geometry_edit::GeometryItem;
use mulabit_core::project::{self, Project};
use mulabit_core::section::fuselage::{contour, Fuselage, RulaCard, RumpResult};
use mulabit_core::strength::{ReserveFactors, StationAxis, StationMargin};
use mulabit_core::tolerance::SAME_POSITION_M;

/// Selection on the fuselage page.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FuselageKey {
    /// RULA cut station (index into `Fuselage::loads.y_m`, 1-based)
    Station(usize),
    /// RUMP card (index into `MulabitApp::rump_results`)
    Rump(usize),
    /// cutout (canopy, window; index in the project)
    Cutout(usize),
    /// frame (index in the project)
    Frame(usize),
    /// outline point of the project: top view, side view (index)
    HalfWidth(usize),
    Height(usize),
    /// load point of a RULA card: vertical (F_V) or horizontal (F_H, M_D)
    LoadPoint {
        card: usize,
        horizontal: bool,
    },
}

/// Longest force arrow relative to the largest half width/height.
const ARROW_LENGTH_FRACTION: f64 = 0.9;
/// Shortest drawn arrow relative to the longest (non-zero forces).
const MIN_ARROW_FRACTION: f64 = 0.15;
/// Gap between top view and side view relative to the largest half size.
const VIEW_GAP_FRACTION: f64 = 0.9;
/// Extra x range left and right of the drawing relative to its length.
const X_PAD_FRACTION: f64 = 0.04;
/// Font size of the force and station labels in the drawing [pt].
const LABEL_SIZE: f32 = 13.0;
/// Font size of the view titles in the drawing [pt].
const VIEW_TITLE_SIZE: f32 = 12.5;
/// Fallback half size of the drawing without a(x) [m].
const DEFAULT_HALF_SIZE_M: f64 = 0.5;

/// Opacity of the area of a cutout [-].
const OPENING_FILL: f32 = 0.25;
/// Points of the curved edges of a cutout in the drawing [-].
const OPENING_POINTS: usize = 24;

/// How the section of a RUMP card is analysed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SectionType {
    /// Closed shell.
    Closed,
    /// Open above the sill (canopy): the side walls carry the torsion.
    Open,
    /// Lower shell and roof joined by the window posts.
    WindowRow,
}

impl SectionType {
    pub fn of(rump: &RumpResult) -> Self {
        if rump.card.window_bay.is_some() {
            SectionType::WindowRow
        } else if rump.card.cutout_bay.is_some() {
            SectionType::Open
        } else {
            SectionType::Closed
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            SectionType::Closed => tr("geschlossen"),
            SectionType::Open => tr("offen"),
            SectionType::WindowRow => tr("Fensterreihe"),
        }
    }

    pub fn explanation(self) -> &'static str {
        match self {
            SectionType::Closed => tr("Geschlossene Schale"),
            SectionType::Open => tr(
                "Offener Querschnitt: Die Haube trägt nicht. Die Seitenwände übernehmen die Torsion als Kräftepaar zwischen den Spanten.",
            ),
            SectionType::WindowRow => tr(
                "Seitenöffnungen: Unterschale und Dach tragen, verbunden durch die Fensterstege.",
            ),
        }
    }
}

/// A cutout of the project in the coordinates of the drawing.
#[derive(Clone, PartialEq)]
struct Opening {
    /// Index in the cutouts of the project.
    index: usize,
    tooltip: String,
    /// Side view (heights relative to the fuselage axis).
    side: Vec<[f64; 2]>,
    /// Top view; empty for a side opening (the roof covers it).
    top: Vec<[f64; 2]>,
}

/// A frame in the coordinates of the drawing.
#[derive(Clone, PartialEq)]
struct FrameLines {
    /// Index in the frames of the project.
    index: usize,
    label: String,
    x_m: f64,
    /// Top view and side view (from below).
    lines: [Vec<[f64; 2]>; 2],
}

impl FrameLines {
    fn of(drawn: &DrawnFrame, side_z0: f64) -> Self {
        let (frame, x, a) = (drawn.frame, drawn.frame.x_m, drawn.half_width_m);
        let name = frame.label.as_ref().unwrap_or(&frame.name);
        FrameLines {
            index: drawn.index,
            label: format!("{name} ({})", tr(frame.purpose.label())),
            x_m: x,
            lines: [
                vec![[x, -a], [x, a]],
                vec![[x, side_z0 - drawn.lower_m], [x, side_z0 + drawn.upper_m]],
            ],
        }
    }
}

/// Width of the tables at first [px]: the assignments fit, the drawing keeps
/// about half of a small window.
const TABLE_PANEL_WIDTH_PX: f32 = 475.0;

/// A point of the outline tables in one view.
struct OutlineMark {
    key: FuselageKey,
    at: [[f64; 2]; 2],
    /// Name of the cross section the station refers to.
    section: Option<String>,
}

/// The outline of the project in and beside the active segment, in the
/// coordinates of the drawing.
#[derive(Default)]
struct OutlineLines {
    /// Both sides of the top view, upper and lower edge of the side view.
    lines: Vec<Vec<[f64; 2]>>,
    /// Points of the tables in the drawn range.
    points: Vec<OutlineMark>,
}

impl OutlineLines {
    fn of(fuselage: &project::Fuselage, (start, end): (f64, f64), side_z0: f64) -> Self {
        let inside = |x: f64| x >= start && x <= end;
        let mut out = OutlineLines::default();
        let mut x: Vec<f64> = vec![start, end];
        for (index, p) in fuselage.half_width.iter().enumerate() {
            if inside(p.x_m) {
                x.push(p.x_m);
                let points = [[p.x_m, p.half_width_m], [p.x_m, -p.half_width_m]];
                out.points.push(OutlineMark {
                    key: FuselageKey::HalfWidth(index),
                    at: points,
                    section: None,
                });
            }
        }
        for index in 0..fuselage.height.len() {
            let Some(p) = fuselage.outline_station(index) else {
                continue;
            };
            if inside(p.x_m) {
                x.push(p.x_m);
                let key = FuselageKey::Height(index);
                let section = fuselage.height[index].cross_section.clone();
                // its width is no point of the top view: a mark to select it
                let width = section.as_ref().and(fuselage.half_width_at(p.x_m));
                if let Some(a) = width {
                    out.points.push(OutlineMark {
                        key,
                        at: [[p.x_m, a], [p.x_m, -a]],
                        section: section.clone(),
                    });
                }
                out.points.push(OutlineMark {
                    key,
                    at: [[p.x_m, side_z0 + p.upper_m], [p.x_m, side_z0 - p.lower_m]],
                    section,
                });
            }
        }
        x.sort_by(f64::total_cmp);
        // repeated points break the filling of a polygon
        x.dedup_by(|a, b| (*a - *b).abs() < SAME_POSITION_M);
        let line = |z: &dyn Fn(f64) -> Option<f64>| -> Vec<[f64; 2]> {
            x.iter().filter_map(|&x| Some([x, z(x)?])).collect()
        };
        out.lines = vec![
            line(&|x| fuselage.half_width_at(x)),
            line(&|x| fuselage.half_width_at(x).map(|a| -a)),
            line(&|x| fuselage.height_at(x).map(|h| side_z0 + h.upper_m)),
            line(&|x| fuselage.height_at(x).map(|h| side_z0 - h.lower_m)),
        ];
        out
    }
}

/// The outline drawn with the active segment as it is in `project`.
fn drawn_outline<'a>(
    app: &MulabitApp,
    project: Option<&'a Project>,
) -> Option<(&'a project::Fuselage, (f64, f64))> {
    let project = project?;
    let range = app.project.as_ref()?.drawn_outline_range(project)?;
    Some((project.components.fuselage.as_ref()?, range))
}

/// The engine compartment under the cowling in the drawn range, as an x
/// range [m]; None without a firewall or an entered compartment.
fn cowling_range(project: &Project, (start, end): (f64, f64)) -> Option<(f64, f64)> {
    let structure = project::masses::fuselage_structure_range(project)?;
    let (nose, tail) = project.components.fuselage.as_ref()?.x_range_m()?;
    let compartment = if structure.start_m > nose + SAME_POSITION_M {
        (nose, structure.start_m)
    } else {
        (structure.end_m, tail)
    };
    let drawn = (compartment.0.max(start), compartment.1.min(end));
    (drawn.1 > drawn.0 + SAME_POSITION_M).then_some(drawn)
}

/// The element of the project behind a key of the drawing.
fn geometry_item(key: &FuselageKey) -> Option<GeometryItem> {
    Some(match *key {
        FuselageKey::Frame(index) => GeometryItem::Frame { index },
        FuselageKey::Cutout(index) => GeometryItem::Cutout { index },
        FuselageKey::HalfWidth(index) => GeometryItem::HalfWidth { index },
        FuselageKey::Height(index) => GeometryItem::Height { index },
        _ => return None,
    })
}

/// Largest half width above the height `z_m` (relative to the axis) as a
/// fraction of the half width a, from the contour of a RUMP card.
fn open_width_fraction(rump: &RumpResult, z_m: f64) -> f64 {
    if z_m <= 0.0 {
        return 1.0;
    }
    let (card, a) = (&rump.card, rump.half_width_m);
    let points = contour(
        card.point_count,
        a,
        card.height_upper_m,
        card.shape_upper_m,
        card.height_lower_m,
        card.shape_lower_m.abs(),
    );
    // percent of the width 2a, so half the width is 50 %
    let level = 100.0 * z_m / (2.0 * a);
    let mut widest = 0.0f64;
    for pair in points.windows(2) {
        let ((x1, y1, _), (x2, y2, _)) = (pair[0], pair[1]);
        if (y1 - level) * (y2 - level) <= 0.0 && y1 != y2 {
            let x = x1 + (level - y1) / (y2 - y1) * (x2 - x1);
            widest = widest.max(x.abs() / 50.0);
        }
    }
    widest.min(1.0)
}

/// The cutouts of the project in the active segment (`cards` sorted by x).
fn openings(app: &MulabitApp, project: Option<&Project>, cards: &[&RumpResult]) -> Vec<Opening> {
    let Some((fuselage, cutouts)) = app
        .project
        .as_ref()
        .zip(project)
        .and_then(|(state, project)| state.active_cutouts(project))
    else {
        return Vec::new();
    };
    let (Some(first), Some(last)) = (cards.first(), cards.last()) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for (index, cutout) in cutouts {
        let (start, end) = (
            cutout.x_start_m.max(first.x_m),
            cutout.x_end_m.min(last.x_m),
        );
        if end <= start {
            continue;
        }
        let fraction = |x: f64, sill: f64| {
            let k = cards
                .partition_point(|c| c.x_m <= x)
                .clamp(1, cards.len().max(2) - 1);
            let (Some(a), Some(b)) = (cards.get(k - 1), cards.get(k)) else {
                return open_width_fraction(first, sill);
            };
            let t = ((x - a.x_m) / (b.x_m - a.x_m)).clamp(0.0, 1.0);
            (1.0 - t) * open_width_fraction(a, sill) + t * open_width_fraction(b, sill)
        };
        let (mut lower, mut upper, mut width) = (Vec::new(), Vec::new(), Vec::new());
        for k in 0..=OPENING_POINTS {
            let x = start + (end - start) * k as f64 / OPENING_POINTS as f64;
            let (Some(height), Some(a)) = (fuselage.height_at(x), fuselage.half_width_at(x)) else {
                continue;
            };
            let sill = cutout.z_above_m - height.axis_z_m;
            let top = cutout.z_below_m.map_or(height.upper_m, |z| {
                (z - height.axis_z_m).min(height.upper_m)
            });
            if top <= sill {
                continue;
            }
            lower.push([x, sill]);
            upper.push([x, top]);
            width.push([x, a * fraction(x, sill)]);
        }
        if lower.len() < 2 {
            continue;
        }
        let close = |a: &[[f64; 2]], b: Vec<[f64; 2]>| -> Vec<[f64; 2]> {
            a.iter().copied().chain(b.into_iter().rev()).collect()
        };
        let label = cutout.label.clone().unwrap_or_else(|| cutout.name.clone());
        let mut tooltip = trf!(
            "Ausschnitt {label}: x = {} … {} m, Brüstung z = {} m",
            "Cutout {label}: x = {} … {} m, sill z = {} m",
            cutout.x_start_m,
            cutout.x_end_m,
            cutout.z_above_m
        );
        tooltip.push('\n');
        tooltip.push_str(if cutout.z_below_m.is_some() {
            SectionType::WindowRow.explanation()
        } else {
            SectionType::Open.explanation()
        });
        out.push(Opening {
            index,
            tooltip,
            side: close(&lower, upper),
            top: if cutout.z_below_m.is_some() {
                Vec::new()
            } else {
                close(&width, width.iter().map(|p| [p[0], -p[1]]).collect())
            },
        });
    }
    out
}

/// Fuselage load cases as plot cases: one [`CaseView`] per RULA load case
/// (vertical = odd, horizontal = even number), stations = cuts x_i (stored
/// in `y_m`), chord = fuselage width 2 a(x).
pub fn case_views(fuselage: &Fuselage, cards: &[RulaCard]) -> Vec<CaseView> {
    let loads = &fuselage.loads;
    let station_count = loads.station_count();
    (1..=fuselage.load_case_count)
        .filter_map(|load_case| {
            let per_station = loads.per_load_case.get(load_case)?;
            let (title, horizontal) = cards
                .iter()
                .find_map(|card| {
                    if card.load_case_vertical == load_case {
                        Some((card.title.trim().to_owned(), false))
                    } else if card.load_case_horizontal == load_case {
                        Some((card.title.trim().to_owned(), true))
                    } else {
                        None
                    }
                })
                .unwrap_or_else(|| (String::new(), load_case % 2 == 0));
            let line = cards
                .iter()
                .find(|c| c.load_case_vertical == load_case || c.load_case_horizontal == load_case)
                .map_or(0, |c| c.line);
            let stations = (1..=station_count)
                .filter_map(|i| {
                    let cut = per_station.get(i)?;
                    let x_m = loads.y_m[i];
                    Some(Station {
                        y_m: x_m,
                        chord_m: 2.0 * fuselage.planform.chord_at(x_m).0,
                        // + 0.0: no "-0" for (x_F - x_i) * 0
                        shear_force_n: cut.shear_force_n + 0.0,
                        bending_moment_n_m: cut.bending_moment_n_m + 0.0,
                        torsion_moment_n_m: cut.torsion_moment_n_m + 0.0,
                        cm: 0.0,
                        cg_percent_chord: 0.0,
                        lift_coefficient_local: 0.0,
                    })
                })
                .collect();
            Some(CaseView {
                number: load_case,
                title: format!(
                    "{title} ({})",
                    if horizontal {
                        tr("horizontal")
                    } else {
                        tr("vertikal")
                    }
                ),
                load_factor: 0.0,
                card_load_factor: 0.0,
                mass_kg: 0.0,
                dynamic_pressure_pa: 0.0,
                speed_kmh: 0.0,
                lift_coefficient: 0.0,
                non_lifting_mass_kg: 0.0,
                ballast_kg: 0.0,
                distribution_numbers: Vec::new(),
                line,
                stations,
            })
        })
        .collect()
}

/// Margins of the RUMP stations (one per RUMP card, the run with the smaller RF of the two
/// section runs), in input order.
pub fn fuselage_margins(app: &MulabitApp) -> Vec<StationMargin> {
    mulabit_core::strength::evaluate(&app.sections, &app.strength_params())
        .into_iter()
        .filter(|m| m.axis == StationAxis::Fuselage)
        .collect()
}

/// Margin of a RUMP result (matched by card line) with its reserve
/// factors (combined, σ, τ); None if not computed or not loaded.
fn margin_of<'a>(
    margins: &'a [StationMargin],
    factors: &[Option<ReserveFactors>],
    rump: &RumpResult,
) -> Option<(&'a StationMargin, ReserveFactors)> {
    margins
        .iter()
        .zip(factors)
        .find(|(m, _)| m.card_line == rump.card.line)
        .filter(|(m, _)| m.reserve_factor.is_some_and(f64::is_finite))
        .and_then(|(m, f)| Some((m, (*f)?)))
}

/// Half width a(x) pairs (x, a) of the RULA planform.
fn half_width_pairs(fuselage: &Fuselage) -> Vec<[f64; 2]> {
    fuselage
        .planform
        .chord_pairs
        .chunks_exact(2)
        .map(|p| [p[0], p[1]])
        .collect()
}

/// Shows the cross-section of a RUMP card.
pub fn open_cross_section(app: &mut MulabitApp, rump_index: usize) {
    if let Some(rump) = app.rump_results.get(rump_index) {
        app.view_state.section_y_m = rump.card.x_m;
        app.view_state.section_fuselage = true;
        app.persistent.nav = Nav::CrossSection;
    }
}

/// Short summary for the overview (fuselage-only decks).
pub fn summary_text(app: &MulabitApp) -> Option<String> {
    let pairs = half_width_pairs(&app.fuselage);
    let (first, last) = (pairs.first()?, pairs.last()?);
    let max_width = pairs.iter().map(|p| p[1]).fold(0.0, f64::max);
    Some(trf!(
        "a(x) von x = {:.3} bis {:.3} m, größte Breite 2a = {:.3} m · {} Schnitte x_i · {} RULA-Karten ({} Lastfälle) · {} RUMP-Querschnitte",
        "a(x) from x = {:.3} to {:.3} m, max. width 2a = {:.3} m · {} cuts x_i · {} RULA cards ({} load cases) · {} RUMP cross sections",
        first[0],
        last[0],
        2.0 * max_width,
        app.fuselage.loads.station_count(),
        app.rula_cards.len(),
        app.fuselage.load_case_count,
        app.rump_results.len()
    ))
}

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    if app.rula_cards.is_empty() && app.rump_results.is_empty() {
        ui.heading(tr("Rumpf"));
        ui.label(tr(
            "Keine gerechneten Rumpfkarten (RULA/RUMP): Rechnung abwarten oder Diagnosen prüfen.",
        ));
        return;
    }
    let dark = ui.visuals().dark_mode;
    let units = app.persistent.units;
    let strength_params = app.strength_params();
    let margins = fuselage_margins(app);
    let factors: Vec<Option<ReserveFactors>> = margins
        .iter()
        .map(|m| super::station_factors(&app.sections, m, &strength_params))
        .collect();
    let card_count = app.rula_cards.len();
    let selected_card = app
        .view_state
        .fuselage_case
        .min(card_count.saturating_sub(1));

    // ---- control bar ----
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new(tr("Rumpf (RULA/RUMP)")).strong());
        ui.separator();
        ui.label(tr("RULA-Karte:"));
        let label_of = |k: usize, card: &RulaCard| {
            trf!(
                "{}. {} (LF {}/{})",
                "{}. {} (LC {}/{})",
                k + 1,
                card.title.trim(),
                card.load_case_vertical,
                card.load_case_horizontal
            )
        };
        egui::ComboBox::from_id_salt("rumpf_case")
            .selected_text(
                app.rula_cards
                    .get(selected_card)
                    .map_or("–".into(), |c| label_of(selected_card, c)),
            )
            .show_ui(ui, |ui| {
                for (k, card) in app.rula_cards.iter().enumerate() {
                    ui.selectable_value(&mut app.view_state.fuselage_case, k, label_of(k, card));
                }
            });
        if ui.small_button("<").clicked() && selected_card > 0 {
            app.view_state.fuselage_case = selected_card - 1;
        }
        if ui.small_button(">").clicked() && selected_card + 1 < card_count {
            app.view_state.fuselage_case = selected_card + 1;
        }
        ui.separator();
        ui.weak(tr("sichere Lasten (limit loads)"))
            .on_hover_text(super::margin_hover(&strength_params));
    });
    let selected_card = app
        .view_state
        .fuselage_case
        .min(card_count.saturating_sub(1));

    let mut table_click: Option<FuselageKey> = None;
    let mut jump: Option<usize> = None;
    let mut open_section: Option<usize> = None;

    // ---- tables on the right ----
    egui::Panel::right("rumpf_tab")
        .resizable(true)
        .default_size(TABLE_PANEL_WIDTH_PX)
        .show(ui, |ui| {
            // texts wrap at the width of the panel; wider tables scroll and
            // leave the drawing its room
            let panel_width = ui.available_width();
            egui::ScrollArea::both().show(ui, |ui| {
                ui.set_max_width(panel_width);
                if let Some(component) = super::geometry_editor::editable_component(app) {
                    let item = app.view_state.fuselage_selection.and_then(|k| geometry_item(&k));
                    let new = super::geometry_editor::show(app, ui, &component, item.as_ref());
                    if matches!(new, Some(super::geometry_editor::NewSelection::Nothing)) {
                        app.view_state.fuselage_selection = None;
                    }
                    if let Some(chosen) = super::geometry_tables::fuselage(app, ui, item.as_ref()) {
                        app.view_state.fuselage_selection = match chosen {
                            Some(GeometryItem::HalfWidth { index }) => {
                                Some(FuselageKey::HalfWidth(index))
                            }
                            Some(GeometryItem::Height { index }) => Some(FuselageKey::Height(index)),
                            Some(GeometryItem::Frame { index }) => Some(FuselageKey::Frame(index)),
                            Some(GeometryItem::Cutout { index }) => Some(FuselageKey::Cutout(index)),
                            _ => None,
                        };
                    }
                    super::cross_sections::collapsed_list(app, ui);
                    super::geometry_editor::assignments(app, ui);
                    ui.separator();
                }
                let first_line = app.rula_cards.first().map_or(0, |c| c.line);
                ui.label(trf!(
                    "a(x) und Schnitte x_i aus der ersten RULA-Karte (Zeile {first_line}); {} Schnitte, {} Lastfälle",
                    "a(x) and cuts x_i from the first RULA card (line {first_line}); {} cuts, {} load cases",
                    app.fuselage.loads.station_count(),
                    app.fuselage.load_case_count
                ));
                ui.add_space(4.0);
                ui.strong(tr("RULA-Lastfälle"));
                egui::Grid::new("rumpf_rula").striped(true).show(ui, |ui| {
                    for header in [
                        tr("Nr"), tr("LF"), tr("Titel"), "F_V [N]", "x_FV [m]", "F_H [N]", "x_FH [m]", "M_D [N·m]",
                    ] {
                        ui.weak(header);
                    }
                    ui.end_row();
                    for (k, card) in app.rula_cards.iter().enumerate() {
                        let response = ui.selectable_label(k == selected_card, (k + 1).to_string());
                        if response.clicked() {
                            app.view_state.fuselage_case = k;
                        }
                        if response.double_clicked() {
                            jump = Some(card.line.saturating_sub(1));
                        }
                        ui.label(format!(
                            "{}/{}",
                            card.load_case_vertical, card.load_case_horizontal
                        ));
                        ui.label(card.title.trim());
                        ui.monospace(format!("{:.0}", card.force_vertical_n));
                        ui.monospace(format!("{:.3}", card.force_vertical_x_m));
                        ui.monospace(format!("{:.0}", card.force_horizontal_n));
                        ui.monospace(format!("{:.3}", card.force_horizontal_x_m));
                        ui.monospace(format!("{:.0}", card.torsion_moment_n_m));
                        ui.end_row();
                    }
                });
                ui.weak(tr("LF = Lastfallnummern vertikal/horizontal; Doppelklick: Zeile im Rohtext"));
                ui.add_space(6.0);
                ui.strong(tr("RUMP-Querschnitte"));
                let kind = strength_params.margin.label();
                egui::Grid::new("rumpf_rump").striped(true).show(ui, |ui| {
                    for header in [
                        tr("Zeile"), "x_R [m]", tr("Schale"), "x_k [m]", "a [m]", "b / b' [m]", "s / s' [m]", tr("LF"),
                        strength_params.margin.label_sigma(),
                        strength_params.margin.label_tau(),
                        kind,
                    ] {
                        ui.weak(header);
                    }
                    ui.end_row();
                    for (k, rump) in app.rump_results.iter().enumerate() {
                        let selected =
                            app.view_state.fuselage_selection == Some(FuselageKey::Rump(k));
                        let response = ui.selectable_label(selected, rump.card.line.to_string());
                        if selected && app.view_state.scroll_to_selection {
                            response.scroll_to_me(Some(egui::Align::Center));
                        }
                        if response.clicked() {
                            table_click = Some(FuselageKey::Rump(k));
                        }
                        if response.double_clicked() {
                            jump = Some(rump.card.line.saturating_sub(1));
                        }
                        ui.monospace(format!("{:.3}", rump.card.x_m));
                        let section_type = SectionType::of(rump);
                        ui.label(section_type.label())
                            .on_hover_text(section_type.explanation());
                        ui.monospace(format!("{:.3}", rump.x_m));
                        ui.monospace(format!("{:.3}", rump.half_width_m));
                        ui.monospace(format!(
                            "{:.3} / {:.3}",
                            rump.card.height_upper_m, rump.card.height_lower_m
                        ));
                        ui.monospace(format!(
                            "{:.3} / {:.3}",
                            rump.card.shape_upper_m,
                            rump.card.shape_lower_m.abs()
                        ));
                        match margin_of(&margins, &factors, rump) {
                            Some((m, f)) => {
                                let color = if m.reserve_factor.is_none_or(|rf| rf >= 1.0) {
                                    ui.visuals().text_color()
                                } else {
                                    super::status_critical(dark)
                                };
                                ui.label(m.governing_load_case.to_string());
                                ui.monospace(super::margin_value_text(&strength_params, f.sigma));
                                ui.monospace(super::margin_value_text(&strength_params, f.tau));
                                ui.label(
                                    RichText::new(super::margin_value_text(
                                        &strength_params,
                                        f.combined,
                                    ))
                                    .monospace()
                                    .color(color),
                                );
                            }
                            None => {
                                ui.label("–");
                                ui.label("–");
                                ui.label("–");
                                ui.label("–");
                            }
                        }
                        if ui
                            .small_button(tr("Querschnitt"))
                            .on_hover_text(tr("im Querschnitt zeigen (Segmentstrom des Kerns)"))
                            .clicked()
                        {
                            open_section = Some(k);
                        }
                        ui.end_row();
                    }
                });
                ui.weak(trf!(
                    "x_k = nächstkleinerer Schnitt x_i ≤ x_R (dort wird gerechnet); maßgebend ist der Lauf (vertikal / horizontal) mit dem kleineren {}; j = {} (Formeln im Tooltip der Kopfzeile)",
                    "x_k = next smaller cut x_i ≤ x_R (computed there); governing is the run (vertical / horizontal) with the smaller {}; j = {} (formulas in the header tooltip)",
                    strength_params.margin.label(),
                    strength_params.safety_factor
                ));
                if let Some(FuselageKey::Station(i)) = app.view_state.fuselage_selection {
                    station_loads_table(app, ui, i);
                }
            });
        });
    app.view_state.scroll_to_selection = false;

    // ---- geometry ----
    let pairs = half_width_pairs(&app.fuselage);
    let loads = &app.fuselage.loads;
    let stations: Vec<f64> = (1..=loads.station_count()).map(|i| loads.y_m[i]).collect();
    let half_width = |x: f64| -> f64 {
        if pairs.is_empty() {
            0.0
        } else {
            app.fuselage.planform.chord_at(x).0
        }
    };
    let mut rump_cards: Vec<&RumpResult> = app.rump_results.iter().collect();
    rump_cards.sort_by(|a, b| a.x_m.total_cmp(&b.x_m));
    // the outline beside the segment (cowling, tail cone); of the computed
    // project: the scale stays while a point is dragged
    let computed_outline = drawn_outline(app, app.computed_project());
    let outline_x = |x: f64| computed_outline.is_some_and(|(_, r)| x >= r.0 && x <= r.1);
    let outline_half_width = computed_outline.map_or(0.0, |(fuselage, _)| {
        let table = fuselage.half_width_table();
        let points = table.iter().filter(|p| outline_x(p.x_m));
        points.map(|p| p.half_width_m).fold(0.0, f64::max)
    });
    let outline_height = computed_outline.map_or(0.0, |(fuselage, _)| {
        let stations = fuselage.outline_stations();
        let points = stations.iter().filter(|p| outline_x(p.x_m));
        points.map(|p| p.upper_m.max(p.lower_m)).fold(0.0, f64::max)
    });
    let max_half_width = pairs
        .iter()
        .map(|p| p[1])
        .fold(outline_half_width, f64::max);
    let max_height = rump_cards
        .iter()
        .map(|r| r.card.height_upper_m.max(r.card.height_lower_m))
        .fold(outline_height, f64::max);
    let half_size = {
        let size = max_half_width.max(max_height);
        if size > 0.0 {
            size
        } else {
            DEFAULT_HALF_SIZE_M
        }
    };
    // side view centre line
    let side_z0 = -(max_half_width.max(half_size)
        + VIEW_GAP_FRACTION * half_size
        + max_height.max(half_size));
    let x_values: Vec<f64> = pairs
        .iter()
        .map(|p| p[0])
        .chain(stations.iter().copied())
        .chain(
            app.rula_cards
                .iter()
                .flat_map(|c| [c.force_vertical_x_m, c.force_horizontal_x_m]),
        )
        .chain(computed_outline.iter().flat_map(|(_, r)| [r.0, r.1]))
        .collect();
    let x_min = x_values.iter().copied().fold(f64::INFINITY, f64::min);
    let x_max = x_values.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let force_max = app
        .rula_cards
        .iter()
        .flat_map(|c| [c.force_vertical_n.abs(), c.force_horizontal_n.abs()])
        .fold(0.0, f64::max);
    let arrow_length = |force: f64| -> f64 {
        if force_max <= 0.0 || force == 0.0 {
            return 0.0;
        }
        let max_length = ARROW_LENGTH_FRACTION * half_size;
        force.signum() * (force.abs() / force_max).max(MIN_ARROW_FRACTION) * max_length
    };

    let text_color = ui.visuals().text_color();
    let weak = ui.visuals().weak_text_color();
    let gray = if dark {
        egui::Color32::from_gray(150)
    } else {
        egui::Color32::from_gray(120)
    };
    let color_rump = super::case_color(dark, 0);
    let color_vertical = super::case_color(dark, 1);
    let color_horizontal = super::case_color(dark, 2);
    let outline_fill = text_color.gamma_multiply(0.06);

    // outline rings
    let top_ring: Vec<[f64; 2]> = pairs
        .iter()
        .map(|p| [p[0], p[1]])
        .chain(pairs.iter().rev().map(|p| [p[0], -p[1]]))
        .collect();
    let side_upper: Vec<[f64; 2]> = rump_cards
        .iter()
        .map(|r| [r.x_m, side_z0 + r.card.height_upper_m])
        .collect();
    let side_lower: Vec<[f64; 2]> = rump_cards
        .iter()
        .map(|r| [r.x_m, side_z0 - r.card.height_lower_m])
        .collect();
    let side_ring: Vec<[f64; 2]> = side_upper
        .iter()
        .copied()
        .chain(side_lower.iter().rev().copied())
        .collect();

    // cutouts (canopy, windows): side view moved to its centre line
    let openings_of = |project| {
        let mut list = openings(app, project, &rump_cards);
        for point in list.iter_mut().flat_map(|o| &mut o.side) {
            point[1] += side_z0;
        }
        list
    };
    let edited = super::geometry_editor::edited(app);
    let openings = openings_of(app.computed_project());
    let openings_now = openings_of(edited);
    let color_opening = super::case_color(dark, 3);

    // ---- hits ----
    let mut hits: Vec<Hit<FuselageKey>> = Vec::new();
    for opening in &openings_now {
        for ring in [&opening.side, &opening.top] {
            if !ring.is_empty() {
                hits.push(Hit::area(
                    FuselageKey::Cutout(opening.index),
                    ring.clone(),
                    opening.tooltip.clone(),
                    None,
                ));
            }
        }
    }
    let rula_line = app.rula_cards.first().map(|c| c.line.saturating_sub(1));
    let selected_rula = app.rula_cards.get(selected_card);
    for (k, &x) in stations.iter().enumerate() {
        let a = half_width(x);
        let mut tooltip = trf!(
            "Schnitt x_{} = {x:.3} m, a = {a:.3} m",
            "Cut x_{} = {x:.3} m, a = {a:.3} m",
            k + 1
        );
        if let Some(card) = selected_rula {
            let case_loads = |lc: usize| loads.per_load_case.get(lc).and_then(|v| v.get(k + 1));
            for (lc, name) in [
                (card.load_case_vertical, tr("vertikal")),
                (card.load_case_horizontal, tr("horizontal")),
            ] {
                if let Some(cut) = case_loads(lc) {
                    tooltip.push_str(&trf!(
                        "\nLF {lc} ({name}): Q = {:.0} N, MB = {:.0} N·m, MD = {:.0} N·m",
                        "\nLC {lc} ({name}): Q = {:.0} N, MB = {:.0} N·m, MD = {:.0} N·m",
                        cut.shear_force_n + 0.0,
                        cut.bending_moment_n_m + 0.0,
                        cut.torsion_moment_n_m + 0.0
                    ));
                }
            }
        }
        hits.push(Hit::line(
            FuselageKey::Station(k + 1),
            vec![[x, -a], [x, a]],
            tooltip,
            rula_line,
        ));
    }
    for (k, rump) in app.rump_results.iter().enumerate() {
        let a = rump.half_width_m;
        let mut tooltip = trf!(
            "RUMP Zeile {}: x_R = {:.3} m, gerechnet bei Schnitt x_k = {:.3} m\na = {:.3} m, b = {:.3} m, s = {:.3} m, b' = {:.3} m, s' = {:.3} m, {} Konturpunkte",
            "RUMP line {}: x_R = {:.3} m, computed at cut x_k = {:.3} m\na = {:.3} m, b = {:.3} m, s = {:.3} m, b' = {:.3} m, s' = {:.3} m, {} contour points",
            rump.card.line,
            rump.card.x_m,
            rump.x_m,
            a,
            rump.card.height_upper_m,
            rump.card.shape_upper_m,
            rump.card.height_lower_m,
            rump.card.shape_lower_m.abs(),
            rump.card.point_count
        );
        if let Some((m, f)) = margin_of(&margins, &factors, rump) {
            tooltip.push_str(&trf!(
                "\n{} (Lastfall {})",
                "\n{} (load case {})",
                super::margins_text(&strength_params, &f),
                m.governing_load_case
            ));
        }
        tooltip.push_str(&format!("\n{}", SectionType::of(rump).explanation()));
        tooltip.push_str(tr("\nKlick: Querschnitt anzeigen"));
        hits.push(Hit::line(
            FuselageKey::Rump(k),
            vec![[rump.x_m, -a], [rump.x_m, a]],
            tooltip.clone(),
            Some(rump.card.line.saturating_sub(1)),
        ));
        hits.push(Hit::line(
            FuselageKey::Rump(k),
            vec![
                [rump.x_m, side_z0 - rump.card.height_lower_m],
                [rump.x_m, side_z0 + rump.card.height_upper_m],
            ],
            tooltip,
            Some(rump.card.line.saturating_sub(1)),
        ));
    }
    if let Some(card) = selected_rula {
        hits.push(Hit::line(
            FuselageKey::LoadPoint {
                card: selected_card,
                horizontal: false,
            },
            vec![
                [card.force_vertical_x_m, side_z0],
                [card.force_vertical_x_m, side_z0 + arrow_length(card.force_vertical_n)],
            ],
            trf!(
                "LF {} vertikal: F_V = {:.0} N bei x_FV = {:.3} m\nMB(x_i) = (x_FV − x_i)·F_V, Q = F_V",
                "LC {} vertical: F_V = {:.0} N at x_FV = {:.3} m\nMB(x_i) = (x_FV − x_i)·F_V, Q = F_V",
                card.load_case_vertical, card.force_vertical_n, card.force_vertical_x_m
            ),
            Some(card.line.saturating_sub(1)),
        ));
        hits.push(Hit::line(
            FuselageKey::LoadPoint {
                card: selected_card,
                horizontal: true,
            },
            vec![
                [card.force_horizontal_x_m, 0.0],
                [card.force_horizontal_x_m, arrow_length(card.force_horizontal_n)],
            ],
            trf!(
                "LF {} horizontal: F_H = {:.0} N bei x_FH = {:.3} m, M_D = {:.0} N·m\nMB(x_i) = −(x_FH − x_i)·F_H, Q = F_H, MD = M_D",
                "LC {} horizontal: F_H = {:.0} N at x_FH = {:.3} m, M_D = {:.0} N·m\nMB(x_i) = −(x_FH − x_i)·F_H, Q = F_H, MD = M_D",
                card.load_case_horizontal,
                card.force_horizontal_n,
                card.force_horizontal_x_m,
                card.torsion_moment_n_m
            ),
            Some(card.line.saturating_sub(1)),
        ));
    }

    // ---- frames of the project (active segment) ----
    let frames_of = |project: Option<&Project>| -> Vec<FrameLines> {
        let frames = app
            .project
            .as_ref()
            .zip(project)
            .map_or(Vec::new(), |(state, project)| state.active_frames(project));
        frames.iter().map(|f| FrameLines::of(f, side_z0)).collect()
    };
    let frames = frames_of(app.computed_project());
    let frames_now = frames_of(edited);
    for frame in &frames_now {
        for line in &frame.lines {
            hits.push(Hit::line(
                FuselageKey::Frame(frame.index),
                line.clone(),
                trf!(
                    "Spant {}\nx = {:.3} m",
                    "Frame {}\nx = {:.3} m",
                    frame.label,
                    frame.x_m
                ),
                None,
            ));
        }
    }
    // what was changed since the last computation
    let mut changed: Vec<Vec<[f64; 2]>> = Vec::new();
    for frame in frames_now.iter().filter(|f| !frames.contains(f)) {
        changed.extend(frame.lines.iter().cloned());
    }
    for opening in openings_now.iter().filter(|o| !openings.contains(o)) {
        for ring in [&opening.side, &opening.top] {
            changed.push(ring.iter().chain(ring.first()).copied().collect());
        }
    }
    let color_changed = super::select_color(ui);
    // outline points of the project, outline changed since the computation
    let outline_of = |project: Option<&Project>| {
        drawn_outline(app, project)
            .map(|(fuselage, range)| OutlineLines::of(fuselage, range, side_z0))
            .unwrap_or_default()
    };
    let outline_now = outline_of(edited);
    // outline and cowling of the computed project
    let outline_computed = outline_of(app.computed_project());
    let cowling = app.computed_project().and_then(|project| {
        let (fuselage, range) = computed_outline?;
        let range = cowling_range(project, range)?;
        Some(OutlineLines::of(fuselage, range, side_z0).lines)
    });
    let color_cowling = super::case_color(dark, 4);
    if outline_computed.lines != outline_now.lines {
        changed.extend(outline_now.lines.iter().cloned());
    }
    let mut outline_points: Vec<[f64; 2]> = Vec::new();
    let mut section_points: Vec<[f64; 2]> = Vec::new();
    for mark in &outline_now.points {
        for point in &mark.at {
            let mut tooltip = trf!(
                "Rumpfumriss, x = {:.3} m",
                "Fuselage outline, x = {:.3} m",
                point[0]
            );
            match &mark.section {
                Some(name) => {
                    section_points.push(*point);
                    tooltip.push('\n');
                    tooltip.push_str(&super::cross_sections::hover_text(name));
                }
                None => outline_points.push(*point),
            }
            hits.push(Hit::line(mark.key, vec![*point], tooltip, None));
        }
    }
    let frame_color = super::aircraft::frame_color(dark);

    // ---- drawing ----
    let label_offset = 0.08 * half_size;
    // force labels extend towards the middle of the drawing
    let x_mid = 0.5 * (x_min + x_max);
    let label_anchor = |x: f64, below: bool| match (x > x_mid, below) {
        (true, true) => egui::Align2::RIGHT_TOP,
        (true, false) => egui::Align2::RIGHT_BOTTOM,
        (false, true) => egui::Align2::LEFT_TOP,
        (false, false) => egui::Align2::LEFT_BOTTOM,
    };
    // room for the force labels at the ends
    let (x_lo, x_hi) = if x_min.is_finite() && x_max.is_finite() {
        let pad = X_PAD_FRACTION * (x_max - x_min);
        (x_min - pad, x_max + pad)
    } else {
        (0.0, 1.0)
    };
    let drag_id = egui::Id::unique("rumpf_drag");
    let response = Plot::new("rumpf")
        .data_aspect(1.0)
        .allow_drag(super::geometry_drag::pan_allowed(ui, drag_id))
        .include_x(x_lo)
        .include_x(x_hi)
        .legend(Legend::default().position(egui_plot::Corner::LeftBottom))
        .show_x(false)
        .show_y(false)
        .show_axes([true, false])
        .x_axis_label(crate::units::axis(
            units,
            tr("x (Rumpfstation)"),
            crate::units::Quantity::Length,
        ))
        .show(ui, |plot_ui| {
            if x_min.is_finite() && x_max.is_finite() {
                // centre lines (load arm) of both views
                for z in [0.0, side_z0] {
                    plot_ui.line(
                        Line::new("", PlotPoints::new(vec![[x_min, z], [x_max, z]]))
                            .allow_band(false)
                            .color(gray)
                            .style(LineStyle::dashed_loose())
                            .width(1.0)
                            .allow_hover(false),
                    );
                }
                for frame in &frames {
                    for line in &frame.lines {
                        plot_ui.line(
                            Line::new(tr("Spante"), PlotPoints::new(line.clone()))
                                .color(frame_color)
                                .width(2.0),
                        );
                    }
                    let foot = frame.lines[1][0];
                    plot_ui.text(
                        Text::new(
                            "",
                            PlotPoint::new(foot[0], foot[1] - label_offset),
                            frame.label.as_str(),
                        )
                        .color(frame_color)
                        .anchor(egui::Align2::CENTER_TOP),
                    );
                }
                for line in &outline_computed.lines {
                    plot_ui.line(
                        Line::new(
                            tr("Umriss neben dem Abschnitt"),
                            PlotPoints::new(line.clone()),
                        )
                        .allow_band(false)
                        .color(text_color)
                        .width(1.0)
                        .allow_hover(false),
                    );
                }
                if let Some(lines) = &cowling {
                    for pair in lines.chunks_exact(2) {
                        let mut ring: Vec<[f64; 2]> = pair[0]
                            .iter()
                            .chain(pair[1].iter().rev())
                            .copied()
                            .collect();
                        ring.dedup();
                        if ring.len() > 1 && ring.first() == ring.last() {
                            ring.pop();
                        }
                        plot_ui.polygon(
                            Polygon::new(tr("Motorhaube"), PlotPoints::new(ring))
                                .fill_color(color_cowling.gamma_multiply(OPENING_FILL))
                                .stroke(egui::Stroke::new(1.5, color_cowling))
                                .allow_hover(false),
                        );
                    }
                }
                for (name, points, filled) in [
                    (tr("Umrisspunkt"), &outline_points, false),
                    (tr("Umrisspunkt mit Querschnitt"), &section_points, true),
                ] {
                    if !points.is_empty() {
                        plot_ui.points(
                            Points::new(name, PlotPoints::new(points.clone()))
                                .shape(egui_plot::MarkerShape::Square)
                                .filled(filled)
                                .color(text_color)
                                .radius(4.0)
                                .allow_hover(false),
                        );
                    }
                }
                for line in &changed {
                    plot_ui.line(
                        Line::new(
                            tr("geändert, noch nicht gerechnet"),
                            PlotPoints::new(line.clone()),
                        )
                        .allow_band(false)
                        .color(color_changed)
                        .style(LineStyle::dashed_dense())
                        .width(2.0)
                        .allow_hover(false),
                    );
                }
                plot_ui.text(
                    Text::new(
                        "",
                        PlotPoint::new(x_min, half_size + 4.0 * label_offset),
                        RichText::new(tr("Draufsicht: halbe Breite ±a(x)")).size(VIEW_TITLE_SIZE),
                    )
                    .color(weak)
                    .anchor(egui::Align2::LEFT_BOTTOM),
                );
                plot_ui.text(
                    Text::new(
                        "",
                        PlotPoint::new(
                            x_min,
                            side_z0 + max_height.max(half_size) + 4.0 * label_offset,
                        ),
                        RichText::new(tr("Seitenansicht (schematisch): b oben, b' unten aus RUMP"))
                            .size(VIEW_TITLE_SIZE),
                    )
                    .color(weak)
                    .anchor(egui::Align2::LEFT_BOTTOM),
                );
            }
            if top_ring.len() >= 4 {
                plot_ui.polygon(
                    Polygon::new(tr("Rumpf a(x)"), PlotPoints::new(top_ring.clone()))
                        .fill_color(outline_fill)
                        .stroke(egui::Stroke::new(2.0, text_color))
                        .allow_hover(false),
                );
            }
            if side_ring.len() >= 4 {
                plot_ui.polygon(
                    Polygon::new(tr("Rumpf a(x)"), PlotPoints::new(side_ring.clone()))
                        .fill_color(outline_fill)
                        .stroke(egui::Stroke::new(2.0, text_color))
                        .allow_hover(false),
                );
            }
            for opening in &openings {
                for ring in [&opening.side, &opening.top] {
                    if ring.is_empty() {
                        continue;
                    }
                    plot_ui.polygon(
                        Polygon::new(tr("Ausschnitt"), PlotPoints::new(ring.clone()))
                            .fill_color(color_opening.gamma_multiply(OPENING_FILL))
                            .stroke(egui::Stroke::new(1.5, color_opening))
                            .style(LineStyle::dashed_loose())
                            .allow_hover(false),
                    );
                }
            }
            for &x in &stations {
                let a = half_width(x);
                plot_ui.line(
                    Line::new(
                        tr("Schnitt x_i (RULA)"),
                        PlotPoints::new(vec![[x, -a], [x, a]]),
                    )
                    .allow_band(false)
                    .color(gray)
                    .width(1.0)
                    .allow_hover(false),
                );
            }
            for rump in &app.rump_results {
                let a = rump.half_width_m;
                let (b, b_lower) = (rump.card.height_upper_m, rump.card.height_lower_m);
                for points in [
                    vec![[rump.x_m, -a], [rump.x_m, a]],
                    vec![[rump.x_m, side_z0 - b_lower], [rump.x_m, side_z0 + b]],
                ] {
                    plot_ui.line(
                        Line::new(tr("RUMP-Querschnitt"), PlotPoints::new(points))
                            .allow_band(false)
                            .color(color_rump)
                            .width(2.5)
                            .allow_hover(false),
                    );
                }
            }
            // x_R labels: alternately above and below (close stations)
            for (k, rump) in rump_cards.iter().enumerate() {
                let a = rump.half_width_m;
                let below = k % 2 == 1;
                plot_ui.text(
                    Text::new(
                        "",
                        PlotPoint::new(
                            rump.x_m,
                            if below {
                                -a - label_offset
                            } else {
                                a + label_offset
                            },
                        ),
                        RichText::new(format!("{:.2}", rump.card.x_m)).size(LABEL_SIZE),
                    )
                    .color(color_rump)
                    .anchor(if below {
                        egui::Align2::CENTER_TOP
                    } else {
                        egui::Align2::CENTER_BOTTOM
                    }),
                );
            }
            // load points of all cards (faint), arrows of the selected card
            let all_points: Vec<[f64; 2]> = app
                .rula_cards
                .iter()
                .flat_map(|c| {
                    [
                        [c.force_horizontal_x_m, 0.0],
                        [c.force_vertical_x_m, side_z0],
                    ]
                })
                .collect();
            if !all_points.is_empty() {
                plot_ui.points(
                    Points::new(tr("Lastpunkte (alle Karten)"), PlotPoints::new(all_points))
                        .color(gray)
                        .radius(3.0)
                        .allow_hover(false),
                );
            }
            if let Some(card) = selected_rula {
                let vertical = arrow_length(card.force_vertical_n);
                let horizontal = arrow_length(card.force_horizontal_n);
                let x_v = card.force_vertical_x_m;
                let x_h = card.force_horizontal_x_m;
                if vertical != 0.0 {
                    plot_ui.arrows(
                        Arrows::new(
                            tr("F_V (vertikal, Seitenansicht)"),
                            PlotPoints::new(vec![[x_v, side_z0]]),
                            PlotPoints::new(vec![[x_v, side_z0 + vertical]]),
                        )
                        .color(color_vertical)
                        .tip_length(12.0)
                        .allow_hover(false),
                    );
                }
                if vertical != 0.0 {
                    plot_ui.text(
                        Text::new(
                            "",
                            PlotPoint::new(
                                x_v,
                                side_z0 + vertical + vertical.signum() * label_offset,
                            ),
                            RichText::new(trf!(
                                "F_V = {:.0} N (LF {})",
                                "F_V = {:.0} N (LC {})",
                                card.force_vertical_n,
                                card.load_case_vertical
                            ))
                            .size(LABEL_SIZE),
                        )
                        .color(color_vertical)
                        .anchor(label_anchor(x_v, vertical < 0.0)),
                    );
                }
                if horizontal != 0.0 {
                    plot_ui.arrows(
                        Arrows::new(
                            tr("F_H (seitlich, Draufsicht)"),
                            PlotPoints::new(vec![[x_h, 0.0]]),
                            PlotPoints::new(vec![[x_h, horizontal]]),
                        )
                        .color(color_horizontal)
                        .tip_length(12.0)
                        .allow_hover(false),
                    );
                }
                let mut text = trf!(
                    "F_H = {:.0} N (LF {})",
                    "F_H = {:.0} N (LC {})",
                    card.force_horizontal_n,
                    card.load_case_horizontal
                );
                if card.torsion_moment_n_m != 0.0 {
                    text.push_str(&format!("\nM_D = {:.0} N·m", card.torsion_moment_n_m));
                }
                let below = horizontal < 0.0;
                if horizontal != 0.0 || card.torsion_moment_n_m != 0.0 {
                    plot_ui.text(
                        Text::new(
                            "",
                            PlotPoint::new(
                                x_h,
                                horizontal + if below { -label_offset } else { label_offset },
                            ),
                            RichText::new(text).size(LABEL_SIZE),
                        )
                        .color(color_horizontal)
                        .anchor(label_anchor(x_h, below)),
                    );
                }
            }
        });
    let painter = canvas::plot_painter(ui, &response);
    if let Some(key) = app.view_state.fuselage_selection {
        for hit in hits.iter().filter(|h| h.key == key) {
            canvas::polyline(
                &painter,
                &response.transform,
                &hit.points,
                egui::Stroke::new(4.0, super::select_color(ui)),
            );
        }
    }
    let mut grabbed = None;
    if super::geometry_editor::editable_component(app).is_some() {
        let mapping = Mapping::Fuselage { side_z0 };
        let selected = app
            .view_state
            .fuselage_selection
            .and_then(|k| geometry_item(&k));
        super::geometry_drag::dimensions(
            app,
            ui,
            drag_id,
            &response,
            selected.as_ref(),
            &[Plane::FuselageTop, Plane::FuselageSide],
            mapping,
        );
        grabbed = super::geometry_drag::handle(
            app,
            ui,
            drag_id,
            &response,
            &hits,
            &geometry_item,
            mapping,
        );
    }
    let interaction = canvas::interact(&hits, &response, |_, _| {});
    if let Some(key) = grabbed.or(interaction.clicked).or(table_click) {
        app.view_state.fuselage_selection = Some(key);
        app.view_state.scroll_to_selection = interaction.clicked.is_some();
        match key {
            FuselageKey::Rump(k) if interaction.clicked.is_some() => open_section = Some(k),
            FuselageKey::Station(i) => {
                // a RUMP card cut at this station -> also select it for the
                // cross-section page
                let x = app.fuselage.loads.y_m.get(i).copied().unwrap_or(0.0);
                if let Some(rump) = app
                    .rump_results
                    .iter()
                    .find(|r| (r.x_m - x).abs() < SAME_POSITION_M)
                {
                    app.view_state.section_y_m = rump.card.x_m;
                    app.view_state.section_fuselage = true;
                }
            }
            FuselageKey::LoadPoint { card, .. } => app.view_state.fuselage_case = card,
            _ => {}
        }
    }
    if let Some(k) = open_section {
        open_cross_section(app, k);
    }
    if let Some(line) = interaction.jump_line.or(jump) {
        app.jump_to_line(line);
    }
}

/// Loads of all RULA load cases at one cut station.
fn station_loads_table(app: &MulabitApp, ui: &mut egui::Ui, station: usize) {
    let loads = &app.fuselage.loads;
    let Some(&x) = loads.y_m.get(station) else {
        return;
    };
    ui.add_space(6.0);
    ui.separator();
    ui.strong(trf!(
        "Schnittlasten bei x_{station} = {x:.3} m",
        "Section loads at x_{station} = {x:.3} m"
    ));
    egui::Grid::new("rumpf_station")
        .striped(true)
        .show(ui, |ui| {
            for header in [tr("LF"), tr("Fall"), "Q [N]", "MB [N·m]", "MD [N·m]"] {
                ui.weak(header);
            }
            ui.end_row();
            for case in &app.fuselage_cases {
                let Some(cut) = case
                    .stations
                    .iter()
                    .find(|s| (s.y_m - x).abs() < SAME_POSITION_M)
                else {
                    continue;
                };
                ui.label(case.number.to_string());
                ui.label(&case.title);
                ui.monospace(format!("{:.0}", cut.shear_force_n));
                ui.monospace(format!("{:.0}", cut.bending_moment_n_m));
                ui.monospace(format!("{:.0}", cut.torsion_moment_n_m));
                ui.end_row();
            }
        });
}

#[cfg(test)]
mod tests {
    use super::*;
    use mulabit_core::aero::cards::RunOptions;
    use mulabit_core::tolerance::{FLOAT_EXACT, ROUNDING_NOISE};

    fn run(deck: &str) -> crate::compute::Computed {
        let path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/legacy")
            .join(deck);
        crate::compute::compute_bytes(&std::fs::read(path).unwrap(), &RunOptions::default())
            .unwrap()
    }

    #[test]
    fn rula_cases_as_plot_cases() {
        let computed = run("LEGACY_RUMPF.DAT");
        let cases = case_views(&computed.fuselage, &computed.rula_cards);
        assert_eq!(computed.rula_cards.len(), 8);
        assert_eq!(cases.len(), 16);
        assert_eq!(computed.rump_results.len(), 5);
        // LF 1: vertical, F_V = -5420 N at x_FV = 6.060 m, cuts 3.5 .. 5.5
        let first = &cases[0];
        assert!(first.title.ends_with("(vertikal)"), "{}", first.title);
        assert_eq!(first.stations.len(), 5);
        assert!((first.stations[0].y_m - 3.5).abs() < FLOAT_EXACT);
        assert!((first.stations[0].shear_force_n + 5420.0).abs() < ROUNDING_NOISE);
        assert!(
            (first.stations[0].bending_moment_n_m - (6.060 - 3.5) * -5420.0).abs()
                < ROUNDING_NOISE * 5420.0,
            "{}",
            first.stations[0].bending_moment_n_m
        );
        // LF 12: horizontal of card 6, M_D = 895 N m
        assert!(cases[11].title.ends_with("(horizontal)"));
        assert!((cases[11].stations[2].torsion_moment_n_m - 895.0).abs() < ROUNDING_NOISE);
    }

    /// The cowling reaches from the firewall to the end of the outline on
    /// the side of the engine; without a firewall there is none.
    #[test]
    fn cowling_lies_beside_the_firewall() {
        use mulabit_core::project::FramePurpose;
        for (file, tractor) in [
            ("legacy/LEGACY_PROJECT.json", Some(true)),
            ("vtail4/VTAIL4_PROJECT.json", Some(true)),
            ("varieze/VARIEZE_PROJECT.json", Some(false)),
            ("starship/STARSHIP_PROJECT.json", None),
        ] {
            let path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
                .join("../../examples")
                .join(file);
            let project = project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap();
            let fuselage = project.components.fuselage.as_ref().unwrap();
            let (nose, tail) = fuselage.x_range_m().unwrap();
            let range = cowling_range(&project, (nose, tail));
            let firewall = || {
                let mut frames = fuselage.frames.iter();
                let found = frames.find(|f| f.purpose == FramePurpose::Firewall);
                found.unwrap().x_m
            };
            let expected = tractor.map(|tractor| {
                if tractor {
                    (nose, firewall())
                } else {
                    (firewall(), tail)
                }
            });
            assert_eq!(range, expected, "{file}");
            // a segment on the other side of the firewall shows none of it
            if let Some((start, end)) = range {
                let away = if start == nose {
                    (end, tail)
                } else {
                    (nose, start)
                };
                assert_eq!(cowling_range(&project, away), None, "{file}");
            }
        }
    }
}
