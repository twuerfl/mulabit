//! Symbols, legend and label placement of the three-view
//! ([`super::aircraft`]).

use super::aircraft::{draw_cg_symbol, frame_color, LABEL_SIZE, TITLE_SIZE};
use crate::i18n::tr;
use egui::{Color32, Pos2, Rect, RichText, Stroke, Vec2};
use egui_plot::{Line, MarkerShape, PlotPoint, PlotPoints, PlotUi, Points, Text};
use mulabit_core::project::control;
use mulabit_core::project::{ControlSurface, ParentComponent, Project, SupportKind};

/// Dash of the extended Fowler flap in the legend [px], about the loose
/// dashes of the plot line.
const FOWLER_DASH_PX: f32 = 7.0;
/// Gap between those dashes [px].
const FOWLER_GAP_PX: f32 = 4.0;

/// Radius of the hinge marker [px].
const HINGE_RADIUS_PX: f32 = 3.5;
/// Radius of the actuator marker [px].
const ACTUATOR_RADIUS_PX: f32 = 4.0;
/// Half length of the track symbol along the chord [px].
const TRACK_HALF_LENGTH_PX: f32 = 7.0;
/// Radius of the two rollers of the track symbol [px].
const TRACK_ROLLER_RADIUS_PX: f32 = 2.4;
/// Width of the symbol column of the legend [px].
const SYMBOL_WIDTH_PX: f32 = 30.0;
/// Row height of the legend and of stacked labels [px].
const ROW_HEIGHT_PX: f32 = 16.0;
/// Margin around and inside the legend [px].
const MARGIN_PX: f32 = 8.0;
/// Rows a label is moved up or down at most to find a free place.
const MAX_LABEL_ROWS: i32 = 8;

/// The supports (hinge: diamond; track: bar along the chord with the front
/// and the rear roller) and the actuator (open square) of a control
/// surface; the chord runs along the plot x axis.
pub fn draw_supports(
    plot_ui: &mut PlotUi,
    supports: &[([f64; 2], SupportKind)],
    actuator: Option<[f64; 2]>,
    color: Color32,
) {
    let hinges: Vec<[f64; 2]> = supports
        .iter()
        .filter(|s| s.1 == SupportKind::Hinge)
        .map(|s| s.0)
        .collect();
    if !hinges.is_empty() {
        plot_ui.points(
            Points::new(tr("Scharnier"), PlotPoints::new(hinges))
                .shape(MarkerShape::Diamond)
                .radius(HINGE_RADIUS_PX)
                .color(color)
                .allow_hover(false),
        );
    }
    let half = f64::from(TRACK_HALF_LENGTH_PX) * plot_ui.transform().dvalue_dpos()[0].abs();
    for (p, _) in supports.iter().filter(|s| s.1 == SupportKind::Track) {
        let ends = vec![[p[0] - half, p[1]], [p[0] + half, p[1]]];
        plot_ui.line(
            Line::new(tr("Schiene"), PlotPoints::new(ends.clone()))
                .color(color)
                .width(2.0)
                .allow_hover(false),
        );
        plot_ui.points(
            Points::new(tr("Schiene"), PlotPoints::new(ends))
                .shape(MarkerShape::Circle)
                .radius(TRACK_ROLLER_RADIUS_PX)
                .color(color)
                .allow_hover(false),
        );
    }
    if let Some(actuator) = actuator {
        plot_ui.points(
            Points::new(tr("Ruderantrieb"), PlotPoints::new(vec![actuator]))
                .shape(MarkerShape::Square)
                .radius(ACTUATOR_RADIUS_PX)
                .filled(false)
                .color(color)
                .allow_hover(false),
        );
    }
}

/// A marker of the three-view with its label. Plus: the centre-of-gravity
/// sign.
pub struct Marker {
    pub point: [f64; 2],
    pub label: String,
    pub color: Color32,
    pub shape: MarkerShape,
    pub tooltip: String,
    pub anchor: egui::Align2,
}

/// Draw the markers; a label that would cover another one moves up or down
/// by whole rows and gets a thin line to its marker. `titles`: lower left
/// corner and text of the view titles, kept free as well.
pub fn draw_markers(plot_ui: &mut PlotUi, markers: &[Marker], titles: &[([f64; 2], &str)]) {
    let transform = *plot_ui.transform();
    let text_size = |plot_ui: &PlotUi, text: &str, size: f32| {
        plot_ui.ctx().fonts_mut(|f| {
            let font = egui::FontId::proportional(size);
            f.layout_no_wrap(text.to_string(), font, Color32::BLACK)
                .size()
        })
    };
    let mut taken: Vec<Rect> = titles
        .iter()
        .map(|(point, text)| {
            let at = transform.position_from_point(&PlotPoint::new(point[0], point[1]));
            egui::Align2::LEFT_BOTTOM.anchor_size(at, text_size(plot_ui, text, TITLE_SIZE))
        })
        .collect();
    for marker in markers {
        let [x, y] = marker.point;
        if marker.shape == MarkerShape::Plus {
            draw_cg_symbol(plot_ui, marker.point, marker.color);
        } else {
            plot_ui.points(
                Points::new(marker.label.clone(), PlotPoints::new(vec![marker.point]))
                    .shape(marker.shape)
                    .radius(5.0)
                    .filled(true)
                    .color(marker.color),
            );
        }
        let text = if marker.anchor.x() == egui::Align::Max {
            format!("{}  ", marker.label)
        } else {
            format!("  {}", marker.label)
        };
        let size = text_size(plot_ui, &text, LABEL_SIZE);
        let at = transform.position_from_point(&PlotPoint::new(x, y));
        let place = |row: i32| {
            let pos = at + Vec2::new(0.0, row as f32 * ROW_HEIGHT_PX);
            (pos, marker.anchor.anchor_size(pos, size))
        };
        // natural place first, then alternately one row further away
        let outward = if marker.anchor.y() == egui::Align::Max {
            -1
        } else {
            1
        };
        let (pos, rect) = (0..=MAX_LABEL_ROWS)
            .flat_map(|k| [outward * k, -outward * k])
            .map(place)
            .find(|(_, rect)| !taken.iter().any(|t| t.intersects(*rect)))
            .unwrap_or_else(|| place(0));
        taken.push(rect);
        let target = transform.value_from_position(pos);
        if pos != at {
            plot_ui.line(
                Line::new(
                    "",
                    PlotPoints::new(vec![marker.point, [target.x, target.y]]),
                )
                .color(marker.color.gamma_multiply(0.6))
                .width(0.8),
            );
        }
        plot_ui.text(
            Text::new(
                "",
                target,
                RichText::new(text).size(LABEL_SIZE).color(marker.color),
            )
            .anchor(marker.anchor),
        );
    }
}

/// Entry of the legend.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Symbol {
    Hinge,
    Track,
    Actuator,
    FowlerExtended,
    Web,
    Rib,
    Frame,
    Mac,
    Cg,
    CgRange,
    NeutralPoint,
    Pressure,
    Reference,
}

/// Colours of the entries that have one of their own.
pub struct LegendColors {
    pub surface: Color32,
    pub mac: Color32,
    pub cg_range: Color32,
    pub neutral_point: Color32,
    pub reference: Color32,
}

/// The symbols the drawing of this project contains.
fn symbols(project: &Project, neutral_point: bool) -> Vec<Symbol> {
    let c = &project.components;
    let surfaces = || std::iter::once(&c.wing).chain(c.horizontal_tail.as_ref());
    let controls: Vec<&ControlSurface> = surfaces()
        .flat_map(|s| &s.control_surfaces)
        .chain(c.vertical_tail.iter().flat_map(|v| &v.control_surfaces))
        .collect();
    let supported = |kind: SupportKind| {
        controls
            .iter()
            .any(|s| s.hinges.iter().any(|h| h.support == kind))
    };
    let ribs = surfaces().any(|s| !s.ribs.is_empty())
        || c.vertical_tail.as_ref().is_some_and(|v| !v.ribs.is_empty());
    [
        (Symbol::Hinge, supported(SupportKind::Hinge)),
        (Symbol::Track, supported(SupportKind::Track)),
        (
            Symbol::Actuator,
            controls
                .iter()
                .any(|s| control::actuator_station(s).is_some()),
        ),
        (
            Symbol::FowlerExtended,
            c.wing
                .control_surfaces
                .iter()
                .any(|s| control::fowler_leading_edge(project, ParentComponent::Wing, s).is_some()),
        ),
        (Symbol::Web, true),
        (Symbol::Rib, ribs),
        (
            Symbol::Frame,
            c.fuselage.as_ref().is_some_and(|f| !f.frames.is_empty()),
        ),
        (Symbol::Mac, true),
        (Symbol::Cg, !project.mass_cases.is_empty()),
        (Symbol::CgRange, project.cg_limits.is_some()),
        (Symbol::NeutralPoint, neutral_point),
        (
            Symbol::Pressure,
            c.horizontal_tail.is_some() || c.vertical_tail.is_some(),
        ),
        (Symbol::Reference, !project.reference_points.is_empty()),
    ]
    .into_iter()
    .filter(|s| s.1)
    .map(|s| s.0)
    .collect()
}

fn text(symbol: Symbol) -> &'static str {
    match symbol {
        Symbol::Hinge => tr("Scharnier"),
        Symbol::Track => tr("Schiene"),
        Symbol::Actuator => tr("Ruderantrieb"),
        Symbol::FowlerExtended => tr("Fowler-Klappe ausgefahren"),
        Symbol::Web => tr("Steg"),
        Symbol::Rib => tr("Rippe"),
        Symbol::Frame => tr("Spant"),
        Symbol::Mac => tr("mittlere Flügeltiefe (MAC)"),
        Symbol::Cg => tr("Schwerpunkt SP (Massenfälle)"),
        Symbol::CgRange => tr("Schwerpunktbereich"),
        Symbol::NeutralPoint => tr("Neutralpunkt des Flugzeugs N₀"),
        Symbol::Pressure => tr("Luftkraft der Leitwerke (N_H, D_S)"),
        Symbol::Reference => tr("Bezugspunkt"),
    }
}

/// The legend in the lower right corner of the drawing `area` (below the
/// front view, where the three-view is empty).
pub fn legend(
    ui: &egui::Ui,
    area: Rect,
    project: &Project,
    neutral_point: bool,
    colors: &LegendColors,
) {
    let dark = ui.visuals().dark_mode;
    let painter = ui.painter_at(area);
    let ink = ui.visuals().text_color();
    let rows: Vec<_> = symbols(project, neutral_point)
        .into_iter()
        .map(|s| {
            let font = egui::FontId::proportional(LABEL_SIZE);
            (s, painter.layout_no_wrap(text(s).to_string(), font, ink))
        })
        .collect();
    let width = rows.iter().map(|r| r.1.size().x).fold(0.0, f32::max);
    let size = Vec2::new(
        width + SYMBOL_WIDTH_PX + 2.0 * MARGIN_PX,
        rows.len() as f32 * ROW_HEIGHT_PX + 2.0 * MARGIN_PX,
    );
    let frame = Rect::from_min_size(area.max - size - Vec2::splat(MARGIN_PX), size);
    painter.rect(
        frame,
        2.0,
        ui.visuals().extreme_bg_color,
        Stroke::new(1.0, ui.visuals().weak_text_color()),
        egui::StrokeKind::Inside,
    );
    for (i, (symbol, galley)) in rows.into_iter().enumerate() {
        let y = frame.min.y + MARGIN_PX + (i as f32 + 0.5) * ROW_HEIGHT_PX;
        let at = Pos2::new(frame.min.x + MARGIN_PX + 0.4 * SYMBOL_WIDTH_PX, y);
        draw_symbol(&painter, symbol, at, colors, ink, dark);
        let x = frame.min.x + MARGIN_PX + SYMBOL_WIDTH_PX;
        painter.galley(Pos2::new(x, y - 0.5 * galley.size().y), galley, ink);
    }
}

fn draw_symbol(
    painter: &egui::Painter,
    symbol: Symbol,
    at: Pos2,
    colors: &LegendColors,
    ink: Color32,
    dark: bool,
) {
    let bar = |half: f32, stroke: Stroke| {
        painter.line_segment(
            [at - Vec2::new(half, 0.0), at + Vec2::new(half, 0.0)],
            stroke,
        );
    };
    let half = 0.35 * SYMBOL_WIDTH_PX;
    match symbol {
        Symbol::Hinge => {
            let r = HINGE_RADIUS_PX;
            let ring = [(0.0, -r), (r, 0.0), (0.0, r), (-r, 0.0)];
            painter.add(egui::Shape::convex_polygon(
                ring.iter().map(|&(x, y)| at + Vec2::new(x, y)).collect(),
                colors.surface,
                Stroke::NONE,
            ));
        }
        Symbol::Track => {
            bar(TRACK_HALF_LENGTH_PX, Stroke::new(2.0, colors.surface));
            for x in [-TRACK_HALF_LENGTH_PX, TRACK_HALF_LENGTH_PX] {
                painter.circle_filled(
                    at + Vec2::new(x, 0.0),
                    TRACK_ROLLER_RADIUS_PX,
                    colors.surface,
                );
            }
        }
        Symbol::Actuator => {
            painter.rect_stroke(
                Rect::from_center_size(
                    at,
                    Vec2::splat(std::f32::consts::SQRT_2 * ACTUATOR_RADIUS_PX),
                ),
                0.0,
                Stroke::new(1.0, colors.surface),
                egui::StrokeKind::Middle,
            );
        }
        Symbol::FowlerExtended => {
            painter.extend(egui::Shape::dashed_line(
                &[at - Vec2::new(half, 0.0), at + Vec2::new(half, 0.0)],
                Stroke::new(1.0, colors.surface),
                FOWLER_DASH_PX,
                FOWLER_GAP_PX,
            ));
        }
        Symbol::Web => {
            painter.extend(egui::Shape::dashed_line(
                &[at - Vec2::new(half, 0.0), at + Vec2::new(half, 0.0)],
                Stroke::new(1.2, colors.surface),
                4.0,
                2.5,
            ));
        }
        Symbol::Rib => bar(half, Stroke::new(1.0, colors.surface)),
        Symbol::Frame => bar(half, Stroke::new(1.6, frame_color(dark))),
        Symbol::Mac => bar(half, Stroke::new(2.2, colors.mac)),
        Symbol::Cg => {
            let r = 5.0;
            painter.circle_stroke(at, r, Stroke::new(1.2, ink));
            for (x, y) in [(1.0, -1.0), (-1.0, 1.0)] {
                // filled quadrant
                let mut sector = vec![at];
                sector.extend((0..=6).map(|k| {
                    let (s, c) = (std::f32::consts::FRAC_PI_2 * k as f32 / 6.0).sin_cos();
                    at + Vec2::new(x * r * c, y * r * s)
                }));
                painter.add(egui::Shape::convex_polygon(sector, ink, Stroke::NONE));
            }
        }
        Symbol::CgRange => {
            let stroke = Stroke::new(1.5, colors.cg_range);
            bar(half, stroke);
            for x in [-half, half] {
                let end = at + Vec2::new(x, 0.0);
                painter.line_segment(
                    [end - Vec2::new(0.0, 3.5), end + Vec2::new(0.0, 3.5)],
                    stroke,
                );
            }
        }
        Symbol::NeutralPoint | Symbol::Reference => {
            let (color, angles): (_, &[f32]) = match symbol {
                Symbol::Reference => (colors.reference, &[45.0, 135.0]),
                _ => (colors.neutral_point, &[30.0, 90.0, 150.0]),
            };
            for angle in angles {
                let (s, c) = angle.to_radians().sin_cos();
                let v = 5.0 * Vec2::new(c, s);
                painter.line_segment([at - v, at + v], Stroke::new(1.0, color));
            }
        }
        Symbol::Pressure => {
            painter.circle_filled(at, 4.0, colors.surface);
        }
    }
}
