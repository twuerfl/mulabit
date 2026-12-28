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
/// Rows a label is moved up or down at most to find a free place; without
/// one it is left out (its text is in the tooltip of the marker).
const MAX_LABEL_ROWS: i32 = 8;
/// Half size of the square a marker keeps free of the other labels [px].
const MARKER_HALF_SIZE_PX: f32 = 5.0;
/// Markers with the same text closer than this share one label [px].
const SAME_LABEL_DISTANCE_PX: f32 = 40.0;
/// Gap between two neighbouring labels of the x grid [px].
const GRID_LABEL_GAP_PX: f32 = 6.0;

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

/// A label to place: its marker on the screen, the text size and the corner
/// of the text that touches the marker.
struct LabelRequest {
    at: Pos2,
    size: Vec2,
    anchor: egui::Align2,
}

/// Where a label stands: the point its `anchor` corner touches.
#[derive(Clone, Copy, Debug)]
struct PlacedLabel {
    pos: Pos2,
    anchor: egui::Align2,
    rect: Rect,
}

/// Places of the labels, none over another one, over a text in `taken` or
/// over the marker of another label. Each tries its natural side, the other
/// side of the marker, then the rows further away, to which a vertical
/// leader line goes; one that crosses a text only without another place.
/// None: no free place.
fn place_labels(requests: &[LabelRequest], taken: &mut Vec<Rect>) -> Vec<Option<PlacedLabel>> {
    let markers: Vec<Rect> = requests
        .iter()
        .map(|r| Rect::from_center_size(r.at, Vec2::splat(2.0 * MARKER_HALF_SIZE_PX)))
        .collect();
    let mut placed = Vec::with_capacity(requests.len());
    for (index, request) in requests.iter().enumerate() {
        let outward = if request.anchor.y() == egui::Align::Max {
            -1
        } else {
            1
        };
        let mirrored = egui::Align2([request.anchor.x().flipped(), request.anchor.y()]);
        let candidates: Vec<PlacedLabel> = (0..=MAX_LABEL_ROWS)
            .flat_map(|k| [outward * k, -outward * k])
            .flat_map(|row| [(row, request.anchor), (row, mirrored)])
            .map(|(row, anchor)| {
                let pos = request.at + Vec2::new(0.0, row as f32 * ROW_HEIGHT_PX);
                let rect = anchor.anchor_size(pos, request.size);
                PlacedLabel { pos, anchor, rect }
            })
            .filter(|label| {
                let mut others = markers.iter().enumerate().filter(|(k, _)| *k != index);
                !others.any(|(_, m)| m.intersects(label.rect))
                    && !taken.iter().any(|t| t.intersects(label.rect))
            })
            .collect();
        let clear_leader = |label: &&PlacedLabel| {
            let leader = Rect::from_two_pos(request.at, label.pos);
            !taken.iter().any(|t| t.intersects(leader))
        };
        let found = candidates
            .iter()
            .find(clear_leader)
            .or(candidates.first())
            .copied();
        taken.extend(found.map(|label| label.rect));
        placed.push(found);
    }
    placed
}

/// Index of the marker whose label also stands for marker `index`: the first
/// one with the same text close by.
fn label_owner(labels: &[(Pos2, &str)], index: usize) -> usize {
    let (at, text) = labels[index];
    labels[..index]
        .iter()
        .position(|(p, t)| *t == text && p.distance(at) < SAME_LABEL_DISTANCE_PX)
        .unwrap_or(index)
}

/// Size of a text in the proportional font of `size` points on the screen.
pub fn text_size(plot_ui: &PlotUi, text: &str, size: f32) -> Vec2 {
    plot_ui.ctx().fonts_mut(|f| {
        let font = egui::FontId::proportional(size);
        f.layout_no_wrap(text.to_string(), font, Color32::BLACK)
            .size()
    })
}

/// Draw the markers with labels that cover nothing ([`place_labels`]), one
/// moved away gets a thin line to its marker. `titles`: lower left corner and
/// text of the view titles; `keep_free`: corners of areas without labels.
/// Returns the areas taken on the screen.
pub fn draw_markers(
    plot_ui: &mut PlotUi,
    markers: &[Marker],
    titles: &[([f64; 2], &str)],
    keep_free: &[[[f64; 2]; 2]],
) -> Vec<Rect> {
    let transform = *plot_ui.transform();
    let screen = |p: [f64; 2]| transform.position_from_point(&PlotPoint::new(p[0], p[1]));
    let mut taken: Vec<Rect> = titles
        .iter()
        .map(|(point, text)| {
            let size = text_size(plot_ui, text, TITLE_SIZE);
            egui::Align2::LEFT_BOTTOM.anchor_size(screen(*point), size)
        })
        .collect();
    let areas = keep_free.iter();
    taken.extend(areas.map(|[a, b]| Rect::from_two_pos(screen(*a), screen(*b))));
    for marker in markers {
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
    }
    let labels: Vec<(Pos2, &str)> = markers
        .iter()
        .map(|m| (screen(m.point), m.label.as_str()))
        .collect();
    let labelled: Vec<&Marker> = (0..markers.len())
        .filter(|&k| label_owner(&labels, k) == k)
        .map(|k| &markers[k])
        .collect();
    // blanks on both sides: the distance to the marker, more to the large
    // centre-of-gravity sign
    let padded = |marker: &Marker| match marker.shape {
        MarkerShape::Plus => format!("   {}   ", marker.label),
        _ => format!("  {}  ", marker.label),
    };
    let requests: Vec<LabelRequest> = labelled
        .iter()
        .map(|marker| LabelRequest {
            at: screen(marker.point),
            size: text_size(plot_ui, &padded(marker), LABEL_SIZE),
            anchor: marker.anchor,
        })
        .collect();
    for (marker, label) in labelled.iter().zip(place_labels(&requests, &mut taken)) {
        let Some(label) = label else { continue };
        let target = transform.value_from_position(label.pos);
        if label.pos != screen(marker.point) {
            let leader = vec![marker.point, [target.x, target.y]];
            plot_ui.line(
                Line::new("", PlotPoints::new(leader))
                    .color(marker.color.gamma_multiply(0.6))
                    .width(0.8),
            );
        }
        let text = RichText::new(padded(marker)).size(LABEL_SIZE);
        plot_ui.text(Text::new("", target, text.color(marker.color)).anchor(label.anchor));
    }
    taken
}

/// Labels of the x grid below the top view, at the height `y` of the plot;
/// one that would cover another text is left out.
pub fn draw_grid_labels(plot_ui: &mut PlotUi, xs: &[f64], y: f64, taken: &mut Vec<Rect>) {
    for &x in xs {
        let text = format!("x = {x:.0} m");
        let point = PlotPoint::new(x, y);
        let at = plot_ui.transform().position_from_point(&point);
        let size = text_size(plot_ui, &text, LABEL_SIZE);
        let rect = egui::Align2::CENTER_TOP.anchor_size(at, size);
        if taken
            .iter()
            .any(|t| t.intersects(rect.expand2(Vec2::new(GRID_LABEL_GAP_PX, 0.0))))
        {
            continue;
        }
        taken.push(rect);
        plot_ui.text(
            Text::new("", point, RichText::new(text).size(LABEL_SIZE).weak())
                .anchor(egui::Align2::CENTER_TOP),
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

#[cfg(test)]
mod tests {
    use super::*;
    use egui::Align2;

    fn request(x: f32, y: f32, width: f32, anchor: Align2) -> LabelRequest {
        LabelRequest {
            at: Pos2::new(x, y),
            size: Vec2::new(width, 14.0),
            anchor,
        }
    }

    /// Places of the requests, checked to cover no other label, no foreign
    /// marker and not the title.
    fn checked(requests: &[LabelRequest], title: Rect) -> Vec<PlacedLabel> {
        let placed = place_labels(requests, &mut vec![title]);
        let placed: Vec<PlacedLabel> = placed.into_iter().map(|p| p.expect("a place")).collect();
        for (k, label) in placed.iter().enumerate() {
            assert!(!label.rect.intersects(title), "{label:?}");
            for other in &placed[k + 1..] {
                assert!(!label.rect.intersects(other.rect), "{label:?} {other:?}");
            }
            for (n, request) in requests.iter().enumerate().filter(|(n, _)| *n != k) {
                assert!(!label.rect.contains(request.at), "{k} on marker {n}");
            }
        }
        placed
    }

    /// Reference points and centres of gravity a few pixels apart, as in a
    /// long aircraft: nothing is covered. With few of them no leader line
    /// runs through a text placed before either.
    #[test]
    fn crowded_labels_do_not_overlap() {
        let title = Rect::from_min_size(Pos2::new(90.0, 60.0), Vec2::new(120.0, 16.0));
        let gravity = |k: usize| request(100.0 + 9.0 * k as f32, 100.0, 80.0, Align2::RIGHT_BOTTOM);
        let reference = |k: usize| request(140.0 + 7.0 * k as f32, 104.0, 90.0, Align2::LEFT_TOP);
        let many: Vec<LabelRequest> = (0..5).map(gravity).chain((0..4).map(reference)).collect();
        checked(&many, title);
        let few: Vec<LabelRequest> = (0..2).map(gravity).chain((0..1).map(reference)).collect();
        let placed = checked(&few, title);
        for (k, (request, label)) in few.iter().zip(&placed).enumerate() {
            let leader = Rect::from_two_pos(request.at, label.pos);
            for before in &placed[..k] {
                assert!(!before.rect.intersects(leader), "{before:?} {label:?}");
            }
        }
    }

    /// Alone a label stands at its marker; without any free place it is left
    /// out instead of covering something.
    #[test]
    fn natural_place_or_none() {
        let requests = [request(100.0, 100.0, 50.0, Align2::LEFT_TOP)];
        let placed = place_labels(&requests, &mut Vec::new());
        let label = placed[0].unwrap();
        assert_eq!(label.pos, requests[0].at);
        assert_eq!(label.anchor, Align2::LEFT_TOP);
        let everything = Rect::from_center_size(requests[0].at, Vec2::splat(1000.0));
        assert!(place_labels(&requests, &mut vec![everything])[0].is_none());
    }

    /// Two engines beside each other share a label, other texts and points
    /// far away keep theirs.
    #[test]
    fn equal_labels_are_merged() {
        let at = |x: f32| Pos2::new(x, 50.0);
        let labels = [
            (at(10.0), "A"),
            (at(12.0), "A"),
            (at(12.0), "B"),
            (at(200.0), "A"),
        ];
        let owners: Vec<usize> = (0..labels.len()).map(|k| label_owner(&labels, k)).collect();
        assert_eq!(owners, [0, 0, 2, 3]);
    }
}
