//! Shared building blocks of the drawing areas: hit testing (hover/click)
//! on lines and areas in screen pixels, tooltip, selection, filled
//! bands/strips as a triangle mesh (egui_plot only fills convex polygons).

use crate::i18n::tr;
use crate::trf;
use egui::{Color32, Pos2};
use egui_plot::{PlotPoint, PlotResponse, PlotTransform};

/// Pick tolerance around lines [px].
const PICK_TOLERANCE_PX: f32 = 6.0;

/// Maximum tooltip width [px].
const TOOLTIP_MAX_WIDTH_PX: f32 = 420.0;

/// A clickable element in plot coordinates.
#[derive(Clone, Debug)]
pub struct Hit<K> {
    pub key: K,
    /// polyline (outline if `area`)
    pub points: Vec<[f64; 2]>,
    /// true: area (also hit in its interior)
    pub area: bool,
    /// tooltip text
    pub tooltip: String,
    /// 0-based card line (double click -> raw text)
    pub line: Option<usize>,
}

impl<K> Hit<K> {
    pub fn line(key: K, points: Vec<[f64; 2]>, tooltip: String, line: Option<usize>) -> Self {
        Hit {
            key,
            points,
            area: false,
            tooltip,
            line,
        }
    }
    pub fn area(key: K, points: Vec<[f64; 2]>, tooltip: String, line: Option<usize>) -> Self {
        Hit {
            key,
            points,
            area: true,
            tooltip,
            line,
        }
    }
}

/// Distance of `point` from the segment a-b [px]: projection parameter
/// t = ((p - a)·(b - a)) / |b - a|², clamped to [0, 1].
fn distance_to_segment(point: Pos2, a: Pos2, b: Pos2) -> f32 {
    let ab = b - a;
    let length_sq = ab.length_sq();
    let t = if length_sq == 0.0 {
        0.0
    } else {
        ((point - a).dot(ab) / length_sq).clamp(0.0, 1.0)
    };
    (a + ab * t - point).length()
}

/// Point in polygon (even-odd rule).
pub fn point_in_polygon(point: [f64; 2], polygon: &[[f64; 2]]) -> bool {
    let mut inside = false;
    let n = polygon.len();
    for i in 0..n {
        let (a, b) = (polygon[i], polygon[(i + n - 1) % n]);
        if (a[1] > point[1]) != (b[1] > point[1])
            && point[0] < (b[0] - a[0]) * (point[1] - a[1]) / (b[1] - a[1]) + a[0]
        {
            inside = !inside;
        }
    }
    inside
}

/// Absolute polygon area (shoelace formula).
fn polygon_area_abs(polygon: &[[f64; 2]]) -> f64 {
    let n = polygon.len();
    (0..n)
        .map(|i| {
            let (a, b) = (polygon[i], polygon[(i + 1) % n]);
            a[0] * b[1] - b[0] * a[1]
        })
        .sum::<f64>()
        .abs()
        * 0.5
}

/// Best element under `pos` (lines within `tolerance_px` before areas;
/// among areas the smallest one containing the point).
pub fn pick<K>(
    hits: &[Hit<K>],
    transform: &PlotTransform,
    pos: Pos2,
    tolerance_px: f32,
) -> Option<usize> {
    let mut best: Option<(usize, f32)> = None;
    for (i, hit) in hits.iter().enumerate() {
        let screen_points: Vec<Pos2> = hit
            .points
            .iter()
            .map(|p| transform.position_from_point(&PlotPoint::new(p[0], p[1])))
            .collect();
        let distance = match screen_points.len() {
            0 => f32::INFINITY,
            1 => (screen_points[0] - pos).length(),
            _ => {
                let mut distance = screen_points
                    .windows(2)
                    .map(|w| distance_to_segment(pos, w[0], w[1]))
                    .fold(f32::INFINITY, f32::min);
                if hit.area {
                    distance = distance.min(distance_to_segment(
                        pos,
                        screen_points[screen_points.len() - 1],
                        screen_points[0],
                    ));
                }
                distance
            }
        };
        if distance <= tolerance_px
            && best.is_none_or(|(_, best_distance)| distance < best_distance)
        {
            best = Some((i, distance));
        }
    }
    if best.is_some() {
        return best.map(|b| b.0);
    }
    let value = transform.value_from_position(pos);
    hits.iter()
        .enumerate()
        .filter(|(_, hit)| {
            hit.area && hit.points.len() >= 3 && point_in_polygon([value.x, value.y], &hit.points)
        })
        .min_by(|a, b| polygon_area_abs(&a.1.points).total_cmp(&polygon_area_abs(&b.1.points)))
        .map(|(i, _)| i)
}

/// Result of the interaction.
pub struct Interaction<K> {
    pub hovered: Option<K>,
    pub clicked: Option<K>,
    /// double click on an element with a card line: that line (0-based)
    pub jump_line: Option<usize>,
}

/// Hover tooltip + click selection on a plot. `extra` supplies additional
/// tooltip content (e.g. the layer stack) for the element under the pointer.
pub fn interact<K: Clone, R>(
    hits: &[Hit<K>],
    response: &PlotResponse<R>,
    extra: impl FnOnce(&mut egui::Ui, &K),
) -> Interaction<K> {
    let mut out = Interaction {
        hovered: None,
        clicked: None,
        jump_line: None,
    };
    let Some(pos) = response.response.hover_pos() else {
        return out;
    };
    let index = pick(hits, &response.transform, pos, PICK_TOLERANCE_PX);
    if let Some(i) = index {
        let hit = &hits[i];
        out.hovered = Some(hit.key.clone());
        let line = hit.line;
        let tooltip = hit.tooltip.clone();
        let key = hit.key.clone();
        response.response.clone().on_hover_ui_at_pointer(|ui| {
            ui.set_max_width(TOOLTIP_MAX_WIDTH_PX);
            ui.label(tooltip);
            extra(ui, &key);
            if let Some(line) = line {
                ui.weak(trf!(
                    "Klick: auswählen · Doppelklick: Zeile {} im Rohtext",
                    "Click: select · double-click: line {} in the raw text",
                    line + 1
                ));
            } else {
                ui.weak(tr("Klick: auswählen"));
            }
        });
        if response.response.clicked() {
            out.clicked = Some(hit.key.clone());
        }
        if response.response.double_clicked() {
            out.jump_line = line;
        }
    }
    out
}

/// Filled strip between two polylines of equal length (plot coordinates)
/// as a triangle mesh on the plot painter.
pub fn fill_strip(
    painter: &egui::Painter,
    transform: &PlotTransform,
    a: &[[f64; 2]],
    b: &[[f64; 2]],
    color: Color32,
) {
    let n = a.len().min(b.len());
    if n < 2 {
        return;
    }
    let mut mesh = egui::Mesh::default();
    for i in 0..n {
        mesh.colored_vertex(
            transform.position_from_point(&PlotPoint::new(a[i][0], a[i][1])),
            color,
        );
        mesh.colored_vertex(
            transform.position_from_point(&PlotPoint::new(b[i][0], b[i][1])),
            color,
        );
    }
    for i in 0..(n as u32 - 1) {
        let k = 2 * i;
        mesh.add_triangle(k, k + 1, k + 2);
        mesh.add_triangle(k + 1, k + 3, k + 2);
    }
    painter.add(egui::Shape::mesh(mesh));
}

/// Like [`fill_strip`], but with one color per point (gradient).
pub fn fill_strip_graded(
    painter: &egui::Painter,
    transform: &PlotTransform,
    a: &[[f64; 2]],
    b: &[[f64; 2]],
    colors: &[Color32],
) {
    let n = a.len().min(b.len()).min(colors.len());
    if n < 2 {
        return;
    }
    let mut mesh = egui::Mesh::default();
    for i in 0..n {
        mesh.colored_vertex(
            transform.position_from_point(&PlotPoint::new(a[i][0], a[i][1])),
            colors[i],
        );
        mesh.colored_vertex(
            transform.position_from_point(&PlotPoint::new(b[i][0], b[i][1])),
            colors[i],
        );
    }
    for i in 0..(n as u32 - 1) {
        let k = 2 * i;
        mesh.add_triangle(k, k + 1, k + 2);
        mesh.add_triangle(k + 1, k + 3, k + 2);
    }
    painter.add(egui::Shape::mesh(mesh));
}

/// Polyline in plot coordinates onto the painter.
pub fn polyline(
    painter: &egui::Painter,
    transform: &PlotTransform,
    points: &[[f64; 2]],
    stroke: egui::Stroke,
) {
    let screen_points: Vec<Pos2> = points
        .iter()
        .map(|q| transform.position_from_point(&PlotPoint::new(q[0], q[1])))
        .collect();
    painter.add(egui::Shape::line(screen_points, stroke));
}

/// Painter clipped to the plot area.
pub fn plot_painter<R>(ui: &egui::Ui, response: &PlotResponse<R>) -> egui::Painter {
    ui.painter_at(*response.transform.frame())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn point_in_polygon_and_area() {
        let square = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
        assert!(point_in_polygon([0.5, 0.5], &square));
        assert!(!point_in_polygon([1.5, 0.5], &square));
        assert_eq!(polygon_area_abs(&square), 1.0);
    }

    /// Screen geometry is f32: a distance of order 1 is exact up to a few
    /// f32 ulp (1.2e-7 each) [px].
    const F32_ROUNDING: f32 = 1e-6;

    #[test]
    fn segment_distance() {
        let distance = distance_to_segment(
            Pos2::new(0.5, 1.0),
            Pos2::new(0.0, 0.0),
            Pos2::new(1.0, 0.0),
        );
        assert!((distance - 1.0).abs() < F32_ROUNDING);
        let distance = distance_to_segment(
            Pos2::new(2.0, 0.0),
            Pos2::new(0.0, 0.0),
            Pos2::new(1.0, 0.0),
        );
        assert!((distance - 1.0).abs() < F32_ROUNDING);
    }
}
