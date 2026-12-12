//! Painter-based drawing of the stick model (page *Eigenformen*,
//! docs/MODES.md "GUI"): orthographic views (top, side, front) and a
//! rotatable 3D view of the model (beams coloured by a section quantity,
//! nodes, point masses, rigid links, mass-centre line) or of the deflected
//! mode shape; picking of nodes, beams and point masses with a tooltip.
//! Plain painter shapes, so the headless screenshot rasterizer renders it.

use crate::i18n::tr;
use crate::trf;
use egui::{Align2, Color32, FontId, Pos2, Rect, Sense, Shape, Stroke};
use mulabit_core::project::modes::{
    ModeOut, ModesReport, SectionSource, SectionSourceKind, StickComponent, StickSectionOut,
};
use mulabit_core::project::HorizontalSurfaceRole;

/// Pick tolerance around nodes and beams [px].
const PICK_TOLERANCE_PX: f32 = 6.0;
/// Margin around the fitted model in a view [px].
const VIEW_MARGIN_PX: f32 = 18.0;
/// Radius of a point-mass circle per square root of its mass [px/√kg]:
/// the circle area is proportional to the mass (255 kg engine: 32 px).
/// Display choice.
const MASS_RADIUS_PX_PER_SQRT_KG: f32 = 2.0;
/// Smallest drawn point-mass radius [px] (below it the area is no longer
/// proportional; small control-surface pieces stay visible).
const MASS_MIN_RADIUS_PX: f32 = 2.5;
/// Width of the coloured beams in the model view [px].
const BEAM_WIDTH_PX: f32 = 3.5;
/// Sub-segments per beam for the colour gradient between its end sections.
const BEAM_COLOR_SEGMENTS: usize = 4;
/// Dash and gap length of the rigid links [px].
const DASH_PX: f32 = 5.0;
const GAP_PX: f32 = 3.0;
/// Dot spacing of the hinge lines [px] and radius of the hinge ring /
/// half side of the actuator square [px]: drawing sizes, chosen to stay
/// apart from the dashed rigid links and the point-mass circles.
const DOT_SPACING_PX: f32 = 4.0;
const HINGE_RADIUS_PX: f32 = 3.5;
/// Half diagonal of the wing-fitting marker (filled diamond) [px].
const FITTING_RADIUS_PX: f32 = 6.0;
/// Rotation of the 3D view per dragged pixel [deg/px].
const ROTATE_DEG_PER_PX: f64 = 0.4;
/// Zoom factor per scrolled pixel [1/px] (exponential).
const ZOOM_PER_SCROLL_PX: f64 = 0.002;
/// Zoom range of the views [-].
const ZOOM_RANGE: (f64, f64) = (0.3, 8.0);
/// Default azimuth of the 3D view [deg]: eye ahead of the nose and to
/// port (front-left view).
pub const DEFAULT_AZIMUTH_DEG: f64 = 225.0;
/// Default elevation of the 3D view [deg]: the isometric angle
/// atan(1/√2) = 35.26°, the three axes equally foreshortened at azimuth
/// 45° + k·90°.
pub const DEFAULT_ELEVATION_DEG: f64 = 35.264;
/// Length of the axis triad of the 3D view [px].
const TRIAD_PX: f32 = 28.0;
/// Vertical shifts tried for a point-mass label that would overlap an
/// earlier one [text lines].
const LABEL_SHIFTS_LINES: [f32; 5] = [0.0, -1.0, 1.0, -2.0, 2.0];
/// Position tolerance for "on the plane of symmetry" (labels of the
/// right half only) [m].
const PLANE_TOLERANCE_M: f64 = 1e-6;

/// Lightest and darkest step of the sequential (single-hue blue) colour
/// scale of the section quantities, light theme (sRGB 0..255); the dark
/// theme runs the other way (dark → light), so that large values stand
/// out on both backgrounds.
const SCALE_LIGHT_LOW: [f64; 3] = [158.0, 202.0, 225.0];
const SCALE_LIGHT_HIGH: [f64; 3] = [8.0, 48.0, 107.0];
const SCALE_DARK_LOW: [f64; 3] = [33.0, 77.0, 128.0];
const SCALE_DARK_HIGH: [f64; 3] = [198.0, 219.0, 239.0];

/// Section quantity that colours the beams.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Quantity {
    EiVertical,
    EiInPlane,
    Gj,
    Ea,
    MassPerLength,
}

impl Quantity {
    pub const ALL: [Quantity; 5] = [
        Quantity::EiVertical,
        Quantity::EiInPlane,
        Quantity::Gj,
        Quantity::Ea,
        Quantity::MassPerLength,
    ];

    /// Label in the GUI language.
    pub fn label(self) -> &'static str {
        match self {
            Quantity::EiVertical => tr("EI Schlag / vertikal"),
            Quantity::EiInPlane => tr("EI Schwenk / seitlich"),
            Quantity::Gj => tr("GJ Torsion"),
            Quantity::Ea => tr("EA längs"),
            Quantity::MassPerLength => tr("Masse pro Länge m'"),
        }
    }

    /// Short symbol.
    pub fn symbol(self) -> &'static str {
        match self {
            Quantity::EiVertical => "EI₁",
            Quantity::EiInPlane => "EI₂",
            Quantity::Gj => "GJ",
            Quantity::Ea => "EA",
            Quantity::MassPerLength => "m'",
        }
    }

    /// SI unit of [`Quantity::value`].
    pub fn unit(self) -> &'static str {
        match self {
            Quantity::EiVertical | Quantity::EiInPlane | Quantity::Gj => "N·m²",
            Quantity::Ea => "N",
            Quantity::MassPerLength => "kg/m",
        }
    }

    /// Value of a section [SI unit of [`Quantity::unit`]].
    pub fn value(self, section: &StickSectionOut) -> f64 {
        match self {
            Quantity::EiVertical => section.ei_vertical_bending_n_m2,
            Quantity::EiInPlane => section.ei_in_plane_bending_n_m2,
            Quantity::Gj => section.gj_n_m2,
            Quantity::Ea => section.ea_n,
            Quantity::MassPerLength => section.mass_kg_per_m,
        }
    }
}

/// What the view shows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Display {
    /// The model: section quantity, masses, links, mass-centre line.
    Model,
    /// The deflected shape of the selected mode.
    Shape,
}

/// A picked element of the model.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Picked {
    Node(usize),
    Beam(usize),
    Mass(usize),
}

/// Orthographic camera: screen axes in global coordinates.
#[derive(Clone, Copy, Debug)]
pub struct Camera {
    right: [f64; 3],
    up: [f64; 3],
    /// Fit the bounding sphere (rotatable view: the scale does not change
    /// while rotating) instead of the projected bounding box.
    fit_sphere: bool,
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn normalize(a: [f64; 3]) -> [f64; 3] {
    let n = dot(a, a).sqrt();
    if n > 0.0 {
        a.map(|v| v / n)
    } else {
        a
    }
}

impl Camera {
    /// Top view: x to the right, y up.
    pub const TOP: Camera = Camera {
        right: [1.0, 0.0, 0.0],
        up: [0.0, 1.0, 0.0],
        fit_sphere: false,
    };
    /// Side view: x to the right, z up.
    pub const SIDE: Camera = Camera {
        right: [1.0, 0.0, 0.0],
        up: [0.0, 0.0, 1.0],
        fit_sphere: false,
    };
    /// Front view: y to the left, z up.
    pub const FRONT: Camera = Camera {
        right: [0.0, -1.0, 0.0],
        up: [0.0, 0.0, 1.0],
        fit_sphere: false,
    };

    /// Rotatable view: eye direction from azimuth (from +x towards +y) and
    /// elevation (above the x-y plane); z stays up on the screen.
    pub fn orbit(azimuth_deg: f64, elevation_deg: f64) -> Camera {
        let (az, el) = (azimuth_deg.to_radians(), elevation_deg.to_radians());
        let eye = [el.cos() * az.cos(), el.cos() * az.sin(), el.sin()];
        let forward = eye.map(|v| -v);
        let right = normalize(cross(forward, [0.0, 0.0, 1.0]));
        let up = cross(right, forward);
        Camera {
            right,
            up,
            fit_sphere: true,
        }
    }

    fn project(&self, p: [f64; 3]) -> [f64; 2] {
        [dot(p, self.right), dot(p, self.up)]
    }
}

/// Screen mapping of a view: projected point → pixel.
struct Frame {
    rect: Rect,
    centre: [f64; 2],
    scale_px_per_m: f64,
}

impl Frame {
    fn to_screen(&self, q: [f64; 2]) -> Pos2 {
        let c = self.rect.center();
        Pos2::new(
            c.x + ((q[0] - self.centre[0]) * self.scale_px_per_m) as f32,
            c.y - ((q[1] - self.centre[1]) * self.scale_px_per_m) as f32,
        )
    }
}

/// Everything a view draws.
pub struct Scene<'a> {
    pub report: &'a ModesReport,
    pub mode: Option<&'a ModeOut>,
    /// Drawn displacement per unit shape displacement [-] (amplitude ×
    /// model size × animation phase).
    pub factor: f64,
    pub display: Display,
    pub quantity: Quantity,
    pub labels: bool,
    pub picked: Option<Picked>,
}

/// Log10 range of a quantity over all beam ends with a positive value;
/// None if there is none (degenerate).
pub fn quantity_range(report: &ModesReport, quantity: Quantity) -> Option<(f64, f64)> {
    let mut range: Option<(f64, f64)> = None;
    for beam in &report.beam_sections {
        for s in &beam.sections {
            let v = quantity.value(s);
            if v.is_finite() && v > 0.0 {
                let l = v.log10();
                range = Some(range.map_or((l, l), |(lo, hi)| (lo.min(l), hi.max(l))));
            }
        }
    }
    range
}

/// Colour of the sequential scale at t in 0..1.
pub fn scale_color(t: f64, dark: bool) -> Color32 {
    let t = t.clamp(0.0, 1.0);
    let (low, high) = if dark {
        (SCALE_DARK_LOW, SCALE_DARK_HIGH)
    } else {
        (SCALE_LIGHT_LOW, SCALE_LIGHT_HIGH)
    };
    let c: [f64; 3] = std::array::from_fn(|k| low[k] + (high[k] - low[k]) * t);
    Color32::from_rgb(c[0] as u8, c[1] as u8, c[2] as u8)
}

/// Colour of a value on the log scale `range`; grey without a value.
fn value_color(value: f64, range: Option<(f64, f64)>, dark: bool) -> Color32 {
    match range {
        Some((lo, hi)) if value.is_finite() && value > 0.0 => {
            let t = if hi > lo {
                (value.log10() - lo) / (hi - lo)
            } else {
                1.0
            };
            scale_color(t, dark)
        }
        _ => Color32::GRAY,
    }
}

/// Colour of a component (mode shapes).
pub fn component_color(component: StickComponent, dark: bool) -> Color32 {
    match (component, dark) {
        (StickComponent::Wing, false) => Color32::from_rgb(31, 119, 180),
        (StickComponent::Wing, true) => Color32::from_rgb(110, 170, 230),
        (StickComponent::HorizontalTail, false) => Color32::from_rgb(44, 160, 44),
        (StickComponent::HorizontalTail, true) => Color32::from_rgb(120, 210, 120),
        (StickComponent::Fuselage, false) => Color32::from_rgb(214, 39, 40),
        (StickComponent::Fuselage, true) => Color32::from_rgb(240, 120, 110),
        (StickComponent::VerticalTail, false) => Color32::from_rgb(148, 103, 189),
        (StickComponent::VerticalTail, true) => Color32::from_rgb(197, 160, 230),
        (StickComponent::Aileron, false) => Color32::from_rgb(23, 166, 182),
        (StickComponent::Aileron, true) => Color32::from_rgb(110, 215, 225),
        (StickComponent::Flap, false) => Color32::from_rgb(160, 160, 30),
        (StickComponent::Flap, true) => Color32::from_rgb(215, 215, 110),
        (StickComponent::Elevator, false) => Color32::from_rgb(200, 90, 170),
        (StickComponent::Elevator, true) => Color32::from_rgb(235, 150, 210),
        (StickComponent::Rudder, false) => Color32::from_rgb(140, 86, 75),
        (StickComponent::Rudder, true) => Color32::from_rgb(205, 160, 150),
    }
}

/// Colour of the mass-centre line and the point masses.
pub fn mass_color(dark: bool) -> Color32 {
    if dark {
        Color32::from_rgb(240, 150, 60)
    } else {
        Color32::from_rgb(214, 96, 18)
    }
}

/// Colour of the rigid links.
pub fn link_color(dark: bool) -> Color32 {
    if dark {
        Color32::from_gray(170)
    } else {
        Color32::from_gray(90)
    }
}

/// Radius of a point-mass circle [px] (area ∝ mass).
pub fn mass_radius_px(mass_kg: f64) -> f32 {
    (MASS_RADIUS_PX_PER_SQRT_KG * (mass_kg.max(0.0) as f32).sqrt()).max(MASS_MIN_RADIUS_PX)
}

/// Largest motion of a control-surface trailing edge in a mode shape [m]
/// (the shapes are scaled to a largest node translation of 1 m; a surface
/// rotation mode moves the trailing edge far more than its hinge-line
/// nodes). At least 1.
pub fn largest_drawn_motion(report: &ModesReport, mode: &ModeOut) -> f64 {
    let mut largest = 1.0_f64;
    for surface in report.control_surfaces.iter().filter(|s| s.hinged) {
        for (&n, r) in surface.nodes.iter().zip(&surface.trailing_edge_offsets_m) {
            if let Some(u) = mode.shape.get(n) {
                let m = rigid_motion(*u, *r);
                largest = largest.max(dot(m, m).sqrt());
            }
        }
    }
    largest
}

/// Rotation θ × r (small rotations) added to a translation.
fn rigid_motion(u: [f64; 6], r: [f64; 3]) -> [f64; 3] {
    let t = cross([u[3], u[4], u[5]], r);
    [u[0] + t[0], u[1] + t[1], u[2] + t[2]]
}

impl Scene<'_> {
    /// Displacement of a node in the drawn shape [m].
    fn displacement(&self, node: usize) -> [f64; 6] {
        match (self.display, self.mode) {
            (Display::Shape, Some(mode)) => mode.shape[node].map(|v| v * self.factor),
            _ => [0.0; 6],
        }
    }

    fn node_position(&self, node: usize) -> [f64; 3] {
        let p = self.report.nodes[node].position_m;
        let u = self.displacement(node);
        [p[0] + u[0], p[1] + u[1], p[2] + u[2]]
    }

    fn mass_position(&self, index: usize) -> [f64; 3] {
        let m = &self.report.point_masses[index];
        let u = rigid_motion(self.displacement(m.node), m.offset_m);
        std::array::from_fn(|k| m.position_m[k] + u[k])
    }
}

/// Fit of the undeformed model into the rect.
fn fit(report: &ModesReport, camera: &Camera, rect: Rect, zoom: f64) -> Frame {
    let mut points: Vec<[f64; 3]> = report.nodes.iter().map(|n| n.position_m).collect();
    points.extend(report.point_masses.iter().map(|m| m.position_m));
    let lo = (0..3).map(|k| points.iter().map(|p| p[k]).fold(f64::INFINITY, f64::min));
    let hi = (0..3).map(|k| {
        points
            .iter()
            .map(|p| p[k])
            .fold(f64::NEG_INFINITY, f64::max)
    });
    let lo: Vec<f64> = lo.collect();
    let hi: Vec<f64> = hi.collect();
    let width = (rect.width() - 2.0 * VIEW_MARGIN_PX).max(10.0) as f64;
    let height = (rect.height() - 2.0 * VIEW_MARGIN_PX).max(10.0) as f64;
    if points.is_empty() {
        return Frame {
            rect,
            centre: [0.0, 0.0],
            scale_px_per_m: 1.0,
        };
    }
    let mid: [f64; 3] = std::array::from_fn(|k| 0.5 * (lo[k] + hi[k]));
    let (centre, extent) = if camera.fit_sphere {
        let radius = points
            .iter()
            .map(|p| {
                let d: [f64; 3] = std::array::from_fn(|k| p[k] - mid[k]);
                dot(d, d).sqrt()
            })
            .fold(0.0, f64::max)
            .max(0.1);
        (camera.project(mid), [2.0 * radius, 2.0 * radius])
    } else {
        let q: Vec<[f64; 2]> = points.iter().map(|&p| camera.project(p)).collect();
        let (mut a, mut b) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        for p in &q {
            for k in 0..2 {
                a[k] = a[k].min(p[k]);
                b[k] = b[k].max(p[k]);
            }
        }
        (
            [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])],
            [(b[0] - a[0]).max(0.1), (b[1] - a[1]).max(0.1)],
        )
    };
    Frame {
        rect,
        centre,
        scale_px_per_m: (width / extent[0]).min(height / extent[1]) * zoom,
    }
}

/// Rotation of the 3D view for a drag of `px` pixels [deg].
pub fn rotate_deg(px: f32) -> f64 {
    px as f64 * ROTATE_DEG_PER_PX
}

/// Zoom after scrolling `scroll_px` pixels, clamped to the zoom range.
pub fn zoomed(zoom: f64, scroll_px: f32) -> f64 {
    (zoom * (scroll_px as f64 * ZOOM_PER_SCROLL_PX).exp()).clamp(ZOOM_RANGE.0, ZOOM_RANGE.1)
}

/// Distance of `p` from the segment a-b [px].
fn segment_distance(p: Pos2, a: Pos2, b: Pos2) -> f32 {
    let ab = b - a;
    let l2 = ab.length_sq();
    let t = if l2 > 0.0 {
        ((p - a).dot(ab) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (a + ab * t - p).length()
}

/// Result of one view.
pub struct ViewResult {
    pub hovered: Option<Picked>,
    pub clicked: Option<Picked>,
    /// Drag [px] and scroll [px] while the pointer is over the view.
    pub drag: egui::Vec2,
    pub scroll: f32,
    pub double_clicked: bool,
}

/// Draws one view of the scene into a new area of `size` and handles
/// hover/click picking. `title` is drawn in the top-left corner;
/// `triad` draws the global axes (3D view).
pub fn view(
    ui: &mut egui::Ui,
    scene: &Scene,
    camera: &Camera,
    size: egui::Vec2,
    zoom: f64,
    title: &str,
    triad: bool,
) -> ViewResult {
    let (response, painter) = ui.allocate_painter(size, Sense::click_and_drag());
    let rect = response.rect;
    let visuals = ui.visuals();
    let dark = visuals.dark_mode;
    painter.rect_filled(rect, 2.0, visuals.extreme_bg_color);
    painter.rect_stroke(
        rect,
        2.0,
        visuals.widgets.noninteractive.bg_stroke,
        egui::StrokeKind::Inside,
    );
    let report = scene.report;
    let frame = fit(report, camera, rect, zoom.clamp(ZOOM_RANGE.0, ZOOM_RANGE.1));
    let painter = painter.with_clip_rect(rect);
    let screen = |p: [f64; 3]| frame.to_screen(camera.project(p));
    let text_color = visuals.text_color();
    let select = super::select_color(ui);
    let undeformed = if dark {
        Color32::from_gray(85)
    } else {
        Color32::from_gray(190)
    };
    let range = quantity_range(report, scene.quantity);
    let nodes: Vec<Pos2> = (0..report.nodes.len())
        .map(|n| screen(scene.node_position(n)))
        .collect();
    let masses: Vec<Pos2> = (0..report.point_masses.len())
        .map(|m| screen(scene.mass_position(m)))
        .collect();

    match scene.display {
        Display::Model => {
            // mass-centre line (offset from the elastic axis)
            let mass_stroke = Stroke::new(1.2, mass_color(dark));
            for beam in &report.beam_sections {
                let a = screen(beam.sections[0].mass_centre_m);
                let b = screen(beam.sections[1].mass_centre_m);
                painter.line_segment([a, b], mass_stroke);
            }
            // beams coloured by the quantity (gradient between the ends)
            for beam in &report.beam_sections {
                let (pa, pb) = (nodes[beam.nodes[0]], nodes[beam.nodes[1]]);
                let (va, vb) = (
                    scene.quantity.value(&beam.sections[0]),
                    scene.quantity.value(&beam.sections[1]),
                );
                for k in 0..BEAM_COLOR_SEGMENTS {
                    let t0 = k as f32 / BEAM_COLOR_SEGMENTS as f32;
                    let t1 = (k + 1) as f32 / BEAM_COLOR_SEGMENTS as f32;
                    let tm = 0.5 * (t0 + t1) as f64;
                    let color = value_color(va + (vb - va) * tm, range, dark);
                    painter.line_segment(
                        [pa + (pb - pa) * t0, pa + (pb - pa) * t1],
                        Stroke::new(BEAM_WIDTH_PX, color),
                    );
                }
            }
        }
        Display::Shape => {
            for beam in &report.beams {
                let a = screen(report.nodes[beam[0]].position_m);
                let b = screen(report.nodes[beam[1]].position_m);
                painter.line_segment([a, b], Stroke::new(1.0, undeformed));
            }
            for beam in &report.beams {
                let color = component_color(report.nodes[beam[0]].component, dark);
                painter.line_segment([nodes[beam[0]], nodes[beam[1]]], Stroke::new(2.0, color));
            }
        }
    }
    // rigid links (wing and tail junctions): dashed
    for link in &report.rigid_links {
        painter.extend(Shape::dashed_line(
            &[nodes[link[0]], nodes[link[1]]],
            Stroke::new(1.5, link_color(dark)),
            DASH_PX,
            GAP_PX,
        ));
    }
    // control surfaces: trailing edge moving with the surface nodes
    // (u + theta x r), closed to the hinge line at both ends
    for surface in report.control_surfaces.iter().filter(|s| s.hinged) {
        let color = component_color(surface.component, dark);
        let edge = |deformed: bool| -> Vec<Pos2> {
            surface
                .nodes
                .iter()
                .zip(&surface.trailing_edge_offsets_m)
                .map(|(&n, r)| {
                    let p = report.nodes[n].position_m;
                    let u = if deformed {
                        rigid_motion(scene.displacement(n), *r)
                    } else {
                        [0.0; 3]
                    };
                    screen(std::array::from_fn(|k| p[k] + r[k] + u[k]))
                })
                .collect()
        };
        let outline = |points: Vec<Pos2>, hinge: &[Pos2], stroke: Stroke| {
            if let (Some(&first), Some(&last)) = (points.first(), points.last()) {
                painter.line_segment([hinge[0], first], stroke);
                painter.line_segment([hinge[hinge.len() - 1], last], stroke);
                painter.add(Shape::line(points, stroke));
            }
        };
        let hinge_now: Vec<Pos2> = surface.nodes.iter().map(|&n| nodes[n]).collect();
        if hinge_now.is_empty() {
            continue;
        }
        if scene.display == Display::Shape {
            let hinge_rest: Vec<Pos2> = surface
                .nodes
                .iter()
                .map(|&n| screen(report.nodes[n].position_m))
                .collect();
            outline(edge(false), &hinge_rest, Stroke::new(1.0, undeformed));
        }
        outline(edge(true), &hinge_now, Stroke::new(1.2, color));
    }
    // hinges (dotted to the parent node, ring at the hinge) and actuator
    // springs (square at the actuator station)
    for hinge in &report.hinges {
        let (a, b) = (nodes[hinge.parent_node], nodes[hinge.surface_node]);
        painter.extend(Shape::dotted_line(
            &[a, b],
            link_color(dark),
            DOT_SPACING_PX,
            1.0,
        ));
        painter.circle_stroke(b, HINGE_RADIUS_PX, Stroke::new(1.2, link_color(dark)));
    }
    for spring in &report.actuator_springs {
        let p = nodes[spring.surface_node];
        painter.rect_stroke(
            Rect::from_center_size(p, egui::vec2(2.0 * HINGE_RADIUS_PX, 2.0 * HINGE_RADIUS_PX)),
            0.0,
            Stroke::new(1.2, link_color(dark)),
            egui::StrokeKind::Middle,
        );
    }
    // nodes
    let node_color = if dark {
        Color32::from_gray(220)
    } else {
        Color32::from_gray(40)
    };
    if scene.display == Display::Model {
        for &p in &nodes {
            painter.circle_filled(p, 1.6, node_color);
        }
    }
    // point masses: circle area proportional to the mass, thin line to the node
    let mass_fill = mass_color(dark).gamma_multiply(0.35);
    for (i, m) in report.point_masses.iter().enumerate() {
        let r = mass_radius_px(m.mass_kg);
        painter.line_segment(
            [masses[i], nodes[m.node]],
            Stroke::new(0.8, mass_color(dark)),
        );
        let fill = if scene.display == Display::Model {
            mass_fill
        } else {
            Color32::TRANSPARENT
        };
        painter.circle(masses[i], r, fill, Stroke::new(1.0, mass_color(dark)));
    }
    if scene.labels && scene.display == Display::Model {
        draw_mass_labels(&painter, scene, &screen, text_color);
    }
    // wing fittings (carry-through) above the masses and their labels
    draw_fittings(&painter, scene, &nodes, &screen, dark);
    // selection
    if let Some(picked) = scene.picked {
        let stroke = Stroke::new(2.0, select);
        match picked {
            Picked::Node(n) if n < nodes.len() => {
                painter.circle_stroke(nodes[n], 5.0, stroke);
            }
            Picked::Beam(b) if b < report.beams.len() => {
                let [a, c] = report.beams[b];
                painter.line_segment(
                    [nodes[a], nodes[c]],
                    Stroke::new(BEAM_WIDTH_PX + 3.0, select),
                );
            }
            Picked::Mass(m) if m < masses.len() => {
                let r = mass_radius_px(report.point_masses[m].mass_kg);
                painter.circle_stroke(masses[m], r + 3.0, stroke);
            }
            _ => {}
        }
    }
    painter.text(
        rect.left_top() + egui::vec2(6.0, 4.0),
        Align2::LEFT_TOP,
        title,
        FontId::proportional(11.0),
        visuals.weak_text_color(),
    );
    if triad {
        draw_triad(&painter, camera, rect, text_color);
    }

    // picking: nodes, then beams, then point masses (smallest circle)
    let hovered = response.hover_pos().and_then(|pos| {
        let nearest_node = nodes
            .iter()
            .enumerate()
            .map(|(i, p)| (i, (*p - pos).length()))
            .filter(|(_, d)| *d <= PICK_TOLERANCE_PX)
            .min_by(|a, b| a.1.total_cmp(&b.1));
        if let Some((i, _)) = nearest_node {
            return Some(Picked::Node(i));
        }
        let nearest_beam = report
            .beams
            .iter()
            .enumerate()
            .map(|(i, b)| (i, segment_distance(pos, nodes[b[0]], nodes[b[1]])))
            .filter(|(_, d)| *d <= PICK_TOLERANCE_PX)
            .min_by(|a, b| a.1.total_cmp(&b.1));
        if let Some((i, _)) = nearest_beam {
            return Some(Picked::Beam(i));
        }
        report
            .point_masses
            .iter()
            .enumerate()
            .filter(|(i, m)| (masses[*i] - pos).length() <= mass_radius_px(m.mass_kg) + 2.0)
            .min_by(|a, b| a.1.mass_kg.total_cmp(&b.1.mass_kg))
            .map(|(i, _)| Picked::Mass(i))
    });
    let mut result = ViewResult {
        hovered,
        clicked: None,
        drag: response.drag_delta(),
        scroll: 0.0,
        double_clicked: response.double_clicked(),
    };
    if response.hovered() {
        result.scroll = ui.input(|i| i.smooth_scroll_delta.y);
    }
    if let Some(picked) = hovered {
        let text = pick_text(report, picked);
        response.clone().on_hover_ui_at_pointer(|ui| {
            ui.set_max_width(440.0);
            ui.label(text);
            ui.weak(tr("Klick: auswählen"));
        });
    }
    if response.clicked() {
        result.clicked = hovered;
    }
    result
}

/// Wing fittings (carry-through): the rigid arms of both nodes dashed to
/// the fitting point, a filled diamond with an outline there.
fn draw_fittings(
    painter: &egui::Painter,
    scene: &Scene,
    nodes: &[Pos2],
    screen: &dyn Fn([f64; 3]) -> Pos2,
    dark: bool,
) {
    let report = scene.report;
    let arm = Stroke::new(1.5, link_color(dark));
    for fitting in &report.fittings {
        let arm_end = |node: usize| {
            let p = report.nodes[node].position_m;
            let r = std::array::from_fn(|k| fitting.point_m[k] - p[k]);
            let u = rigid_motion(scene.displacement(node), r);
            screen(std::array::from_fn(|k| fitting.point_m[k] + u[k]))
        };
        for node in [fitting.box_node, fitting.fuselage_node] {
            painter.extend(Shape::dashed_line(
                &[nodes[node], arm_end(node)],
                arm,
                DASH_PX,
                GAP_PX,
            ));
        }
        let c = arm_end(fitting.box_node);
        let r = FITTING_RADIUS_PX;
        painter.add(Shape::convex_polygon(
            vec![
                c + egui::vec2(0.0, -r),
                c + egui::vec2(r, 0.0),
                c + egui::vec2(0.0, r),
                c + egui::vec2(-r, 0.0),
            ],
            fitting_color(dark),
            Stroke::new(1.2, if dark { Color32::WHITE } else { Color32::BLACK }),
        ));
    }
}

/// Fill colour of the wing-fitting markers.
pub fn fitting_color(dark: bool) -> Color32 {
    if dark {
        Color32::from_rgb(255, 170, 40)
    } else {
        Color32::from_rgb(210, 110, 0)
    }
}

/// Display name of a point mass: the mass-balance suffix translated.
pub fn display_mass_name(name: &str) -> String {
    use mulabit_core::project::modes::MASS_BALANCE_SUFFIX;
    match name.strip_suffix(MASS_BALANCE_SUFFIX) {
        Some(surface) => format!("{surface}{}", tr("Massenausgleich")),
        None => name.to_string(),
    }
}

/// Labels of the point masses, one per name and side (sum of the pieces,
/// at their centre of gravity); right half and plane of symmetry only.
fn draw_mass_labels(
    painter: &egui::Painter,
    scene: &Scene,
    screen: &dyn Fn([f64; 3]) -> Pos2,
    color: Color32,
) {
    let mut groups: Vec<(String, f64, [f64; 3])> = Vec::new();
    for (i, m) in scene.report.point_masses.iter().enumerate() {
        let p = scene.mass_position(i);
        if m.position_m[1] < -PLANE_TOLERANCE_M {
            continue;
        }
        match groups.iter_mut().find(|g| g.0 == m.name) {
            Some(g) => {
                for (moment, coordinate) in g.2.iter_mut().zip(p) {
                    *moment += m.mass_kg * coordinate;
                }
                g.1 += m.mass_kg;
            }
            None => groups.push((m.name.clone(), m.mass_kg, p.map(|v| v * m.mass_kg))),
        }
    }
    // largest masses first; a label that would overlap an earlier one
    // moves up or down by a line, or is left out
    groups.sort_by(|a, b| b.1.total_cmp(&a.1));
    let mut placed: Vec<Rect> = Vec::new();
    for (name, mass, moment) in groups {
        if mass <= 0.0 {
            continue;
        }
        let at = screen(moment.map(|v| v / mass));
        let galley = painter.layout_no_wrap(
            format!("{} {mass:.1} kg", display_mass_name(&name)),
            FontId::proportional(11.0),
            color,
        );
        let line = galley.size().y;
        for shift in LABEL_SHIFTS_LINES {
            let min = at + egui::vec2(6.0, -6.0 - line + shift * line);
            let rect = Rect::from_min_size(min, galley.size());
            if placed.iter().all(|r| !r.intersects(rect)) {
                placed.push(rect);
                painter.galley(min, galley, color);
                break;
            }
        }
    }
}

/// Axis triad (x, y, z) in the bottom-left corner.
fn draw_triad(painter: &egui::Painter, camera: &Camera, rect: Rect, color: Color32) {
    let origin = rect.left_bottom() + egui::vec2(TRIAD_PX + 12.0, -TRIAD_PX - 12.0);
    for (axis, label) in [
        ([1.0, 0.0, 0.0], "x"),
        ([0.0, 1.0, 0.0], "y"),
        ([0.0, 0.0, 1.0], "z"),
    ] {
        let q = camera.project(axis);
        let tip = origin + egui::vec2(q[0] as f32, -q[1] as f32) * TRIAD_PX;
        painter.arrow(origin, tip - origin, Stroke::new(1.2, color));
        painter.text(
            tip,
            Align2::CENTER_CENTER,
            label,
            FontId::proportional(11.0),
            color,
        );
    }
}

/// Component name in the GUI language; `role`: role of the horizontal
/// surface (tail, canard, V-tail).
pub fn component_name(component: StickComponent, role: HorizontalSurfaceRole) -> &'static str {
    match component {
        StickComponent::Wing => tr("Flügel"),
        StickComponent::HorizontalTail => tr(role.label()),
        StickComponent::Fuselage => tr("Rumpf"),
        StickComponent::VerticalTail => tr("Seitenleitwerk"),
        StickComponent::Aileron => tr("Querruder"),
        StickComponent::Flap => tr("Klappe"),
        StickComponent::Elevator => tr(role.control_surface_label()),
        StickComponent::Rudder => tr("Seitenruder"),
    }
}

/// Coordinate letter of the stations of a component.
fn station_letter(component: StickComponent) -> &'static str {
    match component {
        StickComponent::Fuselage => "x",
        StickComponent::VerticalTail | StickComponent::Rudder => "h",
        _ => "y",
    }
}

/// Value with an engineering prefix (k, M, G) and unit; "–" if not finite.
pub fn engineering(value: f64, unit: &str) -> String {
    if !value.is_finite() {
        return super::NOT_EVALUATED_TEXT.to_string();
    }
    let a = value.abs();
    let (scale, prefix) = if a >= 1e9 {
        (1e-9, "G")
    } else if a >= 1e6 {
        (1e-6, "M")
    } else if a >= 1e3 {
        (1e-3, "k")
    } else {
        (1.0, "")
    };
    format!("{:.3} {prefix}{unit}", value * scale)
}

/// Origin of the section properties as text.
pub fn source_text(source: Option<&SectionSource>, component: StickComponent) -> String {
    let Some(source) = source else {
        return super::NOT_EVALUATED_TEXT.to_string();
    };
    let letter = station_letter(component);
    let decks = source.decks.join(", ");
    match (source.kind, source.sections_m.as_slice()) {
        (SectionSourceKind::Computed, [s, ..]) => trf!(
            "gerechneter Querschnitt {} = {:.3} m ({})",
            "computed section {} = {:.3} m ({})",
            letter,
            s,
            decks
        ),
        (SectionSourceKind::Interpolated, [a, b, ..]) => trf!(
            "linear zwischen den Querschnitten {} = {:.3} und {:.3} m ({})",
            "linear between the sections {} = {:.3} and {:.3} m ({})",
            letter,
            a,
            b,
            decks
        ),
        (SectionSourceKind::Extrapolated, [s, ..]) => trf!(
            "konstant fortgesetzt vom Querschnitt {} = {:.3} m ({})",
            "continued constant from the section {} = {:.3} m ({})",
            letter,
            s,
            decks
        ),
        _ => super::NOT_EVALUATED_TEXT.to_string(),
    }
}

/// Section properties as text lines.
fn section_lines(s: &StickSectionOut, component: StickComponent, node_m: [f64; 3]) -> String {
    let (ei1, ei2) = match component {
        StickComponent::Fuselage => (tr("EI₁ (vertikal)"), tr("EI₂ (seitlich)")),
        StickComponent::VerticalTail | StickComponent::Rudder => {
            (tr("EI₁ (seitlich)"), tr("EI₂ (längs)"))
        }
        _ => (tr("EI₁ (Schlag)"), tr("EI₂ (Schwenk)")),
    };
    let offset = (s.mass_offset_y_m.powi(2) + s.mass_offset_z_m.powi(2)).sqrt();
    format!(
        "EA = {}\n{ei1} = {}\n{ei2} = {}\nGJ = {}\nm' = {:.3} kg/m, I_t = {:.4} kg·m\n{}",
        engineering(s.ea_n, "N"),
        engineering(s.ei_vertical_bending_n_m2, "N·m²"),
        engineering(s.ei_in_plane_bending_n_m2, "N·m²"),
        engineering(s.gj_n_m2, "N·m²"),
        s.mass_kg_per_m,
        s.torsional_inertia_kg_m,
        trf!(
            "Massenschwerpunkt: {:.1} mm von der elastischen Achse (Δx {:+.1}, Δy {:+.1}, Δz {:+.1} mm)",
            "mass centre: {:.1} mm from the elastic axis (Δx {:+.1}, Δy {:+.1}, Δz {:+.1} mm)",
            offset * 1e3,
            (s.mass_centre_m[0] - node_m[0]) * 1e3,
            (s.mass_centre_m[1] - node_m[1]) * 1e3,
            (s.mass_centre_m[2] - node_m[2]) * 1e3
        )
    )
}

/// Note on the origin of the distributed mass of a component.
fn mass_note(component: StickComponent) -> &'static str {
    match component {
        StickComponent::Fuselage => tr(
            "m' des Rumpfs: Restmasse des Massenfalls (proportional zum Umfang, linear auf den Schwerpunkt gewichtet), nicht aus den Querschnitten",
        ),
        c if c.is_control_surface() => tr(
            "m': Rudermasse proportional zur Rudertiefe, Schwerpunkt hinter der Scharnierlinie; Steifigkeit aus den Ruderquerschnitten",
        ),
        _ => tr(
            "m': Querschnittsmasse als Form, skaliert auf die Bauteilmasse (ohne Ruder), mit Kraftstoff",
        ),
    }
}

/// Tooltip / detail text of a picked element.
pub fn pick_text(report: &ModesReport, picked: Picked) -> String {
    let role = report.horizontal_surface_role;
    match picked {
        Picked::Node(n) => {
            let Some(node) = report.nodes.get(n) else {
                return String::new();
            };
            let p = node.position_m;
            let mut text = trf!(
                "Knoten {} – {}, {} = {:.3} m\nLage x, y, z = {:.3}, {:.3}, {:.3} m\nQuelle: {}",
                "Node {} – {}, {} = {:.3} m\nposition x, y, z = {:.3}, {:.3}, {:.3} m\nsource: {}",
                n,
                component_name(node.component, role),
                station_letter(node.component),
                node.station_m,
                p[0],
                p[1],
                p[2],
                source_text(node.source.as_ref(), node.component)
            );
            // the section of an adjacent beam end of the same component
            let section = report.beam_sections.iter().find_map(|b| {
                (0..2).find_map(|e| {
                    (b.nodes[e] == n && report.nodes[b.nodes[1 - e]].component == node.component)
                        .then_some(b.sections[e])
                })
            });
            if let Some(s) = section {
                text.push('\n');
                text.push_str(&section_lines(&s, node.component, p));
            }
            if let Some(link) = report.rigid_links.iter().find(|l| l[1] == n) {
                text.push('\n');
                text.push_str(&trf!(
                    "starr verbunden mit Knoten {} ({}), Abstand {:.3} m",
                    "rigidly linked to node {} ({}), distance {:.3} m",
                    link[0],
                    component_name(report.nodes[link[0]].component, role),
                    distance(report.nodes[link[0]].position_m, p)
                ));
            }
            for f in report
                .fittings
                .iter()
                .filter(|f| f.box_node == n || f.fuselage_node == n)
            {
                text.push('\n');
                text.push_str(&trf!(
                    "Beschlag {} ({}) bei x = {:.3}, y = {:.3}, z = {:.3} m, {}",
                    "fitting {} ({}) at x = {:.3}, y = {:.3}, z = {:.3} m, {}",
                    f.frame,
                    f.directions,
                    f.point_m[0],
                    f.point_m[1],
                    f.point_m[2],
                    match f.stiffness_n_per_m {
                        Some(k) => trf!("Feder {:.3e} N/m", "spring {:.3e} N/m", k),
                        None => tr("starr").to_string(),
                    }
                ));
            }
            if node.component == StickComponent::Fuselage {
                text.push('\n');
                text.push_str(tr(
                    "Rumpfachse auf der Mitte des Seitenumrisses (Höhentabelle)",
                ));
            }
            text
        }
        Picked::Beam(b) => {
            let Some(beam) = report.beam_sections.get(b) else {
                return String::new();
            };
            let [a, c] = beam.nodes;
            let (na, nc) = (&report.nodes[a], &report.nodes[c]);
            let component = na.component;
            let letter = station_letter(component);
            format!(
                "{}\n\n{}\n{}\n{}\n\n{}\n{}\n{}\n\n{}",
                trf!(
                    "Balken {} – {}, {} = {:.3} … {:.3} m, Länge {:.3} m (Knoten {} – {})",
                    "Beam {} – {}, {} = {:.3} … {:.3} m, length {:.3} m (nodes {} – {})",
                    b,
                    component_name(component, role),
                    letter,
                    na.station_m,
                    nc.station_m,
                    distance(na.position_m, nc.position_m),
                    a,
                    c
                ),
                trf!("Ende a (Knoten {}):", "End a (node {}):", a),
                section_lines(&beam.sections[0], component, na.position_m),
                trf!(
                    "Quelle: {}",
                    "source: {}",
                    source_text(na.source.as_ref(), component)
                ),
                trf!("Ende b (Knoten {}):", "End b (node {}):", c),
                section_lines(&beam.sections[1], component, nc.position_m),
                trf!(
                    "Quelle: {}",
                    "source: {}",
                    source_text(nc.source.as_ref(), component)
                ),
                mass_note(component)
            )
        }
        Picked::Mass(m) => {
            let Some(mass) = report.point_masses.get(m) else {
                return String::new();
            };
            let p = mass.position_m;
            let i = mass.inertia_kg_m2;
            trf!(
                "Punktmasse {}: {:.3} kg\nLage x, y, z = {:.3}, {:.3}, {:.3} m\nan Knoten {} ({}), Abstand {:.3} m\nTrägheit Ixx, Iyy, Izz = {:.4}, {:.4}, {:.4} kg·m² (um den eigenen Schwerpunkt)",
                "Point mass {}: {:.3} kg\nposition x, y, z = {:.3}, {:.3}, {:.3} m\non node {} ({}), distance {:.3} m\ninertia Ixx, Iyy, Izz = {:.4}, {:.4}, {:.4} kg·m² (about its own CG)",
                display_mass_name(&mass.name),
                mass.mass_kg,
                p[0],
                p[1],
                p[2],
                mass.node,
                component_name(report.nodes[mass.node].component, role),
                dot(mass.offset_m, mass.offset_m).sqrt(),
                i[0][0],
                i[1][1],
                i[2][2]
            )
        }
    }
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    let d = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    dot(d, d).sqrt()
}

/// Colour bar of the section quantity (log scale) into a new area.
pub fn color_bar(ui: &mut egui::Ui, report: &ModesReport, quantity: Quantity) {
    const BAR_SIZE_PX: [f32; 2] = [180.0, 12.0];
    const STEPS: usize = 32;
    let dark = ui.visuals().dark_mode;
    let range = quantity_range(report, quantity);
    let (lo, hi) = match range {
        Some(r) => (
            engineering(10f64.powf(r.0), quantity.unit()),
            engineering(10f64.powf(r.1), quantity.unit()),
        ),
        None => (
            super::NOT_EVALUATED_TEXT.to_string(),
            super::NOT_EVALUATED_TEXT.to_string(),
        ),
    };
    ui.label(egui::RichText::new(lo).small());
    let (rect, _) =
        ui.allocate_exact_size(egui::vec2(BAR_SIZE_PX[0], BAR_SIZE_PX[1]), Sense::hover());
    let painter = ui.painter();
    let w = rect.width() / STEPS as f32;
    for k in 0..STEPS {
        let r = Rect::from_min_size(
            rect.min + egui::vec2(k as f32 * w, 0.0),
            egui::vec2(w + 0.5, rect.height()),
        );
        painter.rect_filled(r, 0.0, scale_color(k as f64 / (STEPS - 1) as f64, dark));
    }
    ui.label(egui::RichText::new(hi).small());
    ui.label(egui::RichText::new(tr("(log.)")).small().weak());
}

/// Legend swatches of the model view (mass-centre line, rigid link, point
/// mass).
pub fn legend(ui: &mut egui::Ui) {
    let dark = ui.visuals().dark_mode;
    let swatch = |ui: &mut egui::Ui, kind: u8| {
        let (rect, _) = ui.allocate_exact_size(egui::vec2(22.0, 12.0), Sense::hover());
        let painter = ui.painter();
        let (a, b) = (rect.left_center(), rect.right_center());
        match kind {
            0 => {
                painter.line_segment([a, b], Stroke::new(1.5, mass_color(dark)));
            }
            1 => {
                painter.extend(Shape::dashed_line(
                    &[a, b],
                    Stroke::new(1.5, link_color(dark)),
                    DASH_PX,
                    GAP_PX,
                ));
            }
            _ => {
                painter.circle(
                    rect.center(),
                    5.0,
                    mass_color(dark).gamma_multiply(0.35),
                    Stroke::new(1.0, mass_color(dark)),
                );
            }
        }
    };
    let hinge = |ui: &mut egui::Ui, spring: bool| {
        let (rect, _) = ui.allocate_exact_size(egui::vec2(22.0, 12.0), Sense::hover());
        let painter = ui.painter();
        let c = rect.center();
        if spring {
            painter.rect_stroke(
                Rect::from_center_size(c, egui::vec2(2.0 * HINGE_RADIUS_PX, 2.0 * HINGE_RADIUS_PX)),
                0.0,
                Stroke::new(1.2, link_color(dark)),
                egui::StrokeKind::Middle,
            );
        } else {
            painter.extend(Shape::dotted_line(
                &[rect.left_center(), c],
                link_color(dark),
                DOT_SPACING_PX,
                1.0,
            ));
            painter.circle_stroke(c, HINGE_RADIUS_PX, Stroke::new(1.2, link_color(dark)));
        }
    };
    swatch(ui, 0);
    ui.label(egui::RichText::new(tr("Massenschwerpunktslinie")).small());
    swatch(ui, 1);
    ui.label(egui::RichText::new(tr("starre Verbindung")).small());
    hinge(ui, false);
    ui.label(egui::RichText::new(tr("Scharnier")).small());
    hinge(ui, true);
    ui.label(egui::RichText::new(tr("Stellsystem (Drehfeder)")).small());
    swatch(ui, 2);
    ui.label(egui::RichText::new(tr("Punktmasse")).small())
        .on_hover_text(tr("Punktmasse (Fläche proportional zur Masse)"));
    let (rect, _) = ui.allocate_exact_size(egui::vec2(22.0, 12.0), Sense::hover());
    let (c, r) = (rect.center(), 5.0);
    ui.painter().add(Shape::convex_polygon(
        vec![
            c + egui::vec2(0.0, -r),
            c + egui::vec2(r, 0.0),
            c + egui::vec2(0.0, r),
            c + egui::vec2(-r, 0.0),
        ],
        fitting_color(dark),
        Stroke::new(1.2, if dark { Color32::WHITE } else { Color32::BLACK }),
    ));
    ui.label(egui::RichText::new(tr("Flügelbeschlag")).small())
        .on_hover_text(tr("Flügelbeschlag des Durchgangs (Holmanschluss am Spant)"));
}
