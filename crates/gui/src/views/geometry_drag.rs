//! Dragging elements in the drawings and dimensions that drive the
//! geometry. An element of the opened project that can be edited is
//! grabbed with the pointer and follows it
//! ([`mulabit_core::project::geometry_drag`]); the selected element shows
//! its dimensions, a click on one opens a field for the length. Undo,
//! computation and saving: [`super::project_editor`].

use super::canvas::{self, Hit};
use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::trf;
use egui::{Color32, Pos2, Stroke};
use egui_plot::{PlotPoint, PlotResponse, PlotTransform};
use mulabit_core::project::cross_section_edit::{self, StationChange};
use mulabit_core::project::definition_edit::Scope;
use mulabit_core::project::geometry_drag::{self as drag, Dimension, GripMove, Plane};
use mulabit_core::project::geometry_edit::GeometryItem;

/// Pick tolerance of an element to grab [px].
const GRAB_TOLERANCE_PX: f32 = 6.0;
/// Pick tolerance of a grip of the cross section [px].
const GRIP_TOLERANCE_PX: f32 = 8.0;
/// Radius of a drawn grip [px].
const GRIP_RADIUS_PX: f32 = 4.5;
/// Distance of a dimension line from the measured points [px].
const DIMENSION_OFFSET_PX: f32 = 18.0;
/// Overhang of the extension lines beyond the dimension line [px].
const EXTENSION_OVERHANG_PX: f32 = 4.0;
/// Length and half width of the arrow heads [px].
const ARROW_LENGTH_PX: f32 = 7.0;
const ARROW_HALF_WIDTH_PX: f32 = 3.0;
/// Font size of the dimension values.
const DIMENSION_FONT: f32 = 12.0;
/// Width of the field for a new length [px].
const LENGTH_FIELD_PX: f32 = 80.0;
/// Decimals of a shown length [m].
const LENGTH_DECIMALS: usize = 3;

/// How the coordinates of a plot relate to the planes of the drawing.
#[derive(Clone, Copy, Debug)]
pub enum Mapping {
    /// Top view of a lifting surface, plotted as (y, -x).
    Planform,
    /// Fuselage drawing: top view around z = 0, side view below it around
    /// `side_z0` with the heights measured from the section axis.
    Fuselage { side_z0: f64 },
    /// Cross section, plotted as (y, z).
    Section,
}

impl Mapping {
    /// Plane and plane coordinates of a plot point.
    fn plane_of(self, p: [f64; 2]) -> (Plane, [f64; 2]) {
        match self {
            Mapping::Planform => (Plane::Planform, [p[0], -p[1]]),
            Mapping::Fuselage { side_z0 } if p[1] < 0.5 * side_z0 => {
                (Plane::FuselageSide, [p[0], p[1] - side_z0])
            }
            Mapping::Fuselage { .. } => (Plane::FuselageTop, p),
            Mapping::Section => (Plane::FuselageSection, p),
        }
    }

    /// Plane coordinates of a plot point in a given plane.
    fn in_plane(self, plane: Plane, p: [f64; 2]) -> [f64; 2] {
        match (self, plane) {
            (Mapping::Planform, _) => [p[0], -p[1]],
            (Mapping::Fuselage { side_z0 }, Plane::FuselageSide) => [p[0], p[1] - side_z0],
            _ => p,
        }
    }

    /// Plot point of plane coordinates.
    fn to_plot(self, plane: Plane, p: [f64; 2]) -> [f64; 2] {
        match (self, plane) {
            (Mapping::Planform, _) => [p[0], -p[1]],
            (Mapping::Fuselage { side_z0 }, Plane::FuselageSide) => [p[0], p[1] + side_z0],
            _ => p,
        }
    }
}

/// An element held by the pointer.
#[derive(Clone)]
struct Grab {
    item: GeometryItem,
    plane: Plane,
    moves: Vec<GripMove>,
    start: Vec<f64>,
    from: [f64; 2],
}

/// Moves the held element to `delta` [m] from where it was grabbed; at a
/// station with a shared cross section the dialog can ask after the release.
fn drag_element(app: &mut MulabitApp, grab: &Grab, delta: [f64; 2]) {
    let key = Some(format!("drag {:?}", grab.item));
    if let GeometryItem::Height { index } = grab.item {
        let change = StationChange::Drag {
            moves: grab.moves.clone(),
            start: grab.start.clone(),
            delta_m: delta,
        };
        app.edit_station(index, key, change);
        return;
    }
    app.edit_project(key, |project| {
        drag::drag(project, &grab.item, &grab.moves, &grab.start, delta)
    });
}

/// Sets a dimension to an entered length; false: not possible.
fn enter_length(
    app: &mut MulabitApp,
    item: &GeometryItem,
    dimension: Dimension,
    length_m: f64,
) -> bool {
    let GeometryItem::Height { index } = *item else {
        return app.edit_project(None, |project| {
            drag::set_dimension(project, item, &dimension, length_m)
        });
    };
    let change = StationChange::Dimension {
        dimension,
        length_m,
    };
    let mut tried = super::geometry_editor::edited(app).cloned();
    let possible = tried.as_mut().is_some_and(|project| {
        cross_section_edit::edit_station(project, index, &change, Scope::All)
    });
    if possible {
        app.edit_station(index, None, change);
    }
    possible
}

/// The open field of a dimension.
#[derive(Clone)]
struct LengthField {
    item: GeometryItem,
    plane: Plane,
    index: usize,
    text: String,
    focused: bool,
}

/// Memory of a drawing between frames.
#[derive(Clone, Default)]
struct DragMemory {
    /// An element that can be grabbed was under the pointer.
    over: bool,
    grab: Option<Grab>,
    field: Option<LengthField>,
}

fn memory(ui: &egui::Ui, id: egui::Id) -> DragMemory {
    ui.data(|d| d.get_temp::<DragMemory>(id))
        .unwrap_or_default()
}

fn store(ui: &egui::Ui, id: egui::Id, m: DragMemory) {
    ui.data_mut(|d| d.insert_temp(id, m));
}

/// Can the geometry of the opened project be changed now?
fn editable(app: &MulabitApp) -> bool {
    super::geometry_editor::editable_component(app).is_some() && app.project_locked().is_none()
}

/// May the plot pan with the pointer? Not while an element is under it or
/// held.
pub fn pan_allowed(ui: &egui::Ui, id: egui::Id) -> bool {
    let m = memory(ui, id);
    !m.over && m.grab.is_none()
}

fn plot_point(transform: &PlotTransform, pos: Pos2) -> [f64; 2] {
    let p = transform.value_from_position(pos);
    [p.x, p.y]
}

fn screen(transform: &PlotTransform, p: [f64; 2]) -> Pos2 {
    transform.position_from_point(&PlotPoint::new(p[0], p[1]))
}

/// What the pointer can grab at a plot point among `hits`.
fn grabbable<K: Clone>(
    app: &MulabitApp,
    hits: &[Hit<K>],
    transform: &PlotTransform,
    pos: Pos2,
    item_of: &dyn Fn(&K) -> Option<GeometryItem>,
    mapping: Mapping,
) -> Option<(K, Grab)> {
    let project = super::geometry_editor::edited(app)?;
    let index = canvas::pick(hits, transform, pos, GRAB_TOLERANCE_PX)?;
    let key = hits[index].key.clone();
    let item = item_of(&key)?;
    let (plane, at) = mapping.plane_of(plot_point(transform, pos));
    let moves = drag::drag_moves(project, &item, plane, at);
    let start = drag::start_values(project, &item, &moves)?;
    (!moves.is_empty()).then_some((
        key,
        Grab {
            item,
            plane,
            moves,
            start,
            from: at,
        },
    ))
}

/// Dragging of the elements among `hits`; returns the element grabbed in
/// this frame (to be selected).
pub fn handle<K: Clone, R>(
    app: &mut MulabitApp,
    ui: &egui::Ui,
    id: egui::Id,
    response: &PlotResponse<R>,
    hits: &[Hit<K>],
    item_of: &dyn Fn(&K) -> Option<GeometryItem>,
    mapping: Mapping,
) -> Option<K> {
    let mut m = memory(ui, id);
    if !editable(app) {
        m.over = false;
        m.grab = None;
        store(ui, id, m);
        return None;
    }
    let r = &response.response;
    let transform = &response.transform;
    let pointer = r.interact_pointer_pos().or_else(|| r.hover_pos());
    let mut grabbed = None;
    let over = pointer.and_then(|pos| grabbable(app, hits, transform, pos, item_of, mapping));
    m.over = over.is_some();
    if r.drag_started_by(egui::PointerButton::Primary) {
        if let Some((key, grab)) = over {
            grabbed = Some(key);
            m.grab = Some(grab);
        }
    }
    if let (Some(grab), Some(pos)) = (&m.grab, pointer) {
        if r.dragged_by(egui::PointerButton::Primary) {
            let now = mapping.in_plane(grab.plane, plot_point(transform, pos));
            let delta = [now[0] - grab.from[0], now[1] - grab.from[1]];
            drag_element(app, grab, delta);
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
        }
    }
    if m.grab.is_some() && !r.dragged() {
        m.grab = None;
    }
    if m.grab.is_none() && m.over {
        ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
    }
    store(ui, id, m);
    grabbed
}

/// Draws the grips of the cross section at point `index` of the side
/// outline and drags them.
pub fn section_grips<R>(
    app: &mut MulabitApp,
    ui: &egui::Ui,
    id: egui::Id,
    response: &PlotResponse<R>,
    index: usize,
) {
    let Some(project) = super::geometry_editor::edited(app) else {
        return;
    };
    let item = GeometryItem::Height { index };
    let grips = drag::section_grips(project, index);
    let transform = &response.transform;
    let painter = canvas::plot_painter(ui, response);
    let color = super::select_color(ui);
    for grip in &grips {
        painter.circle(
            screen(transform, grip.at),
            GRIP_RADIUS_PX,
            ui.visuals().extreme_bg_color,
            Stroke::new(2.0, color),
        );
    }
    let mut m = memory(ui, id);
    if !editable(app) {
        store(ui, id, DragMemory::default());
        return;
    }
    let r = &response.response;
    let pointer = r.interact_pointer_pos().or_else(|| r.hover_pos());
    let near = pointer.and_then(|pos| {
        grips
            .iter()
            .map(|g| (g, (screen(transform, g.at) - pos).length()))
            .filter(|(_, d)| *d <= GRIP_TOLERANCE_PX)
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(g, _)| g)
    });
    m.over = near.is_some();
    if let (true, Some(grip), Some(pos)) = (
        r.drag_started_by(egui::PointerButton::Primary),
        near,
        pointer,
    ) {
        m.grab = drag::start_values(project, &item, &grip.moves).map(|start| Grab {
            item: item.clone(),
            plane: Plane::FuselageSection,
            moves: grip.moves.clone(),
            start,
            from: plot_point(transform, pos),
        });
    }
    if let (Some(grab), Some(pos)) = (&m.grab, pointer) {
        if r.dragged_by(egui::PointerButton::Primary) {
            let now = plot_point(transform, pos);
            let delta = [now[0] - grab.from[0], now[1] - grab.from[1]];
            drag_element(app, grab, delta);
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
        }
    }
    if m.grab.is_some() && !r.dragged() {
        m.grab = None;
    }
    if m.grab.is_none() && m.over {
        ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
    }
    store(ui, id, m);
}

/// Screen geometry of a dimension: both measured points, both ends of the
/// dimension line and the place of the value.
struct Placed {
    points: [Pos2; 2],
    line: [Pos2; 2],
    label: Pos2,
}

fn place(transform: &PlotTransform, mapping: Mapping, plane: Plane, d: &Dimension) -> Placed {
    let a = screen(transform, mapping.to_plot(plane, d.from));
    let b = screen(transform, mapping.to_plot(plane, d.to));
    let along = b - a;
    let length = along.length().max(1.0);
    // the line on the upper or left side of the measured points
    let mut normal = egui::vec2(along.y, -along.x) / length;
    if normal.y > 0.0 || (normal.y == 0.0 && normal.x > 0.0) {
        normal = -normal;
    }
    let offset = normal * DIMENSION_OFFSET_PX;
    let line = [a + offset, b + offset];
    Placed {
        points: [a, b],
        line,
        label: line[0] + (line[1] - line[0]) * 0.5,
    }
}

fn arrow(painter: &egui::Painter, tip: Pos2, from: Pos2, color: Color32) {
    let dir = (tip - from).normalized();
    let side = egui::vec2(-dir.y, dir.x) * ARROW_HALF_WIDTH_PX;
    let base = tip - dir * ARROW_LENGTH_PX;
    painter.add(egui::Shape::convex_polygon(
        vec![tip, base + side, base - side],
        color,
        Stroke::NONE,
    ));
}

/// Length typed in a field: decimal point or comma; None if not a number.
fn parse_length(text: &str) -> Option<f64> {
    text.trim()
        .trim_end_matches('m')
        .trim()
        .replace(',', ".")
        .parse()
        .ok()
}

/// Draws the dimensions of the selected element in the planes of the
/// drawing; a click on a value opens a field for a new length.
pub fn dimensions<R>(
    app: &mut MulabitApp,
    ui: &mut egui::Ui,
    id: egui::Id,
    response: &PlotResponse<R>,
    item: Option<&GeometryItem>,
    planes: &[Plane],
    mapping: Mapping,
) {
    let Some(item) = item else {
        return;
    };
    let Some(project) = super::geometry_editor::edited(app) else {
        return;
    };
    let transform = &response.transform;
    let painter = canvas::plot_painter(ui, response);
    let color = ui.visuals().text_color();
    let can_edit = editable(app);
    let mut m = memory(ui, id);
    if m.field
        .as_ref()
        .is_some_and(|f| &f.item != item || !planes.contains(&f.plane))
    {
        m.field = None;
    }
    let mut apply: Option<(Plane, Dimension, f64)> = None;
    for &plane in planes {
        for (index, d) in drag::dimensions(project, item, plane).iter().enumerate() {
            let placed = place(transform, mapping, plane, d);
            let stroke = Stroke::new(1.0, color);
            for (point, end) in placed.points.iter().zip(placed.line) {
                let out = (end - *point).normalized() * EXTENSION_OVERHANG_PX;
                painter.line_segment([*point, end + out], stroke);
            }
            painter.line_segment(placed.line, stroke);
            arrow(&painter, placed.line[0], placed.line[1], color);
            arrow(&painter, placed.line[1], placed.line[0], color);
            let open = m
                .field
                .as_ref()
                .is_some_and(|f| f.plane == plane && f.index == index);
            if open {
                continue;
            }
            let text = format!("{:.*} m", LENGTH_DECIMALS, d.value);
            let galley =
                painter.layout_no_wrap(text, egui::FontId::proportional(DIMENSION_FONT), color);
            let rect = egui::Rect::from_center_size(placed.label, galley.size()).expand(2.0);
            painter.rect_filled(rect, 2.0, ui.visuals().extreme_bg_color);
            painter.galley(rect.min + egui::vec2(2.0, 2.0), galley, color);
            if !can_edit {
                continue;
            }
            let label = ui
                .interact(
                    rect,
                    id.with(("dimension", plane as u8, index)),
                    egui::Sense::click(),
                )
                .on_hover_text(tr("Klick: Länge eingeben"))
                .on_hover_cursor(egui::CursorIcon::Text);
            if label.clicked() {
                m.field = Some(LengthField {
                    item: item.clone(),
                    plane,
                    index,
                    text: format!("{:.*}", LENGTH_DECIMALS, d.value),
                    focused: false,
                });
            }
        }
    }
    if let Some(field) = &mut m.field {
        let list = drag::dimensions(project, item, field.plane);
        let Some(d) = list.get(field.index).copied() else {
            m.field = None;
            store(ui, id, m);
            return;
        };
        let placed = place(transform, mapping, field.plane, &d);
        let mut close = false;
        egui::Area::new(id.with("length_field"))
            .fixed_pos(placed.label - egui::vec2(0.5 * LENGTH_FIELD_PX, 10.0))
            .order(egui::Order::Foreground)
            .show(ui.ctx(), |ui| {
                let edit = ui.add(
                    egui::TextEdit::singleline(&mut field.text)
                        .desired_width(LENGTH_FIELD_PX)
                        .hint_text("m"),
                );
                if !field.focused {
                    edit.request_focus();
                    field.focused = true;
                }
                let enter = ui.input(|i| i.key_pressed(egui::Key::Enter));
                let escape = ui.input(|i| i.key_pressed(egui::Key::Escape));
                if edit.lost_focus() || escape {
                    if enter && !escape {
                        if let Some(length) = parse_length(&field.text) {
                            apply = Some((field.plane, d, length));
                        }
                    }
                    close = true;
                }
            });
        if close {
            m.field = None;
        }
    }
    store(ui, id, m);
    if let Some((_, d, length)) = apply {
        if !enter_length(app, item, d, length) {
            app.message = Some((
                trf!(
                    "Länge {length} m nicht möglich: außerhalb des erlaubten Bereichs",
                    "Length {length} m not possible: outside the allowed range"
                ),
                true,
            ));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lengths_with_comma_and_unit() {
        assert_eq!(parse_length("1,25"), Some(1.25));
        assert_eq!(parse_length(" 0.5 m"), Some(0.5));
        assert_eq!(parse_length("x"), None);
    }

    #[test]
    fn planes_of_the_fuselage_drawing() {
        let m = Mapping::Fuselage { side_z0: -2.0 };
        assert_eq!(m.plane_of([1.0, 0.25]), (Plane::FuselageTop, [1.0, 0.25]));
        assert_eq!(m.plane_of([1.0, -1.75]), (Plane::FuselageSide, [1.0, 0.25]));
        let p = [1.0, 0.25];
        assert_eq!(
            m.to_plot(Plane::FuselageSide, m.in_plane(Plane::FuselageSide, p)),
            p
        );
    }
}
