//! Tables of the geometry beside the drawings: stations of a planform,
//! both tables of the fuselage outline (over the whole length, the cowling
//! too), the frames and the cutouts. Every value can be edited in place, a row can be
//! added after the selected one or removed; a click on the row number
//! selects the element in the drawing. Values and ranges come from
//! [`geometry_edit::fields`], adding and removing from
//! [`mulabit_core::project::geometry_rows`].

use super::cross_sections;
use crate::app::MulabitApp;
use crate::i18n::tr;
use egui::DragValue;
use mulabit_core::project::geometry_edit::{self, FieldValue, GeometryField, GeometryItem};
use mulabit_core::project::geometry_rows::{self, CutoutKind, Outline};
use mulabit_core::project::Project;

/// Change per pixel while dragging a length [m] and a shape factor.
const DRAG_M: f64 = 0.002;
const DRAG_FACTOR: f64 = 0.002;
/// Decimals of a length [m] and a shape factor.
const LENGTH_DECIMALS: usize = 3;
const FACTOR_DECIMALS: usize = 3;
/// Width of a value field [px].
const FIELD_WIDTH_PX: f32 = 54.0;

/// A table: what its rows are and which values it shows.
#[derive(Clone, Copy)]
enum Table<'a> {
    Planform(&'a str),
    Outline(Outline),
    Frames,
    Cutouts,
}

/// What a click in a table asks for.
enum Action {
    Select(GeometryItem),
    Edit(GeometryItem, GeometryField, f64),
    Add(usize),
    Remove(usize),
    AddCutout(CutoutKind),
}

/// Id of the heading of a table, by its key: the component of a planform
/// table, "top", "side", "frames" or "cutouts" (open state, also for the
/// screenshots).
pub fn header_id(key: &str) -> egui::Id {
    egui::Id::unique(("geometry_tables", key))
}

impl Table<'_> {
    fn key(self) -> &'static str {
        match self {
            Table::Planform("wing") => "wing",
            Table::Planform("horizontal_tail") => "horizontal_tail",
            Table::Planform(_) => "vertical_tail",
            Table::Outline(Outline::Top) => "top",
            Table::Outline(Outline::Side) => "side",
            Table::Frames => "frames",
            Table::Cutouts => "cutouts",
        }
    }

    fn columns(self) -> &'static [GeometryField] {
        use GeometryField as F;
        match self {
            Table::Planform(_) => &[F::Y, F::Chord, F::LeadingEdge],
            Table::Outline(Outline::Top) => &[F::X, F::HalfWidth],
            Table::Outline(Outline::Side) => &[
                F::X,
                F::AxisZ,
                F::Upper,
                F::Lower,
                F::UpperShape,
                F::LowerShape,
            ],
            Table::Frames => &[F::X],
            Table::Cutouts => &[F::XStart, F::XEnd, F::Sill, F::UpperEdge],
        }
    }

    fn header(field: GeometryField) -> &'static str {
        use GeometryField as F;
        match field {
            F::Y => "y [m]",
            F::Chord => tr("Tiefe [m]"),
            F::LeadingEdge => tr("VK x [m]"),
            F::X => "x [m]",
            F::HalfWidth => "a [m]",
            F::AxisZ => tr("Achse z [m]"),
            F::Upper => "b [m]",
            F::Lower => "b' [m]",
            F::UpperShape => tr("Form oben"),
            F::LowerShape => tr("Form unten"),
            F::XStart => tr("vorn x [m]"),
            F::XEnd => tr("hinten x [m]"),
            F::Sill => tr("Brüstung z [m]"),
            F::UpperEdge => tr("Oberkante z [m]"),
            _ => "",
        }
    }

    fn items(self, project: &Project) -> Vec<GeometryItem> {
        let fuselage = project.components.fuselage.as_ref();
        let count = match self {
            Table::Planform(component) => geometry_edit::stations(project, component).len(),
            Table::Outline(Outline::Top) => fuselage.map_or(0, |f| f.half_width.len()),
            Table::Outline(Outline::Side) => fuselage.map_or(0, |f| f.height.len()),
            Table::Frames => fuselage.map_or(0, |f| f.frames.len()),
            Table::Cutouts => fuselage.map_or(0, |f| f.cutouts.len()),
        };
        (0..count).map(|index| self.item(index)).collect()
    }

    fn item(self, index: usize) -> GeometryItem {
        match self {
            Table::Planform(component) => GeometryItem::Station {
                component: component.to_string(),
                index,
            },
            Table::Outline(Outline::Top) => GeometryItem::HalfWidth { index },
            Table::Outline(Outline::Side) => GeometryItem::Height { index },
            Table::Frames => GeometryItem::Frame { index },
            Table::Cutouts => GeometryItem::Cutout { index },
        }
    }

    /// The position of a row that is not editable (root, nose, tail).
    fn fixed_position(self, project: &Project, index: usize) -> Option<f64> {
        let fuselage = project.components.fuselage.as_ref();
        match self {
            Table::Planform(component) => {
                Some(geometry_edit::stations(project, component).get(index)?.y_m)
            }
            Table::Outline(Outline::Top) => Some(fuselage?.half_width.get(index)?.x_m),
            Table::Outline(Outline::Side) => Some(fuselage?.height.get(index)?.x_m),
            Table::Frames => Some(fuselage?.frames.get(index)?.x_m),
            Table::Cutouts => None,
        }
    }

    /// Name of a row: the number, a frame or cutout its name.
    fn row_name(self, project: &Project, index: usize) -> String {
        match self {
            Table::Cutouts => project
                .components
                .fuselage
                .as_ref()
                .and_then(|f| f.cutouts.get(index))
                .map_or_else(String::new, |c| c.label.clone().unwrap_or(c.name.clone())),
            Table::Frames => project
                .components
                .fuselage
                .as_ref()
                .and_then(|f| f.frames.get(index))
                .map_or_else(String::new, |f| f.label.clone().unwrap_or(f.name.clone())),
            _ => (index + 1).to_string(),
        }
    }

    fn can_add(self) -> bool {
        !matches!(self, Table::Planform("vertical_tail") | Table::Cutouts)
    }

    fn can_remove(self, project: &Project, index: usize, count: usize) -> bool {
        match self {
            Table::Planform("vertical_tail") => false,
            Table::Frames => geometry_rows::can_remove_frame(project, index),
            Table::Cutouts => index < count,
            _ => index > 0 && index + 1 < count,
        }
    }

    fn add(self, project: &mut Project, index: usize) -> Option<usize> {
        match self {
            Table::Planform(component) => geometry_rows::add_station(project, component, index),
            Table::Outline(outline) => geometry_rows::add_outline_point(project, outline, index),
            Table::Frames => geometry_rows::add_frame(project, index),
            // by kind: `Action::AddCutout`
            Table::Cutouts => None,
        }
    }

    fn remove(self, project: &mut Project, index: usize) -> bool {
        match self {
            Table::Planform(component) => geometry_rows::remove_station(project, component, index),
            Table::Outline(outline) => geometry_rows::remove_outline_point(project, outline, index),
            Table::Frames => geometry_rows::remove_frame(project, index),
            Table::Cutouts => geometry_rows::remove_cutout(project, index),
        }
    }
}

/// A value in its cell; `shared`: it belongs to a cross section, the entry
/// counts when the field is left.
fn value_field(ui: &mut egui::Ui, f: &FieldValue, shared: bool) -> Option<f64> {
    let shape = matches!(
        f.field,
        GeometryField::UpperShape | GeometryField::LowerShape
    );
    let (speed, decimals) = if shape {
        (DRAG_FACTOR, FACTOR_DECIMALS)
    } else {
        (DRAG_M, LENGTH_DECIMALS)
    };
    let mut value = f.value;
    let input = DragValue::new(&mut value)
        .range(f.min..=f.max)
        .speed(speed)
        .fixed_decimals(decimals)
        .update_while_editing(!shared);
    let changed = ui
        .add_sized([FIELD_WIDTH_PX, ui.spacing().interact_size.y], input)
        .changed();
    let entered = changed && (!shared || cross_sections::differs(value, f.value, decimals));
    entered.then_some(value)
}

/// Draws a table; returns what was clicked.
fn table(
    ui: &mut egui::Ui,
    project: &Project,
    table: Table,
    selected: Option<&GeometryItem>,
    free: bool,
) -> Option<Action> {
    let mut action = None;
    let items = table.items(project);
    let count = items.len();
    egui::Grid::new(("geometry_table", table.key()))
        .striped(true)
        .show(ui, |ui| {
            ui.weak(match table {
                Table::Frames => tr("Spant"),
                Table::Cutouts => tr("Ausschnitt"),
                _ => "#",
            });
            let fuselage = project.components.fuselage.as_ref();
            let has_sections = matches!(table, Table::Outline(Outline::Side))
                && fuselage.is_some_and(|f| !f.cross_sections.is_empty());
            if has_sections {
                ui.weak(tr("Querschnitt"));
            }
            for &field in table.columns() {
                ui.weak(Table::header(field));
            }
            ui.end_row();
            for (index, item) in items.iter().enumerate() {
                let name = table.row_name(project, index);
                if ui
                    .selectable_label(selected == Some(item), name)
                    .on_hover_text(tr("Klick: in der Zeichnung auswählen"))
                    .clicked()
                {
                    action = Some(Action::Select(item.clone()));
                }
                let values = geometry_edit::fields(project, item);
                let section = has_sections
                    .then(|| cross_sections::station_section_name(project, index))
                    .flatten();
                if has_sections {
                    let text = section.unwrap_or("–");
                    if ui.selectable_label(false, text).clicked() {
                        action = Some(Action::Select(item.clone()));
                    }
                }
                for &field in table.columns() {
                    match values.iter().find(|f| f.field == field) {
                        Some(f) => {
                            let changed = ui
                                .add_enabled_ui(free, |ui| value_field(ui, f, section.is_some()))
                                .inner;
                            if let Some(value) = changed {
                                action = Some(Action::Edit(item.clone(), field, value));
                            }
                        }
                        None if matches!(field, GeometryField::X | GeometryField::Y) => {
                            let position = table.fixed_position(project, index).unwrap_or(0.0);
                            ui.label(format!("{position:.*}", LENGTH_DECIMALS))
                                .on_hover_text(tr("Anfang und Ende bleiben fest"));
                        }
                        None => {
                            ui.weak("–");
                        }
                    }
                }
                ui.add_enabled_ui(free, |ui| {
                    if table.can_add()
                        && index + 1 < count.max(1)
                        && ui
                            .small_button("+")
                            .on_hover_text(tr(
                                "Zeile dahinter einfügen (in der Mitte zur nächsten)",
                            ))
                            .clicked()
                    {
                        action = Some(Action::Add(index));
                    }
                    if table.can_remove(project, index, count)
                        && ui
                            .small_button("−")
                            .on_hover_text(tr("Zeile entfernen"))
                            .clicked()
                    {
                        action = Some(Action::Remove(index));
                    }
                });
                ui.end_row();
            }
        });
    if matches!(table, Table::Cutouts) {
        ui.add_enabled_ui(free, |ui| {
            ui.horizontal(|ui| {
                for (kind, text) in [
                    (CutoutKind::Canopy, tr("Haube hinzufügen")),
                    (CutoutKind::SideOpening, tr("Seitenöffnung hinzufügen")),
                ] {
                    if ui
                        .button(text)
                        .on_hover_text(tr(
                            "im längsten geeigneten freien Spantfeld dieses Rumpfabschnitts außerhalb der Triebwerksverkleidung, ohne Brüstungsgurt",
                        ))
                        .clicked()
                    {
                        action = Some(Action::AddCutout(kind));
                    }
                }
            });
        });
    }
    action
}

/// Applies a click; returns the element to select.
fn apply(app: &mut MulabitApp, table: Table, action: Action) -> Option<GeometryItem> {
    match action {
        Action::Select(item) => Some(item),
        Action::Edit(item, field, value) => {
            app.edit_geometry(&item, field, value);
            Some(item)
        }
        Action::Add(index) => {
            let mut new = None;
            app.edit_project(None, |project| {
                new = table.add(project, index);
                new.is_some()
            });
            new.map(|index| table.item(index))
        }
        Action::AddCutout(kind) => {
            let state = app.project.as_ref()?;
            let (_, segment) = state.active_segment(state.built.input_project())?;
            let range = (segment.x_start_m, segment.x_end_m);
            let mut new = None;
            app.edit_project(None, |project| {
                new = geometry_rows::add_cutout(project, range, kind);
                new.is_some()
            });
            if new.is_none() {
                app.message = Some((
                    tr("Kein freies Spantfeld für einen Ausschnitt in diesem Abschnitt").into(),
                    true,
                ));
            }
            new.map(|index| table.item(index))
        }
        Action::Remove(index) => {
            let removed = app.edit_project(None, |project| table.remove(project, index));
            if !removed {
                app.message = Some((
                    tr("Zeile nicht entfernt: das Projekt wäre danach ungültig").into(),
                    true,
                ));
            }
            None
        }
    }
}

/// The station table of a planform; returns the element to select.
pub fn planform(
    app: &mut MulabitApp,
    ui: &mut egui::Ui,
    component: &str,
    selected: Option<&GeometryItem>,
) -> Option<Option<GeometryItem>> {
    tables(
        app,
        ui,
        &[(tr("Grundriss-Stationen"), Table::Planform(component))],
        selected,
    )
}

/// The outline tables, frames and cutouts of the fuselage; returns the element
/// to select.
pub fn fuselage(
    app: &mut MulabitApp,
    ui: &mut egui::Ui,
    selected: Option<&GeometryItem>,
) -> Option<Option<GeometryItem>> {
    tables(
        app,
        ui,
        &[
            (tr("Umriss: Draufsicht"), Table::Outline(Outline::Top)),
            (tr("Umriss: Seitenansicht"), Table::Outline(Outline::Side)),
            (tr("Spante"), Table::Frames),
            (tr("Ausschnitte"), Table::Cutouts),
        ],
        selected,
    )
}

/// Collapsed tables with a heading each; Some(selection) after a click.
fn tables(
    app: &mut MulabitApp,
    ui: &mut egui::Ui,
    list: &[(&str, Table)],
    selected: Option<&GeometryItem>,
) -> Option<Option<GeometryItem>> {
    let project = super::geometry_editor::edited(app)?;
    let free = app.project_locked().is_none();
    let mut clicked = None;
    // ids of their own: a line that appears above with the first change must
    // not end the dragging of a number
    let builder = egui::UiBuilder::new().scope_id(egui::Id::unique("geometry_tables"));
    ui.scope_builder(builder, |ui| {
        for (heading, t) in list {
            egui::collapsing_header::CollapsingState::load_with_default_open(
                ui.ctx(),
                header_id(t.key()),
                false,
            )
            .show_header(ui, |ui| ui.strong(*heading))
            .body(|ui| {
                egui::ScrollArea::horizontal()
                    .id_salt(("geometry_tables_scroll", t.key()))
                    .show(ui, |ui| {
                        if let Some(action) = table(ui, project, *t, selected, free) {
                            clicked = Some((*t, action));
                        }
                    });
            });
        }
    });
    let (t, action) = clicked?;
    let is_plain = matches!(action, Action::Select(_) | Action::Edit(..));
    if !is_plain && app.edit_scope.is_open() {
        // a click that completed an entry: its question comes first, for the
        // station by its present number
        return None;
    }
    Some(apply(app, t, action))
}
