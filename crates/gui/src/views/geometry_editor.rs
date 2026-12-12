//! Editing the geometry of a project: nothing is shown until an element of
//! the drawing (rib, web, planform station, frame, cutout) is clicked; then
//! its few values appear beside the drawing. Undo, computation and saving:
//! [`super::project_editor`].

use super::geometry_drag::Mapping;
use super::project_editor::{command_bar, margins};
use super::status_critical;
use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::trf;
use egui::DragValue;
use egui_plot::{Line, LineStyle, Plot, PlotPoints};
use mulabit_core::consts::PERCENT_PER_UNIT;
use mulabit_core::project::geometry_drag::{self, Plane};
use mulabit_core::project::geometry_edit::{self, FieldValue, GeometryField, GeometryItem};
use mulabit_core::project::{self, fuel, ControlSurface, FuelTank, Project};

/// Change per pixel while dragging a length [m] and a chord position [%].
const DRAG_M: f64 = 0.002;
const DRAG_PCT: f64 = 0.05;
/// Change of the fuel density per pixel [kg/m^3].
const DRAG_DENSITY: f64 = 1.0;
/// Change of the capacity per pixel [kg].
const DRAG_MASS: f64 = 0.5;
/// Change of a shape factor per pixel.
const DRAG_FACTOR: f64 = 0.002;
/// Height of the drawing of the cross section [px].
const SECTION_HEIGHT_PX: f32 = 240.0;
/// Litres per cubic metre.
const LITRES_PER_M3: f64 = 1000.0;

/// Owner key of the open deck if its geometry can be edited: a wing, tail
/// or fuselage deck of a project that was not changed as text.
pub fn editable_component(app: &MulabitApp) -> Option<String> {
    if app.document.dirty || app.document.path.is_some() {
        return None;
    }
    app.project.as_ref()?.active_owner()
}

/// The project with the changes, for the drawings.
pub fn edited(app: &MulabitApp) -> Option<&Project> {
    app.project.as_ref().map(|p| p.built.input_project())
}

impl MulabitApp {
    /// Sets one value of an element of the opened project.
    pub fn edit_geometry(&mut self, item: &GeometryItem, field: GeometryField, value: f64) {
        self.edit_project(Some(format!("{item:?} {field:?}")), |project| {
            geometry_edit::set(project, item, field, value)
        });
    }
}

fn field_label(field: GeometryField) -> &'static str {
    match field {
        GeometryField::Y => tr("Station y"),
        GeometryField::Chord => tr("Flächentiefe"),
        GeometryField::LeadingEdge => tr("Vorderkante x"),
        GeometryField::WebChordPct => tr("Lage in der Tiefe"),
        GeometryField::WebX => tr("Abstand von der Vorderkante"),
        GeometryField::X => tr("Station x"),
        GeometryField::XStart => tr("Vorn x"),
        GeometryField::XEnd => tr("Hinten x"),
        GeometryField::Sill => tr("Brüstung z"),
        GeometryField::UpperEdge => tr("Oberkante z"),
        GeometryField::YStart => tr("Innen y"),
        GeometryField::YEnd => tr("Außen y"),
        GeometryField::SurfaceChordPct => tr("Rudertiefe"),
        GeometryField::InnerChord => tr("Rudertiefe innen"),
        GeometryField::OuterChord => tr("Rudertiefe außen"),
        GeometryField::HalfWidth => tr("Halbe Breite"),
        GeometryField::AxisZ => tr("Achse z"),
        GeometryField::Upper => tr("Höhe über der Achse"),
        GeometryField::Lower => tr("Höhe unter der Achse"),
        GeometryField::UpperShape => tr("Form oben"),
        GeometryField::LowerShape => tr("Form unten"),
        GeometryField::TankStart => tr("Tank innen y"),
        GeometryField::TankEnd => tr("Tank außen y"),
        GeometryField::Capacity => tr("Fassungsvermögen je Seite"),
        GeometryField::VolumeUsePct => tr("Volumenausnutzung"),
        GeometryField::FuelDensity => tr("Kraftstoffdichte"),
    }
}

/// Explanation of a value that is not obvious.
fn field_hint(field: GeometryField) -> Option<&'static str> {
    Some(match field {
        GeometryField::LeadingEdge => tr("hinter der Vorderkante an der Wurzel"),
        GeometryField::WebChordPct => tr(
            "Gurtstreifen und Anschlussspant gehen mit.",
        ),
        GeometryField::WebX => tr(
            "am innersten Schnitt; der Steg wird über die ganze Spannweite parallel verschoben, Gurtstreifen und Anschlussspant gehen mit",
        ),
        GeometryField::Sill | GeometryField::UpperEdge | GeometryField::AxisZ => {
            tr("Höhe im Flugzeugsystem")
        }
        GeometryField::YStart | GeometryField::YEnd => {
            tr("Ein Lager an diesem Ende geht mit, samt seiner Rippe.")
        }
        GeometryField::VolumeUsePct => {
            tr("Anteil am Volumen zwischen den Wänden innerhalb der Außenkontur; der Rest ist Haut, Rippen, Dehnungsraum und nicht ausfliegbarer Kraftstoff")
        }
        GeometryField::FuelDensity => tr("gilt für alle Tanks"),
        GeometryField::UpperShape | GeometryField::LowerShape => tr(
            "1 = Ellipse, größer = vollere Ecken (1,41 ≈ Rechteck); ohne Eingabe gilt der Wert des Strukturbereichs",
        ),
        _ => return None,
    })
}

fn surface_name(surface: &ControlSurface) -> String {
    let name = surface.label.as_ref().unwrap_or(&surface.name);
    trf!("Ruder {name}", "Control surface {name}")
}

/// Name of a tank: its label or its number.
pub fn tank_name(tank: &FuelTank, index: usize) -> String {
    match &tank.label {
        Some(label) => trf!("Tank: {label}", "Tank: {label}"),
        None => trf!("Tank {}", "Tank {}", index + 1),
    }
}

/// Volume and fuel of a tank, one side; None without walls.
pub fn tank_text(project: &Project, tank: &FuelTank) -> Option<String> {
    let litres = LITRES_PER_M3 * fuel::volume_m3(project, tank)?;
    let mut text = trf!(
        "{litres:.0} l zwischen den Wänden je Seite",
        "{litres:.0} l between the walls per side"
    );
    if let (Some(share), Some(mass)) = (
        fuel::volume_use(project, tank),
        fuel::capacity_kg(project, tank),
    ) {
        text.push_str(&trf!(
            "\n{:.0} l Kraftstoff ({:.0} %) = {mass:.1} kg",
            "\n{:.0} l of fuel ({:.0} %) = {mass:.1} kg",
            litres * share,
            PERCENT_PER_UNIT * share
        ));
    }
    Some(text)
}

/// Name of an element; None if it does not exist.
pub fn title(project: &Project, item: &GeometryItem) -> Option<String> {
    let c = &project.components;
    let named = |kind: &str, label: Option<&String>, name: &str| {
        let name = label.map_or(name, |l| l.as_str());
        if name.is_empty() {
            kind.to_string()
        } else {
            format!("{kind} {name}")
        }
    };
    Some(match item {
        GeometryItem::Rib { component, index } => {
            let rib = geometry_edit::ribs(project, component).get(*index)?;
            match &rib.label {
                Some(label) => trf!("Rippe: {label}", "Rib: {label}"),
                None => trf!("Rippe {}", "Rib {}", index + 1),
            }
        }
        GeometryItem::Station { component, index } => {
            let count = geometry_edit::stations(project, component).len();
            match index {
                0 => tr("Grundriss: Wurzel").into(),
                k if k + 1 == count => tr("Grundriss: Spitze").into(),
                k => trf!("Grundriss: Knick {k}", "Planform: kink {k}"),
            }
        }
        GeometryItem::Web { number, .. } => trf!("Steg {number}", "Web {number}"),
        GeometryItem::Frame { index } => {
            let frame = c.fuselage.as_ref()?.frames.get(*index)?;
            named(tr("Spant"), frame.label.as_ref(), &frame.name)
        }
        GeometryItem::Cutout { index } => {
            let cutout = c.fuselage.as_ref()?.cutouts.get(*index)?;
            named(tr("Ausschnitt"), cutout.label.as_ref(), &cutout.name)
        }
        GeometryItem::ControlSurface { component, index } => {
            surface_name(geometry_edit::control_surfaces(project, component).get(*index)?)
        }
        GeometryItem::Support {
            component,
            surface,
            index,
        } => {
            let surface = geometry_edit::control_surfaces(project, component).get(*surface)?;
            surface.hinges.get(*index)?;
            trf!(
                "{}: Lager {}",
                "{}: support {}",
                surface_name(surface),
                index + 1
            )
        }
        GeometryItem::Tank { index } => tank_name(c.wing.fuel_tanks.get(*index)?, *index),
        GeometryItem::HalfWidth { index } => {
            c.fuselage.as_ref()?.half_width.get(*index)?;
            tr("Rumpfumriss: Draufsicht").into()
        }
        GeometryItem::Height { index } => {
            c.fuselage.as_ref()?.height.get(*index)?;
            tr("Rumpfumriss: Seitenansicht").into()
        }
    })
}

/// The values of the element; returns the change made in this frame.
fn values(ui: &mut egui::Ui, list: &[FieldValue]) -> Option<(GeometryField, f64)> {
    let mut edit = None;
    egui::Grid::new("geometry_editor_values").show(ui, |ui| {
        for f in list {
            let label = ui.label(field_label(f.field));
            if let Some(hint) = field_hint(f.field) {
                label.on_hover_text(hint);
            }
            let percent = matches!(
                f.field,
                GeometryField::WebChordPct
                    | GeometryField::SurfaceChordPct
                    | GeometryField::VolumeUsePct
            );
            let (speed, decimals, unit) = match f.field {
                _ if percent => (DRAG_PCT, 1, " %"),
                GeometryField::UpperShape | GeometryField::LowerShape => (DRAG_FACTOR, 3, ""),
                GeometryField::FuelDensity => (DRAG_DENSITY, 0, " kg/m³"),
                GeometryField::Capacity => (DRAG_MASS, 1, " kg"),
                _ => (DRAG_M, 3, " m"),
            };
            let mut value = f.value;
            let input = DragValue::new(&mut value)
                .range(f.min..=f.max)
                .speed(speed)
                .fixed_decimals(decimals)
                .suffix(unit);
            if ui.add(input).changed() {
                edit = Some((f.field, value));
            }
            ui.end_row();
        }
    });
    edit
}

/// What a click on a button of an element asks for.
enum Command {
    AddRib,
    RemoveRib,
    /// Wet zone ahead of (true) or behind a web.
    AddTank(bool),
    RemoveTank,
}

/// The element to select after a command; `Nothing` after removing one.
pub enum NewSelection {
    Nothing,
    Rib(usize),
    Tank(usize),
}

/// The editor beside a drawing: values of the selected element, and once
/// something is changed the commands and the margins of `component`.
/// Returns what to select instead after adding or removing an element.
pub fn show(
    app: &mut MulabitApp,
    ui: &mut egui::Ui,
    component: &str,
    item: Option<&GeometryItem>,
) -> Option<NewSelection> {
    if let Some(GeometryItem::Height { index }) = item {
        section_drawing(app, ui, *index);
    }
    let project = edited(app)?;
    let selected = item.and_then(|item| Some((item, title(project, item)?)));
    if selected.is_none() && !app.project_editor.active() {
        ui.weak(tr("Element anklicken: Geometrie bearbeiten"));
        return None;
    }
    let free = app.project_locked().is_none();
    let mut edit = None;
    let mut command = None;
    if let Some((item, title)) = &selected {
        ui.strong(title);
        ui.add_enabled_ui(free, |ui| {
            edit = values(ui, &geometry_edit::fields(project, item));
            if let GeometryItem::Rib { .. } = item {
                ui.horizontal(|ui| {
                    if ui
                        .button(tr("Rippe hinzufügen"))
                        .on_hover_text(tr("in der Mitte zur nächsten Rippe außen"))
                        .clicked()
                    {
                        command = Some(Command::AddRib);
                    }
                    if ui.button(tr("Entfernen")).clicked() {
                        command = Some(Command::RemoveRib);
                    }
                });
            }
            match item {
                GeometryItem::Web { component, number } if component == "wing" => {
                    ui.horizontal(|ui| {
                        for (ahead, text) in
                            [(true, tr("Nasszone davor")), (false, tr("Nasszone dahinter"))]
                        {
                            let possible =
                                geometry_edit::can_add_wet_zone(project, *number, ahead);
                            if ui
                                .add_enabled(possible, egui::Button::new(text))
                                .on_hover_text(tr("Den Bereich bis zum nächsten Steg zum Tank erklären; Volumen, Fassungsvermögen und Ballast folgen daraus."))
                                .clicked()
                            {
                                command = Some(Command::AddTank(ahead));
                            }
                        }
                    });
                }
                GeometryItem::Tank { index } => {
                    let tanks = &project.components.wing.fuel_tanks;
                    if let Some(text) = tanks.get(*index).and_then(|t| tank_text(project, t)) {
                        ui.label(text);
                    }
                    if ui.button(tr("Tank entfernen")).clicked() {
                        command = Some(Command::RemoveTank);
                    }
                }
                _ => {}
            }
        });
    }
    if app.project_editor.active() {
        let problems = if app.project_editor.outdated {
            project::validate(project)
        } else {
            Vec::new()
        };
        for problem in &problems {
            ui.colored_label(status_critical(ui.visuals().dark_mode), problem.to_string());
        }
        command_bar(app, ui, problems.is_empty());
        margins(app, ui, component);
    } else if let Some(reason) = app.project_locked() {
        ui.colored_label(super::status_warning(ui.visuals().dark_mode), reason);
    }
    ui.add_space(6.0);
    let (item, _) = selected?;
    if let Some((field, value)) = edit {
        app.edit_geometry(item, field, value);
    }
    let mut new = None;
    let edit = |app: &mut MulabitApp, change: &mut dyn FnMut(&mut Project) -> bool| {
        app.edit_project(None, |project| change(project))
    };
    match (command?, item) {
        (Command::AddRib, GeometryItem::Rib { component, index }) => {
            edit(app, &mut |project| {
                new = geometry_edit::add_rib(project, component, *index);
                new.is_some()
            });
            new.map(NewSelection::Rib)
        }
        (Command::RemoveRib, GeometryItem::Rib { component, index }) => edit(app, &mut |project| {
            geometry_edit::remove_rib(project, component, *index)
        })
        .then_some(NewSelection::Nothing),
        (Command::AddTank(ahead), GeometryItem::Web { number, .. }) => {
            edit(app, &mut |project| {
                new = geometry_edit::add_wet_zone(project, *number, ahead);
                new.is_some()
            });
            new.map(NewSelection::Tank)
        }
        (Command::RemoveTank, GeometryItem::Tank { index }) => edit(app, &mut |project| {
            geometry_edit::remove_tank(project, *index)
        })
        .then_some(NewSelection::Nothing),
        _ => None,
    }
}

/// The cross section at point `index` of the side outline: contour, grips
/// for the half width, the heights, the axis and both shape factors, and
/// its dimensions.
fn section_drawing(app: &mut MulabitApp, ui: &mut egui::Ui, index: usize) {
    let Some(project) = edited(app) else {
        return;
    };
    let (Some(contour), Some(values)) = (
        geometry_drag::section_contour(project, index),
        geometry_drag::section_values(project, index),
    ) else {
        return;
    };
    ui.strong(trf!(
        "Querschnitt bei x = {:.3} m",
        "Cross section at x = {:.3} m",
        values.x_m
    ));
    ui.weak(tr("Punkte ziehen oder Maß anklicken"));
    let drag_id = egui::Id::unique(("querschnitt_drag", index));
    let text_color = ui.visuals().text_color();
    let weak_color = ui.visuals().weak_text_color();
    let pan = super::geometry_drag::pan_allowed(ui, drag_id);
    let axis = values.axis_z_m;
    let size = values.half_width_m.max(values.upper_m).max(values.lower_m);
    let response = Plot::new(("querschnitt", index))
        .data_aspect(1.0)
        .height(SECTION_HEIGHT_PX)
        .allow_drag(pan)
        .allow_scroll(false)
        .show_x(false)
        .show_y(false)
        .include_x(-1.3 * size)
        .include_x(1.3 * size)
        .include_y(axis - 1.3 * size)
        .include_y(axis + 1.3 * size)
        .x_axis_label("y [m]")
        .y_axis_label("z [m]")
        .show(ui, |plot_ui| {
            plot_ui.line(
                Line::new(tr("Kontur"), PlotPoints::new(contour))
                    .color(text_color)
                    .width(2.0)
                    .allow_hover(false),
            );
            plot_ui.line(
                Line::new(
                    tr("Achse"),
                    PlotPoints::new(vec![
                        [-values.half_width_m, axis],
                        [values.half_width_m, axis],
                    ]),
                )
                .color(weak_color)
                .style(LineStyle::dashed_dense())
                .width(1.0)
                .allow_hover(false),
            );
        });
    let item = GeometryItem::Height { index };
    super::geometry_drag::dimensions(
        app,
        ui,
        drag_id,
        &response,
        Some(&item),
        &[Plane::FuselageSection],
        Mapping::Section,
    );
    super::geometry_drag::section_grips(app, ui, drag_id, &response, index);
}
