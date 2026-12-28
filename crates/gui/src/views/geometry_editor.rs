//! Editing the geometry of a project: nothing is shown until an element of
//! the drawing (rib, web, planform station, frame, cutout) is clicked; then
//! its few values appear beside the drawing. Undo, computation and saving:
//! [`super::project_editor`].

use super::geometry_drag::Mapping;
use super::project_editor::{command_bar, margins};
use super::status_critical;
use super::{cap_profiles, cross_sections};
use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::trf;
use egui::DragValue;
use egui_plot::{Line, LineStyle, Plot, PlotPoints};
use mulabit_core::consts::PERCENT_PER_UNIT;
use mulabit_core::project::carry_through;
use mulabit_core::project::cross_section_edit::{self, StationChange};
use mulabit_core::project::definition_edit::{self, Place};
use mulabit_core::project::fuselage_segments::CARRY_THROUGH_SEGMENT_NAME;
use mulabit_core::project::geometry_drag::{self, Plane};
use mulabit_core::project::geometry_edit::{self, FieldValue, GeometryField, GeometryItem};
use mulabit_core::project::geometry_rows;
use mulabit_core::project::{
    self, fuel, ControlSurface, FramePurpose, FuelTank, ParentComponent, Project,
};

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
/// Width of a drop-down for a definition [px].
const REFERENCE_WIDTH_PX: f32 = 200.0;
/// Key of the heading of the assignments of the fuselage
/// ([`super::geometry_tables::header_id`]).
pub const ASSIGNMENTS_KEY: &str = "assignments";
/// The purposes of a frame, in the order of the drop-down.
const FRAME_PURPOSES: [FramePurpose; 6] = [
    FramePurpose::Firewall,
    FramePurpose::EngineMount,
    FramePurpose::SparAttachment,
    FramePurpose::Gear,
    FramePurpose::TailAttachment,
    FramePurpose::Other,
];

/// Owner key of the open deck if its geometry can be edited: a wing, tail
/// or fuselage deck of a project that was not changed as text.
pub fn editable_component(app: &MulabitApp) -> Option<String> {
    if app.document.dirty || app.document.path.is_some() {
        return None;
    }
    app.project.as_ref()?.active_owner()
}

/// The project with the changes, also those that wait for the answer of
/// [`super::edit_scope`], for the drawings.
pub fn edited(app: &MulabitApp) -> Option<&Project> {
    let project = app.project.as_ref()?.built.input_project();
    Some(app.edit_scope.preview().unwrap_or(project))
}

impl MulabitApp {
    /// Sets one value of an element of the opened project; at a station with
    /// a shared cross section the dialog can ask first.
    pub fn edit_geometry(&mut self, item: &GeometryItem, field: GeometryField, value: f64) {
        let key = Some(format!("{item:?} {field:?}"));
        if let GeometryItem::Height { index } = item {
            self.edit_station(*index, key, StationChange::Value { field, value });
            return;
        }
        self.edit_project(key, |project| {
            geometry_edit::set(project, item, field, value)
        });
    }
}

pub fn field_label(field: GeometryField) -> &'static str {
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
pub fn field_hint(field: GeometryField) -> Option<&'static str> {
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

/// Does the value belong to the cross section of a fuselage station?
fn is_section_value(field: GeometryField) -> bool {
    cross_section_edit::value_range(field).is_some()
}

/// The values of the element; returns the change made in this frame.
/// `section`: name of the cross section the sizes come from.
fn values(
    ui: &mut egui::Ui,
    list: &[FieldValue],
    section: Option<&str>,
) -> Option<(GeometryField, f64)> {
    let mut edit = None;
    egui::Grid::new("geometry_editor_values").show(ui, |ui| {
        for f in list {
            let mut label = ui.label(field_label(f.field));
            if let Some(hint) = field_hint(f.field) {
                label = label.on_hover_text(hint);
            }
            if let Some(name) = section.filter(|_| is_section_value(f.field)) {
                label.on_hover_text(cross_sections::hover_text(name));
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
                .suffix(unit)
                // a question for the scope comes after the entry
                .update_while_editing(section.is_none());
            let entered = ui.add(input).changed()
                && (section.is_none() || cross_sections::differs(value, f.value, decimals));
            if entered {
                edit = Some((f.field, value));
            }
            ui.end_row();
        }
    });
    edit
}

/// What a place without a name means.
fn empty_choice(project: &Project, place: &Place) -> String {
    match place {
        Place::BulkheadStack { .. } => tr("keiner (nicht nachgewiesen)").into(),
        Place::WindowPosts => tr("keine (Pfosten tragen nichts)").into(),
        Place::CarryThroughFloor => {
            let mut wing = project.components.wing.clone();
            if let Some(block) = &mut wing.carry_through {
                block.floor_stack = None;
            }
            match carry_through::floor_stack(&wing) {
                Some(name) => trf!("automatisch ({name})", "automatic ({name})"),
                None => tr("automatisch").into(),
            }
        }
        _ => "–".into(),
    }
}

/// A name in the drop-down; frames as in the drawing, with their station.
fn choice_text(project: &Project, place: &Place, name: &str) -> String {
    if !matches!(place, Place::BulkheadFrame { .. }) {
        return name.to_string();
    }
    let mut frames = project.components.fuselage.iter().flat_map(|f| &f.frames);
    frames.find(|f| f.name == name).map_or_else(
        || name.to_string(),
        |f| {
            let label = f.label.as_ref().unwrap_or(&f.name);
            format!("{label}, x = {:.3} m", f.x_m)
        },
    )
}

/// The definition a place refers to, as a drop-down; Some after a choice of
/// another one, Some(None): the place becomes empty.
fn reference_combo(ui: &mut egui::Ui, project: &Project, place: &Place) -> Option<Option<String>> {
    let current = definition_edit::current(project, place);
    let mut chosen = None;
    let selected = match &current {
        Some(name) => choice_text(project, place, name),
        None => empty_choice(project, place),
    };
    egui::ComboBox::from_id_salt(("reference", format!("{place:?}")))
        .width(REFERENCE_WIDTH_PX)
        .selected_text(selected)
        .show_ui(ui, |ui| {
            if definition_edit::is_optional(place) {
                let text = empty_choice(project, place);
                if ui.selectable_label(current.is_none(), text).clicked() {
                    chosen = Some(None);
                }
            }
            let mut names = definition_edit::choices(project, place);
            // a name that could not be chosen here is shown all the same
            if let Some(name) = current.as_ref().filter(|n| !names.contains(n)) {
                names.insert(0, name.clone());
            }
            for name in names {
                let same = current.as_ref() == Some(&name);
                let text = choice_text(project, place, &name);
                if ui.selectable_label(same, text).clicked() {
                    chosen = Some(Some(name));
                }
            }
        });
    chosen.filter(|name| *name != current)
}

/// The purpose of a frame as a drop-down; Some after a choice of another one.
fn purpose_combo(ui: &mut egui::Ui, current: FramePurpose) -> Option<FramePurpose> {
    let mut purpose = current;
    egui::ComboBox::from_id_salt("frame_purpose")
        .width(REFERENCE_WIDTH_PX)
        .selected_text(tr(current.label()))
        .show_ui(ui, |ui| {
            for other in FRAME_PURPOSES {
                ui.selectable_value(&mut purpose, other, tr(other.label()));
            }
        });
    (purpose != current).then_some(purpose)
}

/// The definition an element itself refers to, with its label: the airfoil
/// of a control surface. The profile of a sill longeron:
/// [`super::cap_profiles`].
fn element_reference(project: &Project, item: &GeometryItem) -> Option<(&'static str, Place)> {
    match item {
        GeometryItem::ControlSurface { component, index } => {
            let surfaces = geometry_edit::control_surfaces(project, component);
            surfaces.get(*index)?.section.as_ref()?;
            let parents = [
                ParentComponent::Wing,
                ParentComponent::HorizontalTail,
                ParentComponent::VerticalTail,
            ];
            let place = Place::ControlSurfaceSection {
                component: parents.into_iter().find(|p| p.key() == component)?,
                index: *index,
            };
            Some((tr("Profil"), place))
        }
        _ => None,
    }
}

/// The assignments of the fuselage that belong to no element of the drawing.
fn fuselage_places(project: &Project) -> Vec<Place> {
    let mut places = Vec::new();
    let Some(fuselage) = &project.components.fuselage else {
        return places;
    };
    if fuselage.pressurization.is_some() {
        for aft in [false, true] {
            places.push(Place::BulkheadFrame { aft });
            places.push(Place::BulkheadStack { aft });
        }
    }
    let has_side_opening = fuselage.cutouts.iter().any(|c| c.z_below_m.is_some());
    if has_side_opening || fuselage.window_posts.is_some() {
        places.push(Place::WindowPosts);
    }
    let mut segments = fuselage.segments.iter();
    if segments.any(|s| s.name == CARRY_THROUGH_SEGMENT_NAME)
        || definition_edit::current(project, &Place::CarryThroughFloor).is_some()
    {
        places.push(Place::CarryThroughFloor);
    }
    places
}

/// Label of a row of the assignments.
fn assignment_label(project: &Project, place: &Place) -> String {
    let label = super::definitions::place_label(project, place);
    match place {
        Place::BulkheadFrame { .. } => format!("{label}: {}", tr("Spant")),
        Place::BulkheadStack { .. } => format!("{label}: {}", tr("Stapel")),
        _ => label,
    }
}

/// Collapsed section "Zuweisungen" of the fuselage: what the pressure
/// bulkheads, the window posts and the floor over the wing box refer to.
pub fn assignments(app: &mut MulabitApp, ui: &mut egui::Ui) {
    let Some(project) = edited(app) else { return };
    let places = fuselage_places(project);
    if places.is_empty() {
        return;
    }
    let free = app.project_locked().is_none();
    let mut change = None;
    egui::collapsing_header::CollapsingState::load_with_default_open(
        ui.ctx(),
        super::geometry_tables::header_id(ASSIGNMENTS_KEY),
        false,
    )
    .show_header(ui, |ui| ui.strong(tr("Zuweisungen")))
    .body(|ui| {
        ui.add_enabled_ui(free, |ui| {
            egui::Grid::new("fuselage_assignments").show(ui, |ui| {
                for place in &places {
                    ui.label(assignment_label(project, place));
                    if let Some(name) = reference_combo(ui, project, place) {
                        change = Some((place.clone(), name));
                    }
                    ui.end_row();
                }
            });
        });
    });
    if let Some((place, name)) = change {
        assign(app, &place, name.as_deref());
    }
}

/// Assigns a definition to a place, one step of its own.
fn assign(app: &mut MulabitApp, place: &Place, name: Option<&str>) {
    app.edit_project(None, |project| {
        definition_edit::assign(project, place, name)
    });
}

/// What a click on a button or a choice of an element asks for.
enum Command {
    AddRib,
    RemoveRib,
    /// Wet zone ahead of (true) or behind a web.
    AddTank(bool),
    RemoveTank,
    RemoveCutout,
    SetPurpose(FramePurpose),
    /// Another definition for a place, None: none.
    Assign(Place, Option<String>),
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
    if is_fuselage(component) {
        app.select_element(&element(item));
    }
    if let Some(GeometryItem::Height { index }) = item {
        section_heading(app, ui, *index);
        cross_sections::station_choice(app, ui, *index);
        section_drawing(app, ui, *index);
    }
    let project = edited(app)?;
    let section = match item {
        Some(GeometryItem::Height { index }) => {
            cross_sections::station_section_name(project, *index)
        }
        _ => None,
    };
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
            edit = values(ui, &geometry_edit::fields(project, item), section);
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
                GeometryItem::Cutout { .. } => {
                    let button = ui.button(tr("Ausschnitt entfernen"));
                    if button.clicked() {
                        command = Some(Command::RemoveCutout);
                    }
                }
                GeometryItem::Frame { index } => {
                    let mut frames = project.components.fuselage.iter().flat_map(|f| &f.frames);
                    if let Some(frame) = frames.nth(*index) {
                        ui.horizontal(|ui| {
                            ui.label(tr("Zweck"));
                            command = purpose_combo(ui, frame.purpose).map(Command::SetPurpose);
                        });
                    }
                }
                _ => {}
            }
            if let Some((label, place)) = element_reference(project, item) {
                ui.horizontal(|ui| {
                    ui.label(label);
                    if let Some(name) = reference_combo(ui, project, &place) {
                        command = Some(Command::Assign(place, name));
                    }
                });
            }
        });
    }
    if let Some(GeometryItem::Cutout { index }) = item {
        cap_profiles::at_sill(app, ui, *index);
    }
    if let Some(GeometryItem::Frame { index }) = item {
        cap_profiles::at_frame(app, ui, *index);
    }
    let project = edited(app)?;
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
    if app.edit_scope.is_open() {
        // an entry that waits for the answer comes first
        return None;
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
        (Command::RemoveCutout, GeometryItem::Cutout { index }) => edit(app, &mut |project| {
            geometry_rows::remove_cutout(project, *index)
        })
        .then_some(NewSelection::Nothing),
        (Command::SetPurpose(purpose), GeometryItem::Frame { index }) => {
            edit(app, &mut |project| {
                geometry_rows::set_frame_purpose(project, *index, purpose)
            });
            None
        }
        (Command::Assign(place, name), _) => {
            assign(app, &place, name.as_deref());
            None
        }
        _ => None,
    }
}

/// Is the open deck one of the fuselage?
fn is_fuselage(component: &str) -> bool {
    component.split('/').next() == Some("fuselage")
}

/// The selected element of the fuselage for [`super::edit_scope`]: an answer
/// holds while it stays selected.
fn element(item: Option<&GeometryItem>) -> String {
    match item {
        Some(GeometryItem::Height { index }) => cross_sections::station_element(*index),
        Some(GeometryItem::Cutout { index }) => cap_profiles::sill_element(*index),
        Some(GeometryItem::Frame { index }) => cap_profiles::frame_element(*index),
        Some(item) => format!("fuselage/{item:?}"),
        None => "fuselage".into(),
    }
}

fn section_heading(app: &MulabitApp, ui: &mut egui::Ui, index: usize) {
    let station = edited(app).and_then(|p| geometry_drag::section_values(p, index));
    if let Some(station) = station {
        ui.strong(trf!(
            "Querschnitt bei x = {:.3} m",
            "Cross section at x = {:.3} m",
            station.x_m
        ));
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
