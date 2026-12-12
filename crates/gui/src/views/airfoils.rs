//! Airfoils of the project: the contour at the stations of the surfaces, the
//! airfoil of a station, new airfoils (NACA four-digit, coordinate file) and
//! the polars (lift, moment, drag) without and with a deflected plain flap
//! ([`mulabit_core::aero::polar`]). A polar is computed on request; every
//! computed polar of the project is listed and the ticked ones are drawn.
//! A split airfoil shows its main element and extended flap and has their
//! polar.
//! Angles without a reliable state are drawn as crosses beside the line.

use crate::app::MulabitApp;
use crate::background;
use crate::i18n::tr;
use crate::trf;
use egui_plot::{Legend, Line, LineStyle, MarkerShape, Plot, PlotPoints, Points};
use mulabit_core::aero::polar::cache::{self, Coefficients};
use mulabit_core::aero::polar::{self, Contour, Flap, Flow};
use mulabit_core::project::airfoil_files;
use mulabit_core::project::airfoils::{self, thickness_ratio, Use};
use mulabit_core::project::section_values;
use mulabit_core::project::{Airfoil, AirfoilStation, ParentComponent, Project};
use std::path::Path;
use std::sync::mpsc::{Receiver, TryRecvError};

/// Angles of attack of the polars [deg].
const ANGLES_DEG: std::ops::RangeInclusive<i32> = -8..=16;
/// Threads of one polar [-].
const THREADS: usize = 4;
/// Reynolds number without a speed VC in the project [-].
const DEFAULT_REYNOLDS: f64 = 3e6;
/// Limits of the Reynolds number field [millions].
const REYNOLDS_RANGE: std::ops::RangeInclusive<f64> = 0.1..=200.0;
/// Hinge line shown first [chord].
const DEFAULT_HINGE: f64 = 0.75;
/// Largest deflection offered [deg]: above it the solver is mostly not
/// reliable.
const LARGEST_DEFLECTION_DEG: f64 = 25.0;
/// Height of the contour plot relative to the page [-].
const CONTOUR_SHARE: f32 = 0.35;
/// Span distance of a new station behind the last one [m].
const NEW_STATION_STEP_M: f64 = 0.5;
/// Smallest distance of two stations [m].
const STATION_GAP_M: f64 = 0.001;
/// Limits of the thickness field [%].
const THICKNESS_RANGE_PCT: std::ops::RangeInclusive<f64> = 1.0..=40.0;

/// One polar: section (key of [`cache::elements_key`]), flow and flap.
#[derive(Clone, Copy, Debug, PartialEq)]
struct PolarId {
    contour: u64,
    reynolds: f64,
    mach: f64,
    flap: Option<Flap>,
}

/// A drawn polar: legend, colour, states by angle of attack [deg].
type Curve = (String, egui::Color32, Vec<(f64, Coefficients)>);

/// State of the page.
pub struct State {
    /// Index of the shown station.
    pub station: usize,
    /// Entered Reynolds number; None: that of the station at VC.
    reynolds: Option<f64>,
    pub hinge: f64,
    pub deflection_deg: f64,
    /// The button "Polare rechnen" was pressed.
    pub compute: bool,
    running: Option<(PolarId, Receiver<Result<(), String>>)>,
    /// Why the last polar has no result.
    failed: Option<String>,
    /// Polars drawn in the plots.
    ticked: Vec<PolarId>,
    /// Designation typed for a new NACA section.
    naca: String,
}

impl Default for State {
    fn default() -> State {
        State {
            station: 0,
            reynolds: None,
            hinge: DEFAULT_HINGE,
            deflection_deg: 0.0,
            compute: false,
            running: None,
            failed: None,
            ticked: Vec::new(),
            naca: "2412".into(),
        }
    }
}

/// Solves the polar of a section (one contour or the elements of a split
/// airfoil) into the kept polars; the threads share the angles.
fn solve(elements: &[Contour], id: PolarId) -> Result<(), String> {
    let flow = Flow {
        reynolds: id.reynolds,
        mach: id.mach,
    };
    let angles: Vec<f64> = ANGLES_DEG.map(f64::from).collect();
    let solver = polar::solver();
    let one = |alpha: f64| match elements {
        [contour] => cache::coefficients(solver, contour, id.flap, &[alpha], flow).is_ok(),
        _ => cache::element_coefficients(solver, elements, &[alpha], flow).is_ok(),
    };
    let solved = std::thread::scope(|scope| {
        let parts: Vec<_> = angles
            .chunks(angles.len().div_ceil(THREADS))
            .map(|part| scope.spawn(move || part.iter().filter(|a| one(**a)).count()))
            .collect();
        parts
            .into_iter()
            .map(|h| h.join().unwrap_or(0))
            .sum::<usize>()
    });
    if solved == 0 {
        return Err(polar::PolarError("no lift curve".into()).to_string());
    }
    Ok(())
}

impl State {
    /// Takes a finished polar (ticked for the plots) and starts the one asked
    /// for.
    fn update(&mut self, asked: Option<(Vec<Contour>, PolarId)>, window: Option<&egui::Context>) {
        if let Some((id, receiver)) = self.running.take() {
            match receiver.try_recv() {
                Ok(result) => self.finished(id, result),
                Err(TryRecvError::Empty) => {
                    self.running = Some((id, receiver));
                    return;
                }
                Err(TryRecvError::Disconnected) => {
                    self.finished(id, Err(tr("Rechnung abgebrochen").into()))
                }
            }
        }
        let Some((elements, id)) = asked else {
            return;
        };
        self.failed = None;
        match background::run(window, move || solve(&elements, id)) {
            Ok(receiver) => self.running = Some((id, receiver)),
            Err(result) => self.finished(id, result),
        }
    }

    fn finished(&mut self, id: PolarId, result: Result<(), String>) {
        match result {
            Ok(()) => {
                if !self.ticked.contains(&id) {
                    self.ticked.push(id);
                }
            }
            Err(message) => self.failed = Some(message),
        }
    }
}

fn surface_label(project: &Project, component: ParentComponent) -> &'static str {
    match (component, &project.components.horizontal_tail) {
        (ParentComponent::HorizontalTail, Some(tail)) => tr(tail.role.label()),
        _ => tr(component.label()),
    }
}

/// The airfoil stations of a surface.
fn stations(project: &Project, component: ParentComponent) -> &[AirfoilStation] {
    let c = &project.components;
    match component {
        ParentComponent::Wing => &c.wing.airfoil_stations,
        ParentComponent::HorizontalTail => c
            .horizontal_tail
            .as_ref()
            .map_or(&[], |t| &t.airfoil_stations),
        ParentComponent::VerticalTail => c
            .vertical_tail
            .as_ref()
            .map_or(&[], |t| &t.airfoil_stations),
    }
}

fn stations_mut(
    project: &mut Project,
    component: ParentComponent,
) -> Option<&mut Vec<AirfoilStation>> {
    let c = &mut project.components;
    match component {
        ParentComponent::Wing => Some(&mut c.wing.airfoil_stations),
        ParentComponent::HorizontalTail => {
            c.horizontal_tail.as_mut().map(|t| &mut t.airfoil_stations)
        }
        ParentComponent::VerticalTail => c.vertical_tail.as_mut().map(|t| &mut t.airfoil_stations),
    }
}

/// Reynolds number and control surface of a polar.
fn polar_label(id: &PolarId) -> String {
    let flap = id.flap.map_or_else(
        || tr("ohne Ausschlag").to_string(),
        |f| {
            trf!(
                "Klappe {}° bei {} c",
                "flap {}° at {} c",
                format!("{:+.1}", f.deflection_rad.to_degrees()),
                format!("{:.3}", f.hinge)
            )
        },
    );
    format!("Re {:.2} · 10⁶, {flap}", id.reynolds / 1e6)
}

/// A section of the project: key, name, its contour or its elements.
type Section = (u64, String, Vec<Contour>);

/// The contour of a station, or the main element and flap of a split
/// airfoil.
fn elements(used: &Use) -> Option<Vec<Contour>> {
    if !used.elements.is_empty() {
        return Some(used.elements.clone());
    }
    Contour::new(used.contour.points.clone())
        .ok()
        .map(|c| vec![c])
}

/// The sections of the project, each once.
fn contours(uses: &[Use]) -> Vec<Section> {
    let mut all: Vec<Section> = Vec::new();
    for used in uses {
        let Some(contour) = elements(used) else {
            continue;
        };
        let key = cache::elements_key(&contour);
        if all.iter().all(|c| c.0 != key) {
            let name = format!(
                "{} {:.1} %",
                used.airfoil,
                100.0 * thickness_ratio(&used.contour.points)
            );
            all.push((key, name, contour));
        }
    }
    all
}

/// Every computed polar of the project (this session or kept in the project
/// file) under its contour; the ticked ones are drawn.
fn kept_list(ui: &mut egui::Ui, state: &mut State, contours: &[Section]) {
    ui.strong(tr("Gerechnete Polaren"));
    let solver = polar::solver();
    let kept: Vec<(&String, Vec<PolarId>)> = contours
        .iter()
        .map(|(key, name, _)| {
            let polars = cache::kept_of_key(solver, *key)
                .into_iter()
                .map(|p| PolarId {
                    contour: *key,
                    reynolds: p.reynolds,
                    mach: p.mach,
                    flap: p.flap,
                })
                .collect();
            (name, polars)
        })
        .filter(|(_, polars): &(_, Vec<PolarId>)| !polars.is_empty())
        .collect();
    if kept.is_empty() {
        ui.weak(tr("noch keine"));
        return;
    }
    ui.weak(tr("werden mit dem Projekt gespeichert"));
    ui.horizontal(|ui| {
        if ui.small_button(tr("alle")).clicked() {
            state.ticked = kept.iter().flat_map(|(_, p)| p.iter().copied()).collect();
        }
        if ui.small_button(tr("keine")).clicked() {
            state.ticked.clear();
        }
    });
    egui::ScrollArea::vertical().show(ui, |ui| {
        for (name, polars) in &kept {
            ui.add_space(4.0);
            ui.label(egui::RichText::new(name.as_str()).weak());
            for id in polars {
                let at = state.ticked.iter().position(|t| t == id);
                let mut on = at.is_some();
                if ui
                    .checkbox(&mut on, polar_label(id))
                    .on_hover_text(tr("im Diagramm zeigen"))
                    .changed()
                {
                    match at {
                        Some(k) => drop(state.ticked.remove(k)),
                        None => state.ticked.push(*id),
                    }
                }
            }
        }
    });
}

/// The stations of the surfaces, under the name of their airfoil.
fn list(ui: &mut egui::Ui, project: &Project, uses: &[Use], shown: &mut usize) {
    let (mut surface, mut airfoil) = ("", "");
    for (k, used) in uses.iter().enumerate() {
        let label = surface_label(project, used.component);
        if label != surface {
            if k > 0 {
                ui.add_space(6.0);
            }
            ui.strong(label);
            (surface, airfoil) = (label, "");
        }
        if used.airfoil != airfoil {
            ui.weak(&used.airfoil);
            airfoil = &used.airfoil;
        }
        let thickness = 100.0 * thickness_ratio(&used.contour.points);
        let text = format!("y = {:.2} m   {thickness:.1} %", used.y_m);
        if ui.selectable_label(*shown == k, text).clicked() {
            *shown = k;
        }
    }
}

/// A name not yet in `airfoils`: `name`, else with a number.
fn free_name(project: &Project, name: &str) -> String {
    let taken = |n: &str| project.airfoils.iter().any(|a| a.name == n);
    if !taken(name) {
        return name.to_string();
    }
    (2..)
        .map(|k| format!("{name} ({k})"))
        .find(|n| !taken(n))
        .unwrap_or_default()
}

/// Puts `airfoil` into the project under a free name.
fn add_airfoil(app: &mut MulabitApp, mut airfoil: Airfoil) {
    let Some(project) = app.project.as_ref().map(|s| s.built.input_project()) else {
        return;
    };
    airfoil.name = free_name(project, &airfoil.name);
    let name = airfoil.name.clone();
    let added = app.edit_project(None, |p| {
        p.airfoils.push(airfoil);
        true
    });
    if added {
        app.message = Some((
            trf!(
                "Profil „{}“ angelegt; in einer Station zuweisen",
                "Airfoil “{}” added; assign it to a station",
                name
            ),
            false,
        ));
    }
}

/// A NACA four-digit section from its designation.
pub fn add_naca(app: &mut MulabitApp, code: &str) {
    match airfoil_files::naca_four(code) {
        Ok(airfoil) => add_airfoil(app, airfoil),
        Err(e) => app.message = Some((e, true)),
    }
}

/// An airfoil from a coordinate file (Selig or Lednicer).
fn import_airfoil(app: &mut MulabitApp, path: &Path) {
    let file_name = path
        .file_name()
        .map_or_else(String::new, |n| n.to_string_lossy().into_owned());
    let read = std::fs::read(path)
        .map_err(|e| format!("{}: {e}", path.display()))
        .and_then(|bytes| {
            airfoil_files::from_coordinates(&String::from_utf8_lossy(&bytes), &file_name)
        });
    match read {
        Ok(airfoil) => add_airfoil(app, airfoil),
        Err(e) => app.message = Some((format!("{file_name}: {e}"), true)),
    }
}

/// The airfoils of the project: new ones and those no station uses.
fn project_airfoils(ui: &mut egui::Ui, app: &mut MulabitApp, project: &Project) {
    egui::CollapsingHeader::new(tr("Profile des Projekts"))
        .id_salt("airfoils_of_the_project")
        .show(ui, |ui| {
            let used = |name: &str| {
                [
                    ParentComponent::Wing,
                    ParentComponent::HorizontalTail,
                    ParentComponent::VerticalTail,
                ]
                .iter()
                .any(|c| stations(project, *c).iter().any(|s| s.airfoil == name))
            };
            let mut removed = None;
            for airfoil in &project.airfoils {
                ui.horizontal(|ui| {
                    ui.label(&airfoil.name);
                    if !used(&airfoil.name)
                        && ui
                            .small_button("🗑")
                            .on_hover_text(tr("Profil löschen (keine Station nutzt es)"))
                            .clicked()
                    {
                        removed = Some(airfoil.name.clone());
                    }
                });
            }
            if let Some(name) = removed {
                app.edit_project(None, |p| {
                    p.airfoils.retain(|a| a.name != name);
                    true
                });
            }
            ui.separator();
            ui.horizontal(|ui| {
                ui.label("NACA");
                ui.add(egui::TextEdit::singleline(&mut app.airfoils.naca).desired_width(48.0));
                if ui
                    .button(tr("anlegen"))
                    .on_hover_text(tr("vierstellige Reihe, z. B. 2412"))
                    .clicked()
                {
                    let code = app.airfoils.naca.clone();
                    add_naca(app, &code);
                }
            });
            if ui
                .button(tr("Koordinatendatei importieren …"))
                .on_hover_text(tr(
                    "Selig- oder Lednicer-Format (.dat), wie UIUC-Datenbank und XFOIL",
                ))
                .clicked()
            {
                let dialog = app
                    .background
                    .file_dialog()
                    .add_filter(tr("Profilkoordinaten"), &["dat", "txt", "csv"]);
                app.choose_path(dialog, false, import_airfoil);
            }
        });
}

/// The airfoil of the shown station: which one, its thickness, its place;
/// stations added and removed.
fn station_editor(ui: &mut egui::Ui, app: &mut MulabitApp, project: &Project, used: &Use) {
    let list = stations(project, used.component);
    let Some(index) = list.iter().position(|s| s.y_m == used.y_m) else {
        ui.weak(tr(
            "Profile aus „profile“-Schritten der Struktur, hier nicht änderbar",
        ));
        return;
    };
    let station = list[index].clone();
    let component = used.component;
    let key = format!("airfoil_station/{}/{index}", component.key());
    let mut changed: Option<AirfoilStation> = None;
    let (mut add, mut remove) = (false, false);
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Profil"));
        let mut chosen = station.airfoil.clone();
        egui::ComboBox::from_id_salt("airfoil_of_station")
            .selected_text(&chosen)
            .show_ui(ui, |ui| {
                for a in &project.airfoils {
                    ui.selectable_value(&mut chosen, a.name.clone(), &a.name);
                }
            });
        if chosen != station.airfoil {
            changed = Some(AirfoilStation {
                airfoil: chosen,
                ..station.clone()
            });
        }
        ui.label(tr("Dicke"));
        let mut thickness = 100.0 * thickness_ratio(&used.contour.points);
        let field = egui::DragValue::new(&mut thickness)
            .speed(0.05)
            .range(THICKNESS_RANGE_PCT)
            .max_decimals(2)
            .update_while_editing(false)
            .suffix(" %");
        if ui.add(field).changed() {
            changed = Some(AirfoilStation {
                thickness_ratio: Some(thickness / 100.0),
                ..station.clone()
            });
        }
        if station.thickness_ratio.is_some() && ui.small_button(tr("wie Profil")).clicked() {
            changed = Some(AirfoilStation {
                thickness_ratio: None,
                ..station.clone()
            });
        }
        if index > 0 {
            ui.label("y");
            let low = list[index - 1].y_m + STATION_GAP_M;
            let high = list
                .get(index + 1)
                .map_or(f64::MAX, |s| s.y_m - STATION_GAP_M);
            let mut y = station.y_m;
            let field = egui::DragValue::new(&mut y)
                .speed(0.01)
                .range(low..=high)
                .max_decimals(3)
                .update_while_editing(false)
                .suffix(" m");
            if ui.add(field).changed() {
                changed = Some(AirfoilStation {
                    y_m: y,
                    ..station.clone()
                });
            }
        }
        ui.separator();
        add = ui
            .small_button(tr("Station dahinter"))
            .on_hover_text(tr(
                "neue Station mit diesem Profil, zwischen dieser und der nächsten",
            ))
            .clicked();
        remove = index > 0 && ui.small_button(tr("Station löschen")).clicked();
    });
    if let Some(new) = changed {
        app.edit_project(Some(key), |p| {
            stations_mut(p, component).map(|s| s[index] = new).is_some()
        });
    } else if add {
        let y = list
            .get(index + 1)
            .map_or(station.y_m + NEW_STATION_STEP_M, |next| {
                0.5 * (station.y_m + next.y_m)
            });
        let new = AirfoilStation {
            y_m: y,
            ..station.clone()
        };
        if app.edit_project(None, |p| {
            stations_mut(p, component)
                .map(|s| s.insert(index + 1, new))
                .is_some()
        }) {
            app.airfoils.station += 1;
        }
    } else if remove
        && app.edit_project(None, |p| {
            stations_mut(p, component)
                .map(|s| s.remove(index))
                .is_some()
        })
    {
        app.airfoils.station = app.airfoils.station.saturating_sub(1);
    }
}

/// The contour with the part behind the hinge turned about the camber line
/// at the hinge, trailing edge down for a positive deflection (display; the
/// solver rounds the hinge).
fn deflected(points: &[[f64; 2]], hinge: f64, deflection_rad: f64) -> Vec<[f64; 2]> {
    let crossings: Vec<f64> = points
        .windows(2)
        .filter(|w| (w[0][0] - hinge) * (w[1][0] - hinge) <= 0.0 && w[0][0] != w[1][0])
        .map(|w| w[0][1] + (hinge - w[0][0]) / (w[1][0] - w[0][0]) * (w[1][1] - w[0][1]))
        .collect();
    let low = crossings.iter().copied().fold(f64::INFINITY, f64::min);
    let high = crossings.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    if !(low.is_finite() && high.is_finite()) {
        return points.to_vec();
    }
    let z = 0.5 * (low + high);
    let (sin, cos) = (-deflection_rad).sin_cos();
    points
        .iter()
        .map(|&[x, y]| {
            if x <= hinge {
                [x, y]
            } else {
                let (dx, dy) = (x - hinge, y - z);
                [hinge + dx * cos - dy * sin, z + dx * sin + dy * cos]
            }
        })
        .collect()
}

/// A polar drawn over `x`: the reliable states as a line, the others as
/// crosses.
fn draw(
    plot_ui: &mut egui_plot::PlotUi,
    curve: &[(f64, Coefficients)],
    name: &str,
    color: egui::Color32,
    value: impl Fn(f64, &Coefficients) -> [f64; 2],
) {
    let points = |reliable: bool| -> Vec<[f64; 2]> {
        curve
            .iter()
            .filter(|(_, s)| s.reliable == reliable)
            .map(|(a, s)| value(*a, s))
            .collect()
    };
    plot_ui.line(
        Line::new(name.to_string(), PlotPoints::new(points(true)))
            .color(color)
            .width(2.0),
    );
    plot_ui.points(
        Points::new(name.to_string(), PlotPoints::new(points(true)))
            .color(color)
            .radius(2.5),
    );
    let doubtful = points(false);
    if !doubtful.is_empty() {
        plot_ui.points(
            Points::new(tr("nicht verlässlich"), PlotPoints::new(doubtful))
                .color(color)
                .shape(MarkerShape::Cross)
                .radius(4.0),
        );
    }
}

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    ui.heading(tr("Profile"));
    let Some(project) = app
        .project
        .as_ref()
        .map(|s| s.built.input_project().clone())
    else {
        ui.label(tr("Kein Projekt geöffnet."));
        return;
    };
    let uses = airfoils::uses(&project);
    let mut shown = app.airfoils.station.min(uses.len().saturating_sub(1));
    let before = shown;
    egui::Panel::left("airfoils_list")
        .resizable(true)
        .default_size(240.0)
        .show(ui, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                list(ui, &project, &uses, &mut shown);
                ui.add_space(8.0);
                project_airfoils(ui, app, &project);
            });
        });
    let contours = contours(&uses);
    egui::Panel::right("airfoils_kept")
        .resizable(true)
        .default_size(240.0)
        .show(ui, |ui| kept_list(ui, &mut app.airfoils, &contours));
    let Some(used) = uses.get(shown) else {
        ui.label(tr("Das Projekt enthält keine Profile."));
        return;
    };
    if shown != before {
        app.airfoils.reynolds = None;
    }
    app.airfoils.station = shown;

    ui.horizontal_wrapped(|ui| {
        ui.strong(format!(
            "{}, y = {:.2} m",
            surface_label(&project, used.component),
            used.y_m
        ));
        ui.label(trf!(
            "{}: Dicke {} %, Tiefe {} m",
            "{}: thickness {} %, chord {} m",
            used.contour.name,
            format!("{:.1}", 100.0 * thickness_ratio(&used.contour.points)),
            format!("{:.3}", used.chord_m)
        ));
    });
    if let Some(source) = &used.contour.source {
        ui.weak(source);
    }
    station_editor(ui, app, &project, used);

    let at_vc = section_values::reynolds(&project, used.chord_m);
    let own = at_vc.unwrap_or(DEFAULT_REYNOLDS);
    let state = &mut app.airfoils;
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Reynoldszahl"));
        let mut millions = state.reynolds.unwrap_or(own) / 1e6;
        let field = egui::DragValue::new(&mut millions)
            .speed(0.05)
            .range(REYNOLDS_RANGE)
            .max_decimals(2)
            .update_while_editing(false)
            .suffix(" · 10⁶");
        if ui.add(field).changed() {
            state.reynolds = Some(millions * 1e6);
        }
        if state.reynolds.is_some() {
            if ui.button(tr("Wert bei VC")).clicked() {
                state.reynolds = None;
            }
        } else if at_vc.is_some() {
            ui.weak(tr("bei VC in Meereshöhe"));
        }
        ui.separator();
        if !used.elements.is_empty() {
            ui.weak(tr("Fowler-Klappe ausgefahren (Hauptelement und Klappe)"));
            state.deflection_deg = 0.0;
        } else {
            ui.label(tr("Klappenausschlag"));
            ui.add(
                egui::DragValue::new(&mut state.deflection_deg)
                    .speed(0.2)
                    .range(-LARGEST_DEFLECTION_DEG..=LARGEST_DEFLECTION_DEG)
                    .max_decimals(1)
                    .update_while_editing(false)
                    .suffix("°"),
            )
            .on_hover_text(tr("Hinterkante nach unten positiv, ohne Spalt"));
            if state.deflection_deg != 0.0 {
                ui.label(tr("Scharnier bei"));
                ui.add(
                    egui::DragValue::new(&mut state.hinge)
                        .speed(0.005)
                        .range(0.5..=0.95)
                        .max_decimals(3)
                        .update_while_editing(false)
                        .suffix(" c"),
                );
            }
        }
        ui.separator();
        let pressed = ui
            .add_enabled(
                state.running.is_none(),
                egui::Button::new(tr("Polare rechnen")),
            )
            .clicked();
        state.compute |= pressed;
    });

    let flap = (state.deflection_deg != 0.0).then_some(Flap {
        hinge: state.hinge,
        deflection_rad: state.deflection_deg.to_radians(),
    });
    let asked = (std::mem::take(&mut state.compute) && state.running.is_none())
        .then(|| elements(used))
        .flatten()
        .map(|section| {
            let id = PolarId {
                contour: cache::elements_key(&section),
                reynolds: state.reynolds.unwrap_or(own),
                mach: 0.0,
                flap,
            };
            (section, id)
        });
    state.update(asked, app.background.window.as_ref());

    let dark = ui.visuals().dark_mode;
    let height = ui.available_height();
    let outline = super::entity_color(dark, 1);
    Plot::new("airfoil_contour")
        .height(height * CONTOUR_SHARE)
        .data_aspect(1.0)
        .x_axis_label("x/c")
        .y_axis_label("z/c")
        .legend(Legend::default())
        .show(ui, |plot_ui| {
            let points = used.contour.points.clone();
            if !used.elements.is_empty() {
                for (k, element) in used.nested.iter().enumerate() {
                    let label = if k == 0 {
                        tr("Hauptelement mit Mulde")
                    } else {
                        tr("Klappe eingefahren")
                    };
                    plot_ui.line(
                        Line::new(label, PlotPoints::new(element.points().to_vec()))
                            .color(outline)
                            .width(1.0)
                            .style(LineStyle::dashed_loose()),
                    );
                }
                for (k, element) in used.elements.iter().enumerate() {
                    let label = if k == 0 {
                        tr("Hauptelement")
                    } else {
                        tr("Klappe ausgefahren")
                    };
                    plot_ui.line(
                        Line::new(label, PlotPoints::new(element.points().to_vec()))
                            .color(outline)
                            .width(2.0),
                    );
                }
                return;
            }
            match flap {
                Some(f) => {
                    plot_ui.line(
                        Line::new(used.contour.name.clone(), PlotPoints::new(points.clone()))
                            .color(outline)
                            .width(1.0)
                            .style(LineStyle::dashed_loose()),
                    );
                    let label = trf!(
                        "Klappe {}° bei {} c (Anzeige)",
                        "flap {}° at {} c (display)",
                        format!("{:+.1}", state.deflection_deg),
                        format!("{:.3}", f.hinge)
                    );
                    plot_ui.line(
                        Line::new(
                            label,
                            PlotPoints::new(deflected(&points, f.hinge, f.deflection_rad)),
                        )
                        .color(outline)
                        .width(2.0),
                    );
                }
                None => plot_ui.line(
                    Line::new(used.contour.name.clone(), PlotPoints::new(points))
                        .color(outline)
                        .width(2.0),
                ),
            }
        });
    if state.running.is_some() {
        ui.horizontal(|ui| {
            ui.spinner();
            ui.label(tr("Polare wird gerechnet …"));
        });
    } else if let Some(message) = &state.failed {
        ui.colored_label(super::status_critical(dark), message);
    } else {
        ui.weak(trf!(
            "{}, inkompressibel, freier Umschlag. Widerstand nur zur Anzeige, nicht in den Lasten.",
            "{}, incompressible, free transition. Drag for display only, not in the loads.",
            polar::solver().name()
        ));
    }
    let curves: Vec<Curve> = state
        .ticked
        .iter()
        .enumerate()
        .filter_map(|(k, id)| {
            let (_, name, contour) = contours.iter().find(|c| c.0 == id.contour)?;
            let flow = Flow {
                reynolds: id.reynolds,
                mach: id.mach,
            };
            let drawn = cache::kept_states(polar::solver(), contour, id.flap, flow);
            Some((
                format!("{name}, {}", polar_label(id)),
                super::case_color(dark, k),
                drawn,
            ))
        })
        .collect();
    if curves.is_empty() {
        ui.weak(tr(
            "Keine Polare gewählt: „Polare rechnen“ oder rechts anhaken.",
        ));
    }
    type Value = fn(f64, &Coefficients) -> [f64; 2];
    use egui_plot::Corner;
    let plots: [(&str, &str, &str, Corner, Value); 3] = [
        ("lift", "α [°]", "cl", Corner::RightBottom, |a, s| {
            [a, s.lift_coefficient]
        }),
        ("moment", "α [°]", "cm c/4", Corner::LeftTop, |a, s| {
            [a, s.moment_coefficient]
        }),
        ("drag", "cd", "cl", Corner::RightBottom, |_, s| {
            [s.drag_coefficient, s.lift_coefficient]
        }),
    ];
    let rest = ui.available_height();
    ui.columns(plots.len(), |columns| {
        for (ui, (id, x, y, corner, value)) in columns.iter_mut().zip(plots) {
            Plot::new(("airfoil_polar", id))
                .height(rest)
                .legend(Legend::default().position(corner))
                .x_axis_label(x)
                .y_axis_label(y)
                .show(ui, |plot_ui| {
                    for (label, color, curve) in &curves {
                        draw(plot_ui, curve, label, *color, value);
                    }
                });
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A flap turned by 90° stands square to the chord behind the hinge; the
    /// part ahead of it stays.
    #[test]
    fn deflected_contour() {
        let plate = [[1.0, 0.0], [0.5, 0.0], [0.0, 0.0], [0.5, 0.0], [1.0, 0.0]];
        let turned = deflected(&plate, 0.5, std::f64::consts::FRAC_PI_2);
        assert_eq!(turned[1], [0.5, 0.0]);
        assert!((turned[0][0] - 0.5).abs() < 1e-12 && (turned[0][1] + 0.5).abs() < 1e-12);
    }
}
