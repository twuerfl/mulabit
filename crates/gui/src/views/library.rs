//! Library browser: the material and lay-up libraries
//! ([`mulabit_core::project::library`]: the public libraries (composites,
//! wood after H. Winter) and the user libraries of the settings), filtered
//! by kind, fibre (or wood) and form; wood entries show species, moisture
//! basis, value basis, page reference and the transcribed values; a
//! preview of the selected entry (ply data, or the stack's ply table,
//! sketch, ABD summary and areal mass, suggested minimum lay-up); "add to
//! project" copies the checked entries with their dependencies into the
//! opened project, as a step that can be undone and is saved with the
//! project ([`super::project_editor`]).

use super::project_editor::command_bar;
use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::trf;
use egui::RichText;
use mulabit_core::project::library::{
    self, EntryKind, Fibre, Library, LoadedLibrary, WoodData, ZoneKind,
};
use mulabit_core::project::{CoreKind, PlyForm};
use std::collections::BTreeSet;
use std::path::PathBuf;

/// Width of the entry list [points] (layout).
const LIST_WIDTH: f32 = 560.0;

/// Relative size below which a B entry is summation noise and shown as 0
/// [-] (relative to max|A| times the thickness).
const COUPLING_NOISE: f64 = 1e-12;

/// A library entry: (library index, kind, name).
pub type EntryKey = (usize, EntryKind, String);

/// State of the library page (not persisted; the user library paths are
/// in the persistent settings).
#[derive(Debug, Default)]
pub struct LibraryState {
    /// Loaded libraries (public first); None until first needed.
    pub libraries: Option<Vec<LoadedLibrary>>,
    /// Problems while loading user libraries (German).
    pub problems: Vec<String>,
    pub filter_kind: Option<EntryKind>,
    pub filter_fibre: Option<Fibre>,
    pub filter_form: Option<PlyForm>,
    /// Name/label filter (case-insensitive substring).
    pub filter_text: String,
    pub selected: Option<EntryKey>,
    /// Entries checked for "add to project".
    pub checked: BTreeSet<EntryKey>,
    /// Name clash policy of the import.
    pub skip_on_clash: bool,
}

impl LibraryState {
    /// Load the libraries (public + `user_paths`) if not loaded yet.
    pub fn ensure_loaded(&mut self, user_paths: &[PathBuf]) -> &[LoadedLibrary] {
        if self.libraries.is_none() {
            self.reload(user_paths);
        }
        self.libraries.as_deref().unwrap_or_default()
    }

    /// Re-read all libraries (after changing the user library list).
    pub fn reload(&mut self, user_paths: &[PathBuf]) {
        let (libraries, problems) = library::load_all(user_paths);
        self.libraries = Some(libraries);
        self.problems = problems;
        self.selected = None;
        self.checked.clear();
    }
}

fn fibre_label(fibre: Fibre) -> &'static str {
    tr(fibre.label())
}

fn form_label(form: PlyForm) -> &'static str {
    tr(form.label())
}

fn zone_label(zone: ZoneKind) -> &'static str {
    tr(zone.label())
}

/// Does the entry pass the filters?
fn passes(state: &LibraryState, lib: &Library, kind: EntryKind, name: &str) -> bool {
    if state.filter_kind.is_some_and(|k| k != kind) {
        return false;
    }
    let text = state.filter_text.trim().to_lowercase();
    let label = match kind {
        EntryKind::Ply => lib.ply(name).and_then(|p| p.label.clone()),
        EntryKind::Core => lib.core(name).and_then(|c| c.label.clone()),
        EntryKind::Stack => lib.stack(name).and_then(|s| s.label.clone()),
        EntryKind::WoodData => lib.wood_data(name).map(|w| w.species.clone()),
    }
    .unwrap_or_default();
    if !text.is_empty()
        && !name.to_lowercase().contains(&text)
        && !label.to_lowercase().contains(&text)
    {
        return false;
    }
    let (fibres, forms): (Vec<Fibre>, Vec<PlyForm>) = match kind {
        EntryKind::Ply => {
            let ply = lib.ply(name);
            (
                lib.fibre(name).into_iter().collect(),
                ply.map(|p| p.form).into_iter().collect(),
            )
        }
        // cores have no fibre and no ply form: only shown without these filters
        EntryKind::Core => (Vec::new(), Vec::new()),
        // catalogue-only wood records: class wood, form from the product
        EntryKind::WoodData => (
            vec![Fibre::Wood],
            lib.wood_data(name)
                .map(|w| match w.product {
                    library::WoodProduct::SolidWood => PlyForm::SolidWood,
                    library::WoodProduct::Plywood => PlyForm::Plywood,
                })
                .into_iter()
                .collect(),
        ),
        EntryKind::Stack => lib
            .stack(name)
            .map(|s| (lib.stack_fibres(s), lib.stack_forms(s)))
            .unwrap_or_default(),
    };
    state.filter_fibre.is_none_or(|f| fibres.contains(&f))
        && state.filter_form.is_none_or(|f| forms.contains(&f))
}

/// Short classification text of an entry (fibre/form, core kind, zone).
fn class_text(lib: &Library, kind: EntryKind, name: &str) -> String {
    match kind {
        EntryKind::Ply => {
            let fibre = lib.fibre(name).map_or("–", fibre_label);
            let form = lib.ply(name).map_or("–", |p| form_label(p.form));
            format!("{fibre}, {form}")
        }
        EntryKind::Core => match lib.core(name).map(|c| c.kind) {
            Some(CoreKind::Foam) => tr("Schaum").to_string(),
            Some(CoreKind::Honeycomb) => tr("Waben").to_string(),
            None => "–".to_string(),
        },
        EntryKind::Stack => lib
            .standard(name)
            .map_or_else(|| "–".to_string(), |s| zone_label(s.zone).to_string()),
        EntryKind::WoodData => lib.wood_data(name).map_or_else(
            || "–".to_string(),
            |w| format!("{}, {}", w.species, tr(w.product.label())),
        ),
    }
}

fn kind_label(kind: EntryKind) -> &'static str {
    tr(kind.label())
}

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    ui.heading(tr("Werkstoffbibliothek"));
    project_changes(app, ui);
    let user_paths = app.persistent.library_paths.clone();
    app.library.ensure_loaded(&user_paths);
    // ---- library files
    let mut remove: Option<usize> = None;
    let mut add = false;
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Bibliotheken:"));
        if let Some(libraries) = &app.library.libraries {
            for loaded in libraries {
                let origin = loaded
                    .path
                    .as_ref()
                    .map_or_else(|| tr("eingebaut").to_string(), |p| p.display().to_string());
                ui.label(RichText::new(&loaded.file_name).strong())
                    .on_hover_text(format!("{} – {origin}", loaded.library.name));
            }
        }
        if ui.button(tr("Nutzerbibliothek hinzufügen…")).clicked() {
            add = true;
        }
    });
    for (i, path) in user_paths.iter().enumerate() {
        ui.horizontal(|ui| {
            ui.weak(path.display().to_string());
            if ui.small_button(tr("entfernen")).clicked() {
                remove = Some(i);
            }
        });
    }
    if add {
        let dialog = app.background.file_dialog().add_filter("JSON", &["json"]);
        app.choose_path(dialog, crate::background::PathChoice::Open, |app, path| {
            if !app.persistent.library_paths.iter().any(|p| p == path) {
                app.persistent.library_paths.push(path.to_path_buf());
            }
            let paths = app.persistent.library_paths.clone();
            app.library.reload(&paths);
        });
    }
    if let Some(i) = remove {
        app.persistent.library_paths.remove(i);
        let paths = app.persistent.library_paths.clone();
        app.library.reload(&paths);
    }
    for problem in &app.library.problems {
        ui.colored_label(super::status_critical(ui.visuals().dark_mode), problem);
    }
    let locked = app.project_locked();
    // ---- filters
    let state = &mut app.library;
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Art:"));
        egui::ComboBox::from_id_salt("library_kind")
            .selected_text(state.filter_kind.map_or(tr("alle"), kind_label))
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut state.filter_kind, None, tr("alle"));
                for kind in [
                    EntryKind::Ply,
                    EntryKind::Core,
                    EntryKind::Stack,
                    EntryKind::WoodData,
                ] {
                    ui.selectable_value(&mut state.filter_kind, Some(kind), kind_label(kind));
                }
            });
        ui.label(tr("Faser/Holz:"));
        egui::ComboBox::from_id_salt("library_fibre")
            .selected_text(state.filter_fibre.map_or(tr("alle"), fibre_label))
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut state.filter_fibre, None, tr("alle"));
                for fibre in Fibre::ALL {
                    ui.selectable_value(&mut state.filter_fibre, Some(fibre), fibre_label(fibre));
                }
            });
        ui.label(tr("Form:"));
        egui::ComboBox::from_id_salt("library_form")
            .selected_text(state.filter_form.map_or(tr("alle"), form_label))
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut state.filter_form, None, tr("alle"));
                for form in PlyForm::ALL {
                    ui.selectable_value(&mut state.filter_form, Some(form), form_label(form));
                }
            });
        ui.label(tr("Suche:"));
        ui.add(egui::TextEdit::singleline(&mut state.filter_text).desired_width(140.0));
    });
    ui.separator();
    let mut import = false;
    ui.horizontal_top(|ui| {
        // ---- entry list
        ui.vertical(|ui| {
            ui.set_width(LIST_WIDTH);
            egui::ScrollArea::vertical()
                .id_salt("library_list")
                .max_height(ui.available_height() - 40.0)
                .show(ui, |ui| entry_list(ui, state));
            ui.horizontal(|ui| {
                let has_project = app.project.is_some();
                let count = state.checked.len();
                let button = ui.add_enabled(
                    has_project && locked.is_none() && count > 0,
                    egui::Button::new(trf!(
                        "Zum Projekt hinzufügen ({count})",
                        "Add to project ({count})"
                    )),
                );
                let button = match locked {
                    Some(reason) => button.on_disabled_hover_text(reason),
                    None => button,
                };
                if button.clicked() {
                    import = true;
                }
                if !has_project {
                    ui.weak(tr("(kein Projekt geöffnet)"));
                }
                ui.checkbox(&mut state.skip_on_clash, tr("bei Namensgleichheit überspringen"))
                    .on_hover_text(tr(
                        "Sonst wird ein Eintrag mit anderem Inhalt unter neuem Namen (_2, _3 …) übernommen",
                    ));
            });
        });
        ui.separator();
        // ---- preview
        ui.vertical(|ui| {
            egui::ScrollArea::vertical()
                .id_salt("library_preview")
                .show(ui, |ui| preview(ui, state));
        });
    });
    if import {
        app.import_library_entries();
    }
}

/// Undo, compute and save once the opened project was changed; otherwise
/// why nothing can be added to it now.
pub(super) fn project_changes(app: &mut MulabitApp, ui: &mut egui::Ui) {
    let Some(state) = &app.project else { return };
    if app.project_editor.active() {
        let errors = mulabit_core::project::validate(state.built.input_project());
        for error in &errors {
            let color = super::status_critical(ui.visuals().dark_mode);
            ui.colored_label(color, error.to_string());
        }
        command_bar(app, ui, errors.is_empty());
        ui.separator();
    } else if let Some(reason) = app.project_locked() {
        ui.colored_label(super::status_warning(ui.visuals().dark_mode), reason);
    }
}

/// The filtered entries with checkboxes; a click on the name selects.
fn entry_list(ui: &mut egui::Ui, state: &mut LibraryState) {
    let Some(libraries) = &state.libraries else {
        return;
    };
    let mut select = None;
    let mut toggle = Vec::new();
    egui::Grid::new("library_entries")
        .striped(true)
        .num_columns(5)
        .show(ui, |ui| {
            for head in ["", tr("Art"), tr("Name"), tr("Klasse"), tr("Bibliothek")] {
                ui.strong(head);
            }
            ui.end_row();
            for (index, loaded) in libraries.iter().enumerate() {
                let lib = &loaded.library;
                let l = &lib.laminates;
                let entries = l
                    .ply_materials
                    .iter()
                    .map(|p| (EntryKind::Ply, p.name.as_str(), p.label.as_deref()))
                    .chain(
                        l.core_materials
                            .iter()
                            .map(|c| (EntryKind::Core, c.name.as_str(), c.label.as_deref())),
                    )
                    .chain(
                        l.stacks
                            .iter()
                            .map(|s| (EntryKind::Stack, s.name.as_str(), s.label.as_deref())),
                    )
                    .chain(
                        lib.wood
                            .iter()
                            .filter(|w| lib.ply(&w.name).is_none())
                            .map(|w| (EntryKind::WoodData, w.name.as_str(), w.grade.as_deref())),
                    );
                for (kind, name, label) in entries {
                    if !passes(state, lib, kind, name) {
                        continue;
                    }
                    let key: EntryKey = (index, kind, name.to_string());
                    if kind == EntryKind::WoodData {
                        // catalogue only: nothing to import
                        ui.label("");
                    } else {
                        let mut checked = state.checked.contains(&key);
                        if ui.checkbox(&mut checked, "").changed() {
                            toggle.push((key.clone(), checked));
                        }
                    }
                    ui.label(kind_label(kind));
                    let selected = state.selected.as_ref() == Some(&key);
                    let response = ui.selectable_label(selected, name);
                    let response = match label {
                        Some(label) => response.on_hover_text(label),
                        None => response,
                    };
                    if response.clicked() {
                        select = Some(key);
                    }
                    ui.label(class_text(lib, kind, name));
                    ui.weak(&loaded.file_name);
                    ui.end_row();
                }
            }
        });
    for (key, on) in toggle {
        if on {
            state.checked.insert(key);
        } else {
            state.checked.remove(&key);
        }
    }
    if select.is_some() {
        state.selected = select;
    }
}

/// Preview of the selected entry.
fn preview(ui: &mut egui::Ui, state: &LibraryState) {
    let (Some(libraries), Some((index, kind, name))) = (&state.libraries, &state.selected) else {
        ui.weak(tr("Eintrag in der Liste anklicken für die Vorschau."));
        return;
    };
    let Some(loaded) = libraries.get(*index) else {
        return;
    };
    let lib = &loaded.library;
    ui.label(RichText::new(format!("{} {name}", kind_label(*kind))).strong());
    match kind {
        EntryKind::Ply => {
            let Some(ply) = lib.ply(name) else { return };
            ui.label(ply.label.clone().unwrap_or_default());
            ui.label(class_text(lib, *kind, name));
            let s = &ply.strength;
            egui::Grid::new("library_ply").striped(true).show(ui, |ui| {
                let rows: [(&str, String); 12] = [
                    ("E1 [MPa]", format!("{}", ply.e1_mpa)),
                    ("E2 [MPa]", format!("{}", ply.e2_mpa)),
                    ("G12 [MPa]", format!("{}", ply.g12_mpa)),
                    ("ν12", format!("{}", ply.nu12)),
                    ("ρ [g/cm³]", format!("{}", ply.density_g_per_cm3)),
                    (tr("Lagendicke [mm]"), format!("{}", ply.ply_thickness_mm)),
                    (
                        tr("Flächenmasse je Lage [kg/m²]"),
                        format!("{:.3}", library::ply_areal_mass(ply)),
                    ),
                    ("X_t [MPa]", format!("{}", s.tension_1_mpa)),
                    ("X_c [MPa]", format!("{}", s.compression_1_mpa)),
                    ("Y_t [MPa]", format!("{}", s.tension_2_mpa)),
                    ("Y_c [MPa]", format!("{}", s.compression_2_mpa)),
                    ("S [MPa]", format!("{}", s.shear_12_mpa)),
                ];
                for (key, value) in rows {
                    ui.label(key);
                    ui.label(value);
                    ui.end_row();
                }
            });
            ui.weak(tr("Festigkeiten: Bemessungswerte ohne Sicherheitsfaktor j"));
            source_line(ui, ply.source.as_deref());
            super::materials::ply_conditions(ui, ply);
            if let Some(record) = lib.wood_data(name) {
                ui.separator();
                wood_record(ui, record);
            }
        }
        EntryKind::WoodData => {
            let Some(record) = lib.wood_data(name) else {
                return;
            };
            ui.weak(tr(
                "Nur Kenndaten: die Quelle gibt keinen vollständigen Satz für einen Lagenwerkstoff",
            ));
            wood_record(ui, record);
        }
        EntryKind::Core => {
            let Some(core) = lib.core(name) else { return };
            ui.label(core.label.clone().unwrap_or_default());
            egui::Grid::new("library_core")
                .striped(true)
                .show(ui, |ui| {
                    let opt = |v: Option<f64>| v.map_or("–".to_string(), |v| v.to_string());
                    let rows: [(&str, String); 9] = [
                        ("ρ [kg/m³]", format!("{}", core.density_kg_per_m3)),
                        ("G_xz [MPa]", format!("{}", core.shear_modulus_xz_mpa)),
                        ("G_yz [MPa]", format!("{}", core.shear_modulus_yz_mpa)),
                        (
                            tr("E in der Ebene [MPa]"),
                            format!("{}", core.e_in_plane_mpa),
                        ),
                        (
                            tr("G in der Ebene [MPa]"),
                            format!("{}", core.g_in_plane_mpa),
                        ),
                        (
                            tr("Schubfestigkeit L, τ_xz [MPa]"),
                            opt(core.shear_strengths_mpa().map(|v| v[0])),
                        ),
                        (
                            tr("Schubfestigkeit W, τ_yz [MPa]"),
                            opt(core.shear_strengths_mpa().map(|v| v[1])),
                        ),
                        (
                            tr("Faktor über Kerndicke"),
                            core.shear_strength_thickness_factors
                                .iter()
                                .map(|e| format!("{} mm: {}", e.thickness_mm, e.factor))
                                .reduce(|a, b| format!("{a}, {b}"))
                                .unwrap_or_else(|| "–".into()),
                        ),
                        (
                            tr("Druckfestigkeit [MPa]"),
                            opt(core.compressive_strength_mpa),
                        ),
                    ];
                    for (key, value) in rows {
                        ui.label(key);
                        ui.label(value);
                        ui.end_row();
                    }
                });
            source_line(ui, core.source.as_deref());
            super::materials::core_conditions(ui, core);
        }
        EntryKind::Stack => {
            let Some(stack) = lib.stack(name) else { return };
            ui.label(stack.label.clone().unwrap_or_default());
            let standard = lib.standard(name);
            if let Some(standard) = standard {
                ui.label(trf!("Zone: {}", "Zone: {}", zone_label(standard.zone)));
            }
            let Some(p) = library::stack_preview(&lib.laminates, stack) else {
                ui.weak(tr("keine Vorschau (unbekannte Referenz)"));
                return;
            };
            ui.label(trf!(
                "{}, Dicke {:.2} mm, Flächenmasse {:.3} kg/m²",
                "{}, thickness {:.2} mm, areal mass {:.3} kg/m²",
                super::layup::construction_label(p.construction),
                p.thickness_mm,
                p.areal_mass_kg_per_m2
            ));
            ui.horizontal_top(|ui| {
                super::layup::sketch(ui, &p.plies);
                ui.add_space(8.0);
                egui::Grid::new("library_stack")
                    .striped(true)
                    .show(ui, |ui| {
                        for head in [
                            tr("Lage"),
                            tr("Werkstoff"),
                            tr("Winkel [°]"),
                            tr("Lagen"),
                            tr("Dicke [mm]"),
                            tr("Lage fest"),
                        ] {
                            ui.strong(head);
                        }
                        ui.end_row();
                        for (k, row) in p.plies.iter().enumerate() {
                            ui.label(format!("{}", k + 1));
                            ui.label(&row.material);
                            ui.label(super::layup::number(row.angle_deg, 1));
                            ui.label(super::layup::number(row.plies, 0));
                            ui.label(format!("{:.3}", row.thickness_mm));
                            ui.label(if row.fixed { tr("ja") } else { "–" });
                            ui.end_row();
                        }
                    });
            });
            let abd = &p.abd;
            ui.add(egui::Label::new(trf!(
                "verschmiert: E_x = {} MPa, E_y = {} MPa, G_xy = {} MPa; Kopplung |B|/(|A| h) = {:.3}, |A16|/A11 = {:.3}",
                "smeared: E_x = {} MPa, E_y = {} MPa, G_xy = {} MPa; coupling |B|/(|A| h) = {:.3}, |A16|/A11 = {:.3}",
                super::layup::number(abd.e_x_mpa, 0),
                super::layup::number(abd.e_y_mpa, 0),
                super::layup::number(abd.g_xy_mpa, 0),
                abd.coupling_ratio,
                abd.shear_extension_ratio
            )).wrap());
            // summation noise of a symmetric stack shown as 0: entries
            // below COUPLING_NOISE * max|A| * h
            let scale = abd
                .a_n_per_mm
                .iter()
                .flatten()
                .fold(0.0_f64, |m, v| m.max(v.abs()))
                * p.thickness_mm;
            let b = abd.b_n.map(|row| {
                row.map(|v| {
                    if v.abs() < COUPLING_NOISE * scale {
                        0.0
                    } else {
                        v
                    }
                })
            });
            // A and B side by side, D below (width of the preview panel)
            ui.horizontal_top(|ui| {
                super::layup::matrix(ui, "library_a", "A", "N/mm", &abd.a_n_per_mm);
                ui.add_space(8.0);
                super::layup::matrix(ui, "library_b", "B", "N", &b);
            });
            super::layup::matrix(ui, "library_d", "D", "N mm", &abd.d_n_mm);
        }
    }
}

/// Wood catalogue record: species, product, grade, moisture basis, value
/// basis, page reference, transcribed values (source units and MPa), notes.
fn wood_record(ui: &mut egui::Ui, record: &WoodData) {
    ui.label(trf!(
        "Holz: {} ({}){}",
        "Wood: {} ({}){}",
        record.species,
        tr(record.product.label()),
        record
            .grade
            .as_deref()
            .map_or(String::new(), |g| format!(", {g}"))
    ));
    ui.label(trf!(
        "Bezugsfeuchte u = {} %; Werte: {}",
        "Reference moisture u = {} %; values: {}",
        record.reference_moisture_pct,
        tr(record.value_basis.label())
    ));
    ui.add(egui::Label::new(trf!("Fundstelle: {}", "Reference: {}", record.reference)).wrap());
    egui::Grid::new("library_wood_values")
        .striped(true)
        .show(ui, |ui| {
            for head in [tr("Kennwert"), tr("Quelle"), "MPa"] {
                ui.strong(head);
            }
            ui.end_row();
            for (key, unit, label) in mulabit_core::wood::WOOD_VALUE_KEYS {
                let Some(value) = record.values.get(*key) else {
                    continue;
                };
                ui.label(*label);
                ui.label(format!("{value} {unit}"));
                if mulabit_core::wood::is_stress_key(key) {
                    ui.label(format!(
                        "{:.2}",
                        value * mulabit_core::wood::KGF_PER_CM2_TO_MPA
                    ));
                } else {
                    ui.label("");
                }
                ui.end_row();
            }
        });
    for note in &record.notes {
        ui.add(egui::Label::new(RichText::new(format!("• {note}")).weak()).wrap());
    }
}

fn source_line(ui: &mut egui::Ui, source: Option<&str>) {
    ui.add(egui::Label::new(trf!("Quelle: {}", "Source: {}", source.unwrap_or("–"))).wrap());
}
