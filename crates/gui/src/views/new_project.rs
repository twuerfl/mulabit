//! Start form of a new project: a template scaled to the span and take-off
//! mass ([`mulabit_core::project::new_project`]). Name, template, span and
//! mass are entered; the other start values follow from the scale and can be
//! changed after a click. The file is asked for last and written only when
//! the new project can be computed.

use super::{status_critical, status_warning};
use crate::app::{MulabitApp, PendingAction};
use crate::background::{LoadKind, PathChoice};
use crate::i18n::tr;
use crate::trf;
use egui::DragValue;
use mulabit_core::input::json::InputError;
use mulabit_core::project::new_project::{self, EnteredValues, StartValues, Template};
use mulabit_core::project::regulation::speed_names;
use std::path::Path;

/// Width of the form [px].
const FORM_WIDTH_PX: f32 = 520.0;
/// Height of the window beside the entries: heading, buttons and margins [px].
/// In a lower window the entries scroll and the buttons stay in reach.
const FORM_FRAME_PX: f32 = 120.0;
/// Least span [m] and mass [kg] the fields take: no division by 0; whether
/// the size is possible is said by the core.
const LEAST_SIZE: f64 = 1.0;
/// Stem of the file while none is chosen.
const NO_FILE_YET: &str = "NEU";

/// A start value that follows from the scale until it is entered.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ScaledValue {
    Power,
    Vc,
    Vd,
    Vf,
    PositiveFactor,
    NegativeFactor,
}

impl ScaledValue {
    const ALL: [Self; 6] = [
        Self::Power,
        Self::Vc,
        Self::Vd,
        Self::Vf,
        Self::PositiveFactor,
        Self::NegativeFactor,
    ];

    /// Field of [`StartValues`], as its problems name it.
    fn key(self) -> &'static str {
        match self {
            Self::Power => "power_kw",
            Self::Vc => "vc_kmh",
            Self::Vd => "vd_kmh",
            Self::Vf => "vf_kmh",
            Self::PositiveFactor => "n_positive",
            Self::NegativeFactor => "n_negative",
        }
    }

    fn label(self) -> &'static str {
        match self {
            Self::Power => tr("Dauerleistung [kW]"),
            Self::Vc => tr("Reisegeschwindigkeit VC [km/h]"),
            Self::Vd => tr("Sturzfluggeschwindigkeit VD [km/h]"),
            Self::Vf => tr("Klappengeschwindigkeit VF [km/h]"),
            Self::PositiveFactor => tr("Lastvielfaches n+"),
            Self::NegativeFactor => tr("Lastvielfaches n−"),
        }
    }

    /// Change per dragged point and decimals.
    fn step(self) -> (f64, usize) {
        match self {
            Self::PositiveFactor | Self::NegativeFactor => (0.01, 2),
            _ => (0.5, 1),
        }
    }

    /// None: the template has no such value.
    fn of(self, values: &StartValues) -> Option<f64> {
        match self {
            Self::Power => Some(values.power_kw),
            Self::Vc => Some(values.vc_kmh),
            Self::Vd => Some(values.vd_kmh),
            Self::Vf => values.vf_kmh,
            Self::PositiveFactor => Some(values.n_positive),
            Self::NegativeFactor => Some(values.n_negative),
        }
    }

    fn entered(self, values: &mut EnteredValues) -> &mut Option<f64> {
        match self {
            Self::Power => &mut values.power_kw,
            Self::Vc => &mut values.vc_kmh,
            Self::Vd => &mut values.vd_kmh,
            Self::Vf => &mut values.vf_kmh,
            Self::PositiveFactor => &mut values.n_positive,
            Self::NegativeFactor => &mut values.n_negative,
        }
    }
}

/// The entries of the open form.
pub struct Form {
    template: Template,
    name: String,
    /// The name has had the keyboard focus, which it gets first.
    name_focused: bool,
    /// None: that of the template.
    span_m: Option<f64>,
    take_off_mass_kg: Option<f64>,
    entered: EnteredValues,
    /// The start value that is being changed.
    selected: Option<ScaledValue>,
    /// What only creating, computing or writing the project finds.
    errors: Vec<InputError>,
}

impl Default for Form {
    fn default() -> Self {
        Self {
            template: Template::Legacy,
            name: String::new(),
            name_focused: false,
            span_m: None,
            take_off_mass_kg: None,
            entered: EnteredValues::default(),
            selected: None,
            errors: Vec::new(),
        }
    }
}

impl Form {
    /// The start values for a file with this stem.
    fn values(&self, file_stem: &str) -> StartValues {
        let template = self.template;
        let mut values = StartValues::preset(
            template,
            self.span_m.unwrap_or(template.span_m()),
            (self.take_off_mass_kg).unwrap_or(template.take_off_mass_kg()),
        )
        .with_entered(&self.entered);
        values.name = self.name.clone();
        values.file_stem = file_stem.into();
        values
    }

    fn choose_template(&mut self, template: Template) {
        self.template = template;
        if !(template.project().speeds_kmh).contains_key(speed_names::VF) {
            self.entered.vf_kmh = None;
        }
    }

    /// Something the project could not be created with, not at a field.
    pub(crate) fn failed(&mut self, message: String) {
        self.errors = vec![InputError::new("", message)];
    }

    fn show(&mut self, ui: &mut egui::Ui) {
        ui.label(tr(
            "Aus einer Vorlage, skaliert auf Spannweite und Abflugmasse.",
        ));
        ui.add_space(6.0);
        let mut changed = false;
        ui.horizontal(|ui| {
            ui.label(tr("Name"));
            let field = egui::TextEdit::singleline(&mut self.name).desired_width(320.0);
            let response = ui.add(field);
            changed |= response.changed();
            if !self.name_focused {
                // again until the closing menu has let go of it
                self.name_focused = response.has_focus();
                response.request_focus();
            }
        });
        for problem in self.values(NO_FILE_YET).problems() {
            if problem.path == "name" {
                ui.colored_label(status_critical(ui.visuals().dark_mode), problem.message);
            }
        }
        for template in Template::ALL {
            let own = self.template == template;
            if ui.radio(own, tr(template.label())).clicked() && !own {
                self.choose_template(template);
                changed = true;
            }
        }
        ui.weak(trf!(
            "Vorlage: {} m Spannweite, {} kg Abflugmasse",
            "Template: span {} m, take-off mass {} kg",
            self.template.span_m(),
            self.template.take_off_mass_kg()
        ));
        ui.add_space(6.0);
        let values = self.values(NO_FILE_YET);
        let mut problems = values.problems();
        problems.extend(self.errors.iter().cloned());
        let show_problems = |ui: &mut egui::Ui, key: &str| {
            for problem in problems.iter().filter(|p| p.path == key) {
                ui.colored_label(status_critical(ui.visuals().dark_mode), &problem.message);
            }
        };
        egui::Grid::new("new_project_size").show(ui, |ui| {
            let sizes = [
                (tr("Spannweite [m]"), &mut self.span_m, values.span_m, 0.05),
                (
                    tr("Abflugmasse [kg]"),
                    &mut self.take_off_mass_kg,
                    values.take_off_mass_kg,
                    1.0,
                ),
            ];
            for (label, entered, now, speed) in sizes {
                ui.label(label);
                let mut value = now;
                let field = DragValue::new(&mut value)
                    .range(LEAST_SIZE..=f64::INFINITY)
                    .speed(speed)
                    .max_decimals(3)
                    .update_while_editing(false);
                if ui.add(field).changed() && value != now {
                    *entered = Some(value);
                    changed = true;
                }
                ui.end_row();
            }
        });
        show_problems(ui, "span_m");
        show_problems(ui, "take_off_mass_kg");
        if !problems.iter().any(|p| p.path == "take_off_mass_kg") {
            ui.weak(trf!(
                "Leermasse {:.0} kg; Insassen bis {:.0} kg wie in der Vorlage: sie wachsen nicht mit",
                "Empty mass {:.0} kg; occupants up to {:.0} kg as in the template: they do not scale",
                values.empty_mass_kg(),
                self.template.occupants_kg()
            ));
        }
        ui.add_space(6.0);
        ui.strong(tr("Startwerte aus der Skalierung"));
        ui.weak(tr("Einen Wert anklicken, um ihn zu ändern."));
        for field in ScaledValue::ALL {
            let Some(now) = field.of(&values) else {
                continue;
            };
            changed |= self.scaled_value(ui, field, now);
            show_problems(ui, field.key());
        }
        ui.add_space(6.0);
        ui.label(tr(
            "Alle Maße, Massen, Geschwindigkeiten und Steifigkeiten sind danach Annahmen und zu ersetzen. Den Schwerpunkt prüfen: Die Insassen verschieben ihn gegenüber der Vorlage.",
        ));
        ui.colored_label(
            status_warning(ui.visuals().dark_mode),
            tr("Die Lagenzahlen sind die der Vorlage und für die neue Größe nicht nachgewiesen: rechnen, prüfen, Lagenaufbau anpassen oder optimieren."),
        );
        let shown = |path: &str| {
            ["name", "span_m", "take_off_mass_kg"].contains(&path)
                || (ScaledValue::ALL.iter()).any(|v| v.key() == path && v.of(&values).is_some())
        };
        for problem in problems.iter().filter(|p| !shown(&p.path)) {
            let text = if problem.path.is_empty() {
                problem.message.clone()
            } else {
                format!("{}: {}", problem.path, problem.message)
            };
            ui.colored_label(status_critical(ui.visuals().dark_mode), text);
        }
        if changed {
            // they belong to the entries before
            self.errors.clear();
        }
    }

    /// One start value: text, a field after a click; true: changed.
    fn scaled_value(&mut self, ui: &mut egui::Ui, field: ScaledValue, now: f64) -> bool {
        let mut changed = false;
        let (speed, decimals) = field.step();
        let entered = field.entered(&mut self.entered);
        ui.horizontal(|ui| {
            let selected = self.selected == Some(field);
            let text = format!("{}: {now:.decimals$}", field.label());
            if !selected {
                if ui.selectable_label(false, text).clicked() {
                    self.selected = Some(field);
                }
                if entered.is_some() {
                    ui.weak(tr("eingegeben"));
                }
                return;
            }
            ui.label(field.label());
            let mut value = now;
            let input = DragValue::new(&mut value)
                .speed(speed)
                .max_decimals(decimals)
                .update_while_editing(false);
            if ui.add(input).changed() && value != now {
                *entered = Some(value);
                changed = true;
            }
            if entered.is_some() && ui.button(tr("wie skaliert")).clicked() {
                *entered = None;
                changed = true;
            }
        });
        changed
    }
}

impl MulabitApp {
    /// Opens the start form; the opened project stays until the new one is
    /// computed.
    pub fn open_new_project_form(&mut self) {
        self.new_project = Some(Form::default());
    }

    /// The start form over the window. The caller leaves it out while another
    /// question or a job is open.
    pub(crate) fn draw_new_project(&mut self, ctx: &egui::Context) {
        let Some(form) = &mut self.new_project else {
            return;
        };
        let (mut create, mut cancel) = (false, false);
        // only the button closes it: a click beside the form keeps the entries
        egui::Modal::new(egui::Id::unique("new_project")).show(ctx, |ui| {
            ui.set_width(FORM_WIDTH_PX);
            ui.heading(tr("Neues Projekt"));
            let height = ctx.content_rect().height() - FORM_FRAME_PX;
            egui::ScrollArea::vertical()
                .max_height(height)
                // a modal offers less than the window has
                .min_scrolled_height(height)
                .show(ui, |ui| form.show(ui));
            ui.add_space(6.0);
            let valid = form.values(NO_FILE_YET).problems().is_empty();
            ui.horizontal(|ui| {
                let button = egui::Button::new(tr("Datei wählen und anlegen…"));
                create = ui.add_enabled(valid, button).clicked();
                cancel = ui.button(tr("Abbrechen")).clicked();
            });
        });
        if create {
            form.errors.clear();
            // what the entries alone do not show, before a file is chosen
            match new_project::create(&form.values(NO_FILE_YET)) {
                Ok(_) => self.request_action(PendingAction::New, ctx),
                Err(errors) => form.errors = errors.0,
            }
        } else if cancel {
            self.new_project = None;
        }
    }

    /// Asks for the file of [`Self::create_project`].
    pub(crate) fn new_project_dialog(&mut self) {
        let recent = self.persistent.recent_files.first();
        let mut dialog = self
            .background
            .file_dialog()
            .add_filter(tr("Flugzeugprojekt"), &[crate::app::PROJECT_EXTENSION]);
        if let Some(dir) = recent.and_then(|p| p.parent()) {
            dialog = dialog.set_directory(dir);
        }
        self.choose_path(dialog, PathChoice::Save, Self::create_project);
    }

    /// Creates the project of the form, computes it, then writes the file and
    /// opens it. If one of them fails, the form stays with the reason and the
    /// file is not written.
    pub fn create_project(&mut self, path: &Path) {
        let file = Self::project_file(path);
        let Some(form) = &mut self.new_project else {
            return;
        };
        let path = match file {
            Ok(path) => path,
            Err(message) => {
                form.failed(message);
                return;
            }
        };
        let stem = path.file_stem().unwrap_or_default().to_string_lossy();
        match new_project::create(&form.values(&stem)) {
            Ok(project) => self.load_project(&path, LoadKind::New(Box::new(project))),
            Err(errors) => form.errors = errors.0,
        }
    }
}
