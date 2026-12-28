//! The input tables of the project (masses, speeds, points, load cases): one
//! editor for all of them. A table opens with a click on its heading, the
//! fields of a row with a click on the row, a number with a click on it.
//! Fields, choices and changes: [`mulabit_core::project::table_edit`]; undo,
//! computation and saving: [`super::project_editor`]. The messages of the
//! validation and of the computation stand at the field they name.

use super::conditions::text_field;
use super::cross_sections::differs;
use super::project_editor::{command_bar, is_within, Problems};
use super::{definitions, status_critical, status_warning};
use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::trf;
use egui::{ComboBox, DragValue, RichText};
use mulabit_core::project::definition_edit::{self, DefinitionKind};
use mulabit_core::project::masses::{mass_case_sum_kg, MASS_SUM_TOLERANCE_KG};
use mulabit_core::project::table_edit::{
    self as edit, CgLimitsForm, Choice, Field, FieldInfo, FieldType, GeneratorUse, Table,
};
use mulabit_core::project::{LoadSource, Project};
use serde_json::{json, Value};

/// Relative change of a number per pixel of dragging [-].
const DRAG_SHARE: f64 = 0.002;
/// Smallest change of a number per pixel.
const DRAG_MIN: f64 = 0.001;
/// Decimals shown at most.
const DECIMALS: usize = 6;
/// Decimals of a mass taken from a sum [kg]: 1 g.
const SUM_DECIMALS: i32 = 3;
/// Height of the list of rows, longer lists scroll [px].
const LIST_HEIGHT_PX: f32 = 260.0;
/// Width of the labels, longer ones wrap, and of the drop-downs [px].
const LABEL_WIDTH_PX: f32 = 170.0;
const CHOICE_WIDTH_PX: f32 = 220.0;
/// Width of the messages at a field [px].
const MESSAGE_WIDTH_PX: f32 = 300.0;
/// Indent of the fields of a form below it [px].
const FORM_INDENT_PX: i8 = 12;
/// Width of the tables beside the results of a page and distance of the
/// results from them [px].
const EDITOR_WIDTH_PX: f32 = 500.0;
const RESULT_MARGIN_PX: i8 = 8;
/// The tables of the entered load cases.
const CASE_TABLES: [Table; 3] = [Table::WingCases, Table::TailCases, Table::FuselageCases];
/// Texts of several lines.
const LONG_TEXTS: [&str; 2] = ["note", "source"];

/// A row by its index and name: after an undo another row can have the index.
#[derive(Clone, Debug, PartialEq)]
struct Selected {
    table: Table,
    row: usize,
    name: Option<String>,
}

/// An entry of a map that is being named ([`Table::is_map`]).
struct NewEntry {
    table: Table,
    name: String,
    value: f64,
}

/// Answer to the last change, shown at its table.
struct Note {
    table: Table,
    text: String,
    refused: bool,
}

/// State of the tables of all pages.
#[derive(Default)]
pub struct State {
    selected: Option<Selected>,
    /// The number being edited ([`number_id`]).
    number: Option<String>,
    /// It gets the keyboard focus in this frame.
    focus: bool,
    new_entry: Option<NewEntry>,
    note: Option<Note>,
    /// The question whether generated load cases may replace the entered ones.
    replace_cases: bool,
    /// Table to open in the next frame.
    opening: Option<Table>,
}

impl State {
    /// Shows a row with its fields.
    pub fn open_row(&mut self, project: &Project, table: Table, row: usize) {
        self.select(project, table, Some(row));
        self.opening = Some(table);
    }

    fn select(&mut self, project: &Project, table: Table, row: Option<usize>) {
        self.selected = row.map(|row| Selected {
            table,
            row,
            name: row_name(table, edit::rows(project, table).get(row)),
        });
        self.number = None;
        self.new_entry = None;
        self.note = None;
        self.replace_cases = false;
    }

    /// The selected row of a table.
    fn row(&self, table: Table, rows: &[Value]) -> Option<usize> {
        let selected = self.selected.as_ref().filter(|s| s.table == table)?;
        let fits = |row: &Value| row_name(table, Some(row)) == selected.name;
        if rows.get(selected.row).is_some_and(fits) {
            return Some(selected.row);
        }
        selected.name.as_ref()?;
        rows.iter().position(fits)
    }

    fn open_number(&mut self, id: String) {
        self.number = Some(id);
        self.focus = true;
    }
}

fn row_name(table: Table, row: Option<&Value>) -> Option<String> {
    table.kind()?;
    let name = edit::value(row?, table.name_key())?.as_str()?;
    Some(name.to_string())
}

/// What a click or entry asks for; applied after drawing.
enum Action {
    Select(usize),
    /// Row, key, value.
    Set(usize, String, Value),
    /// Row and the sum of its mass case [kg].
    TakeSum(usize, f64),
    /// Row, key of the quantity, key of the form.
    Form(usize, &'static str, &'static str),
    Rename(DefinitionKind, String, String),
    Add,
    AddEntry(String, f64),
    Copy(usize),
    Remove(usize),
    Move(usize, usize),
    CgForm(CgLimitsForm),
    /// Generated load cases in place of the entered ones; false: leave it.
    ReplaceCases(bool),
}

/// A message of the validation or computation at its row.
struct Message {
    table: Table,
    /// None: at the table.
    row: Option<usize>,
    path: String,
    text: String,
}

/// The tables of a page with their rows and messages.
struct Page {
    project: Project,
    tables: Vec<(Table, Vec<Value>)>,
    messages: Vec<Message>,
    /// The project can be changed now.
    free: bool,
}

/// Path of a table in the project file, without the row.
fn table_path(project: &Project, table: Table) -> String {
    let path = edit::path(project, table, usize::MAX, "");
    path.split('[').next().unwrap_or_default().to_string()
}

impl Page {
    fn new(project: Project, tables: &[Table], problems: &Problems, free: bool) -> Page {
        let tables = tables.iter().filter(|t| edit::has_block(&project, **t));
        let tables: Vec<_> = tables.map(|t| (*t, edit::rows(&project, *t))).collect();
        let mut messages = Vec::new();
        for (path, text) in problems.all() {
            // the innermost table and row with the path
            let mut found: Option<(usize, Table, Option<usize>)> = None;
            for (table, rows) in &tables {
                let own = table_path(&project, *table);
                if !is_within(path, &own) {
                    continue;
                }
                let rows = (0..rows.len()).map(|row| {
                    let own = edit::path(&project, *table, row, "");
                    (own, Some(row))
                });
                for (own, row) in std::iter::once((own, None)).chain(rows) {
                    let nearer = found.is_none_or(|(length, ..)| own.len() >= length);
                    if is_within(path, &own) && nearer {
                        found = Some((own.len(), *table, row));
                    }
                }
            }
            if let Some((_, table, row)) = found {
                messages.push(Message {
                    table,
                    row,
                    path: path.to_string(),
                    text: text.to_string(),
                });
            }
        }
        Page {
            project,
            tables,
            messages,
            free,
        }
    }

    fn of_table(&self, table: Table) -> impl Iterator<Item = &Message> {
        self.messages.iter().filter(move |m| m.table == table)
    }
}

/// The tables, each behind its heading, with undo, computing and saving.
pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui, tables: &[Table]) {
    let Some(state) = app.project.as_ref() else {
        return;
    };
    let project = state.built.input_project().clone();
    let problems = Problems::of(app, &project);
    let shown: Vec<String> = tables.iter().map(|t| table_path(&project, *t)).collect();
    let shown: Vec<&str> = shown.iter().map(String::as_str).collect();
    problems.show_elsewhere(ui, &shown);
    command_bar(app, ui, problems.valid());
    ui.separator();
    let page = Page::new(project, tables, &problems, app.project_locked().is_none());
    let state = &mut app.input_tables;
    let mut action = None;
    for (table, rows) in &page.tables {
        let label = tr(table.label());
        let label = if table.is_single_row() {
            label.to_string()
        } else {
            format!("{label} ({})", rows.len())
        };
        let mut heading = RichText::new(label);
        if page.of_table(*table).next().is_some() {
            heading = heading
                .color(status_critical(ui.visuals().dark_mode))
                .strong();
        }
        egui::CollapsingHeader::new(heading)
            .id_salt(("record_table", table.label()))
            .open(state.opening.take_if(|t| t == table).map(|_| true))
            .show(ui, |ui| {
                let mut asked = None;
                table_content(ui, &page, *table, rows, state, &mut asked);
                if let Some(asked) = asked {
                    action = Some((*table, asked));
                }
            });
    }
    if let Some((table, action)) = action {
        apply(app, table, action);
    }
}

/// The tables beside the results of a page.
pub fn show_beside(
    app: &mut MulabitApp,
    ui: &mut egui::Ui,
    page: &'static str,
    tables: &[Table],
    results: impl FnOnce(&mut MulabitApp, &mut egui::Ui),
) {
    egui::Panel::left(page)
        .resizable(true)
        .default_size(EDITOR_WIDTH_PX)
        .show(ui, |ui| {
            egui::ScrollArea::both()
                .auto_shrink(false)
                .show(ui, |ui| show(app, ui, tables));
        });
    // the panel leaves no gap
    let margin = egui::Margin {
        left: RESULT_MARGIN_PX,
        ..Default::default()
    };
    let frame = egui::Frame::NONE.inner_margin(margin);
    frame.show(ui, |ui| results(app, ui));
}

/// What the load generator does without the value; None: it does not read it.
fn generator_hint(project: &Project, table: Table, row: usize, key: &str) -> Option<&'static str> {
    Some(match edit::generator_use(project, table, row, key)? {
        GeneratorUse::Required => {
            tr("Die Lastfallerzeugung braucht diesen Wert: Ohne ihn bricht die Berechnung ab.")
        }
        GeneratorUse::IfPresent => tr(
            "Die Lastfallerzeugung liest diesen Wert: Ohne ihn fallen die Lastfälle oder Böenlinien bei dieser Geschwindigkeit weg.",
        ),
        GeneratorUse::ReplacesAircraftSpeed => tr(
            "Die Lastfallerzeugung liest diesen Wert: Ohne ihn gilt die VA des Flugzeugs.",
        ),
    })
}

/// Asks before generated load cases replace the entered ones.
fn replace_question(ui: &mut egui::Ui, page: &Page, action: &mut Option<Action>) {
    let project = &page.project;
    let counts = CASE_TABLES.map(|t| edit::rows(project, t).len());
    if project.load_cases.source == LoadSource::Regulation || counts == [0; 3] {
        return;
    }
    let [wing, tail, fuselage] = counts;
    let color = status_warning(ui.visuals().dark_mode);
    let text = trf!(
        "{wing} + {tail} + {fuselage} eingegebene Lastfälle (Flügel, Höhenleitwerk, Rumpf) werden entfernt.",
        "{wing} + {tail} + {fuselage} entered load cases (wing, horizontal tail, fuselage) will be removed."
    );
    ui.colored_label(color, text);
    let mut uses = Vec::new();
    for (table, count) in CASE_TABLES.into_iter().zip(counts) {
        for row in 0..count {
            for label in definitions::use_labels(project, &edit::uses(project, table, row)) {
                if !uses.contains(&label) {
                    uses.push(label);
                }
            }
        }
    }
    if !uses.is_empty() {
        ui.colored_label(color, tr("Ihre Titel stehen noch in:"));
        for place in uses {
            ui.label(format!("• {place}"));
        }
    }
    ui.add_enabled_ui(page.free, |ui| {
        ui.horizontal(|ui| {
            if ui.button(tr("Entfernen und erzeugen")).clicked() {
                *action = Some(Action::ReplaceCases(true));
            }
            if ui.button(tr("Abbrechen")).clicked() {
                *action = Some(Action::ReplaceCases(false));
            }
        });
    });
}

fn message(ui: &mut egui::Ui, text: &str) {
    let text = RichText::new(text).color(status_critical(ui.visuals().dark_mode));
    ui.scope(|ui| {
        ui.set_max_width(MESSAGE_WIDTH_PX);
        ui.add(egui::Label::new(text).wrap());
    });
}

fn table_content(
    ui: &mut egui::Ui,
    page: &Page,
    table: Table,
    rows: &[Value],
    state: &mut State,
    action: &mut Option<Action>,
) {
    if let Some(note) = state.note.as_ref().filter(|n| n.table == table) {
        if note.refused {
            message(ui, &note.text);
        } else {
            ui.weak(&note.text);
        }
    }
    for m in page.of_table(table).filter(|m| m.row.is_none()) {
        message(ui, &m.text);
    }
    if table == Table::LoadSource && state.replace_cases {
        replace_question(ui, page, action);
    }
    let limits = edit::cg_limits_form(&page.project);
    if table == Table::CgLimits {
        ui.add_enabled_ui(page.free, |ui| {
            ui.horizontal_wrapped(|ui| {
                for form in CgLimitsForm::ALL {
                    let own = form == limits;
                    if ui.selectable_label(own, tr(form.label())).clicked() && !own {
                        *action = Some(Action::CgForm(form));
                    }
                }
            });
        });
    }
    // a block with one row needs no list
    let one_row =
        table.is_single_row() || table == Table::CgLimits && limits != CgLimitsForm::ByMass;
    let selected = if one_row {
        (!rows.is_empty()).then_some(0)
    } else {
        state.row(table, rows)
    };
    if table != Table::CgLimits || !one_row {
        ui.add_enabled_ui(page.free, |ui| {
            ui.horizontal_wrapped(|ui| {
                buttons(ui, page, table, rows.len(), selected, state, action);
            });
            new_entry(ui, table, state, action);
        });
        // before the row is deleted; the button says it too
        if let Some(hint) = selected.and_then(|r| generator_hint(&page.project, table, r, "")) {
            ui.weak(hint);
        }
    }
    if !one_row && !rows.is_empty() {
        egui::ScrollArea::vertical()
            .id_salt(("record_rows", table.label()))
            .max_height(LIST_HEIGHT_PX)
            .show(ui, |ui| list(ui, page, table, rows, selected, action));
    }
    if let Some((row, content)) = selected.and_then(|row| Some((row, rows.get(row)?))) {
        ui.add_space(4.0);
        fields(ui, page, table, row, content, state, action);
        ui.add_space(6.0);
    }
}

/// New, copy, delete, move.
fn buttons(
    ui: &mut egui::Ui,
    page: &Page,
    table: Table,
    count: usize,
    selected: Option<usize>,
    state: &mut State,
    action: &mut Option<Action>,
) {
    if table == Table::LoadSource {
        return;
    }
    let project = &page.project;
    if table.is_map() {
        ComboBox::from_id_salt(("record_new", table.label()))
            .selected_text(tr("Neu"))
            .show_ui(ui, |ui| {
                let mut start = |ui: &mut egui::Ui, label: &str, name: &str| {
                    if ui.selectable_label(false, label).clicked() {
                        state.new_entry = Some(NewEntry {
                            table,
                            name: name.to_string(),
                            value: 0.0,
                        });
                    }
                };
                for name in edit::entry_names(project, table) {
                    start(ui, name, name);
                }
                start(ui, tr("eigener Name …"), "");
            });
    } else if !table.is_single_row() {
        if ui.button(tr("Neu")).clicked() {
            *action = Some(Action::Add);
        }
    } else if count == 0 {
        let label = match table {
            Table::MassSummary => tr("Massenaufstellung anlegen"),
            _ => tr("anlegen"),
        };
        let button = ui.button(label);
        let button = match table {
            Table::MassSummary => button.on_hover_text(tr(
                "Beginnt mit der größten Masse der Massenfälle ohne Kraftstoff als angenommener Leermasse; die Annahme steht in der Bemerkung.",
            )),
            _ => button,
        };
        if button.clicked() {
            *action = Some(Action::Add);
        }
        return;
    }
    if table.kind().is_some() {
        let copy = ui.add_enabled(selected.is_some(), egui::Button::new(tr("Kopieren")));
        if let (true, Some(row)) = (copy.clicked(), selected) {
            *action = Some(Action::Copy(row));
        }
    }
    let can_remove = selected.is_some_and(|row| edit::can_remove(project, table, row));
    let mut delete = ui.add_enabled(can_remove, egui::Button::new(tr("Löschen")));
    if let (false, Some(row)) = (can_remove, selected) {
        delete = delete.on_disabled_hover_ui(|ui| {
            let uses = edit::uses(project, table, row);
            if uses.is_empty() {
                ui.label(tr("Andere Angaben des Projekts brauchen diesen Block."));
            } else {
                let list = definitions::use_labels(project, &uses).join("\n");
                ui.label(trf!("wird verwendet von:\n{list}", "is used by:\n{list}"));
            }
        });
    }
    if let Some(hint) = selected.and_then(|row| generator_hint(project, table, row, "")) {
        delete = delete.on_hover_text(hint);
    }
    if let (true, Some(row)) = (delete.clicked(), selected) {
        *action = Some(Action::Remove(row));
    }
    if table.can_move() {
        let up = selected.filter(|row| *row > 0).map(|row| (row, row - 1));
        let down = selected
            .filter(|row| row + 1 < count)
            .map(|row| (row, row + 1));
        for (symbol, hint, target) in [("⬆", tr("nach oben"), up), ("⬇", tr("nach unten"), down)]
        {
            let button = ui.add_enabled(target.is_some(), egui::Button::new(symbol));
            if let (true, Some((from, to))) = (button.on_hover_text(hint).clicked(), target) {
                *action = Some(Action::Move(from, to));
            }
        }
    }
}

/// Name and value of a new entry of a map.
fn new_entry(ui: &mut egui::Ui, table: Table, state: &mut State, action: &mut Option<Action>) {
    let Some(entry) = state.new_entry.as_mut().filter(|e| e.table == table) else {
        return;
    };
    let mut cancelled = false;
    ui.horizontal(|ui| {
        ui.add(
            egui::TextEdit::singleline(&mut entry.name)
                .hint_text(tr("Name"))
                .desired_width(LABEL_WIDTH_PX),
        );
        ui.add(DragValue::new(&mut entry.value).max_decimals(DECIMALS));
        let named = !entry.name.trim().is_empty();
        let add = ui.add_enabled(named, egui::Button::new(tr("anlegen")));
        if add.clicked() {
            *action = Some(Action::AddEntry(entry.name.clone(), entry.value));
        }
        cancelled = ui.button(tr("Abbrechen")).clicked();
    });
    if cancelled {
        state.new_entry = None;
    }
}

/// "Masse [kg]".
fn label_with_unit(field: &Field) -> String {
    let label = tr(field.label);
    if field.unit.is_empty() {
        label.to_string()
    } else {
        format!("{label} [{}]", field.unit)
    }
}

/// A number with at most [`DECIMALS`] decimals.
fn number_text(value: f64) -> String {
    let text = format!("{value:.DECIMALS$}");
    text.trim_end_matches('0').trim_end_matches('.').to_string()
}

/// Label of the key of a choice.
fn choice_text(choices: &[Choice], key: &str) -> String {
    let label = choices.iter().find(|c| c.value == key).map(|c| &c.label);
    let label = label.filter(|label| !label.is_empty());
    label.map_or_else(|| key.to_string(), |label| tr(label).to_string())
}

/// A value in words.
fn value_text(project: &Project, table: Table, field: &Field, value: Option<&Value>) -> String {
    let choice_type = |info: &FieldInfo| {
        matches!(
            info.field_type,
            FieldType::Choice(_) | FieldType::ChoiceList(_)
        )
    };
    let text = |key: &str| {
        if edit::info(table, field.key).is_some_and(choice_type) {
            choice_text(&edit::choices(project, table, field.key), key)
        } else {
            key.to_string()
        }
    };
    match value {
        Some(Value::String(key)) => text(key),
        Some(Value::Bool(true)) => tr("ja").to_string(),
        Some(Value::Bool(false)) => tr("nein").to_string(),
        Some(Value::Number(number)) => number.as_f64().map_or(String::new(), number_text),
        Some(Value::Array(list)) if !list.is_empty() => {
            let names: Vec<String> = list.iter().filter_map(Value::as_str).map(text).collect();
            names.join(", ")
        }
        _ => "–".to_string(),
    }
}

/// A cell of the list: a value or, of a quantity with forms, the values of
/// its form with their units.
fn cell_text(project: &Project, table: Table, row: &Value, field: &Field) -> String {
    if field.forms.is_empty() {
        return value_text(project, table, field, edit::value(row, field.key));
    }
    match edit::form_of(row, field) {
        None => "–".to_string(),
        Some(form) if form.fields.is_empty() => tr(form.label).to_string(),
        Some(form) => {
            let parts = form.fields.iter().map(|part| {
                let text = value_text(project, table, part, edit::value(row, part.key));
                format!("{text} {}", part.unit)
            });
            parts.collect::<Vec<_>>().join(", ")
        }
    }
}

fn list(
    ui: &mut egui::Ui,
    page: &Page,
    table: Table,
    rows: &[Value],
    selected: Option<usize>,
    action: &mut Option<Action>,
) {
    let columns: Vec<&Field> = edit::fields(table).iter().filter(|f| f.in_list).collect();
    egui::Grid::new(("record_list", table.label()))
        .striped(true)
        .show(ui, |ui| {
            for field in &columns {
                ui.weak(label_with_unit(field));
            }
            ui.end_row();
            for (index, row) in rows.iter().enumerate() {
                let mut columns = columns.iter();
                let messages = page.of_table(table).filter(|m| m.row == Some(index));
                let messages: Vec<&str> = messages.map(|m| m.text.as_str()).collect();
                if let Some(first) = columns.next() {
                    let mut text = RichText::new(cell_text(&page.project, table, row, first));
                    if !messages.is_empty() {
                        text = text.color(status_critical(ui.visuals().dark_mode)).strong();
                    }
                    let mut name = ui.selectable_label(selected == Some(index), text);
                    if !messages.is_empty() {
                        name = name.on_hover_text(messages.join("\n"));
                    }
                    if name.clicked() {
                        *action = Some(Action::Select(index));
                    }
                }
                for field in columns {
                    ui.label(cell_text(&page.project, table, row, field));
                }
                ui.end_row();
            }
        });
}

/// The number at a key of a row.
fn number_id(table: Table, row: usize, key: &str) -> String {
    format!("{} {row} {key}", table.label())
}

/// The row whose fields are drawn.
struct Row<'a> {
    page: &'a Page,
    table: Table,
    index: usize,
    content: &'a Value,
}

/// The fields of the selected row.
fn fields(
    ui: &mut egui::Ui,
    page: &Page,
    table: Table,
    index: usize,
    content: &Value,
    state: &mut State,
    action: &mut Option<Action>,
) {
    let project = &page.project;
    let shown = edit::fields_of(table, content);
    let row_path = edit::path(project, table, index, "");
    // every message at the innermost field with its path, else at the row
    let mut at_field: Vec<(Option<&str>, &str)> = Vec::new();
    for m in page.of_table(table).filter(|m| m.row == Some(index)) {
        let paths = shown
            .iter()
            .map(|f| (f.key, edit::path(project, table, index, f.key)));
        let fits = paths.filter(|(_, path)| *path != row_path && is_within(&m.path, path));
        let nearest = fits.max_by_key(|(_, path)| path.len());
        at_field.push((nearest.map(|(key, _)| key), &m.text));
    }
    for (_, text) in at_field.iter().filter(|(key, _)| key.is_none()) {
        message(ui, text);
    }
    let row = Row {
        page,
        table,
        index,
        content,
    };
    egui::Grid::new(("record_fields", table.label()))
        .num_columns(2)
        .striped(true)
        .show(ui, |ui| {
            for field in shown {
                let Some(info) = edit::info(table, field.key) else {
                    continue;
                };
                let own = edit::fields(table).iter().any(|f| f.key == field.key);
                let indent = if own { 0 } else { FORM_INDENT_PX };
                let margin = egui::Margin {
                    left: indent,
                    ..Default::default()
                };
                egui::Frame::NONE.inner_margin(margin).show(ui, |ui| {
                    ui.set_max_width(LABEL_WIDTH_PX);
                    ui.add(egui::Label::new(label_with_unit(field)).wrap())
                        .on_hover_text(format!("{}\n{}", field.key, info.description));
                });
                ui.vertical(|ui| {
                    ui.add_enabled_ui(page.free, |ui| {
                        ui.horizontal(|ui| row.field(ui, field, info, state, action));
                        if matches!(info.field_type, FieldType::NumberMap(_)) {
                            row.entries(ui, field, state, action);
                        }
                    });
                    if table == Table::MassCases && field.key == "mass_kg" {
                        row.mass_sum(ui, action);
                    }
                    for (_, text) in at_field.iter().filter(|(key, _)| *key == Some(field.key)) {
                        message(ui, text);
                    }
                });
                ui.end_row();
            }
        });
    if let (Some(kind), Some(name)) = (table.kind(), row_name(table, Some(content))) {
        // "not used" would contradict the hint at the row
        let read = generator_hint(project, table, index, "").is_some();
        if !read || !edit::uses(project, table, index).is_empty() {
            definitions::used_by(ui, project, kind, &name);
        }
    }
}

impl Row<'_> {
    fn set(&self, key: &str, value: Value) -> Option<Action> {
        Some(Action::Set(self.index, key.to_string(), value))
    }

    /// The control of a field and the button that makes it absent.
    fn field(
        &self,
        ui: &mut egui::Ui,
        field: &'static Field,
        info: &FieldInfo,
        state: &mut State,
        action: &mut Option<Action>,
    ) {
        let (project, table, key) = (&self.page.project, self.table, field.key);
        let id = number_id(table, self.index, key);
        let present = edit::value(self.content, key);
        let text = present.and_then(Value::as_str);
        match &info.field_type {
            FieldType::Name(kind) => {
                let name = text.unwrap_or_default();
                if definition_edit::fixed_names(project, *kind).contains(&name) {
                    ui.label(name).on_hover_text(tr(
                        "Fester Name, den das Programm liest: nicht umbenennbar",
                    ));
                } else if let Some(new) = text_field(ui, &id, name, false) {
                    *action = Some(Action::Rename(*kind, name.to_string(), new));
                }
            }
            FieldType::Text => {
                let long = LONG_TEXTS.contains(&key);
                if let Some(new) = text_field(ui, &id, text.unwrap_or_default(), long) {
                    *action = self.set(key, json!(new));
                }
            }
            FieldType::Bool => {
                let default = info.default.as_ref().and_then(Value::as_bool);
                let now = present.and_then(Value::as_bool).or(default);
                let mut on = now.unwrap_or(false);
                if ui.checkbox(&mut on, "").changed() {
                    *action = self.set(key, json!(on));
                }
            }
            FieldType::Number | FieldType::Integer => {
                let default = info.default.as_ref();
                self.number(ui, key, present, default, state, action);
            }
            FieldType::Forms => {
                let now = edit::form_of(self.content, field);
                ComboBox::from_id_salt(&id)
                    .width(CHOICE_WIDTH_PX)
                    .selected_text(now.map_or("–", |form| tr(form.label)))
                    .show_ui(ui, |ui| {
                        for form in field.forms {
                            let own = now.is_some_and(|now| now.key == form.key);
                            if ui.selectable_label(own, tr(form.label)).clicked() && !own {
                                *action = Some(Action::Form(self.index, key, form.key));
                            }
                        }
                    });
            }
            FieldType::Choice(_) | FieldType::Reference(_) => {
                let now = match text {
                    Some(_) => value_text(project, table, field, present),
                    None => tr("nicht angegeben").to_string(),
                };
                if let Some(chosen) = self.choose(ui, field, &now, &|key| Some(key) == text) {
                    *action = self.set(key, json!(chosen));
                }
            }
            FieldType::ReferenceOrNumber(_) => {
                let open = state.number.as_ref() == Some(&id);
                let is_number = present.is_some_and(Value::is_number);
                let now = match text {
                    _ if open || is_number => tr("Zahl"),
                    Some(name) => name,
                    None => tr("nicht angegeben"),
                };
                let choices = edit::choices(project, table, key);
                ComboBox::from_id_salt(&id)
                    .selected_text(now)
                    .show_ui(ui, |ui| {
                        if ui.selectable_label(open || is_number, tr("Zahl")).clicked() {
                            state.open_number(id.clone());
                        }
                        for choice in &choices {
                            let own = text == Some(&choice.value) && !open;
                            if ui.selectable_label(own, &choice.value).clicked() {
                                state.number = None;
                                *action = self.set(key, json!(choice.value));
                            }
                        }
                    });
                if open || is_number {
                    let number = present.filter(|_| is_number);
                    self.number(ui, key, number, None, state, action);
                }
            }
            FieldType::ChoiceList(_) | FieldType::ReferenceList(_) => {
                self.name_list(ui, field, present, action);
            }
            FieldType::NumberMap(_) => {
                let entries = present.and_then(Value::as_object);
                let listed = |name: &str| entries.is_some_and(|e| e.contains_key(name));
                if let Some(name) = self.choose(ui, field, tr("hinzufügen"), &listed) {
                    // entered with its value, so there is none to assume
                    let key = format!("{key}.{name}");
                    state.open_number(number_id(table, self.index, &key));
                }
            }
        }
        let is_default = present.is_none() || present == info.default.as_ref();
        let is_map = matches!(info.field_type, FieldType::NumberMap(_));
        if edit::can_clear(table, key) && !is_default && !is_map {
            let clear = ui.small_button("✖");
            if clear.on_hover_text(tr("Angabe entfernen")).clicked() {
                state.number = None;
                *action = self.set(key, Value::Null);
            }
        }
    }

    /// A drop-down of the values a field can have; the chosen one. `marked`:
    /// those it has already, which cannot be chosen again.
    fn choose(
        &self,
        ui: &mut egui::Ui,
        field: &Field,
        now: &str,
        marked: &dyn Fn(&str) -> bool,
    ) -> Option<String> {
        let mut chosen = None;
        let id = number_id(self.table, self.index, field.key);
        ComboBox::from_id_salt(("choice", id))
            .width(CHOICE_WIDTH_PX)
            .selected_text(now)
            .show_ui(ui, |ui| {
                let choices = edit::choices(&self.page.project, self.table, field.key);
                if choices.is_empty() {
                    ui.weak(tr("nichts zur Auswahl"));
                }
                for choice in &choices {
                    let own = marked(&choice.value);
                    let value = json!(choice.value);
                    let text = value_text(&self.page.project, self.table, field, Some(&value));
                    if ui.selectable_label(own, text).clicked() && !own {
                        chosen = Some(choice.value.clone());
                    }
                }
            });
        chosen
    }

    /// A number: a text until it is clicked.
    fn number(
        &self,
        ui: &mut egui::Ui,
        key: &str,
        present: Option<&Value>,
        default: Option<&Value>,
        state: &mut State,
        action: &mut Option<Action>,
    ) {
        let id = number_id(self.table, self.index, key);
        let default = default.and_then(Value::as_f64);
        let now = present.and_then(Value::as_f64);
        if state.number.as_ref() != Some(&id) {
            let text = match (now, default) {
                (Some(now), _) => RichText::new(number_text(now)),
                (None, Some(default)) => {
                    let default = number_text(default);
                    RichText::new(trf!("Standard: {default}", "Default: {default}")).weak()
                }
                (None, None) => RichText::new(tr("nicht angegeben")).weak(),
            };
            if ui
                .selectable_label(false, text)
                .on_hover_text(tr("Klick: Zahl ändern"))
                .clicked()
            {
                state.open_number(id);
            }
            return;
        }
        let is_integer =
            edit::info(self.table, key).is_some_and(|i| i.field_type == FieldType::Integer);
        let start = now.or(default).unwrap_or(0.0);
        let mut value = start;
        let decimals = if is_integer { 0 } else { DECIMALS };
        let mut field = DragValue::new(&mut value)
            .speed((start.abs() * DRAG_SHARE).max(DRAG_MIN))
            .max_decimals(decimals)
            .update_while_editing(false);
        if is_integer {
            field = field.range(0.0..=f64::from(u32::MAX));
        }
        let response = ui.add(field);
        if std::mem::take(&mut state.focus) {
            response.request_focus();
        }
        // an absent number can be entered as it is shown
        let confirmed =
            now.is_none() && response.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
        if confirmed || response.changed() && differs(value, start, decimals) {
            let value = if is_integer {
                json!(value as u64)
            } else {
                json!(value)
            };
            *action = self.set(key, value);
        } else if now.is_none() && response.lost_focus() {
            // left without a value: not a number of the project
            state.number = None;
        }
    }

    /// The entries of a [`FieldType::NumberMap`], also the one being entered.
    fn entries(
        &self,
        ui: &mut egui::Ui,
        field: &Field,
        state: &mut State,
        action: &mut Option<Action>,
    ) {
        let entries = edit::value(self.content, field.key).and_then(Value::as_object);
        let mut names: Vec<String> = entries.into_iter().flatten().map(|e| e.0.clone()).collect();
        let prefix = number_id(self.table, self.index, &format!("{}.", field.key));
        let pending = state.number.as_ref().and_then(|n| n.strip_prefix(&prefix));
        let pending = pending.filter(|name| !names.iter().any(|n| n == name));
        if let Some(pending) = pending.map(String::from) {
            names.push(pending);
        }
        for name in names {
            let key = format!("{}.{name}", field.key);
            let value = entries.and_then(|e| e.get(&name));
            ui.horizontal(|ui| {
                ui.label(&name);
                self.number(ui, &key, value, None, state, action);
                let mut clear = ui.small_button("✖");
                let hint = generator_hint(&self.page.project, self.table, self.index, &key);
                if let Some(hint) = hint {
                    clear = clear.on_hover_text(hint);
                }
                if clear.clicked() {
                    state.number = None;
                    if value.is_some() {
                        *action = self.set(&key, Value::Null);
                    }
                }
            });
        }
    }

    /// Several names, each to be removed, and a drop-down with the others.
    fn name_list(
        &self,
        ui: &mut egui::Ui,
        field: &Field,
        present: Option<&Value>,
        action: &mut Option<Action>,
    ) {
        let names = present.and_then(Value::as_array).cloned();
        let names = names.unwrap_or_default();
        ui.vertical(|ui| {
            for (k, name) in names.iter().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(value_text(
                        &self.page.project,
                        self.table,
                        field,
                        Some(name),
                    ));
                    if ui.small_button("✖").clicked() {
                        let mut left = names.clone();
                        left.remove(k);
                        *action = self.set(field.key, Value::Array(left));
                    }
                });
            }
            let listed = |key: &str| names.iter().any(|n| n.as_str() == Some(key));
            if let Some(name) = self.choose(ui, field, tr("hinzufügen"), &listed) {
                let mut more = names.clone();
                more.push(json!(name));
                *action = self.set(field.key, Value::Array(more));
            }
        });
    }

    /// What the mass case adds up to, with the way to take that mass.
    fn mass_sum(&self, ui: &mut egui::Ui, action: &mut Option<Action>) {
        let project = &self.page.project;
        let case = project.mass_cases.get(self.index);
        let Some((case, sum)) = case.and_then(|c| Some((c, mass_case_sum_kg(project, c)?))) else {
            return;
        };
        let text = trf!(
            "Summe {:.2} kg, Massenfall {:.2} kg",
            "Sum {:.2} kg, mass case {:.2} kg",
            sum,
            case.mass_kg
        );
        if (sum - case.mass_kg).abs() <= MASS_SUM_TOLERANCE_KG {
            ui.weak(text);
            return;
        }
        ui.colored_label(status_warning(ui.visuals().dark_mode), text);
        let take = ui.add_enabled(self.page.free, egui::Button::new(tr("Summe übernehmen")));
        if take.clicked() {
            let scale = 10f64.powi(SUM_DECIMALS);
            *action = Some(Action::TakeSum(self.index, (sum * scale).round() / scale));
        }
    }
}

/// True: refused, the project has nothing to start the load generator with.
fn set_load_source(app: &mut MulabitApp, source: LoadSource) -> bool {
    let mut refused = false;
    app.edit_project(None, |p| {
        refused = !edit::set_load_source(p, source);
        !refused
    });
    refused
}

fn apply(app: &mut MulabitApp, table: Table, action: Action) {
    let nothing_to_start =
        tr("Nicht möglich: Dem Projekt fehlt eine Angabe, mit der das beginnen könnte.");
    // the row to select afterwards; None: the selection stays
    let mut target: Option<Option<usize>> = None;
    let mut refusal = None;
    let mut done = None;
    app.input_tables.replace_cases = false;
    match action {
        Action::Select(row) => target = Some(Some(row)),
        Action::Set(_, _, value) if table == Table::LoadSource => {
            let project = app.project.as_ref().map(|p| p.built.input_project());
            let entered = |p: &Project| CASE_TABLES.iter().any(|t| !edit::rows(p, *t).is_empty());
            let generated = value == json!(LoadSource::Regulation);
            if generated && project.is_some_and(entered) {
                app.input_tables.replace_cases = true;
            } else {
                let source = match generated {
                    true => LoadSource::Regulation,
                    false => LoadSource::Explicit,
                };
                refusal = set_load_source(app, source).then(|| nothing_to_start.to_string());
            }
        }
        Action::ReplaceCases(false) => {}
        Action::ReplaceCases(true) => {
            let refused = set_load_source(app, LoadSource::Regulation);
            refusal = refused.then(|| nothing_to_start.to_string());
        }
        Action::Set(row, key, value) => {
            // dragging a number is one step
            let step = value.is_number().then(|| number_id(table, row, &key));
            let mut fits = true;
            app.edit_project(step, |p| {
                fits = edit::set(p, table, row, &key, value);
                fits
            });
            if !fits {
                refusal = Some(tr("Der Wert passt nicht: nichts geändert.").to_string());
            }
        }
        Action::TakeSum(row, sum) => {
            app.edit_project(None, |p| edit::set(p, table, row, "mass_kg", json!(sum)));
        }
        Action::Form(row, key, form) => {
            let mut fits = true;
            app.edit_project(None, |p| {
                fits = edit::set_form(p, table, row, key, form);
                fits
            });
            if !fits {
                refusal = Some(nothing_to_start.to_string());
            }
        }
        Action::Rename(kind, old, new) => {
            let mut result = Ok(());
            let mut uses = 0;
            let changed = app.edit_project(None, |p| {
                uses = definition_edit::used_by(p, kind, &old).len();
                result = definition_edit::rename(p, kind, &old, &new);
                result.is_ok()
            });
            let project = app.project.as_ref().map(|p| p.built.input_project());
            if let (Err(error), Some(project)) = (&result, project) {
                refusal = Some(definitions::error_text(project, error));
            } else if let (true, Some(project)) = (changed, project) {
                let selected = app.input_tables.selected.as_ref().map(|s| s.row);
                // entries of a map move to another place
                let row = match table.is_map() {
                    true => edit::row_named(project, table, new.trim()),
                    false => selected,
                };
                target = Some(row);
                done = Some(trf!(
                    "Umbenannt, Verweise geändert: {uses}",
                    "Renamed, references changed: {uses}"
                ));
            }
        }
        Action::Add | Action::AddEntry(..) | Action::Copy(_) => {
            let mut new = None;
            app.edit_project(None, |p| {
                new = match &action {
                    Action::Copy(row) => edit::copy(p, table, *row),
                    Action::AddEntry(name, value) => edit::add_entry(p, table, name, *value),
                    _ => edit::add(p, table),
                };
                new.is_some()
            });
            match (new, action) {
                (Some(row), _) => target = Some(Some(row)),
                (None, Action::AddEntry(name, _)) => {
                    refusal = Some(trf!("„{name}“ gibt es schon.", "“{name}” exists already."));
                }
                _ => refusal = Some(nothing_to_start.to_string()),
            }
        }
        Action::Remove(row) => {
            app.edit_project(None, |p| edit::remove(p, table, row));
            target = Some(None);
        }
        Action::Move(from, to) => {
            app.edit_project(None, |p| edit::move_row(p, table, from, to));
            target = Some(Some(to));
        }
        Action::CgForm(form) => {
            let mut fits = true;
            app.edit_project(None, |p| {
                fits = edit::set_cg_limits_form(p, form);
                fits
            });
            if !fits {
                refusal = Some(nothing_to_start.to_string());
            }
            target = Some(None);
        }
    }
    let state = &mut app.input_tables;
    state.note = None;
    if let (Some(row), Some(project)) = (target, app.project.as_ref()) {
        state.select(project.built.input_project(), table, row);
    }
    let refused = refusal.is_some();
    state.note = refusal.or(done).map(|text| Note {
        table,
        text,
        refused,
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::Nav;
    use std::path::PathBuf;

    /// Every row of every table with its fields, without a message in an
    /// example; the first rows also with each number being edited.
    #[test]
    fn every_row_is_drawn() {
        for file in [
            "legacy/LEGACY_PROJECT.json",
            "legacy/LEGACY_PROJECT_EXPLICIT.json",
            "varieze/VARIEZE_PROJECT.json",
        ] {
            let mut app = MulabitApp::default();
            let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples");
            app.open_project(&path.join(file));
            app.persistent.nav = Nav::ProjectMasses;
            let project = app.project.as_ref().unwrap().built.input_project().clone();
            let ctx = egui::Context::default();
            let draw = |app: &mut MulabitApp, table: Table| -> Vec<String> {
                let mut texts = Vec::new();
                for open in [true, false] {
                    let output = ctx.run_ui(Default::default(), |ui| {
                        let page = Page::new(
                            project.clone(),
                            &Table::ALL,
                            &Problems::of(app, &project),
                            true,
                        );
                        assert!(page.messages.is_empty(), "{file}");
                        let rows = edit::rows(&project, table);
                        let state = &mut app.input_tables;
                        table_content(ui, &page, table, &rows, state, &mut None);
                    });
                    texts = Vec::new();
                    for shape in &output.shapes {
                        if let egui::Shape::Text(t) = &shape.shape {
                            texts.push(t.galley.text().to_string());
                        }
                    }
                    assert!(open || !texts.is_empty() || !edit::has_block(&project, table));
                }
                texts
            };
            for table in Table::ALL {
                for (index, row) in edit::rows(&project, table).iter().enumerate() {
                    app.input_tables.select(&project, table, Some(index));
                    let texts = draw(&mut app, table);
                    for field in edit::fields_of(table, row) {
                        let label = label_with_unit(field);
                        assert!(texts.contains(&label), "{file}: {table:?} {label}");
                        let info = edit::info(table, field.key).unwrap();
                        if index == 0 && info.field_type == FieldType::Number {
                            let id = number_id(table, index, field.key);
                            app.input_tables.open_number(id);
                            draw(&mut app, table);
                        }
                    }
                }
            }
        }
    }
}
