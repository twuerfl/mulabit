//! A definition that several places use, changed at one of them: does the
//! change apply to all of them or only here? The dialog asks once the entry is
//! complete (key or mouse button released); until then the project stays as it
//! is and the editor draws a preview. The answer holds while the same element
//! with the same definition stays selected, and answered or not, a change is
//! one step to undo.
//!
//! An editor calls [`MulabitApp::select_element`] when it is drawn, draws
//! [`MulabitApp::element_preview`] if there is one, and hands every change to
//! [`MulabitApp::edit_shared`]. The dialog itself is drawn with the window.

use super::definitions::place_label;
use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::trf;
use mulabit_core::project::definition_edit::{DefinitionKind, Place, Scope};
use mulabit_core::project::Project;

/// Height of the list of places in the dialog, longer lists scroll [px].
const PLACES_HEIGHT_PX: f32 = 180.0;
/// Width of the dialog [px].
const DIALOG_WIDTH_PX: f32 = 420.0;

/// Applies a change in a scope; false: nothing changed.
pub type ScopedChange = Box<dyn Fn(&mut Project, Scope) -> bool>;

/// A change of a definition, made at an element that uses it.
pub struct SharedEdit {
    /// The element, e.g. "wing/box_skin".
    pub element: String,
    pub kind: DefinitionKind,
    /// Name of the definition.
    pub name: String,
    /// What else uses the definition; empty: no question.
    pub other_places: Vec<Place>,
    /// The value that changes, as in [`MulabitApp::edit_project`].
    pub key: Option<String>,
    pub change: ScopedChange,
}

/// Changes that wait for the answer.
struct Question {
    element: String,
    kind: DefinitionKind,
    name: String,
    other_places: Vec<Place>,
    /// The changes in order with the value they change; dragging replaces the
    /// last one.
    changes: Vec<(Option<String>, ScopedChange)>,
    /// The answer that held when the first change came; the changes then
    /// wait for the end of the entry only.
    known: Option<Scope>,
    /// The entry is complete, the dialog is shown.
    asked: bool,
}

impl Question {
    fn apply(&self, project: &mut Project, scope: Scope) -> bool {
        let mut changed = false;
        for (_, change) in &self.changes {
            changed |= change(project, scope);
        }
        changed
    }
}

/// The selected element with the answer for it, and the open question.
#[derive(Default)]
pub struct EditScope {
    element: Option<String>,
    /// The answer and the name of the definition it was given for.
    answer: Option<(String, Scope)>,
    question: Option<Question>,
    /// The project with the waiting changes applied, for the drawings.
    preview: Option<Project>,
}

impl EditScope {
    /// The project with the changes that wait for the answer.
    pub fn preview(&self) -> Option<&Project> {
        self.question.as_ref().and(self.preview.as_ref())
    }

    /// Is this the selected element?
    fn is_selected(&self, element: &str) -> bool {
        self.element.as_deref() == Some(element)
    }

    /// Does a change of another element wait for the answer?
    fn waits_for_other(&self, element: &str) -> bool {
        let question = self.question.as_ref();
        question.is_some_and(|q| q.element != element)
    }

    /// The answer given for the selected element and the definition `name`.
    pub fn answer(&self, name: &str) -> Option<Scope> {
        let (asked, scope) = self.answer.as_ref()?;
        (asked == name).then_some(*scope)
    }

    /// Forgets the answer: the number of the selected element may name
    /// another one now.
    pub fn forget_answer(&mut self) {
        self.answer = None;
    }

    /// Does a change wait for the answer?
    pub fn is_open(&self) -> bool {
        self.question.is_some()
    }

    /// Drops the waiting changes; false: there were none.
    pub fn cancel(&mut self) -> bool {
        self.question.take().is_some()
    }
}

impl MulabitApp {
    /// The element whose definition is edited. Another one than before: the
    /// answer no longer holds. An entry completed by the click on the other
    /// element still gets its question.
    pub fn select_element(&mut self, element: &str) {
        if !self.edit_scope.is_selected(element) {
            self.edit_scope.element = Some(element.to_string());
            self.edit_scope.answer = None;
        }
    }

    /// The project with the changes of the element that wait for the answer;
    /// None: there are none.
    pub fn element_preview(&self, element: &str) -> Option<Project> {
        let question = self.edit_scope.question.as_ref()?;
        if question.element != element {
            return None;
        }
        let mut project = self.project.as_ref()?.built.input_project().clone();
        question.apply(&mut project, Scope::All);
        Some(project)
    }

    /// Changes a definition: at once if nothing else uses it or the change is
    /// for all, else after the entry and the answer. Dropped while a change of
    /// another element waits for its answer.
    pub fn edit_shared(&mut self, edit: SharedEdit) {
        if self.project_locked().is_some() || self.edit_scope.waits_for_other(&edit.element) {
            return;
        }
        let element = edit.element.clone();
        self.select_element(&element);
        let known = self.edit_scope.answer(&edit.name);
        // a copy is made when the entry is complete, not amid dragging
        if edit.other_places.is_empty() || known == Some(Scope::All) {
            self.edit_project(edit.key, |project| (edit.change)(project, Scope::All));
            return;
        }
        let entry = (edit.key, edit.change);
        match &mut self.edit_scope.question {
            Some(open) if open.element == edit.element => match open.changes.last_mut() {
                Some(last) if last.0.is_some() && last.0 == entry.0 => *last = entry,
                _ => open.changes.push(entry),
            },
            question => {
                *question = Some(Question {
                    element: edit.element,
                    kind: edit.kind,
                    name: edit.name,
                    other_places: edit.other_places,
                    changes: vec![entry],
                    known,
                    asked: false,
                });
            }
        }
        self.edit_scope.preview = self.element_preview(&element);
    }

    /// Answers the open question; None: the changes are dropped.
    pub fn answer_scope(&mut self, answer: Option<Scope>) {
        let state = &mut self.edit_scope;
        let (Some(question), Some(scope)) = (state.question.take(), answer) else {
            return;
        };
        if question.known.is_none() && state.element.as_ref() == Some(&question.element) {
            state.answer = Some((question.name.clone(), scope));
        }
        self.edit_project(None, |project| question.apply(project, scope));
    }

    /// The dialog, once the entry is complete.
    pub fn draw_scope_dialog(&mut self, ctx: &egui::Context) {
        let Some(question) = &self.edit_scope.question else {
            return;
        };
        if !question.asked {
            if ctx.input(|i| i.pointer.any_down()) {
                return;
            }
            let project = self.project.as_ref().map(|p| p.built.input_project());
            let preview = self.element_preview(&question.element);
            if preview.as_ref() == project {
                // dragged back to the old value, or nothing to change
                self.edit_scope.cancel();
                return;
            }
            if let Some(known) = question.known {
                self.answer_scope(Some(known));
                return;
            }
            let mut only_here = project.cloned();
            if let Some(project) = &mut only_here {
                question.apply(project, Scope::OnlyHere);
            }
            if only_here == preview {
                // the definition stays as it is: nothing to ask
                if let Some(question) = self.edit_scope.question.take() {
                    self.edit_project(None, |project| question.apply(project, Scope::All));
                }
                return;
            }
            self.edit_scope.preview = preview;
        }
        let Some(project) = self.project.as_ref().map(|p| p.built.input_project()) else {
            return;
        };
        let count = question.other_places.len() + 1;
        // the outer None: no answer yet
        let mut answer: Option<Option<Scope>> = None;
        let modal = egui::Modal::new(egui::Id::unique("edit_scope")).show(ctx, |ui| {
            ui.set_width(DIALOG_WIDTH_PX);
            ui.heading(trf!(
                "{} „{}“ wird an {count} Stellen verwendet",
                "{} “{}” is used in {count} places",
                tr(question.kind.label()),
                question.name
            ));
            ui.label(tr("Außer hier auch:"));
            egui::ScrollArea::vertical()
                .max_height(PLACES_HEIGHT_PX)
                .show(ui, |ui| {
                    for place in &question.other_places {
                        ui.label(format!("• {}", place_label(project, place)));
                    }
                });
            ui.add_space(6.0);
            ui.label(tr("Für welche Stellen gilt die Änderung?"));
            ui.horizontal(|ui| {
                if ui
                    .button(trf!("für alle {count} Stellen", "for all {count} places"))
                    .clicked()
                {
                    answer = Some(Some(Scope::All));
                }
                if ui
                    .button(tr("nur hier"))
                    .on_hover_text(tr(
                        "Diese Stelle bekommt eine Kopie der Definition, nur die Kopie ändert sich.",
                    ))
                    .clicked()
                {
                    answer = Some(Some(Scope::OnlyHere));
                }
                if ui.button(tr("Abbrechen")).clicked() {
                    answer = Some(None);
                }
            });
            ui.weak(tr("Die Antwort gilt, solange dieselbe Stelle gewählt bleibt."));
        });
        if answer.is_none() && modal.should_close() {
            answer = Some(None);
        }
        match (answer, &mut self.edit_scope.question) {
            (Some(answer), _) => self.answer_scope(answer),
            (None, Some(question)) => question.asked = true,
            (None, None) => {}
        }
    }
}
