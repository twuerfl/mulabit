//! Work that must not block the drawing: loading and computing a project
//! (seconds) and the native dialogs for choosing a file. Each runs in a
//! thread of its own; meanwhile the window shows what it waits for, with a
//! button to cancel. Without a window (tests, screenshots) both run
//! directly.

use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::trf;
use crate::views::aircraft::ProjectState;
use mulabit_core::project::Project;
use std::path::{Path, PathBuf};
use std::sync::mpsc::{channel, Receiver, TryRecvError};
use std::time::{Duration, Instant};

/// Repaint interval of the elapsed time while waiting [s].
const PROGRESS_REPAINT_S: f64 = 0.25;

/// Status message: text, is an error.
pub type Message = (String, bool);

/// Why a project is computed.
pub enum LoadKind {
    /// Opened: shown on the aircraft page.
    Open,
    /// Read again from its file: page and component stay; the message is
    /// shown at the end (`None`: the usual one).
    Reload(Option<Message>),
    /// Changed in the GUI, not saved: page and component stay.
    Recompute,
    /// From the start form: written to its file once it is computed, then as
    /// opened.
    New(Box<Project>),
}

/// What a file dialog asks for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PathChoice {
    /// An existing file.
    Open,
    /// A folder.
    Folder,
    /// The file to write to; the dialog asks before an existing one is
    /// replaced.
    Save,
}

/// What happens with a finished job.
enum Job {
    /// A project.
    Load {
        path: PathBuf,
        kind: LoadKind,
        result: Receiver<Result<ProjectState, String>>,
    },
    /// A chosen path (`None`: the dialog was cancelled).
    Dialog {
        result: Receiver<Option<PathBuf>>,
        then: fn(&mut MulabitApp, &Path),
    },
}

/// The job the window waits for.
pub struct Pending {
    job: Job,
    started: Instant,
}

/// Context of the window and dialog settings; default: no window.
#[derive(Default)]
pub struct Background {
    pub(crate) window: Option<egui::Context>,
    dialog: rfd::FileDialog,
    pending: Option<Pending>,
}

impl Background {
    /// With a window: jobs run in threads.
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        let dialog = rfd::FileDialog::new();
        // in front of the window; the Linux portals place it themselves
        #[cfg(windows)]
        let dialog = dialog.set_parent(cc);
        Background {
            window: Some(cc.egui_ctx.clone()),
            dialog,
            pending: None,
        }
    }

    /// A file dialog belonging to the window.
    pub fn file_dialog(&self) -> rfd::FileDialog {
        self.dialog.clone()
    }

    /// The window waits for a job.
    pub fn waiting(&self) -> bool {
        self.pending.is_some()
    }
}

/// Runs `work` in a thread and wakes the window when it is done; `Err`
/// without a thread (result computed here).
pub(crate) fn run<T: Send + 'static>(
    window: Option<&egui::Context>,
    work: impl FnOnce() -> T + Send + 'static,
) -> Result<Receiver<T>, T> {
    let Some(window) = window.cloned() else {
        return Err(work());
    };
    let (sender, receiver) = channel();
    std::thread::spawn(move || {
        // a panic drops the sender: the window sees the end of the job
        struct Wake(egui::Context);
        impl Drop for Wake {
            fn drop(&mut self) {
                self.0.request_repaint();
            }
        }
        let wake = Wake(window);
        let _ = sender.send(work());
        drop(sender);
        drop(wake);
    });
    Ok(receiver)
}

impl MulabitApp {
    /// Loads and computes a project; a job already waiting is replaced.
    pub(crate) fn load_project(&mut self, path: &Path, kind: LoadKind) {
        let file = path.to_path_buf();
        let changed = match (&kind, &self.project) {
            (LoadKind::Recompute, Some(state)) => Some(state.built.input_project().clone()),
            (LoadKind::New(project), _) => Some((**project).clone()),
            _ => None,
        };
        match run(self.background.window.as_ref(), move || match changed {
            Some(project) => ProjectState::compute(&project, &file),
            None => ProjectState::load(&file),
        }) {
            Ok(result) => {
                self.background.pending = Some(Pending {
                    job: Job::Load {
                        path: path.to_path_buf(),
                        kind,
                        result,
                    },
                    started: Instant::now(),
                });
            }
            Err(result) => self.project_loaded(path, kind, result),
        }
    }

    /// Lets the user choose a path and calls `then` with it.
    pub(crate) fn choose_path(
        &mut self,
        dialog: rfd::FileDialog,
        choice: PathChoice,
        then: fn(&mut MulabitApp, &Path),
    ) {
        match run(self.background.window.as_ref(), move || match choice {
            PathChoice::Open => dialog.pick_file(),
            PathChoice::Folder => dialog.pick_folder(),
            PathChoice::Save => dialog.save_file(),
        }) {
            Ok(result) => {
                self.background.pending = Some(Pending {
                    job: Job::Dialog { result, then },
                    started: Instant::now(),
                });
            }
            Err(Some(path)) => then(self, &path),
            Err(None) => {}
        }
    }

    /// Takes over a finished job.
    pub(crate) fn poll_background(&mut self) {
        let Some(pending) = self.background.pending.take() else {
            return;
        };
        let died = || tr("Die Berechnung ist abgebrochen (Programmfehler)").to_string();
        match pending.job {
            Job::Load { path, kind, result } => match result.try_recv() {
                Ok(loaded) => self.project_loaded(&path, kind, loaded),
                Err(TryRecvError::Disconnected) => {
                    self.project_loaded(&path, kind, Err(died()));
                }
                Err(TryRecvError::Empty) => {
                    self.background.pending = Some(Pending {
                        job: Job::Load { path, kind, result },
                        started: pending.started,
                    });
                }
            },
            Job::Dialog { result, then } => match result.try_recv() {
                Ok(Some(path)) => then(self, &path),
                Ok(None) => {}
                Err(TryRecvError::Disconnected) => {
                    self.message = Some((tr("Der Dateidialog ist nicht verfügbar").into(), true));
                }
                Err(TryRecvError::Empty) => {
                    self.background.pending = Some(Pending {
                        job: Job::Dialog { result, then },
                        started: pending.started,
                    });
                }
            },
        }
    }

    /// Shows what the window waits for; cancelling leaves the opened
    /// project as it is (the thread ends by itself, its result is dropped).
    pub(crate) fn draw_waiting(&mut self, ctx: &egui::Context) {
        let Some(pending) = &self.background.pending else {
            return;
        };
        let (title, detail) = match &pending.job {
            Job::Load { path, .. } => (
                tr("Projekt wird geladen und gerechnet …"),
                path.display().to_string(),
            ),
            Job::Dialog { .. } => (
                tr("Dateiauswahl ist geöffnet"),
                tr("Das Fenster der Dateiauswahl kann hinter diesem liegen.").to_string(),
            ),
        };
        let seconds = pending.started.elapsed().as_secs();
        let mut cancel = false;
        egui::Modal::new(egui::Id::unique("waiting")).show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.heading(title);
            });
            ui.label(detail);
            ui.weak(trf!("{seconds} s", "{seconds} s"));
            cancel = ui.button(tr("Abbrechen")).clicked();
        });
        if cancel {
            self.background.pending = None;
            self.message = Some((tr("abgebrochen").into(), false));
        }
        ctx.request_repaint_after(Duration::from_secs_f64(PROGRESS_REPAINT_S));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TIMEOUT: Duration = Duration::from_secs(120);

    fn example(file: &str) -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples")
            .join(file)
    }

    fn with_window(ctx: &egui::Context) -> MulabitApp {
        MulabitApp {
            background: Background {
                window: Some(ctx.clone()),
                ..Default::default()
            },
            ..Default::default()
        }
    }

    fn frame(ctx: &egui::Context, app: &mut MulabitApp) {
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(1280.0, 820.0),
            )),
            ..Default::default()
        };
        ctx.run_ui(input, |ui| app.draw(ui)).textures_delta.clear();
    }

    fn wait(ctx: &egui::Context, app: &mut MulabitApp) -> usize {
        let start = Instant::now();
        let mut frames = 0;
        while app.background.waiting() {
            assert!(start.elapsed() < TIMEOUT, "the project does not arrive");
            frame(ctx, app);
            frames += 1;
            std::thread::sleep(Duration::from_millis(5));
        }
        frames
    }

    fn name(app: &MulabitApp) -> String {
        let project = app.project.as_ref().expect("a project");
        project.built.project.name.clone()
    }

    /// A second project opened while one is shown: the window keeps
    /// drawing the first until the second has arrived.
    #[test]
    fn second_project_does_not_block_the_window() {
        let ctx = egui::Context::default();
        let mut app = with_window(&ctx);
        app.open_path(&example("legacy/LEGACY_PROJECT.json"));
        assert!(app.project.is_none() && app.background.waiting());
        wait(&ctx, &mut app);
        let first = name(&app);
        app.open_path(&example("varieze/VARIEZE_PROJECT.json"));
        assert!(app.background.waiting());
        assert_eq!(name(&app), first);
        assert!(wait(&ctx, &mut app) > 5, "frames while computing");
        assert_ne!(name(&app), first);
    }

    /// Only the last of several requests counts; a cancelled one leaves
    /// the project; a reload keeps page and component and its message.
    #[test]
    fn replaced_cancelled_and_reloaded() {
        let ctx = egui::Context::default();
        let mut app = with_window(&ctx);
        app.open_path(&example("vtail4/VTAIL4_PROJECT.json"));
        app.open_path(&example("legacy/LEGACY_PROJECT.json"));
        wait(&ctx, &mut app);
        let legacy = name(&app);
        assert!(legacy.contains("Legacy"), "{legacy}");

        app.open_path(&example("varieze/VARIEZE_PROJECT.json"));
        app.background.pending = None;
        frame(&ctx, &mut app);
        assert_eq!(name(&app), legacy);

        app.open_project_deck(1);
        app.persistent.nav = crate::app::Nav::Layup;
        app.reload_project(Some(("fertig".into(), false)));
        wait(&ctx, &mut app);
        assert_eq!(app.project.as_ref().unwrap().active_deck, Some(1));
        assert_eq!(app.persistent.nav, crate::app::Nav::Layup);
        assert_eq!(app.message, Some(("fertig".into(), false)));
    }

    /// A new project is computed in the background and written afterwards; if
    /// it cannot be written, form and opened project stay.
    #[test]
    fn new_project_is_written_once_computed() {
        use mulabit_core::project::new_project::{create, StartValues, Template};
        let dir = std::env::temp_dir().join(format!("mulabit-gui-new-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let ctx = egui::Context::default();
        let mut app = with_window(&ctx);
        app.open_path(&example("legacy/LEGACY_PROJECT.json"));
        wait(&ctx, &mut app);
        let legacy = name(&app);
        let mut values = StartValues::preset(Template::Varieze, 7.0, 500.0);
        (values.name, values.file_stem) = ("Tourer".into(), "tourer".into());
        let project = create(&values).unwrap();

        app.open_new_project_form();
        let no_folder = dir.join("missing").join("tourer.json");
        app.load_project(&no_folder, LoadKind::New(Box::new(project.clone())));
        wait(&ctx, &mut app);
        assert!(app.new_project.is_some() && !no_folder.exists());
        assert_eq!(name(&app), legacy);

        let file = dir.join("tourer.json");
        app.load_project(&file, LoadKind::New(Box::new(project.clone())));
        assert!(app.background.waiting() && !file.exists());
        wait(&ctx, &mut app);
        assert!(app.new_project.is_none() && !app.project_dirty());
        assert_eq!(name(&app), "Tourer");
        let text = std::fs::read_to_string(&file).unwrap();
        let written = mulabit_core::project::from_json(&text).unwrap();
        assert_eq!(written, project);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// An optimization belongs to its project: another project drops it
    /// (applying it would overwrite the other file), a reload keeps it.
    #[test]
    fn optimization_does_not_move_to_another_project() {
        use std::sync::atomic::{AtomicBool, Ordering};
        use std::sync::Arc;
        let ctx = egui::Context::default();
        let mut app = with_window(&ctx);
        app.open_path(&example("legacy/LEGACY_PROJECT.json"));
        wait(&ctx, &mut app);
        let cancel = Arc::new(AtomicBool::new(false));
        app.optimizer.running = Some(crate::views::optimizer::Running {
            progress: Default::default(),
            cancel: cancel.clone(),
            result: Default::default(),
            previous: None,
        });
        app.optimizer.result = Some(Err("old".into()));
        app.reload_project(None);
        wait(&ctx, &mut app);
        assert!(app.optimizer.running.is_some() && app.optimizer.result.is_some());
        app.open_path(&example("varieze/VARIEZE_PROJECT.json"));
        wait(&ctx, &mut app);
        assert!(app.optimizer.running.is_none() && app.optimizer.result.is_none());
        assert!(cancel.load(Ordering::Relaxed));
    }

    /// Unsaved changes of the project: opening asks first.
    #[test]
    fn opening_asks_before_dropping_project_changes() {
        use crate::app::PendingAction;
        let ctx = egui::Context::default();
        let mut app = with_window(&ctx);
        app.open_path(&example("legacy/LEGACY_PROJECT.json"));
        wait(&ctx, &mut app);
        app.project.as_mut().unwrap().dirty = true;
        let other = example("varieze/VARIEZE_PROJECT.json");
        app.request_action(PendingAction::Open(Some(other)), &ctx);
        assert!(app.pending_action.is_some() && !app.background.waiting());
    }

    /// A lay-up change: undo and redo, results only after computing, the
    /// file only after saving; reading it again gives the same margins.
    #[test]
    fn lay_up_change_is_computed_and_saved() {
        use mulabit_core::project::layup_edit::{zone_stack, StackEdit};
        let dir = std::env::temp_dir().join(format!("mulabit-edit-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = dir.join("project.json");
        std::fs::copy(example("legacy/LEGACY_PROJECT.json"), &file).unwrap();
        let original = std::fs::read(&file).unwrap();
        let ctx = egui::Context::default();
        let mut app = with_window(&ctx);
        app.open_path(&file);
        wait(&ctx, &mut app);
        let stack = |app: &MulabitApp| {
            let project = app.project.as_ref().unwrap().built.input_project();
            zone_stack(project, "wing", "box_skin").unwrap().clone()
        };
        let margins = |app: &MulabitApp| {
            let run = &app.project.as_ref().unwrap().run;
            let wing = run.critical_margins.iter().find(|m| m.component == "wing");
            let wing = wing.unwrap();
            let value = |m: &Option<mulabit_core::project::critical::MarginRecord>| {
                m.as_ref().map(|m| m.margin)
            };
            (value(&wing.strength), value(&wing.stability))
        };
        let (first, computed) = (stack(&app), margins(&app));
        let layer = first.layers.iter().position(|l| l.count.is_some()).unwrap();
        // dragging: several values, one step
        for count in [5, 6, 8] {
            app.edit_stack("wing", "box_skin", &StackEdit::Count { layer, count });
        }
        assert_eq!(stack(&app).layers[layer].count, Some(8));
        app.undo_project(true);
        assert_eq!(stack(&app), first);
        app.undo_project(false);
        assert_eq!(stack(&app).layers[layer].count, Some(8));
        assert!(app.project_dirty() && app.project_editor.outdated);
        assert_eq!(margins(&app), computed, "old results until computed");

        app.recompute_project();
        wait(&ctx, &mut app);
        let changed = margins(&app);
        assert_ne!(changed, computed);
        assert!(app.project_dirty() && !app.project_editor.outdated);
        assert_eq!(std::fs::read(&file).unwrap(), original, "not saved yet");

        assert!(app.save_project() && !app.project_dirty());
        app.reload_project(None);
        wait(&ctx, &mut app);
        assert_eq!(margins(&app), changed);

        // invalid: the old results stay, the reason is shown
        let edit = StackEdit::Angle {
            layer,
            angle_deg: 200.0,
        };
        app.edit_stack("wing", "box_skin", &edit);
        app.recompute_project();
        wait(&ctx, &mut app);
        assert!(app.project_editor.error.is_some() && app.project_editor.outdated);
        assert_eq!(margins(&app), changed);
        app.undo_project(true);

        app.optimizer.running = Some(crate::views::optimizer::Running {
            progress: Default::default(),
            cancel: Default::default(),
            result: Default::default(),
            previous: None,
        });
        let locked = stack(&app);
        app.edit_stack("wing", "box_skin", &StackEdit::Count { layer, count: 2 });
        assert_eq!(stack(&app), locked, "locked while the optimizer runs");
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// A geometry change on the planform and fuselage pages: drawn at once,
    /// in the results after computing; undoing everything is no change.
    #[test]
    fn geometry_change_is_drawn_and_computed() {
        use crate::app::Nav;
        use crate::views::fuselage::FuselageKey;
        use crate::views::planform::PlanformKey;
        use mulabit_core::project::geometry_edit::{fields, GeometryField, GeometryItem};
        let ctx = egui::Context::default();
        let mut app = with_window(&ctx);
        app.open_path(&example("legacy/LEGACY_PROJECT.json"));
        wait(&ctx, &mut app);
        let settle = |app: &mut MulabitApp| {
            frame(&ctx, app);
            while app.worker.busy() {
                frame(&ctx, app);
                std::thread::sleep(Duration::from_millis(5));
            }
            frame(&ctx, app);
        };
        app.persistent.nav = Nav::Planform;
        settle(&mut app);
        assert!(!app.project_editor.active(), "nothing to show yet");

        let wing = || "wing".to_string();
        let tip = GeometryItem::Station {
            component: wing(),
            index: 1,
        };
        let span = |app: &MulabitApp| app.planform().unwrap().half_span_m;
        let first = span(&app);
        for (key, item, field, shift) in [
            (
                PlanformKey::Rib(1),
                GeometryItem::Rib {
                    component: wing(),
                    index: 1,
                },
                GeometryField::Y,
                0.02,
            ),
            (
                PlanformKey::Web(1),
                GeometryItem::Web {
                    component: wing(),
                    number: 1,
                },
                GeometryField::WebChordPct,
                0.5,
            ),
            (
                PlanformKey::Surface(0),
                GeometryItem::ControlSurface {
                    component: wing(),
                    index: 0,
                },
                GeometryField::YStart,
                0.03,
            ),
            (
                PlanformKey::Support(1, 0),
                GeometryItem::Support {
                    component: wing(),
                    surface: 1,
                    index: 0,
                },
                GeometryField::Y,
                0.02,
            ),
            (PlanformKey::Station(1), tip.clone(), GeometryField::Y, 0.05),
        ] {
            app.view_state.planform_selection = Some(key);
            frame(&ctx, &mut app);
            let project = app.project.as_ref().unwrap().built.input_project();
            let old = fields(project, &item)[0];
            app.edit_geometry(&item, field, old.value + shift);
            assert!(
                app.project_editor.outdated && app.project_dirty(),
                "{key:?}"
            );
            frame(&ctx, &mut app);
        }
        assert_eq!(span(&app), first, "computed state until computing");
        for _ in 0..5 {
            app.undo_project(true);
        }
        assert!(!app.project_editor.outdated, "back at the computed state");
        for _ in 0..5 {
            app.undo_project(false);
        }
        assert!(app.project_editor.outdated);
        app.recompute_project();
        wait(&ctx, &mut app);
        settle(&mut app);
        assert_eq!(app.project_editor.error, None);
        assert!((span(&app) - first - 0.05).abs() < 1e-9);
        assert!(!app.project_editor.outdated && app.project_editor.active());

        // fuselage page: cutout and frame
        let deck = app.project.as_ref().unwrap().built.decks.iter();
        let decks: Vec<usize> = deck
            .enumerate()
            .filter(|(_, d)| d.kind == mulabit_core::project::build::ComponentKind::FuselageSegment)
            .map(|(i, _)| i)
            .collect();
        for deck in decks {
            app.open_project_deck(deck);
            app.persistent.nav = Nav::Fuselage;
            settle(&mut app);
            for (key, item, field) in [
                (
                    FuselageKey::Cutout(0),
                    GeometryItem::Cutout { index: 0 },
                    GeometryField::Sill,
                ),
                (
                    FuselageKey::Frame(3),
                    GeometryItem::Frame { index: 3 },
                    GeometryField::X,
                ),
                (
                    FuselageKey::HalfWidth(7),
                    GeometryItem::HalfWidth { index: 7 },
                    GeometryField::HalfWidth,
                ),
                (
                    FuselageKey::Height(8),
                    GeometryItem::Height { index: 8 },
                    GeometryField::Upper,
                ),
            ] {
                app.view_state.fuselage_selection = Some(key);
                let project = app.project.as_ref().unwrap().built.input_project();
                let old = fields(project, &item);
                let value = old.iter().find(|f| f.field == field).unwrap().value;
                app.edit_geometry(&item, field, value + 0.01);
                frame(&ctx, &mut app);
                assert!(app.project_editor.outdated, "{key:?}");
            }
        }
    }

    /// Material data sets and environments: the message of the core stands at
    /// its field (one more visible text), undo gives the project back, and the
    /// changed values are in the results after computing.
    #[test]
    fn data_set_and_environment_are_edited() {
        use crate::app::Nav;
        use crate::views::conditions::Selection;
        use mulabit_core::project::condition_edit::{self as edit, EnvironmentEdit, MaterialRef};
        let ctx = egui::Context::default();
        let mut app = with_window(&ctx);
        app.open_path(&example("legacy/LEGACY_PROJECT.json"));
        wait(&ctx, &mut app);
        app.persistent.nav = Nav::Materials;
        app.conditions.active = true;
        let texts = |app: &mut MulabitApp| -> Vec<String> {
            let mut found = Vec::new();
            for _ in 0..3 {
                let output = ctx.run_ui(egui::RawInput::default(), |ui| app.draw(ui));
                found = output
                    .shapes
                    .iter()
                    .filter_map(|s| match &s.shape {
                        egui::Shape::Text(t) => Some(t.galley.text().to_string()),
                        _ => None,
                    })
                    .collect();
            }
            found
        };
        let shows = |list: &[String], text: &str| list.iter().any(|t| t.contains(text));
        assert!(!shows(&texts(&mut app), "E1 [MPa]"), "values after a click");
        let ply = MaterialRef::Ply(0);
        app.conditions.selection = Some(Selection::DataSet(ply, Some(0)));
        let drawn = texts(&mut app);
        assert!(shows(&drawn, "E1 [MPa]") && !shows(&drawn, "must be > 0"));
        let original = app.computed_project().unwrap().clone();
        app.edit_project(None, |p| edit::set_value(p, ply, Some(0), "e1_mpa", 0.0));
        assert!(shows(&texts(&mut app), "must be > 0"));
        app.undo_project(true);
        assert!(!app.project_editor.outdated);

        // a fault without a field on this page blocks the computation: named
        app.edit_project(None, |p| {
            p.laminates.as_mut().unwrap().stacks[0].layers.clear();
            true
        });
        assert!(shows(&texts(&mut app), "laminates.stacks[0].layers: "));
        app.undo_project(true);

        // a load case that does not exist: found by the computation
        app.conditions.selection = Some(Selection::Environment(1));
        let cases = EnvironmentEdit::LoadCases(vec!["99.999".into()]);
        app.edit_project(None, |p| edit::edit_environment(p, 1, &cases));
        app.recompute_project();
        wait(&ctx, &mut app);
        assert!(app.project_editor.error.is_some());
        assert!(shows(&texts(&mut app), "kein Lastfall"));
        app.undo_project(true);
        let project = |app: &MulabitApp| {
            let state = app.project.as_ref().unwrap();
            state.built.input_project().clone()
        };
        assert_eq!(project(&app), original);

        // one environment less is computed
        app.edit_project(None, |p| edit::remove_environment(p, 1));
        app.recompute_project();
        wait(&ctx, &mut app);
        assert_eq!(app.project_editor.error, None);
        let count = app.project.as_ref().unwrap().run.environments.len();
        assert_eq!(count, original.environments.len() - 1);
    }

    /// Library entries come in as one step: other unsaved changes and the
    /// steps before stay, the file is written only by saving; nothing comes in
    /// while a result of the optimizer waits.
    #[test]
    fn library_import_is_a_normal_edit() {
        use crate::app::Nav;
        use mulabit_core::project::layup_edit::StackEdit;
        use mulabit_core::project::library::EntryKind;
        use mulabit_core::project::{layup, optimizer};
        let dir = std::env::temp_dir().join(format!("mulabit-import-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = dir.join("project.json");
        std::fs::copy(example("legacy/LEGACY_PROJECT.json"), &file).unwrap();
        let written = std::fs::read(&file).unwrap();
        let ctx = egui::Context::default();
        let mut app = with_window(&ctx);
        app.open_path(&file);
        wait(&ctx, &mut app);
        app.persistent.nav = Nav::Library;
        frame(&ctx, &mut app);
        let project = |app: &MulabitApp| {
            let state = app.project.as_ref().unwrap();
            state.built.input_project().clone()
        };
        let original = project(&app);
        let layers = &original.laminates.as_ref().unwrap().stacks[0].layers;
        let layer = layers.iter().position(|l| l.count.is_some()).unwrap();
        app.edit_stack("wing", "box_skin", &StackEdit::Count { layer, count: 9 });
        let edited = project(&app);
        assert_ne!(edited, original);

        let stack = "wing_skin_glass_sandwich";
        let check = |app: &mut MulabitApp| {
            let key = (0, EntryKind::Stack, stack.to_string());
            app.library.checked.insert(key);
        };
        check(&mut app);

        // a result that waits: locked, with the reason
        // (every zone but one kept: the result counts here, not the search)
        let keys = layup::zone_owners(&original)
            .iter()
            .flat_map(|o| o.zones.iter().map(move |z| format!("{}/{}", o.key, z.name)))
            .filter(|key| key != "vertical_tail/rudder/skin")
            .collect();
        let mut searched = original.clone();
        let settings = searched.optimizer.get_or_insert_with(Default::default);
        settings.fixed_zones = keys;
        let result = optimizer::optimize(&searched, "project.json", &mut |_| true);
        app.optimizer.result = Some(Ok(result.unwrap()));
        frame(&ctx, &mut app);
        app.import_library_entries();
        assert_eq!(project(&app), edited);
        assert_eq!(app.library.checked.len(), 1, "still checked");
        let reason = app.project_locked().unwrap().to_string();
        assert_eq!(app.message, Some((reason, true)));
        app.optimizer.discard();

        app.import_library_entries();
        assert!(!app.background.waiting(), "not read again");
        let imported = project(&app);
        let laminates = imported.laminates.as_ref().unwrap();
        assert!(laminates.stacks.iter().any(|s| s.name == stack));
        for name in ["gf_fabric_7781_300", "pvc_h60"] {
            let mut plies = laminates.ply_materials.iter().map(|p| &p.name);
            let mut cores = laminates.core_materials.iter().map(|c| &c.name);
            assert!(plies.any(|n| n == name) || cores.any(|n| n == name));
        }
        assert!(app.library.checked.is_empty());
        assert!(app.project_dirty() && app.project_editor.outdated);
        assert_eq!(std::fs::read(&file).unwrap(), written, "not saved yet");
        frame(&ctx, &mut app);

        // a second import finds everything: no step
        check(&mut app);
        app.import_library_entries();
        assert_eq!(project(&app), imported);

        app.undo_project(true);
        assert_eq!(project(&app), edited, "one step");
        app.undo_project(true);
        assert_eq!(project(&app), original);
        app.undo_project(false);
        app.undo_project(false);
        assert_eq!(project(&app), imported);

        app.recompute_project();
        wait(&ctx, &mut app);
        assert_eq!(app.project_editor.error, None);
        assert!(app.save_project() && !app.project_dirty());
        app.reload_project(None);
        wait(&ctx, &mut app);
        let read = project(&app);
        assert_eq!(read.laminates, imported.laminates);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// "Save as": the project goes on with the new file, the old one and the
    /// steps to undo stay; refused, it keeps its file.
    #[test]
    fn project_is_saved_under_another_name() {
        use mulabit_core::project::layup_edit::StackEdit;
        let dir = std::env::temp_dir().join(format!("mulabit-save-as-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let first = dir.join("first.json");
        std::fs::copy(example("legacy/LEGACY_PROJECT.json"), &first).unwrap();
        let written = std::fs::read(&first).unwrap();
        let ctx = egui::Context::default();
        let mut app = with_window(&ctx);
        assert!(!app.save_project_as(&dir.join("none.json")), "no project");
        app.open_path(&first);
        wait(&ctx, &mut app);
        let project = |app: &MulabitApp| {
            let state = app.project.as_ref().unwrap();
            (state.path.clone(), state.built.input_project().clone())
        };
        let original = project(&app).1;
        let layers = &original.laminates.as_ref().unwrap().stacks[0].layers;
        let layer = layers.iter().position(|l| l.count.is_some()).unwrap();
        app.edit_stack("wing", "box_skin", &StackEdit::Count { layer, count: 9 });
        let edited = project(&app).1;
        assert_ne!(edited, original);

        // the extension is added; a file found that way is not replaced
        let second = dir.join("second.v2.json");
        assert!(app.save_project_as(&dir.join("second.v2")));
        assert_eq!(project(&app), (second.clone(), edited.clone()));
        assert!(!app.project_dirty() && app.project_editor.outdated);
        assert_eq!(app.persistent.recent_files[0], second);
        assert_eq!(std::fs::read(&first).unwrap(), written);
        let saved = std::fs::read(&second).unwrap();
        assert_ne!(saved, written);
        assert!(!app.save_project_as(&dir.join("second.v2")));
        assert!(app.message.as_ref().unwrap().1);

        // invalid: not written, still the second file
        app.edit_project(None, |p| {
            p.laminates.as_mut().unwrap().stacks[0].layers.clear();
            true
        });
        let third = dir.join("third.json");
        assert!(!app.save_project_as(&third));
        assert!(!third.exists() && app.project_dirty());
        assert_eq!(project(&app).0, second);
        assert_eq!(app.persistent.recent_files[0], second);
        app.undo_project(true);
        app.undo_project(true);
        assert_eq!(project(&app).1, original, "the steps are kept");

        // computing and saving go on with the new file
        app.recompute_project();
        wait(&ctx, &mut app);
        assert_eq!(project(&app).0, second);
        assert!(app.save_project());
        assert_ne!(std::fs::read(&second).unwrap(), saved);
        assert_eq!(std::fs::read(&first).unwrap(), written);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// Ctrl+S: the project if only it has changes, with the entry still being
    /// typed; nothing without changes; not while a question is open.
    #[test]
    fn shortcut_saves_the_project() {
        use crate::app::{Nav, PendingAction};
        use crate::views::conditions::Selection;
        let dir = std::env::temp_dir().join(format!("mulabit-shortcut-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = dir.join("project.json");
        std::fs::copy(example("legacy/LEGACY_PROJECT.json"), &file).unwrap();
        let written = std::fs::read(&file).unwrap();
        let ctx = egui::Context::default();
        let mut app = with_window(&ctx);
        app.open_path(&file);
        wait(&ctx, &mut app);
        let send = |app: &mut MulabitApp, events: Vec<egui::Event>| {
            let input = egui::RawInput {
                events,
                ..Default::default()
            };
            ctx.run_ui(input, |ui| app.draw(ui)).textures_delta.clear();
        };
        let press_save = |app: &mut MulabitApp| {
            let key = egui::Event::Key {
                key: egui::Key::S,
                physical_key: None,
                pressed: true,
                repeat: false,
                modifiers: egui::Modifiers::COMMAND,
            };
            send(app, vec![key]);
        };
        // a deck of the project without changes: no file dialog
        press_save(&mut app);
        assert!(!app.message.as_ref().unwrap().1);
        assert_eq!(std::fs::read(&file).unwrap(), written);

        // a name is typed and not yet left
        app.persistent.nav = Nav::Materials;
        app.conditions.active = true;
        app.conditions.selection = Some(Selection::Environment(1));
        send(&mut app, Vec::new());
        let field = egui::Id::unique(("conditions_text", "environments[1].name")).with("field");
        ctx.memory_mut(|m| m.request_focus(field));
        send(&mut app, Vec::new());
        send(&mut app, vec![egui::Event::Text("typed".into())]);
        let name = |app: &MulabitApp| {
            let state = app.project.as_ref().unwrap();
            state.built.input_project().environments[1].name.clone()
        };
        assert!(!name(&app).contains("typed") && !app.project_dirty());
        press_save(&mut app);
        assert!(name(&app).contains("typed"), "{}", name(&app));
        assert!(!app.project_dirty());
        let saved = std::fs::read_to_string(&file).unwrap();
        assert!(saved.contains("typed"));

        // a question is open: it is answered first
        app.edit_project(None, |p| {
            p.name.push('!');
            true
        });
        app.pending_action = Some(PendingAction::Quit);
        press_save(&mut app);
        assert!(app.project_dirty());
        app.pending_action = None;
        press_save(&mut app);
        assert!(!app.project_dirty());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// The spar attachment moves to another frame in two choices: each is one
    /// step to undo, afterwards the project can be computed.
    #[test]
    fn moved_spar_attachment_is_computed() {
        use mulabit_core::project::geometry_rows::{add_frame, set_frame_purpose};
        use mulabit_core::project::{validate, FramePurpose};
        let ctx = egui::Context::default();
        let mut app = with_window(&ctx);
        app.open_path(&example("legacy/LEGACY_PROJECT.json"));
        wait(&ctx, &mut app);
        let project = |app: &MulabitApp| {
            let state = app.project.as_ref().unwrap();
            state.built.input_project().clone()
        };
        // a frame between the spars
        let fuselage = project(&app).components.fuselage.unwrap();
        let index = |name: &str| fuselage.frames.iter().position(|f| f.name == name);
        let front = index("main_spar").unwrap();
        app.edit_project(None, |p| add_frame(p, front).is_some());
        let original = project(&app);
        let (new, old) = (front + 1, front + 2);
        app.edit_project(None, |p| {
            set_frame_purpose(p, new, FramePurpose::SparAttachment)
        });
        let between = project(&app);
        assert!(!validate(&between).is_empty());
        app.edit_project(None, |p| set_frame_purpose(p, old, FramePurpose::Other));
        let moved = project(&app);
        assert!(validate(&moved).is_empty());
        app.undo_project(true);
        assert_eq!(project(&app), between);
        app.undo_project(true);
        assert_eq!(project(&app), original);
        app.undo_project(false);
        app.undo_project(false);
        assert_eq!(project(&app), moved);
        app.recompute_project();
        wait(&ctx, &mut app);
        assert_eq!(app.project_editor.error, None);
        let ranges = |p: &mulabit_core::project::Project| {
            let fuselage = p.components.fuselage.as_ref().unwrap();
            fuselage.structure.as_ref().unwrap().ranges.clone()
        };
        assert_eq!(ranges(&project(&app)), ranges(&moved));
    }

    /// The section values are computed outside the drawing and entered only
    /// after the confirmation, as one step; a project changed since refuses
    /// them.
    #[test]
    fn section_values_are_confirmed() {
        use mulabit_core::project::geometry_edit::{GeometryField, GeometryItem};
        let ctx = egui::Context::default();
        let mut app = with_window(&ctx);
        app.open_path(&example("legacy/LEGACY_PROJECT.json"));
        wait(&ctx, &mut app);
        app.persistent.nav = crate::app::Nav::Airfoils;
        let project = |app: &MulabitApp| {
            let state = app.project.as_ref().unwrap();
            state.built.input_project().clone()
        };
        let original = project(&app);
        let compute = |app: &mut MulabitApp| {
            let now = project(app);
            app.section_values.start(&now, Some(&ctx));
            let start = Instant::now();
            while app.section_values.waiting() {
                assert!(start.elapsed() < TIMEOUT, "no section values");
                frame(&ctx, app);
                std::thread::sleep(Duration::from_millis(5));
            }
        };
        assert!(!app.apply_section_values(), "nothing computed");
        compute(&mut app);
        assert!(app.section_values.changes().unwrap().len() > 3);
        assert_eq!(project(&app), original, "only shown");
        // only what is ticked is entered
        let slope = "wing/lift_slope_fraction_of_2pi".to_string();
        app.section_values.kept = vec![slope];
        assert!(app.apply_section_values());
        let wing = project(&app).components.wing;
        assert_eq!(
            wing.lift_slope_fraction_of_2pi,
            original.components.wing.lift_slope_fraction_of_2pi
        );
        assert_eq!(
            wing.section_values.unwrap().kept,
            ["lift_slope_fraction_of_2pi"]
        );
        assert_ne!(project(&app), original);
        assert!(project(&app).components.wing.section_values.is_some());
        app.undo_project(true);
        assert_eq!(project(&app), original);

        compute(&mut app);
        let rib = GeometryItem::Rib {
            component: "wing".into(),
            index: 1,
        };
        let fields = mulabit_core::project::geometry_edit::fields(&original, &rib);
        app.edit_geometry(&rib, GeometryField::Y, fields[0].value + 0.02);
        let changed = project(&app);
        assert!(!app.apply_section_values());
        assert_eq!(project(&app), changed);

        // another project starts without them
        app.open_path(&example("varieze/VARIEZE_PROJECT.json"));
        wait(&ctx, &mut app);
        assert!(app.section_values.changes().is_none());
    }

    /// Every segment draws the outline up to its neighbour; together they
    /// draw every point, the cowling too.
    #[test]
    fn outline_beside_the_segments_is_drawn() {
        for file in [
            "legacy/LEGACY_PROJECT.json",
            "varieze/VARIEZE_PROJECT.json",
            "vtail4/VTAIL4_PROJECT.json",
            "starship/STARSHIP_PROJECT.json",
        ] {
            let mut state = ProjectState::load(&example(file)).unwrap();
            let project = state.built.input_project().clone();
            let mut ranges = Vec::new();
            for deck in 0..state.built.decks.len() {
                state.active_deck = Some(deck);
                if let Some(range) = state.drawn_outline_range(&project) {
                    let (_, segment) = state.active_segment(&project).unwrap();
                    assert!(range.0 <= segment.x_start_m && segment.x_end_m <= range.1);
                    ranges.push(range);
                }
            }
            let fuselage = project.components.fuselage.as_ref().unwrap();
            for x in fuselage.height.iter().map(|p| p.x_m) {
                let drawn = ranges.iter().any(|r| r.0 <= x && x <= r.1);
                assert!(drawn, "{file}: {x} {ranges:?}");
            }
        }
    }

    /// Every wall of a section with a lay-up zone leads to that zone.
    #[test]
    fn wall_of_the_section_leads_to_its_zone() {
        use crate::views::layup_editor::zone_of_shell;
        let ctx = egui::Context::default();
        let mut app = with_window(&ctx);
        app.open_path(&example("legacy/LEGACY_PROJECT.json"));
        wait(&ctx, &mut app);
        while app.worker.busy() || app.sections.is_empty() {
            frame(&ctx, &mut app);
            std::thread::sleep(Duration::from_millis(5));
        }
        let result = app.sections[0].result.as_ref().unwrap();
        let mut zones: Vec<String> = result
            .stress
            .segments
            .iter()
            .filter(|s| !s.connector)
            .filter_map(|s| zone_of_shell(&app, i64::from(s.laminate.abs())))
            .map(|(component, zone)| format!("{component}/{zone}"))
            .collect();
        zones.sort();
        zones.dedup();
        for zone in ["wing/box_skin", "wing/nose_skin", "wing/spar_cap"] {
            assert!(zones.iter().any(|z| z == zone), "{zone}: {zones:?}");
        }
        app.document.dirty = true;
        assert!(zone_of_shell(&app, 2).is_none());
    }

    /// An unreadable project ends with an error and keeps the old one.
    #[test]
    fn failed_load_keeps_the_project() {
        let ctx = egui::Context::default();
        let mut app = with_window(&ctx);
        app.open_path(&example("legacy/LEGACY_PROJECT.json"));
        wait(&ctx, &mut app);
        let first = name(&app);
        app.open_project(&example("legacy/does_not_exist.json"));
        wait(&ctx, &mut app);
        assert_eq!(name(&app), first);
        assert!(app.message.as_ref().unwrap().1);
    }
}
