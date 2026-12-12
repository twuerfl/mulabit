//! Work that must not block the drawing: loading and computing a project
//! (seconds) and the native dialogs for choosing a file. Each runs in a
//! thread of its own; meanwhile the window shows what it waits for, with a
//! button to cancel. Without a window (tests, screenshots) both run
//! directly.

use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::trf;
use crate::views::aircraft::ProjectState;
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

    /// Lets the user choose a file (or folder) and calls `then` with it.
    pub(crate) fn choose_path(
        &mut self,
        dialog: rfd::FileDialog,
        folder: bool,
        then: fn(&mut MulabitApp, &Path),
    ) {
        match run(self.background.window.as_ref(), move || {
            if folder {
                dialog.pick_folder()
            } else {
                dialog.pick_file()
            }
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
