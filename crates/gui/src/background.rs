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

/// What happens with a finished job.
enum Job {
    /// A project; `reload`: keep the page and the component shown and end
    /// with this message (`None`: the usual one).
    Load {
        path: PathBuf,
        reload: Option<Option<Message>>,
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
    window: Option<egui::Context>,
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
fn run<T: Send + 'static>(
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
    pub(crate) fn load_project(&mut self, path: &Path, reload: Option<Option<Message>>) {
        let file = path.to_path_buf();
        match run(self.background.window.as_ref(), move || {
            ProjectState::load(&file)
        }) {
            Ok(result) => {
                self.background.pending = Some(Pending {
                    job: Job::Load {
                        path: path.to_path_buf(),
                        reload,
                        result,
                    },
                    started: Instant::now(),
                });
            }
            Err(result) => self.project_loaded(path, reload, result),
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
            Job::Load {
                path,
                reload,
                result,
            } => match result.try_recv() {
                Ok(loaded) => self.project_loaded(&path, reload, loaded),
                Err(TryRecvError::Disconnected) => {
                    self.project_loaded(&path, reload, Err(died()));
                }
                Err(TryRecvError::Empty) => {
                    self.background.pending = Some(Pending {
                        job: Job::Load {
                            path,
                            reload,
                            result,
                        },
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
