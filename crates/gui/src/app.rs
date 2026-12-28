//! Application state and window layout (menu, navigation, status bar).

use crate::background::{LoadKind, PathChoice};
use crate::compute::{CaseView, Worker};
use crate::deck::{Deck, Group};
use crate::encoding::{decode_dat, encode_dat, DiskEncoding};
use crate::i18n::tr;
use crate::listing::{parse_listing, ListingLoadCase};
use crate::model::InputModel;
use crate::plausi::{self, Diagnostic, Severity};
use crate::trf;
use crate::units::UnitSystem;
use crate::views;
use mulabit_core::aero::cards::{Distribution, RunOptions};
use mulabit_core::consts::MS_PER_S;
use mulabit_core::input::geometry::Geometry;
use mulabit_core::tolerance::SAME_POSITION_M;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

/// Debounce time after the last edit before recomputing: long enough that
/// typing does not start a run per keystroke, short enough to feel live.
pub const DEBOUNCE: Duration = Duration::from_millis(300);
/// Length of the "recently opened" list (menu size, UI choice).
const MAX_RECENT_FILES: usize = 10;
/// Extension of a project file.
pub(crate) const PROJECT_EXTENSION: &str = "json";

/// Navigation target (left panel). Persisted by eframe: the serde names
/// are the original (German) variant names and must not change.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Nav {
    #[serde(rename = "Rohtext")]
    RawText,
    #[serde(rename = "Eingabe")]
    InputGroup(Group),
    #[serde(rename = "Uebersicht")]
    Overview,
    #[serde(rename = "Schnittlasten")]
    SectionLoads,
    #[serde(rename = "Lastfaelle")]
    LoadCaseTables,
    #[serde(rename = "Vergleich")]
    Comparison,
    #[serde(rename = "Grundriss")]
    Planform,
    #[serde(rename = "Verteilung")]
    Distributions,
    #[serde(rename = "Parameter")]
    Parameters,
    #[serde(rename = "Querschnitt")]
    CrossSection,
    #[serde(rename = "Werkstoffe")]
    Materials,
    #[serde(rename = "Aerodynamik")]
    Aerodynamics,
    #[serde(rename = "Massen")]
    Masses,
    #[serde(rename = "VnDiagramm")]
    VnDiagram,
    #[serde(rename = "Karten")]
    CardList,
    #[serde(rename = "Rumpf")]
    Fuselage,
    #[serde(rename = "Flugzeug")]
    Aircraft,
    #[serde(rename = "FlugzeugVn")]
    ProjectVn,
    /// Panels of the vortex lattice of the project.
    #[serde(rename = "AeroPanels")]
    AeroPanels,
    /// Airfoils of the project with their polars.
    #[serde(rename = "Profile")]
    Airfoils,
    /// Performance of the project.
    #[serde(rename = "Flugleistungen")]
    Performance,
    /// A control surface of the project (index into `Built::surfaces`).
    #[serde(rename = "Ruder")]
    ControlSurface(usize),
    /// Lay-up zones, stiffness targets, ribs and frames of the project.
    #[serde(rename = "Lagenaufbau")]
    Layup,
    /// Named definitions of the project: stacks, airfoils, materials.
    #[serde(rename = "Definitionen")]
    Definitions,
    /// Lay-up optimizer of the project.
    #[serde(rename = "Optimierer")]
    Optimizer,
    /// Material and lay-up library browser.
    #[serde(rename = "Bibliothek")]
    Library,
    /// Normal modes of the project's stick model.
    #[serde(rename = "Eigenformen")]
    Modes,
    /// Mass breakdown of the project (mass table per mass case).
    #[serde(rename = "Massenaufstellung")]
    ProjectMasses,
}

/// State of the drawing views (selection, sliders); not persisted.
#[derive(Clone, Debug)]
pub struct ViewState {
    /// raw text as a side panel
    pub show_raw_text_panel: bool,
    /// scroll the table row of the selection into view once
    pub scroll_to_selection: bool,
    pub planform_selection: Option<views::planform::PlanformKey>,
    /// planform: show the output stations (LADA)
    pub planform_show_output_stations: bool,
    /// cross-section station y [m] (also used for LIVT thicknesses in the
    /// materials page)
    pub section_y_m: f64,
    /// factor applied to wall thicknesses in the cross-section drawing
    pub section_thickness_exaggeration: f64,
    pub section_selection: Option<views::cross_section::SectionKey>,
    /// colouring of the wall (laminate / stress / RF or MoS)
    pub section_overlay: crate::section::Overlay,
    pub section_stress_unit: crate::section::StressUnit,
    /// show centroid, shear centre, principal axes, cell flows
    pub section_show_markers: bool,
    pub material_selection: Option<usize>,
    /// index of the material property shown as bars
    pub material_property: usize,
    pub laminate_selection: Option<usize>,
    /// 0 = state at the end of the file, k = STRT card k
    pub laminate_card_state: usize,
    pub aero_selection: Option<usize>,
    /// visibility per alpha distribution
    pub aero_visible: Vec<bool>,
    pub aero_mirrored: bool,
    pub lada_selection: usize,
    pub ball_selection: Option<usize>,
    pub vn_selection: Option<usize>,
    /// project V-n diagram: mass case index
    pub project_vn_mass: usize,
    /// aircraft page: fields for the name and the description
    pub aircraft_texts_edit: bool,
    /// project V-n diagram: the input tables beside it
    pub project_vn_edit: bool,
    /// mass breakdown page: mass case index
    pub project_masses_case: usize,
    /// mass breakdown page: the input tables beside the results
    pub project_masses_edit: bool,
    /// modes page: selected mode (index into the report), drawn amplitude
    /// relative to the model size, animation on/off
    pub modes_selection: usize,
    pub modes_amplitude: f64,
    pub modes_animate: bool,
    /// modes page: model / mode shape / distributions
    pub modes_page: views::modes::Page,
    /// modes page: 3D view instead of the three orthographic views
    pub modes_3d: bool,
    /// modes page: section quantity colouring the beams (model view)
    pub modes_quantity: views::stick_view::Quantity,
    /// modes page: labels of the point masses
    pub modes_labels: bool,
    /// modes page: 3D camera azimuth and elevation [deg], zoom [-]
    pub modes_azimuth_deg: f64,
    pub modes_elevation_deg: f64,
    pub modes_zoom: f64,
    /// modes page: zoom of the three orthographic views [-]
    pub modes_zoom_views: f64,
    /// modes page: clicked node / beam / point mass
    pub modes_picked: Option<views::stick_view::Picked>,
    /// modes page: component of the distribution plots
    pub modes_plot_component: mulabit_core::project::modes::StickComponent,
    /// control-surface view: selected load case
    pub control_surface_case: usize,
    /// Selected lay-up zone (index into `Built::layup`).
    pub layup_zone: usize,
    /// Lay-up view: show the table of the zone's buckling panels.
    pub layup_show_panels: bool,
    /// editor beside the lay-up results
    pub layup_edit: bool,
    /// project V-n diagram: selected point (index into the points)
    pub project_vn_selection: Option<usize>,
    pub card_list_group: Group,
    /// section loads: show the envelope
    pub envelope_visible: bool,
    /// section loads: quantity of the governing-case table (0 Q, 1 MB, 2 MD)
    pub envelope_quantity: usize,
    /// cross-section: `section_y_m` is a fuselage station x (RUMP card
    /// value) instead of a span station y (STRT)
    pub section_fuselage: bool,
    /// cross-section of a RUMP card: show the vertical run instead of the
    /// horizontal (superposed) one
    pub section_fuselage_vertical: bool,
    /// fuselage page: selected RULA card (index into `rula_cards`)
    pub fuselage_case: usize,
    pub fuselage_selection: Option<views::fuselage::FuselageKey>,
    /// section loads page: show the fuselage loads (RULA) instead of the wing
    pub section_loads_fuselage: bool,
}

impl Default for ViewState {
    fn default() -> Self {
        ViewState {
            show_raw_text_panel: false,
            scroll_to_selection: false,
            planform_selection: None,
            planform_show_output_stations: false,
            section_y_m: 0.0,
            section_thickness_exaggeration: 3.0,
            section_selection: None,
            section_overlay: crate::section::Overlay::Sigma,
            section_stress_unit: crate::section::StressUnit::NPerCm2,
            section_show_markers: true,
            material_selection: None,
            material_property: 0,
            laminate_selection: None,
            laminate_card_state: 0,
            aero_selection: None,
            aero_visible: Vec::new(),
            aero_mirrored: false,
            lada_selection: 0,
            ball_selection: None,
            vn_selection: None,
            project_vn_mass: 0,
            aircraft_texts_edit: false,
            project_vn_edit: false,
            project_masses_case: 0,
            project_masses_edit: false,
            modes_selection: 0,
            modes_amplitude: views::modes::DEFAULT_AMPLITUDE_OF_SPAN,
            modes_animate: false,
            modes_page: views::modes::Page::Shape,
            modes_3d: false,
            modes_quantity: views::stick_view::Quantity::EiVertical,
            modes_labels: true,
            modes_azimuth_deg: views::stick_view::DEFAULT_AZIMUTH_DEG,
            modes_elevation_deg: views::stick_view::DEFAULT_ELEVATION_DEG,
            modes_zoom: 1.0,
            modes_zoom_views: 1.0,
            modes_picked: None,
            modes_plot_component: mulabit_core::project::modes::StickComponent::Wing,
            control_surface_case: 0,
            layup_zone: 0,
            layup_show_panels: false,
            layup_edit: false,
            project_vn_selection: None,
            card_list_group: Group::Geometry,
            envelope_visible: true,
            envelope_quantity: 1,
            section_fuselage: false,
            section_fuselage_vertical: false,
            fuselage_case: 0,
            fuselage_selection: None,
            section_loads_fuselage: false,
        }
    }
}

/// What is persisted (eframe storage; eframe keeps the window state
/// itself). Serde field names are the stored keys.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct PersistentState {
    #[serde(rename = "recent")]
    pub recent_files: Vec<PathBuf>,
    pub units: UnitSystem,
    pub nav: Nav,
    #[serde(rename = "recent_ref")]
    pub recent_reference: Option<PathBuf>,
    /// display language of the GUI texts
    pub lang: crate::i18n::Lang,
    /// user material libraries (files outside the repository)
    pub library_paths: Vec<PathBuf>,
}

impl Default for PersistentState {
    fn default() -> Self {
        PersistentState {
            recent_files: Vec::new(),
            units: UnitSystem::Original,
            nav: Nav::Planform,
            recent_reference: None,
            lang: crate::i18n::Lang::De,
            library_paths: Vec::new(),
        }
    }
}

/// Opened document.
pub struct Document {
    pub path: Option<PathBuf>,
    pub text: String,
    pub encoding: DiskEncoding,
    /// modified since the last save
    pub dirty: bool,
}

impl Default for Document {
    fn default() -> Self {
        Document {
            path: None,
            text: String::new(),
            encoding: DiskEncoding::Cp850,
            dirty: false,
        }
    }
}

/// Calculation status for the status bar.
#[derive(Clone, Debug, PartialEq)]
pub enum CalcStatus {
    Idle,
    Running,
    Ok { case_count: usize, elapsed_ms: f64 },
    Error(String),
}

/// Loaded reference listing.
pub struct Reference {
    pub path: PathBuf,
    pub cases: Vec<ListingLoadCase>,
}

/// Action waiting for the "unsaved changes" decision.
#[derive(Clone, Debug)]
pub enum PendingAction {
    Open(Option<PathBuf>),
    /// The project of the start form, for which a file is chosen now.
    New,
    /// Read the project file again.
    Reload,
    Quit,
}

/// Answer of the "unsaved changes" dialog.
#[derive(Clone, Copy, PartialEq, Eq)]
enum UnsavedChoice {
    Save,
    Discard,
    Cancel,
}

pub struct MulabitApp {
    pub persistent: PersistentState,
    pub document: Document,
    pub deck: Deck,
    pub diagnostics: Vec<Diagnostic>,
    pub worker: Worker,
    /// time of the last edit, as long as it has not been computed yet
    pub last_edit_at: Option<Instant>,
    pub cases: Vec<CaseView>,
    /// distributions of the last MLTH card
    pub distributions: Vec<Distribution>,
    /// selected distributions (index = number - 1)
    pub distribution_selected: Vec<bool>,
    /// geometry from the last run
    pub geometry: Option<Geometry>,
    /// diagnostics of the core (computation)
    pub core_diagnostics: Vec<mulabit_core::input::dlff::Diagnostic>,
    /// run options (model/numerics parameters)
    pub run_options: RunOptions,
    pub calc_status: CalcStatus,
    /// cases selected for the section loads (index = case number - 1)
    pub case_selected: Vec<bool>,
    pub table_case: usize,
    pub reference: Option<Reference>,
    pub comparison_case: usize,
    pub comparison_quantity: views::comparison::ComparedQuantity,
    /// jump to this 0-based line in the raw text
    pub pending_jump_line: Option<usize>,
    /// status message (text, is error)
    pub message: Option<(String, bool)>,
    pub pending_action: Option<PendingAction>,
    /// changes of the lay-up with undo
    pub project_editor: views::project_editor::ProjectEditor,
    /// change of a definition with several uses: for all or only here
    pub edit_scope: views::edit_scope::EditScope,
    /// named definitions: what is shown
    pub definitions: views::definitions::State,
    pub aero_panels: views::aero_panels::State,
    pub airfoils: views::airfoils::State,
    /// section values from the contour (running job, result to confirm)
    pub section_values: views::section_values::State,
    /// material data sets and environments: what is shown
    pub conditions: views::conditions::State,
    pub input_tables: views::record_table::State,
    pub performance: views::performance::State,
    pub drag_measurements: views::drag_measurements::State,
    /// loading and file dialogs outside the drawing
    pub background: crate::background::Background,
    pub allow_close: bool,
    /// start form of a new project while it is shown
    pub new_project: Option<views::new_project::Form>,
    /// text of the "open path" dialog while it is shown
    pub path_input: Option<String>,
    pub highlight: views::raw_text::HighlightCache,
    /// input data of the drawing views (from the raw text)
    pub input: InputModel,
    pub view_state: ViewState,
    /// LFS envelopes of the last run (card line, envelope)
    pub lfs_envelopes: Vec<(usize, mulabit_core::aero::lfs::Envelope)>,
    /// cross-section stations of the last run
    pub sections: Vec<mulabit_core::section::SectionStation>,
    /// BIEG deflections (the last BIEG card wins per load case)
    pub deflections: Vec<mulabit_core::section::deflection::Deflection>,
    /// LSTB results of the last run
    pub lstb_results: Vec<mulabit_core::aero::lstb::LstbResult>,
    /// planform of the cross-section part from the last run
    pub core_planform: Option<crate::model::Planform>,
    /// fuselage (RULA) of the computation: cut loads, half width a(x)
    pub fuselage: mulabit_core::section::fuselage::Fuselage,
    pub rula_cards: Vec<mulabit_core::section::fuselage::RulaCard>,
    pub rump_results: Vec<mulabit_core::section::fuselage::RumpResult>,
    /// fuselage load cases as plot cases (one per RULA load case)
    pub fuselage_cases: Vec<CaseView>,
    /// selection of the fuselage load cases in the section-load plots
    pub fuselage_case_selected: Vec<bool>,
    /// opened aircraft project (three-view, component decks)
    pub project: Option<views::aircraft::ProjectState>,
    /// material library browser
    pub library: views::library::LibraryState,
    /// lay-up optimizer (running job, last result)
    pub optimizer: views::optimizer::OptimizerState,
}

impl Default for MulabitApp {
    fn default() -> Self {
        MulabitApp {
            persistent: PersistentState::default(),
            document: Document::default(),
            deck: Deck::default(),
            diagnostics: Vec::new(),
            worker: Worker::default(),
            last_edit_at: None,
            cases: Vec::new(),
            distributions: Vec::new(),
            distribution_selected: Vec::new(),
            geometry: None,
            core_diagnostics: Vec::new(),
            run_options: RunOptions::default(),
            calc_status: CalcStatus::Idle,
            case_selected: Vec::new(),
            table_case: 0,
            reference: None,
            comparison_case: 0,
            comparison_quantity: views::comparison::ComparedQuantity::ShearForce,
            pending_jump_line: None,
            message: None,
            pending_action: None,
            project_editor: Default::default(),
            edit_scope: Default::default(),
            definitions: Default::default(),
            aero_panels: Default::default(),
            airfoils: Default::default(),
            section_values: views::section_values::State::default(),
            conditions: views::conditions::State::default(),
            input_tables: Default::default(),
            performance: Default::default(),
            drag_measurements: Default::default(),
            background: Default::default(),
            allow_close: false,
            path_input: None,
            new_project: None,
            highlight: Default::default(),
            input: InputModel::default(),
            view_state: ViewState::default(),
            lfs_envelopes: Vec::new(),
            sections: Vec::new(),
            deflections: Vec::new(),
            lstb_results: Vec::new(),
            core_planform: None,
            fuselage: Default::default(),
            rula_cards: Vec::new(),
            rump_results: Vec::new(),
            fuselage_cases: Vec::new(),
            fuselage_case_selected: Vec::new(),
            project: None,
            library: Default::default(),
            optimizer: Default::default(),
        }
    }
}

impl MulabitApp {
    pub fn new(cc: &eframe::CreationContext<'_>, open: Option<PathBuf>) -> Self {
        cc.egui_ctx.set_fonts(views::fonts());
        let mut app = MulabitApp {
            background: crate::background::Background::new(cc),
            ..Default::default()
        };
        if let Some(storage) = cc.storage {
            if let Some(persistent) = eframe::get_value::<PersistentState>(storage, eframe::APP_KEY)
            {
                app.persistent = persistent;
            }
        }
        // before opening a file, so that its messages use the language
        crate::i18n::set_lang(app.persistent.lang);
        if let Some(path) = open {
            app.open_path(&path);
        }
        app
    }

    // ------------------------------------------------------------------
    // Document
    // ------------------------------------------------------------------

    /// Sets the text (newly loaded) and recomputes immediately.
    pub fn set_text(&mut self, text: String) {
        self.document.text = text;
        self.discard_results();
        self.reparse();
        // a station of the previous deck: start at the first one of this
        let stations = self.input.structure.stations();
        let section_y_m = self.view_state.section_y_m;
        if let Some(first) = stations.first() {
            if !stations
                .iter()
                .any(|s| (s.y_m - section_y_m).abs() < SAME_POSITION_M)
            {
                self.view_state.section_y_m = first.y_m;
            }
        }
        // a fuselage station of the previous deck is no wing station
        if self.deck.first_card("RUMP").is_none() {
            self.view_state.section_fuselage = false;
        }
        // fuselage-only deck: start on the fuselage page instead of an
        // empty planform; without fuselage cards leave the fuselage page
        if self.fuselage_only() && self.persistent.nav == Nav::Planform {
            self.persistent.nav = Nav::Fuselage;
        } else if !self.has_fuselage_cards() && self.persistent.nav == Nav::Fuselage {
            self.persistent.nav = Nav::Planform;
        }
        let now = Instant::now();
        self.last_edit_at = Some(now.checked_sub(DEBOUNCE).unwrap_or(now));
    }

    /// Drops the results of the previous deck: the views must not draw the
    /// new input with its planform, sections or cases.
    fn discard_results(&mut self) {
        self.worker.discard();
        self.calc_status = CalcStatus::Idle;
        self.cases.clear();
        self.distributions.clear();
        self.geometry = None;
        self.core_diagnostics.clear();
        self.lfs_envelopes.clear();
        self.sections.clear();
        self.deflections.clear();
        self.lstb_results.clear();
        self.core_planform = None;
        self.fuselage = Default::default();
        self.rula_cards.clear();
        self.rump_results.clear();
        self.fuselage_cases.clear();
    }

    /// After every editor change.
    pub fn on_edit(&mut self) {
        self.document.dirty = true;
        self.last_edit_at = Some(Instant::now());
    }

    pub fn reparse(&mut self) {
        self.deck = Deck::parse(&self.document.text);
        self.input = InputModel::build(&self.deck);
        if self.view_state.section_y_m == 0.0 {
            if let Some(station) = self.input.structure.stations().first() {
                self.view_state.section_y_m = station.y_m;
            }
        }
        self.diagnostics = plausi::check(&self.deck);
        self.diagnostics
            .extend(crate::model::web_diagnostics(&self.input));
        self.merge_core_diagnostics();
    }

    /// The deck contains fuselage cards (RULA or RUMP).
    pub fn has_fuselage_cards(&self) -> bool {
        self.deck.first_card("RULA").is_some() || self.deck.first_card("RUMP").is_some()
    }

    /// Fuselage cards but no wing planform (UMR/UMRA): fuselage-only deck.
    pub fn fuselage_only(&self) -> bool {
        self.has_fuselage_cards()
            && self.deck.first_card("UMR").is_none()
            && self.deck.first_card("UMRA").is_none()
    }

    /// Planform: from the computation (identical to the cross-section
    /// part), otherwise from the UMR card in the text (same function).
    pub fn planform(&self) -> Option<crate::model::Planform> {
        self.core_planform
            .clone()
            .or_else(|| self.input.planform.clone())
    }

    pub fn open_path(&mut self, path: &Path) {
        match std::fs::read(path) {
            Ok(raw)
                if std::str::from_utf8(&raw).is_ok_and(mulabit_core::project::is_project_json) =>
            {
                self.open_project(path);
            }
            Ok(raw) => {
                let decoded = decode_dat(&raw);
                self.document = Document {
                    path: Some(path.to_path_buf()),
                    text: String::new(),
                    encoding: decoded.encoding,
                    dirty: false,
                };
                self.set_text(decoded.text);
                self.add_recent_file(path);
                self.message = Some((
                    trf!(
                        "geöffnet: {} ({}{})",
                        "opened: {} ({}{})",
                        path.display(),
                        decoded.encoding.label(),
                        if decoded.crlf {
                            ", CRLF"
                        } else {
                            tr(", LF → wird als CRLF gespeichert")
                        }
                    ),
                    false,
                ));
            }
            Err(e) => {
                self.persistent.recent_files.retain(|p| p != path);
                self.message = Some((
                    trf!(
                        "Öffnen fehlgeschlagen: {}: {e}",
                        "Open failed: {}: {e}",
                        path.display()
                    ),
                    true,
                ));
            }
        }
    }

    /// Opens an aircraft project: builds the component decks, runs them,
    /// shows the three-view and loads the wing deck into the other views.
    /// With a window in the background ([`crate::background`]).
    pub fn open_project(&mut self, path: &Path) {
        self.load_project(path, LoadKind::Open);
    }

    /// Takes over a computed project.
    pub(crate) fn project_loaded(
        &mut self,
        path: &Path,
        kind: LoadKind,
        mut result: Result<views::aircraft::ProjectState, String>,
    ) {
        if matches!(kind, LoadKind::New(_)) {
            let written = result.and_then(|mut state| {
                mulabit_core::project::save(state.built.input_project(), path)?;
                state.dirty = false;
                Ok(state)
            });
            match (written, &mut self.new_project) {
                (Err(message), Some(form)) => {
                    form.failed(message);
                    return;
                }
                (written, _) => result = written,
            }
            self.new_project = None;
        }
        let loaded = result.is_ok();
        let active = self.project.as_ref().and_then(|p| p.active_deck);
        let nav = self.persistent.nav;
        let before = self
            .project
            .as_ref()
            .map(|p| p.run.critical_margins.clone());
        match (&kind, &result) {
            (LoadKind::Recompute, Ok(_)) => {
                self.project_editor.computed(before.unwrap_or_default());
            }
            (LoadKind::Recompute, Err(e)) => self.project_editor.error = Some(e.clone()),
            (LoadKind::Open | LoadKind::New(_), Ok(_)) => {
                self.optimizer.discard();
                self.project_editor = Default::default();
                self.edit_scope = Default::default();
                self.definitions = Default::default();
                // both belong to the project opened before
                self.section_values = Default::default();
                self.conditions.selection = None;
                self.input_tables = Default::default();
            }
            (LoadKind::Reload(_), Ok(_)) => {
                self.project_editor = Default::default();
                self.edit_scope = Default::default();
            }
            (_, Err(_)) => {}
        }
        self.show_project(path, result);
        let message = match kind {
            LoadKind::Open | LoadKind::New(_) => return,
            LoadKind::Reload(message) => message,
            LoadKind::Recompute => Some((
                tr("Geändertes Projekt gerechnet – noch nicht gespeichert").into(),
                false,
            )),
        };
        if let (true, Some(i), Some(state)) = (loaded, active, &self.project) {
            if i < state.built.decks.len() && !self.document.dirty {
                self.open_project_deck(i);
            }
        }
        self.persistent.nav = nav;
        if let (true, Some(message)) = (loaded, message) {
            self.message = Some(message);
        }
    }

    fn show_project(&mut self, path: &Path, result: Result<views::aircraft::ProjectState, String>) {
        match result {
            Ok(mut state) => {
                // project entries whose library entry changed (info)
                let paths = self.persistent.library_paths.clone();
                let libraries = self.library.ensure_loaded(&paths);
                state
                    .run
                    .diagnostics
                    .extend(mulabit_core::project::library::changed_entries(
                        state.built.input_project(),
                        libraries,
                    ));
                let errors = state
                    .run
                    .diagnostics
                    .iter()
                    .filter(|d| d.severity == mulabit_core::project::checks::CheckSeverity::Error)
                    .count();
                self.project = Some(state);
                self.add_recent_file(path);
                self.persistent.nav = Nav::Aircraft;
                if !self.document.dirty {
                    self.open_project_deck(0);
                    self.persistent.nav = Nav::Aircraft;
                }
                self.message = Some((
                    trf!(
                        "Projekt geöffnet: {}{}",
                        "Project opened: {}{}",
                        path.display(),
                        if errors > 0 {
                            trf!(
                                " – {errors} Fehler in der Konsistenzprüfung",
                                " – {errors} errors in the consistency check"
                            )
                        } else {
                            String::new()
                        }
                    ),
                    errors > 0,
                ));
            }
            Err(e) => {
                self.message = Some((
                    trf!("Projekt nicht geöffnet: {e}", "Project not opened: {e}"),
                    true,
                ));
            }
        }
    }

    /// Copies the checked library entries (with their dependencies) into
    /// the opened project, as one step that can be undone; saving is up to
    /// the user as with every other change.
    pub fn import_library_entries(&mut self) {
        use mulabit_core::project::library::{self, ClashPolicy};
        if let Some(reason) = self.project_locked() {
            self.message = Some((reason.into(), true));
            return;
        }
        let Some(state) = &self.project else { return };
        let Some(libraries) = &self.library.libraries else {
            return;
        };
        let names: Vec<String> = self
            .library
            .checked
            .iter()
            .filter_map(|(index, _, name)| {
                libraries
                    .get(*index)
                    .map(|l| format!("{}#{name}", l.file_name))
            })
            .collect();
        let names: Vec<&str> = names.iter().map(String::as_str).collect();
        let policy = if self.library.skip_on_clash {
            ClashPolicy::Skip
        } else {
            ClashPolicy::Rename
        };
        let mut changed = state.built.input_project().clone();
        let report = match library::import(&mut changed, libraries, &names, policy) {
            Ok(report) => report,
            Err(e) => {
                self.message = Some((e, true));
                return;
            }
        };
        if report.changed() == 0 {
            self.message = Some((
                trf!(
                    "Nichts übernommen: {}",
                    "Nothing added: {}",
                    report.lines().join("; ")
                ),
                false,
            ));
            return;
        }
        self.edit_project(None, |project| {
            *project = changed;
            true
        });
        self.library.checked.clear();
        self.message = Some((
            trf!(
                "{} Einträge ins Projekt übernommen – noch nicht gespeichert",
                "{} entries added to the project – not saved yet",
                report.changed()
            ),
            false,
        ));
    }

    /// Writes the opened project to its file (canonical JSON, previous
    /// file as `.bak`).
    pub fn save_project(&mut self) -> bool {
        let Some(state) = &mut self.project else {
            return false;
        };
        let path = state.path.clone();
        let result = mulabit_core::project::save(state.built.input_project(), &path);
        let saved = result.is_ok();
        if saved {
            state.dirty = false;
        }
        self.message = Some(match result {
            Ok(backup) => (
                trf!(
                    "Projekt gespeichert: {}{}",
                    "Project saved: {}{}",
                    path.display(),
                    backup.map_or(String::new(), |b| trf!(
                        " (vorher: {})",
                        " (previous: {})",
                        b.display()
                    ))
                ),
                false,
            ),
            Err(e) => (e, true),
        });
        saved
    }

    /// The file chosen for a project, with its extension.
    pub(crate) fn project_file(path: &Path) -> Result<PathBuf, String> {
        if path
            .extension()
            .is_some_and(|e| e.eq_ignore_ascii_case(PROJECT_EXTENSION))
        {
            return Ok(path.to_path_buf());
        }
        // not every file dialog adds it; the dialog has not asked about
        // this file then
        let mut name = path.as_os_str().to_os_string();
        name.push(".");
        name.push(PROJECT_EXTENSION);
        let path = PathBuf::from(name);
        if path.exists() {
            return Err(trf!(
                "Projekt nicht gespeichert: {} gibt es schon",
                "Project not saved: {} exists already",
                path.display()
            ));
        }
        Ok(path)
    }

    /// Writes the opened project to another file and goes on with that one;
    /// the file it was read from stays as it is. Undo and the shown results
    /// stay. False: not written, the project belongs to its old file.
    pub fn save_project_as(&mut self, path: &Path) -> bool {
        let path = match Self::project_file(path) {
            Ok(path) => path,
            Err(message) => {
                self.message = Some((message, true));
                return false;
            }
        };
        let Some(state) = &mut self.project else {
            return false;
        };
        let before = std::mem::replace(&mut state.path, path.clone());
        if self.save_project() {
            self.add_recent_file(&path);
            return true;
        }
        if let Some(state) = &mut self.project {
            state.path = before;
        }
        false
    }

    /// Asks for the file of [`Self::save_project_as`].
    pub fn save_project_as_dialog(&mut self) {
        let Some(state) = &self.project else { return };
        let mut dialog = self
            .background
            .file_dialog()
            .add_filter(tr("Flugzeugprojekt"), &[PROJECT_EXTENSION]);
        if let Some(dir) = state.path.parent() {
            dialog = dialog.set_directory(dir);
        }
        if let Some(name) = state.path.file_name() {
            dialog = dialog.set_file_name(name.to_string_lossy());
        }
        self.choose_path(dialog, PathChoice::Save, |app, path| {
            app.save_project_as(path);
        });
    }

    /// "Speichern" (menu, Ctrl+S): the deck if it was changed or read from a
    /// file, the project if only that has changes. A deck generated from the
    /// project has no file of its own: nothing to save without changes.
    pub fn save_changes(&mut self) -> bool {
        if self.document.dirty {
            self.save()
        } else if self.project_dirty() {
            self.save_project()
        } else if self.project.is_some() && self.document.path.is_none() {
            self.message = Some((tr("Keine ungespeicherten Änderungen").into(), false));
            true
        } else {
            self.save()
        }
    }

    /// The opened project was edited in the GUI and not saved.
    pub fn project_dirty(&self) -> bool {
        self.project.as_ref().is_some_and(|p| p.dirty)
    }

    /// Re-reads the opened project (after editing the JSON file); `message`:
    /// shown at the end instead of the usual one.
    pub fn reload_project(&mut self, message: Option<crate::background::Message>) {
        let Some(state) = &self.project else { return };
        let path = state.path.clone();
        self.load_project(&path, LoadKind::Reload(message));
    }

    /// Computes the project as changed in the GUI, without saving it.
    pub fn recompute_project(&mut self) {
        let Some(state) = &self.project else { return };
        let path = state.path.clone();
        self.load_project(&path, LoadKind::Recompute);
    }

    /// Loads a generated component deck into the document (unnamed: it is
    /// generated from the project and edited there) and opens its view.
    pub fn open_project_deck(&mut self, index: usize) {
        let Some(state) = &mut self.project else {
            return;
        };
        if index >= state.built.decks.len() {
            return;
        }
        if self.document.dirty {
            self.message = Some((
                tr("Ungespeicherte Änderungen im aktuellen Deck – erst speichern oder verwerfen")
                    .into(),
                true,
            ));
            return;
        }
        let bytes = state.deck_bytes(index);
        let label = state.deck_label(index);
        let kind = state.built.decks[index].kind;
        state.active_deck = Some(index);
        let decoded = decode_dat(&bytes);
        self.document = Document {
            path: None,
            text: String::new(),
            encoding: decoded.encoding,
            dirty: false,
        };
        self.set_text(decoded.text);
        self.persistent.nav = views::aircraft::nav_for(kind);
        self.message = Some((
            trf!(
                "{label}: aus dem Projekt erzeugt – Änderungen in der Projektdatei vornehmen",
                "{label}: generated from the project – make changes in the project file"
            ),
            false,
        ));
    }

    /// Writes the component decks of the project into `dir`.
    pub fn write_project_decks(&mut self, dir: &Path) {
        let Some(state) = &self.project else { return };
        self.message = Some(
            match mulabit_core::project::write_decks(&state.built, dir) {
                Ok(files) => (
                    trf!(
                        "{} Dateien geschrieben nach {}",
                        "{} files written to {}",
                        files.len(),
                        dir.display()
                    ),
                    false,
                ),
                Err(e) => (
                    trf!("Decks nicht geschrieben: {e}", "Decks not written: {e}"),
                    true,
                ),
            },
        );
    }

    fn add_recent_file(&mut self, path: &Path) {
        let path = path.to_path_buf();
        self.persistent.recent_files.retain(|p| p != &path);
        self.persistent.recent_files.insert(0, path);
        self.persistent.recent_files.truncate(MAX_RECENT_FILES);
    }

    /// Saves to `path` in `encoding` (always CRLF). true = ok.
    pub fn save_to(&mut self, path: &Path, encoding: DiskEncoding) -> bool {
        let bytes = match encode_dat(&self.document.text, encoding) {
            Ok(bytes) => bytes,
            Err(e) => {
                self.message = Some((
                    trf!(
                        "{e} – nicht gespeichert (ggf. „Speichern als UTF-8…“)",
                        "{e} – not saved (use “Save as UTF-8…” if needed)"
                    ),
                    true,
                ));
                self.pending_jump_line = Some(e.line - 1);
                return false;
            }
        };
        match std::fs::write(path, bytes) {
            Ok(()) => {
                self.document.path = Some(path.to_path_buf());
                self.document.encoding = encoding;
                self.document.dirty = false;
                self.add_recent_file(path);
                self.message = Some((
                    trf!(
                        "gespeichert: {} ({}, CRLF)",
                        "saved: {} ({}, CRLF)",
                        path.display(),
                        encoding.label()
                    ),
                    false,
                ));
                true
            }
            Err(e) => {
                self.message = Some((
                    trf!("Speichern fehlgeschlagen: {e}", "Save failed: {e}"),
                    true,
                ));
                false
            }
        }
    }

    pub fn save(&mut self) -> bool {
        match self.document.path.clone() {
            Some(path) => self.save_to(&path, self.document.encoding),
            None => self.save_as(DiskEncoding::Cp850),
        }
    }

    pub fn save_as(&mut self, encoding: DiskEncoding) -> bool {
        let mut dialog = self
            .background
            .file_dialog()
            .add_filter(tr("MULABIT-Eingabe"), &["dat", "DAT"]);
        if let Some(path) = &self.document.path {
            if let Some(dir) = path.parent() {
                dialog = dialog.set_directory(dir);
            }
            if let Some(name) = path.file_name() {
                dialog = dialog.set_file_name(name.to_string_lossy());
            }
        }
        match dialog.save_file() {
            Some(path) => self.save_to(&path, encoding),
            None => false,
        }
    }

    pub fn open_dialog(&mut self) {
        let mut dialog = self
            .background
            .file_dialog()
            .add_filter(tr("MULABIT-Eingabe"), &["dat", "DAT"])
            .add_filter(tr("Flugzeugprojekt"), &["json", "JSON"])
            .add_filter(tr("alle Dateien"), &["*"]);
        if let Some(dir) = self
            .persistent
            .recent_files
            .first()
            .and_then(|p| p.parent())
        {
            dialog = dialog.set_directory(dir);
        }
        self.choose_path(dialog, PathChoice::Open, Self::open_path);
    }

    /// Runs the action or (with unsaved changes) asks first.
    pub fn request_action(&mut self, action: PendingAction, ctx: &egui::Context) {
        let replaces_project = matches!(
            action,
            PendingAction::Quit
                | PendingAction::Reload
                | PendingAction::Open(_)
                | PendingAction::New
        );
        if self.document.dirty || (replaces_project && self.project_dirty()) {
            self.pending_action = Some(action);
        } else {
            self.run_action(action, ctx);
        }
    }

    fn run_action(&mut self, action: PendingAction, ctx: &egui::Context) {
        match action {
            PendingAction::Open(Some(path)) => self.open_path(&path),
            PendingAction::Open(None) => self.open_dialog(),
            PendingAction::Reload => self.reload_project(None),
            PendingAction::New => self.new_project_dialog(),
            PendingAction::Quit => {
                self.allow_close = true;
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            }
        }
    }

    pub fn load_reference(&mut self, path: &Path) {
        match std::fs::read(path) {
            Ok(raw) => {
                let cases = parse_listing(&raw);
                self.message = Some((
                    trf!(
                        "Referenz: {} ({} Lastfälle)",
                        "Reference: {} ({} load cases)",
                        path.display(),
                        cases.len()
                    ),
                    cases.is_empty(),
                ));
                self.persistent.recent_reference = Some(path.to_path_buf());
                self.reference = Some(Reference {
                    path: path.to_path_buf(),
                    cases,
                });
            }
            Err(e) => self.message = Some((trf!("Referenz: {e}", "Reference: {e}"), true)),
        }
    }

    pub fn reference_dialog(&mut self) {
        let mut dialog = self
            .background
            .file_dialog()
            .add_filter("MULABIT-Listing", &["L", "l", "ERG", "erg", "example"])
            .add_filter(tr("alle Dateien"), &["*"]);
        if let Some(dir) = self
            .persistent
            .recent_reference
            .as_ref()
            .and_then(|p| p.parent())
            .or_else(|| self.document.path.as_ref().and_then(|p| p.parent()))
        {
            dialog = dialog.set_directory(dir);
        }
        self.choose_path(dialog, PathChoice::Open, Self::load_reference);
    }

    // ------------------------------------------------------------------
    // Computation
    // ------------------------------------------------------------------

    /// Debounce + collect results. Returns the time until the next
    /// necessary repaint.
    pub fn tick(&mut self, ctx: &egui::Context) -> Option<Duration> {
        if let Some(outcome) = self.worker.poll() {
            match outcome.result {
                Ok(computed) => {
                    let cases = computed.cases;
                    self.distributions = computed.distributions;
                    self.geometry = computed.geometry;
                    self.core_diagnostics = computed.diagnostics;
                    self.lfs_envelopes = computed.lfs_envelopes;
                    self.sections = computed.sections;
                    self.deflections = computed.deflections;
                    self.lstb_results = computed.lstb_results;
                    self.core_planform = (computed.planform.chord_pairs.len() >= 2)
                        .then(|| crate::model::Planform::from_core(computed.planform));
                    self.fuselage_cases =
                        views::fuselage::case_views(&computed.fuselage, &computed.rula_cards);
                    if self.fuselage_case_selected.len() != self.fuselage_cases.len() {
                        self.fuselage_case_selected = vec![true; self.fuselage_cases.len()];
                    }
                    self.fuselage = computed.fuselage;
                    self.rula_cards = computed.rula_cards;
                    self.rump_results = computed.rump_results;
                    self.view_state.fuselage_case = self
                        .view_state
                        .fuselage_case
                        .min(self.rula_cards.len().saturating_sub(1));
                    if self.input.structure.strt_cards.is_empty() {
                        // fuselage-only: cross-section starts at the first RUMP card
                        if let Some(first) = self.rump_results.first() {
                            let known = self.rump_results.iter().any(|r| {
                                (r.card.x_m - self.view_state.section_y_m).abs() < SAME_POSITION_M
                            });
                            if !known || !self.view_state.section_fuselage {
                                self.view_state.section_y_m = first.card.x_m;
                                self.view_state.section_fuselage = true;
                            }
                        }
                    }
                    self.diagnostics = plausi::check(&self.deck);
                    self.diagnostics
                        .extend(crate::model::web_diagnostics(&self.input));
                    self.merge_core_diagnostics();
                    self.calc_status = CalcStatus::Ok {
                        case_count: cases.len(),
                        elapsed_ms: outcome.elapsed.as_secs_f64() * MS_PER_S,
                    };
                    if self.case_selected.len() != cases.len() {
                        // new cases: select all except the neutral-point case
                        self.case_selected = (0..cases.len())
                            .map(|i| cases.len() == 1 || i > 0)
                            .collect();
                    }
                    self.cases = cases;
                }
                Err(e) => self.calc_status = CalcStatus::Error(e),
            }
        }
        if let Some(edit_at) = self.last_edit_at {
            let elapsed = edit_at.elapsed();
            if elapsed >= DEBOUNCE {
                self.last_edit_at = None;
                self.reparse();
                let bytes = crate::encoding::encode_cp850_lossy(&self.document.text)
                    .split(|&b| b == b'\n')
                    .collect::<Vec<_>>()
                    .join(&b"\r\n"[..]);
                let repaint_ctx = ctx.clone();
                let options = RunOptions {
                    params: self.deck_params(),
                    ..self.run_options.clone()
                };
                self.calc_status = CalcStatus::Running;
                self.worker
                    .submit(bytes, options, move || repaint_ctx.request_repaint());
            } else {
                return Some(DEBOUNCE - elapsed);
            }
        }
        None
    }

    // ------------------------------------------------------------------
    // UI
    // ------------------------------------------------------------------

    /// Draws the whole window (without eframe::Frame -> testable headless).
    pub fn draw(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        if crate::i18n::lang() != self.persistent.lang {
            // language switched (or restored): regenerate the GUI's own
            // diagnostics and case titles in the new language
            crate::i18n::set_lang(self.persistent.lang);
            self.reparse();
            if !self.document.text.is_empty() {
                self.recompute_now();
            }
        }
        if let Some(delay) = self.tick(&ctx) {
            ctx.request_repaint_after(delay);
        }
        self.poll_background();
        let waiting = self.background.waiting();
        let mut save = false;
        if waiting {
            // no input into data that the job is about to replace
            ui.disable();
        } else {
            save = self.handle_shortcuts(&ctx);
        }
        self.close_guard(&ctx);

        egui::Panel::top("menu").show(ui, |ui| self.draw_menu(ui));
        egui::Panel::bottom("status").show(ui, |ui| views::status::show(self, ui));
        egui::Panel::left("nav")
            .resizable(true)
            .default_size(170.0)
            .show(ui, |ui| self.draw_navigation(ui));
        if self.view_state.show_raw_text_panel && self.persistent.nav != Nav::RawText {
            egui::Panel::right("rohtext_side")
                .resizable(true)
                .default_size(460.0)
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.strong(tr("Rohtext"));
                        ui.weak(tr(
                            "Änderungen werden nach 0,3 s neu gerechnet und gezeichnet",
                        ));
                        if ui.small_button("✖").clicked() {
                            self.view_state.show_raw_text_panel = false;
                        }
                    });
                    views::raw_text::show(self, ui);
                });
        }
        egui::CentralPanel::default().show(ui, |ui| match self.persistent.nav {
            Nav::RawText => views::raw_text::show(self, ui),
            Nav::InputGroup(group) => views::cards::show(self, ui, group),
            Nav::CardList => {
                let mut group = self.view_state.card_list_group;
                ui.horizontal(|ui| {
                    for candidate in Group::ALL {
                        ui.selectable_value(&mut group, candidate, tr(candidate.label()));
                    }
                });
                self.view_state.card_list_group = group;
                views::cards::show(self, ui, group)
            }
            Nav::CrossSection => views::cross_section::show(self, ui),
            Nav::Materials => views::materials::show(self, ui),
            Nav::Aerodynamics => views::aerodynamics::show(self, ui),
            Nav::Masses => views::masses::show(self, ui),
            Nav::VnDiagram => views::vn::show(self, ui),
            Nav::Overview => views::overview::show(self, ui),
            Nav::SectionLoads => views::section_loads::show(self, ui),
            Nav::LoadCaseTables => views::load_cases::show(self, ui),
            Nav::Comparison => views::comparison::show(self, ui),
            Nav::Planform => views::planform::show(self, ui),
            Nav::Distributions => views::distributions::show(self, ui),
            Nav::Parameters => views::parameters::show(self, ui),
            Nav::Fuselage => views::fuselage::show(self, ui),
            Nav::Aircraft => views::aircraft::show(self, ui),
            Nav::ProjectVn => views::project_vn::show(self, ui),
            Nav::AeroPanels => views::aero_panels::show(self, ui),
            Nav::Airfoils => views::airfoils::show(self, ui),
            Nav::Performance => views::performance::show(self, ui),
            Nav::ControlSurface(index) => views::control_surface::show(self, ui, index),
            Nav::Layup => views::layup::show(self, ui),
            Nav::Definitions => views::definitions::show(self, ui),
            Nav::Optimizer => views::optimizer::show(self, ui),
            Nav::Library => views::library::show(self, ui),
            Nav::Modes => views::modes::show(self, ui),
            Nav::ProjectMasses => views::project_masses::show(self, ui),
        });
        self.draw_modals(&ctx);
        // a computed project about to arrive would replace the answer's edit
        if !waiting && self.pending_action.is_none() && self.path_input.is_none() {
            self.draw_scope_dialog(&ctx);
            self.draw_new_project(&ctx);
        }
        // after the pages: an entry completed by Ctrl+S is in the project;
        // one that waits for its scope is asked about first
        if save && !self.edit_scope.is_open() {
            self.save_changes();
        }
        self.draw_waiting(&ctx);
    }

    /// Ctrl+O and Ctrl+S; true: save once the pages are drawn. Not while a
    /// dialog waits for its answer.
    fn handle_shortcuts(&mut self, ctx: &egui::Context) -> bool {
        use egui::{Key, KeyboardShortcut, Modifiers};
        let save = KeyboardShortcut::new(Modifiers::COMMAND, Key::S);
        let open = KeyboardShortcut::new(Modifiers::COMMAND, Key::O);
        let save = ctx.input_mut(|i| i.consume_shortcut(&save));
        let open = ctx.input_mut(|i| i.consume_shortcut(&open));
        if self.pending_action.is_some()
            || self.path_input.is_some()
            || self.new_project.is_some()
            || self.edit_scope.is_open()
        {
            return false;
        }
        if open {
            self.request_action(PendingAction::Open(None), ctx);
        }
        if save && !self.document.dirty {
            // completes an entry in a field of the project
            ctx.memory_mut(|m| {
                if let Some(field) = m.focused() {
                    m.surrender_focus(field);
                }
            });
        }
        save
    }

    /// Intercepts closing the window with unsaved changes.
    fn close_guard(&mut self, ctx: &egui::Context) {
        if ctx.input(|i| i.viewport().close_requested())
            && (self.document.dirty || self.project_dirty())
            && !self.allow_close
        {
            ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            self.pending_action = Some(PendingAction::Quit);
        }
    }

    fn draw_menu(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        egui::MenuBar::new().ui(ui, |ui| {
            ui.menu_button(tr("Datei"), |ui| {
                if ui.button(tr("Neues Projekt…")).clicked() {
                    self.open_new_project_form();
                }
                if ui.button(tr("Öffnen…   Strg+O")).clicked() {
                    self.request_action(PendingAction::Open(None), &ctx);
                }
                if ui.button(tr("Pfad öffnen… (ohne Dialog)")).clicked() {
                    self.path_input = Some(String::new());
                }
                ui.menu_button(tr("Zuletzt geöffnet"), |ui| {
                    if self.persistent.recent_files.is_empty() {
                        ui.weak(tr("(leer)"));
                    }
                    for path in self.persistent.recent_files.clone() {
                        if ui.button(path.display().to_string()).clicked() {
                            self.request_action(PendingAction::Open(Some(path)), &ctx);
                        }
                    }
                });
                ui.separator();
                if ui.button(tr("Speichern   Strg+S")).clicked() {
                    self.save_changes();
                }
                if ui.button(tr("Speichern unter… (CP850)")).clicked() {
                    self.save_as(DiskEncoding::Cp850);
                }
                if ui.button(tr("Speichern als UTF-8…")).clicked() {
                    self.save_as(DiskEncoding::Utf8);
                }
                if ui
                    .add_enabled(
                        self.project.is_some(),
                        egui::Button::new(tr("Projekt speichern (JSON, mit .bak)")),
                    )
                    .clicked()
                {
                    self.save_project();
                }
                if ui
                    .add_enabled(
                        self.project.is_some(),
                        egui::Button::new(tr("Projekt speichern unter…")),
                    )
                    .clicked()
                {
                    self.save_project_as_dialog();
                }
                ui.separator();
                if ui.button(tr("Beenden")).clicked() {
                    self.request_action(PendingAction::Quit, &ctx);
                }
            });
            ui.menu_button(tr("Referenz"), |ui| {
                if ui.button(tr("Parameter laden (TOML)…")).clicked() {
                    let dialog = self.background.file_dialog().add_filter("TOML", &["toml"]);
                    self.choose_path(dialog, PathChoice::Open, Self::load_params);
                }
                if ui.button(tr("Parameter: Standard (ISA)")).clicked() {
                    self.run_options.params = Default::default();
                    self.recompute_now();
                }
                ui.separator();
                if ui.button(tr("Listing laden (.L/.ERG)…")).clicked() {
                    self.reference_dialog();
                    self.persistent.nav = Nav::Comparison;
                }
                if let Some(path) = self.persistent.recent_reference.clone() {
                    if ui
                        .button(trf!("zuletzt: {}", "recent: {}", path.display()))
                        .clicked()
                    {
                        self.load_reference(&path);
                        self.persistent.nav = Nav::Comparison;
                    }
                }
            });
        });
    }

    fn draw_navigation(&mut self, ui: &mut egui::Ui) {
        let nav = &mut self.persistent.nav;
        ui.add_space(4.0);
        if let Some(project) = &self.project {
            ui.strong(tr("PROJEKT"));
            ui.selectable_value(nav, Nav::Aircraft, tr("Flugzeug"));
            // tree: aircraft -> parent component -> its control surfaces
            let surfaces = &project.built.surfaces;
            let role = project.built.project.horizontal_surface_role();
            let mut parent = None;
            for (i, surface) in surfaces.iter().enumerate() {
                if parent != Some(surface.parent) {
                    parent = Some(surface.parent);
                    ui.indent(("nav_parent", i), |ui| {
                        ui.weak(views::control_surface::parent_label_with_role(
                            surface.parent,
                            role,
                        ));
                    });
                }
                ui.indent(("nav_surface", i), |ui| {
                    ui.indent(("nav_surface_inner", i), |ui| {
                        if ui
                            .selectable_label(
                                *nav == Nav::ControlSurface(i),
                                views::control_surface::nav_label_with_role(surface, role),
                            )
                            .clicked()
                            && *nav != Nav::ControlSurface(i)
                        {
                            *nav = Nav::ControlSurface(i);
                            self.view_state.control_surface_case = 0;
                        }
                    });
                });
            }
            ui.selectable_value(nav, Nav::Layup, tr("Lagenaufbau"));
            ui.selectable_value(nav, Nav::Definitions, tr("Definitionen"));
            ui.selectable_value(nav, Nav::Optimizer, tr("Optimierer"));
            ui.selectable_value(nav, Nav::AeroPanels, tr("Aero-Panels"));
            ui.selectable_value(nav, Nav::Airfoils, tr("Profile"));
            ui.selectable_value(nav, Nav::ProjectVn, tr("V-n-Diagramm"));
            ui.selectable_value(nav, Nav::ProjectMasses, tr("Massenaufstellung"));
            ui.selectable_value(nav, Nav::Modes, tr("Eigenformen"));
            ui.selectable_value(nav, Nav::Performance, tr("Flugleistungen"));
            ui.add_space(4.0);
        }
        ui.strong(tr("EINGABE"));
        ui.selectable_value(nav, Nav::Planform, tr("Grundriss"));
        if self.deck.first_card("RULA").is_some() || self.deck.first_card("RUMP").is_some() {
            ui.selectable_value(nav, Nav::Fuselage, tr("Rumpf"));
        }
        ui.selectable_value(nav, Nav::CrossSection, tr("Querschnitt"));
        ui.selectable_value(nav, Nav::Materials, tr("Werkstoffe & Laminate"));
        ui.selectable_value(nav, Nav::Library, tr("Werkstoffbibliothek"));
        ui.selectable_value(nav, Nav::Aerodynamics, tr("Aerodynamik"));
        ui.selectable_value(nav, Nav::Masses, tr("Massen"));
        ui.selectable_value(nav, Nav::VnDiagram, tr("Lastfälle (V-n)"));
        ui.add_space(4.0);
        ui.selectable_value(nav, Nav::RawText, tr("Rohtext"));
        if !matches!(*nav, Nav::RawText) {
            ui.checkbox(
                &mut self.view_state.show_raw_text_panel,
                tr("Rohtext daneben"),
            );
        }
        ui.selectable_value(
            nav,
            Nav::CardList,
            trf!("Kartenliste ({})", "Card list ({})", self.deck.cards.len()),
        );
        ui.selectable_value(nav, Nav::Parameters, tr("Parameter"));
        ui.add_space(8.0);
        ui.strong(tr("AUSGABE"));
        ui.selectable_value(nav, Nav::Overview, tr("Übersicht"));
        ui.selectable_value(nav, Nav::Distributions, tr("Verteilungen"));
        ui.selectable_value(nav, Nav::SectionLoads, tr("Schnittlasten"));
        ui.selectable_value(nav, Nav::LoadCaseTables, tr("Lastfalltabellen"));
        ui.selectable_value(nav, Nav::Comparison, tr("Vergleich mit .L"));
    }

    fn draw_modals(&mut self, ctx: &egui::Context) {
        if let Some(action) = self.pending_action.clone() {
            let mut choice = None;
            egui::Modal::new(egui::Id::unique("unsaved")).show(ctx, |ui| {
                ui.heading(tr("Ungespeicherte Änderungen"));
                ui.label(tr("Die Eingabe wurde geändert. Vorher speichern?"));
                ui.horizontal(|ui| {
                    if ui.button(tr("Speichern")).clicked() {
                        choice = Some(UnsavedChoice::Save);
                    }
                    if ui.button(tr("Verwerfen")).clicked() {
                        choice = Some(UnsavedChoice::Discard);
                    }
                    if ui.button(tr("Abbrechen")).clicked() {
                        choice = Some(UnsavedChoice::Cancel);
                    }
                });
            });
            match choice {
                Some(UnsavedChoice::Save) => {
                    let document = !self.document.dirty || self.save();
                    let project = !self.project_dirty() || self.save_project();
                    if document && project {
                        self.pending_action = None;
                        self.run_action(action, ctx);
                    }
                }
                Some(UnsavedChoice::Discard) => {
                    self.pending_action = None;
                    // the project stays marked: a cancelled file dialog or
                    // a deck keeps it open with its changes
                    self.document.dirty = false;
                    self.run_action(action, ctx);
                }
                Some(UnsavedChoice::Cancel) => self.pending_action = None,
                None => {}
            }
        }
        if let Some(mut path_text) = self.path_input.take() {
            let mut keep_open = true;
            let mut open = false;
            egui::Modal::new(egui::Id::unique("pathinput")).show(ctx, |ui| {
                ui.label(tr(
                    "Pfad der .dat-Datei (Fallback, falls kein Dateidialog verfügbar):",
                ));
                let response =
                    ui.add(egui::TextEdit::singleline(&mut path_text).desired_width(480.0));
                response.request_focus();
                if response.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)) {
                    open = true;
                }
                ui.horizontal(|ui| {
                    if ui.button(tr("Öffnen")).clicked() {
                        open = true;
                    }
                    if ui.button(tr("Abbrechen")).clicked() {
                        keep_open = false;
                    }
                });
            });
            if open {
                keep_open = false;
                let path = PathBuf::from(path_text.trim());
                self.request_action(PendingAction::Open(Some(path)), ctx);
            }
            if keep_open {
                self.path_input = Some(path_text);
            }
        }
    }

    /// The project the open deck was generated from; None for a deck of its
    /// own (from a file, also beside an opened project).
    pub fn project_of_deck(&self) -> Option<&views::aircraft::ProjectState> {
        self.project
            .as_ref()
            .filter(|p| p.active_deck.is_some() && self.document.path.is_none())
    }

    /// Strength evaluation of the open deck (safety factor, RF or MoS): the
    /// settings of its project, otherwise those of the loaded parameters.
    pub fn strength_params(&self) -> mulabit_core::strength::StrengthParams {
        match self.project_of_deck() {
            Some(state) => mulabit_core::project::params(&state.built.project).strength,
            None => self.run_options.params.strength.clone(),
        }
    }

    /// Parameters of the open deck: the loaded ones with
    /// [`Self::strength_params`].
    pub fn deck_params(&self) -> mulabit_core::params::Params {
        mulabit_core::params::Params {
            strength: self.strength_params(),
            ..self.run_options.params.clone()
        }
    }

    /// Loads parameters from a TOML file and recomputes.
    pub fn load_params(&mut self, path: &Path) {
        match mulabit_core::params::Params::from_file(path) {
            Ok(params) => {
                self.run_options.params = params;
                self.message = Some((
                    trf!("Parameter: {}", "Parameters: {}", path.display()),
                    false,
                ));
                self.recompute_now();
            }
            Err(e) => self.message = Some((e, true)),
        }
    }

    /// Jumps to a line in the raw text (opens the side panel unless the
    /// raw-text page is active).
    pub fn jump_to_line(&mut self, line: usize) {
        self.pending_jump_line = Some(line);
        if self.persistent.nav != Nav::RawText {
            self.view_state.show_raw_text_panel = true;
        }
    }

    /// Recomputes at the next tick without debouncing.
    pub fn recompute_now(&mut self) {
        let now = Instant::now();
        self.last_edit_at = Some(now.checked_sub(DEBOUNCE).unwrap_or(now));
    }

    /// Appends the diagnostics of the core (last computation) to the
    /// plausibility list.
    fn merge_core_diagnostics(&mut self) {
        use mulabit_core::input::dlff::Severity as CoreSeverity;
        for core_diagnostic in &self.core_diagnostics {
            let severity = match core_diagnostic.severity {
                CoreSeverity::Info => Severity::Info,
                CoreSeverity::Warning => Severity::Warning,
                CoreSeverity::Error => Severity::Error,
            };
            self.diagnostics.push(Diagnostic {
                severity,
                line: core_diagnostic.line.map(|l| l.saturating_sub(1)),
                message: trf!("Kern: {}", "Core: {}", core_diagnostic.message),
            });
        }
    }

    /// Category colour per load case (fixed index, never by rank).
    pub fn case_color(ui: &egui::Ui, index: usize) -> egui::Color32 {
        views::case_color(ui.visuals().dark_mode, index)
    }

    pub fn worst_severity(&self) -> Option<Severity> {
        self.all_diagnostics().iter().map(|d| d.severity).max()
    }

    /// The diagnostics of the deck and, with a project open, the findings
    /// of its consistency check (no raw-text line).
    pub fn all_diagnostics(&self) -> Vec<crate::plausi::Diagnostic> {
        use mulabit_core::project::checks::CheckSeverity;
        let mut all = self.diagnostics.clone();
        if let Some(project) = &self.project {
            all.extend(
                project
                    .run
                    .diagnostics
                    .iter()
                    .map(|d| crate::plausi::Diagnostic {
                        severity: match d.severity {
                            CheckSeverity::Error => Severity::Error,
                            CheckSeverity::Warning => Severity::Warning,
                            CheckSeverity::Info => Severity::Info,
                        },
                        line: None,
                        message: format!("{}: {}", d.component, d.message),
                    }),
            );
        }
        all
    }
}

impl eframe::App for MulabitApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.draw(ui);
    }

    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        eframe::set_value(storage, eframe::APP_KEY, &self.persistent);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Persisted state written by earlier versions (German variant names,
    /// short field names) still loads.
    #[test]
    fn persisted_names_are_stable() {
        let stored = "recent = [\"a.dat\"]\nunits = \"Si\"\nrecent_ref = \"b.L\"\n\n[nav]\nEingabe = \"Massen\"\n";
        let state: PersistentState = toml::from_str(stored).unwrap();
        assert_eq!(state.recent_files, vec![PathBuf::from("a.dat")]);
        assert_eq!(state.units, UnitSystem::Si);
        assert_eq!(state.nav, Nav::InputGroup(Group::Masses));
        assert_eq!(state.recent_reference, Some(PathBuf::from("b.L")));
        let written = toml::to_string(&PersistentState {
            nav: Nav::SectionLoads,
            ..state
        })
        .unwrap();
        assert!(written.contains("nav = \"Schnittlasten\""), "{written}");
        assert!(written.contains("recent = ") && written.contains("recent_ref = "));
    }
}
