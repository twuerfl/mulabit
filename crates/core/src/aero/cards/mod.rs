//! cards -- MULABIT 3.12.1992: card dispatcher (DLFF reader ->
//! match), card handlers and the load-case run.
//!
//! Multhopp solver: [`crate::aero::cores`]; load cases via [`crate::aero::wing_loads`]
//! (torsion, scaling, tail correction as in the original). The run state lives
//! in [`Session`]. Output is written byte-wise because the load-case title
//! from the card (CP437/Latin-1) passes through unchanged.
//!
//! Submodules:
//! * [`run`] -- run entry points ([`run_bytes`], [`run_file`], ...),
//! * [`results`] -- result types ([`Results`], [`LoadCaseRecord`], ...),
//! * [`listing`] -- load-case summary rows and the input echo,
//! * `wing_cards` -- UMR/UMRA, ALS/ALA, MLTH, ABW, BALL, ENDE,
//! * `load_case_cards` -- LADA, LAST, LSTB and the load-case calculation,
//! * `envelope_cards` -- LFS, LAKO,
//! * `section_cards` -- SCHA, STRT, BIEG, RULA, RUMP.

mod envelope_cards;
pub mod listing;
mod load_case_cards;
pub mod results;
pub mod run;
mod section_cards;
mod wing_cards;

pub use listing::{input_echo, summary_header, summary_row, ECHO_HEADER, SUMMARY_COLUMN_HEAD};
pub(crate) use load_case_cards::{
    LADA_OPTION_COL, LADA_SET3_WORDS, PKTL_MAX_WORDS, PKTL_MIN_WORDS,
};
pub use results::{
    Distribution, DistributionSummary, LastCardInput, LfsEnvelope, LoadCaseRecord, LoadCaseResult,
    MlthSummary, Results,
};
pub use run::{
    run_bytes, run_collect, run_collect_bytes, run_collect_diag, run_data, run_file,
    run_mlth_summaries, ListingRun, RunOptions,
};
pub use wing_cards::interpolate_polygon;
pub(crate) use wing_cards::{BALL_SET_WORDS, ENDE_OPTION_COL, MLTH_SWEEP_COL};

use crate::aero::cores::Wing;
use crate::aero::lfs;
use crate::aero::regulation::{self, Regulation};
use crate::aero::wing_loads::{self, Polyline, TailData};
use crate::consts::MULTHOPP_M;
use crate::input::dlff::{DiagKind, Diagnostic, DlffReader, Severity};
use crate::params::Params;
use crate::section::cards::SectionReader;
use crate::section::station_input::{Planform, SectionLoads};
use crate::section::SectionStation;
use std::io::{self, Write};

/// Maximum number of output stations per LADA card [-]: array limit of the
/// original (DEFECTS F3, open: dynamic arrays). Excess stations are
/// ignored; raising it only allows longer LADA cards.
pub const MAX_STATIONS: usize = 80;
/// Maximum number of alpha distributions (base distribution + ALS/ALA) [-]:
/// chosen by the port above [`ORIGINAL_MAX_DISTRIBUTIONS`] (DEFECTS F3);
/// further ALS/ALA cards are discarded with a diagnostic. Raising it only
/// costs memory (one 31-point gamma vector per distribution).
pub const MAX_DISTRIBUTIONS: usize = 20;
/// Limit of the original program per planform (base distribution + 14
/// ALS/ALA) [-]: the 16th distribution stops the original with
/// `BEREICHSUEBERSCHREITUNG` (DEFECTS F3). The port continues up
/// to [`MAX_DISTRIBUTIONS`]; this value only decides from which
/// distribution on the compatibility warning is issued.
pub const ORIGINAL_MAX_DISTRIBUTIONS: usize = 15;
/// Maximum number of polygon points (y, alpha) per ALS/ALA distribution
/// [-]: array limit of the original (DEFECTS F3). Excess points are
/// ignored; raising it only allows finer alpha polygons.
pub const MAX_POLYGON_POINTS: usize = 15;
/// Length of the load-case title buffer [characters]: LAST columns 1-30
/// + 5 blanks, as printed by the original; changing it changes the listing
/// layout of the load-case header.
const TITLE_BUFFER_LEN: usize = 35;
/// Length of the text line read after a LAKO card [characters]: card
/// columns 1-80 of the original reader; text beyond it is not printed.
const LAKO_TEXT_LEN: usize = 80;

/// Card kinds of the dispatcher (the original's card name table, in its
/// order).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CardKind {
    Umr,
    Als,
    Ala,
    Mlth,
    Ende,
    Prof,
    Schi,
    Scha,
    Steg,
    Eint,
    Strt,
    Lada,
    Last,
    Umra,
    Livt,
    Ball,
    Lfs,
    Lako,
    Rump,
    Abw,
    Lstb,
    /// `C` comment line
    Comment,
    Rula,
    Bieg,
    /// `LEER` empty card
    Empty,
    /// `PKTL` point load of the next LAST card (extension of the card
    /// format, not in the original program)
    Pktl,
    /// `RUPL` point load of the next RULA card (extension of the card
    /// format, not in the original program)
    Rupl,
}

/// Card name table of the original (blank padded names, table order),
/// followed by the cards of the port's extension of the format (PKTL,
/// RUPL).
const CARD_NAMES: [(&[u8; 4], CardKind); 27] = [
    (b"UMR ", CardKind::Umr),
    (b"ALS ", CardKind::Als),
    (b"ALA ", CardKind::Ala),
    (b"MLTH", CardKind::Mlth),
    (b"ENDE", CardKind::Ende),
    (b"PROF", CardKind::Prof),
    (b"SCHI", CardKind::Schi),
    (b"SCHA", CardKind::Scha),
    (b"STEG", CardKind::Steg),
    (b"EINT", CardKind::Eint),
    (b"STRT", CardKind::Strt),
    (b"LADA", CardKind::Lada),
    (b"LAST", CardKind::Last),
    (b"UMRA", CardKind::Umra),
    (b"LIVT", CardKind::Livt),
    (b"BALL", CardKind::Ball),
    (b"LFS ", CardKind::Lfs),
    (b"LAKO", CardKind::Lako),
    (b"RUMP", CardKind::Rump),
    (b"ABW ", CardKind::Abw),
    (b"LSTB", CardKind::Lstb),
    (b"C   ", CardKind::Comment),
    (b"RULA", CardKind::Rula),
    (b"BIEG", CardKind::Bieg),
    (b"LEER", CardKind::Empty),
    (b"PKTL", CardKind::Pktl),
    (b"RUPL", CardKind::Rupl),
];

/// Card kind of a name, `None` for unknown names. Leading blanks of the
/// name are ignored (left-adjusted, blank-padded comparison).
pub fn card_kind(name: &[u8; 4]) -> Option<CardKind> {
    let lead = name.iter().take_while(|&&c| c == b' ').count();
    let mut adjusted = [b' '; 4];
    adjusted[..4 - lead].copy_from_slice(&name[lead..]);
    card_kind_exact(&adjusted)
}

/// Like [`card_kind`], but an exact 4-character comparison as in the
/// original (columns 1-4 compared without left adjustment).
pub fn card_kind_exact(name: &[u8; 4]) -> Option<CardKind> {
    CARD_NAMES
        .iter()
        .find(|(card, _)| *card == name)
        .map(|&(_, kind)| kind)
}

/// Start column (1-based) of the first DLFF set of a card as the handlers
/// read it (UMR 21, LAST 31, LADA/MLTH/BALL/LFS/LAKO/ABW/LSTB/BIEG/PKTL/
/// RUPL 6, ALS/ALA 5).
pub fn first_data_column(name: &str) -> usize {
    match name {
        "UMR" | "UMRA" => 21,
        "LAST" => 31,
        "LADA" | "MLTH" | "BALL" | "LFS" | "LAKO" | "ABW" | "LSTB" | "BIEG" | "PKTL" | "RUPL" => 6,
        _ => 5,
    }
}

/// Additional run state: raw card sets and the LFS/LAKO/LSTB state.
#[derive(Clone, Debug, Default)]
struct CardState {
    /// UMR set 3 raw (profile pitching moment words, 1/2 cm)
    profile_cm_words: Vec<f64>,
    /// extra word -dcm/dalpha per distribution (0 = none)
    flap_coefficient: [f64; MAX_DISTRIBUTIONS],
    /// ALS/ALA set raw (all words incl. the extra word) per distribution,
    /// for the jump correction SPRUK
    alpha_card_words: [Vec<f64>; MAX_DISTRIBUTIONS],
    /// BALL set 1: ballast mass per length (y [m], kg/m)
    ballast_kg_per_m: Polyline,
    /// BALL set 2: ballast x position (y [m], x [m]) and its word count
    ballast_x_m: Polyline,
    ballast_x_word_count: usize,
    /// LADA set 2 raw (centre-of-gravity line, before the loader)
    cg_line_raw: Polyline,
    /// LADA set 3 (tail data)
    tail_data: TailData,
    /// x_NP [m] from the neutral-point case
    neutral_point_x_m: f64,
    /// x_NP was determined in this run
    neutral_point_known: bool,
    /// reference chord T(ERS) = SUM h (c_prev^2 + c^2) / S [m] from the
    /// neutral-point case
    ref_chord_m: f64,
    /// LSTB: tail data (Delta alpha_H also from LADA word 7)
    lstb_data: super::lstb::LstbData,
    /// LSTB: stored load cases with N = 1
    lstb_cases: Vec<super::lstb::LstbCase>,
    /// LADA `*S`: print load cases as rows of the load-case summary (`*SN`
    /// switches off)
    summary_mode: bool,
    /// summary header still to be printed
    summary_header_pending: bool,
    /// ABW sets 1/2: (y, value) pairs
    abw_sets: [Polyline; 2],
    /// ABW sets 1/2: word counts (0 = set inactive)
    abw_word_counts: [usize; 2],
    /// LFS/LAKO load-factor tables (T2, T, flap CA_max)
    load_factor_tables: lfs::LoadFactorTables,
    /// LAKO list of load-case codes (truncated to integers, IFIX)
    lako_list: Vec<i64>,
    /// envelope values carried over between LFS cards
    envelope_carry_over: lfs::EnvelopeCarryOver,
    /// active airworthiness regulation (initially from the configuration;
    /// LAKO end mark 998/997 selects LFSM/FAR)
    regulation: Option<&'static Regulation>,
    /// load-factor tables come from a LAKO card with end mark 999
    custom_tables: bool,
    /// load-case title buffer (LAST: columns 1-30 + 5 blanks)
    title_buffer: Vec<u8>,
    /// text line read after LAKO (80 characters)
    lako_text_line: Vec<u8>,
    /// LFS set 2 (truncated to integers); stored, use unknown
    lfs_set2_words: Vec<i64>,
    /// shared DLFF buffer X(1..300) of LADA/LAST/LFS/LAKO; words not read
    /// keep their previous value
    dlff_buffer: Vec<f64>,
    /// PKTL point loads waiting for the next LAST card
    pending_point_loads: Vec<wing_loads::PointLoad>,
}

/// Run state of one deck: wing, stations, distributions, card state.
pub struct Session<W: Write> {
    reader: DlffReader,
    /// geometry + Multhopp state
    pub wing: Wing,
    /// output stations y [m]
    stations_m: [f64; MAX_STATIONS],
    /// stations beyond [`MAX_STATIONS`] in the current LADA (reported once)
    stations_dropped: usize,
    station_count: usize,
    /// non-lifting mass G_ntr [kg] (LADA)
    non_lifting_mass_kg: f64,
    /// total mass G_ges [kg] (LADA)
    total_mass_kg: f64,
    /// UMR read?
    has_planform: bool,
    /// Card name and 1-based line of the last UMR/UMRA if it was a
    /// title-only card (column 21 blank: no geometry, distributions not
    /// reset); None after a UMR/UMRA with geometry. Diagnostics only.
    title_only_planform_card: Option<(&'static str, usize)>,
    /// Multhopp computed?
    has_multhopp: bool,
    /// load-case title (card columns 5-30)
    case_title: Vec<u8>,
    /// number of distributions (>= 1); distribution 1 = base distribution alpha = 1
    distribution_count: usize,
    /// +1 = symmetric (ALS), -1 = antisymmetric (ALA)   [index = distribution - 1]
    distribution_symmetry: [i32; MAX_DISTRIBUTIONS],
    /// polygon points per distribution
    polygon_point_count: [usize; MAX_DISTRIBUTIONS],
    /// polygon: y values [m]
    polygon_y_m: [[f64; MAX_POLYGON_POINTS]; MAX_DISTRIBUTIONS],
    /// polygon: alpha values [deg]
    polygon_alpha_deg: [[f64; MAX_POLYGON_POINTS]; MAX_DISTRIBUTIONS],
    /// gamma per distribution (after MLTH)
    gamma: [[f64; MULTHOPP_M]; MAX_DISTRIBUTIONS],
    /// wing area S [m^2] (from UMR)
    wing_area_m2: f64,
    /// aspect ratio LAMBDA = B^2/S
    aspect_ratio: f64,
    /// load-case counter (+1 per load case; UMR negates it [U]). > 0 ->
    /// LADA no longer generates stations.
    load_case_counter: i64,
    state: CardState,
    /// collected load cases (for tests/library use)
    pub load_cases: Vec<LoadCaseRecord>,
    /// test hook: prescribe N1 for a load-case number (1-based, counted as
    /// in the listing) instead of computing it from the tail correction.
    pub n1_override: Vec<(usize, f64)>,
    /// per MLTH card: (CA, gamma) of all distributions (for tests)
    pub mlth_summaries: Vec<MlthSummary>,
    /// per MLTH card: all distributions with station data
    pub distribution_log: Vec<Vec<Distribution>>,
    /// wing title (UMR/UMRA columns 5-20)
    pub wing_title: Vec<u8>,
    /// per LFS card (line, envelope)
    pub envelopes: Vec<LfsEnvelope>,
    /// after a card that is not implemented: do not report unknown
    /// follow-up lines as `WRONG LINE` (they usually belong to that card)
    suppress_unknown_lines: bool,
    /// end of program after an error (original card semantics only)
    stop: bool,
    /// ENDE option `*P` (default 1): echo the input at the end
    echo_input: bool,
    /// 1-based line of the card last read by the dispatcher
    card_line: usize,
    /// model/numerics parameters
    pub params: Params,
    /// cross-section card reader (SCHI/SCHA/STEG/EINT/LIVT/PROF/STRT tables)
    section_reader: SectionReader,
    /// loads for the cross section (envelope, load cases)
    pub section_loads: SectionLoads,
    /// computed cross-section stations (STRT; RUMP: flag 1 and 2 per card)
    pub sections: Vec<SectionStation>,
    /// fuselage loads of the RULA cards (own state, DEFECTS F15)
    pub fuselage: crate::section::fuselage::Fuselage,
    /// RULA cards of the current fuselage run (cleared by the first RULA card)
    pub rula_cards: Vec<crate::section::fuselage::RulaCard>,
    /// computed RUMP cards
    pub rump_results: Vec<crate::section::fuselage::RumpResult>,
    /// storage per LADA station for the summary and BIEG
    pub station_store: crate::section::summary::StationStore,
    /// summaries (STRT with negative last value)
    pub summaries: Vec<crate::section::summary::Summary>,
    /// design load cases of all stations; cleared by UMR
    pub design_load_cases: Vec<crate::section::deflection::DesignEntry>,
    /// BIEG cards
    pub deflections: Vec<crate::section::deflection::Deflection>,
    /// LSTB cards
    pub lstb_results: Vec<super::lstb::LstbResult>,
    /// RULA read, no STRT card yet: BIEG not admitted
    fuselage_mode: bool,
    out: W,
}

impl<W: Write> Session<W> {
    pub fn new(reader: DlffReader, out: W) -> Self {
        Self::with_params(reader, out, Params::default())
    }

    /// Like [`new`](Self::new), with parameters.
    pub fn with_params(reader: DlffReader, out: W, params: Params) -> Self {
        Session {
            reader,
            wing: Wing {
                neutral_point_chord_frac: params.model.neutral_point_chord_fraction,
                ..Wing::default()
            },
            stations_m: [0.0; MAX_STATIONS],
            stations_dropped: 0,
            station_count: 0,
            non_lifting_mass_kg: 0.0,
            total_mass_kg: 0.0,
            has_planform: false,
            title_only_planform_card: None,
            has_multhopp: false,
            case_title: b" ".repeat(30),
            distribution_count: 1,
            distribution_symmetry: [1; MAX_DISTRIBUTIONS],
            polygon_point_count: [0; MAX_DISTRIBUTIONS],
            polygon_y_m: [[0.0; MAX_POLYGON_POINTS]; MAX_DISTRIBUTIONS],
            polygon_alpha_deg: [[0.0; MAX_POLYGON_POINTS]; MAX_DISTRIBUTIONS],
            gamma: [[0.0; MULTHOPP_M]; MAX_DISTRIBUTIONS],
            wing_area_m2: 0.0,
            aspect_ratio: 0.0,
            load_case_counter: 0,
            state: CardState::default(),
            load_cases: Vec::new(),
            n1_override: Vec::new(),
            mlth_summaries: Vec::new(),
            distribution_log: Vec::new(),
            wing_title: Vec::new(),
            envelopes: Vec::new(),
            suppress_unknown_lines: false,
            stop: false,
            echo_input: true,
            card_line: 0,
            section_reader: SectionReader::new(&params),
            section_loads: SectionLoads::default(),
            sections: Vec::new(),
            fuselage: Default::default(),
            rula_cards: Vec::new(),
            rump_results: Vec::new(),
            station_store: Default::default(),
            summaries: Vec::new(),
            design_load_cases: Vec::new(),
            deflections: Vec::new(),
            lstb_results: Vec::new(),
            fuselage_mode: false,
            params,
            out,
        }
        .init_card_state()
    }

    fn init_card_state(mut self) -> Self {
        let regulation = self.params.regulation.initial();
        self.state.regulation = Some(regulation);
        self.state.load_factor_tables = lfs::default_tables(regulation);
        self.state.title_buffer = vec![b' '; TITLE_BUFFER_LEN];
        self.state.lako_text_line = vec![b' '; LAKO_TEXT_LEN];
        self.state.dlff_buffer = vec![0.0; crate::input::dlff::MAX_WORDS_PER_SET];
        self
    }

    /// diagnostics collected so far (reader + handlers)
    pub fn diagnostics(&self) -> &[Diagnostic] {
        &self.reader.diagnostics
    }

    fn diag(&mut self, severity: Severity, kind: DiagKind, message: String) {
        self.reader.add_diagnostic(severity, kind, message);
    }

    /// Error exit of a card handler for the current line. If the line
    /// starts with `C`, the original prints it as a comment (e.g. a comment
    /// line read with `F`) and continues; otherwise it prints `WRONG LINE`
    /// and ends the program.
    fn card_error(&mut self, card: &str) {
        if self.reader.line[0] == b'C' {
            self.wrong_line(&format!("{card}-Fehler"));
        } else {
            // DEFECTS F2: in the original a card error ends the whole
            // run. Fixed: discard the card, continue the run.
            let message = format!(
                "{card}-Fehler: Karte verworfen, Lauf wird fortgesetzt (Original: Programmende): {}",
                self.reader.line_text()
            );
            self.diag(Severity::Error, DiagKind::CardRejected, message);
            self.suppress_unknown_lines = true; // do not report the card's follow-up lines
        }
    }

    /// `WRONG LINE` path for the current line: a line starting with `C` is
    /// printed as a comment by the original, any other as `WRONG LINE`.
    fn wrong_line(&mut self, why: &str) {
        let text = self.reader.line_text();
        if self.reader.line[0] == b'C' {
            let message = format!("{why}; Zeile beginnt mit 'C' -> als Kommentar gedruckt: {text}");
            self.diag(Severity::Warning, DiagKind::CardRejected, message);
        } else {
            let message = format!("{why} -> WRONG LINE: {text}");
            self.diag(Severity::Error, DiagKind::CardRejected, message);
        }
    }

    /// Card loop (select case in `run`).
    ///
    /// Original card semantics: exact name comparison, unknown names -> diagnostic
    /// `WRONG LINE`, UMRA/ABW/LFS/LAKO as in the original.
    pub fn dispatch(&mut self) -> io::Result<()> {
        while let Some(name) = self.reader.next_card() {
            self.card_line = self.reader.line_number;
            let Some(kind) = card_kind_exact(&name) else {
                if !self.suppress_unknown_lines {
                    let message = format!(
                        "unbekannte Karte -> WRONG LINE: {}",
                        self.reader.line_text()
                    );
                    self.diag(Severity::Warning, DiagKind::WrongLine, message);
                }
                continue;
            };
            if matches!(kind, CardKind::Comment | CardKind::Empty) {
                continue;
            }
            self.suppress_unknown_lines = false;
            if matches!(
                kind,
                CardKind::Umr | CardKind::Umra | CardKind::Lada | CardKind::Lfs | CardKind::Ende
            ) {
                self.discard_pending_point_loads(kind);
            }
            if matches!(
                kind,
                CardKind::Umr | CardKind::Umra | CardKind::Strt | CardKind::Rump | CardKind::Ende
            ) {
                self.discard_pending_fuselage_point_loads(kind);
            }
            match kind {
                CardKind::Umr => self.handle_umr(false)?, // [R] wing planform
                CardKind::Umra => self.handle_umr(true)?, // [R] planform change
                CardKind::Als => self.handle_als_ala(1),  // [R] ALS symmetric alpha
                CardKind::Ala => self.handle_als_ala(-1), // [R] ALA antisymmetric alpha
                CardKind::Mlth => self.handle_mlth(),     // [V] Multhopp
                CardKind::Ende => {
                    self.handle_ende()?;
                    break;
                }
                CardKind::Lada => self.handle_lada()?, // [R] load-case data
                CardKind::Ball => self.handle_ball(),  // [R] ballast
                CardKind::Last => self.handle_last()?, // [R] load case
                CardKind::Lfs => self.handle_lfs()?,
                CardKind::Lako => self.handle_lako(),
                CardKind::Abw => self.handle_abw(),
                CardKind::Prof => self
                    .section_reader
                    .card_prof(&mut self.reader, &self.params),
                CardKind::Schi => self
                    .section_reader
                    .card_schi(&mut self.reader, &self.params),
                CardKind::Scha => self.handle_scha()?,
                CardKind::Steg => self.section_reader.card_steg(&mut self.reader),
                CardKind::Eint => self.section_reader.card_eint(&mut self.reader),
                CardKind::Strt => self.handle_strt()?,
                CardKind::Livt => self.section_reader.card_livt(&mut self.reader),
                CardKind::Rula => self.handle_rula()?,
                CardKind::Bieg => self.handle_bieg()?,
                CardKind::Rump => self.handle_rump()?,
                CardKind::Lstb => self.handle_lstb()?,
                CardKind::Pktl => self.handle_pktl(),
                CardKind::Rupl => self.fuselage.card_rupl(&mut self.reader),
                CardKind::Comment | CardKind::Empty => {}
            }
            if self.stop {
                break;
            }
        }
        Ok(())
    }

    /// Geometry for the drawing views (None without UMR geometry).
    pub fn geometry(&self) -> Option<crate::input::geometry::Geometry> {
        if !self.has_planform {
            return None;
        }
        let ballast_summary = wing_loads::ballast_mass_and_cg(
            &self.state.ballast_kg_per_m,
            &self.state.ballast_x_m,
            self.state.ballast_x_word_count,
        );
        let (ballast_kg, ballast_cg_x_m) = (ballast_summary.mass_kg, ballast_summary.cg_x_m);
        Some(crate::input::geometry::Geometry {
            title: String::from_utf8_lossy(&self.wing_title).trim().to_owned(),
            half_span_m: self.wing.half_span_m,
            area_m2: self.wing_area_m2,
            aspect_ratio: self.aspect_ratio,
            planform: self.wing.planform.clone(),
            shear_center_line: wing_loads::prepare_cg_line(
                &self.state.cg_line_raw,
                self.wing.half_span_m,
                self.params.num.shear_center_y_min_m,
            ),
            neutral_point_x_m: self
                .state
                .neutral_point_known
                .then_some(self.state.neutral_point_x_m),
            stations_m: self.stations_m[..self.station_count].to_vec(),
            ballast_mass_per_length: self.state.ballast_kg_per_m.clone(),
            ballast_x: self.state.ballast_x_m.clone(),
            ballast_mass_kg: ballast_kg,
            ballast_cg_x_m,
        })
    }

    /// Planform, shared by the aerodynamic and the cross-section part.
    pub fn planform(&self) -> Planform {
        self.wing.planform.clone()
    }

    /// DLFF read (original semantics) into the shared buffer ([`CardState::dlff_buffer`],
    /// 300 words; words not read keep their previous value). Returns the
    /// word count as in the original (negative after a DLFF error).
    fn read_set_into_buffer(&mut self, col: usize) -> i64 {
        let mut buffer = std::mem::take(&mut self.state.dlff_buffer);
        let word_count =
            self.reader
                .read_set_signed(col, &mut buffer, crate::input::dlff::MAX_WORDS_PER_SET);
        self.state.dlff_buffer = buffer;
        word_count
    }

    /// active airworthiness regulation of the LFS envelope
    fn regulation(&self) -> &'static Regulation {
        self.state.regulation.unwrap_or(&regulation::LFS)
    }

    fn add_station(&mut self, y: f64) {
        if self.station_count < MAX_STATIONS {
            self.stations_m[self.station_count] = y;
            self.station_count += 1;
        } else {
            // the original stops with an error; never drop stations silently
            if self.stations_dropped == 0 {
                let message = format!(
                    "LADA: mehr als {MAX_STATIONS} Stationen, Stationen ab y = {y:.4} m verworfen"
                );
                self.diag(Severity::Error, DiagKind::Message, message);
            }
            self.stations_dropped += 1;
        }
    }
}
