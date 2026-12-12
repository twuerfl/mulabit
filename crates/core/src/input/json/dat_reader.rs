//! `.dat` card deck -> steps.
//!
//! The reader walks the deck like the card dispatcher: blank lines and
//! lines with `C` in column 1 are skipped (they become the `comment` of the
//! next step), every other line starts a card. Each card is read with the
//! real DLFF reader in exactly the order of sets and columns of its handler
//! (`aero::cards`, `section::cards`, `section::fuselage`), so the lines a
//! card consumes (continuation lines after `F`, the LAKO text line, the
//! PROF point lines) are the same as in a run. Cards whose content cannot
//! be represented exactly (DLFF errors, values the handler takes from an
//! earlier card, cards the program rejects, unknown cards) become `raw`
//! steps with their verbatim lines.
//!
//! A small state mirrors the run state that decides how a handler reads:
//! ALS after ALA is rejected, the first LADA after a planform reads its
//! sets differently from the later ones, the first RULA after a planform or
//! STRT reads the fuselage geometry, BIEG after RULA is rejected.

use super::model::*;
use crate::aero::cards::{
    card_kind_exact, first_data_column, CardKind, BALL_SET_WORDS, ENDE_OPTION_COL, LADA_OPTION_COL,
    LADA_SET3_WORDS, MAX_POLYGON_POINTS, MLTH_SWEEP_COL, PKTL_MAX_WORDS, PKTL_MIN_WORDS,
};
use crate::aero::cores::MAX_TABLE_POINTS;
use crate::aero::lfs::MAX_LAKO_ENTRIES;
use crate::input::dlff::{DlffReader, CARD_COLUMNS, LINE_BUFFER_LEN, MAX_WORDS_PER_SET};
use crate::section::cards::{
    read_fortran_fixed, scan_option_at, DATA_COL, PROF2_DECIMALS, PROF2_FIELD_WIDTH,
    PROF3_ANGLE_DECIMALS, PROF3_FIELD_WIDTH, PROF3_XY_DECIMALS, PROF_FIRST_COL, PROF_FMT3_TAG,
    PROF_FMT3_TAG_COLS, PROF_NUMBER_COLS, PROF_POINTS_PER_LINE, SCHI_COL, SCHI_RESTART_INDEX,
};
use crate::section::fuselage::{RULA_COL, RULA_TITLE_COLS, RUMP_COL, RUPL_COL, RUPL_WORDS};
use crate::section::tables::{MAX_EINT_SECTIONS, MAX_LAMINATES, MAX_PROFILE_POINTS, MAX_WEBS};

/// Lines handed to the DLFF reader per card. A card never consumes more
/// (the longest card, PROF, has at most one line per profile point).
const CARD_WINDOW_LINES: usize = 2 * MAX_PROFILE_POINTS + 8;

/// Byte range of the UMR/UMRA title (columns 5-20).
pub(super) fn planform_title_cols() -> std::ops::Range<usize> {
    4..first_data_column("UMR") - 1
}

/// Byte range of the LAST title (columns 5-30).
pub(super) fn load_case_title_cols() -> std::ops::Range<usize> {
    4..first_data_column("LAST") - 1
}

/// Byte range of the SCHI name (columns 6-40).
pub(super) fn material_name_cols() -> std::ops::Range<usize> {
    SCHI_RESTART_INDEX + 1..SCHI_COL - 1
}

/// Run state that decides how a card is read (see the module docs).
#[derive(Clone, Debug)]
pub(super) struct ParseState {
    /// an antisymmetric distribution exists since the last planform
    antisymmetric_seen: bool,
    /// a load case was computed since the last planform (LADA reads its
    /// sets like a later mass case)
    load_case_computed: bool,
    /// MLTH was read (LFS computes load cases)
    has_multhopp: bool,
    /// a LAKO list exists (LFS computes load cases)
    has_collective: bool,
    /// the fuselage geometry was read (later RULA cards read set 1 only)
    fuselage_started: bool,
    /// a RULA card was read since the last STRT (BIEG is rejected)
    fuselage_mode: bool,
    /// closing tolerance of the PROF contour [% of chord]
    profile_close_eps_percent: f64,
}

impl ParseState {
    pub(super) fn new() -> Self {
        ParseState {
            antisymmetric_seen: false,
            load_case_computed: false,
            has_multhopp: false,
            has_collective: false,
            fuselage_started: false,
            fuselage_mode: false,
            profile_close_eps_percent: crate::params::Params::default()
                .num
                .profile_close_eps_percent,
        }
    }
}

/// Text of the deck: decoded strings <-> card bytes.
#[derive(Clone, Copy, Debug)]
pub(super) struct Codec(pub Encoding);

impl Codec {
    pub(super) fn decode(self, bytes: &[u8]) -> String {
        match self.0 {
            Encoding::Cp850 => crate::encoding::decode_cp850(bytes),
            Encoding::Utf8 => String::from_utf8_lossy(bytes).into_owned(),
        }
    }

    /// Bytes of a text; `Err` with the first character the encoding cannot
    /// represent.
    pub(super) fn encode(self, text: &str) -> Result<Vec<u8>, char> {
        match self.0 {
            Encoding::Utf8 => Ok(text.as_bytes().to_vec()),
            Encoding::Cp850 => {
                let bytes = crate::encoding::encode_cp850_lossy(text);
                // lossy encoding maps unknown characters to '?'
                for (character, &byte) in text.chars().zip(&bytes) {
                    if byte == b'?' && character != '?' {
                        return Err(character);
                    }
                }
                Ok(bytes)
            }
        }
    }

    /// Decoded text of a byte range, trailing blanks removed.
    fn field(self, line: &[u8], range: std::ops::Range<usize>) -> String {
        let end = range.end.min(line.len());
        let start = range.start.min(end);
        let bytes = &line[start..end];
        let len = bytes.iter().rposition(|&c| c != b' ').map_or(0, |i| i + 1);
        self.decode(&bytes[..len])
    }
}

/// Result of reading one card.
pub(super) struct CardRead {
    /// typed step, or the reason why the card stays verbatim
    pub step: Result<Step, String>,
    /// number of physical lines the card consumes (>= 1)
    pub consumed: usize,
}

/// Steps of a line range.
pub(super) struct ParsedLines {
    pub steps: Vec<Step>,
    /// lines after the last step (after ENDE, or comments at the end)
    pub trailing: Vec<Vec<u8>>,
}

/// Is a line skipped by the dispatcher as blank (only blanks in the line
/// buffer)?
fn is_blank(line: &[u8]) -> bool {
    line.iter().take(LINE_BUFFER_LEN).all(|&c| c == b' ')
}

/// Is a line skipped by the dispatcher (blank or comment)?
pub(super) fn is_skipped(line: &[u8]) -> bool {
    is_blank(line) || line.first() == Some(&b'C')
}

/// Read the steps of `lines` with the dispatcher rules, starting in `state`.
pub(super) fn parse_lines(lines: &[Vec<u8>], state: &mut ParseState, codec: Codec) -> ParsedLines {
    let mut steps: Vec<Step> = Vec::new();
    let mut pending: Vec<Vec<u8>> = Vec::new();
    let mut i = 0;
    while i < lines.len() {
        if is_skipped(&lines[i]) {
            pending.push(lines[i].clone());
            i += 1;
            continue;
        }
        let read = read_card(lines, i, state, codec);
        let card_lines = &lines[i..i + read.consumed];
        let comment: Vec<String> = pending.drain(..).map(|l| codec.decode(&l)).collect();
        let is_end = matches!(read.step, Ok(Step::End(_)));
        match read.step {
            Ok(mut step) => {
                *step.comment_mut() = comment;
                steps.push(step);
            }
            Err(reason) => {
                let text: Vec<String> = card_lines.iter().map(|l| codec.decode(l)).collect();
                // consecutive verbatim cards without comments in between
                // form one raw step
                if let (true, Some(Step::Raw(previous))) = (comment.is_empty(), steps.last_mut()) {
                    previous.lines.extend(text);
                } else {
                    steps.push(Step::Raw(Raw {
                        comment,
                        reason: Some(reason),
                        lines: text,
                        dat_lines: None,
                    }));
                }
            }
        }
        i += read.consumed;
        if is_end {
            break;
        }
    }
    pending.extend(lines[i..].iter().cloned());
    ParsedLines {
        steps,
        trailing: pending,
    }
}

/// Read the card starting at `lines[start]` (not blank, no comment).
pub(super) fn read_card(
    lines: &[Vec<u8>],
    start: usize,
    state: &mut ParseState,
    codec: Codec,
) -> CardRead {
    let end = (start + CARD_WINDOW_LINES).min(lines.len());
    let mut data = Vec::new();
    for line in &lines[start..end] {
        data.extend_from_slice(line);
        data.push(b'\n');
    }
    let mut reader = DlffReader::from_bytes(data);
    let Some(name) = reader.next_card() else {
        return CardRead {
            step: Err("empty line".into()),
            consumed: 1,
        };
    };
    let card = CardReader {
        reader: &mut reader,
        state,
        codec,
    };
    let step = card.read(card_kind_exact(&name), &name);
    CardRead {
        step,
        consumed: reader.line_number.max(1),
    }
}

/// Reader of one card.
struct CardReader<'a> {
    reader: &'a mut DlffReader,
    state: &'a mut ParseState,
    codec: Codec,
}

type ReadResult = Result<Step, String>;

/// Integer value of a word that the program uses as an integer (`None` if
/// it has a fraction).
fn integral(word: f64) -> Option<i64> {
    (word.is_finite() && word.fract() == 0.0 && word.abs() < 9.0e15).then_some(word as i64)
}

fn integral_or(word: f64, what: &str) -> Result<i64, String> {
    integral(word).ok_or_else(|| format!("{what} {word} is not an integer"))
}

/// Pairs of words and an odd trailing word.
fn pairs(words: &[f64]) -> (Vec<(f64, f64)>, Option<f64>) {
    let pairs = words.chunks_exact(2).map(|p| (p[0], p[1])).collect();
    let odd = (words.len() % 2 == 1).then(|| words[words.len() - 1]);
    (pairs, odd)
}

fn span_values(words: &[f64]) -> Vec<SpanValue> {
    pairs(words)
        .0
        .into_iter()
        .map(|(y_m, value)| SpanValue { y_m, value })
        .collect()
}

fn position_points(words: &[f64]) -> Vec<PositionPoint> {
    pairs(words)
        .0
        .into_iter()
        .map(|(y_m, x_m)| PositionPoint { y_m, x_m })
        .collect()
}

impl CardReader<'_> {
    /// One DLFF set (`column` 0 = continue at the cursor); DLFF errors are
    /// not represented.
    fn set(&mut self, column: usize) -> Result<Vec<f64>, String> {
        let mut words = vec![0.0f64; MAX_WORDS_PER_SET];
        let count = self
            .reader
            .read_set_signed(column, &mut words, MAX_WORDS_PER_SET);
        if count < 0 {
            return Err("invalid character in the data (DLFF error)".into());
        }
        words.truncate(count as usize);
        Ok(words)
    }

    /// Like [`set`](Self::set) with the capacity of the handler's buffer.
    fn set_max(&mut self, column: usize, capacity: usize) -> Result<Vec<f64>, String> {
        let words = self.set(column)?;
        if words.len() > capacity {
            return Err(format!(
                "{} words in a set, the program stores at most {capacity}",
                words.len()
            ));
        }
        Ok(words)
    }

    /// The card line (columns 1-80) as read by the dispatcher.
    fn card_line(&self) -> Vec<u8> {
        self.reader.line[..CARD_COLUMNS].to_vec()
    }

    fn read(self, kind: Option<CardKind>, name: &[u8; 4]) -> ReadResult {
        match kind {
            Some(CardKind::Umr) => self.planform(false),
            Some(CardKind::Umra) => self.planform(true),
            Some(CardKind::Als) => self.alpha_distribution(Symmetry::Symmetric),
            Some(CardKind::Ala) => self.alpha_distribution(Symmetry::Antisymmetric),
            Some(CardKind::Mlth) => self.multhopp(),
            Some(CardKind::Abw) => self.alpha_deviation(),
            Some(CardKind::Lada) => self.mass_case(),
            Some(CardKind::Ball) => self.ballast(),
            Some(CardKind::Last) => self.load_case(),
            Some(CardKind::Pktl) => self.point_load(),
            Some(CardKind::Lako) => self.load_case_collective(),
            Some(CardKind::Lfs) => self.regulation_envelope(),
            Some(CardKind::Lstb) => self.longitudinal_stability(),
            Some(CardKind::Prof) => self.profile(),
            Some(CardKind::Schi) => self.material(),
            Some(CardKind::Livt) => self.linear_distributions(),
            Some(CardKind::Scha) => self.shell(),
            Some(CardKind::Steg) => self.webs(),
            Some(CardKind::Eint) => self.partition(),
            Some(CardKind::Strt) => self.wing_sections(),
            Some(CardKind::Bieg) => self.deflection(),
            Some(CardKind::Rula) => self.fuselage_load_case(),
            Some(CardKind::Rupl) => self.fuselage_point_load(),
            Some(CardKind::Rump) => self.fuselage_section(),
            Some(CardKind::Ende) => self.end(),
            None => Err(format!(
                "unknown card '{}'",
                self.codec.decode(name).trim_end()
            )),
            Some(CardKind::Comment | CardKind::Empty) => Err(format!(
                "card '{}' is ignored by the program",
                self.codec.decode(name).trim_end()
            )),
        }
    }

    fn planform(mut self, change: bool) -> ReadResult {
        if !change {
            self.state.fuselage_started = false;
        }
        self.state.load_case_computed = false;
        let line = self.card_line();
        let title = self.codec.field(&line, planform_title_cols());
        let wrap = |geometry| {
            let planform = Planform {
                comment: Vec::new(),
                title: title.clone(),
                geometry,
                dat_lines: None,
            };
            if change {
                Step::PlanformChange(planform)
            } else {
                Step::Planform(planform)
            }
        };
        let data_col = first_data_column("UMR");
        if line[data_col - 1] == b' ' {
            return Ok(wrap(None));
        }
        self.state.antisymmetric_seen = false;
        let capacity = 2 * MAX_TABLE_POINTS;
        let chord_words = self.set_max(data_col, capacity)?;
        let leading_edge_words = self.set_max(0, capacity)?;
        let cm_words = self.set_max(0, capacity)?;
        if chord_words.len() < 2 {
            return Err("chord set without a (y, c) pair".into());
        }
        let (chord, tip_ellipse_length_m) = pairs(&chord_words);
        let (leading_edge, tip_ellipse_leading_edge_offset_m) = pairs(&leading_edge_words);
        let profile_cm_half = match cm_words.len() {
            0 => None,
            1 => Some(CmHalf::Constant(cm_words[0])),
            _ => Some(CmHalf::Table(span_values(&cm_words))),
        };
        Ok(wrap(Some(WingGeometry {
            chord: chord
                .into_iter()
                .map(|(y_m, chord_m)| ChordPoint { y_m, chord_m })
                .collect(),
            tip_ellipse_length_m,
            leading_edge: leading_edge
                .into_iter()
                .map(|(y_m, x_m)| LeadingEdgePoint { y_m, x_m })
                .collect(),
            tip_ellipse_leading_edge_offset_m,
            profile_cm_half,
        })))
    }

    fn alpha_distribution(mut self, symmetry: Symmetry) -> ReadResult {
        if symmetry == Symmetry::Symmetric && self.state.antisymmetric_seen {
            return Err("ALS after ALA is rejected by the program".into());
        }
        if symmetry == Symmetry::Antisymmetric {
            self.state.antisymmetric_seen = true;
        }
        let words = self.set_max(first_data_column("ALS"), 2 * MAX_POLYGON_POINTS + 2)?;
        let (points, flap_cm_slope_per_deg) = pairs(&words);
        if points.len() > MAX_POLYGON_POINTS {
            return Err(format!(
                "more than {MAX_POLYGON_POINTS} corner points (the program uses the first {MAX_POLYGON_POINTS})"
            ));
        }
        Ok(Step::AlphaDistribution(AlphaDistribution {
            comment: Vec::new(),
            symmetry,
            points: points
                .into_iter()
                .map(|(y_m, alpha_deg)| AlphaPoint { y_m, alpha_deg })
                .collect(),
            flap_cm_slope_per_deg,
            dat_lines: None,
        }))
    }

    fn multhopp(mut self) -> ReadResult {
        self.state.has_multhopp = true;
        let words = self.set(first_data_column("MLTH"))?;
        let sweep = self.set(MLTH_SWEEP_COL)?;
        Ok(Step::Multhopp(Multhopp {
            comment: Vec::new(),
            half_lift_slope_per_rad: words.first().copied().filter(|&c| c != 0.0),
            neutral_point_chord_fraction: words.get(1).copied(),
            sweep_deg: sweep.first().copied(),
            dat_lines: None,
        }))
    }

    fn alpha_deviation(mut self) -> ReadResult {
        let base = self.set(first_data_column("ABW"))?;
        let second = self.set(0)?;
        if base.len() % 2 == 1 || second.len() % 2 == 1 {
            return Err("odd number of words in a (y, value) set".into());
        }
        Ok(Step::AlphaDeviation(AlphaDeviation {
            comment: Vec::new(),
            base_distribution_factor: span_values(&base),
            distribution_2_deg: span_values(&second),
            dat_lines: None,
        }))
    }

    fn mass_case(mut self) -> ReadResult {
        let capacity = 2 * MAX_TABLE_POINTS;
        let masses = self.set_max(first_data_column("LADA"), capacity)?;
        let later_case = self.state.load_case_computed;
        if !later_case && masses.len() < 4 {
            return Err("first mass case with fewer than 4 words (rejected by the program)".into());
        }
        let shear_center = self.set_max(0, capacity)?;
        if !later_case && shear_center.len() < 4 {
            return Err(
                "first mass case with fewer than 2 shear-centre points (rejected by the program)"
                    .into(),
            );
        }
        let tail_words = self.set(0)?;
        let summary = if !tail_words.is_empty() || !later_case {
            scan_option_at(&self.reader.line, LADA_OPTION_COL, b'S').map(|(on, _)| on)
        } else {
            None
        };
        if !later_case {
            // the neutral-point case is computed
            self.state.load_case_computed = true;
        }
        if masses.len() < 2 {
            return Err("mass case without both masses".into());
        }
        let tail = (!tail_words.is_empty()).then(|| {
            let word = |i: usize| tail_words.get(i).copied().unwrap_or(0.0);
            TailData {
                cg_offset_m: word(0),
                tail_arm_m: word(1),
                tail_cm0: word(2),
                tail_chord_m: word(3),
                tail_area_m2: word(4),
                fuselage_neutral_point_shift_m: word(5),
                delta_alpha_h_deg: (tail_words.len() >= LADA_SET3_WORDS - 1).then(|| word(6)),
            }
        });
        Ok(Step::MassCase(MassCase {
            comment: Vec::new(),
            total_mass_kg: masses[0],
            non_lifting_mass_kg: masses[1],
            stations: pairs(&masses[2..])
                .0
                .into_iter()
                .map(|(y_m, step_m)| StationSpacing { y_m, step_m })
                .collect(),
            shear_center: position_points(&shear_center),
            tail,
            summary,
            dat_lines: None,
        }))
    }

    fn ballast(mut self) -> ReadResult {
        let mass = self.set_max(first_data_column("BALL"), BALL_SET_WORDS)?;
        let position = if self.reader.at_card_end() {
            Vec::new()
        } else {
            self.set_max(0, BALL_SET_WORDS)?
        };
        Ok(Step::Ballast(Ballast {
            comment: Vec::new(),
            mass_per_length_kg_per_m: span_values(&mass),
            center_of_gravity: position_points(&position),
            dat_lines: None,
        }))
    }

    fn load_case(mut self) -> ReadResult {
        self.state.load_case_computed = true;
        let line = self.card_line();
        let title = self.codec.field(&line, load_case_title_cols());
        let words = self.set(first_data_column("LAST"))?;
        let tail = self.set(0)?;
        if words.len() < 2 {
            return Err("load case without n and V (the program uses old values)".into());
        }
        let (distributions, ballast_marker) = match words.len() {
            2 => (Vec::new(), 0),
            3 => (Vec::new(), words[2].trunc() as i64),
            n => (
                words[2..n - 1].iter().map(|w| w.trunc() as i64).collect(),
                words[n - 1].trunc() as i64,
            ),
        };
        Ok(Step::LoadCase(LoadCase {
            comment: Vec::new(),
            title,
            load_factor: words[0],
            speed_kmh: words[1],
            distributions,
            ballast_marker,
            tail_correction: !tail.is_empty(),
            dat_lines: None,
        }))
    }

    fn point_load(mut self) -> ReadResult {
        let words = self.set(first_data_column("PKTL"))?;
        if !(PKTL_MIN_WORDS..=PKTL_MAX_WORDS).contains(&words.len()) {
            return Err(format!(
                "{} words, the card takes {PKTL_MIN_WORDS} to {PKTL_MAX_WORDS} (y F_z [x [M_y [M_x]]])",
                words.len()
            ));
        }
        let word = |i: usize| words.get(i).copied();
        Ok(Step::PointLoad(PointLoad {
            comment: Vec::new(),
            y_m: words[0],
            force_n: words[1],
            x_m: word(2),
            torsion_moment_n_m: word(3),
            bending_moment_n_m: word(4),
            dat_lines: None,
        }))
    }

    fn load_case_collective(self) -> ReadResult {
        // the list loop of the handler, including its error exits
        let mut column = first_data_column("LAKO");
        let mut list: Vec<i64> = Vec::new();
        let mut words = vec![0.0f64; MAX_WORDS_PER_SET];
        let mut set_count = 0;
        let mut error: Option<String> = None;
        let end_mark = loop {
            let count = self
                .reader
                .read_set_signed(column, &mut words, MAX_WORDS_PER_SET);
            set_count += 1;
            if count > 0 {
                list.extend(words[..count as usize].iter().map(|w| w.trunc() as i64));
            } else if count < 0 {
                error = Some("invalid character in the data (DLFF error)".into());
                let len = list.len().saturating_sub(count.unsigned_abs() as usize);
                list.truncate(len);
            }
            let last = list.last().copied().unwrap_or(0);
            if last >= crate::aero::lfs::LAKO_END_MARK_MIN {
                break last;
            }
            if list.len() > MAX_LAKO_ENTRIES {
                return Err(format!("more than {MAX_LAKO_ENTRIES} entries"));
            }
            if count <= 0 {
                return Err("list without an end mark >= 997".into());
            }
            column = 0;
        };
        self.state.has_collective = true;
        let mut tables = None;
        if end_mark == crate::aero::lfs::LAKO_END_MARK_OWN_TABLES {
            if set_count == 1 {
                error = Some(
                    "end mark 999 in the first set (the tables are read again from column 6)"
                        .into(),
                );
            }
            let mut table = |error: &mut Option<String>| {
                let count = self
                    .reader
                    .read_set_signed(column, &mut words, MAX_WORDS_PER_SET);
                if count < 0 {
                    *error = Some("invalid character in the data (DLFF error)".into());
                }
                (count, words[..count.unsigned_abs() as usize].to_vec())
            };
            let (count, utility) = table(&mut error);
            let acrobatic = (count != 0).then(|| table(&mut error).1);
            tables = Some(LoadFactorTables { utility, acrobatic });
        }
        let text = match self.reader.read_raw_line() {
            Some(line) => self.codec.field(&line, 0..CARD_COLUMNS),
            None => return Err("end of file instead of the title text line".into()),
        };
        if let Some(error) = error {
            return Err(error);
        }
        let codes = list[..list.len() - 1].to_vec();
        Ok(Step::LoadCaseCollective(LoadCaseCollective {
            comment: Vec::new(),
            codes,
            end_mark,
            tables,
            text,
            dat_lines: None,
        }))
    }

    fn regulation_envelope(mut self) -> ReadResult {
        if self.state.has_multhopp && self.state.has_collective {
            self.state.load_case_computed = true;
        }
        let words = self.set(first_data_column("LFS"))?;
        // set 2: read, not used
        self.set(0)?;
        let word = |i: usize| words.get(i).copied().unwrap_or(0.0);
        Ok(Step::RegulationEnvelope(RegulationEnvelope {
            comment: Vec::new(),
            ca_max: word(0),
            cw_min: word(1),
            v1_kmh: word(2),
            v2_kmh: word(3),
            v3_kmh: word(4),
            acrobatic: word(5).trunc() as i64 != 0,
            ballast_marker: word(6).trunc() as i64,
            flap_ca_max: words.get(7).copied(),
            dat_lines: None,
        }))
    }

    fn longitudinal_stability(mut self) -> ReadResult {
        let words = self.set(first_data_column("LSTB"))?;
        let word = |i: usize| words.get(i).copied();
        Ok(Step::LongitudinalStability(LongitudinalStability {
            comment: Vec::new(),
            tail_area_m2: word(0).filter(|&a| a != 0.0),
            elevator_chord_pct: word(1),
            tail_aspect_ratio: word(2),
            delta_alpha_h_deg: word(3),
            downwash_factor: word(4),
            tail_height_m: word(5),
            dat_lines: None,
        }))
    }

    fn profile(self) -> ReadResult {
        let card = self.card_line();
        let name = self.codec.field(&card, 5..CARD_COLUMNS);
        let mut points: Vec<ProfilePoint> = Vec::new();
        let mut points_per_line = PROF_POINTS_PER_LINE;
        let mut given = true;
        let mut number = 0;
        let mut line_label = String::new();
        loop {
            let Some(line) = self.reader.read_raw_line() else {
                return Err("end of file before the contour is closed".into());
            };
            let first_line = points.is_empty();
            if first_line {
                given = line[PROF_FMT3_TAG_COLS] == *PROF_FMT3_TAG;
                number = read_fortran_fixed(&line[PROF_NUMBER_COLS], 0) as i64;
                line_label = self.codec.field(&line, 0..PROF_NUMBER_COLS.start);
            }
            let mut line_points = Vec::with_capacity(PROF_POINTS_PER_LINE);
            for p in 0..PROF_POINTS_PER_LINE {
                let point = if given {
                    let col = PROF_FIRST_COL + p * 3 * PROF3_FIELD_WIDTH;
                    let field = |k: usize, decimals| {
                        let from = col + k * PROF3_FIELD_WIDTH;
                        read_fortran_fixed(&line[from..from + PROF3_FIELD_WIDTH], decimals)
                    };
                    ProfilePoint {
                        x_pct: field(0, PROF3_XY_DECIMALS),
                        y_pct: field(1, PROF3_XY_DECIMALS),
                        normal_angle_rad: Some(field(2, PROF3_ANGLE_DECIMALS)),
                    }
                } else {
                    let col = PROF_FIRST_COL + p * 2 * PROF2_FIELD_WIDTH;
                    let field = |k: usize| {
                        let from = col + k * PROF2_FIELD_WIDTH;
                        read_fortran_fixed(&line[from..from + PROF2_FIELD_WIDTH], PROF2_DECIMALS)
                    };
                    ProfilePoint {
                        x_pct: field(0),
                        y_pct: field(1),
                        normal_angle_rad: None,
                    }
                };
                line_points.push(point);
            }
            if first_line {
                if let Some(i) = line_points
                    .iter()
                    .position(|p| p.x_pct == 0.0 && p.y_pct == 0.0)
                {
                    points_per_line = i;
                }
                if points_per_line == 0 {
                    return Err("first profile point is (0, 0)".into());
                }
            }
            for point in line_points.into_iter().take(points_per_line) {
                if points.len() >= MAX_PROFILE_POINTS {
                    return Err(format!("more than {MAX_PROFILE_POINTS} points"));
                }
                points.push(point);
                let first = points[0];
                if points.len() > 1
                    && (point.x_pct - first.x_pct).abs() + (point.y_pct - first.y_pct).abs()
                        < self.state.profile_close_eps_percent
                {
                    return Ok(Step::Profile(Profile {
                        comment: Vec::new(),
                        name,
                        line_label,
                        number,
                        normal_angles: if given {
                            NormalAngles::Given
                        } else {
                            NormalAngles::Computed
                        },
                        points,
                        dat_lines: None,
                    }));
                }
            }
        }
    }

    fn material(mut self) -> ReadResult {
        let card = self.card_line();
        let words = self.set(SCHI_COL)?;
        let forces_in_newton = self.reader.line[SCHI_COL - 1..CARD_COLUMNS].contains(&b'N');
        if words.len() < 4 {
            return Err("material with fewer than 4 values (the program uses old values)".into());
        }
        let allowables = words.len() >= 6;
        Ok(Step::Material(Material {
            comment: Vec::new(),
            name: self.codec.field(&card, material_name_cols()),
            restart_numbering: card[SCHI_RESTART_INDEX] == b'1',
            e_spanwise_per_cm2: words[0],
            e_chordwise_per_cm2: words[1],
            shear_modulus_per_cm2: words[2],
            density_g_per_cm3: words[3],
            sigma_allowable_per_cm2: allowables.then(|| words[4]),
            tau_allowable_per_cm2: allowables.then(|| words[5]),
            forces_in_newton,
            dat_lines: None,
        }))
    }

    /// Sets of a card read until an empty set (LIVT, STEG, EINT).
    fn sets_until_empty(&mut self) -> Result<Vec<Vec<f64>>, String> {
        let mut sets = Vec::new();
        let mut column = DATA_COL;
        loop {
            let words = self.set(column)?;
            column = 0;
            if words.is_empty() {
                return Ok(sets);
            }
            sets.push(words);
        }
    }

    fn linear_distributions(mut self) -> ReadResult {
        let sets = self.sets_until_empty()?;
        if sets.iter().any(|set| set.len() % 2 == 1) {
            return Err("odd number of words in a (y, value) set".into());
        }
        Ok(Step::LinearDistributions(LinearDistributions {
            comment: Vec::new(),
            distributions: sets.iter().map(|set| span_values(set)).collect(),
            dat_lines: None,
        }))
    }

    fn shell(mut self) -> ReadResult {
        let words = self.set(DATA_COL)?;
        let Some(&number_word) = words.first() else {
            return Err("shell card without a number".into());
        };
        let number = integral_or(number_word, "shell number")?.abs();
        if number >= MAX_LAMINATES as i64 {
            return Err(format!("shell number {number} >= {MAX_LAMINATES}"));
        }
        let layer_words = &words[1..];
        if layer_words.len() % 2 == 1 {
            return Err("odd number of layer words".into());
        }
        let mut layers = Vec::new();
        for pair in layer_words.chunks_exact(2) {
            let material = integral_or(pair[0], "material number")?;
            let (thickness_mm, thickness_distribution) = if pair[1] < 0.0 {
                (None, Some(-integral_or(pair[1], "thickness distribution")?))
            } else {
                (Some(pair[1]), None)
            };
            layers.push(Layer {
                material,
                thickness_mm,
                thickness_distribution,
            });
        }
        Ok(Step::Shell(Shell {
            comment: Vec::new(),
            number,
            layers,
            dat_lines: None,
        }))
    }

    fn webs(mut self) -> ReadResult {
        let mut webs = Vec::new();
        let mut zero_web_count = false;
        let mut column = DATA_COL;
        loop {
            let words = self.set(column)?;
            column = 0;
            if words.is_empty() {
                break;
            }
            let word = |i: usize| words.get(i).copied().unwrap_or(0.0);
            let number = word(0).trunc() as i64;
            if number == 0 {
                // number of webs := 0; the handler stops reading the card
                integral_or(word(0), "web number")?;
                zero_web_count = true;
                break;
            }
            if number.unsigned_abs() as usize > MAX_WEBS {
                return Err(format!("web number {number} > {MAX_WEBS}"));
            }
            integral_or(word(0), "web number")?;
            webs.push(Web {
                number: number.abs(),
                shell: integral_or(word(1), "shell number")?,
                upper_chord_pct: word(2),
                upper_offset_cm: word(3),
                lower_chord_pct: word(4),
                lower_offset_cm: word(5),
                last: word(0) < 0.0,
            });
        }
        Ok(Step::Webs(Webs {
            comment: Vec::new(),
            webs,
            zero_web_count,
            dat_lines: None,
        }))
    }

    fn partition(mut self) -> ReadResult {
        let mut sections = Vec::new();
        for words in self.sets_until_empty()? {
            let word = |i: usize| words.get(i).copied().unwrap_or(0.0);
            let number = integral_or(word(0), "section number")?;
            if number < 1 || number as usize > MAX_EINT_SECTIONS {
                return Err(format!(
                    "section number {number} outside 1..{MAX_EINT_SECTIONS}"
                ));
            }
            sections.push(ContourSection {
                number,
                shell: integral_or(word(1), "shell number")?,
                search_mode: integral_or(word(2), "search mode")?,
                chord_pct: word(3),
                offset_cm: word(4),
            });
        }
        Ok(Step::Partition(Partition {
            comment: Vec::new(),
            sections,
            dat_lines: None,
        }))
    }

    fn wing_sections(mut self) -> ReadResult {
        self.state.fuselage_started = false;
        self.state.fuselage_mode = false;
        let line = self.card_line();
        let option = |c| scan_option_at(&line, DATA_COL, c).map(|(on, _)| on);
        let straight_contour = option(b'Q') == Some(true);
        let torsion_detail = option(b'T');
        let words = self.set(DATA_COL)?;
        Ok(Step::WingSections(WingSections {
            comment: Vec::new(),
            stations_m: words.iter().map(|w| w.abs()).collect(),
            summary: words.last().is_some_and(|&w| w < 0.0),
            straight_contour,
            torsion_detail,
            dat_lines: None,
        }))
    }

    fn deflection(mut self) -> ReadResult {
        if self.state.fuselage_mode {
            return Err("BIEG after RULA is rejected by the program".into());
        }
        let words = self.set(first_data_column("BIEG"))?;
        Ok(Step::Deflection(Deflection {
            comment: Vec::new(),
            load_cases: words
                .iter()
                .map(|&w| if w > 0.0 { w.trunc() as u64 } else { 0 })
                .collect(),
            dat_lines: None,
        }))
    }

    fn fuselage_load_case(mut self) -> ReadResult {
        self.state.fuselage_mode = true;
        let card = self.card_line();
        let card_line_number = self.reader.line_number;
        let title = self.codec.field(&card, RULA_TITLE_COLS);
        let words = self.set(RULA_COL)?;
        let mut geometry = None;
        if !self.state.fuselage_started {
            let half_width = self.set(0)?;
            if half_width.is_empty() {
                return Err("first fuselage load case without the fuselage width a(x)".into());
            }
            let mut cut_words = vec![0.0f64; MAX_WORDS_PER_SET];
            let cut_count = self
                .reader
                .read_set_signed(0, &mut cut_words, MAX_WORDS_PER_SET);
            let from = if self.reader.line_number == card_line_number {
                RULA_COL - 1
            } else {
                0
            };
            let forces_in_newton = self.reader.line[from..CARD_COLUMNS]
                .windows(2)
                .any(|pair| pair == b" N");
            self.state.fuselage_started = true;
            if cut_count < 0 {
                return Err("invalid character in the cut positions (DLFF error)".into());
            }
            let cuts = cut_words[..cut_count as usize].to_vec();
            if half_width.len() % 2 == 1 {
                return Err("odd number of words in the fuselage width a(x)".into());
            }
            geometry = Some(FuselageGeometry {
                half_width: pairs(&half_width)
                    .0
                    .into_iter()
                    .map(|(x_m, half_width_m)| HalfWidthPoint { x_m, half_width_m })
                    .collect(),
                cut_positions_m: (!cuts.is_empty()).then_some(cuts),
                forces_in_newton,
            });
        }
        let word = |i: usize| words.get(i).copied().unwrap_or(0.0);
        Ok(Step::FuselageLoadCase(FuselageLoadCase {
            comment: Vec::new(),
            title,
            vertical_force: word(0),
            horizontal_force: word(1),
            torsion_moment: word(2),
            vertical_force_x_m: word(3),
            horizontal_force_x_m: words.get(4).copied(),
            geometry,
            dat_lines: None,
        }))
    }

    fn fuselage_point_load(mut self) -> ReadResult {
        let words = self.set(RUPL_COL)?;
        if words.len() != RUPL_WORDS {
            return Err(format!(
                "{} words, the card takes {RUPL_WORDS} (x F_V F_H M_D x_E)",
                words.len()
            ));
        }
        Ok(Step::FuselagePointLoad(FuselagePointLoad {
            comment: Vec::new(),
            x_m: words[0],
            vertical_force_n: words[1],
            horizontal_force_n: words[2],
            torsion_moment_n_m: words[3],
            clamp_x_m: words[4],
            dat_lines: None,
        }))
    }

    fn fuselage_section(mut self) -> ReadResult {
        let line = self.card_line();
        let words = self.set(RUMP_COL)?;
        if words.len() < 6 {
            return Err(
                "fuselage section with fewer than 6 values (rejected by the program)".into(),
            );
        }
        let option = |c| scan_option_at(&line, DATA_COL, c);
        let mut contour_points = None;
        if let Some((true, column)) = option(b'P') {
            let plot = self.set(column)?;
            if plot.len() >= 3 {
                contour_points = Some((plot[2].trunc() as i64).max(0));
            }
        }
        let points = contour_points.unwrap_or(crate::section::fuselage::RUMP_DEFAULT_POINTS as i64);
        if !(crate::section::fuselage::RUMP_MIN_POINTS as i64..=MAX_PROFILE_POINTS as i64)
            .contains(&points)
        {
            return Err(format!(
                "contour point count {points} (rejected by the program)"
            ));
        }
        Ok(Step::FuselageSection(FuselageSection {
            comment: Vec::new(),
            x_m: words[0],
            half_width_m: words[1],
            upper_height_m: words[2],
            upper_shape_m: words[3],
            lower_height_m: words[4],
            lower_shape_m: words[5].abs(),
            summary: words[5] < 0.0,
            straight_contour: option(b'Q').map(|(on, _)| on) == Some(true),
            torsion_detail: option(b'T').map(|(on, _)| on),
            contour_points,
            floor_depth_m: words
                .get(6)
                .copied()
                .filter(|d| !(words.len() >= 9 && *d == 0.0)),
            cutout_bay_arm_m: words.get(7).copied().filter(|_| words.len() >= 9),
            cutout_bay_length_m: words.get(8).copied(),
            window_bay: words.get(9..).and_then(WindowBayInput::from_words),
            dat_lines: None,
        }))
    }

    fn end(self) -> ReadResult {
        let line = self.card_line();
        Ok(Step::End(End {
            comment: Vec::new(),
            echo_input: scan_option_at(&line, ENDE_OPTION_COL, b'P').map(|(on, _)| on),
            dat_lines: None,
        }))
    }
}

/// Split file bytes into lines (without line ends) like the DLFF reader.
pub(super) fn split_lines(data: &[u8]) -> Vec<Vec<u8>> {
    let mut lines: Vec<Vec<u8>> = data
        .split(|&c| c == b'\n')
        .map(|line| line.strip_suffix(b"\r").unwrap_or(line).to_vec())
        .collect();
    if data.ends_with(b"\n") || data.is_empty() {
        lines.pop();
    }
    lines
}

/// Convert `.dat` bytes into an input document (never fails: cards that
/// cannot be represented become `raw` steps).
pub fn from_dat(data: &[u8]) -> InputDocument {
    let decoded = crate::encoding::decode_dat(data);
    let encoding = match decoded.encoding {
        crate::encoding::DiskEncoding::Cp850 => Encoding::Cp850,
        crate::encoding::DiskEncoding::Utf8 => Encoding::Utf8,
    };
    let codec = Codec(encoding);
    let lines = split_lines(data);
    let mut state = ParseState::new();
    let parsed = parse_lines(&lines, &mut state, codec);
    let mut steps = parsed.steps;
    // keep the original lines of every typed card as formatting hint
    // where the canonical card text differs
    attach_dat_lines(&mut steps, &lines, codec);
    InputDocument {
        format: FORMAT_NAME.to_string(),
        schema_version: SCHEMA_VERSION.to_string(),
        encoding,
        line_ending: if decoded.crlf {
            LineEnding::Crlf
        } else {
            LineEnding::Lf
        },
        steps,
        trailing_lines: parsed.trailing.iter().map(|l| codec.decode(l)).collect(),
    }
}

/// Fill `dat_lines` of the typed steps with their original lines (walk the
/// lines again in the same way as [`parse_lines`]) if the canonical card
/// text differs from them.
fn attach_dat_lines(steps: &mut [Step], lines: &[Vec<u8>], codec: Codec) {
    let mut state = ParseState::new();
    let mut i = 0;
    let mut k = 0;
    while i < lines.len() && k < steps.len() {
        if is_skipped(&lines[i]) {
            i += 1;
            continue;
        }
        let read = read_card(lines, i, &mut state, codec);
        let card_lines = &lines[i..i + read.consumed];
        i += read.consumed;
        match (&read.step, &mut steps[k]) {
            (Ok(_), step) => {
                let canonical = super::dat_writer::card_lines(step, codec).ok();
                if canonical.as_deref() != Some(card_lines) {
                    *step.dat_lines_mut() =
                        Some(card_lines.iter().map(|l| codec.decode(l)).collect());
                }
                k += 1;
            }
            (Err(_), Step::Raw(raw)) => {
                // a raw step may hold several verbatim cards
                let mut taken = read.consumed;
                while taken < raw.lines.len() && i < lines.len() {
                    let read = read_card(lines, i, &mut state, codec);
                    taken += read.consumed;
                    i += read.consumed;
                }
                k += 1;
            }
            _ => break,
        }
    }
}
