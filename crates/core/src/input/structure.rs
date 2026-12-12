//! Cross-section cards (SCHI, SCHA, STEG, EINT, LIVT, PROF, STRT) as data
//! -- **preview reader for the drawing views** (GUI: planform, cross
//! section, materials & laminates).
//!
//! Pure data extraction from the [`Deck`] (no numerics). The cards form a
//! state machine: every card changes the tables, every STRT card "freezes"
//! the state for its stations ([`StrtCard::state`]). The card semantics
//! follow the original program; the exact
//! reader and the segment construction (contour walk) used by the
//! computation are in [`crate::section`].
//!
//! Unverified or simplified (uncritical for the preview):
//! * UMR resets the LIVT numbering and the SCHA lists (notes: "after UMR =
//!   1", SCHA list with s = -1 cleared); UMRA does not.
//! * SCHI: materials are numbered in card order (the original does not read
//!   the number on the card); column 5 == '1' resets the counter. Values
//!   from column 41: E_x (spanwise), E_y (chordwise), G, density [g/cm^3],
//!   sigma_allowable, tau_allowable. Moduli/strengths are kgf/cm^2 in the
//!   original; if column 41-80 of the FIRST card of a SCHI set contains an
//!   `N`, all materials of the set are already N/cm^2
//!   ([`Material::values_in_n_per_cm2`]).
//! * PROF: only format 3 (x F6.3, y F6.3, angle F6.4, 4 points per line
//!   from column 9) is read; format 2 -> diagnostic, no profile.
//! * EINT: segments k = 1, 2, ... up to the first gap
//!   ([`SectionState::active_boundaries`]); like the contour walk, the
//!   preview drawing switches to segment k + 1 where the contour crosses
//!   the boundary of segment k in its search direction
//!   ([`Boundary::search`]) and stops at the end of the contour. Old
//!   segments > new count stay (as in the original) and are simply not
//!   reached.
//! * Sets with too few words (STEG < 6, EINT < 5) are dropped here
//!   (original: old buffer values) -> diagnostic.

use super::deck::{Card, Deck};
use super::{span_points, SpanPoint};
use crate::encoding::encode_cp850_lossy;
use crate::input::dlff::{DiagKind, Diagnostic, DlffReader, Severity, MAX_WORDS_PER_SET};
use crate::tolerance::SAME_POSITION_M;
use std::collections::BTreeMap;

/// Card value threshold of STEG x offsets [-]: |value| >= 999 selects LIVT
/// table `trunc(value / 999)` instead of an offset in cm (card format of
/// the manual, STEG; docs/CARDS.md). Part of the format, not a tuning
/// value.
const LIVT_REFERENCE_THRESHOLD: f64 = 999.0;

/// Highest shell (laminate) number the original accepts on a SCHA card
/// [-] (number 21 is the built-in connector); limit of the original's
/// laminate table.
const MAX_SHELL_NUMBER: usize = 20;

/// PROF format 3: width of one point (x F6.3, y F6.3, angle F6.4)
/// [columns].
const PROF_POINT_WIDTH: usize = 18;

/// PROF: at most this many lines after the card line are read [-]: a
/// safety stop for the preview of an unclosed contour (80 lines x 4
/// points is more than any profile table).
const PROF_MAX_LINES: usize = 80;

/// PROF: the contour is closed when |x - x_first| + |y - y_first| < this
/// value [% chord]. Fixed value of the GUI preview, equal to the default
/// of `NumParams::profile_close_eps_percent` used by the computation. The
/// card values have 3 decimals, so a closing point matches exactly; larger
/// values (>= 0.001) would close the contour at a neighbouring point.
const PROF_CLOSE_EPS_PERCENT: f64 = 1e-5;

/// Safety limit for the number of sets read from one card [-]: stops a
/// runaway `F` continuation chain in the preview; the card formats read
/// here have far fewer sets.
const MAX_SETS_PER_CARD: usize = 400;

/// Material (SCHI).
#[derive(Clone, Debug, PartialEq)]
pub struct Material {
    /// running number (as in the original, 1-based)
    pub number: usize,
    /// number as written on the card (columns 5-8; display only)
    pub card_number: String,
    /// designation (columns 9-40)
    pub name: String,
    /// Young's modulus spanwise -- unit see `values_in_n_per_cm2`
    pub modulus_x: f64,
    /// Young's modulus chordwise
    pub modulus_y: f64,
    /// shear modulus
    pub shear_modulus: f64,
    /// density [g/cm^3]
    pub density_g_per_cm3: f64,
    /// allowable normal stress
    pub sigma_allowable: f64,
    /// allowable shear stress
    pub tau_allowable: f64,
    /// `true`: values in N/cm^2 (`N` in columns 41-80), otherwise kgf/cm^2
    pub values_in_n_per_cm2: bool,
    /// 0-based line
    pub line: usize,
}

impl Material {}

/// Thickness of a layer: fixed [mm] or from LIVT table n (negative card
/// value).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LayerThickness {
    Mm(f64),
    Livt(usize),
}

/// Layer of a laminate.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Layer {
    /// material number (SCHI; 0 = no layer, see DEFECTS cross section)
    pub material: i32,
    pub thickness: LayerThickness,
}

/// Laminate / shell lay-up (SCHA).
#[derive(Clone, Debug, PartialEq)]
pub struct Laminate {
    pub number: usize,
    pub layers: Vec<Layer>,
    /// 0-based line
    pub line: usize,
    /// nearest comment before the card (description)
    pub comment: String,
}

/// Offset part of an x position: absolute [cm] or a LIVT table (the sign
/// is kept).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum XOffset {
    Cm(f64),
    /// LIVT table number, `negate` = negate the table value
    Livt {
        table: usize,
        negate: bool,
    },
}

/// x position in the profile plane: `percent_chord` [% of chord] * chord
/// [m] + `offset` [cm] (x from the leading edge, in cm).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChordPosition {
    pub percent_chord: f64,
    pub offset: XOffset,
}

/// Web (STEG).
#[derive(Clone, Debug, PartialEq)]
pub struct Web {
    pub number: usize,
    /// laminate number (negative: angle - pi)
    pub laminate: i32,
    pub upper: ChordPosition,
    pub lower: ChordPosition,
    /// 0-based line
    pub line: usize,
}

/// Side of an EINT boundary.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    Upper,
    Lower,
}

impl Side {
    /// GUI label (German, user-visible).
    pub fn label(self) -> &'static str {
        match self {
            Side::Upper => "Oben",
            Side::Lower => "Unten",
        }
    }
}

/// EINT segment k: shell with laminate `laminate` from the end of the
/// previous segment (contour walk trailing edge upper -> nose -> trailing
/// edge lower) up to the boundary `position`.
#[derive(Clone, Debug, PartialEq)]
pub struct Boundary {
    pub segment: usize,
    pub laminate: i32,
    /// Search mode (card value): |mode| 1 = decreasing x (upper side,
    /// trailing edge -> nose), 2 = increasing x (lower side), 3 =
    /// decreasing y, 4 = increasing y (around the nose); mode <= 0: the
    /// absolute offset is a LIVT table number ([`Boundary::search`]).
    pub mode: f64,
    pub side: Side,
    pub position: ChordPosition,
    /// 0-based line
    pub line: usize,
}

/// Search direction of an EINT boundary along the contour.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BoundarySearch {
    /// The boundary is a value of y (else of x).
    pub along_y: bool,
    /// The contour must cross it with increasing coordinate.
    pub increasing: bool,
}

impl Boundary {
    /// Search direction as in the contour walk: m = |mode| - 2.5; m <= 0
    /// searches in x, m > 0 in y; increasing if m + 1 > 0 (x) or m - 1 > 0
    /// (y) ([`crate::section::contour_walk::MODE_OFFSET`]).
    pub fn search(&self) -> BoundarySearch {
        let m = self.mode.abs() - crate::section::contour_walk::MODE_OFFSET;
        if m <= 0.0 {
            BoundarySearch {
                along_y: false,
                increasing: m + 1.0 > 0.0,
            }
        } else {
            BoundarySearch {
                along_y: true,
                increasing: m - 1.0 > 0.0,
            }
        }
    }
}

/// Linear distribution (LIVT) -- one table per DLFF set, numbered
/// consecutively.
#[derive(Clone, Debug, PartialEq)]
pub struct LivtTable {
    pub number: usize,
    /// (y [m], value) -- thickness [mm] or x position [cm], depending on use
    pub points: Vec<SpanPoint>,
    /// 0-based line
    pub line: usize,
    pub comment: String,
}

impl LivtTable {
    /// Value at y: linear inter-/extrapolation as the original (notes §10):
    /// interval = first support point with (y_k - y) * direction > 0,
    /// otherwise the last one; a single pair returns its value (original:
    /// the y value, a defect).
    pub fn value_at(&self, y: f64) -> f64 {
        let pts = &self.points;
        match pts.len() {
            0 => 0.0,
            1 => pts[0].value,
            n => {
                let direction = (pts[n - 1].y_m - pts[0].y_m).signum();
                let k = (1..n)
                    .find(|&k| (pts[k].y_m - y) * direction > 0.0)
                    .unwrap_or(n - 1);
                let (lo, hi) = (pts[k - 1], pts[k]);
                if hi.y_m == lo.y_m {
                    hi.value
                } else {
                    lo.value + (hi.value - lo.value) * (y - lo.y_m) / (hi.y_m - lo.y_m)
                }
            }
        }
    }

    /// y range of the support points [m].
    pub fn y_range(&self) -> Option<(f64, f64)> {
        let lo = self
            .points
            .iter()
            .map(|p| p.y_m)
            .fold(f64::INFINITY, f64::min);
        let hi = self
            .points
            .iter()
            .map(|p| p.y_m)
            .fold(f64::NEG_INFINITY, f64::max);
        (lo <= hi).then_some((lo, hi))
    }
}

/// Profile (PROF, format 3): points trailing edge upper -> nose -> trailing
/// edge lower.
#[derive(Clone, Debug, PartialEq)]
pub struct Profile {
    pub name: String,
    /// x [% chord]
    pub x_percent: Vec<f64>,
    /// y [% chord]
    pub y_percent: Vec<f64>,
    /// contour angle [rad] (card value / 1e4)
    pub angle_rad: Vec<f64>,
    /// 0-based line
    pub line: usize,
}

impl Profile {
    /// Index of the nose point (smallest x).
    pub fn leading_edge_index(&self) -> usize {
        (0..self.x_percent.len())
            .min_by(|&a, &b| self.x_percent[a].total_cmp(&self.x_percent[b]))
            .unwrap_or(0)
    }
}

/// What a LIVT table is used for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LivtRole {
    /// layer thickness [mm] (SCHA, negative thickness)
    Thickness,
    /// x position [cm] (EINT boundary or web)
    Position,
    /// both (contradictory)
    Both,
    Unused,
}

/// Table state of the cross-section cards.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SectionState {
    pub materials: Vec<Material>,
    pub laminates: BTreeMap<usize, Laminate>,
    /// webs by number (1..5 in the original)
    pub webs: BTreeMap<usize, Web>,
    /// web count (last STEG set with number <= 0)
    pub web_count: usize,
    /// EINT segments by number
    pub eint_segments: BTreeMap<usize, Boundary>,
    pub livt_tables: Vec<LivtTable>,
    pub profile: Option<Profile>,
}

impl SectionState {
    /// Material by 1-based number (None for <= 0 or unknown).
    pub fn material(&self, number: i32) -> Option<&Material> {
        (number > 0)
            .then(|| self.materials.get(number as usize - 1))
            .flatten()
    }

    /// LIVT table by 1-based number.
    pub fn livt_table(&self, number: usize) -> Option<&LivtTable> {
        self.livt_tables.get(number.wrapping_sub(1))
    }

    /// LIVT table `number` at y (0 if it does not exist).
    pub fn livt_value_at(&self, number: usize, y: f64) -> f64 {
        self.livt_table(number).map_or(0.0, |t| t.value_at(y))
    }

    /// x position [cm from the leading edge] at y [m] and chord [m].
    pub fn x_cm(&self, position: &ChordPosition, y: f64, chord_m: f64) -> f64 {
        let offset_cm = match position.offset {
            XOffset::Cm(v) => v,
            XOffset::Livt { table, negate } => {
                let table_value = self.livt_value_at(table, y);
                if negate {
                    -table_value
                } else {
                    table_value
                }
            }
        };
        position.percent_chord * chord_m + offset_cm
    }

    /// Thickness of a layer [mm] at y.
    pub fn layer_thickness_mm(&self, layer: &Layer, y: f64) -> f64 {
        match layer.thickness {
            LayerThickness::Mm(t) => t,
            LayerThickness::Livt(table) => self.livt_value_at(table, y),
        }
    }

    /// Total thickness of a laminate [mm] at y (layers with material 0 do
    /// not count).
    pub fn laminate_thickness_mm(&self, laminate: i32, y: f64) -> f64 {
        let Some(lam) = self.laminates.get(&(laminate.unsigned_abs() as usize)) else {
            return 0.0;
        };
        lam.layers
            .iter()
            .filter(|layer| layer.material != 0)
            .map(|layer| self.layer_thickness_mm(layer, y).max(0.0))
            .sum()
    }

    /// EINT segments k = 1.. up to the first gap, in walk order. Which of
    /// them a station uses follows from the contour: segment k + 1 starts
    /// where the contour crosses the boundary of segment k
    /// ([`Boundary::search`]); segments not reached by the trailing edge
    /// stay unused.
    pub fn active_boundaries(&self) -> Vec<&Boundary> {
        (1..).map_while(|k| self.eint_segments.get(&k)).collect()
    }

    /// Active webs 1..web_count.
    pub fn active_webs(&self) -> Vec<&Web> {
        (1..=self.web_count)
            .filter_map(|n| self.webs.get(&n))
            .collect()
    }

    /// Use of a LIVT table in this state.
    pub fn livt_role(&self, number: usize) -> LivtRole {
        let as_thickness = self.laminates.values().any(|lam| {
            lam.layers
                .iter()
                .any(|layer| matches!(layer.thickness, LayerThickness::Livt(n) if n == number))
        });
        let refers =
            |p: &ChordPosition| matches!(p.offset, XOffset::Livt { table, .. } if table == number);
        let as_position = self.eint_segments.values().any(|b| refers(&b.position))
            || self
                .webs
                .values()
                .any(|w| refers(&w.upper) || refers(&w.lower));
        match (as_thickness, as_position) {
            (true, true) => LivtRole::Both,
            (true, false) => LivtRole::Thickness,
            (false, true) => LivtRole::Position,
            _ => LivtRole::Unused,
        }
    }
}

/// A STRT card with its stations and the frozen card state.
#[derive(Clone, Debug, PartialEq)]
pub struct StrtCard {
    /// stations y [m] (|card value|)
    pub stations_m: Vec<f64>,
    /// 0-based line
    pub line: usize,
    pub state: SectionState,
}

/// A STRT station: card index, index within the card, y [m].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StrtStation {
    /// index into [`Structure::strt_cards`]
    pub card: usize,
    /// index into [`StrtCard::stations_m`]
    pub index: usize,
    pub y_m: f64,
}

/// Result of the preview reader.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Structure {
    pub strt_cards: Vec<StrtCard>,
    /// state after the last card
    pub final_state: SectionState,
}

impl Structure {
    pub fn is_empty(&self) -> bool {
        self.strt_cards.is_empty()
            && self.final_state.materials.is_empty()
            && self.final_state.laminates.is_empty()
            && self.final_state.livt_tables.is_empty()
            && self.final_state.profile.is_none()
    }

    /// All STRT stations.
    pub fn stations(&self) -> Vec<StrtStation> {
        self.strt_cards
            .iter()
            .enumerate()
            .flat_map(|(card, strt)| {
                strt.stations_m
                    .iter()
                    .enumerate()
                    .map(move |(index, &y_m)| StrtStation { card, index, y_m })
            })
            .collect()
    }

    /// Card state valid for station y: the first STRT card containing y,
    /// otherwise the last STRT card with a station <= y, otherwise the
    /// final state (preview for arbitrary y).
    pub fn state_at(&self, y: f64) -> &SectionState {
        if let Some(strt) = self.strt_cards.iter().find(|strt| {
            strt.stations_m
                .iter()
                .any(|&station| (station - y).abs() < SAME_POSITION_M)
        }) {
            return &strt.state;
        }
        self.strt_cards
            .iter()
            .rev()
            .find(|strt| strt.stations_m.iter().any(|&station| station <= y))
            .or(self.strt_cards.first())
            .map_or(&self.final_state, |strt| &strt.state)
    }

    /// Use of a LIVT table over all states.
    pub fn livt_role(&self, number: usize) -> LivtRole {
        let mut role = self.final_state.livt_role(number);
        for strt in &self.strt_cards {
            role = match (role, strt.state.livt_role(number)) {
                (a, LivtRole::Unused) => a,
                (LivtRole::Unused, b) => b,
                (a, b) if a == b => a,
                _ => LivtRole::Both,
            };
        }
        role
    }
}

/// DLFF sets from column `start_column` (all sets of the card).
fn sets_from_column(card: &Card, start_column: usize) -> Vec<Vec<f64>> {
    let mut reader = DlffReader::from_bytes(encode_cp850_lossy(&card.text));
    let mut out = Vec::new();
    if reader.next_card().is_none() {
        return out;
    }
    let mut words = vec![0.0f64; MAX_WORDS_PER_SET];
    let mut column = start_column;
    loop {
        if !out.is_empty() && reader.at_card_end() {
            break;
        }
        let count = reader.read_set(column, &mut words, MAX_WORDS_PER_SET);
        if count == 0 && !out.is_empty() {
            break;
        }
        out.push(words[..count].to_vec());
        column = 1;
        if reader.eof || out.len() > MAX_SETS_PER_CARD {
            break;
        }
    }
    out
}

/// Fortran IFIX (truncation).
fn ifix(x: f64) -> i64 {
    x.trunc() as i64
}

/// Offset part of a STEG/EINT x position. STEG (`steg_rule`): |value| >=
/// 999 refers to LIVT table trunc(value/999), otherwise cm. EINT with mode
/// <= 0 (`eint_livt_mode`): |value| is the LIVT table, the sign negates.
fn parse_x_offset(value: f64, steg_rule: bool, eint_livt_mode: bool) -> XOffset {
    if steg_rule {
        if value.abs() >= LIVT_REFERENCE_THRESHOLD {
            let table = ifix(value / LIVT_REFERENCE_THRESHOLD);
            return XOffset::Livt {
                table: table.unsigned_abs() as usize,
                negate: table < 0,
            };
        }
        return XOffset::Cm(value);
    }
    if eint_livt_mode {
        let table = ifix(value.abs());
        return XOffset::Livt {
            table: table as usize,
            negate: value < 0.0,
        };
    }
    XOffset::Cm(value)
}

/// Fortran Fw.d without a decimal point (blanks ignored, BN).
fn parse_fixed_point(field: &str, decimals: i32) -> f64 {
    let text: String = field.chars().filter(|c| !c.is_whitespace()).collect();
    if text.is_empty() || text == "-" || text == "+" {
        return 0.0;
    }
    if text.contains('.') {
        return text.parse().unwrap_or(0.0);
    }
    text.parse::<f64>().unwrap_or(0.0) / 10f64.powi(decimals)
}

/// Columns `first..first+len` (1-based) of a line.
fn columns(line: &str, first: usize, len: usize) -> String {
    line.chars().skip(first - 1).take(len).collect()
}

/// PROF (format 3) from the following line on.
fn read_profile(deck: &Deck, card: &Card, diagnostics: &mut Vec<Diagnostic>) -> Option<Profile> {
    let name = card
        .text
        .lines()
        .next()
        .unwrap_or("")
        .get(5..)
        .unwrap_or("")
        .trim();
    let name = name.split_whitespace().next().unwrap_or("").to_owned();
    let first = deck.lines.get(card.line + 1)?;
    if columns(first, crate::section::cards::PROF_FIRST_COL + 1, 7) != "100000 " {
        diagnostics.push(Diagnostic {
            line: Some(card.line + 2),
            severity: Severity::Info,
            kind: DiagKind::NotImplemented,
            message: "PROF: nur Format 3 (Spalte 9-15 = '100000 ') wird fuer die Vorschau gelesen"
                .into(),
        });
        return None;
    }
    let (mut xs, mut ys, mut angles) = (Vec::new(), Vec::new(), Vec::new());
    let mut points_per_line = crate::section::cards::PROF_POINTS_PER_LINE;
    for (line_index, line) in deck
        .lines
        .iter()
        .enumerate()
        .skip(card.line + 1)
        .take(PROF_MAX_LINES)
    {
        for p in 0..points_per_line {
            let start = (crate::section::cards::PROF_FIRST_COL + 1) + PROF_POINT_WIDTH * p;
            let (x, y, angle) = (
                parse_fixed_point(&columns(line, start, 6), 3),
                parse_fixed_point(&columns(line, start + 6, 6), 3),
                parse_fixed_point(&columns(line, start + 12, 6), 4),
            );
            if line_index == card.line + 1 && x == 0.0 && y == 0.0 {
                points_per_line = p.max(1);
                break;
            }
            xs.push(x);
            ys.push(y);
            angles.push(angle);
            let count = xs.len();
            if count > 1
                && (xs[count - 1] - xs[0]).abs() + (ys[count - 1] - ys[0]).abs()
                    < PROF_CLOSE_EPS_PERCENT
            {
                return Some(Profile {
                    name,
                    x_percent: xs,
                    y_percent: ys,
                    angle_rad: angles,
                    line: card.line,
                });
            }
        }
    }
    diagnostics.push(Diagnostic {
        line: Some(card.line + 1),
        severity: Severity::Warning,
        kind: DiagKind::Message,
        message: "PROF: Profil schliesst sich nicht (letzter Punkt != erster Punkt)".into(),
    });
    (xs.len() > 2).then_some(Profile {
        name,
        x_percent: xs,
        y_percent: ys,
        angle_rad: angles,
        line: card.line,
    })
}

/// Read the cross-section cards (preview).
pub fn read(deck: &Deck) -> (Structure, Vec<Diagnostic>) {
    let mut state = SectionState::default();
    let mut out = Structure::default();
    let mut diagnostics = Vec::new();
    let mut material_counter = 0usize;
    // unit of the current SCHI set, decided by its first card (as the computation)
    let mut set_in_n_per_cm2 = false;
    let warn = |diagnostics: &mut Vec<Diagnostic>, line: usize, message: String| {
        diagnostics.push(Diagnostic {
            line: Some(line + 1),
            severity: Severity::Warning,
            kind: DiagKind::Message,
            message,
        })
    };
    for card in &deck.cards {
        match card.name.as_str() {
            "UMR" => {
                state.livt_tables.clear();
                state.laminates.clear();
            }
            "SCHI" => {
                let first = card.text.lines().next().unwrap_or("");
                if first.chars().nth(4) == Some('1') {
                    material_counter = 0;
                }
                material_counter += 1;
                // The force unit is decided by the first card of a SCHI set
                // (material 1) and holds for all following materials of the set.
                if material_counter == 1 {
                    set_in_n_per_cm2 = first.chars().skip(40).take(40).any(|c| c == 'N');
                }
                let values_in_n_per_cm2 = set_in_n_per_cm2;
                let words = sets_from_column(card, 41)
                    .into_iter()
                    .next()
                    .unwrap_or_default();
                if words.len() < 6 {
                    warn(
                        &mut diagnostics,
                        card.line,
                        format!("SCHI: {} Werte ab Spalte 41 (6 erwartet)", words.len()),
                    );
                }
                let word = |i: usize| words.get(i).copied().unwrap_or(0.0);
                let material = Material {
                    number: material_counter,
                    card_number: columns(first, 5, 4).trim().to_owned(),
                    name: columns(first, 9, 32).trim().to_owned(),
                    modulus_x: word(0),
                    modulus_y: word(1),
                    shear_modulus: word(2),
                    density_g_per_cm3: word(3),
                    sigma_allowable: word(4),
                    tau_allowable: word(5),
                    values_in_n_per_cm2,
                    line: card.line,
                };
                let idx = material_counter - 1;
                if idx < state.materials.len() {
                    state.materials[idx] = material;
                } else {
                    state.materials.push(material);
                }
            }
            "SCHA" => {
                let words = sets_from_column(card, 6)
                    .into_iter()
                    .next()
                    .unwrap_or_default();
                let Some(&shell_word) = words.first() else {
                    continue;
                };
                let shell = ifix(shell_word).unsigned_abs() as usize;
                if shell == 0 {
                    state.laminates.clear();
                    continue;
                }
                if shell > MAX_SHELL_NUMBER {
                    warn(
                        &mut diagnostics,
                        card.line,
                        format!("SCHA {shell}: Schale >= 21 (Originalprogramm: Programmende)"),
                    );
                }
                let layers = words[1..]
                    .chunks(2)
                    .map(|pair| {
                        let thickness = pair.get(1).copied().unwrap_or(0.0);
                        Layer {
                            material: ifix(pair[0].abs() + 0.5) as i32,
                            thickness: if thickness < 0.0 {
                                LayerThickness::Livt(ifix(-thickness + 0.5) as usize)
                            } else {
                                LayerThickness::Mm(thickness)
                            },
                        }
                    })
                    .collect();
                state.laminates.insert(
                    shell,
                    Laminate {
                        number: shell,
                        layers,
                        line: card.line,
                        comment: deck.comment_before(card.line),
                    },
                );
            }
            "STEG" => {
                for words in sets_from_column(card, 6) {
                    let Some(&number_word) = words.first() else {
                        break;
                    };
                    let number = ifix(number_word).unsigned_abs() as usize;
                    if number_word <= 0.0 {
                        state.web_count = number;
                    }
                    if number == 0 {
                        break;
                    }
                    if words.len() < 6 {
                        warn(
                            &mut diagnostics,
                            card.line,
                            format!(
                                "STEG {number}: {} Worte (6 erwartet), Satz verworfen",
                                words.len()
                            ),
                        );
                        continue;
                    }
                    if number > crate::section::tables::MAX_WEBS {
                        warn(
                            &mut diagnostics,
                            card.line,
                            format!("STEG {number}: Nr > 5 (Originalprogramm ueberschreibt EINT-Felder)"),
                        );
                    }
                    state.webs.insert(
                        number,
                        Web {
                            number,
                            laminate: words[1].round() as i32,
                            upper: ChordPosition {
                                percent_chord: words[2],
                                offset: parse_x_offset(words[3], true, false),
                            },
                            lower: ChordPosition {
                                percent_chord: words[4],
                                offset: parse_x_offset(words[5], true, false),
                            },
                            line: card.line,
                        },
                    );
                }
            }
            "EINT" => {
                for words in sets_from_column(card, 6) {
                    if words.is_empty() {
                        break;
                    }
                    if words.len() < 5 {
                        warn(
                            &mut diagnostics,
                            card.line,
                            format!(
                                "EINT: Satz mit {} Worten (5 erwartet) verworfen",
                                words.len()
                            ),
                        );
                        continue;
                    }
                    let segment = ifix(words[0]);
                    if !(1..=crate::section::tables::MAX_EINT_SECTIONS as i64).contains(&segment) {
                        warn(
                            &mut diagnostics,
                            card.line,
                            format!("EINT: Abschnitt {segment} ausserhalb 1..20"),
                        );
                        continue;
                    }
                    let mode = words[2];
                    state.eint_segments.insert(
                        segment as usize,
                        Boundary {
                            segment: segment as usize,
                            laminate: ifix(words[1]) as i32,
                            mode,
                            side: if (mode.abs() - 1.0).abs() < 0.5 {
                                Side::Upper
                            } else {
                                Side::Lower
                            },
                            position: ChordPosition {
                                percent_chord: words[3],
                                offset: parse_x_offset(words[4], false, mode <= 0.0),
                            },
                            line: card.line,
                        },
                    );
                }
            }
            "LIVT" => {
                let mut first = true;
                for words in sets_from_column(card, 6) {
                    if words.is_empty() {
                        break;
                    }
                    let number = state.livt_tables.len() + 1;
                    if number > crate::section::tables::MAX_LIVT_TABLES {
                        warn(
                            &mut diagnostics,
                            card.line,
                            format!("LIVT {number}: mehr als 20 Tabellen (Originalprogramm: Programmende)"),
                        );
                    }
                    state.livt_tables.push(LivtTable {
                        number,
                        points: span_points(&words),
                        line: card.line,
                        comment: if first {
                            deck.comment_before(card.line)
                        } else {
                            String::new()
                        },
                    });
                    first = false;
                }
            }
            "PROF" => {
                if let Some(profile) = read_profile(deck, card, &mut diagnostics) {
                    state.profile = Some(profile);
                }
            }
            "STRT" => {
                let words = sets_from_column(card, 6)
                    .into_iter()
                    .next()
                    .unwrap_or_default();
                if words.is_empty() {
                    warn(
                        &mut diagnostics,
                        card.line,
                        "STRT ohne Stationen (Optionen '*' werden nicht gelesen)".into(),
                    );
                }
                out.strt_cards.push(StrtCard {
                    stations_m: words.iter().map(|x| x.abs()).collect(),
                    line: card.line,
                    state: state.clone(),
                });
            }
            _ => {}
        }
    }
    out.final_state = state;
    (out, diagnostics)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn livt_interpolation() {
        let table = LivtTable {
            number: 1,
            points: span_points(&[0.0, 10.0, 1.0, 20.0, 1.0, 5.0, 2.0, 5.0]),
            line: 0,
            comment: String::new(),
        };
        assert_eq!(table.value_at(0.5), 15.0);
        assert_eq!(table.value_at(1.5), 5.0);
        assert_eq!(table.value_at(-1.0), 0.0); // extrapolation
        assert_eq!(table.value_at(3.0), 5.0);
    }

    #[test]
    fn fixed_format() {
        assert_eq!(parse_fixed_point("100000", 3), 100.0);
        assert_eq!(parse_fixed_point("    55", 3), 0.055);
        assert_eq!(parse_fixed_point("-17703", 4), -1.7703);
        assert_eq!(parse_fixed_point("      ", 3), 0.0);
    }
}

#[cfg(test)]
mod schi_unit_tests {
    use super::*;

    /// The ` N` on the first SCHI card makes the whole set N/cm^2, like the
    /// computation (section card reader); later cards need no own ` N`.
    #[test]
    fn newton_flag_of_first_card_applies_to_set() {
        let text = "SCHI 01 A                               2500000 2500000 400000 1.9 29600 2780  N\r\n\
                    SCHI 02 B                               1270000 1270000 1040000 1.9 5570 14800\r\n";
        let deck = crate::input::deck::Deck::parse(text);
        let (model, _) = read(&deck);
        assert_eq!(model.final_state.materials.len(), 2);
        assert!(model
            .final_state
            .materials
            .iter()
            .all(|m| m.values_in_n_per_cm2));
    }
}

#[cfg(all(test, proprietary_tests))]
#[path = "../proprietary_tests/structure.rs"]
mod proprietary_tests;
