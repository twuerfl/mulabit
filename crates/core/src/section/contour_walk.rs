//! Contour walk of one station: runs along the profile points, cuts the
//! contour at the EINT section boundaries and at the webs, integrates every
//! contour piece ([`super::contour_integral`]), homogenizes LIVT shells on
//! first use and writes the segment stream that the stress part reads.
//!
//! In the original program the walk is a web of jumps; it is reproduced here
//! as a state machine ([`Step`]) whose states are the original jump targets.
//! NOTES.md §9/§10. Plot calls are not ported. The error path "section
//! boundary not in profile order" (message `NEN=.. FEHLER BEI EINTEILUNG`)
//! returns [`WalkError::Boundary`]; in the original the station ends there
//! and the card run continues.
//!
//! # Segment stream
//!
//! A flat list of words (format of the original, verified word by word
//! against dumps; see [`StreamRecord`]):
//! * cell header: one negative word = -(cell area [cm^2]),
//! * segment record: [`StreamRecord::WORDS`] words; a negative `ea` word
//!   marks the last segment of a zone (group end),
//! * neighbour reference `(k, -2)`: the current cell shares a web with the
//!   zone group of cell k,
//! * end marker `-1`.

use super::contour_integral::{integrate_piece, Accumulators, ContourPiece, FlowIntegrals};
use super::tables::{
    ifix, nint, sign, HomogenizationReport, SectionTables, MAX_WEBS, SCHA_POINTERS,
};
use crate::consts::{MM_PER_CM, PI};
use crate::params::NumParams;

/// Capacity of the work list [entries]: contour sections per cell group
/// before they are emitted to the stream. Limit of the original work
/// arrays (35 slots); more ->
/// [`WalkError::WorkOverflow`] instead of writing past the arrays.
pub const MAX_WORK_ENTRIES: usize = 35;
/// Capacity of the segment stream [words]: size of the original stream
/// buffer (NOTES.md §10 "EMIT"); more -> [`WalkError::StreamOverflow`].
pub const MAX_STREAM_WORDS: usize = 450;
/// Web position code [cm]: a web x with |x| >= 999 is not a position but
/// selects LIVT table IFIX(x / 999) (card convention of the original,
/// constant of the original program 999, NOTES.md §10). Changing it breaks the STEG card
/// format.
pub const WEB_LIVT_CODE: f64 = 999.0;
/// Phase of the web search on the upper side; at the same time the search
/// mode of [`intersect`] (mode <= 0: x search, direction from mode + 1).
/// Constant of the original program -1.5 (NOTES.md §10); only its sign and its position
/// relative to -1 matter (tests `web_phase < -1.0`).
const PHASE_UPPER: f64 = -1.5;
/// Phase of the web search on the lower side (constant of the original program -0.5, see
/// [`PHASE_UPPER`]); lies above -1, so mode + 1 flips the x direction.
const PHASE_LOWER: f64 = -0.5;
/// EINT search mode offset: m = |card mode| - 2.5; m < 0 searches in x,
/// m > 0 in y, and the sign of m +- 1 gives the direction (constant of the original program
/// 2.5, NOTES.md §10). Part of the EINT card semantics, not a tuning value.
pub const MODE_OFFSET: f64 = 2.5;

/// Distance [cm] below which a boundary hit in the last contour piece is
/// the contour end itself (the last EINT entry of every deck): the hit is
/// then computed from the end point exactly (fraction 0), far below any
/// wall length.
pub const FINAL_BOUNDARY_TOLERANCE_CM: f64 = 1e-9;
/// Step limit of the state machine [steps]: guard against endless loops
/// (the original can hang on inconsistent EINT/STEG input). Chosen by the
/// port: a real station needs a few states per profile point, section
/// boundary and web, i.e. orders of magnitude fewer (121 points, 20
/// sections, 5 webs). Too small -> legitimate stations fail with
/// [`WalkError::NoProgress`]; too large only delays that error.
const MAX_STEPS: u64 = 200_000;

/// Errors of the contour walk.
#[derive(Debug, Clone, PartialEq)]
pub enum WalkError {
    /// Section boundary in the wrong order / not found (`section` = EINT
    /// section, printed as `NEN=` in the original)
    Boundary { section: i32, point: i32 },
    /// Work list > 35 entries
    WorkOverflow,
    /// Segment stream > 450 words
    StreamOverflow,
    /// Profile missing / invalid tables
    Input(String),
    /// No termination
    NoProgress { point: i32 },
    /// Stress part not evaluable (degenerate section): bending stiffness
    /// determinant <= 0, Bredt cell system singular / ill-conditioned or
    /// with non-finite compliance, torsional stiffness <= 0. Shear flow,
    /// twist and stresses of the station would be NaN or rounding noise.
    NotEvaluable(String),
}

impl std::fmt::Display for WalkError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            WalkError::Boundary { section, point } => write!(
                f,
                "Abschnittsgrenze EINT {section} nicht in Profilreihenfolge gefunden (Profilpunkt {point}; Original: Fehlerpfad)"
            ),
            WalkError::WorkOverflow => {
                write!(f, "mehr als {MAX_WORK_ENTRIES} Konturabschnitte je Zelle")
            }
            WalkError::StreamOverflow => {
                write!(f, "Segmentstrom laenger als {MAX_STREAM_WORDS} Worte")
            }
            WalkError::Input(s) => write!(f, "{s}"),
            WalkError::NoProgress { point } => {
                write!(f, "Konturlauf terminiert nicht (Profilpunkt {point})")
            }
            WalkError::NotEvaluable(reason) => {
                write!(f, "Spannungen nicht auswertbar: {reason}")
            }
        }
    }
}

/// Station input of the contour walk.
#[derive(Clone, Copy, Debug)]
pub struct WalkStation {
    /// Span position of the cut [m]
    pub y_m: f64,
    /// Profile chord T [m]
    pub chord_m: f64,
    /// x factor F (cos of the reference-axis sweep) [-]
    pub x_factor: f64,
}

/// Result of a contour walk.
#[derive(Clone, Debug)]
pub struct WalkResult {
    /// Segment stream (see the module doc); word 1 of the original =
    /// `segment_stream[0]`
    pub segment_stream: Vec<f64>,
    /// The contour of every segment record of the stream (openings and
    /// connectors included). Not in the original program.
    pub segment_paths: Vec<SegmentPath>,
    /// Integrator calls in order
    pub pieces: Vec<ContourPiece>,
    /// Accumulators at the end of the walk
    pub totals: Accumulators,
    /// Shear-flow integrals saved at every section end, slot 1.. (index 0
    /// placeholder)
    pub flow_snapshots: Vec<FlowIntegrals>,
    /// Mass centre [cm], radius of gyration [cm], mass per length [kg/m];
    /// mass centre and radius None for a completely massless section
    /// (0/0: not evaluable)
    pub mass_centre_x_cm: Option<f64>,
    pub mass_centre_y_cm: Option<f64>,
    pub radius_of_gyration_cm: Option<f64>,
    pub mass_kg_per_m: f64,
    /// E-weighted centroid [cm] and bending stiffnesses about it [N cm^2]:
    /// yy = SUM EA (y-ys)^2, xx = SUM EA (x-xs)^2, xy mixed
    pub centroid_x_cm: f64,
    pub centroid_y_cm: f64,
    pub bending_stiffness_yy_n_cm2: f64,
    pub bending_stiffness_xx_n_cm2: f64,
    pub bending_stiffness_xy_n_cm2: f64,
}

/// Intersection of the contour piece (x1,y1,th1)-(x2,y2,th2) with the line
/// x = `cut_x` (mode <= 0) or y = `cut_y` (mode > 0), arc-corrected. The
/// sign of `mode` +- 1 selects the direction in which the piece must cross.
/// Hit: the other coordinate, the angle at the cut and `mode` = 0. The
/// negated comparisons are deliberate: NaN (degenerate pieces) counts as "no
/// hit" like in the original (FCOM + JBE).
#[allow(clippy::too_many_arguments, clippy::neg_cmp_op_on_partial_ord)]
fn intersect(
    cut_x: &mut f64,
    x2: f64,
    x1: f64,
    cut_y: &mut f64,
    y2: f64,
    y1: f64,
    cut_angle: &mut f64,
    th2: f64,
    th1: f64,
    mode: &mut f64,
) {
    let fraction;
    if *mode <= 0.0 {
        let dx = x2 - x1;
        if !((*mode + 1.0) * dx > 0.0) {
            return;
        }
        fraction = (x2 - *cut_x) / dx;
        if !(fraction >= 0.0) {
            return;
        }
        let sin_mid = ((th2 + th1) * 0.5).sin();
        *cut_y = y2
            - (th2 - th1) * (*cut_x - x1) * fraction / (sin_mid * sin_mid * 2.0)
            - (y2 - y1) * fraction;
    } else {
        let dy = y2 - y1;
        if !((*mode - 1.0) * dy > 0.0) {
            return;
        }
        fraction = (y2 - *cut_y) / dy;
        if !(fraction >= 0.0) {
            return;
        }
        let cos_mid = ((th2 + th1) * 0.5).cos();
        *cut_x = (th2 - th1) * (*cut_y - y1) * fraction / (cos_mid * cos_mid * 2.0)
            - (x2 - x1) * fraction
            + x2;
    }
    *cut_angle = th2 - (th2 - th1) * fraction;
    *mode = 0.0;
}

/// One segment record of the segment stream, in stream word order.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StreamRecord {
    /// Laminate number (as a word)
    pub laminate: f64,
    /// Arc length of the segment on the reference line [cm]
    pub arc_length_cm: f64,
    /// Running static moments at the segment end (see
    /// [`FlowIntegrals::ea_y`]); `ea` < 0 marks the end of a zone group
    pub ea_y: f64,
    pub ea_x: f64,
    pub ea: f64,
    /// Start and end point [cm]: outer contour points for a skin segment,
    /// web centre line points between the inner skin faces for a web
    pub x1_cm: f64,
    pub y1_cm: f64,
    pub x2_cm: f64,
    pub y2_cm: f64,
}

impl StreamRecord {
    /// Words per record: laminate, arc length, ea_y, ea_x, ea, x1, y1, x2,
    /// y2 (record layout of the original stream, NOTES.md §10 "EMIT").
    pub const WORDS: usize = 9;
    /// Offset (0-based) of the `ea` word within a record; its sign is the
    /// group-end flag.
    pub const EA_WORD: usize = 4;

    /// Decode the record from its words.
    pub fn from_words(words: &[f64; Self::WORDS]) -> Self {
        StreamRecord {
            laminate: words[0],
            arc_length_cm: words[1],
            ea_y: words[2],
            ea_x: words[3],
            ea: words[4],
            x1_cm: words[5],
            y1_cm: words[6],
            x2_cm: words[7],
            y2_cm: words[8],
        }
    }
}

/// A contour point between the ends of a segment, with the same running
/// values as a [`StreamRecord`] has at the segment end.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PathPoint {
    /// Point of the outer contour [cm].
    pub x_cm: f64,
    pub y_cm: f64,
    /// Arc length from the segment start on the reference line [cm].
    pub arc_length_cm: f64,
    /// Running static moments ([`FlowIntegrals::ea_y`]).
    pub ea_y: f64,
    pub ea_x: f64,
    pub ea: f64,
}

/// The contour between the ends of a segment. Webs and connectors do not lie
/// on the contour: no points, arc length 0.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SegmentPath {
    /// Contour points between the ends, in contour order.
    pub points: Vec<PathPoint>,
    /// Arc length on the outer contour [cm]. That of the segment record is
    /// measured on the reference line inside the wall, while its end points
    /// lie on the contour: only this one belongs to their chord.
    pub contour_arc_cm: f64,
}

/// An entry of the work list: one finished contour section.
#[derive(Clone, Debug, Default)]
struct WorkEntry {
    /// Arc length [cm], negative = last section of a cell group
    signed_arc_cm: f64,
    laminate: i32,
    /// Running static moments at the section end
    ea_y: f64,
    ea_x: f64,
    ea: f64,
    /// Start and end point [cm]
    start: (f64, f64),
    end: (f64, f64),
    path: SegmentPath,
}

/// Work list and segment stream.
struct Work {
    /// Current point and start of the current section [cm]
    current: (f64, f64),
    start: (f64, f64),
    /// Entries 1..=count (index 0 placeholder)
    entries: Vec<WorkEntry>,
    count: usize,
    /// Stream words 1..=len (index 0 placeholder)
    stream: Vec<f64>,
    len: usize,
    /// The contour since `start`, and that of every stream record
    path: SegmentPath,
    paths: Vec<SegmentPath>,
}

impl Work {
    fn new() -> Work {
        Work {
            current: (0.0, 0.0),
            start: (0.0, 0.0),
            entries: vec![WorkEntry::default(); MAX_WORK_ENTRIES + 1],
            count: 0,
            stream: vec![0.0; MAX_STREAM_WORDS + 2],
            len: 0,
            path: SegmentPath::default(),
            paths: Vec::new(),
        }
    }

    fn put(&mut self, index: usize, value: f64) -> Result<(), WalkError> {
        *self
            .stream
            .get_mut(index)
            .ok_or(WalkError::StreamOverflow)? = value;
        Ok(())
    }

    /// Flip the sign of the `ea` word of the last record (group end).
    fn toggle_last_group_end(&mut self) {
        let ea_index = self.len - (StreamRecord::WORDS - 1 - StreamRecord::EA_WORD);
        self.stream[ea_index] = -self.stream[ea_index];
    }

    /// Move the sections since the last negative arc length (end of the
    /// previous group) from the work list to the stream; the last record is
    /// marked as group end.
    fn emit(&mut self) -> Result<(), WalkError> {
        let last_entry = self.count;
        while self.count > 0 {
            self.count -= 1;
            if self.count == 0 || self.entries[self.count].signed_arc_cm < 0.0 {
                break;
            }
        }
        for i in self.count + 1..=last_entry {
            let path = std::mem::take(&mut self.entries[i].path);
            let entry = self.entries[i].clone();
            self.len += 5;
            if self.len > MAX_STREAM_WORDS {
                return Err(WalkError::StreamOverflow);
            }
            let last_word = self.len;
            self.put(last_word - 4, entry.laminate as f64)?;
            self.put(last_word - 3, entry.signed_arc_cm.abs())?;
            self.put(last_word - 2, entry.ea_y)?;
            self.put(last_word - 1, entry.ea_x)?;
            self.put(last_word, entry.ea)?;
            self.len += 4;
            let last_word = self.len;
            self.put(last_word - 3, entry.start.0)?;
            self.put(last_word - 2, entry.start.1)?;
            self.put(last_word - 1, entry.end.0)?;
            self.put(last_word, entry.end.1)?;
            self.paths.push(path);
        }
        if self.len >= 4 {
            self.toggle_last_group_end();
        }
        Ok(())
    }
}

/// States of the walk (jump targets of the original).
#[derive(Clone, Copy, Debug, PartialEq)]
enum Step {
    /// Loop head: all points done?
    CheckEnd,
    /// Load profile point `point` (scaled to cm, angle with x factor)
    LoadPoint,
    /// Cut the piece at the boundary of the current EINT section
    CutAtBoundary,
    /// Cut the piece at the current web
    CutAtWeb,
    /// Lower web hit: close the cell in front of the web
    CloseWebCell,
    /// Load the x position of the current web (upper or lower side)
    LoadWebPosition,
    /// After loading the web position
    AfterWebPosition,
    /// Integrate up to the current point
    IntegrateToPoint,
    /// End of a contour section: push it to the work list
    EndSection,
    /// Start the next EINT section (laminate, boundary)
    StartSection,
    /// Connector across a jump of the reference line between sections
    BridgeReferenceJump,
    /// Set the boundary of the new section, check its order
    SetBoundary,
    /// The current point becomes the start of the next piece
    AdvanceStart,
    /// Next profile point
    NextPoint,
    /// Done
    Finish,
}

/// Contour walk of one station. Returns the shells homogenized during the
/// walk (LIVT thicknesses, in print order; also on error, the original
/// prints them before the error message) and the result.
pub fn walk(
    tab: &mut SectionTables,
    stn: &WalkStation,
    num: &NumParams,
) -> (
    Vec<(usize, HomogenizationReport)>,
    Result<WalkResult, WalkError>,
) {
    let mut homogenized = Vec::new();
    let result = walk_inner(tab, stn, num, &mut homogenized);
    (homogenized, result)
}

/// Place of a web on the upper or the lower side: percent of the chord and
/// distance [cm].
fn web_place(tab: &SectionTables, number: usize, upper: bool, y_m: f64) -> (f64, f64) {
    let (rel_pct, mut abs_cm) = if upper {
        (tab.web_upper_rel_pct[number], tab.web_upper_abs_cm[number])
    } else {
        (tab.web_lower_rel_pct[number], tab.web_lower_abs_cm[number])
    };
    if abs_cm.abs() >= WEB_LIVT_CODE {
        let livt_code = ifix(abs_cm / WEB_LIVT_CODE);
        abs_cm = tab.livt_value(livt_code.abs(), y_m);
        if livt_code < 0 {
            abs_cm = -abs_cm;
        }
    }
    (rel_pct, abs_cm)
}

/// Numbers of the webs from the leading to the trailing edge (one-based). The
/// walk cuts the cells in this order, whatever number a web has: a short web
/// ahead of the main spar can have the last number, so that the other webs keep
/// theirs over the whole span.
fn web_order(tab: &SectionTables, count: usize, y_m: f64, chord_m: f64) -> Vec<usize> {
    let middle = |number: &usize| {
        let x = |upper: bool| {
            let (rel_pct, abs_cm) = web_place(tab, *number, upper, y_m);
            rel_pct * chord_m + abs_cm
        };
        x(true) + x(false)
    };
    let mut order: Vec<usize> = (0..=count).collect();
    order[1..].sort_by(|a, b| middle(a).total_cmp(&middle(b)));
    order
}

#[allow(clippy::neg_cmp_op_on_partial_ord)]
fn walk_inner(
    tab: &mut SectionTables,
    stn: &WalkStation,
    num: &NumParams,
    homogenized: &mut Vec<(usize, HomogenizationReport)>,
) -> Result<WalkResult, WalkError> {
    let y_m = stn.y_m;
    let chord_m = stn.chord_m;
    let x_factor = stn.x_factor;
    let point_count = tab.profile_points as i32;
    if point_count < 2 {
        return Err(WalkError::Input("kein Profil (PROF) gelesen".into()));
    }
    let web_count = tab.web_count;
    if web_count < 0 || web_count as usize > MAX_WEBS {
        return Err(WalkError::Input(format!(
            "Stegzahl {web_count} ausserhalb 0..{MAX_WEBS}"
        )));
    }
    let web_order = web_order(tab, web_count as usize, y_m, chord_m);
    let mut acc = Accumulators::default();
    let mut pieces: Vec<ContourPiece> = Vec::new();
    let mut snapshots: Vec<FlowIntegrals> = vec![FlowIntegrals::default()];
    let mut done = [false; SCHA_POINTERS + 1];
    let mut work = Work::new();
    let connector = tab.connector_laminate;
    let (straight, eps) = (tab.straight_pieces, num.section_degenerate_piece_eps_cm);

    macro_rules! integrate {
        ($lam:expr, $x1:expr, $x2:expr, $y1:expr, $y2:expr, $th1:expr, $th2:expr, $on_ref:expr) => {{
            let piece = ContourPiece {
                laminate: $lam,
                x1_cm: $x1,
                x2_cm: $x2,
                y1_cm: $y1,
                y2_cm: $y2,
                angle1: $th1,
                angle2: $th2,
                on_reference_line: $on_ref,
            };
            pieces.push(piece);
            integrate_piece(&mut acc, &piece, &tab.laminates, straight, eps);
            if !piece.on_reference_line {
                let turn = if straight {
                    0.0
                } else {
                    piece.angle2 - piece.angle1
                };
                let chord = (piece.x2_cm - piece.x1_cm).hypot(piece.y2_cm - piece.y1_cm);
                work.path.contour_arc_cm += chord * (1.0 + turn * turn / 24.0);
            }
        }};
    }
    // End a contour section: push it to the work list. sign < 0 also ends
    // the cell group: the flow integrals are saved in snapshot slot
    // `*$counter + 1` and reset.
    macro_rules! push_section {
        ($sign:expr, $lam:expr, $counter:expr) => {{
            let sign_: f64 = $sign;
            work.count += 1;
            if work.count > MAX_WORK_ENTRIES {
                return Err(WalkError::WorkOverflow);
            }
            let entry_index = work.count;
            work.entries[entry_index] = WorkEntry {
                signed_arc_cm: sign_ * acc.arc_length_cm,
                laminate: $lam,
                ea_y: acc.flow.ea_y,
                ea_x: acc.flow.ea_x,
                ea: acc.flow.ea,
                start: work.start,
                end: work.current,
                path: std::mem::take(&mut work.path),
            };
            work.start = work.current;
            acc.arc_length_cm = 0.0;
            if !(sign_ > 0.0) {
                let counter: &mut usize = $counter;
                *counter += 1;
                if snapshots.len() <= *counter {
                    snapshots.resize(*counter + 1, FlowIntegrals::default());
                }
                snapshots[*counter] = acc.flow;
                acc.reset_flows();
            }
        }};
    }
    // Homogenize a shell with LIVT thicknesses, once per station
    macro_rules! homogenize_once {
        ($lam:expr) => {{
            let lam_idx: i32 = $lam;
            if lam_idx >= 1
                && (lam_idx as usize) < SCHA_POINTERS
                && !done[lam_idx as usize]
                && tab.shell_has_livt(lam_idx)
            {
                done[lam_idx as usize] = true;
                let report = tab.homogenize(lam_idx, y_m, num);
                homogenized.push((lam_idx as usize, report));
            }
        }};
    }
    macro_rules! laminate_index {
        ($l:expr) => {{
            let lam_idx: i32 = $l;
            if lam_idx.unsigned_abs() as usize >= tab.laminates.thickness_mm.len() {
                return Err(WalkError::Input(format!(
                    "Laminat-Nr. {lam_idx} ausserhalb 1..21"
                )));
            }
            lam_idx.unsigned_abs() as usize
        }};
    }

    // ---- initialisation ----
    let mut section: i32 = 0; // current EINT section
    let mut web: i32 = if web_count == 0 { 1 } else { web_count }; // current web
    let mut web_phase: f64 = PHASE_UPPER;
    // result of the boundary search (0 = boundary hit on this piece)
    let mut boundary_status: f64 = web_phase;
    // a section boundary inside the last contour piece (not at its end)
    let mut split_final = false;
    let mut snapshot_count: usize = 0;
    // reference-line depth [cm] of the previous and the current section
    let mut prev_ref_offset: f64 = 0.0;
    // data of the upper web hits per web: cell area, hit x, inner-surface y,
    // reference-line point
    let mut upper_ref_y = [0.0f64; MAX_WEBS + 1];
    let mut upper_ref_x = [0.0f64; MAX_WEBS + 1];
    let mut upper_hit_x = [0.0f64; MAX_WEBS + 1];
    let mut upper_inner_y = [0.0f64; MAX_WEBS + 1];
    let mut upper_cell_area = [0.0f64; MAX_WEBS + 1];
    work.start = (
        (x_factor * tab.profile_x_pct[1]) * chord_m,
        tab.profile_y_pct[1] * chord_m,
    );
    work.current = work.start;
    acc.reset_flows();
    let mut point: i32 = 1;

    // current point (x, y [cm], normal angle [rad])
    let (mut pt_x, mut pt_y, mut pt_angle) = (0.0f64, 0.0f64, 0.0f64);
    // start of the current piece
    let (mut from_x, mut from_y, mut from_angle) = (0.0f64, 0.0f64, 0.0f64);
    // intersection point and angle
    let (mut hit_x, mut hit_y, mut hit_angle) = (0.0f64, 0.0f64, 0.0f64);
    let mut search_mode: f64;
    // search mode and position of the current/previous section boundary
    let (mut boundary_mode, mut boundary_pos, mut prev_boundary_pos, mut prev_boundary_mode) =
        (0.0f64, 0.0f64, 0.0f64, 0.0f64);
    // EINT words of the current section: absolute position, mode word
    let (mut section_abs_pos, mut section_mode_word, mut ref_offset) = (0.0f64, 0.0f64, 0.0f64);
    let mut section_laminate: i32 = 0;
    // normal direction at the end of the previous section
    let (mut end_cos, mut end_sin) = (0.0f64, 0.0f64);
    // web position: absolute [cm] and relative [% chord]
    let (mut web_abs_cm, mut web_rel_pct) = (0.0f64, 0.0f64);
    // web hit: reference-line point and inner-surface y
    let (mut hit_ref_x, mut hit_inner_y, mut hit_ref_y) = (0.0f64, 0.0f64, 0.0f64);
    let mut steps: u64 = 0;

    let mut step = Step::CheckEnd;
    loop {
        steps += 1;
        if steps > MAX_STEPS {
            return Err(WalkError::NoProgress { point });
        }
        match step {
            Step::CheckEnd => {
                step = if point > point_count {
                    Step::Finish
                } else {
                    Step::LoadPoint
                };
            }
            Step::LoadPoint => {
                let point_idx = point as usize;
                pt_x = (tab.profile_x_pct[point_idx] * x_factor) * chord_m;
                pt_y = tab.profile_y_pct[point_idx] * chord_m;
                pt_angle = tab.profile_normal_angle[point_idx];
                if x_factor != 1.0 {
                    pt_angle = (x_factor * pt_angle.sin()).atan2(pt_angle.cos());
                }
                step = if point == 1 {
                    Step::LoadWebPosition
                } else {
                    Step::CutAtBoundary
                };
            }
            Step::CutAtBoundary => {
                search_mode = boundary_mode;
                hit_x = boundary_pos;
                hit_y = hit_x;
                intersect(
                    &mut hit_x,
                    pt_x,
                    from_x,
                    &mut hit_y,
                    pt_y,
                    from_y,
                    &mut hit_angle,
                    pt_angle,
                    from_angle,
                    &mut search_mode,
                );
                boundary_status = search_mode;
                if search_mode == 0.0 {
                    work.current = (hit_x, hit_y);
                    pt_x = hit_x;
                    pt_y = hit_y;
                    pt_angle = hit_angle;
                }
                step = Step::CutAtWeb;
            }
            Step::CutAtWeb => {
                if web > web_count {
                    step = Step::IntegrateToPoint;
                    continue;
                }
                search_mode = web_phase;
                hit_x = ((chord_m * web_rel_pct) + web_abs_cm) * x_factor;
                intersect(
                    &mut hit_x,
                    pt_x,
                    from_x,
                    &mut hit_y,
                    pt_y,
                    from_y,
                    &mut hit_angle,
                    pt_angle,
                    from_angle,
                    &mut search_mode,
                );
                if search_mode != 0.0 {
                    step = Step::IntegrateToPoint;
                    continue;
                }
                // web hit at (hit_x, hit_y), angle hit_angle
                let lam_idx = laminate_index!(section_laminate);
                let sin_hit = hit_angle.sin();
                hit_inner_y = tab.laminates.thickness_mm[lam_idx] / (sin_hit * MM_PER_CM) + hit_y;
                hit_ref_y = tab.laminates.reference_depth_mm[lam_idx] * sin_hit / MM_PER_CM + hit_y;
                hit_ref_x =
                    tab.laminates.reference_depth_mm[lam_idx] * hit_angle.cos() / MM_PER_CM + hit_x;
                integrate!(
                    section_laminate,
                    from_x,
                    hit_x,
                    from_y,
                    hit_y,
                    from_angle,
                    hit_angle,
                    false
                );
                from_x = hit_x;
                from_y = hit_y;
                from_angle = hit_angle;
                let save = work.current;
                work.current = (hit_x, hit_y);
                push_section!(-1.0, section_laminate, &mut snapshot_count);
                work.current = save;
                if web_phase > -1.0 {
                    step = Step::CloseWebCell;
                    continue;
                }
                let web_idx = web as usize;
                upper_cell_area[web_idx] = acc.cell_area_cm2;
                upper_hit_x[web_idx] = hit_x;
                upper_ref_x[web_idx] = hit_ref_x;
                upper_inner_y[web_idx] = hit_inner_y;
                upper_ref_y[web_idx] = hit_ref_y;
                web -= 1;
                if web == 0 {
                    web = 1;
                    web_phase = PHASE_LOWER;
                }
                step = Step::LoadWebPosition;
            }
            Step::CloseWebCell => {
                let web_idx = web as usize;
                // area of the cell in front of the web: enclosed area minus
                // the trapezoid under the web
                let web_cell_area = (acc.cell_area_cm2
                    - ((upper_inner_y[web_idx] + hit_inner_y) * (upper_hit_x[web_idx] - hit_x))
                        * 0.5)
                    - upper_cell_area[web_idx];
                acc.cell_area_cm2 -= web_cell_area;
                work.len += 1;
                work.put(work.len, -web_cell_area)?;
                work.emit()?;
                acc.arc_length_cm = 0.0;
                let (up_x, up_inner_y, up_ref_y, up_ref_x) = (
                    upper_hit_x[web_idx],
                    upper_inner_y[web_idx],
                    upper_ref_y[web_idx],
                    upper_ref_x[web_idx],
                );
                let web_lam_signed = nint(tab.web_laminate[web_order[web_idx]]);
                let web_lam = web_lam_signed.abs();
                laminate_index!(web_lam);
                homogenize_once!(web_lam);
                let (saved_start, saved_current) = (work.start, work.current);
                work.start = (hit_x, hit_inner_y);
                work.current = ((up_x + hit_x) / 2.0, (up_inner_y + hit_inner_y) / 2.0);
                let mut web_angle = (up_x - hit_x).atan2(hit_inner_y - up_inner_y);
                if web_lam_signed < 0 {
                    web_angle -= PI;
                }
                let mid_x = (up_x + hit_x) / 2.0;
                let mid_y = (up_inner_y + hit_inner_y) / 2.0;
                let lower_link_angle = (hit_x - hit_ref_x).atan2(hit_ref_y - hit_inner_y);
                // negative laminate: web pieces do not count to the cell area
                let web_piece_lam = -web_lam;
                integrate!(
                    web_piece_lam,
                    hit_ref_x,
                    hit_x,
                    hit_ref_y,
                    hit_inner_y,
                    lower_link_angle,
                    lower_link_angle,
                    true
                );
                integrate!(
                    web_piece_lam,
                    hit_x,
                    mid_x,
                    hit_inner_y,
                    mid_y,
                    web_angle,
                    web_angle,
                    true
                );
                let mut local = 0usize;
                push_section!(1.0, web_lam, &mut local);
                work.current = (up_x, up_inner_y);
                integrate!(
                    web_piece_lam,
                    mid_x,
                    up_x,
                    mid_y,
                    up_inner_y,
                    web_angle,
                    web_angle,
                    true
                );
                let upper_link_angle = (up_ref_x - up_x).atan2(up_inner_y - up_ref_y);
                integrate!(
                    web_piece_lam,
                    up_x,
                    up_ref_x,
                    up_inner_y,
                    up_ref_y,
                    upper_link_angle,
                    upper_link_angle,
                    true
                );
                push_section!(-1.0, web_lam, &mut snapshot_count);
                work.start = saved_start;
                work.current = saved_current;
                work.emit()?;
                if web != 1 {
                    work.emit()?;
                    work.len += 2;
                    work.put(work.len - 1, (web - 1) as f64)?;
                    work.put(work.len, -2.0)?;
                }
                web += 1;
                step = if web_count >= web {
                    Step::LoadWebPosition
                } else {
                    Step::IntegrateToPoint
                };
            }
            Step::LoadWebPosition => {
                if web_count != 0 {
                    let number = web_order[web as usize];
                    (web_rel_pct, web_abs_cm) = web_place(tab, number, web_phase < -1.0, y_m);
                }
                step = Step::AfterWebPosition;
            }
            Step::AfterWebPosition => {
                step = if point == 1 {
                    Step::StartSection
                } else {
                    Step::CutAtWeb
                };
            }
            Step::IntegrateToPoint => {
                integrate!(
                    section_laminate,
                    from_x,
                    pt_x,
                    from_y,
                    pt_y,
                    from_angle,
                    pt_angle,
                    false
                );
                if point == point_count {
                    work.current = (pt_x, pt_y);
                    // a boundary inside the last piece, before the contour
                    // end (extension of the port: a cap or an opening edge
                    // near the right end of the axis): the rest of the
                    // piece belongs to the next sections. A boundary at the
                    // end (every deck of the original) ends the walk.
                    let end_x = (tab.profile_x_pct[point_count as usize] * x_factor) * chord_m;
                    let end_y = tab.profile_y_pct[point_count as usize] * chord_m;
                    split_final = boundary_status == 0.0
                        && (pt_x - end_x).hypot(pt_y - end_y) > FINAL_BOUNDARY_TOLERANCE_CM;
                } else if boundary_status != 0.0 {
                    work.path.points.push(PathPoint {
                        x_cm: pt_x,
                        y_cm: pt_y,
                        arc_length_cm: acc.arc_length_cm,
                        ea_y: acc.flow.ea_y,
                        ea_x: acc.flow.ea_x,
                        ea: acc.flow.ea,
                    });
                    step = Step::AdvanceStart;
                    continue;
                }
                step = Step::EndSection;
            }
            Step::EndSection => {
                let mut local = 0usize;
                push_section!(1.0, section_laminate, &mut local);
                prev_ref_offset = ref_offset;
                ref_offset = 0.0;
                end_cos = pt_angle.cos();
                end_sin = pt_angle.sin();
                step = if point == point_count && !split_final {
                    Step::BridgeReferenceJump
                } else {
                    Step::StartSection
                };
            }
            Step::StartSection => {
                section += 1;
                let section_idx = section as usize;
                if section_idx >= tab.eint_pos_abs_cm.len() {
                    return Err(WalkError::Boundary { section, point });
                }
                section_abs_pos = tab.eint_pos_abs_cm[section_idx];
                section_mode_word = tab.eint_search_mode[section_idx];
                section_laminate = ifix(tab.eint_laminate[section_idx]);
                let lam_idx = laminate_index!(section_laminate);
                homogenize_once!(section_laminate);
                ref_offset = tab.laminates.reference_depth_mm[lam_idx] / MM_PER_CM;
                step = Step::BridgeReferenceJump;
            }
            Step::BridgeReferenceJump => {
                if (prev_ref_offset - ref_offset).abs() >= num.section_connector_jump_eps_cm {
                    if section == 1 {
                        end_cos = pt_angle.cos();
                        end_sin = pt_angle.sin();
                    }
                    let jump_sign = sign(1.0, ref_offset - prev_ref_offset);
                    let link_angle = (PI * jump_sign) / 2.0 + pt_angle;
                    let link_from_x = end_cos * prev_ref_offset + pt_x;
                    let link_from_y = end_sin * prev_ref_offset + pt_y;
                    let link_to_x = end_cos * ref_offset + pt_x;
                    let link_to_y = end_sin * ref_offset + pt_y;
                    integrate!(
                        connector,
                        link_from_x,
                        link_to_x,
                        link_from_y,
                        link_to_y,
                        link_angle,
                        link_angle,
                        true
                    );
                    let mut local = 0usize;
                    push_section!(1.0, connector, &mut local);
                }
                step = Step::SetBoundary;
            }
            Step::SetBoundary => {
                if point == point_count && !split_final {
                    step = Step::NextPoint;
                    continue;
                }
                if section != 1 {
                    prev_boundary_mode = boundary_mode;
                }
                boundary_mode = section_mode_word.abs() - MODE_OFFSET;
                if section_mode_word <= 0.0 {
                    let livt_nr = ifix(section_abs_pos.abs());
                    section_abs_pos = sign(tab.livt_value(livt_nr, y_m), section_abs_pos);
                }
                if section != 1 {
                    prev_boundary_pos = boundary_pos;
                }
                boundary_pos = tab.eint_pos_rel_pct[section as usize] * chord_m + section_abs_pos;
                if boundary_mode < 0.0 {
                    boundary_pos *= x_factor;
                }
                if section == 1 || prev_boundary_mode != boundary_mode {
                    step = Step::AdvanceStart;
                    continue;
                }
                if boundary_mode < 0.0
                    && (boundary_pos - prev_boundary_pos) * (boundary_mode + 1.0) > 0.0
                {
                    step = Step::AdvanceStart;
                    continue;
                }
                if boundary_mode > 0.0
                    && (boundary_pos - prev_boundary_pos) * (boundary_mode - 1.0) > 0.0
                {
                    step = Step::AdvanceStart;
                    continue;
                }
                return Err(WalkError::Boundary { section, point });
            }
            Step::AdvanceStart => {
                from_x = pt_x;
                from_y = pt_y;
                from_angle = pt_angle;
                step = if boundary_status == 0.0 {
                    Step::LoadPoint
                } else {
                    Step::NextPoint
                };
            }
            Step::NextPoint => {
                point += 1;
                step = Step::CheckEnd;
            }
            Step::Finish => break,
        }
    }

    // ---- completion ----
    work.len += 1;
    work.put(work.len, -acc.cell_area_cm2)?;
    work.emit()?;
    snapshot_count += 1;
    if snapshots.len() <= snapshot_count {
        snapshots.resize(snapshot_count + 1, FlowIntegrals::default());
    }
    snapshots[snapshot_count] = acc.flow;
    if web_count != 0 {
        // the last (front) cell group continues the first one: add the
        // final static moments to the open sections of the first group
        let mut i = 0usize;
        loop {
            i += 1;
            if i > MAX_WORK_ENTRIES {
                return Err(WalkError::WorkOverflow);
            }
            let entry = &mut work.entries[i];
            entry.ea_y += acc.flow.ea_y;
            entry.ea_x += acc.flow.ea_x;
            entry.ea += acc.flow.ea;
            for point in &mut entry.path.points {
                point.ea_y += acc.flow.ea_y;
                point.ea_x += acc.flow.ea_x;
                point.ea += acc.flow.ea;
            }
            if entry.signed_arc_cm < 0.0 {
                break;
            }
        }
        work.toggle_last_group_end();
        work.emit()?;
        work.len += 2;
        work.put(work.len - 1, (web - 1) as f64)?;
        work.put(work.len, -2.0)?;
    }
    let mass_g_per_cm = acc.mass_g_per_cm;
    // a completely massless section (every shell of density 0) has no
    // mass centre and no radius of gyration (0/0)
    let mass_centre = (mass_g_per_cm > 0.0).then(|| {
        (
            acc.mass_moment_x_g / mass_g_per_cm,
            acc.mass_moment_y_g / mass_g_per_cm,
        )
    });
    let mut radius_of_gyration_cm = None;
    if let Some((mass_centre_x_cm, mass_centre_y_cm)) = mass_centre {
        // parallel-axis theorem: inertia about the mass centre
        acc.mass_inertia_origin_g_cm -= (mass_centre_x_cm * mass_centre_x_cm
            + mass_centre_y_cm * mass_centre_y_cm)
            * mass_g_per_cm;
        radius_of_gyration_cm = Some((acc.mass_inertia_origin_g_cm / mass_g_per_cm).sqrt());
    }
    let (mass_centre_x_cm, mass_centre_y_cm) = (mass_centre.map(|c| c.0), mass_centre.map(|c| c.1));
    let mass_kg_per_m = mass_g_per_cm * crate::consts::KG_PER_M_PER_G_PER_CM;
    let ea = acc.axial_stiffness_n;
    let centroid_x_cm = acc.ea_x_n_cm / ea;
    let centroid_y_cm = acc.ea_y_n_cm / ea;
    // Steiner terms: about the centroid
    let bending_stiffness_yy_n_cm2 =
        -(((acc.ea_y_n_cm / ea) * ea) * centroid_y_cm) + acc.ea_yy_origin_n_cm2;
    let bending_stiffness_xx_n_cm2 =
        -((ea * centroid_x_cm) * centroid_x_cm) + acc.ea_xx_origin_n_cm2;
    let bending_stiffness_xy_n_cm2 =
        -((ea * centroid_x_cm) * centroid_y_cm) + acc.ea_xy_origin_n_cm2;
    work.len += 1;
    work.put(work.len, -1.0)?;
    let segment_stream = work.stream[1..=work.len].to_vec();
    Ok(WalkResult {
        segment_stream,
        segment_paths: work.paths,
        pieces,
        totals: acc,
        flow_snapshots: snapshots,
        mass_centre_x_cm,
        mass_centre_y_cm,
        radius_of_gyration_cm,
        mass_kg_per_m,
        centroid_x_cm,
        centroid_y_cm,
        bending_stiffness_yy_n_cm2,
        bending_stiffness_xx_n_cm2,
        bending_stiffness_xy_n_cm2,
    })
}
