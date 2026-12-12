//! Fuselage: load-case card RULA and cross-section card RUMP, ported from
//! the original program (manual Wilser p. 21/22).
//!
//! * RULA: per card two load cases -- vertical (F_V at x_FV) and horizontal
//!   (F_H at x_FH with torsion moment M_D) -- at the fuselage cuts x_i:
//!   Q = F, MB = +-(x_F - x_i) F, MD. The first RULA card also reads the
//!   half fuselage width a(x) (planform of the cross-section part) and the
//!   cut positions x_i.
//! * RUPL (extension of the card format, not in the original program):
//!   point loads of the next RULA card at fuselage stations x_P, acting on
//!   the cuts between the load and the clamp (docs/CARDS.md "Extension:
//!   fuselage point loads (RUPL)").
//! * RUMP: contour y = a (1 + sigma) cos phi, z = b (1 + sigma) sin phi,
//!   sigma = (s/s_e - 1) sin^2 2phi, s_e = sqrt((a^2 + b^2)/2), below b', s';
//!   then the section run twice: vertical and horizontal (superposed with
//!   the row ratios of the vertical run per load-case pair).

use super::cards::{scan_option_at, SectionReader, DATA_COL};
pub use super::station_input::CutoutBay;
use super::station_input::{
    station_with_mode, CutLoads, Planform, SectionLoads, SectionMode, StationCut, StationInput,
};
use super::tables::{ifix, MAX_PROFILE_POINTS};
pub use super::window_bay::WindowBay;
use super::{solve_station, SectionStation};
use crate::consts::PI;
use crate::input::dlff::{DiagKind, DlffReader, Severity};
use crate::input::dlff::{CARD_COLUMNS, MAX_WORDS_PER_SET};
use crate::params::Params;

/// RULA: first data column (1-based) of the load set (card layout of the
/// original, manual Wilser p. 21).
pub const RULA_COL: usize = 41;
/// RULA: byte range (0-based) of the load-case title, columns 6..40.
pub(crate) const RULA_TITLE_COLS: std::ops::Range<usize> = 5..40;
/// RUPL: first data column (1-based) of the set x F_V F_H M_D x_E (as
/// PKTL; extension of the card format).
pub const RUPL_COL: usize = 6;
/// RUPL: number of words of the set: x, F_V, F_H, M_D, x_E (all
/// required: the clamp side x_E gives the free side of every cut).
pub const RUPL_WORDS: usize = 5;
/// RUMP: first data column (1-based) of the set x_R a b s b' s'.
pub const RUMP_COL: usize = 7;
/// Contour points without a `*P` set: n = 37 of the original
/// program, i.e. a 10 deg angle step.
pub const RUMP_DEFAULT_POINTS: usize = 37;
/// Smallest accepted number of contour points (`*P` set). Chosen by the
/// port (the original does not check): with fewer points the contour has
/// no point per quadrant (quarter index n/4) and encloses no usable area.
/// The limit is named in the rejection diagnostic.
pub(crate) const RUMP_MIN_POINTS: usize = 5;
/// Contour x, y in % of the chord 2a: the extreme fibre x = +-a lies at
/// +-50 % (factor 50 of the original contour formula).
const HALF_WIDTH_PCT: f64 = 50.0;
/// Tolerance [m] of the station search x_k - tol <= x_R, value of the
/// original program. Absorbs the card rounding of x_R against
/// the RULA cut positions; too small -> an x_R typed equal to a cut can
/// select the previous station, too large -> a cut just above x_R would
/// be taken.
const STATION_TOL_M: f64 = 1e-5;
/// Profile name in the cross-section buffer (printed in the listing as in
/// the original).
pub const RUMP_PROFILE_NAME: &str = "RUMPF ";

/// State of the fuselage loads (same layout as for the wing).
#[derive(Clone, Debug, Default)]
pub struct Fuselage {
    /// Cut loads at x_i (station "y" = x [m]); load cases 1..nlc
    pub loads: SectionLoads,
    /// Half fuselage width a(x) as planform (chord)
    pub planform: Planform,
    /// Load-case counter
    pub load_case_count: usize,
    /// First RULA card read (only STRT clears it)
    started: bool,
    /// Load point max(x_FV, x_FH) of the last RULA card [m]: end coordinate
    /// of TOTAL MASS in the fuselage summary
    pub load_point_x_m: f64,
    /// Cross-section store of the RUMP stations (original: the same fields
    /// as the wing; here separate, cleared with a new fuselage geometry)
    pub store: super::summary::StationStore,
    /// Force unit: g (kp) or 1 (` N` on the first RULA line)
    force_unit: f64,
    /// RUPL point loads waiting for the next RULA card
    pending_point_loads: Vec<FuselagePointLoad>,
}

/// A point load of a RUPL card (extension of the card format): LIMIT load
/// in newton, whatever the force unit of the RULA cards.
#[derive(Clone, Debug, PartialEq)]
pub struct FuselagePointLoad {
    /// 1-based deck line of the RUPL card.
    pub line: usize,
    /// Fuselage station of the load x_P [m].
    pub x_m: f64,
    /// Vertical force [N], up positive like F_V (vertical load case).
    pub vertical_force_n: f64,
    /// Horizontal force [N], sign of F_H (horizontal load case).
    pub horizontal_force_n: f64,
    /// Torsion moment [N m], sign of M_D (horizontal load case).
    pub torsion_moment_n_m: f64,
    /// Clamp side x_E [m]: the load acts on every cut x_i between x_P and
    /// x_E (both inclusive within the station tolerance).
    pub clamp_x_m: f64,
}

impl FuselagePointLoad {
    /// The cut at x lies between the load and the clamp, i.e. the load is
    /// on the free side of the cut (a load at the cut belongs to it).
    pub fn acts_on(&self, x: f64) -> bool {
        let (lo, hi) = if self.x_m <= self.clamp_x_m {
            (self.x_m, self.clamp_x_m)
        } else {
            (self.clamp_x_m, self.x_m)
        };
        x >= lo - STATION_TOL_M && x <= hi + STATION_TOL_M
    }
}

/// A RULA card as read (print line).
#[derive(Clone, Debug, PartialEq)]
pub struct RulaCard {
    pub line: usize,
    /// Load-case numbers (vertical, horizontal)
    pub load_case_vertical: usize,
    pub load_case_horizontal: usize,
    pub title: String,
    /// Forces [N], moment [N m], load points [m]
    pub force_vertical_n: f64,
    pub force_vertical_x_m: f64,
    pub force_horizontal_n: f64,
    pub force_horizontal_x_m: f64,
    pub torsion_moment_n_m: f64,
    /// First card: print the header
    pub first: bool,
    /// RUPL point loads taken by this card (empty without RUPL cards).
    pub point_loads: Vec<FuselagePointLoad>,
}

impl Fuselage {
    /// UMR: the next RULA card is the first again (DEFECTS F13: the
    /// original resets the flag only in STRT, a second fuselage run after
    /// UMR appends its load cases to the old ones).
    pub fn reset(&mut self) {
        *self = Fuselage::default();
    }

    /// STRT: the next RULA card reads fuselage width and stations again and
    /// counts the load cases from 1.
    pub fn restart(&mut self) {
        self.started = false;
    }

    /// RUPL -- point load of the next RULA card (extension of the card
    /// format; the original program has no fuselage point loads). One DLFF
    /// set from column 6: x [m], F_V [N], F_H [N], M_D [N m], x_E [m].
    /// Several RUPL cards add up; the next RULA card takes them all.
    pub fn card_rupl(&mut self, rd: &mut DlffReader) {
        let line = rd.line_number;
        let mut words = [0.0f64; RUPL_WORDS + 1];
        let count = rd.read_set_signed(RUPL_COL, &mut words, RUPL_WORDS + 1);
        let why = if count < 0 {
            Some("ungueltiges Zeichen in den Daten".to_string())
        } else if count as usize != RUPL_WORDS {
            Some(format!(
                "{count} Worte (erwartet {RUPL_WORDS}: x F_V F_H M_D x_E)"
            ))
        } else {
            None
        };
        if let Some(why) = why {
            let message = format!("RUPL verworfen: {why}: {}", rd.line_text());
            rd.add_diagnostic(Severity::Error, DiagKind::CardRejected, message);
            return;
        }
        self.pending_point_loads.push(FuselagePointLoad {
            line,
            x_m: words[0],
            vertical_force_n: words[1],
            horizontal_force_n: words[2],
            torsion_moment_n_m: words[3],
            clamp_x_m: words[4],
        });
    }

    /// Discard RUPL loads that no RULA card took; returns their number.
    pub fn discard_pending_point_loads(&mut self) -> usize {
        let count = self.pending_point_loads.len();
        self.pending_point_loads.clear();
        count
    }

    /// RULA card.
    pub fn card_rula(&mut self, rd: &mut DlffReader, prm: &Params) -> Option<RulaCard> {
        let title: String = rd.line[RULA_TITLE_COLS]
            .iter()
            .map(|&b| b as char)
            .collect();
        let card_line = rd.line_number;
        let mut words = [0.0f64; MAX_WORDS_PER_SET];
        let word_count = rd.read_set_signed(RULA_COL, &mut words, MAX_WORDS_PER_SET);
        let first = !self.started;
        // RUPL loads belong to this card, also when it is rejected
        let point_loads = std::mem::take(&mut self.pending_point_loads);
        if word_count < 0 {
            rula_error(rd, "Lastsatz fehlerhaft");
            return None;
        }
        if first {
            // 2nd set: (x, a) half fuselage width -> planform (leading-edge
            // set empty, no ellipse)
            let mut planform_words = [0.0f64; MAX_WORDS_PER_SET];
            let planform_word_count = rd.read_set_signed(0, &mut planform_words, MAX_WORDS_PER_SET);
            if planform_word_count <= 0 {
                rula_error(rd, "erste RULA-Karte ohne Rumpf-Draufsicht a(x)");
                return None;
            }
            let planform_pairs = &planform_words[..planform_word_count as usize];
            // 3rd set: cut positions x_i; empty -> the x values of a(x)
            let mut cut_words = [0.0f64; MAX_WORDS_PER_SET];
            let cut_word_count = rd.read_set_signed(0, &mut cut_words, MAX_WORDS_PER_SET);
            let cut_positions_m: Vec<f64> = if cut_word_count > 0 {
                cut_words[..cut_word_count as usize].to_vec()
            } else {
                planform_pairs.iter().step_by(2).copied().collect()
            };
            self.planform = Planform::from_umr(
                planform_pairs
                    .get(..planform_pairs.len() - planform_pairs.len() % 2)
                    .unwrap_or(&[]),
                &[],
            );
            self.planform.ellipse_length_m = 0.0;
            self.loads.reset();
            self.store.reset();
            self.loads.y_m = std::iter::once(0.0)
                .chain(cut_positions_m.iter().copied())
                .collect();
            self.loads.x_factor = vec![1.0; cut_positions_m.len() + 1];
            // ` N` in the current line -> Newton (manual: "anywhere after the
            // data"). The original searches from column 1, i.e. also in the
            // title (DEFECTS F14: "Last Nase" switches to N); here from
            // column 41 while the line is still the card line.
            let from = if rd.line_number == card_line {
                RULA_COL - 1
            } else {
                0
            };
            self.force_unit = if rd.line[from..CARD_COLUMNS].windows(2).any(|p| p == b" N") {
                1.0
            } else {
                prm.model.gravity_m_per_s2
            };
            self.load_case_count = 0;
            self.started = true;
        }
        if word_count < 4 {
            rd.add_diagnostic(
                Severity::Warning,
                DiagKind::Message,
                format!("RULA: nur {word_count} Worte (F_V F_H M_D x_FV [x_FH]) -- fehlende Werte = 0 (Original: Altwerte)"),
            );
        }
        let unit = self.force_unit;
        let (fv, fh, md, x_fv) = (words[0] * unit, words[1] * unit, words[2] * unit, words[3]);
        let x_fh = if word_count >= 5 { words[4] } else { x_fv };
        self.load_point_x_m = x_fv.max(x_fh);
        let nst = self.loads.station_count();
        let lc0 = self.load_case_count + 1;
        // j = 0 vertical, j = 1 horizontal
        for (j, (f, xf, mdj)) in [(fv, x_fv, 0.0), (fh, x_fh, md)].into_iter().enumerate() {
            self.load_case_count += 1;
            let sgn = 1.0 - 2.0 * j as f64;
            let sta: Vec<StationCut> = (1..=nst)
                .map(|i| {
                    let x = self.loads.y_m[i];
                    let mut loads = CutLoads {
                        shear_force_n: f,
                        bending_moment_n_m: (xf - x) * sgn * f,
                        torsion_moment_n_m: mdj,
                    };
                    // RUPL: the loads on the free side of the cut, with
                    // the moment rule of the RULA resultant
                    for load in point_loads.iter().filter(|p| p.acts_on(x)) {
                        let (force, torsion) = if j == 0 {
                            (load.vertical_force_n, 0.0)
                        } else {
                            (load.horizontal_force_n, load.torsion_moment_n_m)
                        };
                        loads.shear_force_n += force;
                        loads.bending_moment_n_m += (load.x_m - x) * sgn * force;
                        loads.torsion_moment_n_m += torsion;
                    }
                    StationCut {
                        y_m: x,
                        x_factor: 1.0,
                        loads,
                    }
                })
                .collect();
            self.loads.record(self.load_case_count, &sta);
        }
        Some(RulaCard {
            line: card_line,
            load_case_vertical: lc0,
            load_case_horizontal: lc0 + 1,
            title,
            force_vertical_n: fv,
            force_vertical_x_m: x_fv,
            force_horizontal_n: fh,
            force_horizontal_x_m: x_fh,
            torsion_moment_n_m: md,
            first,
            point_loads,
        })
    }
}

fn rula_error(rd: &mut DlffReader, why: &str) {
    rd.add_diagnostic(
        Severity::Error,
        DiagKind::CardRejected,
        format!("RULA ERROR: {why} -- Karte uebergangen"),
    );
}

/// A RUMP card.
#[derive(Clone, Debug, PartialEq)]
pub struct RumpCard {
    pub line: usize,
    /// x_R [m]
    pub x_m: f64,
    /// a from the card (not used; a(x) comes from the RULA planform) [m]
    pub half_width_card_m: f64,
    /// Upper half height b and shape parameter s [m]
    pub height_upper_m: f64,
    pub shape_upper_m: f64,
    /// Lower half height b' and shape parameter s' [m]
    pub height_lower_m: f64,
    pub shape_lower_m: f64,
    /// Contour points (37 or the 3rd word of the `*P` set)
    pub point_count: usize,
    /// s' < 0: print the summaries, then continue
    pub print_summaries: bool,
    /// Floor depth below the axis [m] (7th word, extension of the card
    /// format): the contour below it is replaced by a straight floor
    /// (the wing-box upper surface under the fuselage shell). None: the
    /// full contour.
    pub floor_depth_m: Option<f64>,
    /// Cutout bay (8th and 9th word: lever arm from the bay middle and
    /// bay length [m], extension of the card format; the 7th word is then
    /// the floor depth or 0 for none): an open section carries its
    /// torsion by the side-wall couple. None: Saint-Venant torsion.
    pub cutout_bay: Option<CutoutBay>,
    /// Window row (words 10 to 15, extension): the side openings leave a
    /// lower shell and a roof joined by the posts (docs/CARDS.md "Window
    /// bay"); None: without.
    pub window_bay: Option<WindowBay>,
}

/// Contour (x %, y %, normal angle rad) of the fuselage card. x = 50 (1 +
/// sigma) cos phi, y = 50 b (1 + sigma) sin phi / a, point 1 at phi = 0
/// (x = +50 %), around the top (b, s) up to point n/2, then b', s'.
pub fn contour(n: usize, a: f64, b: f64, s: f64, b_lo: f64, s_lo: f64) -> Vec<(f64, f64, f64)> {
    contour_step(n, 2.0 * PI / (n as f64 - 1.0), a, b, s, b_lo, s_lo)
}

/// [`contour`] with a given angle step (tests: the original computes
/// 2 pi/(n-1) with a single-precision pi).
pub fn contour_step(
    n: usize,
    dphi: f64,
    a: f64,
    b: f64,
    s: f64,
    b_lo: f64,
    s_lo: f64,
) -> Vec<(f64, f64, f64)> {
    let half = n / 2;
    let quarter = half / 2;
    // k = s / s_e - 1
    let coef = |b: f64, s: f64| s.abs() / ((a * a + b * b) / 2.0).sqrt() - 1.0;
    let (mut b_current, mut k) = (b, coef(b, s));
    let mut out = Vec::with_capacity(n);
    for i in 1..=n {
        let phi = (i - 1) as f64 * dphi;
        let (sin_phi, cos_phi) = phi.sin_cos();
        let sin_2phi = (phi * 2.0).sin();
        let sig = sin_2phi * k * sin_2phi + 1.0;
        let two_sin_4phi = (phi * 4.0).sin() * 2.0;
        let x = sig * cos_phi * HALF_WIDTH_PCT;
        let y = b_current * sig * sin_phi * HALF_WIDTH_PCT / a;
        let dx = (cos_phi * k * two_sin_4phi - sig * sin_phi) * a;
        let dy = (sin_phi * k * two_sin_4phi + sig * cos_phi) * b_current;
        let mut normal_angle = dx.atan2(-dy);
        if i < quarter && normal_angle > 0.0 {
            normal_angle -= 2.0 * PI;
        }
        if n - i + 1 < quarter && normal_angle < 0.0 {
            normal_angle += 2.0 * PI;
        }
        if i == 1 {
            normal_angle = -PI;
        }
        if i == n {
            normal_angle = PI;
        }
        out.push((x, y, normal_angle));
        if i == half {
            b_current = b_lo;
            k = coef(b_lo, s_lo);
        }
    }
    out
}

/// Smallest number of contour points of a RUMP card with a floor: the
/// upper half plus at least six points below (both arc ends, two
/// corners, each a point of the side and one of the floor). Chosen by the
/// port; fewer points leave no point between the corners.
pub const FLOOR_MIN_POINTS: usize = 13;
/// Words of a RUMP card with a window row.
pub const WINDOW_WORD_COUNT: i64 = 15;
/// Unit of the post stiffness on the RUMP card [N/m^2 per card unit]
/// (MN/m^2).
pub const POST_STIFFNESS_CARD_UNIT: f64 = 1e6;

/// Window row of the RUMP words 10 to 15: post-bay lever arm and length,
/// position and length of the row [m], ends (0 both free, 1 closed forward,
/// 2 closed aft, 3 both closed), post stiffness [MN/m^2]. None: invalid.
pub fn window_bay_from_words(words: &[f64]) -> Option<WindowBay> {
    let &[arm, pitch, position, length, ends, stiffness, ..] = words else {
        return None;
    };
    let valid = pitch > 0.0
        && arm.abs() <= 0.5 * pitch + CUTOUT_ARM_TOLERANCE_M
        && length > 0.0
        && (-CUTOUT_ARM_TOLERANCE_M..=length + CUTOUT_ARM_TOLERANCE_M).contains(&position)
        && [0.0, 1.0, 2.0, 3.0].contains(&ends)
        && stiffness >= 0.0;
    valid.then(|| WindowBay {
        post_arm_m: arm,
        post_bay_length_m: pitch,
        row_position_m: position.clamp(0.0, length),
        row_length_m: length,
        closed_ends: [ends == 1.0 || ends == 3.0, ends >= 2.0],
        post_stiffness_n_per_m2: stiffness * POST_STIFFNESS_CARD_UNIT,
    })
}

/// Tolerance of the cutout-bay lever arm against L/2 [m] (the station
/// lies on a bounding frame; rounding of the written card).
pub const CUTOUT_ARM_TOLERANCE_M: f64 = 1e-3;
/// Bisection steps of the contour parameter for a given height (2^-60 of
/// a quarter turn: far below the card resolution).
const HEIGHT_SEARCH_STEPS: usize = 60;

/// Shape coefficient k = s / s_e - 1 of a contour half.
fn shape_coefficient(a: f64, b: f64, s: f64) -> f64 {
    s.abs() / ((a * a + b * b) / 2.0).sqrt() - 1.0
}

/// Point of the contour half (b, k) at the parameter phi: x %, y %, the
/// raw normal angle atan2 (same formulas as [`contour_step`]) and the
/// height above the axis [m].
fn contour_point(phi: f64, a: f64, b: f64, k: f64) -> (f64, f64, f64, f64) {
    let (sin_phi, cos_phi) = phi.sin_cos();
    let sin_2phi = (phi * 2.0).sin();
    let sig = sin_2phi * k * sin_2phi + 1.0;
    let two_sin_4phi = (phi * 4.0).sin() * 2.0;
    let dx = (cos_phi * k * two_sin_4phi - sig * sin_phi) * a;
    let dy = (sin_phi * k * two_sin_4phi + sig * cos_phi) * b;
    (
        sig * cos_phi * HALF_WIDTH_PCT,
        b * sig * sin_phi * HALF_WIDTH_PCT / a,
        dx.atan2(-dy),
        b * sig * sin_phi,
    )
}

/// Parameter phi in [from, to] where the contour half (b, k) reaches the
/// height `height` above the axis (bisection; the height is monotonic on
/// a quarter).
fn phi_at_height(from: f64, to: f64, a: f64, b: f64, k: f64, height: f64) -> f64 {
    let rising = contour_point(to, a, b, k).3 > contour_point(from, a, b, k).3;
    let (mut lo, mut hi) = (from, to);
    for _ in 0..HEIGHT_SEARCH_STEPS {
        let mid = 0.5 * (lo + hi);
        if (contour_point(mid, a, b, k).3 < height) == rising {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
}

/// x [% of 2a] (right side, positive) where the upper contour half
/// (b, s) has the height `height_m` above the axis; None outside 0 < h < b.
pub fn upper_x_pct_at_height(a: f64, b: f64, s: f64, height_m: f64) -> Option<f64> {
    if !(height_m > 0.0 && height_m < b && a > 0.0) {
        return None;
    }
    let k = shape_coefficient(a, b, s);
    let phi = phi_at_height(0.0, PI / 2.0, a, b, k, height_m);
    Some(contour_point(phi, a, b, k).0)
}

/// x [% of 2a] of the right floor corner (positive) of a floor at the
/// depth `depth_m` below the axis on the lower contour half (b', s');
/// None outside 0 < d < b'.
pub fn floor_corner_x_pct(a: f64, b_lo: f64, s_lo: f64, depth_m: f64) -> Option<f64> {
    if !(depth_m > 0.0 && depth_m < b_lo && a > 0.0) {
        return None;
    }
    let k = shape_coefficient(a, b_lo, s_lo);
    let phi = phi_at_height(1.5 * PI, 2.0 * PI, a, b_lo, k, -depth_m);
    Some(contour_point(phi, a, b_lo, k).0)
}

/// Contour of [`contour`] with a straight floor at the depth `depth_m`
/// below the axis: the upper half unchanged (points 1..n/2), the lower
/// half from the left end (phi = pi) down the side to the floor corner,
/// along the floor (normal angle pi/2) and up the right side to the
/// start. Each corner is two coincident points (side and floor angle),
/// the remaining points are shared by length. None if the floor misses
/// the lower half or the points do not suffice.
pub fn floor_contour(
    n: usize,
    a: f64,
    b: f64,
    s: f64,
    b_lo: f64,
    s_lo: f64,
    depth_m: f64,
) -> Option<Vec<(f64, f64, f64)>> {
    let half = n / 2;
    let lower = n - half;
    if n < FLOOR_MIN_POINTS || !(depth_m > 0.0 && depth_m < b_lo && a > 0.0) {
        return None;
    }
    let mut out: Vec<(f64, f64, f64)> = contour(n, a, b, s, b_lo, s_lo);
    out.truncate(half);
    let k = shape_coefficient(a, b_lo, s_lo);
    let phi_left = phi_at_height(PI, 1.5 * PI, a, b_lo, k, -depth_m);
    let phi_right = 3.0 * PI - phi_left;
    let corner = contour_point(phi_left, a, b_lo, k);
    let (x_floor, y_floor) = (-corner.0, corner.1);
    // lengths in % for the point shares
    let arc_length = (0..32)
        .map(|j| {
            let p = |t: f64| contour_point(PI + (phi_left - PI) * t, a, b_lo, k);
            let (p0, p1) = (p(j as f64 / 32.0), p((j + 1) as f64 / 32.0));
            (p1.0 - p0.0).hypot(p1.1 - p0.1)
        })
        .sum::<f64>();
    let floor_length = 2.0 * x_floor;
    let interior = lower - 6;
    let arc_points =
        ((interior as f64) * arc_length / (2.0 * arc_length + floor_length)).round() as usize;
    let arc_points = arc_points.min(interior / 2);
    let floor_points = interior - 2 * arc_points;
    let lower_angle = |raw: f64| if raw < -1.0 { raw + 2.0 * PI } else { raw };
    let quarter_turn = PI / 2.0;
    // left side: phi = pi .. corner
    for j in 0..=arc_points + 1 {
        let phi = PI + (phi_left - PI) * j as f64 / (arc_points + 1) as f64;
        let (x, y, angle, _) = contour_point(phi, a, b_lo, k);
        out.push((x, y, lower_angle(angle).max(0.0)));
    }
    // floor: corner, interior points, corner
    out.push((-x_floor, y_floor, quarter_turn));
    for j in 1..=floor_points {
        let t = j as f64 / (floor_points + 1) as f64;
        out.push((-x_floor + 2.0 * x_floor * t, y_floor, quarter_turn));
    }
    out.push((x_floor, y_floor, quarter_turn));
    // right side: corner .. phi = 2 pi
    for j in 0..=arc_points + 1 {
        let phi = phi_right + (2.0 * PI - phi_right) * j as f64 / (arc_points + 1) as f64;
        let (x, y, angle, _) = contour_point(phi, a, b_lo, k);
        out.push((x, y, lower_angle(angle)));
    }
    if let Some(last) = out.last_mut() {
        last.2 = PI;
    }
    (out.len() == n).then_some(out)
}

impl SectionReader {
    /// RUMP card: set x_R a b s b' s' from column 7, options `*Q`, `*T`, `*P`
    /// (as STRT; after `*P` optionally a set width, height, point count).
    pub fn card_rump(&mut self, rd: &mut DlffReader) -> Option<RumpCard> {
        let (line, lineno) = (rd.line, rd.line_number);
        let mut words = [0.0f64; MAX_WORDS_PER_SET];
        let word_count = rd.read_set_signed(RUMP_COL, &mut words, MAX_WORDS_PER_SET);
        if word_count < 6 {
            rd.add_diagnostic(
                Severity::Error,
                DiagKind::CardRejected,
                format!("RUMP: {word_count} Worte, erwartet x_R a b s b' s' -- Karte verworfen (Original: Altwerte)"),
            );
            return None;
        }
        let opt = scan_option_at(&line[..CARD_COLUMNS], DATA_COL, b'Q');
        self.tables.straight_pieces = opt.map(|(v, _)| v) == Some(true);
        if let Some((t, _)) = scan_option_at(&line[..CARD_COLUMNS], DATA_COL, b'T') {
            self.tables.print_torsion_detail = t;
        }
        let mut point_count = RUMP_DEFAULT_POINTS;
        if let Some((true, col)) = scan_option_at(&line[..CARD_COLUMNS], DATA_COL, b'P') {
            // set after `*P?` (character after P = plot mode): width,
            // height [mm] (plot only), 3rd word = point count
            let mut plot_words = [0.0f64; MAX_WORDS_PER_SET];
            let plot_word_count = rd.read_set_signed(col, &mut plot_words, MAX_WORDS_PER_SET);
            if plot_word_count >= 3 {
                point_count = ifix(plot_words[2]).max(0) as usize;
            }
        }
        if !(RUMP_MIN_POINTS..=MAX_PROFILE_POINTS).contains(&point_count) {
            rd.add_diagnostic(
                Severity::Error,
                DiagKind::CardRejected,
                format!(
                    "RUMP: Punktzahl {point_count} ausserhalb 5..{} -- Karte verworfen",
                    MAX_PROFILE_POINTS
                ),
            );
            return None;
        }
        // 8th and 9th word: cutout bay (extension); the 7th word may then
        // be 0 (no floor)
        let cutout_bay = match word_count {
            0..=7 => None,
            8 => {
                rd.add_diagnostic(
                    Severity::Error,
                    DiagKind::CardRejected,
                    "RUMP: Ausschnittfeld braucht Hebelarm und Feldlänge (Worte 8 und 9) -- Karte verworfen"
                        .to_string(),
                );
                return None;
            }
            _ => {
                let bay = CutoutBay {
                    arm_m: words[7],
                    length_m: words[8],
                };
                if !(bay.length_m > 0.0
                    && bay.arm_m.abs() <= 0.5 * bay.length_m + CUTOUT_ARM_TOLERANCE_M)
                {
                    rd.add_diagnostic(
                        Severity::Error,
                        DiagKind::CardRejected,
                        format!(
                            "RUMP: Ausschnittfeld Hebelarm {} m / Feldlänge {} m ungültig (L > 0, |a| <= L/2) -- Karte verworfen",
                            bay.arm_m, bay.length_m
                        ),
                    );
                    return None;
                }
                Some(bay)
            }
        };
        // 10th to 15th word: window row (extension)
        let window_bay = match word_count {
            0..=9 => None,
            WINDOW_WORD_COUNT.. => match window_bay_from_words(&words[9..]) {
                Some(bay) => Some(bay),
                None => {
                    rd.add_diagnostic(
                        Severity::Error,
                        DiagKind::CardRejected,
                        "RUMP: Fensterreihe (Worte 10 bis 15) ungültig: p > 0, |a| <= p/2, 0 <= x <= L, Enden 0 bis 3, K >= 0 -- Karte verworfen".to_string(),
                    );
                    return None;
                }
            },
            _ => {
                rd.add_diagnostic(
                    Severity::Error,
                    DiagKind::CardRejected,
                    "RUMP: Fensterreihe braucht die Worte 10 bis 15 -- Karte verworfen".to_string(),
                );
                return None;
            }
        };
        // 7th word: floor depth below the axis (extension); 0 < d < b'
        // (0 = no floor when a cutout bay follows)
        let floor_depth_m = (word_count >= 7)
            .then_some(words[6])
            .filter(|d| !(cutout_bay.is_some() && *d == 0.0));
        if let Some(depth) = floor_depth_m {
            if !(depth > 0.0 && depth < words[4]) {
                rd.add_diagnostic(
                    Severity::Error,
                    DiagKind::CardRejected,
                    format!(
                        "RUMP: Bodentiefe {depth} m nicht zwischen 0 und b' = {} m -- Karte verworfen",
                        words[4]
                    ),
                );
                return None;
            }
            if point_count < FLOOR_MIN_POINTS {
                rd.add_diagnostic(
                    Severity::Error,
                    DiagKind::CardRejected,
                    format!(
                        "RUMP: mit Boden mindestens {FLOOR_MIN_POINTS} Konturpunkte (*P) -- Karte verworfen"
                    ),
                );
                return None;
            }
        }
        Some(RumpCard {
            line: lineno,
            x_m: words[0],
            half_width_card_m: words[1],
            height_upper_m: words[2],
            shape_upper_m: words[3],
            height_lower_m: words[4],
            shape_lower_m: words[5],
            point_count,
            print_summaries: words[5] < 0.0,
            floor_depth_m,
            cutout_bay,
            window_bay,
        })
    }
}

/// Result of a RUMP card.
#[derive(Clone, Debug, PartialEq)]
pub struct RumpResult {
    pub card: RumpCard,
    /// Station index k and cut x_k [m], half width a(x_k) [m]
    pub station: usize,
    pub x_m: f64,
    pub half_width_m: f64,
    /// Contour (x %, y %, angle) as written into the profile buffer
    pub contour: Vec<(f64, f64, f64)>,
    /// Section run vertical (flag 1) and horizontal (flag 2)
    pub vertical: SectionStation,
    pub horizontal: SectionStation,
}

/// RUMP: choose the station, contour into the profile buffer, section run
/// vertical and horizontal.
///
/// Deviation (DEFECTS F12): the original normalises the contour with
/// a(x_R) but computes the cut at the station x_k <= x_R with the chord
/// 2 a(x_k); for x_R != x_k this distorts the height by a(x_k)/a(x_R). The
/// port takes a(x_k) (manual: "Anstelle von x_R wird der naechst kleinere
/// Wert x_i genommen").
pub fn run_rump(
    sec: &mut SectionReader,
    fus: &Fuselage,
    card: &RumpCard,
    prm: &Params,
) -> Option<RumpResult> {
    run_rump_with(sec, fus, card, prm, contour)
}

/// Contour function (n, a, b, s, b', s')
pub type ContourFn = fn(usize, f64, f64, f64, f64, f64) -> Vec<(f64, f64, f64)>;

/// [`run_rump`] with a custom contour function (tests).
pub fn run_rump_with(
    sec: &mut SectionReader,
    fus: &Fuselage,
    card: &RumpCard,
    prm: &Params,
    contour_fn: ContourFn,
) -> Option<RumpResult> {
    let loads = &fus.loads;
    let station_count = loads.station_count();
    if station_count == 0 {
        return None;
    }
    let x_card_m = card.x_m.max(loads.y_m[1]);
    let station = (1..=station_count)
        .rev()
        .find(|&i| loads.y_m[i] - STATION_TOL_M <= x_card_m)
        .unwrap_or(1);
    let x_m = loads.y_m[station];
    let half_width_m = fus.planform.chord_at(x_m).0;
    let cont = match card.floor_depth_m {
        Some(depth) => floor_contour(
            card.point_count,
            half_width_m,
            card.height_upper_m,
            card.shape_upper_m,
            card.height_lower_m,
            card.shape_lower_m,
            depth,
        )?,
        None => contour_fn(
            card.point_count,
            half_width_m,
            card.height_upper_m,
            card.shape_upper_m,
            card.height_lower_m,
            card.shape_lower_m,
        ),
    };
    let profile_buffer = &mut sec.tables;
    profile_buffer.profile_points = cont.len();
    for (i, &(px, py, th)) in cont.iter().enumerate() {
        profile_buffer.profile_x_pct[i + 1] = px;
        profile_buffer.profile_y_pct[i + 1] = py;
        profile_buffer.profile_normal_angle[i + 1] = th;
    }
    let tab = sec.tables.clone();
    let nlc = fus.load_case_count;
    let vertical_input = station_with_mode(
        loads,
        &fus.planform,
        station,
        nlc,
        SectionMode::Vertical,
        1.0,
    );
    let vertical_input = StationInput {
        cutout_bay: card.cutout_bay,
        window_bay: card.window_bay,
        ..vertical_input
    };
    let vertical = solve_station(&tab, vertical_input, card.line, card.x_m, prm, &[]);
    let rows: Vec<Option<super::stress::RowRatios>> = vertical
        .result
        .as_ref()
        .map(|s| s.stress.row_stress_ratios.clone())
        .unwrap_or_default();
    let horizontal_input = station_with_mode(
        loads,
        &fus.planform,
        station,
        nlc,
        SectionMode::Horizontal,
        1.0,
    );
    let horizontal_input = StationInput {
        cutout_bay: card.cutout_bay,
        window_bay: card.window_bay,
        ..horizontal_input
    };
    let horizontal = solve_station(&tab, horizontal_input, card.line, card.x_m, prm, &rows);
    Some(RumpResult {
        card: card.clone(),
        station,
        x_m,
        half_width_m,
        contour: cont,
        vertical,
        horizontal,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rula(text: &str) -> (Fuselage, Option<RulaCard>) {
        let prm = Params::default();
        let mut rd = DlffReader::from_bytes(text.as_bytes().to_vec());
        let mut fuselage = Fuselage::default();
        rd.next_card();
        let card = fuselage.card_rula(&mut rd, &prm);
        (fuselage, card)
    }

    #[test]
    fn rula_unit_and_loads() {
        // title with " N" does not switch to Newton (F14); 4 words: x_FH = x_FV
        let line = format!(
            "{:<40}{}\n",
            "RULA Last Nase", "100 40 30 5.0  0 0.3 4 0.3  1 3"
        );
        let (fuselage, card) = rula(&line);
        let card = card.unwrap();
        let gravity = Params::default().model.gravity_m_per_s2;
        assert_eq!(
            (
                card.force_vertical_n,
                card.force_horizontal_n,
                card.torsion_moment_n_m,
                card.force_horizontal_x_m,
                (card.load_case_vertical, card.load_case_horizontal)
            ),
            (100.0 * gravity, 40.0 * gravity, 30.0 * gravity, 5.0, (1, 2))
        );
        assert_eq!(fuselage.loads.y_m, vec![0.0, 1.0, 3.0]);
        // LC 1 vertical: MB = (5 - x) F_V; LC 2 horizontal: MB = -(5 - x) F_H, MD
        assert!(
            (fuselage.loads.per_load_case[1][1].bending_moment_n_m - 4.0 * 100.0 * gravity).abs()
                < crate::tolerance::ROUNDING_NOISE
        );
        assert!(
            (fuselage.loads.per_load_case[2][2].bending_moment_n_m + 2.0 * 40.0 * gravity).abs()
                < crate::tolerance::ROUNDING_NOISE
        );
        assert_eq!(
            fuselage.loads.per_load_case[2][1].torsion_moment_n_m,
            30.0 * gravity
        );
        // ` N` after the data (manual p. 21) -> Newton
        let line = format!(
            "{:<40}{}\n",
            "RULA Last", "100 40 30 5.0  0 0.3 4 0.3  1 3   N"
        );
        let (fuselage, card) = rula(&line);
        assert_eq!(
            (card.unwrap().force_vertical_n, fuselage.loads.y_m.clone()),
            (100.0, vec![0.0, 1.0, 3.0])
        );
        // UMR: the next RULA is the first again (F13)
        let (mut fuselage, _) = rula(&format!("{:<40}{}\n", "RULA", "1 1 1 5  0 0.3 4 0.3"));
        fuselage.reset();
        assert!(
            !fuselage.started
                && fuselage.load_case_count == 0
                && fuselage.loads.station_count() == 0
        );
        // STRT clears the flag: the next RULA reads again
        let (mut fuselage, _) = rula(&format!("{:<40}{}\n", "RULA", "1 1 1 5 6  0 0.3 4 0.3"));
        assert_eq!(fuselage.load_point_x_m, 6.0, "max(x_FV, x_FH)");
        fuselage.restart();
        assert!(!fuselage.started);
    }

    #[test]
    fn contour_ellipse() {
        // s = s_e: ellipse; point 1 at x = +50 %, middle at -50 %, angles -pi..pi
        let (a, b) = (0.4, 0.3);
        let s_ellipse = ((a * a + b * b) / 2.0f64).sqrt();
        let points = contour(37, a, b, s_ellipse, b, s_ellipse);
        assert_eq!(points.len(), 37);
        assert!(
            (points[0].0 - 50.0).abs() < crate::tolerance::FLOAT_EXACT
                && points[0].1.abs() < crate::tolerance::FLOAT_EXACT
        );
        assert!(
            (points[18].0 + 50.0).abs() < crate::tolerance::ROUNDING_NOISE
                && points[18].1.abs() < crate::tolerance::ROUNDING_NOISE
        );
        assert!((points[9].1 - 50.0 * b / a).abs() < crate::tolerance::ROUNDING_NOISE);
        assert_eq!((points[0].2, points[36].2), (-PI, PI));
        assert!(
            points
                .windows(2)
                .all(|w| w[1].2 >= w[0].2 - crate::tolerance::FLOAT_EXACT),
            "angles monotonic"
        );
    }
}
