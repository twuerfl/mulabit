//! Cross-section card reader (PROF, SCHI, SCHA, STEG, EINT, LIVT, STRT and
//! the cross-section share of UMR); logic from the original program
//! (NOTES_cards.md). Reading uses the shared DLFF reader of the original
//! ([`DlffReader::read_set_bin`]).
//!
//! Table-bound defects of the original (writing outside the tables) are
//! rejected and reported as diagnostics (DEFECTS K1..K10).

use super::tables::{
    ifix, HomogenizationReport, SectionTables, LIVT_DATA_WORDS, MAX_EINT_SECTIONS, MAX_LAMINATES,
    MAX_LIVT_TABLES, MAX_PROFILE_POINTS, MAX_WEBS, SCHA_DATA_WORDS, SCHA_POINTERS,
};
use crate::input::dlff::{DiagKind, DlffReader, Severity};
use crate::params::Params;

/// First data column (1-based) of the SCHI card; the material number and
/// the text in columns 1..40 are not read. Card layout of the original
/// (manual Wilser p. 17).
pub const SCHI_COL: usize = 41;
/// Byte index (0-based) of column 5 of the SCHI card: a '1' there restarts
/// the material numbering (card layout of the original).
pub(crate) const SCHI_RESTART_INDEX: usize = 4;
/// First data column (1-based) of the other cross-section cards (PROF
/// excepted): columns 1..4 hold the card name, column 5 a flag (card
/// layout of the original).
pub const DATA_COL: usize = 6;
/// PROF format 3 (x, y, angle per point) is recognised by this tag in the
/// first profile line (card format of the original program); any other content means format 2.
pub(crate) const PROF_FMT3_TAG: &[u8; 7] = b"100000 ";
/// Byte range (0-based) of [`PROF_FMT3_TAG`]: columns 9..15 of the first
/// profile line.
pub(crate) const PROF_FMT3_TAG_COLS: std::ops::Range<usize> = 8..15;
/// Byte index (0-based) of the first point field of a PROF line: points
/// start in column 9, after name A6 and profile number I2.
pub(crate) const PROF_FIRST_COL: usize = 8;
/// Points per PROF line in both formats (format 3: 4 x 18 columns, format
/// 2: 8F9.6 = 4 x/y pairs), from the original FORMAT statements.
pub(crate) const PROF_POINTS_PER_LINE: usize = 4;
/// PROF format 3 field width [columns] of x, y and angle (2F6.3, F6.4 =
/// 18 columns per point).
pub(crate) const PROF3_FIELD_WIDTH: usize = 6;
/// PROF format 3: implied decimals of x and y (F6.3, Fortran rule: a field
/// without decimal point is scaled by 10^-3).
pub(crate) const PROF3_XY_DECIMALS: usize = 3;
/// PROF format 3: implied decimals of the normal angle (F6.4) [rad].
pub(crate) const PROF3_ANGLE_DECIMALS: usize = 4;
/// PROF format 2 (A6, I2, 8F9.6): field width [columns] of x and y
/// (18 columns per point).
pub(crate) const PROF2_FIELD_WIDTH: usize = 9;
/// PROF format 2: implied decimals of x and y (F9.6).
pub(crate) const PROF2_DECIMALS: usize = 6;
/// Profile number I2 in columns 7-8 of the first profile line; in format 2
/// only a negative number computes the normal angles, otherwise the angles
/// of the previous profile stay (K12).
pub(crate) const PROF_NUMBER_COLS: std::ops::Range<usize> = 6..8;

/// A STRT card: stations and options.
#[derive(Clone, Debug, PartialEq)]
pub struct StrtCard {
    /// 1-based line
    pub line: usize,
    /// |X(k)| (card values) [m]
    pub stations_m: Vec<f64>,
    /// Last value negative -> end of program after this card
    pub ends_program: bool,
    /// Option `*Q`: straight contour pieces
    pub straight_pieces: bool,
}

/// State of the cross-section card reader.
#[derive(Clone, Debug)]
pub struct SectionReader {
    pub tables: SectionTables,
    /// SCHI counter (material number of the next SCHI card - 1)
    material_count: i64,
    /// Force unit of the SCHI values: kgf -> N factor g, or 1 with an 'N' in
    /// columns 41..80 of the first SCHI card
    force_unit: f64,
    /// Next LIVT number and next free LIVT data word
    next_livt_number: i64,
    next_livt_word: i64,
    /// DLFF buffer (X(1) = words[1])
    words: Vec<f64>,
}

impl SectionReader {
    pub fn new(prm: &Params) -> Self {
        let mut reader = SectionReader {
            tables: SectionTables::program_start(&prm.model.connector),
            material_count: 0,
            force_unit: prm.model.gravity_m_per_s2,
            next_livt_number: 1,
            next_livt_word: 1,
            words: vec![0.0; crate::input::dlff::MAX_WORDS_PER_SET + 1],
        };
        reader.umr_reset();
        reader
    }

    /// Cross-section share of UMR: SCHI counter 0, SCHA lists empty, LIVT
    /// counter 1.
    pub fn umr_reset(&mut self) {
        self.material_count = 0;
        self.clear_shell_lists();
        self.next_livt_number = 1;
        self.next_livt_word = 1;
    }

    fn clear_shell_lists(&mut self) {
        for v in self.tables.layer_words.iter_mut() {
            *v = 0.0;
        }
        for p in self.tables.shell_layer_start.iter_mut() {
            *p = 1;
        }
    }

    fn read_words(&mut self, rd: &mut DlffReader, col: usize) -> i64 {
        self.words[0] = 0.0;
        rd.read_set_signed(
            col,
            &mut self.words[1..],
            crate::input::dlff::MAX_WORDS_PER_SET,
        )
    }

    /// Replace the layer list of shell `shell` (the lists of all shells share one
    /// data area; the following lists are shifted).
    fn store_shell_layers(&mut self, rd: &mut DlffReader, shell: i64, src: &[f64]) {
        let cnt = src.len() as i64;
        if shell <= 0 {
            self.clear_shell_lists();
            return;
        }
        if cnt <= 0 {
            return;
        }
        let cap = SCHA_POINTERS as i64;
        if shell >= cap {
            rd.add_diagnostic(
                Severity::Error,
                DiagKind::CardRejected,
                format!("SCHA: Schale {shell} >= {cap} -- Karte verworfen"),
            );
            return;
        }
        let start_of = |t: &SectionTables, i: i64| t.shell_layer_start[i as usize] as i64;
        let last = start_of(&self.tables, cap);
        let next = start_of(&self.tables, shell + 1);
        let delta = next - start_of(&self.tables, shell) - cnt;
        if delta < 0 && last - delta > SCHA_DATA_WORDS as i64 {
            rd.add_diagnostic(
                Severity::Error,
                DiagKind::CardRejected,
                format!("SCHA: mehr als {SCHA_DATA_WORDS} Lagenworte -- Karte verworfen"),
            );
            return;
        }
        let words = &mut self.tables.layer_words;
        if delta < 0 {
            let mut i = last;
            while i >= next {
                let word = words[i as usize];
                if ((i - delta) as usize) < words.len() {
                    words[(i - delta) as usize] = word;
                }
                i -= 1;
            }
        } else if delta > 0 {
            let mut i = next;
            while i <= last {
                if (i as usize) < words.len() {
                    words[(i - delta) as usize] = words[i as usize];
                }
                i += 1;
            }
        }
        if delta != 0 {
            for i in (shell + 1)..=cap {
                self.tables.shell_layer_start[i as usize] -= delta as i32;
            }
        }
        let start = start_of(&self.tables, shell);
        for (i, &v) in src.iter().enumerate() {
            self.tables.layer_words[(start + i as i64) as usize] = v;
        }
    }

    /// SCHI: material properties (moduli and allowables scaled to N/cm^2).
    pub fn card_schi(&mut self, rd: &mut DlffReader, prm: &Params) {
        // column 5 of the card itself: after the words the line may be a
        // continuation line, whose column 5 is a digit of a number
        let restart = rd.line[SCHI_RESTART_INDEX] == b'1';
        let word_count = self.read_words(rd, SCHI_COL);
        if restart {
            self.material_count = 0;
        }
        self.material_count += 1;
        if self.material_count == 1 {
            self.force_unit = prm.model.gravity_m_per_s2;
            if rd.line[SCHI_COL - 1..crate::input::dlff::CARD_COLUMNS].contains(&b'N') {
                self.force_unit = 1.0;
            }
            self.tables.e_ref_n_per_cm2 = self.words[1] * self.force_unit;
        }
        let material = self.material_count as usize;
        if material > MAX_LAMINATES {
            rd.add_diagnostic(
                Severity::Error,
                DiagKind::CardRejected,
                format!(
                    "SCHI: mehr als {MAX_LAMINATES} Werkstoffe -- Karte verworfen (Original: Programmende)"
                ),
            );
            return;
        }
        let unit = self.force_unit;
        let materials = &mut self.tables.materials;
        materials.e_span_n_per_cm2[material] = self.words[1] * unit;
        materials.e_chord_n_per_cm2[material] = self.words[2] * unit;
        materials.shear_modulus_n_per_cm2[material] = self.words[3] * unit;
        materials.density_g_per_cm3[material] = self.words[4];
        if word_count >= 6 {
            materials.sigma_allow_n_per_cm2[material] = self.words[5] * unit;
            materials.tau_allow_n_per_cm2[material] = self.words[6] * unit;
        } else {
            // Not an error: stresses are computed and printed and can be
            // assessed by hand; only utilization J and RF/MoS are not
            // evaluated for this material (the original aborted here).
            rd.add_diagnostic(
                Severity::Warning,
                DiagKind::Message,
                format!(
                    "SCHI {material}: nur {word_count} Worte (< 6), keine zul. Spannungen -- Spannungen werden berechnet, Auslastung/RF/MoS nicht ausgewiesen (Original: Abbruch)"
                ),
            );
        }
    }

    /// SCHA: layer list of a shell. Shells without a LIVT thickness are
    /// homogenized at once (y = 0), the others only in the contour walk.
    /// Returns the homogenized shell (for the SCHALE printout).
    pub fn card_scha(
        &mut self,
        rd: &mut DlffReader,
        prm: &Params,
    ) -> Option<(usize, HomogenizationReport)> {
        let word_count = self.read_words(rd, DATA_COL);
        let shell = (ifix(self.words[1]) as i64).abs();
        if shell >= MAX_LAMINATES as i64 {
            rd.add_diagnostic(
                Severity::Error,
                DiagKind::CardRejected,
                format!(
                    "SCHA: Schale {shell} >= {MAX_LAMINATES} -- Karte verworfen (Original: Programmende)"
                ),
            );
            return None;
        }
        let cnt = (word_count - 1).max(0) as usize;
        let src: Vec<f64> = self.words[2..2 + cnt].to_vec();
        if cnt % 2 == 1 {
            rd.add_diagnostic(
                Severity::Warning,
                DiagKind::Message,
                format!("SCHA {shell}: ungerade Wortzahl -- letzte Lage ohne Dicke (Original: Dicke = 1. Wort der naechsten Schale)"),
            );
        }
        self.store_shell_layers(rd, shell, &src);
        if shell == 0 {
            rd.add_diagnostic(
                Severity::Info,
                DiagKind::Message,
                "SCHA 0: alle Schalenlisten geloescht (Original homogenisiert danach eine Schale 0)"
                    .into(),
            );
            return None;
        }
        if src.iter().skip(1).step_by(2).any(|&t| t < 0.0) {
            return None;
        }
        let report = self.tables.homogenize(shell as i32, 0.0, &prm.num);
        Some((shell as usize, report))
    }

    /// STEG: web positions and laminates (one DLFF set per web; a number
    /// <= 0 also sets the web count).
    pub fn card_steg(&mut self, rd: &mut DlffReader) {
        let mut col = DATA_COL;
        loop {
            let word_count = self.read_words(rd, col);
            col = 0;
            if word_count <= 0 {
                return;
            }
            let web = ifix(self.words[1]).abs();
            if self.words[1] <= 0.0 {
                self.tables.web_count = web;
            }
            if web == 0 {
                return;
            }
            if web as usize > MAX_WEBS {
                rd.add_diagnostic(
                    Severity::Error,
                    DiagKind::CardRejected,
                    format!(
                        "STEG {web} > {MAX_WEBS}: Satz verworfen (Original ueberschreibt die EINT-Tabelle)"
                    ),
                );
                continue;
            }
            if word_count < 6 {
                rd.add_diagnostic(
                    Severity::Warning,
                    DiagKind::Message,
                    format!("STEG {web}: nur {word_count} Worte -- fehlende Werte = 0 (Original: Altwerte des DLFF-Puffers)"),
                );
                for v in self.words[(word_count as usize + 1)..=6].iter_mut() {
                    *v = 0.0;
                }
            }
            let web = web as usize;
            let tab = &mut self.tables;
            tab.web_laminate[web] = self.words[2];
            tab.web_upper_rel_pct[web] = self.words[3];
            tab.web_upper_abs_cm[web] = self.words[4];
            tab.web_lower_rel_pct[web] = self.words[5];
            tab.web_lower_abs_cm[web] = self.words[6];
        }
    }

    /// EINT: division of the contour into shell sections.
    pub fn card_eint(&mut self, rd: &mut DlffReader) {
        let mut col = DATA_COL;
        loop {
            let word_count = self.read_words(rd, col);
            col = 0;
            if word_count <= 0 {
                return;
            }
            let section = ifix(self.words[1]);
            if section < 1 || section as usize > MAX_EINT_SECTIONS {
                rd.add_diagnostic(
                    Severity::Error,
                    DiagKind::CardRejected,
                    format!("EINT-Abschnitt {section} ausserhalb 1..{MAX_EINT_SECTIONS}: Satz verworfen (Original schreibt ausserhalb der Tabelle)"),
                );
                continue;
            }
            if word_count < 5 {
                rd.add_diagnostic(
                    Severity::Warning,
                    DiagKind::Message,
                    format!("EINT {section}: nur {word_count} Worte -- fehlende Werte = 0 (Original: Altwerte des DLFF-Puffers)"),
                );
                for v in self.words[(word_count as usize + 1)..=5].iter_mut() {
                    *v = 0.0;
                }
            }
            let section = section as usize;
            let tab = &mut self.tables;
            tab.eint_laminate[section] = self.words[2];
            tab.eint_search_mode[section] = self.words[3];
            tab.eint_pos_rel_pct[section] = self.words[4];
            tab.eint_pos_abs_cm[section] = self.words[5];
        }
    }

    /// LIVT: every DLFF set is one distribution; numbers run on over all
    /// LIVT cards since UMR.
    pub fn card_livt(&mut self, rd: &mut DlffReader) {
        let mut col = DATA_COL;
        loop {
            let number = self.next_livt_number;
            self.tables.livt_start[number.min(MAX_LIVT_TABLES as i64 + 1) as usize] =
                self.next_livt_word as i32;
            let word_count = self.read_words(rd, col);
            col = 0;
            if word_count <= 0 {
                return;
            }
            if number as usize > MAX_LIVT_TABLES {
                rd.add_diagnostic(
                    Severity::Error,
                    DiagKind::CardRejected,
                    format!("LIVT: mehr als {MAX_LIVT_TABLES} Verteilungen -- Rest verworfen (Original: Programmende)"),
                );
                return;
            }
            let first = self.next_livt_word;
            let last = first + word_count - 1;
            if last > LIVT_DATA_WORDS as i64 {
                rd.add_diagnostic(
                    Severity::Error,
                    DiagKind::CardRejected,
                    format!("LIVT {number}: mehr als {LIVT_DATA_WORDS} Worte -- verworfen (Original ueberschreibt SCHA-Daten)"),
                );
                return;
            }
            for i in 0..word_count {
                self.tables.livt_data[(first + i) as usize] = self.words[1 + i as usize];
            }
            self.next_livt_number += 1;
            self.next_livt_word = last + 1;
            self.tables.livt_start[self.next_livt_number as usize] = self.next_livt_word as i32;
        }
    }

    /// STRT: options and station list.
    pub fn card_strt(&mut self, rd: &mut DlffReader) -> StrtCard {
        let straight =
            scan_option(&rd.line[..crate::input::dlff::CARD_COLUMNS], DATA_COL, b'Q') == Some(true);
        // *T -> torsion detail on, *TN -> off, otherwise unchanged
        if let Some(flag) =
            scan_option(&rd.line[..crate::input::dlff::CARD_COLUMNS], DATA_COL, b'T')
        {
            self.tables.print_torsion_detail = flag;
        }
        let word_count = self.read_words(rd, DATA_COL).max(0) as usize;
        let stations_m: Vec<f64> = (1..=word_count).map(|k| self.words[k].abs()).collect();
        let ends_program = word_count > 0 && self.words[word_count] < 0.0;
        self.tables.straight_pieces = straight;
        StrtCard {
            line: rd.line_number,
            stations_m,
            ends_program,
            straight_pieces: straight,
        }
    }

    /// PROF: points from the following line. Format 3 (x, y, angle; tag
    /// `100000 ` in columns 9..15 of the first line) or format 2 (x, y;
    /// normal angles from the points, [`super::profile`]). The last PROF
    /// card read applies (one profile buffer).
    pub fn card_prof(&mut self, rd: &mut DlffReader, prm: &Params) {
        let mut point: usize = 1;
        let mut points_per_line = 0usize; // set by the first line
        let mut fmt3 = true;
        let mut number: i64 = 0;
        let mut done = false;
        while !done {
            let Some(line) = rd.read_raw_line() else {
                rd.add_diagnostic(
                    Severity::Error,
                    DiagKind::Message,
                    "PROF: Dateiende vor Profilschluss".into(),
                );
                return;
            };
            if point == 1 {
                fmt3 = &line[PROF_FMT3_TAG_COLS] == PROF_FMT3_TAG;
                number = read_fortran_fixed(&line[PROF_NUMBER_COLS], 0) as i64;
                points_per_line = PROF_POINTS_PER_LINE;
            }
            let mut pts = [(0.0f64, 0.0f64, 0.0f64); PROF_POINTS_PER_LINE];
            for (p, pt) in pts.iter_mut().enumerate() {
                *pt = if fmt3 {
                    let first_col = PROF_FIRST_COL + p * 3 * PROF3_FIELD_WIDTH;
                    let field_width = PROF3_FIELD_WIDTH;
                    (
                        read_fortran_fixed(
                            &line[first_col..first_col + field_width],
                            PROF3_XY_DECIMALS,
                        ),
                        read_fortran_fixed(
                            &line[first_col + field_width..first_col + 2 * field_width],
                            PROF3_XY_DECIMALS,
                        ),
                        read_fortran_fixed(
                            &line[first_col + 2 * field_width..first_col + 3 * field_width],
                            PROF3_ANGLE_DECIMALS,
                        ),
                    )
                } else {
                    let first_col = PROF_FIRST_COL + p * 2 * PROF2_FIELD_WIDTH;
                    let field_width = PROF2_FIELD_WIDTH;
                    (
                        read_fortran_fixed(
                            &line[first_col..first_col + field_width],
                            PROF2_DECIMALS,
                        ),
                        read_fortran_fixed(
                            &line[first_col + field_width..first_col + 2 * field_width],
                            PROF2_DECIMALS,
                        ),
                        0.0,
                    )
                };
            }
            if point == 1 {
                // the first point (0,0) ends the line; applies to all following lines
                if let Some(i) = pts.iter().position(|p| p.0 == 0.0 && p.1 == 0.0) {
                    points_per_line = i;
                }
            }
            for &(px, py, angle) in pts.iter().take(points_per_line) {
                if point > MAX_PROFILE_POINTS {
                    rd.add_diagnostic(
                        Severity::Error,
                        DiagKind::CardRejected,
                        format!("PROF: mehr als {MAX_PROFILE_POINTS} Punkte -- Profil abgeschnitten (Original ueberschreibt den Puffer)"),
                    );
                    self.tables.profile_points = MAX_PROFILE_POINTS;
                    done = true;
                    break;
                }
                let tab = &mut self.tables;
                tab.profile_x_pct[point] = px;
                tab.profile_y_pct[point] = py;
                if fmt3 {
                    tab.profile_normal_angle[point] = angle;
                }
                // back at the first point: contour closed
                if point != 1
                    && (px - tab.profile_x_pct[1]).abs() + (py - tab.profile_y_pct[1]).abs()
                        < prm.num.profile_close_eps_percent
                {
                    tab.profile_points = point;
                    done = true;
                    break;
                }
                point += 1;
            }
        }
        if !fmt3 {
            // format 2: normal angles from the points (original: only with
            // a negative profile number)
            if number >= 0 {
                rd.add_diagnostic(
                    Severity::Info,
                    DiagKind::Message,
                    format!(
                        "PROF Format 2 mit Nr. {number} >= 0: Normalenwinkel trotzdem berechnet \
                         (Original: Winkel des vorigen Profils bleiben stehen)"
                    ),
                );
            }
            let tab = &mut self.tables;
            let point_count = tab.profile_points;
            let angles = super::profile::normal_angles(
                &tab.profile_x_pct,
                &tab.profile_y_pct,
                point_count,
                &prm.num,
            );
            tab.profile_normal_angle[1..=point_count].copy_from_slice(&angles[1..=point_count]);
        }
    }
}

/// Option scanner: from column col+1 look for `*<c>`; `*<c>N` = off.
fn scan_option(line: &[u8], col: usize, c: u8) -> Option<bool> {
    scan_option_at(line, col, c).map(|(v, _)| v)
}

/// Like [`scan_option`], also returning the column after the option
/// (position of the `*` + 3; RUMP reads the `*P` set from there).
pub fn scan_option_at(line: &[u8], mut col: usize, c: u8) -> Option<(bool, usize)> {
    let at = |k: usize| line.get(k - 1).copied().unwrap_or(b' ');
    loop {
        col += 1;
        if col > line.len() {
            return None;
        }
        if at(col) == b'*' && at(col + 1) == c {
            return Some((at(col + 2) != b'N', col + 3));
        }
    }
}

/// Fortran Fw.d read (BLANK=NULL), implicitly d decimals.
pub(crate) fn read_fortran_fixed(field: &[u8], dec: usize) -> f64 {
    let digits: String = field
        .iter()
        .filter(|&&c| c != b' ')
        .map(|&c| c as char)
        .collect();
    if digits.is_empty() || digits == "-" || digits == "+" {
        return 0.0;
    }
    if digits.contains('.') {
        return digits.parse().unwrap_or(0.0);
    }
    format!("{digits}e-{dec}").parse().unwrap_or(0.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fw_read() {
        assert_eq!(read_fortran_fixed(b"100000", 3), 100.0);
        assert_eq!(read_fortran_fixed(b"-17703", 4), -1.7703);
        assert_eq!(read_fortran_fixed(b"   -28", 3), -0.028);
        assert_eq!(read_fortran_fixed(b"      ", 3), 0.0);
    }

    #[test]
    fn options() {
        let mut line = [b' '; 80];
        line[..14].copy_from_slice(b"STRT *Q 0.1 2 ");
        assert_eq!(scan_option(&line, 6, b'Q'), None); // from column 7
        line[..14].copy_from_slice(b"STRT  *Q 0.1 2");
        assert_eq!(scan_option(&line, 6, b'Q'), Some(true));
        line[8] = b'N';
        assert_eq!(scan_option(&line, 6, b'Q'), Some(false));
    }

    /// The restart flag is column 5 of the card, not of a continuation
    /// line whose number has a 1 there.
    #[test]
    fn a_continued_number_does_not_restart_the_material_numbering() {
        let prm = Params::default();
        let mut reader = SectionReader::new(&prm);
        let data = format!(
            "{:<40}1 2 3 4 5 6  N\n{:<40}10 20 30 40 50 F\n13821\n{:<40}7 7 7 7 7 7\n",
            "SCHI first", "SCHI second", "SCHI1restart"
        );
        let mut rd = DlffReader::from_bytes(data.into_bytes());
        for expected in [1, 2, 1] {
            assert_eq!(rd.next_card(), Some(*b"SCHI"));
            reader.card_schi(&mut rd, &prm);
            assert_eq!(reader.material_count, expected);
        }
        assert_eq!(reader.words[1], 7.0);
        assert_eq!(reader.tables.materials.shear_modulus_n_per_cm2[2], 30.0);
    }
}
