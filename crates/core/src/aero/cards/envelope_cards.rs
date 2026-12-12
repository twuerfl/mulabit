//! Envelope cards: LAKO (load-case collective) and LFS (V-n envelope +
//! run of the collective).

use super::results::{LastCardInput, LfsEnvelope};
use super::Session;
use crate::aero::lfs::{self, LAKO_END_MARK_MIN, LAKO_END_MARK_OWN_TABLES};
use crate::aero::regulation::{Regulation, Rules};
use crate::aero::wing_loads;
use crate::input::dlff::MAX_WORDS_PER_SET;
use crate::input::dlff::{DiagKind, Severity};
use std::io::{self, Write};

/// Load factor n(6) of table T [-] for which the original switches an own
/// LAKO table set to LFSM (old data-set convention, manual Wilser p. 12/14:
/// "Wenn er 3.5 ist, wird nach LFSM gerechnet"). The port no longer
/// switches; it only warns, so the value only controls that warning.
const LFSM_SWITCH_LOAD_FACTOR: f64 = 3.5;
/// Tolerance of the comparison with [`LFSM_SWITCH_LOAD_FACTOR`] [-]: the
/// original's test |T(6) - 3.5| < 1e-5. Card values are decimal input, so
/// any value between rounding noise and the next meaningful digit works;
/// it only decides whether the warning is issued.
const LFSM_SWITCH_TOL: f64 = 1e-5;
/// Minimum number of words of LFS set 1 [-] (CA_max, CW_min, V1..V3, MUK,
/// ballast marker; word 8 = flap CA_max is optional). Card format of the
/// manual (p. 15); fewer words are reported (the original used stale buffer
/// values).
const LFS_SET1_MIN_WORDS: usize = 7;

impl<W: Write> Session<W> {
    /// LAKO -- load-case collective. List of integers (IFIX = truncation),
    /// set by set (1st set from column 6, then continued), until the last
    /// element is >= 997 (max. 150, otherwise `WRONG LINE`). End mark 999:
    /// two more sets T and T2 -- with the column argument of the LAST list
    /// read, i.e. for a single-set LAKO again from column 6 of the same line
    /// (!). 998/997: presets of the regulation. Then the original reads the
    /// next line with `READ '(A80)'` as title text for the text groups.
    pub(super) fn handle_lako(&mut self) {
        let mut words = vec![0.0f64; MAX_WORDS_PER_SET];
        let mut col = 6usize;
        self.state.lako_list.clear();
        let end_mark = loop {
            let word_count = self
                .reader
                .read_set_signed(col, &mut words, MAX_WORDS_PER_SET);
            if word_count > 0 {
                for &x in &words[..word_count as usize] {
                    self.state.lako_list.push(x.trunc() as i64);
                }
            } else if word_count < 0 {
                // original: counter += N (negative) -- the list gets shorter
                let len = self
                    .state
                    .lako_list
                    .len()
                    .saturating_sub((-word_count) as usize);
                self.state.lako_list.truncate(len);
            }
            let last = self.state.lako_list.last().copied().unwrap_or(0);
            if last >= LAKO_END_MARK_MIN {
                break last;
            }
            if self.state.lako_list.len() > lfs::MAX_LAKO_ENTRIES {
                self.wrong_line("LAKO: mehr als 150 Eintraege");
                return;
            }
            if word_count <= 0 {
                let message =
                    "LAKO ohne Endmarke >= 997: das Originalprogramm liest hier endlos weiter -- abgebrochen"
                        .to_string();
                self.diag(Severity::Error, DiagKind::Message, message);
                return;
            }
            col = 0;
        };
        if end_mark == LAKO_END_MARK_OWN_TABLES {
            if col == 6 {
                let message = "LAKO einsaetzig mit Endmarke 999: Originalprogramm liest die Tabellen T/T2 erneut ab Spalte 6 derselben Zeile".to_string();
                self.diag(Severity::Warning, DiagKind::Message, message);
            }
            let word_count = self
                .reader
                .read_set_signed(col, &mut words, MAX_WORDS_PER_SET);
            self.store_lako_table(&words, word_count, lfs::UTILITY_OFFSET, "T");
            if word_count != 0 {
                let word_count = self
                    .reader
                    .read_set_signed(col, &mut words, MAX_WORDS_PER_SET);
                self.store_lako_table(&words, word_count, lfs::ACROBATIC_OFFSET, "T2");
            }
            // own tables under the current regulation. The original switches
            // to LFSM with T(6) = 3.5 (manual p. 14 "old possibility"); not
            // here -- only a note.
            self.state.custom_tables = true;
            let regulation = self.regulation();
            if regulation.rules == Rules::Lfs
                && (self.state.load_factor_tables[lfs::UTILITY_OFFSET + 5]
                    - LFSM_SWITCH_LOAD_FACTOR)
                    .abs()
                    < LFSM_SWITCH_TOL
            {
                let message = "LAKO 999 mit n(6) = 3.5: das Original rechnet damit nach LFSM (Altdatensatz-Umschaltung); hier gilt weiter LFS -- fuer LFSM Endmarke 998 oder [regulation] profile = \"lfsm\"".to_string();
                self.diag(Severity::Warning, DiagKind::Message, message);
            }
        } else if let Some(regulation) = Regulation::by_lako_mark(end_mark) {
            if self.params.regulation.forced() {
                let message = format!(
                    "LAKO-Endmarke {end_mark} ({}) ignoriert: Bauvorschrift fest vorgegeben ([regulation] profile = {})",
                    regulation.id,
                    self.regulation().id
                );
                self.diag(Severity::Info, DiagKind::Message, message);
            } else {
                if regulation.id == "far" {
                    let message = "LAKO-Endmarke 997 (FAR): im Original nicht ueber ein Kollektiv moeglich -- Nulltabellen, Huellkurve nach LFS-Regeln".to_string();
                    self.diag(Severity::Warning, DiagKind::Message, message);
                }
                self.state.regulation = Some(regulation);
                self.state.custom_tables = false;
                lfs::load_tables(&mut self.state.load_factor_tables, regulation);
            }
        } else {
            let message = format!("LAKO-Endmarke {end_mark}: Originalprogramm liest Presets ausserhalb der Tabellen (nicht nachgebildet, Tabellen unveraendert)");
            self.diag(Severity::Warning, DiagKind::Message, message);
        }
        match self.reader.read_raw_line() {
            Some(line) => {
                let message = format!(
                    "LAKO: Folgezeile als Titeltext gelesen: {}",
                    self.reader.line_text()
                );
                self.diag(Severity::Info, DiagKind::Message, message);
                self.state.lako_text_line = line;
            }
            None => {
                let message = "LAKO: Dateiende statt Titeltextzeile".to_string();
                self.diag(Severity::Error, DiagKind::Message, message);
            }
        }
    }

    /// Write a LAKO table set from `offset` into the load-factor tables
    /// (overflow T2 -> T -> flap CA_max as in the original; beyond that BALL
    /// set 2, not reproduced).
    fn store_lako_table(&mut self, words: &[f64], word_count: i64, offset: usize, name: &str) {
        let count = word_count.unsigned_abs() as usize;
        for i in 0..count {
            if offset + i < self.state.load_factor_tables.len() {
                self.state.load_factor_tables[offset + i] = words[i];
            }
        }
        if offset + count > self.state.load_factor_tables.len()
            || count > lfs::LFS_LOAD_FACTOR_COUNT
        {
            let message = format!(
                "LAKO-Tabelle {name}: {count} Werte > 12 -- Ueberlauf in die Folgefelder (T2 -> T -> BALL-Satz 2; nicht nachgebildet)"
            );
            self.diag(Severity::Warning, DiagKind::Message, message);
        }
    }

    /// LFS -- V-n envelope + run of the LAKO collective (one load case per
    /// entry). Set 1 from column 6: X1..X5 = CA_max, CW_min, V1..V3,
    /// IFIX(X6) = acrobatic (table T2), IFIX(X7) = ballast marker, X8 = flap
    /// CA_max (0 with < 8 words). Set 2 (continued): use unknown, only
    /// stored.
    pub(super) fn handle_lfs(&mut self) -> io::Result<()> {
        let mut words = vec![0.0f64; MAX_WORDS_PER_SET];
        let word_count = self
            .reader
            .read_set_signed(6, &mut words, MAX_WORDS_PER_SET);
        let used = word_count.max(0) as usize;
        if used < LFS_SET1_MIN_WORDS {
            let message = format!(
                "LFS: nur {used} Worte -- das Originalprogramm nimmt fuer fehlende Worte stehengebliebene Werte des DLFF-Puffers, hier 0"
            );
            self.diag(Severity::Warning, DiagKind::Message, message);
        }
        let word = |i: usize| if i < used { words[i] } else { 0.0 };
        let envelope_words = [word(0), word(1), word(2), word(3), word(4)];
        let acrobatic = word(5).trunc() as i64 != 0; // MUK
        let ballast_marker = word(6).trunc() as i64;
        self.state.load_factor_tables[lfs::FLAP_CA_MAX_INDEX] =
            if word_count >= 8 { words[7] } else { 0.0 };
        let set2_word_count = self
            .reader
            .read_set_signed(0, &mut words, MAX_WORDS_PER_SET);
        self.state.lfs_set2_words = words[..set2_word_count.unsigned_abs() as usize]
            .iter()
            .map(|x| x.trunc() as i64)
            .collect();
        if self.state.lako_list.is_empty() {
            let message = "LFS ohne vorherige LAKO-Karte: leeres Kollektiv".to_string();
            self.diag(Severity::Warning, DiagKind::Message, message);
        }
        if !self.has_multhopp {
            let message = "LFS vor MLTH: dCA/dalpha unbekannt -- keine Faelle".to_string();
            self.diag(Severity::Error, DiagKind::Message, message);
            return Ok(());
        }
        let ballast_kg = wing_loads::ballast_mass_and_cg(
            &self.state.ballast_kg_per_m,
            &self.state.ballast_x_m,
            self.state.ballast_x_word_count,
        )
        .mass_kg;
        let input = lfs::EnvelopeInput {
            ca_max: envelope_words[0],
            cw_min: envelope_words[1],
            v1_kmh: envelope_words[2],
            v2_kmh: envelope_words[3],
            v3_kmh: envelope_words[4],
            acrobatic,
            ballast_marker,
            weight_n: self.total_mass_kg * self.params.model.gravity_m_per_s2,
            non_lifting_weight_n: self.non_lifting_mass_kg * self.params.model.gravity_m_per_s2,
            ballast_weight_n: ballast_kg * self.params.model.gravity_m_per_s2,
            wing_area_m2: self.wing_area_m2,
            half_span_m: self.wing.half_span_m,
            lift_slope_per_rad: self.distribution_lift_coefficient(&self.gamma[0][..16]),
        };
        let regulation = self.regulation();
        let mut envelope = lfs::envelope(
            &input,
            &self.params,
            regulation,
            &mut self.state.load_factor_tables,
            &mut self.state.envelope_carry_over,
        );
        envelope.custom_tables = self.state.custom_tables;
        self.envelopes.push(LfsEnvelope {
            line: self.card_line,
            envelope,
        });
        // values in Rust number format (shortest exact representation), so
        // that they can be reused exactly e.g. in LAST cards.
        let message = format!(
            "LFS-Huellkurve: V(1..8) = VD {} VA {} V3 {} V4 {} VF {} V6 {} VS {} 2VS {}; n(13..20) = {} {} {} {} {} {} {} {}; Bauvorschrift {}{}",
            envelope.speeds_by_index[1], envelope.speeds_by_index[2], envelope.speeds_by_index[3], envelope.speeds_by_index[4], envelope.speeds_by_index[5], envelope.speeds_by_index[6], envelope.speeds_by_index[7], envelope.speeds_by_index[8],
            envelope.gust_load_factors[1], envelope.gust_load_factors[2], envelope.gust_load_factors[3], envelope.gust_load_factors[4], envelope.gust_load_factors[5], envelope.gust_load_factors[6], envelope.gust_load_factors[7], envelope.gust_load_factors[8],
            regulation.id,
            if envelope.custom_tables { " (n-Tabellen aus LAKO 999)" } else { "" }
        );
        self.diag(Severity::Info, DiagKind::Message, message);
        let symmetric_count = self.distribution_symmetry[..self.distribution_count]
            .iter()
            .take_while(|&&t| t > 0)
            .count();
        let lako_list = self.state.lako_list.clone();
        let text = self.state.lako_text_line.clone();
        let cases = lfs::collective(
            &lako_list,
            &envelope,
            &self.state.load_factor_tables,
            acrobatic,
            symmetric_count,
            &mut self.state.title_buffer,
            &text,
        );
        for case in cases {
            for note in &case.notes {
                self.diag(Severity::Warning, DiagKind::Message, note.clone());
            }
            self.case_title = case.title[4..].to_vec();
            let input = LastCardInput {
                card_load_factor: case.load_factor,
                speed_kmh: case.speed_kmh,
                distribution_numbers: case.distributions.clone(),
                ballast_marker,
                tail_correction: case.tail_correction,
                point_loads: Vec::new(),
            };
            self.run_load_case(Some(input))?;
        }
        Ok(())
    }
}
