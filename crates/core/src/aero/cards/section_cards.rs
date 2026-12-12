//! Cross-section cards handled by the dispatcher itself: SCHA (print the
//! homogenised shell), STRT (wing cross sections), BIEG (deflection), RULA
//! (fuselage load cases) and RUMP (fuselage cross section). PROF, SCHI,
//! STEG, EINT and LIVT go directly to the [`SectionReader`](crate::section::cards::SectionReader).

use super::Session;
use crate::input::dlff::{DiagKind, Severity};
use crate::section::deflection;
use crate::section::listing;
use crate::section::summary::{self, SummaryKind};
use crate::section::SectionStation;
use std::io::{self, Write};

impl<W: Write> Session<W> {
    /// SCHA: layer list; print the homogenised shell immediately.
    pub(super) fn handle_scha(&mut self) -> io::Result<()> {
        if let Some((shell, print_header)) = self
            .section_reader
            .card_scha(&mut self.reader, &self.params)
        {
            let shell_print = crate::section::ShellPrint::new(
                &self.section_reader.tables,
                shell,
                0.0,
                print_header,
            );
            let mut text = String::new();
            listing::shell_block(&mut text, &shell_print, '0');
            self.out.write_all(text.as_bytes())?;
        }
        Ok(())
    }

    /// At the end of a station: merge the DESIGN table of the station into
    /// the overall list of design load cases.
    fn merge_design_cases(&mut self, station: &SectionStation) {
        let Ok(solution) = &station.result else {
            return;
        };
        let design: Vec<(usize, f64)> = solution
            .stress
            .design_load_cases
            .iter()
            .map(|d| (d.load_case, d.utilization))
            .collect();
        if !deflection::merge_design(&mut self.design_load_cases, station.input.y_m, &design) {
            let message = format!(
                "mehr als {} dimensionierende Lastfaelle insgesamt (Original: STOP) -- weitere verworfen",
                deflection::MAX_DESIGN_TOTAL
            );
            self.diag(Severity::Info, DiagKind::Message, message);
        }
    }

    /// BIEG: bending and torsion deflection per load case.
    pub(super) fn handle_bieg(&mut self) -> io::Result<()> {
        if self.fuselage_mode {
            // message; the original continues computing (F20)
            self.out
                .write_all(b" FOR FUSELAGE BIEG-LINE NOT ADMITTED\n")?;
            let message =
                "BIEG nach RULA unzulaessig (Original: Meldung, rechnet trotzdem) -- Karte verworfen"
                    .to_string();
            self.diag(Severity::Error, DiagKind::CardRejected, message);
            return Ok(());
        }
        let word_count = self.read_set_into_buffer(super::first_data_column("BIEG"));
        let load_cases: Vec<usize> = self.state.dlff_buffer[..word_count.max(0) as usize]
            .iter()
            .map(|&x| if x > 0.0 { x.trunc() as usize } else { 0 })
            .collect();
        let result = deflection::run(
            &self.section_loads,
            &self.station_store,
            &self.design_load_cases,
            &load_cases,
            self.card_line,
        );
        if let Some((k, y)) = result.missing {
            let message = format!(
                "BIEG: Station {k} (y = {y}) ohne Querschnitt (STRT) -- Biegungsrechnung unmoeglich"
            );
            self.diag(Severity::Error, DiagKind::Message, message);
        }
        self.out
            .write_all(deflection::deflection_block(&result).as_bytes())?;
        self.deflections.push(result);
        Ok(())
    }

    /// STRT: compute and print the cross section per station. A negative
    /// last value prints the summaries (the run continues).
    pub(super) fn handle_strt(&mut self) -> io::Result<()> {
        self.fuselage_mode = false;
        self.fuselage.restart();
        self.state.lstb_cases.clear();
        let card = self.section_reader.card_strt(&mut self.reader);
        let plan = self.planform();
        let load_case_count = self.load_case_counter.max(0) as usize;
        if self.section_loads.station_count() == 0 {
            let message =
                "STRT: keine Schnittlasten (LADA/Lastfaelle fehlen) -- Querschnitt nicht gerechnet"
                    .to_string();
            self.diag(Severity::Error, DiagKind::Message, message);
        }
        for &s in &card.stations_m {
            let Some(station) = crate::section::run_station(
                &self.section_reader.tables,
                &self.section_loads,
                &plan,
                load_case_count,
                card.line,
                s,
                &self.params,
            ) else {
                continue;
            };
            if let Err(e) = &station.result {
                let message = format!(
                    "STRT {s}: Querschnitt bei y = {} nicht berechenbar: {e}",
                    station.input.y_m
                );
                self.diag(Severity::Error, DiagKind::Message, message);
            } else if let Ok(solution) = &station.result {
                if solution.stress.limit_exceeded {
                    let message = format!(
                        "STRT {s}: mehr als {} Segmentzeilen bzw. {} Design-Lastfaelle (Original: STOP)",
                        crate::section::stress::MAX_SEGMENT_ROWS,
                        crate::section::stress::MAX_DESIGN_LOAD_CASES
                    );
                    self.diag(Severity::Info, DiagKind::Message, message);
                }
                if solution.stress.zero_allowable_segments > 0 {
                    let message = format!(
                        "STRT {s}: {} Segmente mit zulaessiger Spannung 0 (SCHI ohne SIGMA/TAU) -- dort nicht ausgewertet (n.a.) \
                         (Original: Division durch 0)",
                        solution.stress.zero_allowable_segments
                    );
                    self.diag(Severity::Warning, DiagKind::Message, message);
                }
            }
            let text = listing::station_block(&station);
            self.out.write_all(text.as_bytes())?;
            self.station_store.record(&station);
            self.merge_design_cases(&station);
            self.sections.push(station);
        }
        if card.ends_program {
            // summaries, then continue (an earlier version of the port ended
            // the run here)
            let plan = self.planform();
            let wing_summary = summary::build(
                &self.section_loads,
                &self.station_store,
                plan.half_span_m,
                card.line,
                SummaryKind::Wing,
            );
            self.out
                .write_all(summary::summary_block(&wing_summary).as_bytes())?;
            self.summaries.push(wing_summary);
        }
        Ok(())
    }

    /// Discard RUPL loads that no RULA card took (before `kind`).
    pub(super) fn discard_pending_fuselage_point_loads(&mut self, kind: super::CardKind) {
        let count = self.fuselage.discard_pending_point_loads();
        if count > 0 {
            let message = format!(
                "{count} RUPL-Punktlast(en) ohne folgende RULA-Karte verworfen (vor {kind:?})"
            );
            self.diag(Severity::Warning, DiagKind::Message, message);
        }
    }

    /// RULA: fuselage load cases; header at the first card.
    pub(super) fn handle_rula(&mut self) -> io::Result<()> {
        self.fuselage_mode = true;
        let Some(card) = self.fuselage.card_rula(&mut self.reader, &self.params) else {
            return Ok(());
        };
        if card.first {
            self.out.write_all(listing::rula_header().as_bytes())?;
            self.rula_cards.clear();
        }
        self.out.write_all(listing::rula_line(&card).as_bytes())?;
        self.out
            .write_all(listing::rupl_block(&card.point_loads).as_bytes())?;
        self.rula_cards.push(card);
        Ok(())
    }

    /// RUMP: fuselage cross section, SECT with flag 1 and 2; s' < 0:
    /// fuselage summaries, then continue.
    pub(super) fn handle_rump(&mut self) -> io::Result<()> {
        let Some(card) = self.section_reader.card_rump(&mut self.reader) else {
            return Ok(());
        };
        if self.fuselage.loads.station_count() == 0 {
            let message = "RUMP: keine RULA-Lasten -- Rumpfquerschnitt nicht gerechnet".to_string();
            self.diag(Severity::Error, DiagKind::Message, message);
        } else if let Some(result) = crate::section::fuselage::run_rump(
            &mut self.section_reader,
            &self.fuselage,
            &card,
            &self.params,
        ) {
            self.out
                .write_all(listing::rump_block(&result).as_bytes())?;
            self.merge_design_cases(&result.horizontal);
            self.fuselage
                .store
                .record_fuselage(&result.vertical, &result.horizontal);
            self.sections.push(result.vertical.clone());
            self.sections.push(result.horizontal.clone());
            self.rump_results.push(result);
        }
        if card.print_summaries && self.fuselage.loads.station_count() > 0 {
            // n < 0 -> n := -n, rows 2k-1/2k per station, then continue
            let fuselage = &self.fuselage;
            let fuselage_summary = summary::build(
                &fuselage.loads,
                &fuselage.store,
                fuselage.load_point_x_m,
                card.line,
                SummaryKind::Fuselage,
            );
            self.out
                .write_all(summary::summary_block(&fuselage_summary).as_bytes())?;
            self.summaries.push(fuselage_summary);
        }
        Ok(())
    }
}
