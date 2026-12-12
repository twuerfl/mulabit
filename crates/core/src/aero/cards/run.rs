//! Run entry points: compute a whole card deck from bytes or a file.

use super::results::{LoadCaseRecord, MlthSummary, Results};
use super::Session;
use crate::input::dlff::{Diagnostic, DlffReader};
use crate::params::Params;
use crate::section::SectionStation;
use std::io::{self, Write};
use std::path::Path;

/// Options of a run.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RunOptions {
    /// model and numerics parameters
    pub params: Params,
    /// test hook: prescribe N1 per load-case number (see [`Session::n1_override`])
    pub n1_override: Vec<(usize, f64)>,
}

impl RunOptions {
    /// Default parameters, optionally overridden from a TOML file.
    pub fn from_config(path: Option<&Path>) -> Result<Self, String> {
        let params = match path {
            Some(p) => Params::from_file(p)?,
            None => Params::default(),
        };
        Ok(RunOptions {
            params,
            ..Default::default()
        })
    }
}

/// Run on a byte buffer (file content CP850/Latin-1) with options.
pub fn run_bytes(data: Vec<u8>, options: &RunOptions) -> Results {
    let mut session = Session::with_params(
        DlffReader::from_bytes(data),
        Vec::new(),
        options.params.clone(),
    );
    session.n1_override = options.n1_override.clone();
    // a Vec<u8> writer cannot fail
    let _ = session.dispatch();
    let geometry = session.geometry();
    let margins = crate::strength::evaluate(&session.sections, &options.params.strength);
    Results {
        margins,
        geometry,
        load_cases: std::mem::take(&mut session.load_cases),
        mlth_summaries: std::mem::take(&mut session.mlth_summaries),
        distributions: std::mem::take(&mut session.distribution_log),
        diagnostics: std::mem::take(&mut session.reader.diagnostics),
        envelopes: std::mem::take(&mut session.envelopes),
        sections: std::mem::take(&mut session.sections),
        rula_cards: std::mem::take(&mut session.rula_cards),
        rump_results: std::mem::take(&mut session.rump_results),
        fuselage_loads: session.fuselage.loads.clone(),
        summaries: std::mem::take(&mut session.summaries),
        lstb: std::mem::take(&mut session.lstb_results),
        deflections: std::mem::take(&mut session.deflections),
        planform: session.planform(),
        section_loads: std::mem::take(&mut session.section_loads),
        fuselage: std::mem::take(&mut session.fuselage),
        listing: session.out,
    }
}

/// Compute a file and return all load cases (text output discarded).
pub fn run_collect(
    filename: &Path,
    n1_override: &[(usize, f64)],
) -> io::Result<Vec<LoadCaseRecord>> {
    Ok(run_collect_diag(filename, n1_override)?.0)
}

/// Per MLTH card the distributions 1..n as (CA, gamma at stations 1..31) --
/// corresponds to the VERTEILUNG blocks of the listing (numbering incl. the
/// inserted roll distribution m_s+1).
pub fn run_mlth_summaries(filename: &Path) -> io::Result<Vec<MlthSummary>> {
    Ok(run_bytes(std::fs::read(filename)?, &RunOptions::default()).mlth_summaries)
}

/// Result of a listing run ([`run_file`], [`run_data`]).
pub struct ListingRun<W> {
    /// the writer the listing went to
    pub out: W,
    /// computed load cases, in listing order
    pub load_cases: Vec<LoadCaseRecord>,
    /// cross-section stations (STRT), in listing order
    pub sections: Vec<SectionStation>,
    /// diagnostics (reader + card handlers) with line reference
    pub diagnostics: Vec<Diagnostic>,
    /// false if [`run_file`] could not open the input: the listing then
    /// holds only the line ` FEHLER: kann Eingabe nicht oeffnen: <file>`
    pub input_read: bool,
}

/// Compute a file, text output to `out`.
pub fn run_file<W: Write>(
    filename: &Path,
    out: W,
    options: &RunOptions,
) -> io::Result<ListingRun<W>> {
    let mut out = out;
    let reader = match DlffReader::open(filename) {
        Some(r) => r,
        None => {
            out.write_all(b" FEHLER: kann Eingabe nicht oeffnen: ")?;
            out.write_all(filename.as_os_str().as_encoded_bytes())?;
            out.write_all(b"\n")?;
            return Ok(ListingRun {
                out,
                load_cases: Vec::new(),
                sections: Vec::new(),
                diagnostics: Vec::new(),
                input_read: false,
            });
        }
    };
    run_reader(reader, out, options)
}

/// Like [`run_file`], the deck as bytes (file content, CP850/Latin-1), e.g.
/// the deck written from a JSON input document.
pub fn run_data<W: Write>(
    data: Vec<u8>,
    out: W,
    options: &RunOptions,
) -> io::Result<ListingRun<W>> {
    run_reader(DlffReader::from_bytes(data), out, options)
}

fn run_reader<W: Write>(
    reader: DlffReader,
    out: W,
    options: &RunOptions,
) -> io::Result<ListingRun<W>> {
    let mut session = Session::with_params(reader, out, options.params.clone());
    session.n1_override = options.n1_override.clone();
    session.dispatch()?;
    Ok(ListingRun {
        diagnostics: std::mem::take(&mut session.reader.diagnostics),
        out: session.out,
        load_cases: session.load_cases,
        sections: session.sections,
        input_read: true,
    })
}

/// Load cases AND diagnostics (with line numbers).
pub fn run_collect_diag(
    filename: &Path,
    n1_override: &[(usize, f64)],
) -> io::Result<(Vec<LoadCaseRecord>, Vec<Diagnostic>)> {
    let data = std::fs::read(filename)?;
    Ok(run_collect_bytes(data, n1_override))
}

/// Like [`run_collect_diag`], input as bytes (file content, CP850/Latin-1).
pub fn run_collect_bytes(
    data: Vec<u8>,
    n1_override: &[(usize, f64)],
) -> (Vec<LoadCaseRecord>, Vec<Diagnostic>) {
    let options = RunOptions {
        n1_override: n1_override.to_vec(),
        ..Default::default()
    };
    let results = run_bytes(data, &options);
    (results.load_cases, results.diagnostics)
}

/// Cross-section tables (profile, materials, shells, webs, partition,
/// LIVT) after reading a deck of cross-section cards only (PROF, SCHI,
/// LIVT, SCHA, STEG, EINT, ENDE), with the diagnostics of the reader. For
/// sections computed with loads from outside a deck run (control
/// surfaces of a project, [`crate::section::solve_station`]).
pub fn section_tables(
    data: Vec<u8>,
    params: &Params,
) -> (crate::section::tables::SectionTables, Vec<Diagnostic>) {
    let mut session =
        Session::with_params(DlffReader::from_bytes(data), Vec::new(), params.clone());
    // a Vec<u8> writer cannot fail
    let _ = session.dispatch();
    (
        session.section_reader.tables.clone(),
        std::mem::take(&mut session.reader.diagnostics),
    )
}
