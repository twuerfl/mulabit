//! Example deck `examples/legacy/LEGACY.DAT` (generic low-wing aircraft,
//! based on public data of the Lancair Legacy; sources
//! `examples/legacy/SOURCES.md`) against the reference listing of the original
//! program `examples/legacy/LEGACY.L` (not public) (2026-12-12), computed
//! with the original parameters (`original_params.toml`, rho = 1.2454445).
//!
//! Compared are all 21 load cases (Q, MB, MD per station like
//! `listings.rs`) and the whole cross-section part line by line (SCHALE
//! blocks, 20 stations with segment table, `*T` extra print, DESIGN
//! LOADCASE, MAXIMUM SAFETY FACTOR, three summaries, BIEG) within print
//! rounding, and the LSTB block (tail data, neutral point, elevator angles
//! of the two n = 1 cases with tail correction). Fields with 7-8 significant digits (CHECK Q, RESEI, torsion
//! flows) carry the deviation of the loads (single-precision pi in the
//! original's Multhopp solver, see `listings.rs`): for them an extra 5e-7
//! relative.
//!
//! The reference listing is not part of the public export: without it the
//! listing comparisons skip (`common::fixtures`), the rest still runs.
//!
//! The deck covers BALL set 2 with exactly 4 words (the ballast centre of
//! gravity takes effect from 4 words on, not only from 5).

mod common;

use common::print_compare::{listing_lines, parse_printed_number};
use mulabit_core::listing::{half_print_unit, LOAD_REL_TOL, PRINT_ROUNDING_SLACK};
use mulabit_core::tolerance::FLOAT_EXACT;
use std::path::PathBuf;

fn example_path(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/legacy")
        .join(name)
}

/// Raw reference listing of the original program, `None` (test skips) if
/// it is not available.
fn reference_listing(name: &str) -> Option<Vec<u8>> {
    common::fixtures::workspace_file(&format!("examples/legacy/{name}"))
        .map(|path| std::fs::read(path).unwrap())
}

fn run() -> mulabit_core::aero::cards::Results {
    common::run_original(&example_path("LEGACY.DAT"), &[])
}

/// Load case of the reference listing: name, load factor N, rows (y, Q, MB, MD).
struct ListingLoadCase {
    name: String,
    load_factor: f64,
    /// (y [m], Q [N], MB [N m], MD [N m])
    rows: Vec<(f64, f64, f64, f64)>,
}

fn parse_load_cases(raw: &[u8]) -> Vec<ListingLoadCase> {
    let mut cases: Vec<ListingLoadCase> = Vec::new();
    let mut closed = false;
    for line in listing_lines(raw) {
        if line.contains(" N=") && (line.contains(". LAST ") || line.contains(". LASTFALL ")) {
            let name_start = line.find(". LAST").unwrap() + 2;
            let name_end = line.rfind(" N=").unwrap();
            cases.push(ListingLoadCase {
                name: line[name_start..name_end].trim().into(),
                load_factor: line[name_end + 3..].trim().parse().unwrap(),
                rows: Vec::new(),
            });
            closed = false;
            continue;
        }
        if let Some(case) = cases.last_mut().filter(|_| !closed) {
            let values: Vec<f64> = line
                .split_whitespace()
                .filter_map(|word| word.parse().ok())
                .collect();
            if values.len() == 8 && line.split_whitespace().count() == 8 {
                case.rows.push((values[0], values[2], values[3], values[4]));
            } else {
                closed = !case.rows.is_empty();
            }
        }
    }
    cases
}

#[test]
fn legacy_no_diagnostics() {
    let results = run();
    let diags: Vec<String> = results
        .diagnostics
        .iter()
        .map(|diag| format!("{diag:?}"))
        .collect();
    assert!(diags.is_empty(), "diagnostics:\n{}", diags.join("\n"));
}

#[test]
fn legacy_loadcases_vs_listing() {
    let Some(listing) = reference_listing("LEGACY.L") else {
        return;
    };
    let results = run();
    let listing_cases = parse_load_cases(&listing);
    assert_eq!(listing_cases.len(), 21, "NP case + 20 LAST");
    assert_eq!(results.load_cases.len(), listing_cases.len());
    let tolerance = mulabit_core::listing::tolerance;
    for (listing_case, record) in listing_cases.iter().zip(&results.load_cases) {
        assert!(
            (listing_case.load_factor - record.result.load_factor).abs() <= half_print_unit(4),
            "{}: N {} / {}",
            listing_case.name,
            listing_case.load_factor,
            record.result.load_factor
        );
        assert_eq!(listing_case.rows.len(), 20, "{}", listing_case.name);
        for &(y, q, mb, md) in &listing_case.rows {
            let k = record
                .stations_m
                .iter()
                .position(|&station_y| (station_y - y).abs() < half_print_unit(2))
                .expect("station");
            let station = &record.result.stations[k];
            assert!(
                (station.shear_force_n - q).abs() <= tolerance(q)
                    && (station.bending_moment_n_m - mb).abs() <= tolerance(mb)
                    && (station.torsion_moment_n_m - md).abs() <= tolerance(md),
                "{} y={y}: original Q {q} MB {mb} MD {md}, Rust {} {} {}",
                listing_case.name,
                station.shear_force_n,
                station.bending_moment_n_m,
                station.torsion_moment_n_m
            );
        }
    }
}

/// Numbers within print rounding of both sides plus `rel` relative, text equal.
fn same_line_rel(rust_line: &str, original_line: &str, rel: f64) -> Result<(), String> {
    let (rust_tokens, original_tokens): (Vec<&str>, Vec<&str>) = (
        rust_line.split_whitespace().collect(),
        original_line.split_whitespace().collect(),
    );
    if rust_tokens.len() != original_tokens.len() {
        return Err(format!("token count\n R {rust_line}\n B {original_line}"));
    }
    for (rust_token, original_token) in rust_tokens.iter().zip(&original_tokens) {
        match (
            parse_printed_number(rust_token),
            parse_printed_number(original_token),
        ) {
            (Some((rust_value, rust_half)), Some((original_value, original_half))) => {
                if (rust_value - original_value).abs()
                    > rust_half + original_half + rel * original_value.abs() + PRINT_ROUNDING_SLACK
                {
                    return Err(format!(
                        "{rust_token} vs {original_token}\n R {rust_line}\n B {original_line}"
                    ));
                }
            }
            _ if rust_token == original_token => {}
            _ => {
                return Err(format!(
                    "{rust_token} vs {original_token}\n R {rust_line}\n B {original_line}"
                ))
            }
        }
    }
    Ok(())
}

/// Lines of the LSTB block: three lines of tail data and neutral point,
/// the column head and one row per n = 1 case with tail correction.
const LSTB_BLOCK_LINES: usize = 6;

#[test]
fn legacy_lstb_vs_listing() {
    let Some(listing) = reference_listing("LEGACY.L") else {
        return;
    };
    let results = run();
    assert_eq!(results.lstb.len(), 1);
    let rust_lines = listing_lines(&results.listing);
    let original_lines = listing_lines(&listing);
    let block = |lines: &[String]| -> Vec<String> {
        let start = lines
            .iter()
            .position(|line| line.contains("ABSTAND"))
            .expect("LSTB block");
        lines[start..start + LSTB_BLOCK_LINES].to_vec()
    };
    for (rust_line, original_line) in block(&rust_lines).iter().zip(&block(&original_lines)) {
        if let Err(e) = same_line_rel(rust_line, original_line, 0.0) {
            panic!("LSTB: {e}");
        }
    }
    // LADA set 3 is read with all 7 words (earlier deck versions had a
    // double blank after word 3, which silently dropped t_mL, F_L, dx_NR
    // and dalpha_H): tail data in the LADA echo, neutral point with them
    let original_text = original_lines.join("\n");
    assert!(
        original_text.contains("TLTW=  .48 FLTW= 1.21 DXNR= .051"),
        "LADA set 3 incomplete"
    );
    assert!(original_text.contains("FLUGZEUGNEUTRALP. BEI 45.3 %"));
    let tail = &results.load_cases[19..21];
    assert!((tail[0].result.load_factor - 1.2733).abs() < half_print_unit(4));
    assert!((tail[1].result.load_factor - 1.1784).abs() < half_print_unit(4));
}

#[test]
fn legacy_section_vs_listing() {
    let Some(listing) = reference_listing("LEGACY.L") else {
        return;
    };
    let results = run();
    assert_eq!(results.sections.len(), 20);
    assert_eq!(results.summaries.len(), 1);
    assert_eq!(results.deflections.len(), 1);
    let rust_lines = listing_lines(&results.listing);
    let deck = listing_lines(&std::fs::read(example_path("LEGACY.DAT")).unwrap());
    // Skip the comment echo of the original (`0` + line from column 2)
    let comments: std::collections::HashSet<&str> = deck
        .iter()
        .filter(|line| line.starts_with('C') && !line[1..].trim().is_empty())
        .map(|line| &line[1..])
        .collect();
    let original_lines: Vec<String> = listing_lines(&listing)
        .into_iter()
        .filter(|line| !(line.len() > 1 && comments.contains(&line[1..])))
        .collect();
    let rust_start = rust_lines
        .iter()
        .position(|line| line.contains("SCHALE"))
        .expect("Rust: SCHALE");
    let original_start = original_lines
        .iter()
        .position(|line| line.contains("SCHALE"))
        .unwrap();
    // End of the cross-section part = start of the input echo (ENDE *P), both sides
    let rust_end = rust_lines
        .iter()
        .position(|line| line.contains("DATA OF THIS RUN"))
        .expect("Rust: echo");
    let original_end = original_lines
        .iter()
        .position(|line| line.contains("DATA OF THIS RUN"))
        .unwrap();
    let (rust_lines, original_lines) = (
        &rust_lines[rust_start..rust_end],
        &original_lines[original_start..original_end],
    );
    assert!(
        original_lines.len() > 1200,
        "{} lines",
        original_lines.len()
    );
    let mut bad = Vec::new();
    for (k, original_line) in original_lines.iter().enumerate() {
        let rust_line = rust_lines.get(k).map_or("", |line| line.as_str());
        // Column 1 = carriage control (page numbering, not reproduced)
        let (rust_line, original_line) = (
            rust_line.get(1..).unwrap_or(""),
            original_line.get(1..).unwrap_or(""),
        );
        if let Err(error) = same_line_rel(rust_line, original_line, LOAD_REL_TOL) {
            bad.push(format!("line {k}: {error}"));
        }
    }
    assert!(
        rust_lines
            .get(original_lines.len()..)
            .unwrap_or(&[])
            .iter()
            .all(|line| line.is_empty()),
        "Rust: extra lines"
    );
    assert!(
        bad.is_empty(),
        "{} deviations:\n{}",
        bad.len(),
        bad.join("\n")
    );
}

/// Plausibility: root bending moment, minimum reserve factor, structural mass.
#[test]
fn legacy_plausibility() {
    let results = run();
    let summary = &results.summaries[0];
    let root_bending_moment = results
        .load_cases
        .iter()
        .map(|case| case.result.stations[0].bending_moment_n_m)
        .fold(f64::MIN, f64::max);
    assert!(
        (25e3..32e3).contains(&root_bending_moment),
        "root MB {root_bending_moment}"
    );
    // Limit loads, design allowables, safety factor j = 1.5 (default): the
    // smallest reserve factor sits at the root and must exceed 1.
    assert_eq!(results.margins.len(), 20);
    let governing = mulabit_core::strength::governing_station(&results.margins).unwrap();
    let governing_rf = governing
        .reserve_factor
        .expect("governing station evaluated");
    assert!(
        (1.2..1.6).contains(&governing_rf),
        "minimum RF {governing_rf}"
    );
    assert!(
        governing.position_m < 0.01 && governing.governing_load_case == 11,
        "governing station {governing:?}"
    );
    assert!(results
        .margins
        .iter()
        .all(|margin| margin.reserve_factor.is_some_and(|rf| rf >= 1.0)));
    // MoS = RF - 1 with the same j
    let strength_params = mulabit_core::strength::StrengthParams {
        margin: mulabit_core::strength::MarginKind::Mos,
        ..Default::default()
    };
    let margins_of_safety = mulabit_core::strength::evaluate(&results.sections, &strength_params);
    assert!((margins_of_safety[0].margin.unwrap() - (governing_rf - 1.0)).abs() < FLOAT_EXACT);
    assert!(
        (10.0..40.0).contains(&summary.total_mass_kg),
        "TOTAL MASS {}",
        summary.total_mass_kg
    );
}

/// Input echo (ENDE *P, "DATA OF THIS RUN") line-identical from column 2.
#[test]
fn legacy_input_echo() {
    let Some(listing) = reference_listing("LEGACY.L") else {
        return;
    };
    let results = run();
    let rust_lines = listing_lines(&results.listing);
    let original_lines = listing_lines(&listing);
    let rust_echo = rust_lines
        .iter()
        .position(|line| line.contains("DATA OF THIS RUN"))
        .expect("Rust: echo");
    let original_echo = original_lines
        .iter()
        .position(|line| line.contains("DATA OF THIS RUN"))
        .unwrap();
    let trim = |lines: &[String]| -> Vec<String> {
        let mut trimmed: Vec<String> = lines
            .iter()
            .map(|line| line.get(1..).unwrap_or("").trim_end().to_string())
            .collect();
        while trimmed.last().is_some_and(|line| line.is_empty()) {
            trimmed.pop();
        }
        trimmed
    };
    assert_eq!(
        trim(&rust_lines[rust_echo..]),
        trim(&original_lines[original_echo..])
    );
}

/// ENDE `*H` (plot file of the original for an external viewer) is not
/// reproduced: the run warns once and the results are unchanged.
#[test]
fn ende_plot_option_warns_and_changes_nothing() {
    let deck_path =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/legacy/LEGACY_RUMPF.DAT");
    let deck = std::fs::read(&deck_path).unwrap();
    let text = String::from_utf8_lossy(&deck);
    let with_plot: String = text
        .lines()
        .map(|line| {
            if line.trim_end() == "ENDE" {
                "ENDE  *H".to_string()
            } else {
                line.to_string()
            }
        })
        .collect::<Vec<_>>()
        .join("\n")
        + "\n";
    let options = common::original_run_options();
    let plain = mulabit_core::aero::cards::run_bytes(deck.clone(), &options);
    let plotted = mulabit_core::aero::cards::run_bytes(with_plot.into_bytes(), &options);
    let plot_warnings = |results: &mulabit_core::aero::cards::Results| {
        results
            .diagnostics
            .iter()
            .filter(|d| d.message.starts_with("ENDE *H"))
            .count()
    };
    assert_eq!(plot_warnings(&plain), 0);
    assert_eq!(plot_warnings(&plotted), 1);
    assert_eq!(plain.distributions.len(), plotted.distributions.len());
}
