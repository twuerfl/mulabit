//! Example decks `examples/legacy/LEGACY_HLW.DAT` (horizontal tail),
//! `LEGACY_RUMPF.DAT` (aft fuselage, tail loads) and
//! `LEGACY_RUMPF_VORN.DAT` (forward fuselage, engine and nose gear loads)
//! against the reference listings of the original program
//! (2026-12-12; `.L` next to the decks), computed with the original
//! parameters (`original_params.toml`).
//!
//! Compared: every load case (Q, MB, MD per station), the whole section
//! part line by line in print rounding (from the first `SCHALE` block to
//! the input echo), and the input echo itself. Fields with 7-8 significant
//! digits carry the deviation of the loads (single-precision pi in the
//! original's Multhopp solver, see `listings.rs`): `LOAD_REL_TOL` (5e-7,
//! measured 4.9e-7) relative on top. The fuselage contour uses the exact pi (the original: a
//! single-precision pi, see `section_fuselage.rs`); the cell flows react
//! with a few units of the last digit ([`FUSELAGE_REL_TOL`]), and E*JXY of
//! the symmetric fuselage sections is rounding noise (~1e-8 of E*JX):
//! the E*JXY column gets a noise floor of [`E_FORMAT_NOISE_REL`] times the
//! largest E-format field of the line.
//!
//! The reference listings are not part of the public export: without them
//! the listing comparisons skip (`common::fixtures`), the rest still runs.
//!
//! BIEG of the horizontal tail: the MX envelope is negative (download), the
//! original mirrors the bending line (DEFECTS F19); the port prints
//! the deflection with the sign of the moment -> deflection = -original.

mod common;

use common::print_compare::{listing_lines, parse_printed_number};
use mulabit_core::aero::cards::Results;
use mulabit_core::listing::{half_print_unit, LOAD_REL_TOL, PRINT_ROUNDING_SLACK};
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

fn run(deck: &str) -> Results {
    common::run_original(&example_path(deck), &[])
}

/// Relative tolerance on top of print rounding for the fuselage decks [-]:
/// the port builds the fuselage contour with the exact pi, the original
/// with the single-precision pi; the cell and residual flows are differences of
/// large terms and react with a few units of the last digit. Measured
/// 4.0e-6; smaller values fail, larger ones would hide a wrong digit of a
/// 6-digit field.
const FUSELAGE_REL_TOL: f64 = 5e-6;
/// Noise floor of the E*JXY column of the stress summary, relative to the
/// largest E-format field of the line (E*JX). The fuselage sections are
/// symmetric, so E*JXY is a difference of large terms and pure rounding noise
/// (measured need 8.1e-10: .33199E+04 vs .33976E+04 at E*JX .959E+11 --
/// two codes summing in a different order). Applies to that column only;
/// 1e-8 leaves a margin of 12 and is still far below a printed digit of
/// E*JX (1e-5 relative).
const E_FORMAT_NOISE_REL: f64 = 1e-8;

/// Load case of the reference listing: title, load factor N, rows.
struct ListingLoadCase {
    title: String,
    load_factor: f64,
    rows: Vec<ListingRow>,
}

/// One station row of a listing load case.
struct ListingRow {
    y_m: f64,
    shear_force_n: f64,
    bending_moment_n_m: f64,
    torsion_moment_n_m: f64,
}

fn parse_load_cases(raw: &[u8]) -> Vec<ListingLoadCase> {
    let mut cases: Vec<ListingLoadCase> = Vec::new();
    let mut closed = false;
    for line in listing_lines(raw) {
        if line.contains(" N=") && (line.contains(". LAST ") || line.contains(". LASTFALL ")) {
            let title_start = line.find(". LAST").unwrap() + 2;
            let n_pos = line.rfind(" N=").unwrap();
            cases.push(ListingLoadCase {
                title: line[title_start..n_pos].trim().into(),
                load_factor: line[n_pos + 3..].trim().parse().unwrap(),
                rows: Vec::new(),
            });
            closed = false;
            continue;
        }
        if let Some(case) = cases.last_mut().filter(|_| !closed) {
            let values: Vec<f64> = line
                .split_whitespace()
                .filter_map(|w| w.parse().ok())
                .collect();
            if values.len() == 8 && line.split_whitespace().count() == 8 {
                case.rows.push(ListingRow {
                    y_m: values[0],
                    shear_force_n: values[2],
                    bending_moment_n_m: values[3],
                    torsion_moment_n_m: values[4],
                });
            } else {
                closed = !case.rows.is_empty();
            }
        }
    }
    cases
}

/// Numbers equal in print rounding of both sides plus `rel_tol`, text
/// equal. `negated_token`: token index whose original value is negated
/// (BIEG deflection).
fn same_rel(
    rust_line: &str,
    original_line: &str,
    rel_tol: f64,
    negated_token: Option<usize>,
) -> Result<(), String> {
    let rust_tokens: Vec<&str> = rust_line.split_whitespace().collect();
    let original_tokens: Vec<&str> = original_line.split_whitespace().collect();
    if rust_tokens.len() != original_tokens.len() {
        return Err(format!("token count\n R {rust_line}\n B {original_line}"));
    }
    // E*JXY column: the third E-format field of a line of the stress
    // summary (E*JX, E*JY, E*JXY)
    let e_format_indices: Vec<usize> = original_tokens
        .iter()
        .enumerate()
        .filter(|(_, t)| t.contains('E') && parse_printed_number(t).is_some())
        .map(|(i, _)| i)
        .collect();
    let exy_index = (e_format_indices.len() == 3).then(|| e_format_indices[2]);
    let noise_floor = E_FORMAT_NOISE_REL
        * e_format_indices
            .iter()
            .filter_map(|&i| parse_printed_number(original_tokens[i]))
            .map(|(value, _)| value.abs())
            .fold(0.0, f64::max);
    for (i, (rust_token, original_token)) in rust_tokens.iter().zip(&original_tokens).enumerate() {
        match (
            parse_printed_number(rust_token),
            parse_printed_number(original_token),
        ) {
            (Some((rust_value, rust_half_ulp)), Some((original_value, original_half_ulp))) => {
                let original_value = if negated_token == Some(i) {
                    -original_value
                } else {
                    original_value
                };
                let floor = if exy_index == Some(i) {
                    noise_floor
                } else {
                    0.0
                };
                let allowed = rust_half_ulp
                    + original_half_ulp
                    + rel_tol * original_value.abs()
                    + floor
                    + PRINT_ROUNDING_SLACK;
                if (rust_value - original_value).abs() > allowed {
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

/// Listing lines of the original without the comment echo (`0` + line from
/// column 2) of the deck's `C` lines.
fn listing_without_comments(deck: &str, listing: &[u8]) -> Vec<String> {
    let deck_lines = listing_lines(&std::fs::read(example_path(deck)).unwrap());
    let comments: std::collections::HashSet<&str> = deck_lines
        .iter()
        .filter(|l| l.starts_with('C') && !l[1..].trim().is_empty())
        .map(|l| &l[1..])
        .collect();
    listing_lines(listing)
        .into_iter()
        .filter(|l| !(l.len() > 1 && comments.contains(&l[1..])))
        .collect()
}

/// Compare from the first line containing `start` up to the input echo
/// (skipped without the reference listing).
fn section_vs_listing(
    results: &Results,
    deck: &str,
    listing: &str,
    rel_tol: f64,
    min_lines: usize,
    deflection_mirrored: bool,
) {
    const START: &str = "SCHALE";
    const ECHO: &str = "DATA OF THIS RUN";
    let Some(listing) = reference_listing(listing) else {
        return;
    };
    let rust = listing_lines(&results.listing);
    let original = listing_without_comments(deck, &listing);
    let rust_start = rust
        .iter()
        .position(|l| l.contains(START))
        .expect("Rust: start");
    let original_start = original
        .iter()
        .position(|l| l.contains(START))
        .expect("listing: start");
    let rust_echo = rust
        .iter()
        .position(|l| l.contains(ECHO))
        .expect("Rust: echo");
    let original_echo = original.iter().position(|l| l.contains(ECHO)).unwrap();
    let (rust, original) = (
        &rust[rust_start..rust_echo],
        &original[original_start..original_echo],
    );
    assert!(
        original.len() > min_lines,
        "{deck}: {} lines",
        original.len()
    );
    let mut deviations = Vec::new();
    let mut in_deflection = false;
    for (k, original_line) in original.iter().enumerate() {
        let rust_line = rust.get(k).map_or("", |s| s.as_str());
        if original_line.contains("DURCHBIEGUNG LASTFALL") {
            in_deflection = true;
        }
        // F19: deflection (3rd column of the BIEG rows) = -original
        let negated_token =
            (deflection_mirrored && in_deflection && original_line.split_whitespace().count() == 5)
                .then_some(2);
        // column 1 = carriage control (paging, not reproduced)
        let rust_line = rust_line.get(1..).unwrap_or("");
        let original_line = original_line.get(1..).unwrap_or("");
        if let Err(e) = same_rel(rust_line, original_line, rel_tol, negated_token) {
            deviations.push(format!("line {k}: {e}"));
        }
    }
    assert!(
        rust.get(original.len()..)
            .unwrap_or(&[])
            .iter()
            .all(|l| l.is_empty()),
        "{deck}: Rust has extra lines"
    );
    assert!(
        deviations.is_empty(),
        "{deck}: {} deviations:\n{}",
        deviations.len(),
        deviations.join("\n")
    );
}

/// Input echo line-identical (skipped without the reference listing).
fn input_echo(results: &Results, listing: &str) {
    let Some(listing) = reference_listing(listing) else {
        return;
    };
    let rust = listing_lines(&results.listing);
    let original = listing_lines(&listing);
    let rust_echo = rust
        .iter()
        .position(|l| l.contains("DATA OF THIS RUN"))
        .expect("Rust: echo");
    let original_echo = original
        .iter()
        .position(|l| l.contains("DATA OF THIS RUN"))
        .unwrap();
    let trim = |lines: &[String]| -> Vec<String> {
        let mut lines: Vec<String> = lines
            .iter()
            .map(|l| l.get(1..).unwrap_or("").trim_end().to_string())
            .collect();
        while lines.last().is_some_and(|l| l.is_empty()) {
            lines.pop();
        }
        lines
    };
    assert_eq!(trim(&rust[rust_echo..]), trim(&original[original_echo..]));
}

fn no_diagnostics(results: &Results) {
    let diagnostics: Vec<String> = results
        .diagnostics
        .iter()
        .map(|d| format!("{d:?}"))
        .collect();
    assert!(
        diagnostics.is_empty(),
        "diagnostics:\n{}",
        diagnostics.join("\n")
    );
}

/// Largest utilisation J over all computed sections.
fn max_utilization(results: &Results) -> f64 {
    results
        .sections
        .iter()
        .filter_map(|station| station.result.as_ref().ok())
        .map(|solution| solution.stress.max_utilization.expect("station evaluated"))
        .fold(0.0, f64::max)
}

// ------------------------------------------------------------ horizontal tail

#[test]
fn hlw_no_diagnostics() {
    no_diagnostics(&run("LEGACY_HLW.DAT"));
}

#[test]
fn hlw_loadcases_vs_listing() {
    let Some(listing) = reference_listing("LEGACY_HLW.L") else {
        return;
    };
    let results = run("LEGACY_HLW.DAT");
    let listing_cases = parse_load_cases(&listing);
    assert_eq!(listing_cases.len(), 19, "2 neutral point cases + 17 LAST");
    assert_eq!(results.load_cases.len(), listing_cases.len());
    let tolerance = mulabit_core::listing::tolerance;
    for (listing_case, rust_case) in listing_cases.iter().zip(&results.load_cases) {
        assert!(
            (listing_case.load_factor - rust_case.result.load_factor).abs() <= half_print_unit(4),
            "{}: N {} / {}",
            listing_case.title,
            listing_case.load_factor,
            rust_case.result.load_factor
        );
        assert_eq!(listing_case.rows.len(), 13, "{}", listing_case.title);
        for row in &listing_case.rows {
            let station = rust_case
                .stations_m
                .iter()
                .position(|&y_m| (y_m - row.y_m).abs() < half_print_unit(3))
                .expect("station");
            let loads = &rust_case.result.stations[station];
            assert!(
                (loads.shear_force_n - row.shear_force_n).abs() <= tolerance(row.shear_force_n)
                    && (loads.bending_moment_n_m - row.bending_moment_n_m).abs()
                        <= tolerance(row.bending_moment_n_m)
                    && (loads.torsion_moment_n_m - row.torsion_moment_n_m).abs()
                        <= tolerance(row.torsion_moment_n_m),
                "{} y={}: original Q {} MB {} MD {}, Rust {} {} {}",
                listing_case.title,
                row.y_m,
                row.shear_force_n,
                row.bending_moment_n_m,
                row.torsion_moment_n_m,
                loads.shear_force_n,
                loads.bending_moment_n_m,
                loads.torsion_moment_n_m
            );
        }
    }
}

#[test]
fn hlw_section_vs_listing() {
    let results = run("LEGACY_HLW.DAT");
    assert_eq!(results.sections.len(), 13);
    assert_eq!(results.summaries.len(), 1);
    assert_eq!(results.deflections.len(), 1);
    section_vs_listing(
        &results,
        "LEGACY_HLW.DAT",
        "LEGACY_HLW.L",
        LOAD_REL_TOL,
        600,
        true,
    );
}

#[test]
fn hlw_input_echo() {
    input_echo(&run("LEGACY_HLW.DAT"), "LEGACY_HLW.L");
}

/// Plausibility: root bending moment of one half (limit), utilisation,
/// structural mass of one half (skins, spar, webs).
#[test]
fn hlw_plausibility() {
    let results = run("LEGACY_HLW.DAT");
    let root_moment_n_m = results
        .load_cases
        .iter()
        .map(|case| case.result.stations[0].bending_moment_n_m.abs())
        .fold(0.0, f64::max);
    assert!(
        (1.2e3..1.8e3).contains(&root_moment_n_m),
        "root MB {root_moment_n_m}"
    );
    let utilization = max_utilization(&results);
    assert!(
        (0.3..1.0 / 1.5).contains(&utilization),
        "max J {utilization} (RF = 1/(1.5 J) must be > 1)"
    );
    let mass_kg = results.summaries[0].total_mass_kg;
    assert!((1.0..4.0).contains(&mass_kg), "TOTAL MASS {mass_kg}");
}

// ------------------------------------------------------------ fuselage

#[test]
fn aft_fuselage_no_diagnostics() {
    no_diagnostics(&run("LEGACY_RUMPF.DAT"));
    no_diagnostics(&run("LEGACY_RUMPF_VORN.DAT"));
}

#[test]
fn aft_fuselage_vs_listing() {
    let results = run("LEGACY_RUMPF.DAT");
    assert_eq!(results.summaries.len(), 1);
    section_vs_listing(
        &results,
        "LEGACY_RUMPF.DAT",
        "LEGACY_RUMPF.L",
        FUSELAGE_REL_TOL,
        250,
        false,
    );
}

#[test]
fn forward_fuselage_vs_listing() {
    let results = run("LEGACY_RUMPF_VORN.DAT");
    section_vs_listing(
        &results,
        "LEGACY_RUMPF_VORN.DAT",
        "LEGACY_RUMPF_VORN.L",
        FUSELAGE_REL_TOL,
        150,
        false,
    );
}

#[test]
fn fuselage_input_echo() {
    input_echo(&run("LEGACY_RUMPF.DAT"), "LEGACY_RUMPF.L");
    input_echo(&run("LEGACY_RUMPF_VORN.DAT"), "LEGACY_RUMPF_VORN.L");
}

/// Plausibility: utilisation of the minimum-gauge sandwich shells (RF =
/// 1/(1.5 J) well above 1).
#[test]
fn aft_fuselage_plausibility() {
    for (deck, low, high) in [
        ("LEGACY_RUMPF.DAT", 0.1, 0.4),
        ("LEGACY_RUMPF_VORN.DAT", 0.05, 0.3),
    ] {
        let utilization = max_utilization(&run(deck));
        assert!(
            (low..high).contains(&utilization),
            "{deck}: max J {utilization}"
        );
    }
}

/// The original allows at most 15 distributions per planform (basic + 14
/// ALS): a first draft of LEGACY_HLW.DAT with 17 ALS in one block stopped
/// the original program at the 15th ALS card with
/// `BEREICHSUEBERSCHREITUNG BEI ZEILE ALS` (2026-12-12). The port computes on and warns at that card.
#[test]
fn more_than_15_distributions_warns() {
    use mulabit_core::input::dlff::{DiagKind, Severity};
    let deck = String::from_utf8_lossy(&std::fs::read(example_path("LEGACY_HLW.DAT")).unwrap())
        .into_owned();
    let deck_lines: Vec<&str> = deck.split("\r\n").collect();
    let first_als = deck_lines
        .iter()
        .position(|l| l.starts_with("ALS "))
        .unwrap();
    let mut modified: Vec<String> = deck_lines[..first_als]
        .iter()
        .map(|s| s.to_string())
        .collect();
    modified.extend((0..15).map(|_| deck_lines[first_als].to_string()));
    modified.push("MLTH 2.985 0.25".into());
    modified.push("ENDE".into());
    let options = common::original_run_options();
    let results =
        mulabit_core::aero::cards::run_bytes(modified.join("\r\n").into_bytes(), &options);
    let warnings: Vec<_> = results
        .diagnostics
        .iter()
        .filter(|d| {
            d.severity == Severity::Warning
                && d.kind == DiagKind::Message
                && d.message.contains("BEREICH")
        })
        .collect();
    assert_eq!(warnings.len(), 1, "{:?}", results.diagnostics);
    assert_eq!(warnings[0].line, Some(first_als + 15));
}

/// Strength margins of a fuselage deck: one entry per RUMP card (vertical
/// and horizontal run combined), at the fuselage station x, with the
/// original's J of the card ("MAXIMUM SAFETY FACTOR", printed after the
/// horizontal run).
#[test]
fn fuselage_margins_one_per_rump_card() {
    use mulabit_core::strength::StationAxis;
    let results = run("LEGACY_RUMPF.DAT");
    let rump_cards = [3.5, 4.0, 4.5, 5.0, 5.5];
    assert_eq!(results.sections.len(), 2 * rump_cards.len());
    assert_eq!(results.margins.len(), rump_cards.len());
    for (margin, x_m) in results.margins.iter().zip(rump_cards) {
        assert_eq!(margin.axis, StationAxis::Fuselage);
        assert!(
            (margin.position_m - x_m).abs() < half_print_unit(3),
            "{margin:?}"
        );
        let horizontal = &results.sections[margin.section_index];
        let stress = &horizontal.result.as_ref().unwrap().stress;
        assert_eq!(margin.utilization, stress.max_utilization, "{margin:?}");
        assert!(
            margin.utilization.is_some_and(|u| u > 0.0)
                && margin.reserve_factor.is_some_and(f64::is_finite),
            "{margin:?}"
        );
    }
    let governing = mulabit_core::strength::governing_station(&results.margins).unwrap();
    assert_eq!(governing.governing_load_case, 14);
    let report = mulabit_core::strength::report(
        &results.sections,
        &common::original_run_options().params.strength,
    );
    assert!(
        report.contains("x [m]") && report.contains("at x = 5.500 m"),
        "{report}"
    );
    assert!(!report.contains("inf"), "{report}");
}
