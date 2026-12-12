//! Shared test reference of the cross-section part: parse the reference
//! listing (station blocks, SCHALE blocks), read the aero reference values of the original
//! and compare the cross section against the listing within print rounding.
//!
//! Tolerances: half a unit of the last printed digit plus the relative load
//! share `load_rel` (deviation of the section loads from the original) for the
//! load-dependent columns; the printed cross-section quantities are linear
//! in the loads.

#![allow(dead_code, clippy::needless_range_loop)]

use mulabit_core::consts::G0;
use mulabit_core::input::dlff::DlffReader;
use mulabit_core::params::Params;
use mulabit_core::section::cards::SectionReader;
use mulabit_core::section::station_input::{CutLoads, Planform, SectionLoads};
use mulabit_core::section::{run_station, SectionSolution, SectionStation};
use std::path::Path;

/// kgf -> N: the original computes with the single-precision g widened to
/// 9.806650161743164 (REAL*4 constants, see `core::consts`),
/// the core with G0 = 9.80665 -> relative 1.649e-8 in all moduli and
/// allowable stresses derived from kgf/cm^2 cards. Computed from the two
/// values (physics of the representation, not a tuning value); measured
/// need 1.55e-8.
pub const GRAVITY_REL_DIFF: f64 = (G0 as f32 as f64 - G0) / G0;

/// Largest accepted deviation in half print units [-]: one half unit plus
/// a relative slack of 1e-9 for the original representation of decimal
/// values exactly on a rounding boundary (e.g. 115.7 vs 115.75). Chosen by
/// the port: measured need 2.3e-13 slack; 1e-9 covers 7-digit fields with
/// margin. Larger values would accept a wrong last digit.
pub const MAX_HALF_UNITS: f64 = 1.0 + 1e-9;

// ---------------------------------------------------------------- aero dump
/// Envelope and geometry of one station in the aero dump.
#[derive(Clone, Copy, Default, Debug)]
pub struct DumpStation {
    pub y_m: f64,
    pub env_bending_moment_n_m: f64,
    pub env_shear_force_n: f64,
    pub env_torsion_moment_n_m: f64,
    /// x factor F of the station
    pub x_factor: f64,
}

/// Section loads of one station in one load case (stored as single
/// precision in the original).
#[derive(Clone, Copy, Debug)]
pub struct DumpLoadCaseLoads {
    pub station: usize,
    pub load_case: usize,
    pub shear_force_n: f64,
    pub bending_moment_n_m: f64,
    pub torsion_moment_n_m: f64,
}

/// Aero interface from the reference values of the original program
/// (proprietary fixture).
#[derive(Default)]
pub struct AeroDump {
    pub load_case_count: usize,
    /// Station k (0..n+1 in the dump, 1..n valid)
    pub stations: Vec<DumpStation>,
    pub load_case_loads: Vec<DumpLoadCaseLoads>,
    /// UMR set 1 (y, chord) and set 2 (y, x_leading_edge) as read [m]
    pub umr_chord_pairs: Vec<f64>,
    pub umr_leading_edge_pairs: Vec<f64>,
}

impl AeroDump {
    pub fn read(path: &Path) -> AeroDump {
        let text = std::fs::read_to_string(path).unwrap();
        let mut dump = AeroDump::default();
        for line in text.lines() {
            let words: Vec<&str> = line.split_whitespace().collect();
            let number = |i: usize| words[i].parse::<f64>().unwrap();
            let all_numbers = || {
                words[1..]
                    .iter()
                    .map(|token| token.parse::<f64>().unwrap())
                    .collect::<Vec<f64>>()
            };
            match words.first().copied() {
                Some("nlc") => dump.load_case_count = words[1].parse().unwrap(),
                Some("geom") => {
                    let k: usize = words[1].parse().unwrap();
                    if dump.stations.len() <= k {
                        dump.stations.resize(k + 1, DumpStation::default());
                    }
                    dump.stations[k] = DumpStation {
                        y_m: number(2),
                        env_bending_moment_n_m: number(3),
                        env_shear_force_n: number(4),
                        env_torsion_moment_n_m: number(5),
                        x_factor: number(6),
                    };
                }
                Some("lc") => dump.load_case_loads.push(DumpLoadCaseLoads {
                    station: words[1].parse().unwrap(),
                    load_case: words[2].parse().unwrap(),
                    shear_force_n: number(3),
                    bending_moment_n_m: number(4),
                    torsion_moment_n_m: number(5),
                }),
                Some("chord") => dump.umr_chord_pairs = all_numbers(),
                Some("xle") => dump.umr_leading_edge_pairs = all_numbers(),
                _ => {}
            }
        }
        dump
    }

    /// Number of stations (`geom` 0..n+1 in the dump, 1..n valid).
    pub fn station_count(&self) -> usize {
        self.stations.len().saturating_sub(2)
    }

    /// Section loads of the original as input of the cross-section part (the
    /// load case of the envelope is not in the dump -> 0).
    pub fn section_loads(&self) -> SectionLoads {
        let count = self.station_count();
        let column = |get: fn(&DumpStation) -> f64| {
            (0..=count)
                .map(|k| if k == 0 { 0.0 } else { get(&self.stations[k]) })
                .collect::<Vec<f64>>()
        };
        let mut per_load_case =
            vec![vec![CutLoads::default(); count + 1]; self.load_case_count + 1];
        for loads in &self.load_case_loads {
            per_load_case[loads.load_case][loads.station] = CutLoads {
                shear_force_n: loads.shear_force_n,
                bending_moment_n_m: loads.bending_moment_n_m,
                torsion_moment_n_m: loads.torsion_moment_n_m,
            };
        }
        SectionLoads {
            y_m: column(|s| s.y_m),
            x_factor: column(|s| s.x_factor),
            env_shear_force_n: column(|s| s.env_shear_force_n),
            env_bending_moment_n_m: column(|s| s.env_bending_moment_n_m),
            env_torsion_moment_n_m: column(|s| s.env_torsion_moment_n_m),
            env_shear_force_lc: vec![0; count + 1],
            env_bending_moment_lc: vec![0; count + 1],
            env_torsion_moment_lc: vec![0; count + 1],
            per_load_case,
        }
    }

    pub fn planform(&self) -> Planform {
        Planform::from_umr(&self.umr_chord_pairs, &self.umr_leading_edge_pairs)
    }
}

/// Compute the cross-section cards of a deck with given section loads (card
/// reader like the dispatcher: UMR resets the cross-section tables, all
/// other cards are skipped).
pub fn run_section_cards(
    data: Vec<u8>,
    loads: &SectionLoads,
    planform: &Planform,
    load_case_count: usize,
    params: &Params,
) -> Vec<SectionStation> {
    run_section_cards_with(data, loads, planform, load_case_count, params, |_| {})
}

/// [`run_section_cards`] with `modify` applied to the cross-section tables
/// before every STRT card (degenerate-input tests).
pub fn run_section_cards_with(
    data: Vec<u8>,
    loads: &SectionLoads,
    planform: &Planform,
    load_case_count: usize,
    params: &Params,
    modify: impl Fn(&mut mulabit_core::section::tables::SectionTables),
) -> Vec<SectionStation> {
    let mut reader = DlffReader::from_bytes(data);
    let mut section = SectionReader::new(params);
    let mut out = Vec::new();
    while let Some(name) = reader.next_card() {
        match &name {
            b"UMR " => section.umr_reset(),
            b"PROF" => section.card_prof(&mut reader, params),
            b"SCHI" => section.card_schi(&mut reader, params),
            b"SCHA" => {
                section.card_scha(&mut reader, params);
            }
            b"STEG" => section.card_steg(&mut reader),
            b"EINT" => section.card_eint(&mut reader),
            b"LIVT" => section.card_livt(&mut reader),
            b"STRT" => {
                modify(&mut section.tables);
                let card = section.card_strt(&mut reader);
                for &station_y in &card.stations_m {
                    if let Some(station) = run_station(
                        &section.tables,
                        loads,
                        planform,
                        load_case_count,
                        card.line,
                        station_y,
                        params,
                    ) {
                        out.push(station);
                    }
                }
                if card.ends_program {
                    break;
                }
            }
            b"ENDE" => break,
            _ => {}
        }
    }
    out
}

/// Compute a fuselage deck (RULA/RUMP, without aero part) like the
/// dispatcher: cross-section cards, RULA load cases, per RUMP card SECT
/// with flag 1 and 2.
pub fn run_fuselage_cards(
    data: Vec<u8>,
    params: &Params,
    contour_fn: mulabit_core::section::fuselage::ContourFn,
) -> (
    Vec<mulabit_core::section::fuselage::RulaCard>,
    Vec<mulabit_core::section::fuselage::RumpResult>,
    Option<mulabit_core::section::summary::Summary>,
) {
    use mulabit_core::section::fuselage::{run_rump_with, Fuselage};
    use mulabit_core::section::summary::{build, SummaryKind};
    let mut reader = DlffReader::from_bytes(data);
    let mut section = SectionReader::new(params);
    let mut fuselage = Fuselage::default();
    let (mut rula_cards, mut rump_results, mut summary) = (Vec::new(), Vec::new(), None);
    while let Some(name) = reader.next_card() {
        match &name {
            b"UMR " => {
                section.umr_reset();
                fuselage.reset();
            }
            b"PROF" => section.card_prof(&mut reader, params),
            b"SCHI" => section.card_schi(&mut reader, params),
            b"SCHA" => {
                section.card_scha(&mut reader, params);
            }
            b"STEG" => section.card_steg(&mut reader),
            b"EINT" => section.card_eint(&mut reader),
            b"LIVT" => section.card_livt(&mut reader),
            b"RULA" => rula_cards.extend(fuselage.card_rula(&mut reader, params)),
            b"RUMP" => {
                if let Some(card) = section.card_rump(&mut reader) {
                    if let Some(result) =
                        run_rump_with(&mut section, &fuselage, &card, params, contour_fn)
                    {
                        fuselage
                            .store
                            .record_fuselage(&result.vertical, &result.horizontal);
                        rump_results.push(result);
                    }
                    if card.print_summaries {
                        summary = Some(build(
                            &fuselage.loads,
                            &fuselage.store,
                            fuselage.load_point_x_m,
                            card.line,
                            SummaryKind::Fuselage,
                        ));
                        break;
                    }
                }
            }
            b"ENDE" => break,
            _ => {}
        }
    }
    (rula_cards, rump_results, summary)
}

// ---------------------------------------------------------------- listing
/// One station block of the reference listing.
#[derive(Default, Debug)]
pub struct ListingStationBlock {
    /// Header: y, MX, MZ (line `QUERSCHNITT-BELASTUNG`), then Q, MT
    /// (line `QUERKRAFT Q=`)
    pub header: Vec<f64>,
    /// `CHECK Q=` line: Q, QH, Q(INT), QH(INT)
    pub shear_check: Vec<f64>,
    /// Segment table: a cell row `[cell area]` or a segment row with the 17
    /// columns of [`segment_rows_of`]
    pub rows: Vec<Vec<f64>>,
    /// DESIGN LOADCASE rows: load case, J, JN, JT
    pub design_rows: Vec<Vec<f64>>,
    /// MAXIMUM SAFETY FACTOR line: value, load case
    pub max_safety_factor: Vec<f64>,
    /// SCHALE blocks before the header: (shell, 11 values)
    pub shells: Vec<(usize, Vec<f64>)>,
    /// Error path instead of the header: subdivision section (NEN)
    pub error_section: Option<i32>,
}

/// All numbers of a text (sequences of digits, `.` and `-`).
pub fn parse_numbers(text: &str) -> Vec<f64> {
    text.split(|c: char| !(c.is_ascii_digit() || c == '.' || c == '-'))
        .filter(|token| !token.is_empty() && *token != "-" && *token != ".")
        .map(|token| token.parse().unwrap())
        .collect()
}

/// Value line of a SCHALE block in fixed columns (F7.2, 3F6.2, F6.3,
/// 6F9.0); wide moduli fill their field without separator.
fn parse_shell_values(line: &str) -> Vec<f64> {
    let widths = [7, 6, 6, 6, 6, 9, 9, 9, 9, 9, 9];
    let mut position = 0;
    widths
        .iter()
        .map(|&width| {
            let field = line.get(position..position + width).unwrap_or("").trim();
            position += width;
            field.parse().unwrap()
        })
        .collect()
}

/// Station blocks of an reference listing (header `QUERSCHNITT-BELASTUNG`
/// or the error line `NEN=.. FEHLER BEI EINTEILUNG`).
pub fn parse_section_listing(path: &Path) -> Vec<ListingStationBlock> {
    let raw = std::fs::read(path).unwrap();
    let text: String = raw.iter().map(|&byte| byte as char).collect();
    let mut out: Vec<ListingStationBlock> = Vec::new();
    let mut pending_check: Vec<f64> = Vec::new();
    let mut pending_shells: Vec<(usize, Vec<f64>)> = Vec::new();
    let mut current_shell = 0usize;
    let mut in_design = false;
    let mut after_header = false;
    let mut lines = text.lines().peekable();
    while let Some(line) = lines.next() {
        if line.get(1..7) == Some("SCHALE") {
            current_shell = line[7..10].trim().parse().unwrap();
            continue;
        }
        if line.starts_with("    D    DS   DN") {
            if let Some(values) = lines.next() {
                pending_shells.push((current_shell, parse_shell_values(values)));
            }
            continue;
        }
        if line.starts_with("0CHECK Q=") {
            pending_check = parse_numbers(&line[1..]);
            continue;
        }
        let is_error = line.get(1..5) == Some("NEN=") && line.contains("FEHLER BEI EINTEILUNG");
        if is_error || line.contains("QUERSCHNITT-BELASTUNG BEI Y=") {
            // Shells printed after the previous header belong to this
            // station (only those homogenised in the contour walk)
            let shells = if after_header || out.is_empty() {
                std::mem::take(&mut pending_shells)
            } else {
                Vec::new()
            };
            let mut block = ListingStationBlock {
                shear_check: std::mem::take(&mut pending_check),
                shells,
                ..Default::default()
            };
            if is_error {
                block.error_section = Some(parse_numbers(&line[5..])[0] as i32);
            } else {
                let values = parse_numbers(line.split("Y=").nth(1).unwrap());
                block.header = vec![values[0], values[1], values[2]];
            }
            out.push(block);
            after_header = true;
            in_design = false;
            continue;
        }
        let Some(block) = out.last_mut() else {
            continue;
        };
        if line.starts_with(" QUERKRAFT Q=") && block.header.len() == 3 {
            let values = parse_numbers(line);
            block.header.push(values[0]);
            block.header.push(values[1]);
            continue;
        }
        if line
            .get(1..)
            .is_some_and(|rest| rest.starts_with("DESIGN LOADCASE"))
        {
            in_design = true;
            continue;
        }
        if line.contains("MAXIMUM SAFETY FACTOR") {
            block.max_safety_factor = parse_numbers(line);
            in_design = false;
            pending_shells.clear();
            continue;
        }
        if in_design {
            let values = parse_numbers(line);
            if values.len() == 4 {
                block.design_rows.push(values);
            }
            continue;
        }
        let mut words: Vec<&str> = line.split_whitespace().collect();
        // A(CM) >= 100 fills its F6.2 field and fuses with NR (I3):
        // `  2142.26` = shell 2, A 142.26 (a root station, ZONE 1)
        if words.len() == 16
            && words[0].parse::<i32>().is_ok()
            && words[5].len() > 6
            && words[5].find('.') == Some(words[5].len() - 3)
        {
            let fused = words.remove(5);
            let (shell, area) = fused.split_at(fused.len() - 6);
            words.insert(5, area);
            words.insert(5, shell);
        }
        if words.len() == 4 && words[0] == "ZELLE" {
            block.rows.push(vec![words[2].parse().unwrap()]);
        } else if words.len() == 17
            && words[0].parse::<i32>().is_ok()
            && words[5].parse::<i32>().is_ok()
        {
            block.rows.push(
                words
                    .iter()
                    .map(|token| token.parse::<f64>().unwrap())
                    .collect(),
            );
        }
    }
    out
}

/// Solution of a station that must be computable.
pub fn solution(station: &SectionStation) -> &SectionSolution {
    station.result.as_ref().expect("station computable")
}

/// Segment table rows like the listing: a cell row `[cell area]` before the
/// segments of each cell, then per segment the 17 columns
/// J, X1, Y1, X2, Y2, NR, A, H, SIGMA1, SIGMA2, TAU1, TAU2, TAUt, JM1, LD1, JM2, LD2.
pub fn segment_rows_of(solution: &SectionSolution) -> Vec<Vec<f64>> {
    let mut rows = Vec::new();
    let mut cell = 0;
    for segment in &solution.stress.segments {
        if segment.cell != cell {
            cell = segment.cell;
            rows.push(vec![solution.stress.cells[cell - 1].area_cm2]);
        }
        if segment.connector {
            continue;
        }
        rows.push(vec![
            segment.zone as f64,
            segment.x1_cm,
            segment.y1_cm,
            segment.x2_cm,
            segment.y2_cm,
            segment.laminate as f64,
            segment.arc_length_cm,
            segment.thickness_cm,
            segment.sigma_start_n_per_cm2,
            segment.sigma_end_n_per_cm2,
            segment.tau_shear_start_n_per_cm2,
            segment.tau_shear_end_n_per_cm2,
            segment.tau_torsion_n_per_cm2,
            // reference decks carry allowables: every segment is evaluated
            segment.utilization_start.expect("segment evaluated"),
            segment.load_case_start as f64,
            segment.utilization_end.expect("segment evaluated"),
            segment.load_case_end as f64,
        ]);
    }
    rows
}

/// Deviation in half print units; the load share (load_rel |mine|) is
/// subtracted first.
pub fn deviation_half_units(listing: f64, mine: f64, half_unit: f64, load_rel: f64) -> f64 {
    (((listing - mine).abs() - load_rel * mine.abs()).max(0.0)) / half_unit
}

/// Largest deviations of a station, in half print units (except
/// `shear_check_rel`).
#[derive(Debug, Default)]
pub struct StationDeviation {
    pub row_count: usize,
    pub sigma: f64,
    pub tau_shear: f64,
    pub tau_torsion: f64,
    pub utilization: f64,
    pub design: f64,
    pub max_safety_factor: f64,
    pub header: f64,
    /// |Q(INT)_listing - Q(INT)_rust| / |Q| (relative, not half units)
    pub shear_check_rel: f64,
}

/// Station against its listing block (header, CHECK Q, segment rows, DESIGN,
/// MAX SF) within print rounding + `load_rel`; panics when exceeded.
pub fn compare_station(
    tag: &str,
    block: &ListingStationBlock,
    station: &SectionStation,
    load_rel: f64,
) -> StationDeviation {
    // Columns: 0 J, 1-4 X1 Y1 X2 Y2, 5 NR, 6 A, 7 H, 8/9 SIGMA, 10/11 TAU, 12 TAUt, 13 JM1, 14 LD1, 15 JM2, 16 LD2
    // (half unit 0 = compared exactly)
    let half_unit = [
        0.0, 0.05, 0.05, 0.05, 0.05, 0.0, 0.005, 0.005, 0.5, 0.5, 0.5, 0.5, 0.5, 0.0005, 0.0,
        0.0005, 0.0,
    ];
    let load_dependent = [
        false, false, false, false, false, false, false, false, true, true, true, true, true,
        false, false, false, false,
    ];
    let load_share = |dependent: bool| if dependent { load_rel } else { 0.0 };
    let tolerance = MAX_HALF_UNITS;
    let sol = solution(station);
    let input = &station.input;
    // Header: Y (F4.2), MX/MZ (I7), Q/MT (F8.1)
    let mut header_dev = 0.0f64;
    header_dev = header_dev.max(deviation_half_units(block.header[0], input.y_m, 0.005, 0.0));
    header_dev = header_dev.max(deviation_half_units(
        block.header[1],
        input.moment_x_n_m,
        0.5,
        load_rel,
    ));
    header_dev = header_dev.max(deviation_half_units(
        block.header[2],
        input.moment_z_n_m,
        0.5,
        load_rel,
    ));
    header_dev = header_dev.max(deviation_half_units(
        block.header[3],
        input.shear_force_n,
        0.05,
        load_rel,
    ));
    header_dev = header_dev.max(deviation_half_units(
        block.header[4],
        input.torsion_moment_n_m,
        0.05,
        load_rel,
    ));
    assert!(header_dev <= tolerance, "{tag} header {header_dev}");
    // CHECK Q (F13.5): Q, QH, Q(INT), QH(INT)
    let check_half_unit = 5e-6;
    let check_dev = deviation_half_units(
        block.shear_check[0],
        input.shear_force_n,
        check_half_unit,
        load_rel,
    )
    .max(deviation_half_units(
        block.shear_check[2],
        sol.stress.shear_force_check_n,
        check_half_unit,
        load_rel,
    ));
    assert!(check_dev <= tolerance, "{tag} CHECK Q {check_dev}");
    // QH(INT): half a print unit like every other field (the former extra
    // allowance of 2 half units + 1e-3 N was not needed by any station)
    assert!(
        deviation_half_units(
            block.shear_check[3],
            sol.stress.horizontal_shear_force_check_n,
            check_half_unit,
            0.0
        ) <= tolerance,
        "{tag} QH(INT)"
    );
    let shear_check_rel =
        (block.shear_check[2] - sol.stress.shear_force_check_n).abs() / input.shear_force_n.abs();
    let mine = segment_rows_of(sol);
    assert_eq!(block.rows.len(), mine.len(), "{tag} row count");
    let mut column_max = [0.0f64; 17];
    for (k, (listing_row, rust_row)) in block.rows.iter().zip(&mine).enumerate() {
        assert_eq!(
            listing_row.len(),
            rust_row.len(),
            "{tag} row {k}: cell/segment"
        );
        if listing_row.len() == 1 {
            assert!(
                deviation_half_units(listing_row[0], rust_row[0], 0.05, 0.0) <= tolerance,
                "{tag} row {k}: cell area {} vs {}",
                listing_row[0],
                rust_row[0]
            );
            continue;
        }
        for c in 0..17 {
            if half_unit[c] == 0.0 {
                assert_eq!(listing_row[c], rust_row[c], "{tag} row {k} column {c}");
            } else {
                let deviation = deviation_half_units(
                    listing_row[c],
                    rust_row[c],
                    half_unit[c],
                    load_share(load_dependent[c]),
                );
                assert!(
                    deviation <= tolerance,
                    "{tag} row {k} column {c}: listing {} Rust {}",
                    listing_row[c],
                    rust_row[c]
                );
                column_max[c] = column_max[c].max(deviation);
            }
        }
    }
    // Design table (J/JN/JT dimensionless, ratios -> load-independent
    // except for the load-case loads themselves)
    assert_eq!(
        block.design_rows.len(),
        sol.stress.design_load_cases.len(),
        "{tag} design rows"
    );
    let mut design_dev = 0.0f64;
    for (listing_row, design) in block.design_rows.iter().zip(&sol.stress.design_load_cases) {
        assert_eq!(
            listing_row[0], design.load_case as f64,
            "{tag} design load case"
        );
        design_dev = design_dev
            .max(deviation_half_units(
                listing_row[1],
                design.utilization,
                0.0005,
                load_rel,
            ))
            .max(deviation_half_units(
                listing_row[2],
                design.utilization_normal,
                0.0005,
                load_rel,
            ))
            .max(deviation_half_units(
                listing_row[3],
                design.utilization_shear,
                0.0005,
                load_rel,
            ));
    }
    assert!(design_dev <= tolerance, "{tag} design {design_dev}");
    let max_sf_dev = deviation_half_units(
        block.max_safety_factor[0],
        sol.stress.max_utilization.expect("station evaluated"),
        0.0005,
        load_rel,
    );
    assert!(max_sf_dev <= tolerance, "{tag} MAX SF {max_sf_dev}");
    assert_eq!(
        block.max_safety_factor[1], sol.stress.max_utilization_load_case as f64,
        "{tag} MAX SF load case"
    );
    assert!(!sol.stress.limit_exceeded);
    StationDeviation {
        row_count: mine.len(),
        sigma: column_max[8].max(column_max[9]),
        tau_shear: column_max[10].max(column_max[11]),
        tau_torsion: column_max[12],
        utilization: column_max[13].max(column_max[15]),
        design: design_dev,
        max_safety_factor: max_sf_dev,
        header: header_dev,
        shear_check_rel,
    }
}

/// SCHALE blocks of a station (shells homogenised in the contour walk,
/// including the printed values). `walk` = the last blocks of the listing
/// block that belong to the station.
pub fn compare_shells(tag: &str, walk: &[(usize, Vec<f64>)], station: &SectionStation) -> usize {
    let half_unit = [
        0.005, 0.005, 0.005, 0.005, 0.0005, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5,
    ];
    let expected: Vec<usize> = walk.iter().map(|shell| shell.0).collect();
    let actual: Vec<usize> = station.shells.iter().map(|shell| shell.shell).collect();
    assert_eq!(expected, actual, "{tag} homogenised shells");
    for ((_, listing_values), shell) in walk.iter().zip(&station.shells) {
        let mine = [
            shell.thickness_mm,
            shell.shear_centroid_depth_mm.unwrap_or(f64::NAN),
            shell.reference_depth_mm.unwrap_or(f64::NAN),
            shell.mass_line_depth_mm.unwrap_or(f64::NAN),
            shell.density_g_per_cm3,
            shell
                .homogenization
                .bending_modulus_span_n_per_cm2
                .unwrap_or(f64::NAN),
            shell
                .homogenization
                .bending_modulus_chord_n_per_cm2
                .unwrap_or(f64::NAN),
            shell
                .homogenization
                .buckling_modulus_n_per_cm2
                .unwrap_or(f64::NAN),
            shell.shear_modulus_n_per_cm2,
            shell.sigma_allow_n_per_cm2,
            shell.tau_allow_n_per_cm2,
        ];
        for c in 0..11 {
            assert!(
                (mine[c] - listing_values[c]).abs()
                    <= half_unit[c] * MAX_HALF_UNITS + GRAVITY_REL_DIFF * listing_values[c].abs(),
                "{tag} shell {} column {c}: listing {} Rust {}",
                shell.shell,
                listing_values[c],
                mine[c]
            );
        }
    }
    walk.len()
}

/// Line against the original: text fields equal, numbers within print
/// rounding (half a unit of the last digit plus `load_rel` relative).
/// Returns the largest deviation in half units.
pub fn compare_line(tag: &str, reference: &str, mine: &str, load_rel: f64) -> f64 {
    let reference_fields: Vec<&str> = reference.split_whitespace().collect();
    let mine_fields: Vec<&str> = mine.split_whitespace().collect();
    assert_eq!(
        reference_fields.len(),
        mine_fields.len(),
        "{tag}: field count\n  Original: {reference}\n  Rust:     {mine}"
    );
    let mut worst = 0.0f64;
    for (reference_field, mine_field) in reference_fields.iter().zip(&mine_fields) {
        match (reference_field.parse::<f64>(), mine_field.parse::<f64>()) {
            (Ok(reference_value), Ok(mine_value)) => {
                let decimals = reference_field
                    .split('.')
                    .nth(1)
                    .map_or(0, |fraction| fraction.len()) as i32;
                let half_unit = 0.5 * 10f64.powi(-decimals);
                let deviation =
                    ((reference_value - mine_value).abs() - load_rel * mine_value.abs()).max(0.0)
                        / half_unit;
                assert!(
                    deviation <= MAX_HALF_UNITS,
                    "{tag}: {reference_field} vs {mine_field} ({deviation:.3} half units)\n  Original: {reference}\n  Rust:     {mine}"
                );
                worst = worst.max(deviation);
            }
            _ => assert_eq!(
                reference_field, mine_field,
                "{tag}\n  Original: {reference}\n  Rust:     {mine}"
            ),
        }
    }
    worst
}
