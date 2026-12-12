//! Listing pieces of the card dispatcher: load-case summary (LADA `*S`)
//! and the input echo of the ENDE card.

use super::results::LoadCaseResult;
use crate::input::dlff::DlffReader;
use crate::section::listing::f_ms;

/// Column head of the load-case summary.
pub const SUMMARY_COLUMN_HEAD: &str =
    "   CASE                          V(KM/H) N(TOT) N(WING) M (KG) M FUS. C.G.% CL(TOT) CL(WING) ALPHA DISTR.";

/// Header of the load-case summary: empty line, `LOADCASE SUMMARY` + wing
/// title (16 characters), column head.
pub fn summary_header(wing_title: &[u8]) -> String {
    let mut title = String::from_utf8_lossy(wing_title).into_owned();
    while title.chars().count() < 16 {
        title.push(' ');
    }
    format!(" \n LOADCASE SUMMARY {title}\n{SUMMARY_COLUMN_HEAD}\n")
}

/// Row of the load-case summary: I3 case, A22 title (card columns 9..30),
/// F12.1 V, 2F8.4 N(card), N(wing), 2I7 mass/fuselage mass [kg], F6.1 centre
/// of gravity % T(ERS), 2F8.3 CA(card), CA(wing), I3 per listed
/// distribution (at least one; neutral-point case: distribution 1).
pub fn summary_row(case: i64, title: &[u8], result: &LoadCaseResult) -> String {
    let mut row = format!(
        " {:>3} {}{}{}{}{:>7}{:>7}{}{}{}",
        case,
        String::from_utf8_lossy(title),
        f_ms(result.speed_kmh, 12, 1),
        f_ms(result.card_load_factor, 8, 4),
        f_ms(result.load_factor, 8, 4),
        result.mass_kg.round() as i64,
        result.non_lifting_mass_kg.round() as i64,
        f_ms(result.cg_pct_ref_chord, 6, 1),
        f_ms(result.lift_coefficient_total, 8, 3),
        f_ms(result.lift_coefficient_wing, 8, 3)
    );
    if result.distribution_numbers.is_empty() {
        row += "  1";
    }
    for number in &result.distribution_numbers {
        row += &format!("{number:>3}");
    }
    row.push('\n');
    row
}

/// Header line of the input echo (carriage control `1`).
pub const ECHO_HEADER: &[u8] = b"1 DATA OF THIS RUN\n";

/// Input echo of the ENDE handler from a reader positioned at line 1:
/// header, then every physical line (columns 1-80, up to the last non-blank
/// column, at least 1 character) with carriage control ` `, up to and
/// including the first line with `ENDE` in columns 1-4 (or end of file).
/// Page breaks (carriage control `1`) are not reproduced.
pub fn input_echo(reader: &mut DlffReader) -> Vec<u8> {
    let mut echo = ECHO_HEADER.to_vec();
    while let Some(line) = reader.read_raw_line() {
        let len = line.iter().rposition(|&c| c != b' ').map_or(1, |i| i + 1);
        echo.push(b' ');
        echo.extend_from_slice(&line[..len]);
        echo.push(b'\n');
        if line.starts_with(b"ENDE") {
            break;
        }
    }
    echo
}
