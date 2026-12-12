//! Parser for MULABIT listings (`.L`, `.ERG`): per load case the header
//! (number, title, N, M, V, CA) and the station table
//! `Y(M) T(M) Q(N) MB(M*N) MD(M*N) CM SMP% CA_LOK`.
//!
//! Originally from `tests/listings.rs`, extended by the case number, the
//! header line M/V/CA and all 8 columns (previously in the GUI crate). In
//! addition the VERTEILUNG blocks of the Multhopp output
//! ([`parse_distributions`]).

/// Number of Multhopp stations printed per VERTEILUNG block (n = 1..16).
pub const LISTING_MULTHOPP_STATIONS: usize = 16;

/// Number of columns of a station row of the load-case table.
const STATION_ROW_COLUMNS: usize = 8;

/// Number of whitespace-separated fields of a VERTEILUNG station row
/// (N, ..., GAMMAN, ALFAIN).
const DISTRIBUTION_ROW_FIELDS: usize = 6;

/// One station row of a load-case table.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ListingStationRow {
    /// span station y [m]
    pub y_m: f64,
    /// chord T [m]
    pub chord_m: f64,
    /// shear force Q [N]
    pub shear_force_n: f64,
    /// bending moment MB [N m]
    pub bending_moment_n_m: f64,
    /// torsion moment MD [N m]
    pub torsion_moment_n_m: f64,
    /// profile pitching-moment coefficient CM [-]
    pub cm: f64,
    /// shear-centre position SMP [% chord]
    pub shear_center_pct_chord: f64,
    /// local lift coefficient CA LOK. [-]
    pub ca_local: f64,
}

/// One load case of the listing.
#[derive(Clone, Debug, PartialEq)]
pub struct ListingLoadCase {
    /// running number from the listing (`2. LAST ...`)
    pub number: usize,
    /// title of the load case
    pub name: String,
    /// load factor N [-]
    pub load_factor: f64,
    /// aircraft mass M [kg]
    pub mass_kg: Option<f64>,
    /// speed V [km/h]
    pub speed_kmh: Option<f64>,
    /// wing lift coefficient CA [-]
    pub lift_coefficient: Option<f64>,
    pub rows: Vec<ListingStationRow>,
}

pub use crate::encoding::decode_cp850;

/// Number after `key` up to the next blank/comma (`M= 3300 KG`).
fn value_after(line: &str, key: &str) -> Option<f64> {
    let start = line.find(key)? + key.len();
    line[start..]
        .trim_start()
        .split([' ', ','])
        .next()?
        .parse()
        .ok()
}

/// Parse listing bytes (CP850/Latin-1).
pub fn parse_listing(raw: &[u8]) -> Vec<ListingLoadCase> {
    let text = decode_cp850(raw);
    let mut cases: Vec<ListingLoadCase> = Vec::new();
    // table of the current case finished (first non-row line after the
    // rows; afterwards e.g. NEUTRALPUNKT or the card echo
    // `DATA OF THIS RUN` follow, whose number lines are no stations)
    let mut closed = false;
    for line in text.lines() {
        let line = line.trim_end_matches('\r');
        // header: "0<title>           2. LAST 02V POS ABFANGEN vA   N= <n>"
        if line.contains(" N=") && (line.contains(". LAST ") || line.contains(". LASTFALL ")) {
            let Some(dot) = line.find(". LAST") else {
                continue;
            };
            let name_start = dot + 2;
            let n_pos = line.rfind(" N=").unwrap_or(line.len());
            if n_pos < name_start {
                continue;
            }
            let name = line[name_start..n_pos]
                .trim()
                .trim_start_matches("LASTFALL")
                .trim_start_matches("LAST")
                .trim()
                .to_owned();
            let number = line[..dot]
                .rsplit(|c: char| !c.is_ascii_digit())
                .next()
                .and_then(|s| s.parse().ok())
                .unwrap_or(cases.len() + 1);
            let Ok(load_factor) = line[n_pos + 3..].trim().parse::<f64>() else {
                continue;
            };
            cases.push(ListingLoadCase {
                number,
                name,
                load_factor,
                mass_kg: None,
                speed_kmh: None,
                lift_coefficient: None,
                rows: Vec::new(),
            });
            closed = false;
            continue;
        }
        let Some(case) = cases.last_mut() else {
            continue;
        };
        if closed {
            continue;
        }
        // " M= 3300 KG, MFUS= 2085 KG, V=283.4 KM/H, CA= 1.443,DELTAS= .0142"
        if case.rows.is_empty() && line.trim_start().starts_with("M=") {
            case.mass_kg = value_after(line, "M=");
            case.speed_kmh = value_after(line, "V=");
            case.lift_coefficient = value_after(line, "CA=");
            continue;
        }
        let fields: Vec<&str> = line.split_whitespace().collect();
        let values: Vec<f64> = fields.iter().filter_map(|w| w.parse().ok()).collect();
        if fields.len() != STATION_ROW_COLUMNS || values.len() != STATION_ROW_COLUMNS {
            closed = !case.rows.is_empty();
        } else {
            case.rows.push(ListingStationRow {
                y_m: values[0],
                chord_m: values[1],
                shear_force_n: values[2],
                bending_moment_n_m: values[3],
                torsion_moment_n_m: values[4],
                cm: values[5],
                shear_center_pct_chord: values[6],
                ca_local: values[7],
            });
        }
    }
    cases
}

/// One VERTEILUNG block of the Multhopp output: number, CA and GAMMAN at
/// the stations n = 1..16 (index n-1; missing values NaN).
#[derive(Clone, Debug, PartialEq)]
pub struct ListingDistribution {
    /// distribution number
    pub number: usize,
    /// lift coefficient CA [-]
    pub lift_coefficient: f64,
    /// dimensionless circulation GAMMAN per station n = 1..16
    pub gamma: [f64; LISTING_MULTHOPP_STATIONS],
    /// induced angle ALFAIN [rad] per station n = 1..16 (NaN if not printed)
    pub induced_alpha_rad: [f64; LISTING_MULTHOPP_STATIONS],
}

/// VERTEILUNG blocks of the FIRST MLTH run of a listing (a second run
/// starts as soon as a number occurs again).
pub fn parse_distributions(raw: &[u8]) -> Vec<ListingDistribution> {
    let text = decode_cp850(raw);
    let mut out: Vec<ListingDistribution> = Vec::new();
    for line in text.lines() {
        let line = line.trim_end_matches('\r');
        if line.contains("FALL VERTEILUNG") {
            let Some(number) = line.split_whitespace().last().and_then(|w| w.parse().ok()) else {
                continue;
            };
            if out.iter().any(|d| d.number == number) {
                break; // second MLTH run: only the first one is returned
            }
            out.push(ListingDistribution {
                number,
                lift_coefficient: f64::NAN,
                gamma: [f64::NAN; LISTING_MULTHOPP_STATIONS],
                induced_alpha_rad: [f64::NAN; LISTING_MULTHOPP_STATIONS],
            });
            continue;
        }
        let Some(dist) = out.last_mut() else {
            continue;
        };
        let fields: Vec<&str> = line.split_whitespace().collect();
        if fields.len() == DISTRIBUTION_ROW_FIELDS && fields[0] != "N" {
            if let (Ok(n), Ok(gamma)) = (fields[0].parse::<usize>(), fields[4].parse::<f64>()) {
                if (1..=LISTING_MULTHOPP_STATIONS).contains(&n) {
                    dist.gamma[n - 1] = gamma;
                    dist.induced_alpha_rad[n - 1] = fields[5].parse().unwrap_or(f64::NAN);
                }
            }
        }
        if fields.first() == Some(&"CA") {
            if let Some(ca) = fields.get(1).and_then(|w| w.parse().ok()) {
                dist.lift_coefficient = ca;
            }
        }
    }
    out
}

/// Absolute part of the load tolerance against an reference listing [N, N m]:
/// print rounding of Q/MB/MD (0.05, half a unit of the last printed digit on
/// both sides) plus 0.002 for the effect of the original's single-precision
/// pi in the Multhopp solver on small values (measured <= 0.0015, DEFECTS.md
/// N1). Smaller values make `tests/listings.rs` fail on small MD values;
/// larger values would hide real deviations of the load path.
pub const LOAD_ABS_TOL: f64 = 0.052;

/// Relative part of the load tolerance against an reference listing [-]:
/// the original solves the lifting line with a single-precision pi
/// (DEFECTS.md N1), the port with the
/// exact pi; measured deviation of the loads <= 3.3e-7 of the value (with
/// the original's single-precision pi it drops to the single-precision storage of
/// the loads, <= 6e-8). Below 3.3e-7 the listing comparisons of the regression decks fail.
pub const LOAD_REL_TOL: f64 = 5e-7;

/// Absolute slack on top of half print units [unit of the value]: the
/// decimal half unit (e.g. 0.005) and the parsed printed values are not
/// exactly representable as an f64, so a deviation of exactly half a unit
/// can come out a few ulp larger. Chosen by the port: measured need
/// 7.6e-19 (all listing tests); 1e-9 covers the ulp of printed values up
/// to ~1e6 and is far below every printed digit. Larger values would
/// accept deviations beyond the print rounding.
pub const PRINT_ROUNDING_SLACK: f64 = 1e-9;

/// Half a unit of the last printed digit of a value printed with
/// `decimals` decimals, plus [`PRINT_ROUNDING_SLACK`]: the largest
/// deviation of an exact value from its printout (e.g. 2 decimals ->
/// 0.005). Used for every comparison against a printed value whose
/// computation is exact up to the print rounding (load factor F7.4, y,
/// chord, speed, CA, masses).
pub fn half_print_unit(decimals: i32) -> f64 {
    0.5 * 10f64.powi(-decimals) + PRINT_ROUNDING_SLACK
}

/// Tolerance of the VERTEILUNG block values (CA, GAMMAN, ALFAIN; 5 printed
/// decimals) against an reference listing [-]: half a print unit 5e-6 plus
/// the effect of the original's single-precision pi in the Multhopp solver
/// (DEFECTS.md N1; CA up to 5.5e-6 off). Measured need 5.5e-6
/// (`tests/listings.rs`); with the original's single-precision pi all blocks are
/// within 5e-6. Smaller values fail on the N1 effect, larger ones would
/// hide a wrong distribution digit.
pub const DISTRIBUTION_TOL: f64 = 6e-6;

/// Tolerance of a load value (Q, MB, MD) against an reference listing:
/// [`LOAD_ABS_TOL`] + [`LOAD_REL_TOL`] * |value|. Shared by the listing
/// tests and the GUI comparison view.
pub fn tolerance(value: f64) -> f64 {
    LOAD_ABS_TOL + LOAD_REL_TOL * value.abs()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tol() {
        assert!(
            (tolerance(-100000.0) - (LOAD_ABS_TOL + 0.05)).abs() < crate::tolerance::FLOAT_EXACT
        );
    }
}

#[cfg(all(test, proprietary_tests))]
#[path = "proprietary_tests/listing.rs"]
mod proprietary_tests;
