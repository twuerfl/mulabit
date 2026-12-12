//! PKTL point-load card (extension of the original card format): closed-form
//! cantilever checks, the listing, the diagnostics and the lossless
//! `.dat` <-> JSON round trip.

use mulabit_core::aero::cards::{run_bytes, Results, RunOptions};
use mulabit_core::input::dlff::Severity;
use mulabit_core::input::json::{from_dat, to_dat, Step};
use mulabit_core::tolerance::ROUNDING_NOISE;

/// Rectangular test wing b/2 = 4 m, c = 1 m, profile c_m = 0, output
/// stations every 0.5 m. `axis` is LADA set 2 (y, x pairs).
fn deck(axis: &str, cards: &str) -> String {
    format!(
        "UMR Test            0 1 4 1  F\n0 0 4 0  F\n0\nMLTH\nLADA 1000 800 0 0.5  F\n{axis}  F\n0 0 0 0 0 0\n{cards}ENDE\n"
    )
}

/// LAST with n = 0: no lift, no relief, no profile moment -- the cut
/// loads are those of the point loads alone.
const ZERO_LOAD_CASE: &str = "LAST zero lift                0 100\n";

fn run(text: &str) -> Results {
    run_bytes(text.as_bytes().to_vec(), &RunOptions::default())
}

/// The LAST case (the second load case after the neutral-point case).
fn last_case(results: &Results) -> &mulabit_core::aero::cards::LoadCaseRecord {
    &results.load_cases[1]
}

fn assert_close(actual: f64, expected: f64, what: &str) {
    assert!(
        (actual - expected).abs() < ROUNDING_NOISE * expected.abs().max(1.0),
        "{what}: {actual} != {expected}"
    );
}

/// Straight reference axis x = 0.3 m: Q jumps by F at y_P, MB = F (y_P - y)
/// (+ concentrated M_x), MD = (x_axis - x_P) F (+ concentrated M_y); a
/// load exactly at a station belongs to that station's cut.
#[test]
fn cantilever_straight_axis_is_exact() {
    let cards = format!("PKTL 2.2 1000 0.1 50 -20\nPKTL 1.0 -300\n{ZERO_LOAD_CASE}");
    let results = run(&deck("0 0.3 4 0.3", &cards));
    let case = last_case(&results);
    assert_eq!(case.result.point_loads.len(), 2);
    for (y, s) in case.stations_m.iter().zip(&case.result.stations) {
        let (mut q, mut mb, mut md) = (0.0, 0.0, 0.0);
        if *y <= 2.2 {
            q += 1000.0;
            mb += 1000.0 * (2.2 - y) - 20.0;
            md += (0.3 - 0.1) * 1000.0 + 50.0;
        }
        if *y <= 1.0 + 1e-9 {
            q += -300.0;
            mb += -300.0 * (1.0 - y);
        }
        assert_close(s.shear_force_n, q, &format!("Q({y})"));
        assert_close(s.bending_moment_n_m, mb, &format!("MB({y})"));
        assert_close(s.torsion_moment_n_m, md, &format!("MD({y})"));
    }
}

/// Swept straight reference axis x = 0.3 + 0.25 y: the cut loads are the
/// moment of the force about the axis point of the station, projected on
/// the axis direction (MD) and its normal in the deck plane (MB):
/// MD = (x_axis(y_P) - x_P) F cos, MB = (y_P - y) F sec - t (x_axis(y_P) -
/// x_P) F cos, the frame of the strip integration (at the root the
/// global axes).
#[test]
fn cantilever_swept_axis_is_exact() {
    let cards = format!("PKTL 3.0 500 1.0\n{ZERO_LOAD_CASE}");
    let results = run(&deck("0 0.3 4 1.3", &cards));
    let case = last_case(&results);
    // the loader moves the first knot of the axis to y = 1e-6 m
    let first_knot = 1e-6;
    let t: f64 = 1.0 / (4.0 - first_knot);
    let sec = (1.0 + t * t).sqrt();
    let lever = 0.3 + t * (3.0 - first_knot) - 1.0;
    for (y, s) in case.stations_m.iter().zip(&case.result.stations) {
        if *y > 3.0 {
            assert_close(s.shear_force_n, 0.0, "Q outboard");
            continue;
        }
        assert_close(s.shear_force_n, 500.0, &format!("Q({y})"));
        if *y == 0.0 {
            // the root cut is turned into the global axes (the last knot of
            // the reference axis): moments about x and y at x_axis(0),
            // extrapolated from the first knot
            let axis_root = 0.3 - t * first_knot;
            assert_close(s.torsion_moment_n_m, (axis_root - 1.0) * 500.0, "MD(0)");
            assert_close(s.bending_moment_n_m, 3.0 * 500.0, "MB(0)");
            continue;
        }
        assert_close(
            s.torsion_moment_n_m,
            lever * 500.0 / sec,
            &format!("MD({y})"),
        );
        assert_close(
            s.bending_moment_n_m,
            (3.0 - y) * 500.0 * sec - t * lever * 500.0 / sec,
            &format!("MB({y})"),
        );
    }
}

/// Point loads superpose on the distributed loads: a case with lift plus a
/// point load equals the same case without it plus the cantilever values.
#[test]
fn point_loads_superpose_on_the_lift() {
    let lift = "LAST lift                     2.5 200\n";
    let plain = run(&deck("0 0.3 4 0.3", lift));
    let loaded = run(&deck("0 0.3 4 0.3", &format!("PKTL 1.5 -800 0.6\n{lift}")));
    let (a, b) = (last_case(&plain), last_case(&loaded));
    for ((y, p), l) in a
        .stations_m
        .iter()
        .zip(&a.result.stations)
        .zip(&b.result.stations)
    {
        let inside = *y <= 1.5;
        let dq = if inside { -800.0 } else { 0.0 };
        let dmb = if inside { -800.0 * (1.5 - y) } else { 0.0 };
        let dmd = if inside { (0.3 - 0.6) * -800.0 } else { 0.0 };
        assert!(
            (l.shear_force_n - p.shear_force_n - dq).abs() < 1e-6,
            "Q {y}"
        );
        assert!(
            (l.bending_moment_n_m - p.bending_moment_n_m - dmb).abs() < 1e-6,
            "MB {y}"
        );
        assert!(
            (l.torsion_moment_n_m - p.torsion_moment_n_m - dmd).abs() < 1e-6,
            "MD {y}"
        );
    }
}

/// The listing marks the stations with a point load and prints the loads
/// after the table; a deck without PKTL prints neither.
#[test]
fn listing_marks_point_load_stations() {
    let text = deck(
        "0 0.3 4 0.3",
        &format!("PKTL 2.0 1000 0.1\n{ZERO_LOAD_CASE}"),
    );
    let listing = String::from_utf8_lossy(&run(&text).listing).into_owned();
    assert!(listing.contains("PUNKTLASTEN (PKTL)"), "{listing}");
    let marked: Vec<&str> = listing.lines().filter(|l| l.ends_with("*PKTL")).collect();
    assert_eq!(marked.len(), 1, "{listing}");
    assert!(marked[0].trim_start().starts_with("2.000"), "{marked:?}");
    let plain =
        String::from_utf8_lossy(&run(&deck("0 0.3 4 0.3", ZERO_LOAD_CASE)).listing).into_owned();
    assert!(!plain.contains("PKTL"));
}

/// Invalid cards are rejected with an error; loads without a following
/// LAST card are discarded with a warning.
#[test]
fn invalid_and_orphan_point_loads_are_reported() {
    let text = deck("0 0.3 4 0.3", "PKTL 4.5 100\nPKTL 1\nPKTL 1 100\n");
    let results = run(&text);
    let errors: Vec<_> = results
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error && d.message.contains("PKTL"))
        .collect();
    assert_eq!(errors.len(), 2, "{:?}", results.diagnostics);
    assert!(results
        .diagnostics
        .iter()
        .any(|d| d.severity == Severity::Warning && d.message.contains("ohne folgende LAST")));
}

/// `.dat` -> JSON -> `.dat` keeps every PKTL card (all word counts), and
/// the JSON document computes the same loads.
#[test]
fn round_trip_is_lossless() {
    let cards = format!(
        "PKTL 2.2 1000\nPKTL 2.4 -10 0.5\nPKTL 2.6 7 0.4 -3\nPKTL 3.1 2 0.2 1 -4\n{ZERO_LOAD_CASE}"
    );
    let text = deck("0 0.3 4 0.3", &cards);
    let document = from_dat(text.as_bytes());
    let loads: Vec<_> = document
        .steps
        .iter()
        .filter_map(|s| match s {
            Step::PointLoad(p) => Some(p.clone()),
            _ => None,
        })
        .collect();
    assert_eq!(loads.len(), 4);
    assert_eq!(loads[0].x_m, None);
    assert_eq!(loads[2].torsion_moment_n_m, Some(-3.0));
    assert_eq!(loads[3].bending_moment_n_m, Some(-4.0));
    let written = to_dat(&document).unwrap();
    let pktl = |data: &[u8]| -> Vec<String> {
        String::from_utf8_lossy(data)
            .lines()
            .filter(|l| l.starts_with("PKTL"))
            .map(str::to_owned)
            .collect()
    };
    assert_eq!(pktl(&written), pktl(text.as_bytes()));
    // canonical writing (without the verbatim lines) reads back equal
    let mut stripped = document.clone();
    for step in &mut stripped.steps {
        *step.dat_lines_mut() = None;
    }
    let again = from_dat(&to_dat(&stripped).unwrap());
    let contents = |d: &mulabit_core::input::json::InputDocument| -> Vec<Step> {
        d.steps.iter().map(Step::content).collect()
    };
    assert_eq!(contents(&again), contents(&document));
    let a = run(&text);
    let b = run_bytes(to_dat(&stripped).unwrap(), &RunOptions::default());
    for (x, y) in last_case(&a)
        .result
        .stations
        .iter()
        .zip(&last_case(&b).result.stations)
    {
        assert_eq!(x.shear_force_n, y.shear_force_n);
        assert_eq!(x.torsion_moment_n_m, y.torsion_moment_n_m);
    }
}

/// A moment without the application point cannot be written (positional
/// values).
#[test]
fn moment_without_x_is_a_write_error() {
    let text = deck(
        "0 0.3 4 0.3",
        &format!("PKTL 2.6 7 0.4 -3\n{ZERO_LOAD_CASE}"),
    );
    let mut document = from_dat(text.as_bytes());
    for step in &mut document.steps {
        if let Step::PointLoad(p) = step {
            p.x_m = None;
            p.dat_lines = None;
        }
    }
    assert!(to_dat(&document).is_err());
}
