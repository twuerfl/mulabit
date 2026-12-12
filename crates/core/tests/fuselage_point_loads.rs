//! RUPL fuselage point-load card (extension of the original card format):
//! cut loads against closed form, the listing block, the diagnostics and
//! the lossless `.dat` <-> JSON round trip.

use mulabit_core::aero::cards::{run_bytes, Results, RunOptions};
use mulabit_core::input::dlff::Severity;
use mulabit_core::input::json::{from_dat, to_dat, Step};
use mulabit_core::tolerance::ROUNDING_NOISE;

/// Fuselage tube a = 0.3 m from x = 0 to 4 m, cuts at 1, 2, 3 m (a rear
/// cantilever clamped at x = 1 m: the free side of every cut is aft).
/// `cards` come before the first RULA card; the RULA resultant is
/// F_V = 100 N, F_H = 40 N, M_D = 30 N m at x = 4 m (newton).
fn deck(cards: &str) -> String {
    format!(
        "{cards}{:<40}{}\n0 0.3 4 0.3  F\n1 2 3   N\nENDE\n",
        "RULA Test", "100 40 30 4.0  F"
    )
}

fn run(text: &str) -> Results {
    run_bytes(text.as_bytes().to_vec(), &RunOptions::default())
}

fn assert_close(actual: f64, expected: f64, what: &str) {
    assert!(
        (actual - expected).abs() < ROUNDING_NOISE * expected.abs().max(1.0),
        "{what}: {actual} != {expected}"
    );
}

/// Load at x = 2.5 m between the cuts 2 and 3 with the clamp at 1 m: the
/// cuts 1 and 2 see it (Q jump, MB = (x_P - x) F), cut 3 does not; the
/// horizontal case with MB = -(x_P - x) F_H and the torsion moment.
#[test]
fn point_load_inside_the_cantilever() {
    let results = run(&deck("RUPL 2.5 -50 20 7 1.0\n"));
    let loads = &results.fuselage_loads;
    assert_eq!(loads.y_m, vec![0.0, 1.0, 2.0, 3.0]);
    for (i, x) in [(1, 1.0), (2, 2.0), (3, 3.0)] {
        let seen = x <= 2.5;
        let vertical = &loads.per_load_case[1][i];
        let (f, xf) = (100.0, 4.0);
        let (fp, xp) = if seen { (-50.0, 2.5) } else { (0.0, 2.5) };
        assert_close(vertical.shear_force_n, f + fp, "Q vertical");
        assert_close(
            vertical.bending_moment_n_m,
            (xf - x) * f + (xp - x) * fp,
            "MB vertical",
        );
        assert_close(vertical.torsion_moment_n_m, 0.0, "MD vertical");
        let horizontal = &loads.per_load_case[2][i];
        let (hp, tp) = if seen { (20.0, 7.0) } else { (0.0, 0.0) };
        assert_close(horizontal.shear_force_n, 40.0 + hp, "Q horizontal");
        assert_close(
            horizontal.bending_moment_n_m,
            -(xf - x) * 40.0 - (xp - x) * hp,
            "MB horizontal",
        );
        assert_close(horizontal.torsion_moment_n_m, 30.0 + tp, "MD horizontal");
    }
    let card = &results.rula_cards[0];
    assert_eq!(card.point_loads.len(), 1);
    let listing = String::from_utf8_lossy(&results.listing);
    assert!(listing.contains("PUNKTLASTEN (RUPL)"), "{listing}");
}

/// A load exactly at a cut belongs to that cut; the clamp on the other
/// side (a forward cantilever clamped at 3 m) reverses the free side.
#[test]
fn load_at_a_cut_and_forward_clamp() {
    let results = run(&deck("RUPL 2.0 -10 0 0 3.0\n"));
    let q = |i: usize| results.fuselage_loads.per_load_case[1][i].shear_force_n;
    assert_close(q(1), 100.0, "cut 1 ahead of the load");
    assert_close(q(2), 90.0, "cut 2 at the load");
    assert_close(q(3), 90.0, "cut 3 between load and clamp");
}

/// Several cards add up; a RUPL without a following RULA card is
/// discarded with a warning; a wrong word count is rejected.
#[test]
fn diagnostics() {
    let results = run(&deck("RUPL 2.5 -50 0 0 1.0\nRUPL 3.5 -25 0 0 1.0\n"));
    assert_eq!(results.rula_cards[0].point_loads.len(), 2);
    assert_close(
        results.fuselage_loads.per_load_case[1][1].shear_force_n,
        25.0,
        "two loads",
    );
    let text = deck("").replace("ENDE", "RUPL 2.5 -50 0 0 1.0\nENDE");
    let results = run(&text);
    assert!(results
        .diagnostics
        .iter()
        .any(|d| d.severity == Severity::Warning && d.message.contains("RUPL")));
    let results = run(&deck("RUPL 2.5 -50 0 0\n"));
    assert!(results
        .diagnostics
        .iter()
        .any(|d| d.severity == Severity::Error && d.message.contains("RUPL verworfen")));
    assert!(results.rula_cards[0].point_loads.is_empty());
}

/// `.dat` -> JSON -> `.dat` keeps the card; the JSON step computes the
/// same loads.
#[test]
fn json_round_trip() {
    let text = deck("RUPL 2.5 -50 20 7 1.0\n");
    let document = from_dat(text.as_bytes());
    let step = document
        .steps
        .iter()
        .find_map(|s| match s {
            Step::FuselagePointLoad(p) => Some(p),
            _ => None,
        })
        .expect("fuselage_point_load step");
    assert_eq!(
        (
            step.x_m,
            step.vertical_force_n,
            step.horizontal_force_n,
            step.torsion_moment_n_m,
            step.clamp_x_m
        ),
        (2.5, -50.0, 20.0, 7.0, 1.0)
    );
    let mut stripped = document.clone();
    for s in &mut stripped.steps {
        *s.dat_lines_mut() = None;
    }
    let written = to_dat(&stripped).unwrap();
    let again = run_bytes(written, &RunOptions::default());
    let original = run(&text);
    assert_eq!(again.fuselage_loads, original.fuselage_loads);
}
