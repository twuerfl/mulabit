//! Fuselage section with a floor (RUMP 7th word) and an opening (EINT
//! shell 0): the cross section of the fuselage between the wing spar
//! frames, clipped at the wing-box upper surface and open under the
//! canopy (docs/CARDS.md "Extension: RUMP floor, EINT opening").
//!
//! Ellipse a = b = b' = 0.5 m (a circle of radius 50 cm), floor 30 cm
//! below the axis (corners at x = +-40 cm), opening above 20 cm (edges at
//! x = +-45.83 cm). Checks: the contour is clipped (straight floor at
//! -30 cm), the closed section is a Bredt cell, the open one has the
//! Saint-Venant stiffness SUM G t^3 s / 3 of its walls, no shear flow at
//! the opening edges, the integrated shear force equals the load, and the
//! symmetric section has its shear centre on the axis.

mod common;

use common::section_ref::run_fuselage_cards;
use mulabit_core::params::Params;
use mulabit_core::section::fuselage::{
    contour, floor_contour, floor_corner_x_pct, upper_x_pct_at_height, RumpResult,
};
use mulabit_core::section::SectionSolution;
use std::path::PathBuf;

/// Shear modulus of the test laminate [N/cm^2] (SCHI card below).
const SHEAR_MODULUS_N_PER_CM2: f64 = 400_000.0;
/// Radius = half width = half heights [m].
const RADIUS_M: f64 = 0.5;
/// Floor depth below the axis [m] and opening height above it [m].
const FLOOR_DEPTH_M: f64 = 0.3;
const OPENING_HEIGHT_M: f64 = 0.2;
/// Contour points of the RUMP cards.
const POINTS: usize = 61;
/// Relative tolerance of the integrated shear force against the load
/// [-]: the reference line jumps at the shell changes (connectors) and
/// the corner pieces; measured 1e-3.
const SHEAR_CHECK_REL_TOL: f64 = 2e-3;
/// Shear flow at the opening edges [N/cm] counted as zero (load 1000 N
/// on a 1 m section gives flows of about 10 N/cm).
const ZERO_FLOW_N_PER_CM: f64 = 1e-3;

fn fixture(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures")
        .join(name)
}

/// Deck: walls 2 mm (shell 1), floor 3 mm (shell 2), the partition
/// `eint`, one RULA card (half width 0.5 m, vertical 1000 N and
/// horizontal 500 N at 3 m, torsion 100 N m), one RUMP card with floor.
fn deck(eint: &str) -> Vec<u8> {
    let at_41 = |head: &str, data: &str| format!("{head:<40}{data}\n");
    let mut text = String::new();
    text += &at_41("SCHI 01 Test", "2500000 2500000 400000 1.9 29600 2780  N");
    text += "SCHA 1 1 2.0\n";
    text += "SCHA 2 1 3.0\n";
    text += "STEG 0\n";
    text += eint;
    text += &at_41("RULA Test", "-1000 500 100 3.0  F");
    text += "0 0.5 4 0.5  1.0 2.0   N\n";
    text += &format!("RUMP  1.00 0.5 0.5 0.5 0.5 0.5 {FLOOR_DEPTH_M}  *P 0 0 {POINTS}\n");
    text += "ENDE\n";
    text.into_bytes()
}

fn solve(eint: &str) -> RumpResult {
    let params = Params::from_file(&fixture("original_params.toml")).unwrap();
    let (_, results, _) = run_fuselage_cards(deck(eint), &params, contour);
    assert_eq!(results.len(), 1);
    results.into_iter().next().unwrap()
}

fn solution(result: &mulabit_core::section::SectionStation) -> &SectionSolution {
    match &result.result {
        Ok(solution) => solution,
        Err(e) => panic!("section not computed: {e}"),
    }
}

fn corners() -> (f64, f64) {
    let s_e = RADIUS_M;
    (
        floor_corner_x_pct(RADIUS_M, RADIUS_M, s_e, FLOOR_DEPTH_M).unwrap(),
        upper_x_pct_at_height(RADIUS_M, RADIUS_M, s_e, OPENING_HEIGHT_M).unwrap(),
    )
}

fn closed_eint() -> String {
    let (floor, _) = corners();
    format!(
        "EINT 1 1 2 {:.4} 0.1  2 2 2 {floor:.4} -0.1  3 1 2 50 0\n",
        -floor
    )
}

fn open_eint() -> String {
    let (floor, edge) = corners();
    format!(
        "EINT 1 1 1 {edge:.4} 0  2 0 1 {:.4} 0  3 1 2 {:.4} 0.1\nEINT 4 2 2 {floor:.4} -0.1  \
         5 1 2 50 0\n",
        -edge, -floor
    )
}

#[test]
fn corner_positions_of_the_circle() {
    let (floor, edge) = corners();
    // circle: x = sqrt(r^2 - h^2), in % of 2a (1 % = 1 cm)
    assert!((floor - 40.0).abs() < 1e-9, "{floor}");
    assert!(
        (edge - (50f64.powi(2) - 20f64.powi(2)).sqrt()).abs() < 1e-9,
        "{edge}"
    );
    let points = floor_contour(POINTS, 0.5, 0.5, 0.5, 0.5, 0.5, FLOOR_DEPTH_M).unwrap();
    assert_eq!(points.len(), POINTS);
    // upper half as the full contour, lowest point the floor, angles
    // monotonic from -pi to pi
    let full = contour(POINTS, 0.5, 0.5, 0.5, 0.5, 0.5);
    assert_eq!(points[..POINTS / 2], full[..POINTS / 2]);
    let lowest = points.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
    assert!((lowest + 30.0).abs() < 1e-9, "{lowest}");
    assert!(points.windows(2).all(|w| w[1].2 >= w[0].2 - 1e-12));
    assert_eq!(points.first().unwrap().2, -std::f64::consts::PI);
    assert_eq!(points.last().unwrap().2, std::f64::consts::PI);
}

#[test]
fn closed_floor_section_is_a_bredt_cell() {
    let result = solve(&closed_eint());
    let s = solution(&result.vertical);
    let lowest = s
        .outline_cm
        .iter()
        .map(|p| p.1)
        .fold(f64::INFINITY, f64::min);
    assert!((lowest + 30.0).abs() < 1e-6, "floor at {lowest} cm");
    // Bredt: GJ = 4 A^2 / INT ds/(G t)
    let walls: Vec<_> = s.stress.segments.iter().filter(|g| !g.connector).collect();
    let compliance: f64 = walls
        .iter()
        .map(|g| g.arc_length_cm / (g.thickness_cm * g.shear_modulus_n_per_cm2))
        .sum();
    let area = s.stress.cells[0].area_cm2;
    let bredt = 4.0 * area * area / compliance;
    let gj = s.stress.torsion.torsional_stiffness_n_cm2;
    assert!((gj / bredt - 1.0).abs() < 1e-2, "GJ {gj} vs {bredt}");
    let q = s.stress.shear_force_check_n;
    assert!(
        (q / -1000.0 - 1.0).abs() < SHEAR_CHECK_REL_TOL,
        "Q(INT) {q}"
    );
}

#[test]
fn open_section_saint_venant_and_zero_flow_in_the_opening() {
    let closed = solve(&closed_eint());
    let result = solve(&open_eint());
    let s = solution(&result.vertical);
    let walls: Vec<_> = s.stress.segments.iter().filter(|g| !g.connector).collect();
    assert_eq!(walls.len(), 4, "right wall, left wall, floor, right wall");
    // Saint-Venant stiffness of the walls
    let expected: f64 = walls
        .iter()
        .map(|g| g.shear_modulus_n_per_cm2 * g.thickness_cm.powi(3) * g.arc_length_cm / 3.0)
        .sum();
    let gj = s.stress.torsion.torsional_stiffness_n_cm2;
    assert!((gj / expected - 1.0).abs() < 1e-12, "GJ {gj} vs {expected}");
    assert!(walls
        .iter()
        .all(|g| g.shear_modulus_n_per_cm2 == SHEAR_MODULUS_N_PER_CM2));
    let closed_gj = solution(&closed.vertical)
        .stress
        .torsion
        .torsional_stiffness_n_cm2;
    assert!(gj < 1e-3 * closed_gj, "open {gj} vs closed {closed_gj}");
    // the flow ends at the right opening edge and starts at the left one
    // with zero
    assert!(walls[0].shear_flow_end_n_per_cm.abs() < ZERO_FLOW_N_PER_CM);
    assert!(walls[1].shear_flow_start_n_per_cm.abs() < ZERO_FLOW_N_PER_CM);
    let q = s.stress.shear_force_check_n;
    assert!(
        (q / -1000.0 - 1.0).abs() < SHEAR_CHECK_REL_TOL,
        "Q(INT) {q}"
    );
    // symmetric: the shear centre of the vertical force on the axis
    let x_sc = s.stress.shear_centre_x_cm.unwrap();
    assert!(x_sc.abs() < 0.2, "x_sc {x_sc} cm");
    // torsion stress tau = MT G t / GJ (MT = 100 N m in the horizontal run)
    let h = solution(&result.horizontal);
    let wall = &h.stress.segments.iter().find(|g| !g.connector).unwrap();
    let tau = 100.0 * 100.0 * SHEAR_MODULUS_N_PER_CM2 * wall.thickness_cm / gj;
    assert!((wall.tau_torsion_n_per_cm2.abs() / tau - 1.0).abs() < 1e-12);
    // shear stiffness evaluable
    assert!(s.stress.shear_stiffness_vertical_n.is_some_and(|k| k > 0.0));
    assert!(s
        .stress
        .shear_stiffness_horizontal_n
        .is_some_and(|k| k > 0.0));
}
