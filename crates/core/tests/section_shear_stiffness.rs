//! Transverse shear stiffness k G A of the section solver
//! ([`mulabit_core::section::stress::StressReport`]) against the closed
//! form of thin-walled sections: circular tube (k = 1/2), rectangular box
//! (shear flow linear in the flanges, parabolic in the webs) and the
//! symmetric two-cell box (closing flow from the zero-twist condition of
//! each cell). The sections are fuselage sections (RULA/RUMP) with a
//! test contour; the shear stiffness does not depend on the loads.
//!
//! "k A = web area" holds only for flange-dominated bending (thick caps);
//! the uniform 100 x 40 cm box here has k G A = 0.61 G A_webs (vertical),
//! as the flange flow stores energy too.

mod common;

use common::section_ref::run_fuselage_cards;
use mulabit_core::params::Params;
use mulabit_core::section::fuselage::RumpResult;
use mulabit_core::section::SectionSolution;
use std::f64::consts::PI;
use std::path::PathBuf;

/// Relative tolerance of k G A against the closed form [-]: the closed
/// form uses the centre line of an ideal thin wall; the section solver
/// offsets the wall by half its thickness (0.005 cm on 40..100 cm, also
/// at the corners along the bisector) and integrates with Simpson's rule
/// per piece (exact for the straight pieces of the boxes, O(h^4) on the
/// 120 arcs of the tube). Measured: tube 5e-7, box 2e-5, two-cell box 1.5e-4 (web height between
/// the inner faces); larger deviations would
/// mean a wrong flow term.
const THIN_WALL_REL_TOL: f64 = 1e-3;
/// Shear modulus of the test laminate [N/cm^2] (SCHI card below).
const SHEAR_MODULUS_N_PER_CM2: f64 = 400_000.0;
/// Young's modulus of the test laminate [N/cm^2] (SCHI card below).
const YOUNGS_MODULUS_N_PER_CM2: f64 = 1_000_000.0;
/// Wall thickness [cm] (SCHA card below: 0.1 mm).
const WALL_CM: f64 = 0.01;
/// Box width and height [cm] (outer contour; the RULA half width 0.5 m
/// makes 1 % of the contour 1 cm).
const BOX_WIDTH_CM: f64 = 100.0;
const BOX_HEIGHT_CM: f64 = 40.0;
/// Tube radius [cm] (outer contour).
const TUBE_RADIUS_CM: f64 = 50.0;
/// Contour points (the profile buffer holds 121).
const POINTS: usize = 121;
/// Shear coefficient of the thin-walled circular tube [-] (Timoshenko).
const TUBE_SHEAR_COEFFICIENT: f64 = 0.5;

fn fixture(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures")
        .join(name)
}

/// Fuselage deck: one laminate (0.1 mm), the STEG card `steg`, one shell
/// all around (EINT end beyond the contour end x = 50 %: the bottom
/// corner of the box would end it early), one RULA card (half width
/// 0.5 m), one RUMP station with the options `rump_options`.
fn deck(steg: &str, rump_options: &str) -> Vec<u8> {
    let at_41 = |head: &str, data: &str| format!("{head:<40}{data}\n");
    let mut text = String::new();
    text += &at_41("SCHI 01 Test", "1000000 1000000 400000 1 10000 10000  N");
    text += "SCHA 1 1 0.1\n";
    text += steg;
    text += "EINT 1 1 2 51 0\n";
    text += &at_41("RULA Test", "-1000 500 100 3.0 3.0  F");
    text += "0.0 0.5 5.0 0.5  F\n";
    text += "1.0 2.0  N\n";
    text += &format!("RUMP  1.00 0.5 0.2 0.3 0.2 0.3  {rump_options}\n");
    text += "ENDE\n";
    text.into_bytes()
}

fn solve(
    steg: &str,
    rump_options: &str,
    contour: mulabit_core::section::fuselage::ContourFn,
) -> RumpResult {
    let params = Params::from_file(&fixture("original_params.toml")).unwrap();
    let (_, results, _) = run_fuselage_cards(deck(steg, rump_options), &params, contour);
    assert_eq!(results.len(), 1);
    results.into_iter().next().unwrap()
}

fn solution(result: &RumpResult) -> &SectionSolution {
    match &result.vertical.result {
        Ok(solution) => solution,
        Err(e) => panic!("section not computed: {e}"),
    }
}

/// Inward normal angle along a polygon side with outward normal angle
/// `outward` [rad].
fn inward(outward: f64) -> f64 {
    outward - PI
}

/// Box contour (x %, y %, inward normal angle) from (50, 0) over the top
/// and back along the bottom: 2 cm pieces on the sides, 2.5 cm on top and
/// bottom, corners on contour points (normal along the bisector).
fn box_contour(_: usize, _: f64, _: f64, _: f64, _: f64, _: f64) -> Vec<(f64, f64, f64)> {
    let (half_b, half_h) = (BOX_WIDTH_CM / 2.0, BOX_HEIGHT_CM / 2.0);
    // (end point, pieces, outward normal angle of the side)
    let sides = [
        ((half_b, half_h), 10, 0.0),
        ((-half_b, half_h), 40, 0.5 * PI),
        ((-half_b, -half_h), 20, PI),
        ((half_b, -half_h), 40, 1.5 * PI),
        ((half_b, 0.0), 10, 2.0 * PI),
    ];
    let mut points = vec![(half_b, 0.0, -PI)];
    let mut start = (half_b, 0.0);
    for (k, &(end, pieces, outward)) in sides.iter().enumerate() {
        for i in 1..=pieces {
            let t = i as f64 / pieces as f64;
            let p = (
                start.0 + (end.0 - start.0) * t,
                start.1 + (end.1 - start.1) * t,
            );
            let angle = if i == pieces && k + 1 < sides.len() {
                inward(outward + 0.25 * PI)
            } else {
                inward(outward)
            };
            points.push((p.0, p.1, angle));
        }
        start = end;
    }
    assert_eq!(points.len(), POINTS);
    points
}

/// Circle of radius 50 % through (50, 0), counter-clockwise.
fn tube_contour(_: usize, _: f64, _: f64, _: f64, _: f64, _: f64) -> Vec<(f64, f64, f64)> {
    (0..POINTS)
        .map(|i| {
            let phi = 2.0 * PI * i as f64 / (POINTS - 1) as f64;
            (
                TUBE_RADIUS_CM * phi.cos(),
                TUBE_RADIUS_CM * phi.sin(),
                phi - PI,
            )
        })
        .collect()
}

/// INT_0^l (a + b s)^2 ds.
fn linear_squared(a: f64, b: f64, l: f64) -> f64 {
    a * a * l + a * b * l * l + b * b * l.powi(3) / 3.0
}

/// INT_0^h (a + c (h u - u^2)/2)^2 du: a web with the start flow a in a
/// box of height h, c = t/I.
fn web_squared(a: f64, c: f64, h: f64) -> f64 {
    a * a * h + a * c * h.powi(3) / 6.0 + c * c * h.powi(5) / 120.0
}

/// Closed-form k G A [N] of the single-cell box (centre line b x h) for a
/// shear force normal to the side b: flanges linear from the axis of
/// symmetry, webs parabolic.
fn single_box(b: f64, h: f64) -> f64 {
    let t = WALL_CM;
    let inertia = b * t * h * h / 2.0 + t * h.powi(3) / 6.0;
    let c = t / inertia;
    let corner = c * h * b / 4.0;
    let energy = 4.0 * linear_squared(0.0, c * h / 2.0, b / 2.0) + 2.0 * web_squared(corner, c, h);
    SHEAR_MODULUS_N_PER_CM2 * t / energy
}

/// Closed-form k G A [N] of the two-cell box (centre web parallel to the
/// side walls) for a shear force parallel to the webs: flange flow f0 +
/// c h s/2 from the centre web, f0 from zero twist of each cell.
fn two_cell_box(b: f64, h: f64) -> f64 {
    let t = WALL_CM;
    let inertia = b * t * h * h / 2.0 + t * h.powi(3) / 4.0;
    let c = t / inertia;
    let corner = c * h * b / 4.0;
    let f0 = -(c * h * b * b / 8.0 + corner * h) / (b + 3.0 * h);
    let energy = 4.0 * linear_squared(f0, c * h / 2.0, b / 2.0)
        + 2.0 * web_squared(f0 + corner, c, h)
        + web_squared(-2.0 * f0, c, h);
    SHEAR_MODULUS_N_PER_CM2 * t / energy
}

fn assert_close(label: &str, value: Option<f64>, expected: f64) {
    let value = value.unwrap_or_else(|| panic!("{label}: not evaluated"));
    let rel = (value / expected - 1.0).abs();
    eprintln!("{label}: k G A = {value:.6e} N, closed form {expected:.6e} N, rel {rel:.2e}");
    assert!(
        rel < THIN_WALL_REL_TOL,
        "{label}: {value} vs {expected} (rel {rel:e})"
    );
}

#[test]
fn circular_tube_has_shear_coefficient_one_half() {
    let result = solve("STEG 0\n", "", tube_contour);
    let s = solution(&result);
    let wall_area = s.props.axial_stiffness_n / YOUNGS_MODULUS_N_PER_CM2;
    let expected = TUBE_SHEAR_COEFFICIENT * SHEAR_MODULUS_N_PER_CM2 * wall_area;
    assert_close(
        "tube vertical",
        s.stress.shear_stiffness_vertical_n,
        expected,
    );
    assert_close(
        "tube horizontal",
        s.stress.shear_stiffness_horizontal_n,
        expected,
    );
}

#[test]
fn rectangular_box_matches_the_thin_walled_closed_form() {
    let result = solve("STEG 0\n", "*Q", box_contour);
    let s = solution(&result);
    let (b, h) = (BOX_WIDTH_CM - WALL_CM, BOX_HEIGHT_CM - WALL_CM);
    assert_close(
        "box vertical",
        s.stress.shear_stiffness_vertical_n,
        single_box(b, h),
    );
    assert_close(
        "box horizontal",
        s.stress.shear_stiffness_horizontal_n,
        single_box(h, b),
    );
}

#[test]
fn two_cell_box_matches_the_closed_form_with_cell_closure() {
    let result = solve("STEG -1 1 0 0 0 0\n", "*Q", box_contour);
    let s = solution(&result);
    assert_eq!(s.stress.cells.len(), 2);
    let (b, h) = (BOX_WIDTH_CM - WALL_CM, BOX_HEIGHT_CM - WALL_CM);
    assert_close(
        "two-cell vertical",
        s.stress.shear_stiffness_vertical_n,
        two_cell_box(b, h),
    );
}
