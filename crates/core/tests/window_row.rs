//! Side openings with a carrying roof (docs/PROJECT.md): the section
//! solver on a circular shell cut by a window on each side (RUMP words 10
//! to 15) against hand calculations of the two parts, and the geometry of
//! the rows on a synthetic fuselage. The solution for the axial couple has
//! its hand calculations in `section::window_bay`.

mod common;

use common::section_ref::run_fuselage_cards;
use mulabit_core::input::json::{from_dat, to_dat};
use mulabit_core::params::Params;
use mulabit_core::project::{self, window_row, CutoutSide, FuselageCutout, Project, WindowPosts};
use mulabit_core::section::fuselage::{contour, upper_x_pct_at_height};
use mulabit_core::section::stress::StressReport;
use std::f64::consts::PI;
use std::path::PathBuf;

/// Young's modulus [N/cm^2], wall [cm], radius [cm] of the test shell.
const MODULUS: f64 = 2_500_000.0;
const WALL_CM: f64 = 0.2;
const RADIUS_CM: f64 = 50.0;
/// Window edges above and below the axis [m] (0.3 r: asin = 0.3047 rad).
const EDGE_M: f64 = 0.15;
/// Vertical load of the RULA card at x = 3 m, section at x = 1 m.
const FORCE_N: f64 = 1000.0;
const MOMENT_N_M: f64 = 2000.0;
/// Walls as parabolas between their ends (pieces of at most 0.75 rad)
/// against the circle [-]: 0.6 % on the EI of the full section, 1.3 % on
/// the own EI of an arc (a small difference of two large moments).
const ARC_TOLERANCE: f64 = 2e-2;

/// The vertical run of the shell for the window words.
fn solve(window: &str) -> StressReport {
    let edge = upper_x_pct_at_height(0.5, 0.5, 0.5, EDGE_M).unwrap();
    let at_41 = |head: &str, data: &str| format!("{head:<40}{data}\n");
    let mut text = at_41("SCHI 01 Test", "2500000 2500000 400000 1.9 29600 2780  N");
    text += "SCHA 1 1 2.0\nSTEG 0\n";
    // openings beside the axis, the arcs in pieces of x = 25 %
    text += &format!("EINT 1 0 1 {edge:.4} 0  2 1 1 25 0  3 1 1 0 0  4 1 1 -25 0\n");
    text += &format!(
        "EINT 5 1 1 {:.4} 0  6 0 2 {:.4} 0  7 1 2 -25 0\n",
        -edge, -edge
    );
    text += &format!("EINT 8 1 2 0 0  9 1 2 25 0  10 1 2 {edge:.4} 0  11 0 2 50 0\n");
    text += &at_41("RULA Test", &format!("{FORCE_N} 0 0 3.0  F"));
    text += "0 0.5 4 0.5  1.0 2.0   N\n";
    text += &format!("RUMP  1.00 0.5 0.5 0.5 0.5 0.5 0 0 2.0 {window}  *P 0 0 61\nENDE\n");
    let (_, results, _) = run_fuselage_cards(text.into_bytes(), &Params::default(), contour);
    results[0].vertical.result.as_ref().unwrap().stress.clone()
}

/// EA [N], centroid [cm] and own EI [N cm^2] of one arc of half angle beta
/// about the vertical: beta = pi/2 - asin(0.3).
fn arc() -> (f64, f64, f64) {
    let beta = PI / 2.0 - 0.3f64.asin();
    let ea = MODULUS * WALL_CM * RADIUS_CM * 2.0 * beta;
    let centroid = RADIUS_CM * beta.sin() / beta;
    let about_axis = MODULUS * WALL_CM * RADIUS_CM.powi(3) * (beta + beta.sin() * beta.cos());
    (ea, centroid, about_axis - ea * centroid * centroid)
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() <= ARC_TOLERANCE * b.abs(), "{a} against {b}");
}

/// Normal stresses of the vertical run at the top and the bottom.
fn extremes(stress: &StressReport) -> [f64; 2] {
    stress.extreme_fibre_sigma_n_per_cm2
}

#[test]
fn stiff_posts_give_the_full_section_and_no_posts_the_sum_of_the_parts() {
    let (ea, y, own) = arc();
    let cm2 = 1e4;
    // rigid posts, station in the middle of its post bay
    let stress = solve("0 0.5 1.0 2.0 0 1000000000");
    let w = stress.window_bay.unwrap();
    let full = 2.0 * own + 2.0 * ea * y * y;
    close(w.full_bending_stiffness_n_m2 * cm2, full);
    close(w.effective_bending_stiffness_n_m2 * cm2, full);
    close(
        extremes(&stress)[0],
        -MODULUS * MOMENT_N_M * 100.0 * RADIUS_CM / full,
    );
    close(
        extremes(&stress)[1],
        MODULUS * MOMENT_N_M * 100.0 * RADIUS_CM / full,
    );
    // no posts, free ends: each arc about its own centroid, EI = 2 EI_own
    let stress = solve("0 2.0 1.0 2.0 0 0");
    let w = stress.window_bay.unwrap();
    close(w.effective_bending_stiffness_n_m2 * cm2, 2.0 * own);
    close(
        extremes(&stress)[0],
        -MODULUS * MOMENT_N_M * 100.0 * (RADIUS_CM - y) / (2.0 * own),
    );
    close(
        extremes(&stress)[1],
        MODULUS * MOMENT_N_M * 100.0 * (RADIUS_CM - y) / (2.0 * own),
    );
    // half the shear force in each part
    close(stress.shear_force_check_n, FORCE_N);
}

#[test]
fn shear_between_the_posts_bends_the_parts() {
    // closed ends, no posts: the couple belongs to the moment at the row
    // middle (M = 2000 + 1000 x 0.4 N m at 0.4 m ahead), the rest, -400 N m,
    // bends the two arcs
    let (ea, y, own) = arc();
    let stress = solve("0.4 2.0 1.0 2.0 3 0");
    let full = 2.0 * own + 2.0 * ea * y * y;
    let middle = MOMENT_N_M + FORCE_N * 0.4;
    let sigma = -MODULUS
        * 100.0
        * (middle * RADIUS_CM / full + (MOMENT_N_M - middle) * (RADIUS_CM - y) / (2.0 * own));
    let top = extremes(&stress)[0];
    close(top, sigma);
}

fn synthetic() -> Project {
    let path =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/vtail4/VTAIL4_PROJECT.json");
    project::load(&path).unwrap().project
}

fn opening(x: (f64, f64), z: (f64, Option<f64>), side: CutoutSide) -> FuselageCutout {
    FuselageCutout {
        name: format!("at {}", x.0),
        label: None,
        x_start_m: x.0,
        x_end_m: x.1,
        z_above_m: z.0,
        z_below_m: z.1,
        side: Some(side),
        sill_longeron: None,
    }
}

#[test]
fn rows_posts_and_bays() {
    use CutoutSide::{Both, Left, Right};
    let mut project = synthetic();
    let laminates = project.laminates.clone();
    let fuselage = project.components.fuselage.as_mut().unwrap();
    fuselage.window_posts = Some(WindowPosts {
        stack: "fuselage_front_longeron".into(),
        note: None,
    });
    // two windows 0.4 m high with a post of 0.1 m, closed shell outside
    let window = |a, b, side| opening((a, b), (0.2, Some(0.6)), side);
    fuselage.cutouts = vec![window(2.0, 2.5, Both), window(2.6, 3.0, Both)];
    let row = |f: &project::Fuselage, x| window_row::window_row(f, laminates.as_ref(), x);
    let r = row(fuselage, 2.55).unwrap();
    assert_eq!((r.start_m, r.end_m, r.closed_ends), (2.0, 3.0, [true; 2]));
    assert_eq!(r.posts.len(), 1);
    let post = r.posts[0];
    for (value, hand) in [(post.x_m, 2.55), (post.width_m, 0.1), (post.height_m, 0.4)] {
        assert!((value - hand).abs() < 1e-12, "{value} {hand}");
    }
    // k = 1/(H^3/(12 EI) + 1.2 H/(G t w)), both sides over L = 1 m
    let wall = window_row::post_wall(fuselage, laminates.as_ref()).unwrap();
    let ei = wall.axial_n_per_m * 1e-3 / 12.0;
    let k = 1.0 / (0.064 / (12.0 * ei) + 1.2 * 0.4 / (wall.shear_n_per_m * 0.1));
    assert!((r.post_stiffness_n_per_m2 / (2.0 * k) - 1.0).abs() < 1e-9);
    let bay = row(fuselage, 2.2).unwrap().bay_at(2.2);
    assert!((bay.post_bay_length_m - 0.55).abs() < 1e-12);
    assert!((bay.post_arm_m + 0.075).abs() < 1e-12);
    assert!((bay.row_position_m - 0.275).abs() < 1e-12);
    assert!(row(fuselage, 1.9).is_none() && row(fuselage, 3.1).is_none());
    // a windshield ahead: free end, the strip beside it is a post
    fuselage
        .cutouts
        .push(opening((1.5, 1.95), (0.2, None), Both));
    let r = row(fuselage, 2.2).unwrap();
    assert_eq!((r.start_m, r.closed_ends), (1.95, [false, true]));
    assert_eq!(r.posts.len(), 2);
    // a strip wider than the openings are high ends the row
    fuselage.cutouts = vec![window(2.0, 2.5, Both), window(3.0, 3.4, Both)];
    assert_eq!(row(fuselage, 2.2).unwrap().end_m, 2.5);
    assert!(row(fuselage, 2.7).is_none());
    // a door on the right only: its edges on both sides
    fuselage.cutouts = vec![
        window(2.0, 2.5, Left),
        opening((2.0, 2.5), (-0.1, Some(0.6)), Right),
    ];
    assert_eq!(row(fuselage, 2.2).unwrap().edges_m, [-0.1, 0.6]);
    assert!(window_row::asymmetric(fuselage, 2.2));
    // without a lay-up the posts transfer nothing and bound no bay
    fuselage.window_posts = None;
    fuselage.cutouts = vec![window(2.0, 2.5, Both), window(2.6, 3.0, Both)];
    let r = row(fuselage, 2.2).unwrap();
    assert_eq!((r.post_stiffness_n_per_m2, r.post_bay_m), (0.0, (2.0, 3.0)));
}

#[test]
fn window_words_survive_the_card_round_trip() {
    let built = project::build(&synthetic(), "").unwrap();
    let mut seen = 0;
    for deck in &built.decks {
        let text = to_dat(&deck.document).unwrap();
        let back = from_dat(&text);
        let windows = |d: &mulabit_core::input::json::InputDocument| -> Vec<_> {
            d.steps
                .iter()
                .filter_map(|s| match s {
                    mulabit_core::input::json::Step::FuselageSection(s) => {
                        Some((s.window_bay, s.torsion_detail))
                    }
                    _ => None,
                })
                .collect()
        };
        assert_eq!(windows(&deck.document), windows(&back));
        seen += windows(&back).iter().filter(|w| w.0.is_some()).count();
    }
    assert!(seen > 0);
}
