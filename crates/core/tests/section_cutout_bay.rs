//! Open fuselage section in a canopy-cutout bay (RUMP words 8 and 9,
//! docs/CARDS.md "Cutout bay"; docs/PROJECT.md "Torsion in the cutout
//! bay"): the torsion is carried by the differential bending of the two
//! side walls between the bounding frames, not by Saint-Venant shear.
//!
//! The U of `section_open_fuselage.rs` (circle r = 0.5 m, floor 30 cm below
//! the axis, opening above 20 cm), in a bay of L = 0.8 m at 0.25 m behind
//! its middle, torque 100 N m in the horizontal run. Checks against hand
//! calculations from the segment geometry: per wall the couple force F =
//! T/b (shear), no axial force and the moment F a (normal stress); the
//! equivalent stiffness GJ_eq = b^2 L / SUM (L^3/(12 EI) + L/(G A)).

mod common;

use common::section_ref::run_fuselage_cards;
use mulabit_core::params::Params;
use mulabit_core::section::fuselage::{
    contour, floor_corner_x_pct, upper_x_pct_at_height, RumpResult,
};
use mulabit_core::section::SectionSolution;
use std::path::PathBuf;

/// Young's and shear modulus of the test laminate [N/cm^2] (SCHI card).
const MODULUS_N_PER_CM2: f64 = 2_500_000.0;
/// Radius = half width = half heights [m]; floor depth and opening height.
const RADIUS_M: f64 = 0.5;
const FLOOR_DEPTH_M: f64 = 0.3;
const OPENING_HEIGHT_M: f64 = 0.2;
/// Lever arm from the bay middle and bay length [m].
const ARM_M: f64 = 0.25;
const BAY_M: f64 = 0.8;
/// Torque of the RULA card [N m].
const TORQUE_N_M: f64 = 100.0;
const POINTS: usize = 61;
/// Relative tolerance of the hand calculations (same formulas, other
/// summation order).
const HAND_REL_TOL: f64 = 1e-9;
/// Wall bending stiffness of the mirror-image walls [-]: the pieces are
/// taken straight between their end points, and the two walls are split
/// differently (docs/CARDS.md "Cutout bay", limits).
const CHORD_APPROXIMATION_REL: f64 = 3e-2;

fn fixture(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures")
        .join(name)
}

fn deck() -> Vec<u8> {
    let s_e = RADIUS_M;
    let floor = floor_corner_x_pct(RADIUS_M, RADIUS_M, s_e, FLOOR_DEPTH_M).unwrap();
    let edge = upper_x_pct_at_height(RADIUS_M, RADIUS_M, s_e, OPENING_HEIGHT_M).unwrap();
    let at_41 = |head: &str, data: &str| format!("{head:<40}{data}\n");
    let mut text = String::new();
    text += &at_41("SCHI 01 Test", "2500000 2500000 400000 1.9 29600 2780  N");
    text += "SCHA 1 1 2.0\n";
    text += "SCHA 2 1 3.0\n";
    text += "STEG 0\n";
    text += &format!(
        "EINT 1 1 1 {edge:.4} 0  2 0 1 {:.4} 0  3 1 2 {:.4} 0.1\nEINT 4 2 2 {floor:.4} -0.1  \
         5 1 2 50 0\n",
        -edge, -floor
    );
    text += &at_41("RULA Test", &format!("-1000 500 {TORQUE_N_M} 3.0  F"));
    text += "0 0.5 4 0.5  1.0 2.0   N\n";
    text += &format!(
        "RUMP  1.00 0.5 0.5 0.5 0.5 0.5 {FLOOR_DEPTH_M} {ARM_M} {BAY_M}  *P 0 0 {POINTS}\n"
    );
    text += "ENDE\n";
    text.into_bytes()
}

fn solve() -> RumpResult {
    let params = Params::from_file(&fixture("original_params.toml")).unwrap();
    let (_, results, _) = run_fuselage_cards(deck(), &params, contour);
    assert_eq!(results.len(), 1);
    results.into_iter().next().unwrap()
}

fn solution(result: &mulabit_core::section::SectionStation) -> &SectionSolution {
    match &result.result {
        Ok(solution) => solution,
        Err(e) => panic!("section not computed: {e}"),
    }
}

/// A wall piece: (x1, y1, x2, y2, arc length, thickness) [cm], split at
/// the section middle like the program (the floor crosses it).
fn pieces(s: &SectionSolution, mid: f64) -> [Vec<[f64; 6]>; 2] {
    let mut walls = [Vec::new(), Vec::new()];
    for g in s.stress.segments.iter().filter(|g| !g.connector) {
        let split = if (g.x1_cm - mid) * (g.x2_cm - mid) < 0.0 {
            (mid - g.x1_cm) / (g.x2_cm - g.x1_cm)
        } else {
            1.0
        };
        let ym = g.y1_cm + split * (g.y2_cm - g.y1_cm);
        for (f, ya, yb, x) in [
            (split, g.y1_cm, ym, g.x1_cm),
            (1.0 - split, ym, g.y2_cm, g.x2_cm),
        ] {
            if f > 0.0 {
                let wall = usize::from(x >= mid);
                walls[wall].push([x, ya, x, yb, f * g.arc_length_cm, g.thickness_cm]);
            }
        }
    }
    walls
}

#[test]
fn couple_loads_and_equivalent_stiffness_by_hand() {
    let result = solve();
    let h = solution(&result.horizontal);
    let walls = h.stress.cutout_walls.expect("cutout walls");
    // symmetric section: the middle between the extremes, b = 2 r
    let xs = h.outline_cm.iter().map(|p| p.0);
    let (lo, hi) = xs.fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), x| {
        (a.min(x), b.max(x))
    });
    let mid = walls.middle_x_cm;
    assert!((mid - 0.5 * (lo + hi)).abs() < 1e-6, "{mid} {lo} {hi}");
    assert!(
        (walls.width_m - 2.0 * RADIUS_M).abs() < 1e-6,
        "{}",
        walls.width_m
    );
    // hand: EI and G A of each wall from the pieces
    let g_mod = 400_000.0;
    let mut gj_compliance = 0.0;
    for (w, list) in pieces(h, mid).iter().enumerate() {
        let ea: f64 = list.iter().map(|p| MODULUS_N_PER_CM2 * p[5] * p[4]).sum();
        let ey: f64 = list
            .iter()
            .map(|p| MODULUS_N_PER_CM2 * p[5] * p[4] * 0.5 * (p[1] + p[3]))
            .sum();
        let zc = ey / ea;
        let ei: f64 = list
            .iter()
            .map(|p| {
                let (m, d) = (0.5 * (p[1] + p[3]) - zc, p[3] - p[1]);
                MODULUS_N_PER_CM2 * p[5] * p[4] * (m * m + d * d / 12.0)
            })
            .sum();
        let ga: f64 = list
            .iter()
            .filter(|p| p[4] > 0.0)
            .map(|p| g_mod * p[5] * (p[3] - p[1]).powi(2) / p[4])
            .sum();
        assert!((walls.centroid_y_cm[w] - zc).abs() < 1e-9);
        assert!((walls.bending_stiffness_n_cm2[w] / ei - 1.0).abs() < HAND_REL_TOL);
        assert!((walls.shear_stiffness_n[w] / ga - 1.0).abs() < HAND_REL_TOL);
        let ei_m2 = ei / 1e4;
        gj_compliance += BAY_M.powi(3) / (12.0 * ei_m2) + BAY_M / ga;
    }
    // the two walls are mirror images up to the chord approximation of
    // the pieces (the right wall is two pieces, split at the contour
    // start, the left one; measured 1.5 %)
    let [l, r] = walls.bending_stiffness_n_cm2;
    assert!((l / r - 1.0).abs() < CHORD_APPROXIMATION_REL, "{l} {r}");
    // GJ_eq = b^2 L / (c_l + c_r), also the section's torsional stiffness
    let gj = walls.width_m.powi(2) * BAY_M / gj_compliance;
    assert!((walls.torsional_stiffness_n_m2 / gj - 1.0).abs() < HAND_REL_TOL);
    let section_gj = h.stress.torsion.torsional_stiffness_n_cm2 / 1e4;
    assert!((section_gj / gj - 1.0).abs() < HAND_REL_TOL);
    // far above the Saint-Venant stiffness of the 2 / 3 mm walls
    let saint_venant: f64 = h
        .stress
        .segments
        .iter()
        .filter(|g| !g.connector)
        .map(|g| g_mod * g.thickness_cm.powi(3) * g.arc_length_cm / 3.0 / 1e4)
        .sum();
    assert!(gj > 1e3 * saint_venant, "{gj} vs {saint_venant}");

    // couple loads of the torque envelope (MT = -MD in the run)
    let mt = result.horizontal.input.torsion_moment_n_m;
    assert!((mt.abs() - TORQUE_N_M).abs() < 1e-9);
    let force = mt / walls.width_m;
    for (w, sign) in [(0usize, -1.0f64), (1, 1.0)] {
        let segs: Vec<_> = h
            .stress
            .segments
            .iter()
            .filter(|g| !g.connector && usize::from(0.5 * (g.x1_cm + g.x2_cm) >= mid) == w)
            .filter(|g| (g.x1_cm - mid) * (g.x2_cm - mid) >= 0.0)
            .collect();
        // shear: SUM q dz = F per wall (the vertical force of the couple)
        let vertical: f64 = segs
            .iter()
            .map(|g| g.torsion_flow_n_per_cm * (g.y2_cm - g.y1_cm))
            .sum();
        assert!(
            (vertical - sign * force).abs() < 1e-9 * force.abs(),
            "wall {w}: {vertical} vs {}",
            sign * force
        );
    }
    // normal stress: linear over the wall height, M = F a, zero force
    // (whole walls, with the split floor)
    let mut moment = [0.0f64; 2];
    let mut axial = [0.0f64; 2];
    for g in h.stress.segments.iter().filter(|g| !g.connector) {
        let split = if (g.x1_cm - mid) * (g.x2_cm - mid) < 0.0 {
            (mid - g.x1_cm) / (g.x2_cm - g.x1_cm)
        } else {
            1.0
        };
        let ym = g.y1_cm + split * (g.y2_cm - g.y1_cm);
        // stress linear in y within a wall: at the split point from the
        // end of the same wall
        let (s1, s2) = (
            g.sigma_torsion_start_n_per_cm2,
            g.sigma_torsion_end_n_per_cm2,
        );
        let zc = walls.centroid_y_cm;
        let at = |w: usize, y: f64, ref_y: f64, ref_s: f64| ref_s * (y - zc[w]) / (ref_y - zc[w]);
        for (f, ya, yb, x, sa, sb) in [
            (
                split,
                g.y1_cm,
                ym,
                g.x1_cm,
                s1,
                at(usize::from(g.x1_cm >= mid), ym, g.y1_cm, s1),
            ),
            (
                1.0 - split,
                ym,
                g.y2_cm,
                g.x2_cm,
                at(usize::from(g.x2_cm >= mid), ym, g.y2_cm, s2),
                s2,
            ),
        ] {
            if f <= 0.0 {
                continue;
            }
            let w = usize::from(x >= mid);
            let s = f * g.arc_length_cm;
            let t = g.thickness_cm;
            // linear sigma and y over the piece: exact integrals
            axial[w] += 0.5 * (sa + sb) * t * s;
            moment[w] += t * s * ((sa * ya + sb * yb) / 3.0 + (sa * yb + sb * ya) / 6.0)
                - 0.5 * (sa + sb) * t * s * zc[w];
        }
    }
    for (w, sign) in [(0usize, -1.0f64), (1, 1.0)] {
        let expected = sign * force * ARM_M * 100.0;
        assert!(
            axial[w].abs() < 1e-6 * expected.abs(),
            "wall {w}: N {}",
            axial[w]
        );
        assert!(
            (moment[w] / expected - 1.0).abs() < 1e-9,
            "wall {w}: M {} vs {expected}",
            moment[w]
        );
    }
}

#[test]
fn bay_words_are_checked() {
    let params = Params::from_file(&fixture("original_params.toml")).unwrap();
    let text = String::from_utf8(deck())
        .unwrap()
        .replace(&format!(" {ARM_M} {BAY_M} "), &format!(" {ARM_M} "));
    // eight words: the card is rejected
    let (_, results, _) = run_fuselage_cards(text.into_bytes(), &params, contour);
    assert!(results.is_empty());
}
