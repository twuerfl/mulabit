//! Analytic buckling sensitivities of the optimizer (docs/OPTIMIZER.md,
//! "Sensitivities"): the plate factors of the Legacy wing predicted from
//! the recorded Ritz modes ([`PanelSolve::Linearized`]) against central
//! finite differences of the full solution, for a ply count and a core
//! thickness of the box skin (decks and section analysis re-run in both,
//! so the redistribution of the membrane loads is part of the check).

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::project::buckling::{
    self, BucklingMode, BucklingModes, BucklingReport, PanelSolve,
};
use mulabit_core::project::{self, summary, Built, Project};
use std::path::PathBuf;

/// Step of the central differences [plies or mm]: large enough that the
/// change of ln lambda (~1e-2) stands far above the accuracy of the
/// long-panel wavelength refinement (~1e-5), small enough for a
/// truncation error well below the tolerance.
const STEP: f64 = 0.1;
/// Largest median relative difference of the predicted against the
/// solved derivatives over the panels [-]. The prediction keeps the base's
/// governing load case and shear direction and the panel widths (the
/// contour moves with the wall thickness: the curvature change is
/// predicted, the width change of ~1e-5 is not), and near the switch of
/// the critical mode it follows the aggregate of the near modes
/// (`ritz::MODE_AGGREGATION_EXPONENT`); measured on the Legacy box skin:
/// median 1.3 % (ply count) and 0.4 % (core thickness). The Ritz-level
/// tests (`buckling::ritz`) check the sensitivity itself to 1e-4.
const MEDIAN_TOLERANCE: f64 = 3e-2;
/// Largest relative difference of a single panel [-]: a panel whose
/// critical mode is about to switch (largest measured 18 %).
const PANEL_TOLERANCE: f64 = 0.25;
/// Derivatives smaller than this [1/unit] are not compared (panels hardly
/// touched by the box skin).
const NEGLIGIBLE: f64 = 1e-3;

fn legacy() -> Project {
    let path =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/legacy/LEGACY_PROJECT.json");
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

fn report(project: &Project, solve: PanelSolve) -> BucklingReport {
    report_of(project, solve, BucklingModes::ALL)
}

/// The report of the wing with the given modes only.
fn report_of(project: &Project, solve: PanelSolve, modes: BucklingModes) -> BucklingReport {
    let built: Built = project::build(project, "LEGACY_PROJECT.json").unwrap();
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let runs: Vec<summary::DeckRun> = summary::run_decks(&built, &options)
        .into_iter()
        .filter(|r| r.deck.name == "wing" || r.deck.kind.key() == "wing")
        .collect();
    buckling::evaluate_parts_with(&built.project, &built.derived, &[], &runs, solve, modes)
}

/// The box skin with layer `layer` changed by `delta` (plies or mm).
fn changed(layer: usize, delta: f64) -> Project {
    let mut p = legacy();
    let stack = p
        .laminates
        .as_mut()
        .unwrap()
        .stacks
        .iter_mut()
        .find(|s| s.name == "wing_box_skin")
        .unwrap();
    let l = &mut stack.layers[layer];
    if let Some(t) = &mut l.thickness_mm {
        *t += delta;
    } else {
        l.relaxed_count = Some(f64::from(l.count.unwrap()) + delta);
    }
    p
}

fn check(layer: usize) {
    let base = report(&legacy(), PanelSolve::Record);
    assert!(!base.linearizations.is_empty());
    let (up, down) = (changed(layer, STEP), changed(layer, -STEP));
    let solved = [
        report(&up, PanelSolve::Full),
        report(&down, PanelSolve::Full),
    ];
    let predicted = [
        report(&up, PanelSolve::Linearized(&base)),
        report(&down, PanelSolve::Linearized(&base)),
    ];
    let mut errors = Vec::new();
    for (i, p) in base.panels.iter().enumerate() {
        if p.zone != "box_skin" || p.mode != Some(BucklingMode::Panel) {
            continue;
        }
        let same = |r: &BucklingReport| {
            let q = &r.panels[i];
            q.zone == p.zone
                && q.station_m == p.station_m
                && q.load_case == p.load_case
                && q.mode == Some(BucklingMode::Panel)
        };
        if !solved.iter().chain(&predicted).all(same) {
            continue;
        }
        let ln = |r: &BucklingReport| r.panels[i].panel_factor.unwrap().ln();
        let fd = (ln(&solved[0]) - ln(&solved[1])) / (2.0 * STEP);
        let analytic = (ln(&predicted[0]) - ln(&predicted[1])) / (2.0 * STEP);
        if fd.abs() < NEGLIGIBLE {
            continue;
        }
        let error = (analytic - fd).abs() / fd.abs();
        assert!(
            error <= PANEL_TOLERANCE,
            "panel {i} at {} m: {analytic} vs {fd}",
            p.station_m
        );
        errors.push(error);
    }
    assert!(errors.len() > 10, "{} panels compared", errors.len());
    errors.sort_by(f64::total_cmp);
    let median = errors[errors.len() / 2];
    assert!(median <= MEDIAN_TOLERANCE, "median {median}");
}

#[test]
fn ply_count_sensitivity_of_the_box_skin_panels() {
    check(1);
}

#[test]
fn core_thickness_sensitivity_of_the_box_skin_panels() {
    check(2);
}

/// A whole ply more on the box skin: its own panels are solved, the others are
/// predicted from the changed loads and stay within half a percent (the limit
/// `REJECTED_PREDICTION` of the discrete search).
#[test]
fn panels_of_the_other_zones_follow_their_loads() {
    const PREDICTION: f64 = 0.005;
    let base = report(&legacy(), PanelSolve::Record);
    let up = changed(1, 1.0);
    let solved = report(&up, PanelSolve::Full);
    let predicted = report(&up, PanelSolve::Redistributed(&base));
    assert_eq!(solved.panels.len(), predicted.panels.len());
    let mut others = Vec::new();
    for (a, b) in solved.panels.iter().zip(&predicted.panels) {
        let (Some(x), Some(y)) = (a.load_factor, b.load_factor) else {
            assert_eq!(a.load_factor, b.load_factor);
            continue;
        };
        if a.zone == "box_skin" {
            assert_eq!(x, y, "{} at {} m", a.zone, a.station_m);
        } else {
            others.push((y / x - 1.0, a.zone.clone(), a.station_m, x));
        }
    }
    assert!(others.len() > 10, "{}", others.len());
    others.sort_by(|a, b| a.0.total_cmp(&b.0));
    eprintln!("{:?} {:?}", &others[..8], others.last());
    assert!(others[0].0 > -PREDICTION, "{:?}", others[0]);
}

/// The modes evaluated one at a time give the complete evaluation: the
/// smallest of them is the governing factor of every panel, over all load
/// cases.
#[test]
fn modes_one_at_a_time_give_the_complete_report() {
    const NONE: BucklingModes = BucklingModes {
        panel: false,
        wrinkling: false,
        dimpling: false,
        crimping: false,
        column_buckling: false,
        crippling: false,
    };
    /// The convergence refinement lowers a plate factor by at most the
    /// convergence tolerance, and only where the plate mode governs.
    const REFINEMENT: f64 = 0.02;
    let project = legacy();
    let all = report(&project, PanelSolve::Full);
    let plates: Vec<_> = all.panels.iter().filter(|p| p.cap.is_none()).collect();
    let single = [
        BucklingModes {
            panel: true,
            ..NONE
        },
        BucklingModes {
            wrinkling: true,
            ..NONE
        },
        BucklingModes {
            dimpling: true,
            ..NONE
        },
        BucklingModes {
            crimping: true,
            ..NONE
        },
    ]
    .map(|modes| report_of(&project, PanelSolve::Full, modes));
    let mut plate_below_wrinkling = 0;
    for (i, panel) in plates.iter().enumerate() {
        let factors: Vec<Option<f64>> = single
            .iter()
            .map(|r| {
                assert_eq!(r.panels.len(), plates.len());
                assert_eq!(r.panels[i].segments, panel.segments);
                r.panels[i].load_factor
            })
            .collect();
        let smallest = factors.iter().flatten().copied().reduce(f64::min);
        match (panel.load_factor, smallest) {
            (Some(a), Some(b)) => assert!((a / b - 1.0).abs() < REFINEMENT, "{a} {b}"),
            (a, b) => assert_eq!(a, b),
        }
        if let (Some(plate), Some(wrinkling)) = (factors[0], factors[1]) {
            plate_below_wrinkling += usize::from(plate < wrinkling);
        }
    }
    assert!(plate_below_wrinkling > 0);
}
