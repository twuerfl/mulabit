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

/// The Legacy with honeycomb cores as sized on 2026-12-20: a method test does
/// not follow the sizing of the example (tests/base_projects/README.md). Its box
/// skin buckles as plates; the skin sized since then dimples first.
fn legacy() -> Project {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/base_projects/legacy/LEGACY_HONEYCOMB_PROJECT.json");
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

/// Wrinkling on the honeycomb of the box skin over the core thickness: the
/// optimizer's derivative (prediction from the recorded design) is that of the
/// solution, and both are the closed form d ln(sigma)/dt_c = -1/(2 t_c), as the
/// allowable falls with the root of the thickness and the core carries no
/// membrane load. The wall grows inwards, so the forces of the section and with
/// them the stress change a little. With the conservative coefficient 0.33, as
/// with the default the core of 6 mm is so thin that the form of the solid core,
/// which does not know the thickness, governs in part of the panels; there the
/// optimizer's derivative is compared with the solution alone.
#[test]
fn core_thickness_lowers_the_wrinkling_factor_of_a_honeycomb() {
    /// Share of the section forces in the derivative [-].
    const SECTION_CHANGE: f64 = 0.25;
    const CORE_LAYER: usize = 2;
    let laminates = legacy().laminates.unwrap();
    let stack = laminates.stacks.iter().find(|s| s.name == "wing_box_skin");
    let core_mm = stack.unwrap().layers[CORE_LAYER].thickness_mm.unwrap();
    let closed_form = -0.5 / core_mm;
    for (k, honeycomb_form_governs) in [(0.33, true), (0.60, false)] {
        let with = |project| with_honeycomb_coefficient(project, k);
        let base = report(&with(legacy()), PanelSolve::Record);
        let up = with(changed(CORE_LAYER, STEP));
        let down = with(changed(CORE_LAYER, -STEP));
        let solved = [&up, &down].map(|p| report(p, PanelSolve::Full));
        let predicted = [&up, &down].map(|p| report(p, PanelSolve::Linearized(&base)));
        let mut compared = 0;
        for (i, p) in base.panels.iter().enumerate() {
            let same = |r: &BucklingReport| r.panels[i].load_case == p.load_case;
            if p.zone != "box_skin"
                || p.wrinkling_factor.is_none()
                || !solved.iter().chain(&predicted).all(same)
            {
                continue;
            }
            let ln = |r: &BucklingReport| r.panels[i].wrinkling_factor.unwrap().ln();
            let slope = |r: &[BucklingReport; 2]| (ln(&r[0]) - ln(&r[1])) / (2.0 * STEP);
            let (fd, forward) = (slope(&solved), slope(&predicted));
            assert!(
                (forward / fd - 1.0).abs() < 1e-6,
                "{} m: {forward} {fd}",
                p.station_m
            );
            assert!(
                !honeycomb_form_governs || (fd / closed_form - 1.0).abs() < SECTION_CHANGE,
                "{} m: {fd} {closed_form}",
                p.station_m
            );
            compared += 1;
        }
        assert!(compared > 10, "{compared} panels compared");
    }
}

/// The project with another `buckling.honeycomb_wrinkling_coefficient`.
fn with_honeycomb_coefficient(mut project: Project, coefficient: f64) -> Project {
    let mut settings = project.buckling.take().unwrap_or_default();
    settings.honeycomb_wrinkling_coefficient = coefficient;
    project.buckling = Some(settings);
    project
}

/// The coefficient of the honeycomb form is an input: absent it is 0.60. From
/// 0.30 to 0.15 it halves the wrinkling factors, as this form governs in the
/// whole skin with such small values. A value that is not positive is an input
/// error.
#[test]
fn the_honeycomb_wrinkling_coefficient_is_an_input() {
    let with = |k: f64| with_honeycomb_coefficient(legacy(), k);
    let absent = legacy().buckling.unwrap_or_default();
    assert_eq!(absent.honeycomb_wrinkling_coefficient, 0.60);
    let wrinkling = BucklingModes {
        panel: false,
        wrinkling: true,
        ..PLATES_ONLY
    };
    let full = report_of(&with(0.30), PanelSolve::Full, wrinkling);
    let half = report_of(&with(0.15), PanelSolve::Full, wrinkling);
    let mut compared = 0;
    for (a, b) in full.panels.iter().zip(&half.panels) {
        if let (true, Some(a), Some(b)) =
            (a.zone == "box_skin", a.wrinkling_factor, b.wrinkling_factor)
        {
            assert!((a / b - 2.0).abs() < 1e-9, "{a} {b}");
            compared += 1;
        }
    }
    assert!(compared > 10, "{compared} panels compared");
    for k in [0.0, -0.60, f64::NAN] {
        let errors = format!("{:?}", project::validate(&with(k)));
        assert!(errors.contains("honeycomb_wrinkling_coefficient"));
    }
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

/// Panels that cannot decide keep their prediction ([`PanelSolve::Decide`]): at
/// the unchanged design that is the solution, with a ply more or less on the
/// box skin every panel reported below RF 1.5 is solved, and none of the others
/// is violated. A kept record predicts the value it was kept with.
#[test]
fn only_panels_far_from_their_limit_keep_the_prediction() {
    const DECIDED_RF: f64 = 1.5;
    let project = legacy();
    let reserve = |p: &buckling::PanelResult| match p.criterion {
        buckling::Criterion::Ultimate => p.load_factor.unwrap() / project.strength.safety_factor,
        buckling::Criterion::Limit => p.load_factor.unwrap(),
    };
    let base = report(&project, PanelSolve::Record);
    let same = report(&project, PanelSolve::Decide(&base));
    assert_eq!(same.linearizations.len(), base.linearizations.len());
    for (a, b) in base.panels.iter().zip(&same.panels) {
        assert_eq!(a.load_factor, b.load_factor, "{} {} m", a.zone, a.station_m);
    }
    for step in [1.0, -1.0] {
        let changed = changed(1, step);
        let solved = report(&changed, PanelSolve::Full);
        let decided = report(&changed, PanelSolve::Decide(&base));
        assert_eq!(solved.panels.len(), decided.panels.len());
        let (mut kept, mut largest) = (0, 0.0_f64);
        for (a, b) in solved.panels.iter().zip(&decided.panels) {
            if a.load_factor == b.load_factor {
                continue;
            }
            kept += 1;
            assert!(reserve(b) > DECIDED_RF, "{} {} m", b.zone, b.station_m);
            assert!(reserve(a) > 1.0, "{} {} m", a.zone, a.station_m);
            largest = largest.max(reserve(b) / reserve(a) - 1.0);
        }
        eprintln!(
            "{kept} of {} predicted, up to {largest:.3} too high",
            solved.panels.len()
        );
        assert!(3 * kept > solved.panels.len(), "{kept}");
        let explained = report(&changed, PanelSolve::Explain(&base));
        assert!(explained.linearizations.is_empty());
        for (a, b) in solved.panels.iter().zip(&explained.panels) {
            let near = b.load_factor.is_some() && reserve(b) <= DECIDED_RF;
            if near || b.zone == "box_skin" {
                assert_eq!(a.load_factor, b.load_factor, "{} {} m", a.zone, a.station_m);
            }
        }
        let again = report(&changed, PanelSolve::Redistributed(&decided));
        for (a, b) in decided.panels.iter().zip(&again.panels) {
            assert_eq!(a.load_factor, b.load_factor, "{} {} m", a.zone, a.station_m);
        }
    }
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

/// A core so thick that a skin panel falls below ten thicknesses: the panel
/// is a strip without plate buckling in the prediction as in the solution,
/// although its plate factor was recorded.
#[test]
fn a_panel_that_becomes_a_strip_is_not_predicted_as_a_plate() {
    let base = report(&legacy(), PanelSolve::Record);
    let thick = changed(2, 22.0);
    let solved = report(&thick, PanelSolve::Full);
    let predicted = report(&thick, PanelSolve::Linearized(&base));
    assert_eq!(solved.panels.len(), predicted.panels.len());
    let mut became_strips = 0;
    for (a, b) in solved.panels.iter().zip(&predicted.panels) {
        let same = |p: &&buckling::PanelResult| {
            (p.section_index, &p.segments) == (a.section_index, &a.segments)
        };
        let was_plate = base.panels.iter().find(same);
        if a.panel_factor.is_none() && was_plate.is_some_and(|p| p.panel_factor.is_some()) {
            became_strips += 1;
            assert_eq!(b.panel_factor, None, "{b:?}");
            assert_eq!((a.mode, a.margin), (b.mode, b.margin));
        }
    }
    assert!(became_strips > 0);
}

/// Only the plate modes: the panels report their plate factors, also where a
/// face mode would govern.
const PLATES_ONLY: BucklingModes = BucklingModes {
    panel: true,
    wrinkling: false,
    dimpling: false,
    crimping: false,
    column_buckling: false,
    crippling: false,
};

/// SP-8007 correlation factor of cylinders in torsion [-]: the knock-down of a
/// curved panel in shear without compression, written out here so that the test
/// does not take it from the code.
const TORSION_FACTOR: f64 = 0.67;

/// Is the panel curved, governed by plate buckling and in shear without
/// compression?
fn is_shear_governed(p: &buckling::PanelResult) -> bool {
    p.mode == Some(BucklingMode::Panel)
        && p.knock_down.is_some()
        && p.nx_min_n_per_mm.is_some_and(|n| n >= 0.0)
        && p.nxy_max_n_per_mm.is_some_and(|n| n > 0.0)
}

/// At the unchanged design the prediction is the solution itself: every panel
/// has the recorded plate factor, also the curved ones in shear, whose
/// knock-down is 0.67 and not the axial one (with the axial 0.48 of the Legacy
/// skin the curvature gain would be 0.48/0.67 - 1 = 28 % too small), and those
/// of small radius in compression and shear, with a factor between 0.67 and the
/// axial one (VARIEZE nose skin; the Legacy wing has none).
#[test]
fn a_prediction_at_the_unchanged_design_is_the_solution() {
    let varieze = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/varieze/VARIEZE_PROJECT.json");
    let varieze = project::from_json(&std::fs::read_to_string(varieze).unwrap()).unwrap();
    let is_between = |p: &&buckling::PanelResult| {
        p.nx_min_n_per_mm.is_some_and(|n| n < 0.0)
            && p.nxy_max_n_per_mm.is_some_and(|n| n > 0.0)
            && p.knock_down.is_some_and(|gamma| gamma > TORSION_FACTOR)
    };
    let (mut shear, mut between) = (0, 0);
    for project in [legacy(), varieze] {
        let base = report_of(&project, PanelSolve::Record, PLATES_ONLY);
        let hint = std::sync::atomic::AtomicUsize::new(0);
        let keep_all = |_: &[buckling::PanelResult]| false;
        let screen = PanelSolve::Screen(buckling::Screen {
            reject: &keep_all,
            hint: &hint,
            base: Some(&base),
        });
        shear += base.panels.iter().filter(|p| is_shear_governed(p)).count();
        between += base.panels.iter().filter(is_between).count();
        for solve in [PanelSolve::Linearized(&base), screen] {
            let predicted = report_of(&project, solve, PLATES_ONLY);
            assert_eq!(base.panels.len(), predicted.panels.len());
            for (a, b) in base.panels.iter().zip(&predicted.panels) {
                if is_shear_governed(a) {
                    assert_eq!(a.knock_down, Some(TORSION_FACTOR));
                }
                assert_eq!(a.knock_down, b.knock_down, "at {} m", a.station_m);
                assert_eq!(a.panel_factor, b.panel_factor, "at {} m", a.station_m);
            }
        }
    }
    assert!(shear > 1, "{shear} curved panels in shear");
    assert!(between > 1, "{between} panels between both factors");
}

/// The optimizer takes the derivative as (predicted(x + h) - solved(x)) / h
/// (`optimizer::search::sensitivities`): a prediction that does not start at
/// the solution puts its error divided by h into the gradient. Compared for the
/// curved panels in shear with the central difference of the solution.
#[test]
fn forward_derivatives_of_curved_panels_in_shear() {
    /// Forward against central difference [-]: the second derivative of the
    /// plate factor over the step and the aggregated modes.
    const TOLERANCE: f64 = 0.10;
    let base = report_of(&legacy(), PanelSolve::Record, PLATES_ONLY);
    for layer in [1, 2] {
        let (up, down) = (changed(layer, STEP), changed(layer, -STEP));
        let above = report_of(&up, PanelSolve::Full, PLATES_ONLY);
        let below = report_of(&down, PanelSolve::Full, PLATES_ONLY);
        let predicted = report_of(&up, PanelSolve::Linearized(&base), PLATES_ONLY);
        let mut errors = Vec::new();
        for (i, p) in base.panels.iter().enumerate() {
            let same = |r: &BucklingReport| {
                r.panels[i].load_case == p.load_case && is_shear_governed(&r.panels[i])
            };
            if p.zone != "box_skin" || !is_shear_governed(p) || !same(&above) || !same(&below) {
                continue;
            }
            let ln = |r: &BucklingReport| r.panels[i].panel_factor.unwrap().ln();
            let solved = (ln(&above) - ln(&below)) / (2.0 * STEP);
            let forward = (ln(&predicted) - ln(&base)) / STEP;
            eprintln!(
                "layer {layer}, {} m: {forward:.4} against {solved:.4}",
                p.station_m
            );
            errors.push(((forward - solved) / solved).abs());
        }
        assert!(errors.len() > 1, "{} panels compared", errors.len());
        let largest = errors.iter().copied().fold(0.0, f64::max);
        assert!(largest <= TOLERANCE, "layer {layer}: {errors:?}");
    }
}
