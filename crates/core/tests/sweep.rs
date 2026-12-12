//! Sweep in the spanwise lift distribution (docs/PROJECT.md "Sweep in the
//! lift distribution"): published swept wings, convergence of the strip
//! count, and the corrections of the decks.

use mulabit_core::aero::cards::{run_bytes, RunOptions};
use mulabit_core::aero::nonplanar::{Lattice, Strip, Symmetry};
use mulabit_core::output::json::{self as out, LoadCaseKind};
use mulabit_core::project::sweep::{self, SweepModel, SURFACE_STRIPS};
use mulabit_core::project::{self, build, loads::DeckPointLoad, Built};
use serde_json::{json, Value};

/// Trapezoidal wing of half span 1: aspect ratio, root/tip chord, sweep of
/// the quarter-chord line [deg].
#[derive(Clone, Copy)]
struct Wing(f64, f64, f64);

impl Wing {
    fn chord(&self, y: f64) -> f64 {
        let root = 4.0 / self.0 / (1.0 + 1.0 / self.1);
        root * (1.0 - y * (1.0 - 1.0 / self.1))
    }

    /// Quarter-chord x.
    fn quarter(&self, y: f64) -> f64 {
        y * self.2.to_radians().tan()
    }

    fn model(&self) -> SweepModel {
        SweepModel::new(1.0, 1.0, |y| {
            (self.chord(y), self.quarter(y) - 0.25 * self.chord(y))
        })
        .unwrap()
    }

    /// Lift slope, spanwise lift centre, and c_l c / (C_L c_av) at `etas`,
    /// from a lattice of `count` strips spaced like those of the model.
    fn solve(&self, count: usize, etas: &[f64]) -> (f64, f64, Vec<f64>) {
        let edge = |k: usize| (0.5 * std::f64::consts::PI * k as f64 / count as f64).sin();
        let strips: Vec<Strip> = (0..count)
            .map(|k| Strip {
                a: [self.quarter(edge(k)), edge(k), 0.0],
                b: [self.quarter(edge(k + 1)), edge(k + 1), 0.0],
                chord_m: self.chord(0.5 * (edge(k) + edge(k + 1))),
                normal: [0.0, 0.0, 1.0],
                lift_slope_per_rad: 2.0 * std::f64::consts::PI,
            })
            .collect();
        let lattice = Lattice::new(strips).unwrap();
        let loads = lattice.loads(&vec![1.0; count], Symmetry::Symmetric);
        let total: f64 = loads.iter().sum();
        let points: Vec<(f64, f64)> = lattice
            .strips
            .iter()
            .zip(&loads)
            .map(|(s, f)| (s.center()[1], f / s.width_m() / total))
            .collect();
        let center = points
            .iter()
            .zip(&loads)
            .map(|((y, _), f)| y * f)
            .sum::<f64>()
            / total;
        let at = |eta: f64| project::derive::interpolate(&points, eta).unwrap_or(points[0].1);
        (
            total / (2.0 / self.0),
            center,
            etas.iter().map(|&e| at(e)).collect(),
        )
    }
}

/// J. Weissinger, NACA TM 1120 (1947), tables V and VI (L-method): lift
/// slope [1/rad] and lift centre of a half [half spans] of wings of aspect
/// ratio 5, rectangular and with root/tip chord 2. The slope agrees within
/// 1 % up to 15 deg on the trapezoid and 2.1 % on the rectangle; at 30 deg
/// 2.6 and 4.1 %, at 45 deg 4.8 and 6.6 % higher: the 7 stations of the
/// reference round off the kink of the line at the centre (a lattice of 8
/// rows confirms ours within 1 %). The outboard shift of the lift centre,
/// which is what the decks get, against the graphical integration of
/// table VI within 0.005.
#[test]
fn weissinger_tm_1120() {
    let cases = [
        (Wing(5.0, 1.0, 0.0), 3.92, 0.01),
        (Wing(5.0, 1.0, 15.0), 3.79, 0.025),
        (Wing(5.0, 1.0, 30.0), 3.49, 0.045),
        (Wing(5.0, 1.0, 45.0), 2.99, 0.07),
        (Wing(5.0, 2.0, 0.0), 4.06, 0.01),
        (Wing(5.0, 2.0, 15.0), 3.98, 0.015),
        (Wing(5.0, 2.0, 30.0), 3.72, 0.03),
        (Wing(5.0, 2.0, 45.0), 3.22, 0.05),
    ];
    for (wing, slope, tolerance) in cases {
        let (found, _, _) = wing.solve(SURFACE_STRIPS, &[]);
        assert!(
            (found / slope - 1.0).abs() < tolerance,
            "{found} {slope} at {} deg",
            wing.2
        );
    }
    for (wing, center) in [(Wing(5.0, 1.0, 0.0), 0.438), (Wing(5.0, 2.0, 0.0), 0.423)] {
        assert!((wing.solve(SURFACE_STRIPS, &[]).1 - center).abs() < 0.004);
    }
    for (wing, shift) in [
        (Wing(5.0, 1.0, 45.0), 0.034),
        (Wing(5.0, 2.0, 30.0), 0.017),
        (Wing(5.0, 2.0, 45.0), 0.027),
    ] {
        let found = wing
            .model()
            .center_shift_m(1.0, |_| 0.0, Symmetry::Symmetric);
        assert!((found - shift).abs() < 0.005, "{found} {shift}");
    }
}

/// J. DeYoung, C. W. Harper, NACA Report 921 (1948), figure 3(a) to (d):
/// loading c_l c / (C_L c_av) of the wing A = 8, taper 0.5, sweep 30 deg at
/// the stations 0, 0.383, 0.707 and 0.924, read off the charts (about
/// +-0.01; their quadrature gives 1.006 instead of 1). Also 7 stations.
#[test]
fn deyoung_harper_report_921() {
    let etas = [0.0, 0.383, 0.707, 0.924];
    let (_, _, swept) = Wing(8.0, 2.0, 30.0).solve(SURFACE_STRIPS, &etas);
    for (found, chart) in swept.iter().zip([1.12, 1.155, 0.98, 0.63]) {
        assert!((found - chart).abs() < 0.04, "{swept:?}");
    }
    let (_, _, straight) = Wing(8.0, 2.0, 0.0).solve(SURFACE_STRIPS, &etas);
    // unloaded at the root, loaded outboard
    assert!(swept[0] < straight[0] - 0.1 && swept[3] > straight[3] + 0.06);
}

/// Strip count: the change of the lift centre by sweep with
/// [`SURFACE_STRIPS`] against 240 strips within 0.02 % of the half span,
/// the lift centre itself within 0.15 %.
#[test]
fn strip_count_is_converged() {
    for wing in [
        Wing(5.0, 1.0, 45.0),
        Wing(5.0, 2.0, 30.0),
        Wing(8.0, 2.0, 30.0),
    ] {
        let center =
            |sweep_deg: f64, count: usize| Wing(wing.0, wing.1, sweep_deg).solve(count, &[]).1;
        let shift = |count: usize| center(wing.2, count) - center(0.0, count);
        assert!((shift(SURFACE_STRIPS) - shift(240)).abs() < 2e-4);
        assert!((shift(15) - shift(240)).abs() < 2e-3);
        assert!((center(wing.2, SURFACE_STRIPS) - center(wing.2, 240)).abs() < 1.5e-3);
    }
}

#[test]
fn corrections_have_no_resultant_and_vanish_without_sweep() {
    let twist = |y: f64| -0.05 * y;
    let aileron = |y: f64| if y > 0.6 { 0.1 } else { 0.0 };
    let zero = |loads: Vec<f64>| loads.iter().all(|f| f.abs() < 1e-12);
    // same chords, taper on the straight quarter-chord line: both lattices
    // are the same
    let straight = Wing(6.0, 2.0, 0.0).model();
    assert!(zero(straight.difference(0.4, twist, Symmetry::Symmetric)));
    assert!(zero(straight.difference(
        0.4,
        twist,
        Symmetry::Antisymmetric
    )));
    assert!(zero(straight.rolling_difference(aileron)));
    assert!((straight.slope_ratio(Symmetry::Symmetric) - 1.0).abs() < 1e-12);
    assert!(straight.zero_lift_moment_m3(twist, |_| 0.0).abs() < 1e-12);

    let aft = Wing(6.0, 2.0, 25.0);
    let model = aft.model();
    let moment =
        |loads: &[f64]| -> f64 { loads.iter().zip(model.stations()).map(|(f, y)| f * y).sum() };
    let difference = model.difference(0.4, twist, Symmetry::Symmetric);
    assert!(difference.iter().sum::<f64>().abs() < 1e-12);
    assert!(moment(&difference) > 0.0);
    let rolling = model.rolling_difference(aileron);
    assert!(moment(&rolling).abs() < 1e-12);
    assert!(rolling.iter().any(|f| f.abs() > 1e-6));
    // aft sweep moves the lift out and the aerodynamic centre aft, forward
    // sweep moves the lift in
    let shift = |w: &Wing| w.model().center_shift_m(1.0, |_| 0.0, Symmetry::Symmetric);
    assert!(shift(&aft) > 0.005 && shift(&Wing(6.0, 2.0, -25.0)) < -0.005);
    assert!(model.aerodynamic_center_shift_m(|y| aft.quarter(y)) > 0.0);
    // washout of a wing swept aft: nose up
    assert!(model.zero_lift_moment_m3(twist, |y| aft.quarter(y)) > 0.0);
}

fn example(name: &str, change: impl Fn(&mut Value)) -> Built {
    let path = format!("{}/../../examples/{name}", env!("CARGO_MANIFEST_DIR"));
    let mut value = serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
    change(&mut value);
    project::build(
        &project::from_json(&value.to_string()).unwrap(),
        "SWEEP.json",
    )
    .unwrap()
}

/// Sum, moment about the x axis at the root and torsion about the root
/// shear centre of point loads.
fn resultant(loads: &[DeckPointLoad]) -> (f64, f64) {
    (
        loads.iter().map(|l| l.force_n).sum(),
        loads
            .iter()
            .map(|l| l.force_n * l.y_m + l.bending_moment_n_m)
            .sum(),
    )
}

fn is_sweep(load: &DeckPointLoad) -> bool {
    load.source.contains("by sweep")
}

/// The loads of the sweep in a case: from their first comment on up to the
/// next one.
fn sweep_loads(loads: &[DeckPointLoad]) -> Vec<DeckPointLoad> {
    let Some(start) = loads.iter().position(is_sweep) else {
        return Vec::new();
    };
    let length = loads[start + 1..]
        .iter()
        .position(|l| !l.source.is_empty())
        .map_or(loads.len() - start, |n| n + 1);
    loads[start..start + length].to_vec()
}

/// Root (shear, bending) of the LAST cases of the wing deck.
fn wing_roots(b: &Built) -> Vec<(String, f64, f64)> {
    let document = build::wing_document(&b.project, &b.derived, &b.loads, "test").unwrap();
    let data = mulabit_core::input::json::to_dat(&document).unwrap();
    let options = RunOptions {
        params: project::params(&b.project),
        ..Default::default()
    };
    let context = out::RunContext {
        file: "test.dat",
        data: &data,
        params: &options.params,
    };
    out::build(&run_bytes(data.clone(), &options), &context)
        .load_cases
        .into_iter()
        .filter(|c| matches!(c.kind, LoadCaseKind::Last))
        .map(|c| {
            let root = &c.stations[0];
            let title = c.title.clone();
            (title, root.shear_force_n, root.bending_moment_n_m)
        })
        .collect()
}

/// The wing cases with the correction for n W on the wing: without the lift
/// of the horizontal surface (tested in `canard_wing.rs`).
fn sweep_only(b: &Built) -> Vec<project::loads::ResolvedWingCase> {
    let mut cases = b.loads.wing.clone();
    for case in &mut cases {
        case.point_loads.clear();
        case.horizontal_lift_n = 0.0;
    }
    sweep::WingSweep::new(&b.project, &b.derived)
        .unwrap()
        .apply(&mut cases);
    cases
}

/// The correction in the decks of the swept VariEze wing: no resultant,
/// more root bending, shear unchanged; the straight canard gets none.
#[test]
fn wing_deck_gets_the_difference() {
    let b = example("varieze/VARIEZE_PROJECT.json", |p| {
        p["components"]["wing"]["sweep_deg"] = json!(20.0);
    });
    for case in sweep_only(&b).iter().filter(|c| {
        c.landing_lift_fraction.is_none() && c.load_factor > 2.0 && c.distributions.len() < 2
    }) {
        let (force, moment) = resultant(&sweep_loads(&case.point_loads));
        assert!(force.abs() < 0.2, "{}: {force}", case.title);
        assert!(moment > 0.0, "{}", case.title);
    }
    for case in &b.loads.horizontal_tail {
        assert!(sweep_loads(&case.point_loads)
            .iter()
            .all(|l| l.force_n.abs() < 1.0));
    }
    assert!(sweep_loads(&sweep_only(&b)[0].point_loads).len() > 3);
    // the angle of the old MLTH field changes nothing
    let without = example("varieze/VARIEZE_PROJECT.json", |p| {
        p["components"]["wing"]
            .as_object_mut()
            .unwrap()
            .remove("sweep_deg");
    });
    assert_eq!(wing_roots(&b), wing_roots(&without));
    assert!(b
        .diagnostics
        .iter()
        .any(|d| d.check == "sweep_angle_unused"));
    // straight quarter-chord line: nothing is added
    let straight = example("varieze/VARIEZE_PROJECT.json", |p| {
        let planform = &mut p["components"]["wing"]["planform"];
        let chords: Vec<(f64, f64)> = planform["chord"]
            .as_array()
            .unwrap()
            .iter()
            .map(|c| (c["y_m"].as_f64().unwrap(), c["chord_m"].as_f64().unwrap()))
            .collect();
        planform["leading_edge"] = chords
            .iter()
            .map(|(y, c)| json!({"y_m": y, "x_m": 0.25 * (chords[0].1 - c)}))
            .collect();
    });
    assert!(sweep_only(&straight)
        .iter()
        .all(|c| !c.point_loads.iter().any(is_sweep)));
    let effect = sweep::WingSweep::new(&straight.project, &straight.derived)
        .unwrap()
        .effect();
    assert!((effect.lift_slope_ratio - 1.0).abs() < 1e-9);
    assert!(effect.aerodynamic_center_shift_m.abs() < 1e-9);
}
