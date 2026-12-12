//! Fins on the wing tips (docs/PROJECT.md "Fins on the wing tips"): the
//! VariEze example with its winglet items replaced by the component (fin
//! structure of the Legacy example; test data, not a design).

use mulabit_core::aero::cards::{run_bytes, RunOptions};
use mulabit_core::output::json::{self as out, LoadCaseKind};
use mulabit_core::project::build::{self, ComponentKind};
use mulabit_core::project::modes::{self, ModesOptions, StickComponent};
use mulabit_core::project::tip_fins::{FlightState, LateralInput, TipFinModel};
use mulabit_core::project::{self, loads::ResolvedLoads, summary, Built, Project};
use serde_json::{json, Value};

fn example(name: &str) -> Value {
    let path = format!("{}/tests/base_projects/{name}", env!("CARGO_MANIFEST_DIR"));
    serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap()
}

fn with_fins(change: impl Fn(&mut Value)) -> Result<Project, String> {
    let mut p = example("varieze/VARIEZE_PROJECT.json");
    if p["components"]["vertical_tail"].is_null() {
        p["mass_breakdown"]["items"]
            .as_array_mut()
            .unwrap()
            .retain(|i| i["name"] != "winglet");
    }
    let mut fin = example("legacy/LEGACY_PROJECT.json")["components"]["vertical_tail"].clone();
    fin.as_object_mut().unwrap().remove("placement");
    fin["attachment"] = json!({"wing_tips": {"leading_edge_offset_m": 0.0, "cant_deg": 12.0}});
    fin["root_chord_m"] = json!(0.49);
    fin["tip_chord_m"] = json!(0.3);
    p["components"]["vertical_tail"] = fin;
    change(&mut p);
    project::from_json(&p.to_string()).map_err(|e| format!("{e:?}"))
}

fn built(change: impl Fn(&mut Value)) -> Built {
    project::build(&with_fins(change).unwrap(), "TIP.json").unwrap()
}

fn options(project: &Project) -> RunOptions {
    RunOptions {
        params: project::params(project),
        ..Default::default()
    }
}

/// The LAST cases of a wing deck computed from `loads`.
fn wing_cases(b: &Built, loads: &ResolvedLoads) -> Vec<out::LoadCaseOut> {
    let document = build::wing_document(&b.project, &b.derived, loads, "test").unwrap();
    let data = mulabit_core::input::json::to_dat(&document).unwrap();
    let options = options(&b.project);
    let results = run_bytes(data.clone(), &options);
    let context = out::RunContext {
        file: "test.dat",
        data: &data,
        params: &options.params,
    };
    out::build(&results, &context)
        .load_cases
        .into_iter()
        .filter(|c| matches!(c.kind, LoadCaseKind::Last))
        .collect()
}

#[test]
fn wing_loads_are_in_equilibrium() {
    let b = built(|_| {});
    let mut plain = b.loads.clone();
    for case in plain.wing.iter_mut() {
        case.point_loads.clear();
    }
    let (with, without) = (wing_cases(&b, &b.loads), wing_cases(&b, &plain));
    assert_eq!(with.len(), b.loads.wing.len());
    assert_eq!(with.len(), without.len());
    // (the deck orders the cases by mass case)
    let mut ordered: Vec<_> = b.loads.wing.iter().collect();
    ordered.sort_by_key(|c| (c.mass_case, c.landing_lift_fraction.is_some()));
    for ((case, a), c) in ordered.into_iter().zip(&with).zip(&without) {
        // root shear and bending: the deck without fins plus the point loads
        let force: f64 = case.point_loads.iter().map(|p| p.force_n).sum();
        let moment: f64 = case
            .point_loads
            .iter()
            .map(|p| p.force_n * p.y_m + p.bending_moment_n_m)
            .sum();
        let (a, c) = (&a.stations[0], &c.stations[0]);
        assert!((a.shear_force_n - c.shear_force_n - force).abs() < 1.0);
        assert!(
            (a.bending_moment_n_m - c.bending_moment_n_m - moment).abs() < 2.0,
            "{}: {} {} {moment}",
            case.title,
            a.bending_moment_n_m,
            c.bending_moment_n_m
        );
    }
    // a flight case without yaw: the lift change has no resultant, the fin
    // is loaded inboard and bends the wing up with N h less the weight arm
    let model = TipFinModel::new(&b.project, &b.derived).unwrap();
    let case = &b.loads.wing[0];
    let mass_kg = b.project.mass_cases[case.mass_case].mass_kg;
    let state = FlightState {
        horizontal_lift_n: 0.0,
        q_pa: 0.5 * 1.225 * (case.speed_kmh / 3.6).powi(2),
        half_lift_n: 0.5 * case.load_factor * mass_kg * 9.80665,
        load_factor: case.load_factor,
        mass_kg,
        fin_mass: None,
    };
    let loads = model.loads(&state, &case.distributions, None);
    assert!(loads.fin_n > 0.0);
    let lift_change: f64 = loads.wing[1..].iter().map(|p| p.force_n).sum();
    assert!(lift_change.abs() < 0.11, "{lift_change}");
    assert!(loads.wing[1..].iter().any(|p| p.force_n.abs() > 10.0));
    let root = &loads.wing[0];
    assert!((root.bending_moment_n_m - loads.fin_n * loads.center_height_m).abs() < 0.1);
    let vertical = loads.fin_n * 12f64.to_radians().sin();
    assert!((root.force_n - vertical).abs() < 0.1); // no dihedral
}

/// Without fins and without sweep the lattice is the lifting line of the
/// deck: c cl within 5 % of the mean (found 4.8 %) at every station inboard of 97 % of
/// the span. The sweep, which the deck does not see, is the difference of two
/// lattices (tests/sweep.rs).
#[test]
fn plane_wing_agrees_with_the_deck() {
    let b = built(|p| {
        // straight quarter-chord line
        let planform = &mut p["components"]["wing"]["planform"];
        let chord = |k: usize| planform["chord"][k]["chord_m"].as_f64().unwrap();
        let offset = 0.25 * (chord(0) - chord(1));
        planform["leading_edge"][1]["x_m"] = json!(offset);
    });
    let model = TipFinModel::new(&b.project, &b.derived).unwrap();
    let case = &b.loads.wing[0];
    let mass_kg = b.project.mass_cases[case.mass_case].mass_kg;
    let q_pa = 0.5 * 1.225 * (case.speed_kmh / 3.6).powi(2);
    let state = FlightState {
        horizontal_lift_n: 0.0,
        q_pa,
        half_lift_n: 0.5 * case.load_factor * mass_kg * 9.80665,
        load_factor: case.load_factor,
        mass_kg,
        fin_mass: None,
    };
    let lattice = model.wing_alone_lift(&state, &case.distributions);
    let half_span = b.derived.wing.half_span_m;
    let mean = state.half_lift_n / half_span;
    let deck = &wing_cases(&b, &b.loads)[0];
    let mut largest = 0f64;
    for s in deck.stations.iter().filter(|s| s.y_m < 0.97 * half_span) {
        let found = project::derive::interpolate(&lattice, s.y_m).unwrap();
        let line = q_pa * s.chord_m * s.local_lift_coefficient;
        largest = largest.max(((found - line) / mean).abs());
    }
    assert!(largest < 0.05, "{largest}");
}

#[test]
fn lateral_cases_load_both_fins() {
    let b = built(|_| {});
    let model = TipFinModel::new(&b.project, &b.derived).unwrap();
    let state = FlightState {
        horizontal_lift_n: 0.0,
        q_pa: 3000.0,
        half_lift_n: 2300.0,
        load_factor: 1.0,
        mass_kg: 470.0,
        fin_mass: None,
    };
    let load = |sideslip_rad: f64, rudder_rad: f64, other_rudder: f64| {
        model.loads(
            &state,
            &[],
            Some(&LateralInput {
                sideslip_rad,
                rudder_rad,
                other_rudder,
            }),
        )
    };
    let level = model.loads(&state, &[], None);
    let (plus, minus) = (load(0.1, 0.0, 0.0), load(-0.1, 0.0, 0.0));
    // linear: + and - about the 1 g load; the side force is that of both fins
    assert!((plus.fin_n + minus.fin_n - 2.0 * level.fin_n).abs() < 1e-6);
    let cant = 12f64.to_radians().cos();
    assert!((plus.side_force_n - 2.0 * (plus.fin_n - level.fin_n) * cant).abs() < 1e-6);
    // rudders together: twice the side force of both halves; one rudder
    // only: less than that, on the deflected fin nearly the same load
    let (both, one) = (load(0.0, 0.1, 1.0), load(0.0, 0.1, 0.0));
    assert!((both.side_force_n - 2.0 * (both.fin_n - level.fin_n) * cant).abs() < 1e-6);
    assert!((one.side_force_n / both.side_force_n - 0.5).abs() < 0.05);
    assert!((one.fin_n / both.fin_n - 1.0).abs() < 0.1);
    // the cases: the wing gets the yawing conditions at 1 g, the fin both
    // directions, the rear fuselage nothing: the side force enters at the
    // spar frames
    for paragraph in ["23.441(a)(1)", "23.441(a)(2)", "23.441(a)(3)", "23.443(c)"] {
        assert!(
            b.loads
                .vertical_tail
                .iter()
                .any(|c| c.paragraph == paragraph),
            "{paragraph}"
        );
    }
    assert!(b
        .loads
        .wing
        .iter()
        .any(|c| c.title.contains("441 Schieben")));
    assert!(!b.loads.fuselage.is_empty());
    let lateral: Vec<_> = b
        .loads
        .fuselage
        .iter()
        .filter(|c| c.horizontal_force_n != 0.0)
        .map(|c| c.title.as_str())
        .collect();
    assert!(
        lateral
            .iter()
            .all(|t| !t.contains("441") && !t.contains("443")),
        "{lateral:?}"
    );
}

/// Ailerons with the balancing roll: the fins take part in the rolling
/// moment, so the change of the half wing and the root load of the fin
/// together have none; the fin load has the sign of the wing load inboard
/// of it.
#[test]
fn ailerons_load_the_fins_without_rolling_moment() {
    let b = built(|_| {});
    let model = TipFinModel::new(&b.project, &b.derived).unwrap();
    let aileron = b
        .project
        .load_cases
        .regulation
        .as_ref()
        .unwrap()
        .wing
        .aileron_va_distribution
        .clone()
        .unwrap();
    let state = FlightState {
        horizontal_lift_n: 0.0,
        q_pa: 3000.0,
        half_lift_n: 4000.0,
        load_factor: 2.0,
        mass_kg: 470.0,
        fin_mass: None,
    };
    let (with, without) = (
        model.loads(&state, &[aileron], None),
        model.loads(&state, &[], None),
    );
    assert!((with.fin_n - without.fin_n).abs() > 10.0);
    assert!(with.side_force_n.abs() > 10.0);
    let moment = |l: &project::tip_fins::TipFinLoads| -> f64 {
        l.wing
            .iter()
            .map(|p| p.force_n * p.y_m + p.bending_moment_n_m)
            .sum()
    };
    assert!((moment(&with) - moment(&without)).abs() < 2.0);
}

#[test]
fn masses_and_stick_model_have_two_fins() {
    let b = built(|_| {});
    let fin_kg = project::masses::fin_mass_kg(&b.project, &b.derived, 0);
    assert!((fin_kg - 2.0 * 5.0).abs() < 1e-9);
    let runs = summary::run_decks(&b, &options(&b.project));
    assert!(runs
        .iter()
        .any(|r| r.deck.kind == ComponentKind::VerticalTail));
    let stick = modes::build_model(&b, &runs, &ModesOptions::default()).unwrap();
    let y: Vec<f64> = (0..stick.components.len())
        .filter(|&n| stick.components[n] == StickComponent::VerticalTail)
        .map(|n| stick.model.nodes[n].position_m[1])
        .collect();
    let b2 = b.derived.wing.half_span_m;
    assert!(y.iter().all(|y| y.abs() > b2 - 0.05));
    assert_eq!(
        y.iter().filter(|y| **y > 0.0).count(),
        y.iter().filter(|y| **y < 0.0).count()
    );
    let (mass, _) = stick.model.mass_properties().unwrap();
    assert!(
        (mass - b.project.mass_cases[0].mass_kg).abs() < 0.5,
        "{mass}"
    );
}

#[test]
fn contradictions_are_errors() {
    let error = |change: &dyn Fn(&mut Value), expected: &str| {
        let e = with_fins(change).expect_err(expected);
        assert!(e.contains(expected), "{e}");
    };
    let fin =
        |p: &mut Value, key: &str, value: Value| p["components"]["vertical_tail"][key] = value;
    error(
        &|p| {
            fin(
                p,
                "placement",
                json!({"root_leading_edge_x_m": 1.0, "root_leading_edge_z_m": 0.0}),
            )
        },
        "remove placement",
    );
    error(
        &|p| fin(p, "attachment", json!("fuselage")),
        "needs its root leading edge",
    );
    error(&|p| fin(p, "mass_kg", Value::Null), "mass of one fin");
    error(
        &|p| {
            p["components"]["vertical_tail"]["attachment"]["wing_tips"]["rudder_motion"] =
                json!("outward_only")
        },
        "outward_only",
    );
    error(
        &|p| p["components"]["wing"]["planform"]["tip_ellipse_length_m"] = json!(0.2),
        "finite chord",
    );
    error(
        &|p| p["load_cases"]["regulation"]["fin_aspect_ratio_factor"] = json!(1.5),
        "fin on the fuselage",
    );
    error(
        &|p| p["mass_breakdown"]["items"][0]["attached_to"] = json!("vertical_tail"),
        "cannot be attached",
    );
}
