//! Engine loads (docs/PROJECT.md "Engine loads"): 23.361, 23.363, 23.367
//! and 23.371 for engines on the fuselage and on the wing.

use mulabit_core::consts::G0;
use mulabit_core::project::regulation::engine::{
    failure_peak, side_load_factor, Engine, PILOT_REACTION_TIME_S,
};
use mulabit_core::project::{self, Built, Project};
use std::path::PathBuf;

fn example(path: &str) -> Project {
    let file = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples")
        .join(path);
    project::from_json(&std::fs::read_to_string(file).unwrap()).unwrap()
}

fn built(project: &Project) -> Built {
    project::build(project, "t").unwrap()
}

/// 23.363(a): 1.33 or one third of n+, the larger value.
#[test]
fn side_load_factor_takes_the_larger_value() {
    assert_eq!(side_load_factor(3.8), 1.33);
    assert!((side_load_factor(4.4) - 4.4 / 3.0).abs() < 1e-12);
    assert!((side_load_factor(6.0) - 2.0).abs() < 1e-12);
}

/// Torque P/omega and angular momentum I omega.
#[test]
fn torque_and_angular_momentum() {
    let engine = Engine {
        power_kw: 894.84,
        rpm: 1700.0,
        takeoff_power_kw: 894.84,
        takeoff_rpm: 1700.0,
        torque_factor: 1.25,
        polar_inertia_kg_m2: Some(29.4),
        ..Default::default()
    };
    // 3707 ft lb at 1200 shp and 1700 1/min (type certificate)
    assert!((engine.continuous_torque_n_m() / 1.25 / 1.355_818 - 3707.0).abs() < 2.0);
    assert!((engine.angular_momentum().unwrap() - 29.4 * 178.0236).abs() < 0.01);
    assert_eq!(engine.thrust_n(1.225, 300.0), 0.0);
}

/// Yawing motion after an engine failure. Almost without damping and
/// without a rudder the fin load overshoots to twice the steady value N/l;
/// with damping it is smaller. The rudder adds to it.
#[test]
fn engine_failure_overshoot() {
    let (moment, slope, arm, inertia) = (20_000.0, 60_000.0, 4.0, 60_000.0);
    let steady = moment / arm;
    let undamped = failure_peak(moment, slope, arm, 1e9, inertia, 0.0).unwrap();
    assert!((undamped.side_force_n / steady - 2.0).abs() < 0.01);
    assert_eq!(undamped.rudder_rad, 0.0);
    let damped = failure_peak(moment, slope, arm, 60.0, inertia, 0.0).unwrap();
    assert!(damped.side_force_n < undamped.side_force_n && damped.side_force_n > steady);
    let rudder = failure_peak(moment, slope, arm, 60.0, inertia, 1.0).unwrap();
    assert!(rudder.side_force_n > damped.side_force_n);
    // the trim angle, not the full deflection
    assert!((rudder.rudder_rad - steady / slope).abs() < 1e-12);
    // the first peak of the undamped motion comes after the pilot's
    // reaction time here, so the limit of the test is meaningful
    let half_period = std::f64::consts::PI * (inertia / (slope * arm)).sqrt();
    assert!(half_period < PILOT_REACTION_TIME_S);
    // degenerate input
    assert!(failure_peak(moment, 0.0, arm, 60.0, inertia, 0.0).is_none());
}

/// Engines on the wing: torque, side load, thrust and gyroscopic moment as
/// point loads at the engine, checked by hand.
#[test]
fn wing_engine_of_the_starship() {
    let project = example("starship/STARSHIP_PROJECT.json");
    let b = built(&project);
    let case = |title: &str| {
        let c = b
            .loads
            .wing
            .iter()
            .find(|c| c.title == title)
            .unwrap_or_else(|| panic!("{title}"));
        let p = c
            .point_loads
            .iter()
            .find(|p| p.source.contains("engine moments"))
            .unwrap();
        assert_eq!(p.y_m, 1.548);
        assert_eq!(p.force_n, 0.0);
        (c.load_factor, p.torsion_moment_n_m, p.bending_moment_n_m)
    };
    let height = 0.15 + 0.4 - 1.548 * 1f64.to_radians().tan();
    let toe = 1f64.to_radians();
    let torque = 894_840.0 / (1700.0 * std::f64::consts::TAU / 60.0);
    // ideal actuator disc at VA = 335.2 km/h: T (V + v_i) = P
    let thrust = 8966.32;
    let (n, my, mx) = case("361 n=+3.1 Motormoment");
    assert_eq!(n, 3.07);
    assert!((my + thrust * toe.cos() * height).abs() < 1.0, "{my}");
    assert!(
        (mx - (1.25 * torque - thrust * toe.sin() * height)).abs() < 1.0,
        "{mx}"
    );
    let (n, _, mx) = case("361 Prop.-Regelung 1 g");
    assert_eq!(n, 1.0);
    assert!((mx - (1.6 * 1.25 * torque - thrust * toe.sin() * height)).abs() < 1.0);
    let (_, my, mx) = case("363 Seitenlast 1.33 g");
    assert_eq!(my, 0.0);
    assert!((mx - 1.33 * (305.0 + 80.0) * G0 * height).abs() < 1.0);
    let gyroscopic = 2.5 * 29.4 * 1700.0 * std::f64::consts::TAU / 60.0;
    let (n, up, _) = case("371 Kreisel+ n=+2.5");
    let (_, down, _) = case("371 Kreisel- n=+2.5");
    assert_eq!(n, 2.5);
    assert!((up - down - 2.0 * gyroscopic).abs() < 0.1);
    // engine failure: both directions on the fin deck, one wing case
    let fin: Vec<_> = b
        .loads
        .vertical_tail
        .iter()
        .filter(|c| c.paragraph == "23.367(a)(1)")
        .collect();
    assert_eq!(fin.len(), 2);
    assert!(b.loads.wing.iter().any(|c| c.title.contains("367")));
    // no engine on the fuselage
    assert!(b.loads.fuselage.iter().all(|c| !c.title.contains("361")));
}

/// A pusher engine inside the rear fuselage: the side load counts engine
/// and propeller, the moments are couples without a resulting force.
#[test]
fn pusher_engine_inside_the_fuselage() {
    let project = example("varieze/VARIEZE_PROJECT.json");
    let b = built(&project);
    let case = |title: &str| {
        b.loads
            .fuselage
            .iter()
            .find(|c| c.title.starts_with(title) && !c.title.ends_with(']'))
            .unwrap_or_else(|| panic!("{title}"))
    };
    let side = case("363");
    let total: f64 = side.horizontal_force_n
        + side
            .point_loads
            .iter()
            .map(|p| p.horizontal_force_n)
            .sum::<f64>();
    assert!((total - 4.4 / 3.0 * 98.0 * G0).abs() < 1.0, "{total}");
    let gyro = case("371 Kreisel+");
    let couple: Vec<_> = gyro
        .point_loads
        .iter()
        .filter(|p| p.horizontal_force_n != 0.0)
        .collect();
    assert_eq!(couple.len(), 2);
    assert_eq!(
        couple[0].horizontal_force_n + couple[1].horizontal_force_n,
        0.0
    );
    let yawing = (couple[1].x_m - couple[0].x_m) * couple[1].horizontal_force_n;
    let momentum = 0.68 * 2750.0 * std::f64::consts::TAU / 60.0;
    assert!((yawing - momentum).abs() < 0.1, "{yawing} {momentum}");
}

/// Without the mass item of the propeller there are no gyroscopic loads,
/// and the check says so.
#[test]
fn missing_input_is_reported() {
    let mut project = example("legacy/LEGACY_PROJECT.json");
    let engine = project
        .load_cases
        .regulation
        .as_mut()
        .unwrap()
        .engine
        .as_mut()
        .unwrap();
    engine.propeller.as_mut().unwrap().mass = None;
    let b = built(&project);
    assert!(b.loads.fuselage.iter().all(|c| !c.title.contains("371")));
    let checks = project::checks::check(&project, &b.derived, Some(&b.loads));
    assert!(checks
        .iter()
        .any(|c| c.check == "engine_loads" && c.message.contains("23.371")));
    let engine = project
        .load_cases
        .regulation
        .as_mut()
        .unwrap()
        .engine
        .as_mut()
        .unwrap();
    engine.propeller.as_mut().unwrap().mass = Some("nothing".into());
    engine.axis_toe_deg = Some(1.0);
    let errors = project::build(&project, "t").unwrap_err();
    let text = format!("{errors:?}");
    assert!(
        text.contains("propeller.mass") && text.contains("axis_toe_deg"),
        "{text}"
    );
}
