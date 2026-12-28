//! Loads of the tails and speeds of the regulation generator, each against
//! a value written out by hand.

use mulabit_core::consts::{DEG_TO_RAD, G0};
use mulabit_core::project::control::slipstream::Propeller;
use mulabit_core::project::fuselage_mass::{line_mass, Loading};
use mulabit_core::project::regulation::cs23::*;
use mulabit_core::project::regulation::cs23_controls::flap_effectiveness;
use mulabit_core::project::regulation::engine::{failure_load, Engine, EngineFailure};
use mulabit_core::project::{self, AirplaneCategory, Built, HorizontalSurfaceRole, Project};
use std::path::PathBuf;

/// Agreement with hand values written with 5 digits [-].
const HAND_RELATIVE: f64 = 1e-4;

#[track_caller]
fn near(value: f64, hand: f64) {
    assert!(
        (value - hand).abs() <= HAND_RELATIVE * hand.abs(),
        "{value} vs {hand}"
    );
}

fn base_project(path: &str) -> Project {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/base_projects")
        .join(path);
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

/// Airplane in round numbers with an aft tail: 1000 kg, 10 m^2, centre of
/// gravity at the aerodynamic centre and no zero-lift moment, so the
/// balancing load of the tail is zero at every speed.
fn aircraft() -> Aircraft {
    Aircraft {
        category: AirplaneCategory::Utility,
        rho0: 1.225,
        wing_area_m2: 10.0,
        wing_span_m: 10.0,
        wing_mac_m: 1.0,
        pitch_surface_role: HorizontalSurfaceRole::Tail,
        tail_x_m: 6.0,
        tail_area_m2: 2.0,
        tail_half_span_m: 1.5,
        tail_mass_kg: 10.0,
        delta_alpha_h_deg: -1.0,
        elevator_full_effective_deg: 10.0,
        fin: None,
        fuselage_length_m: 7.0,
        pitch_gyration_ratio: 0.38,
        yaw_gyration_ratio: 0.39,
        n_positive: 4.4,
        n_negative: -1.76,
        n_flaps: None,
        vc_kmh: 360.0,
        vd_kmh: 500.0,
        vf_kmh: None,
        masses: vec![MassPoint {
            name: "A".into(),
            mass_kg: 1000.0,
            va_kmh: 260.0,
        }],
        cgs: vec![CgPoint {
            label: "vorn".into(),
            x_m: 2.0,
            x_by_mass_m: Vec::new(),
        }],
        aero: AeroCoefficients {
            wing_lift_slope_per_rad: 5.0,
            tail_lift_slope_per_rad: 4.0,
            wash_factor: 0.6,
            wing_body_aerodynamic_center_x_m: 2.0,
            cm0_clean: 0.0,
            cm0_flaps: 0.0,
            high_speed_flap: None,
            fin_lift_slope_per_rad: 0.0,
        },
        lift_limits: Default::default(),
        yawing_loads: None,
        engine_failure: None,
        canard_wash: Default::default(),
        gust_altitude: None,
        landing_mass_kg: None,
    }
}

/// 23.425: the elevator keeps the angle of the level flight before the gust.
/// VC = 100 m/s, q = 6125 Pa, no balancing load: the wing carries W =
/// 9806.65 N at alpha_W = 9806.65 / (6125 * 10 * 5) = 0.0320217 rad =
/// 1.83471 deg; the tail stands at 0.6 * 1.83471 + 1 = 2.10083 deg and the
/// elevator takes this off again: -2.10083 deg, for the up and the down gust.
#[test]
fn elevator_angle_of_the_gust_cases_is_that_of_the_level_flight() {
    let ac = aircraft();
    let conditions = tail_conditions(&ac);
    let gusts: Vec<&TailValue> = conditions
        .iter()
        .filter(|c| c.label.starts_with("425 VC"))
        .flat_map(|c| &c.values)
        .collect();
    assert_eq!(gusts.len(), 2);
    for value in &gusts {
        near(value.elevator_effective_deg, -2.10083);
    }
    // the gust itself loads the tail: up and down by the same amount
    assert!(gusts[0].lift_n > 0.0);
    near(gusts[1].lift_n, -gusts[0].lift_n);
    near(
        gusts[0].net_n,
        gusts[0].lift_n - gusts[0].load_factor * 10.0 * G0,
    );
}

/// VC, VD, VF, VB and VMC hold for the whole aircraft: entered in a mass case
/// they were ignored (second case) or taken for every mass (first case).
#[test]
fn aircraft_speeds_in_a_mass_case_are_an_error() {
    let original = base_project("legacy/LEGACY_PROJECT.json");
    for m in [0, 1] {
        for name in ["VC", "VD", "VF", "VB", "VMC"] {
            let mut p = original.clone();
            p.mass_cases[m].speeds_kmh.insert(name.into(), 300.0);
            let error = project::build(&p, "t").map(|_| ()).unwrap_err().to_string();
            let field = format!("mass_cases[{m}].speeds_kmh.{name}");
            assert!(error.contains(&field), "{field}: {error}");
        }
    }
}

/// Without a maximum lift coefficient the landing cases of the wing stay: the
/// speed (profile moments only) is VS = VA / sqrt(n+). Mass case B:
/// 314.8 / sqrt(4.4) = 150.08 km/h.
#[test]
fn landing_cases_without_a_lift_limit() {
    let mut p = base_project("legacy/LEGACY_PROJECT.json");
    let landing = |p: &Project| {
        let built = project::build(p, "t").unwrap();
        let cases: Vec<(String, f64, f64)> = built
            .loads
            .wing
            .iter()
            .filter(|c| c.landing_lift_fraction.is_some())
            .map(|c| (c.title.clone(), c.speed_kmh, c.point_loads[0].force_n))
            .collect();
        let told = built
            .diagnostics
            .iter()
            .any(|d| d.check == "landing_gear_loads" && d.message.contains("VS = VA/√n_max"));
        (cases, told)
    };
    let (with_limit, told) = landing(&p);
    assert!(!told);
    p.aerodynamics.cl_max_clean = None;
    p.aerodynamics.cl_max_flaps = None;
    let (without, told) = landing(&p);
    assert!(told);
    assert_eq!(without.len(), 14);
    assert_eq!(with_limit.len(), 14);
    for (a, b) in with_limit.iter().zip(&without) {
        assert_eq!((&a.0, a.2), (&b.0, b.2));
    }
    let braking = without.iter().find(|c| c.0 == "B 493 Bremsen").unwrap();
    assert_eq!(braking.1, 150.1);
}

/// Upward force on the rear cantilever in the landing case 23.473(g) [N].
fn landing_force_n(built: &Built) -> f64 {
    let fuselage = built.project.components.fuselage.as_ref().unwrap();
    let case = built
        .loads
        .fuselage
        .iter()
        .find(|c| fuselage.segments[c.segment].name == "rear" && c.title.starts_with("473"))
        .unwrap();
    let points: f64 = case.point_loads.iter().map(|p| p.vertical_force_n).sum();
    case.vertical_force_n + points
}

/// Rounding of the force and of the point loads on the cards [N].
const FORCE_ROUNDING_N: f64 = 2.0;

/// Everything attached to the tails has inertia in the loads. Legacy: tail
/// 7 kg with its elevators, balances 2 * 0.5 kg; added here a trim drive of
/// 3 kg on the horizontal tail and a balance of 2 kg on the rudder.
///
/// Horizontal tail: 7 + 1 + 3 = 11 kg, so the net load of the deck is
/// L_H - n * 11 * 9.80665 N (before: 7 kg).
///
/// Rear fuselage, landing with n = 2.67: all masses behind the clamp
/// (fuselage, items, fin 5 kg, rudder balance 2 kg) and the 11 kg of the tail
/// pull down with 2.67 g; before, the balance behind the last section and 4 kg
/// of the tail were in no load (6 * 2.67 * 9.80665 = 157 N).
#[test]
fn masses_on_the_tails_load_tail_and_fuselage() {
    let mut p = base_project("legacy/LEGACY_PROJECT.json");
    let rudder = &mut p
        .components
        .vertical_tail
        .as_mut()
        .unwrap()
        .control_surfaces[0];
    rudder.mass_balance = Some(project::MassBalance {
        mass_kg: 2.0,
        y_m: 0.8,
        ahead_of_hinge_m: 0.05,
    });
    let items = &mut p.mass_breakdown.as_mut().unwrap().items;
    let mut drive = items
        .iter()
        .find(|i| i.name == "tail_rest")
        .unwrap()
        .clone();
    drive.name = "trim_drive".into();
    drive.mass_kg = 3.0;
    drive.attached_to = project::MassAttachment::HorizontalTail;
    items.push(drive);
    let built = project::build(&p, "t").unwrap();
    let tail_kg = 7.0 + 2.0 * 0.5 + 3.0;
    let report = built.loads.report.as_ref().unwrap();
    assert!(!built.loads.horizontal_tail.is_empty());
    for case in &built.loads.horizontal_tail {
        let n = report
            .cases
            .iter()
            .find(|c| c.title == case.title)
            .and_then(|c| c.load_factor)
            .unwrap();
        let hand = case.air_load_n - n * tail_kg * G0;
        // the deck rounds the load to 0.1 N
        assert!((case.tail_load_n - hand).abs() < 0.051, "{}", case.title);
    }
    let fuselage = built.project.components.fuselage.as_ref().unwrap();
    let clamp = |name: &str, forward: bool| {
        let segment = fuselage.segments.iter().find(|s| s.name == name).unwrap();
        segment.clamp_x_m(forward)
    };
    let [_, _, behind_kg] = line_mass(&built.project, &built.derived, Loading::Largest, true)
        .unwrap()
        .split_kg(clamp("forward", true), clamp("rear", false));
    let hand = -2.67 * G0 * (behind_kg + tail_kg);
    let force = landing_force_n(&built);
    assert!((force - hand).abs() < FORCE_ROUNDING_N, "{force} vs {hand}");
}

/// The same without a mass breakdown: tail 7 + 1 kg, fin 5 kg and rudder
/// balance 2 kg behind the last section, nothing else is given:
/// -2.67 * 9.80665 * 15 = -392.76 N (before: 12 kg, -314.2 N).
#[test]
fn balances_without_a_mass_breakdown() {
    let mut p = base_project("legacy/LEGACY_PROJECT.json");
    let rudder = &mut p
        .components
        .vertical_tail
        .as_mut()
        .unwrap()
        .control_surfaces[0];
    rudder.mass_balance = Some(project::MassBalance {
        mass_kg: 2.0,
        y_m: 0.8,
        ahead_of_hinge_m: 0.05,
    });
    p.mass_breakdown = None;
    for case in &mut p.mass_cases {
        case.loading_kg.clear();
        case.cg = Some(project::CgPosition::XM(2.2));
    }
    let regulation = p.load_cases.regulation.as_mut().unwrap();
    regulation.engine = None;
    regulation.nose_gear = None;
    let force = landing_force_n(&project::build(&p, "t").unwrap());
    assert!((force + 392.76).abs() < FORCE_ROUNDING_N, "{force}");
}

/// A ballast of 3 kg at the tail cone loads the rear fuselage the same,
/// whatever its name. Called like the rudder (2 kg, a row of the mass breakdown
/// under its own name) only the heavier of the two was in the line mass:
/// 2 * 2.67 * 9.80665 = 52.4 N too little in the landing case.
#[test]
fn an_item_named_like_the_rudder_is_not_lost() {
    let force = |name: &str| {
        let mut p = base_project("legacy/LEGACY_PROJECT.json");
        let rudder = &p
            .components
            .vertical_tail
            .as_ref()
            .unwrap()
            .control_surfaces[0];
        assert_eq!(
            (rudder.name.as_str(), rudder.mass.unwrap().mass_kg),
            ("rudder", 2.0)
        );
        let items = &mut p.mass_breakdown.as_mut().unwrap().items;
        let rest = items.iter().find(|i| i.name == "tail_rest").unwrap();
        let ballast = project::MassItem {
            name: name.into(),
            mass_kg: 3.0,
            ..rest.clone()
        };
        items.push(ballast);
        landing_force_n(&project::build(&p, "t").unwrap())
    };
    let (ballast, rudder) = (force("ballast"), force("rudder"));
    assert!(
        (ballast - rudder).abs() < FORCE_ROUNDING_N,
        "{ballast} vs {rudder}"
    );
}

/// Payload on the horizontal tail is in no tail load: the program says so.
#[test]
fn payload_on_the_tail_is_reported() {
    let reported = |category| {
        let mut p = base_project("legacy/LEGACY_PROJECT.json");
        let items = &mut p.mass_breakdown.as_mut().unwrap().items;
        let rest = items.iter().find(|i| i.name == "tail_rest").unwrap();
        let camera = project::MassItem {
            name: "camera".into(),
            mass_kg: 3.0,
            category,
            attached_to: project::MassAttachment::HorizontalTail,
            ..rest.clone()
        };
        items.push(camera);
        let built = project::build(&p, "t").unwrap();
        built.diagnostics.iter().any(|d| {
            d.check == "item_on_horizontal_tail"
                && d.severity == project::checks::CheckSeverity::Warning
                && d.message.contains("camera")
        })
    };
    assert!(reported(project::MassCategory::Payload));
    assert!(!reported(project::MassCategory::Empty));
}

/// 23.367: sideslip and rudder angle of the largest fin load.
///
/// Thrust 0.8 * 100 kW / 100 m/s = 800 N at y = 2 m: N = 1600 N m. Fin k =
/// 6125 * 1 * 3 = 18375 N/rad at l = 4 m: the angle that balances N is
/// 1600 / (18375 * 4) = 0.0217687 rad = 1.24726 deg. I_zz = 1000 * (0.39 *
/// 17 / 4)^2 = 2747.3 kg m^2, so omega = sqrt(k l / I) = 5.1724 1/s, damping
/// ratio k l^2 / (V 2 I omega) = 0.10345. Closed solution of the damped
/// step response at t = 2 s, fin angle psi + l psi'/V: 1.1955 of the balancing
/// angle. There the pilot sets the rudder to the balancing angle; the
/// oscillation is falling, so the largest load is right there:
/// sideslip 1.1955 * 0.0217687 = 0.026024 rad, load 2.1955 * 1600 / 4 = 878.2 N.
#[test]
fn state_of_the_fin_after_an_engine_failure() {
    let mut ac = aircraft();
    ac.fin = Some(Fin {
        area_m2: 1.0,
        mean_chord_m: 0.8,
        center_of_pressure_x_m: 6.0,
        center_of_pressure_height_m: 0.5,
        rudder_full_effective_deg: Some(15.0),
    });
    ac.aero.fin_lift_slope_per_rad = 3.0;
    ac.engine_failure = Some(EngineFailure {
        engine: Engine {
            power_kw: 100.0,
            rpm: 2000.0,
            takeoff_power_kw: 100.0,
            takeoff_rpm: 2000.0,
            torque_factor: 1.25,
            turboprop: false,
            stoppage_torque_n_m: None,
            polar_inertia_kg_m2: None,
            propeller: Some(Propeller {
                diameter_m: 2.0,
                efficiency: Some(0.8),
                disc_x_m: 1.0,
                axis_z_m: 0.0,
                max_continuous_power_w: 100_000.0,
                takeoff_power_w: 100_000.0,
            }),
        },
        disc_m: [1.0, 2.0],
        toe_rad: 0.0,
        windmilling_drag_thrust_ratio: 0.0,
        speeds_kmh: vec![360.0],
        rudder_share: 1.0,
    });
    let load = failure_load(&ac).unwrap();
    near(load.rudder_effective_deg, 1.24726);
    // the program integrates in steps of 2 ms
    let step_tolerance = 0.01;
    assert!((load.sideslip_rad / 0.026024 - 1.0).abs() < step_tolerance);
    assert!((load.side_force_n / 878.2 - 1.0).abs() < step_tolerance);
}

/// The rudder gets the state of the fin after the engine failure: sideslip
/// and rudder load it in the same direction (c_n is larger than that of the
/// sideslip alone and of the rudder alone), and its hinge loads enter the fin
/// case of the same title.
#[test]
fn rudder_case_of_the_engine_failure() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/starship/STARSHIP_PROJECT.json");
    let p = project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap();
    let built = project::build(&p, "t").unwrap();
    let fin = built.project.components.vertical_tail.as_ref().unwrap();
    let rudder = &fin.control_surfaces[0];
    let set = built
        .loads
        .control_surfaces
        .iter()
        .find(|s| s.parent == project::ParentComponent::VerticalTail)
        .unwrap();
    let cases: Vec<_> = set
        .cases
        .iter()
        .filter(|c| c.paragraph == "23.367(a)(1)")
        .collect();
    assert!(!cases.is_empty());
    let ratio = rudder.mean_chord_ratio(&|h| fin.chord_at(h).0);
    for case in cases {
        let parent = built
            .loads
            .vertical_tail
            .iter()
            .find(|c| c.title == case.title)
            .unwrap();
        assert_eq!(case.parent_case.as_ref(), Some(&parent.title));
        assert_eq!(case.speed_kmh, parent.speed_kmh);
        let effective = case.deflection_deg * flap_effectiveness(ratio);
        assert!((effective - parent.rudder_effective_deg).abs() < 0.006);
        assert!(case.alpha_deg * case.deflection_deg >= 0.0);
        // both parts of the thin-airfoil c_n are linear
        let part = |alpha_deg: f64, delta_deg: f64| {
            mulabit_core::project::regulation::cs23_controls::flap_normal_force_coefficient(
                ratio,
                alpha_deg * DEG_TO_RAD,
                delta_deg * DEG_TO_RAD,
            )
        };
        let sum = part(case.alpha_deg, 0.0).abs() + part(0.0, case.deflection_deg).abs();
        assert!((case.normal_force_coefficient.abs() - sum).abs() < 1e-9);
        assert!(parent
            .point_loads
            .iter()
            .any(|l| l.source.contains("to the hinges") && l.source.contains("367")));
    }
}

/// Design landing mass 900 kg with mass cases of 1000 and 900 kg: 23.479 and
/// 23.481 only at 900 kg, V per side without lift = 2.67 * 900 * 9.80665 / 2 =
/// 11782.7 N; without the input also at 1000 kg (13091.9 N). The braked roll
/// 23.493 and the side load 23.485 stay at both masses.
#[test]
fn landing_conditions_at_the_design_landing_mass() {
    let mut ac = aircraft();
    ac.masses.push(MassPoint {
        name: "L".into(),
        mass_kg: 900.0,
        va_kmh: 247.0,
    });
    let count = |ac: &Aircraft, mass: usize, paragraph: &str| {
        landing_cases(ac, LANDING_INERTIA_LOAD_FACTOR)
            .iter()
            .filter(|c| c.mass == mass && c.paragraph.starts_with(paragraph))
            .count()
    };
    let level = |ac: &Aircraft, title: &str| {
        let cases = landing_cases(ac, LANDING_INERTIA_LOAD_FACTOR);
        cases
            .iter()
            .find(|c| c.title == title)
            .map(|c| c.vertical_n)
    };
    near(level(&ac, "A 479 eben L=0").unwrap(), 13091.9);
    ac.landing_mass_kg = Some(900.0);
    assert_eq!(level(&ac, "A 479 eben L=0"), None);
    near(level(&ac, "L 479 eben L=0").unwrap(), 11782.7);
    for (paragraph, heavy, landing) in [
        ("23.479", 0, 2),
        ("23.481", 0, 2),
        ("23.485", 2, 2),
        ("23.493", 1, 1),
    ] {
        assert_eq!(count(&ac, 0, paragraph), heavy, "{paragraph}");
        assert_eq!(count(&ac, 1, paragraph), landing, "{paragraph}");
    }
}

/// Landing mass 865 kg (87 % of the 998 kg of B): mass case A (861.8 kg) serves
/// as its mass case. No level landing of B on wing and nose wheel; a
/// landing mass without a mass case is an error.
#[test]
fn landing_mass_of_the_project() {
    let mut p = base_project("legacy/LEGACY_PROJECT.json");
    let set = |p: &mut Project, mass_kg| {
        p.load_cases.regulation.as_mut().unwrap().landing_mass_kg = Some(mass_kg);
    };
    set(&mut p, 865.0);
    let built = project::build(&p, "t").unwrap();
    let wing = |title: &str| built.loads.wing.iter().any(|c| c.title == title);
    assert!(wing("A 479 eben L=0") && wing("A 481 Heck L=2/3") && wing("B 493 Bremsen"));
    assert!(!wing("B 479 eben L=0") && !wing("B 481 Heck L=2/3"));
    let fuselage = &built.loads.fuselage;
    assert!(fuselage.iter().any(|c| c.title.starts_with("479 Bugrad")));
    let nose_wheel_of_b = ["479 Bugrad L=0 B", "479 Bugrad L=2/3 B"];
    assert!(!fuselage
        .iter()
        .any(|c| nose_wheel_of_b.iter().any(|t| c.title.starts_with(t))));
    assert!(built
        .diagnostics
        .iter()
        .any(|d| d.check == "landing_gear_loads" && d.message.contains("87 %")));
    set(&mut p, 900.0);
    let error = project::build(&p, "t").map(|_| ()).unwrap_err().to_string();
    assert!(error.contains("regulation.landing_mass_kg"), "{error}");
}
