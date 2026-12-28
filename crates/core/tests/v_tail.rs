//! V-tail (`components.horizontal_tail.role = "v_tail"`): every condition
//! by hand calculation (FAA AC 23-9 par. 5d/5f, NACA Report 823 eq. 1-8),
//! the limit of a vanishing dihedral, the balance of the tail deck against
//! the rear fuselage, and the rejected contradictory inputs. The project is
//! synthetic: the public Legacy example with its tails replaced.

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::consts::{DEG_TO_RAD, G0};
use mulabit_core::output::json::LoadCaseKind;
use mulabit_core::project::build::ComponentKind;
use mulabit_core::project::regulation::cs23::*;
use mulabit_core::project::regulation::v_tail::{CombinedInput, PanelValue, VTail};
use mulabit_core::project::{
    self, build, checks, summary, AirplaneCategory, Built, HorizontalSurfaceRole, Project,
};
use serde_json::{json, Value};

#[path = "common/v_tail_project.rs"]
mod v_tail_project;
use v_tail_project::v_tail_json;

const DIHEDRAL_DEG: f64 = 35.0;
/// Strip integration of the deck against its lifting-line load (the
/// conventional decks have the same 0.15 %) [-].
const INTEGRATION_TOLERANCE: f64 = 5e-3;

// ---------------------------------------------------------------------------
// Hand calculation
// ---------------------------------------------------------------------------

/// Round numbers; the tail fields are the equivalent horizontal tail.
fn aircraft(dihedral_deg: f64, role: HorizontalSurfaceRole) -> Aircraft {
    let cos = (dihedral_deg * DEG_TO_RAD).cos();
    Aircraft {
        category: AirplaneCategory::Utility,
        rho0: 1.225,
        wing_area_m2: 15.0,
        wing_span_m: 10.0,
        wing_mac_m: 1.55,
        pitch_surface_role: role,
        tail_x_m: 7.0,
        tail_area_m2: 3.5,
        tail_half_span_m: 2.0,
        tail_mass_kg: 24.0,
        delta_alpha_h_deg: 2.0,
        elevator_full_effective_deg: 9.0 / cos,
        fin: None,
        fuselage_length_m: 8.0,
        pitch_gyration_ratio: 0.38,
        yaw_gyration_ratio: 0.39,
        n_positive: 4.4,
        n_negative: -1.76,
        n_flaps: None,
        vc_kmh: 300.0,
        vd_kmh: 400.0,
        vf_kmh: None,
        masses: vec![MassPoint {
            name: "A".into(),
            mass_kg: 1500.0,
            va_kmh: 252.0,
        }],
        cgs: vec![CgPoint {
            label: "vorn".into(),
            x_m: 2.6,
            x_by_mass_m: Vec::new(),
        }],
        aero: AeroCoefficients {
            wing_lift_slope_per_rad: 4.8,
            tail_lift_slope_per_rad: 4.2 * cos * cos,
            wash_factor: 0.6,
            wing_body_aerodynamic_center_x_m: 2.7,
            cm0_clean: -0.06,
            cm0_flaps: -0.06,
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

fn v_tail(dihedral_deg: f64) -> VTail {
    VTail {
        dihedral_rad: dihedral_deg * DEG_TO_RAD,
        panel_lift_slope_per_rad: 4.2,
        antisymmetric_lift_ratio: 0.68,
        root_height_m: 0.1,
        rudder_full_effective_deg: 12.0,
        combined: vec![CombinedInput {
            elevator_effective_deg: -8.0,
            rudder_effective_deg: -11.0,
        }],
    }
}

fn find<'a>(values: &'a [(String, PanelValue)], label: &str) -> &'a PanelValue {
    &values
        .iter()
        .find(|(l, _)| l == label)
        .unwrap_or_else(|| {
            panic!(
                "{label} not in {:?}",
                values.iter().map(|v| &v.0).collect::<Vec<_>>()
            )
        })
        .1
}

#[test]
fn every_condition_by_hand() {
    let ac = aircraft(DIHEDRAL_DEG, HorizontalSurfaceRole::VTail);
    let v = v_tail(DIHEDRAL_DEG);
    let values: Vec<(String, PanelValue)> = v
        .lateral_conditions(&ac)
        .iter()
        .map(|c| (c.label.clone(), c.critical().unwrap().clone()))
        .collect();
    let (sin, cos) = (35.0f64.to_radians().sin(), 35.0f64.to_radians().cos());
    let weight = 1500.0 * 9.80665;
    let qs = |v_kmh: f64| 0.5 * 1.225 * (v_kmh / 3.6f64).powi(2) * 3.5;
    let balance = |v_kmh: f64| {
        (weight * (2.6 - 2.7) + 0.5 * 1.225 * (v_kmh / 3.6f64).powi(2) * 15.0 * 1.55 * -0.06)
            / (7.0 - 2.7)
    };
    // normal net load of the shown panel from the vertical and side force:
    // L/(2 cos) + Y/(2 sin) - 12 kg [g cos + (Y/M) sin]
    let net = |l: f64, y: f64| {
        l / (2.0 * cos) + y / (2.0 * sin) - 12.0 * (9.80665 * cos + y / 1500.0 * sin)
    };
    let check = |label: &str, l: f64, y: f64| {
        let value = find(&values, label);
        assert!(
            (value.vertical_force_n - l).abs() < 1e-6,
            "{label} L {value:?} vs {l}"
        );
        assert!(
            (value.side_force_n - y).abs() < 1e-6,
            "{label} Y {value:?} vs {y}"
        );
        assert!((value.net_n() - net(l, y)).abs() < 1e-6, "{label}");
        assert!((value.other_net_n() - net(l, -y)).abs() < 1e-6, "{label}");
    };
    let (l_va, l_vc) = (balance(252.0), balance(300.0));
    // the balancing load is a download: (-1471.0 - 4186.7) / 4.3
    assert!((l_va - -1315.75).abs() < 0.1, "{l_va}");
    // 23.441(a)(3): beta = 15 deg: Y = q S K a_N sin^2 beta
    let y = qs(252.0) * 0.68 * 4.2 * sin * sin * 15.0f64.to_radians();
    check("441+ Schieben VA", l_va, y);
    check("441- Schieben VA", l_va, -y);
    // 23.441(a)(1): Y = q S K a_N sin tau delta
    let y = qs(252.0) * 0.68 * 4.2 * sin * 12.0f64.to_radians();
    check("441+ Ruder VA", l_va, y);
    check("441- Ruder VA", l_va, -y);
    // 23.441(a)(2): rudder against 22.5 deg sideslip
    let y = qs(252.0) * 0.68 * 4.2 * (sin * 12.0 - sin * sin * 22.5).to_radians();
    check(
        if y > 0.0 {
            "441+ Rud+Sch VA"
        } else {
            "441- Rud+Sch VA"
        },
        l_va,
        y,
    );
    // 23.443(c): side-force slope, mean chord 3.5/4, k_z = 0.39 * 18/4,
    // arm 7.0 - 2.6
    let slope = 0.68 * 4.2 * sin * sin;
    let mu = 2.0 * 1500.0 / (1.225 * 0.875 * slope * 3.5) * (0.39 * 4.5 / 4.4f64).powi(2);
    let k_gt = 0.88 * mu / (5.3 + mu);
    let y = 0.5 * 1.225 * k_gt * 15.24 * (300.0 / 3.6) * slope * 3.5;
    check("443+ Boe VC", l_vc, y);
    check("443- Boe VC", l_vc, -y);
    // AC 23-9 5d: 50 ft/s normal to the panel: U cos up (with downwash),
    // U sin to the side
    let mu_g = 2.0 * (weight / 15.0) / (1.225 * 1.5 * 4.8 * 9.80665);
    let k_g = 0.88 * mu_g / (5.3 + mu_g);
    let up = 0.5 * 1.225 * k_g * 15.24 * cos * (300.0 / 3.6) * 4.2 * cos * cos * 3.5 * 0.6;
    check("5d+ Boe normal VC", l_vc + up, y * sin);
    check("5d- Boe normal VC", l_vc - up, -y * sin);
    // the same gust seen by the panels: normal velocity U on one panel,
    // U cos(2 G) on the other, split into equal and opposite parts
    // U cos^2 and U sin^2
    let panel = 0.5 * 1.225 * 15.24 * (300.0 / 3.6) * 4.2 * 1.75;
    let value = find(&values, "5d+ Boe normal VC");
    let equal = panel * cos * cos * k_g * 0.6;
    let opposite = panel * sin * sin * k_gt * 0.68;
    assert!((value.symmetric_air_n - l_vc / (2.0 * cos) - equal).abs() < 1e-6);
    assert!((value.antisymmetric_air_n - opposite).abs() < 1e-6);
    // AC 23-9 5f: elevator up 8 deg and rudder 11 deg effective at VA
    let l = l_va - qs(252.0) * 4.2 * cos * 8.0f64.to_radians();
    let y = -qs(252.0) * 0.68 * 4.2 * sin * 11.0f64.to_radians();
    check("5f- HR auf+SR VA", l, y);
    // the rudder changes neither trim nor angle of attack of the panel:
    // alpha_N = alpha cos, no opposite part
    let rudder = find(&values, "441+ Ruder VA");
    let slip = find(&values, "441+ Schieben VA");
    assert!((slip.alpha_deg - rudder.alpha_deg - 15.0 * sin).abs() < 1e-9);
    // fuselage: forces, and the torsion from the panel centres
    let cases = vec![("X".to_string(), "p", rudder.clone())];
    let load = &v.fuselage_loads(&ac, &cases, &[1.1], 0.9, &[])[0];
    let y = rudder.side_force_n;
    assert!((load.vertical_force_n - (l_va - 24.0 * G0)).abs() < 1e-9);
    assert!((load.horizontal_force_n - y * (1.0 - 24.0 / 1500.0)).abs() < 1e-9);
    let torsion = y / sin * 1.1 - 24.0 * y / 1500.0 * sin * 0.9 + 0.1 * load.horizontal_force_n;
    assert!((load.torsion_moment_n_m - torsion).abs() < 1e-9);
}

#[test]
fn symmetric_conditions_by_hand_and_for_a_vanishing_dihedral() {
    // 23.421, 23.423, 23.425: L/(2 cos) normal to each panel
    let ac = aircraft(DIHEDRAL_DEG, HorizontalSurfaceRole::VTail);
    let v = v_tail(DIHEDRAL_DEG);
    let cos = 35.0f64.to_radians().cos();
    for condition in tail_conditions(&ac) {
        let tail = &condition.values[0];
        let value = v.symmetric(&ac, tail);
        let hand = tail.lift_n / (2.0 * cos) - tail.load_factor * 12.0 * 9.80665 * cos;
        assert!((value.net_n() - hand).abs() < 1e-9, "{}", condition.label);
        assert!((value.net_n() - value.other_net_n()).abs() < 1e-12);
        // NACA 823 eq. 5 and 6: L = q S a_N (cos^2 alpha + cos tau delta)
        let qs = 0.5 * 1.225 * (tail.speed_kmh / 3.6).powi(2) * 3.5;
        let panel = qs * 0.5 * 4.2 * (value.alpha_deg + value.elevator_effective_deg).to_radians();
        assert!((value.symmetric_air_n - panel).abs() < 1e-6);
    }
    // full elevator at VA: q S a_N cos tau delta = 9 deg effective
    let find = |label: &str| {
        tail_conditions(&ac)
            .into_iter()
            .find(|c| c.label == label)
            .unwrap()
            .values[0]
            .lift_n
    };
    let step = 0.5 * 1.225 * 70.0f64.powi(2) * 3.5 * 4.2 * cos * 9.0f64.to_radians();
    assert!((find("423a VA tief") - find("423a VA hoch") - 2.0 * step).abs() < 1e-6);
    // Gamma -> 0: the panels carry the halves of the horizontal tail
    let small = 1e-4;
    let flat = tail_conditions(&aircraft(0.0, HorizontalSurfaceRole::Tail));
    let dihedral = aircraft(small, HorizontalSurfaceRole::VTail);
    for (a, b) in flat.iter().zip(tail_conditions(&dihedral)) {
        let value = v_tail(small).symmetric(&dihedral, &b.values[0]);
        assert!((2.0 * value.net_n() - a.values[0].net_n).abs() < 1e-6);
        assert!((value.elevator_effective_deg - a.values[0].elevator_effective_deg).abs() < 1e-9);
    }
}

// ---------------------------------------------------------------------------
// Synthetic project
// ---------------------------------------------------------------------------

fn parse(value: &Value) -> Project {
    project::from_json(&value.to_string()).unwrap()
}

fn rebuild(value: &Value) -> Built {
    project::build(&parse(value), "v_tail_test.json").unwrap()
}

fn run_tail(built: &Built) -> Vec<(String, f64, f64)> {
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let runs = summary::run_decks(built, &options);
    let index = built
        .decks
        .iter()
        .position(|d| d.kind == ComponentKind::HorizontalTail)
        .unwrap();
    runs[index]
        .output
        .load_cases
        .iter()
        .filter(|c| matches!(c.kind, LoadCaseKind::Last))
        .map(|c| {
            let root = &c.stations[0];
            (
                c.title.trim().to_string(),
                root.shear_force_n,
                root.bending_moment_n_m,
            )
        })
        .collect()
}

#[test]
fn deck_root_and_rear_fuselage_are_in_balance() {
    let mut built = rebuild(&v_tail_json(DIHEDRAL_DEG));
    let dihedral = DIHEDRAL_DEG.to_radians();
    let (sin, cos) = dihedral.sin_cos();
    let v = built.loads.report.as_ref().unwrap().v_tail.clone().unwrap();
    let area = built.derived.horizontal_tail.as_ref().unwrap().area_m2;
    for case in &built.loads.report.as_ref().unwrap().cases {
        if case.component == "V-Leitwerk" || case.title.starts_with("VLW") {
            println!(
                "{:<24} {:<26} {:<24} {:>8.1} | {}",
                case.component,
                case.title,
                case.paragraph,
                case.force_n.unwrap(),
                case.detail
            );
        }
    }
    // both panels of every lateral case as deck cases; the other panel from
    // the shown one: - 2 A, + 2 (m/2) (Y/M) sin(G), Y = 2 A sin(G)
    // component 12 kg, mass balances 2 * 0.5 kg
    let tail_mass = 13.0;
    let lateral: Vec<_> = built
        .loads
        .horizontal_tail
        .iter()
        .filter(|c| c.panel.is_some())
        .cloned()
        .collect();
    assert_eq!(lateral.len(), 14);
    let mut pairs = Vec::new();
    let mut side_forces = Vec::new();
    for (k, case) in lateral.iter().enumerate() {
        let panel = case.panel.unwrap();
        let q = 0.5 * 1.225 * (case.speed_kmh / 3.6).powi(2);
        let a = panel.antisymmetric_coefficient * q * 0.5 * area;
        let mass = built.project.mass_cases[case.mass_case].mass_kg;
        let y = 2.0 * a * sin;
        side_forces.push(y * (1.0 - tail_mass / mass));
        let mut shown = case.clone();
        shown.title = format!("R{k}");
        let mut other = case.clone();
        other.title = format!("L{k}");
        other.tail_load_n -= 2.0 * (2.0 * a - tail_mass * y / mass * sin);
        let other_panel = other.panel.as_mut().unwrap();
        other_panel.antisymmetric_coefficient *= -1.0;
        other_panel.rudder_effective_deg *= -1.0;
        pairs.extend([shown, other]);
    }
    let nets: Vec<f64> = pairs.iter().map(|c| 0.5 * c.tail_load_n).collect();
    built.loads.horizontal_tail = pairs;
    built.decks = build::build_decks(&built.project, &built.derived, &built.loads, "t").unwrap();
    let roots = run_tail(&built);
    assert_eq!(roots.len(), 28);
    let scale = nets.iter().fold(0.0f64, |m, n| m.max(n.abs()));
    let mut compared = 0;
    for (k, case) in lateral.iter().enumerate() {
        let (right, left) = (&roots[2 * k], &roots[2 * k + 1]);
        for (root, net) in [(right, nets[2 * k]), (left, nets[2 * k + 1])] {
            assert!(
                (root.1 - net).abs() < INTEGRATION_TOLERANCE * scale,
                "{}: {} vs {net}",
                case.title,
                root.1
            );
        }
        // the fuselage takes the mass case that is extreme at its sections,
        // not always the one with the largest panel load
        let Some(fuselage) = built
            .loads
            .fuselage
            .iter()
            .find(|f| f.title == format!("VLW {}", case.title))
        else {
            continue;
        };
        compared += 1;
        let side = side_forces[k];
        // the deck carries the inertia normal to the panel only; its part
        // in the panel plane is (Y/M) m cos^2
        let mass = built.project.mass_cases[case.mass_case].mass_kg;
        let y = side / (1.0 - tail_mass / mass);
        let deck_side = (right.1 - left.1) * sin - tail_mass * y / mass * cos * cos;
        assert!((deck_side - side).abs() < INTEGRATION_TOLERANCE * scale);
        assert!((fuselage.horizontal_force_n - side).abs() <= 1.0);
        let torsion = right.2 - left.2 + v.root_height_m * side;
        assert!(
            (fuselage.torsion_moment_n_m - torsion).abs()
                < 1.0 + INTEGRATION_TOLERANCE * (right.2.abs() + left.2.abs()),
            "{}: M_D {} vs deck {torsion}",
            case.title,
            fuselage.torsion_moment_n_m
        );
    }
    assert!(compared >= lateral.len() / 2, "{compared}");
}

#[test]
fn small_dihedral_gives_the_decks_of_the_horizontal_tail() {
    let nearly_flat = rebuild(&v_tail_json(1e-3));
    let mut flat = v_tail_json(0.0);
    let tail = flat["components"]["horizontal_tail"]
        .as_object_mut()
        .unwrap();
    tail.remove("role");
    tail["control_surfaces"][0]
        .as_object_mut()
        .unwrap()
        .remove("ruddervator");
    let flat = rebuild(&flat);
    let symmetric: Vec<_> = nearly_flat
        .loads
        .horizontal_tail
        .iter()
        .filter(|c| c.panel.is_none())
        .collect();
    assert_eq!(symmetric.len(), flat.loads.horizontal_tail.len());
    for (a, b) in symmetric.iter().zip(&flat.loads.horizontal_tail) {
        assert_eq!(a.title, b.title);
        assert!((a.tail_load_n - b.tail_load_n).abs() <= 0.11, "{a:?} {b:?}");
        assert!((a.elevator_effective_deg - b.elevator_effective_deg).abs() <= 0.011);
    }
}

#[test]
fn checks_state_the_limits_of_the_method() {
    let codes = |dihedral: f64| -> Vec<(checks::CheckSeverity, String)> {
        let built = rebuild(&v_tail_json(dihedral));
        built
            .diagnostics
            .iter()
            .filter(|d| d.check.starts_with("v_tail"))
            .map(|d| (d.severity, d.check.clone()))
            .collect()
    };
    let normal = codes(DIHEDRAL_DEG);
    assert!(normal.iter().any(|(_, c)| c == "v_tail_validation"));
    assert!(!normal.iter().any(|(_, c)| c == "v_tail_dihedral"));
    assert!(codes(45.0).contains(&(checks::CheckSeverity::Warning, "v_tail_dihedral".into())));
}

#[test]
fn contradictory_input_is_rejected() {
    let error_of = |edit: &dyn Fn(&mut Value)| -> String {
        let mut p = v_tail_json(DIHEDRAL_DEG);
        edit(&mut p);
        match project::from_json(&p.to_string()) {
            Ok(_) => panic!("accepted"),
            Err(e) => {
                e.0.iter()
                    .map(|e| format!("{}: {}", e.path, e.message))
                    .collect::<Vec<_>>()
                    .join("; ")
            }
        }
    };
    let expect = |text: String, path: &str| assert!(text.contains(path), "{text}");
    let fin = json!({"placement": {"root_leading_edge_x_m": 5.9, "root_leading_edge_z_m": 0.3},
        "root_chord_m": 1.0, "tip_chord_m": 0.5, "height_m": 0.9, "tip_leading_edge_offset_m": 0.4});
    expect(
        error_of(&|p| p["components"]["vertical_tail"] = fin.clone()),
        "replaces the vertical tail",
    );
    const TAIL: &str = "/components/horizontal_tail";
    for dihedral in [0.0, -30.0, 90.0] {
        expect(
            error_of(&|p| {
                p.pointer_mut(TAIL).unwrap()["placement"]["dihedral_deg"] = json!(dihedral)
            }),
            "placement.dihedral_deg",
        );
    }
    expect(
        error_of(&|p| {
            p.pointer_mut(TAIL).unwrap()["placement"]
                .as_object_mut()
                .unwrap()
                .remove("dihedral_deg");
        }),
        "placement.dihedral_deg",
    );
    const SURFACE: &str = "/components/horizontal_tail/control_surfaces/0";
    for key in ["ruddervator", "deflection_limits_deg"] {
        expect(
            error_of(&|p| {
                p.pointer_mut(SURFACE)
                    .unwrap()
                    .as_object_mut()
                    .unwrap()
                    .remove(key);
            }),
            key,
        );
    }
    expect(
        error_of(&|p| {
            p.pointer_mut(SURFACE).unwrap()["ruddervator"]["rudder_limit_deg"] = json!(31)
        }),
        "combined travel",
    );
    expect(
        error_of(&|p| {
            p.pointer_mut(TAIL).unwrap()["role"] = json!("tail");
        }),
        "only for the control surface of a V-tail",
    );
    expect(
        error_of(&|p| p["load_cases"]["regulation"]["fin_aspect_ratio_factor"] = json!(1.5)),
        "has no fin",
    );
}

#[test]
fn ruddervator_loads_and_control_system() {
    let built = rebuild(&v_tail_json(DIHEDRAL_DEG));
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let surfaces = mulabit_core::project::control::analyze(
        &built.project,
        &built.derived,
        &built.loads.control_surfaces,
        &options.params,
    );
    let surface = surfaces.iter().find(|s| s.name == "ruddervator").unwrap();
    // one case per deck case (and 23.393), every one in its deck case
    let deck = &built.loads.horizontal_tail;
    assert_eq!(surface.cases.len(), deck.len() + 1);
    assert!(deck.iter().all(|c| !c.point_loads.is_empty()));
    // combined input: -20 deg elevator and -20 deg rudder meet the 30 deg
    // travel: panels at -30 and 0 deg, equal part -15, opposite part -15.
    // Effectiveness: elevator 8.28/20, rudder thin airfoil tau(0.33).
    let case = deck
        .iter()
        .find(|c| c.title.starts_with("5f- HR auf"))
        .unwrap();
    let theta = (2.0f64 * 0.33 - 1.0).acos();
    let tau = 1.0 - (theta - theta.sin()) / std::f64::consts::PI;
    let rudder = case.panel.unwrap().rudder_effective_deg;
    assert!((rudder + 15.0 * tau).abs() < 0.006, "{rudder}");
    // both pilot axes unreduced: at most 743 N * 0.29 m + 890 N * 0.18 m
    // (stick and pedals of 23.397(b)), at least the sum of the minima
    let system = surface.control_system.as_ref().unwrap();
    let ((e_max, e_min), (r_max, r_min)) = (
        system.pilot_forces_n.unwrap(),
        system.rudder_pilot_forces_n.unwrap(),
    );
    let upper = e_max * 0.29 + r_max * 0.18;
    let lower = e_min * 0.29 + r_min * 0.18;
    let hand = (1.25 * system.max_hinge_moment_n_m.abs()).clamp(lower, upper);
    assert!((system.design_hinge_moment_n_m - hand).abs() < 1e-9);
}
