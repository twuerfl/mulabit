//! The canard as pitch surface (`components.horizontal_tail.role =
//! "canard"`): trim load, gust slope and upwash by hand calculation
//! (`cs23` fed with plain numbers), and the routing of the loads to the
//! fuselage cantilevers on the public example `examples/varieze/`
//! (canard pusher): canard loads on the forward cantilever, engine loads
//! on the rear one, equilibrium of every routed case.

use mulabit_core::consts::{G0, KMH_PER_MS};
use mulabit_core::project::regulation::cs23::*;
use mulabit_core::project::{self, AirplaneCategory, Built, HorizontalSurfaceRole};
use std::path::PathBuf;

/// A small canard aircraft in round numbers (not the VariEze): wing
/// a.c. 3.30 m, canard a.c. 0.70 m, CG 2.50 m.
fn canard_aircraft(role: HorizontalSurfaceRole) -> Aircraft {
    Aircraft {
        category: AirplaneCategory::Utility,
        rho0: 1.225,
        wing_area_m2: 5.0,
        wing_span_m: 6.8,
        wing_mac_m: 0.76,
        pitch_surface_role: role,
        tail_x_m: 0.70,
        tail_area_m2: 1.2,
        tail_half_span_m: 1.8,
        tail_mass_kg: 9.0,
        delta_alpha_h_deg: -1.0,
        elevator_full_effective_deg: 10.0,
        fin: None,
        fuselage_length_m: 4.3,
        pitch_gyration_ratio: 0.38,
        yaw_gyration_ratio: 0.39,
        n_positive: 4.4,
        n_negative: -1.76,
        n_flaps: None,
        vc_kmh: 280.0,
        vd_kmh: 400.0,
        vf_kmh: None,
        masses: vec![MassPoint {
            name: "A".into(),
            mass_kg: 476.0,
            va_kmh: 256.0,
        }],
        cgs: vec![CgPoint {
            label: "vorn".into(),
            x_m: 2.50,
            x_by_mass_m: Vec::new(),
        }],
        aero: AeroCoefficients {
            wing_lift_slope_per_rad: 4.7,
            tail_lift_slope_per_rad: 5.25,
            wash_factor: 1.06,
            wing_body_aerodynamic_center_x_m: 3.30,
            cm0_clean: -0.05,
            cm0_flaps: -0.05,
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

#[test]
fn canard_trim_load_by_hand() {
    let ac = canard_aircraft(HorizontalSurfaceRole::Canard);
    // hand calculation, 23.421 at n = 4.4, VA = 256 km/h:
    // W = 476 * 9.80665 = 4667.97 N, q = 1.225/2 (256/3.6)^2 = 3097.28 Pa
    // M0 = q S c cm0 = 3097.28 * 5 * 0.76 * (-0.05) = -588.48 N m
    // moments about the CG (nose up +): L_w (x_cg - x_ac) + L_c (x_cg -
    // x_c) + M0 = 0 with L_w = n W - L_c:
    // L_c = (n W (x_cg - x_ac) + M0) / (x_c - x_ac)
    //     = (4.4 * 4667.97 * (-0.80) - 588.48) / (-2.60) = 6546.05 N
    let weight = 476.0 * 9.80665;
    let q = 0.5 * 1.225 * (256.0f64 / 3.6).powi(2);
    let m0 = q * 5.0 * 0.76 * -0.05;
    let hand = (4.4 * weight * (2.50 - 3.30) + m0) / (0.70 - 3.30);
    assert!((hand - 6546.05).abs() < 0.01, "{hand}");
    let l_c = ac.balance(4.4, 0, 2.50, 256.0, -0.05);
    assert!((l_c - hand).abs() < 1e-9, "{l_c} vs {hand}");
    // the canard lifts (CG ahead of the wing a.c.), the arm is negative
    assert!(l_c > 0.0);
    assert!(ac.tail_arm_m() < 0.0);
    // equilibrium: sum of forces and moments about the CG
    let l_w = 4.4 * weight - l_c;
    assert!((l_w + l_c - 4.4 * weight).abs() < 1e-9);
    let moment = l_w * (2.50 - 3.30) + l_c * (2.50 - 0.70) + m0;
    assert!(moment.abs() < 1e-8, "{moment}");
    // the same formula behind the wing gives a download (aft tail)
    let mut tail = canard_aircraft(HorizontalSurfaceRole::Tail);
    tail.tail_x_m = 6.0;
    assert!(tail.balance(4.4, 0, 2.50, 256.0, -0.05) < 0.0);
}

#[test]
fn gust_increment_with_the_airplane_lift_slope() {
    let ac = canard_aircraft(HorizontalSurfaceRole::Canard);
    // a = a_w + a_c (S_c/S)(1 + d eps_u/d alpha) = 4.7 + 5.25 * 1.2/5 * 1.06
    //   = 4.7 + 1.33560 = 6.03560 /rad
    let a: f64 = 4.7 + 5.25 * 1.2 / 5.0 * 1.06;
    assert!((a - 6.0356).abs() < 1e-12);
    assert!((ac.airplane_lift_slope_per_rad() - a).abs() < 1e-12);
    // mu_g = 2 (W/S) / (rho c a g), c = S/b; K_g = 0.88 mu/(5.3 + mu)
    let ws = 476.0 * G0 / 5.0;
    let mu = 2.0 * ws / (1.225 * (5.0 / 6.8) * a * G0);
    let k_g = 0.88 * mu / (5.3 + mu);
    let (mu_ac, k_ac) = ac.gust_factor(0);
    assert!((mu_ac - mu).abs() < 1e-12 && (k_ac - k_g).abs() < 1e-12);
    // Delta n = K_g rho U V a / (2 W/S), U = 50 ft/s at VC = 280 km/h
    let u = 50.0 * 0.3048;
    let dn = k_g * 1.225 * u * (280.0 / KMH_PER_MS) * a / (2.0 * ws);
    assert!((ac.gust_increment(0, u, 280.0) - dn).abs() < 1e-12);
    // by hand: mu = 35.023, K_g = 0.76433, Delta n = 3.5875
    assert!((mu - 35.023).abs() < 1e-3, "{mu}");
    assert!((dn - 3.5875).abs() < 1e-4, "{dn}");
    // the wing gust cases carry it
    let cases = wing_cases(
        &ac,
        WingCaseOptions {
            flaps: false,
            roll_va: false,
            roll_vd: false,
            gusts: true,
        },
    );
    let gust = cases
        .iter()
        .find(|c| c.title == "A Boe VC +15.2 m/s")
        .unwrap();
    assert!((gust.load_factor - (1.0 + dn)).abs() < 1e-12);
    // an aft tail is not part of a (unchanged behaviour): a = a_w
    let tail = canard_aircraft(HorizontalSurfaceRole::Tail);
    assert_eq!(tail.airplane_lift_slope_per_rad(), 4.7);
}

#[test]
fn canard_gust_and_elevator_use_the_upwash() {
    let ac = canard_aircraft(HorizontalSurfaceRole::Canard);
    let (_, k_g) = ac.gust_factor(0);
    let u = 50.0 * 0.3048;
    // 23.425(d): Delta L = rho/2 K_g U V a_c S_c (1 + d eps_u/d alpha)
    let delta = 0.5 * 1.225 * k_g * u * (280.0 / KMH_PER_MS) * 5.25 * 1.2 * 1.06;
    let conditions = tail_conditions(&ac);
    let gust = conditions
        .iter()
        .find(|c| c.label == "425 VC +15.2m/s")
        .unwrap();
    let balance = ac.balance(1.0, 0, 2.50, 280.0, -0.05);
    assert!((gust.values[0].lift_n - (balance + delta)).abs() < 1e-9);
    // elevator angle: alpha_c = (1 + d eps_u/d alpha) alpha_wing - Delta alpha_H
    let q = 0.5 * 1.225 * (280.0f64 / 3.6).powi(2);
    let wing_lift = 476.0 * G0 - balance;
    let alpha_wing = wing_lift / (q * 5.0 * 4.7);
    let alpha_c = 1.06 * alpha_wing + 1.0f64.to_radians();
    let tau_delta = (balance / (q * 1.2 * 5.25) - alpha_c).to_degrees();
    assert!((ac.elevator_effective_deg(balance, wing_lift, 280.0) - tau_delta).abs() < 1e-9);
}

#[test]
fn surface_loads_go_to_the_cantilever_of_their_point() {
    // the generic routing at formula level: the canard on the forward
    // cantilever, nothing of it on the rear one; sum of the forces and
    // moments of the routed case = canard net load (+ free masses)
    let ac = canard_aircraft(HorizontalSurfaceRole::Canard);
    let tails: Vec<(String, TailValue)> = tail_conditions(&ac)
        .into_iter()
        .flat_map(|c| {
            let label = c.label.clone();
            c.values.into_iter().map(move |v| (label.clone(), v))
        })
        .collect();
    let free = [PointMass {
        mass_kg: 7.0,
        x_m: 0.30,
    }];
    let forward = cantilever_fuselage_loads(
        &ac,
        CantileverContent {
            horizontal_surface: true,
            ..Default::default()
        },
        &tails,
        &free,
        &free,
        None,
        0.0,
    );
    let rear = cantilever_fuselage_loads(
        &ac,
        CantileverContent {
            landing_inertia: true,
            ..Default::default()
        },
        &tails,
        &[],
        &[],
        None,
        3.0,
    );
    assert!(rear.iter().all(|l| !l.title.starts_with("Canard")));
    // rear: only the inertia at the largest and smallest flight load factor
    // and at the landing, without the canard mass (no other mass here)
    let titles: Vec<&str> = rear.iter().map(|l| l.paragraph).collect();
    assert_eq!(titles, ["23.333, 23.341", "23.333, 23.341", "23.473(g)"]);
    assert!(rear.iter().all(|l| l.vertical_force_n == 0.0));
    let down = forward
        .iter()
        .find(|l| l.title.starts_with("Canard "))
        .unwrap();
    let value = &tails
        .iter()
        .find(|(t, _)| down.title == format!("Canard {t}"))
        .unwrap()
        .1;
    let n = value.load_factor;
    let f = value.net_n - n * 7.0 * G0;
    let m = value.net_n * 0.70 - n * 7.0 * G0 * 0.30;
    assert!((down.vertical_force_n - f).abs() < 1e-9);
    assert!((down.vertical_force_n * down.vertical_force_x_m - m).abs() < 1e-8);
}

fn varieze() -> Built {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/varieze/VARIEZE_PROJECT.json");
    project::load(&path).unwrap()
}

#[test]
fn varieze_canard_loads_are_routed_by_position() {
    let built = varieze();
    // no tail-arm error, the upwash is the input
    assert!(!built
        .diagnostics
        .iter()
        .any(|d| d.check == "tail_arm" && d.severity == project::checks::CheckSeverity::Error),);
    let report = built.loads.report.as_ref().unwrap();
    assert_eq!(report.aero.wash_factor, 1.06);
    let segments = &built.project.components.fuselage.as_ref().unwrap().segments;
    let name = |i: usize| segments[i].name.as_str();
    let fuselage = &built.loads.fuselage;
    let on = |segment: &str, prefix: &str| {
        fuselage
            .iter()
            .filter(|c| name(c.segment) == segment && c.title.starts_with(prefix))
            .count()
    };
    // canard cases: forward cantilever (and through the carry-through from
    // the forward side), never on the rear cantilever
    assert!(on("forward", "Canard ") >= 1);
    assert!(on("forward", "427(b) ") >= 1);
    assert_eq!(on("rear", "Canard "), 0);
    assert_eq!(on("rear", "427(b) "), 0);
    assert_eq!(on("rear", "HLW "), 0);
    // pusher engine: rear cantilever
    assert!(on("rear", "333/361") == 2 && on("rear", "363 ") == 1);
    assert_eq!(on("forward", "333/361"), 0);
    // nose gear: forward, aft, forward and side load
    assert_eq!(on("forward", "499 "), 3);
    assert_eq!(on("rear", "499 "), 0);
    for case in fuselage
        .iter()
        .filter(|c| name(c.segment) == "carry_through")
    {
        let from_forward = case.title.ends_with(" [v]");
        if case.title.starts_with("Canard") || case.title.starts_with("427") {
            assert!(from_forward, "{}", case.title);
        }
        if case.title.starts_with("333/361") || case.title.starts_with("363") {
            assert!(!from_forward, "{}", case.title);
        }
    }
}

#[test]
fn varieze_routed_cases_are_in_equilibrium() {
    let built = varieze();
    let segments = &built.project.components.fuselage.as_ref().unwrap().segments;
    // forward canard cases: the canard lies inside the forward cantilever
    // (sections 0.150 ... 2.744 m), so its net load is a RUPL point load
    // at its neutral point (it loads only the cuts between it and the
    // clamp); the RULA resultant keeps the masses ahead of the free end
    // (none here: F_V = 0). Sum of the forces and of the moments about
    // the clamp of the canard part = the canard net load.
    let tail_x = built.derived.tail.unwrap().neutral_point_x_m;
    let tails = &built.loads.horizontal_tail;
    let mut checked = 0;
    for case in built
        .loads
        .fuselage
        .iter()
        .filter(|c| segments[c.segment].name == "forward" && c.title.starts_with("Canard "))
    {
        let title = case.title.trim_start_matches("Canard ");
        // the fuselage also takes mass cases that are not extreme for the
        // canard deck
        let Some(tail) = tails.iter().find(|t| t.title == title) else {
            continue;
        };
        assert_eq!(case.vertical_force_n, 0.0, "{}", case.title);
        let surface: Vec<_> = case
            .point_loads
            .iter()
            .filter(|p| p.source.starts_with("RUPL: load at its point"))
            .collect();
        assert_eq!(surface.len(), 1, "{}", case.title);
        let p = surface[0];
        assert!((p.x_m - tail_x).abs() < 1e-3, "{}", case.title);
        assert!(
            (p.vertical_force_n - tail.tail_load_n).abs() <= 0.1,
            "{}: {} vs {}",
            case.title,
            p.vertical_force_n,
            tail.tail_load_n
        );
        // moment about the clamp = canard load times its arm
        let clamp = p.clamp_x_m;
        let moment = p.vertical_force_n * (p.x_m - clamp);
        // rounding: 0.1 N of the force, 0.5 mm of the point (RUPL card)
        let tolerance = 0.1 * (tail_x - clamp).abs() + 5e-4 * tail.tail_load_n.abs();
        assert!(
            (moment - tail.tail_load_n * (tail_x - clamp)).abs() <= tolerance,
            "{}",
            case.title
        );
        checked += 1;
    }
    assert!(checked >= 1);
    // carry-through: every case from a cantilever is balanced by the
    // spar-frame reaction, the moment about the clamp frame vanishes
    for case in built
        .loads
        .fuselage
        .iter()
        .filter(|c| segments[c.segment].name == "carry_through")
    {
        let reaction = case.point_loads.last().unwrap();
        let clamp = reaction.clamp_x_m;
        let moment = case.vertical_force_n * (case.vertical_force_x_m - clamp)
            + case
                .point_loads
                .iter()
                .map(|p| p.vertical_force_n * (p.x_m - clamp))
                .sum::<f64>();
        // rounding of the forces (1 N, 0.1 N) times the levers (< 0.5 m)
        assert!(moment.abs() < 1.0, "{}: {moment}", case.title);
    }
}

/// Nose-gear case 23.499(c) on a forward cantilever without a firewall:
/// its free end is the nose, ahead of the wheel. The ground reaction is a
/// point load at the wheel; the fuselage sections ahead of the wheel carry
/// only the inertia of the masses ahead of them.
#[test]
fn nose_wheel_reaction_loads_only_the_sections_behind_the_wheel() {
    let built = varieze();
    let segments = &built.project.components.fuselage.as_ref().unwrap().segments;
    let case = built
        .loads
        .fuselage
        .iter()
        .find(|c| {
            segments[c.segment].name == "forward" && c.title == "499 Bugrad 2.25-fach + seitl."
        })
        .unwrap();
    let wheel = built
        .project
        .reference_points
        .iter()
        .find(|p| p.name == "nose_wheel")
        .unwrap();
    let first = segments[case.segment].sections.first().unwrap().x_m;
    assert!(first < wheel.x_m);
    // no mass ahead of the free end: nothing left in the resultant, which
    // would load every section
    assert_eq!(case.vertical_force_n, 0.0);
    assert_eq!(case.horizontal_force_n, 0.0);
    assert_eq!(case.torsion_moment_n_m, 0.0);
    let reaction = case
        .point_loads
        .iter()
        .find(|p| p.horizontal_force_n != 0.0)
        .unwrap();
    assert!((reaction.x_m - wheel.x_m).abs() < 1e-3);
    // hand calculation: 2.25 R_stat with the heaviest mass at the forward
    // limit, side load 70 % of it
    let main_gear = built
        .project
        .reference_points
        .iter()
        .find(|p| p.name == "main_gear")
        .unwrap();
    let cg = built.derived.cg_limits.as_ref().unwrap().at(476.0)[0];
    let vertical = 2.25 * 476.0 * G0 * (main_gear.x_m - cg) / (main_gear.x_m - wheel.x_m);
    assert!((reaction.vertical_force_n - vertical).abs() < 0.1);
    assert!((reaction.horizontal_force_n - 0.7 * vertical).abs() < 0.1);
}
