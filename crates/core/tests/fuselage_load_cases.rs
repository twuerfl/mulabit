//! The cases of the fuselage cantilevers that no surface load brings:
//! flight load factors on a cantilever without horizontal surface, landing
//! inertia ahead of the wing, nose wheel and a main gear on the fuselage.
//! Every bending moment at the clamp is a hand calculation: sum of the
//! masses times lever times n g plus the reactions times their levers.

use mulabit_core::consts::G0;
use mulabit_core::project::fuselage_mass::{line_mass, Loading};
use mulabit_core::project::loads::ResolvedFuselageCase;
use mulabit_core::project::regulation::cs23::*;
use mulabit_core::project::{self, AirplaneCategory, Built, HorizontalSurfaceRole};
use std::path::PathBuf;

/// Clamp of the forward cantilever in the formula tests [m].
const CLAMP_X_M: f64 = 2.744;
/// Agreement of the formula tests with values written with 5 digits.
const HAND_RELATIVE: f64 = 1e-4;

/// Small canard airplane in round numbers: 476 kg, canard of 9 kg at
/// x = 0.70 m, wing a.c. 3.30 m, centre of gravity 2.50 m.
fn canard_aircraft() -> Aircraft {
    Aircraft {
        category: AirplaneCategory::Utility,
        rho0: 1.225,
        wing_area_m2: 5.0,
        wing_span_m: 6.8,
        wing_mac_m: 0.76,
        pitch_surface_role: HorizontalSurfaceRole::Canard,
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

/// 7 kg ahead of the free end at x = 0.30 m.
const FREE_MASS: [PointMass; 1] = [PointMass {
    mass_kg: 7.0,
    x_m: 0.30,
}];

fn loads(ac: &Aircraft, content: CantileverContent) -> Vec<FuselageLoad> {
    cantilever_fuselage_loads(
        ac,
        content,
        &[],
        &FREE_MASS,
        &FREE_MASS,
        None,
        LANDING_INERTIA_LOAD_FACTOR,
    )
}

/// Nose-up bending moment of a load at the forward clamp [N m].
fn nose_up_n_m(load: &FuselageLoad) -> f64 {
    load.vertical_force_n * (CLAMP_X_M - load.vertical_force_x_m)
        + load.free_moments.iter().map(|m| m.nose_up_n_m).sum::<f64>()
}

fn by_title<'a>(loads: &'a [FuselageLoad], title: &str) -> &'a FuselageLoad {
    loads
        .iter()
        .find(|l| l.title == title)
        .unwrap_or_else(|| panic!("no case {title}"))
}

#[track_caller]
fn near(value: f64, hand: f64) {
    assert!(
        (value - hand).abs() <= HAND_RELATIVE * hand.abs(),
        "{value} vs {hand}"
    );
}

/// A cantilever without horizontal surface and without engine gets the
/// flight load factors. Gust at VC (hand calculation in canard.rs): Delta n =
/// 3.5875, so 1 + Delta n = 4.5875 > n+ = 4.4 and 1 - Delta n = -2.5875 <
/// n- = -1.76. 7 kg: F = -7 * 9.80665 * 4.5875 = -314.92 N and
/// +7 * 9.80665 * 2.5875 = 177.62 N. At n+ = 5 the manoeuvre governs.
#[test]
fn flight_load_factors_without_a_surface() {
    let mut ac = canard_aircraft();
    let cases = loads(&ac, CantileverContent::default());
    assert_eq!(cases.len(), 2);
    near(cases[0].vertical_force_n, -314.92);
    near(cases[1].vertical_force_n, 177.62);
    assert!(cases.iter().all(|c| c.paragraph == "23.333, 23.341"));
    assert!(cases.iter().all(|c| c.mass_case == Some(0) && !c.ground));
    ac.n_positive = 5.0;
    let cases = loads(&ac, CantileverContent::default());
    assert_eq!(cases[0].paragraph, "23.333, 23.337");
    near(cases[0].vertical_force_n, -5.0 * 7.0 * G0);
    // with the surface its own cases carry the load factor
    let content = CantileverContent {
        horizontal_surface: true,
        ..Default::default()
    };
    assert!(loads(&ac, content).is_empty());
}

/// 23.473(g) ahead of the wing: canard 9 kg at 0.70 m and 7 kg at 0.30 m,
/// n = 2.67, no lift of the canard. Clamp 2.744 m:
/// M = -2.67 * 9.80665 * (9 * 2.044 + 7 * 2.444) = -929.63 N m (nose down).
#[test]
fn landing_inertia_ahead_of_the_wing() {
    let cases = loads(
        &canard_aircraft(),
        CantileverContent {
            horizontal_surface: true,
            landing_inertia: true,
            ..Default::default()
        },
    );
    assert_eq!(cases.len(), 1);
    near(nose_up_n_m(&cases[0]), -929.63);
    // the canard loads only the cuts behind it
    let point = cases[0].surface_points[0];
    assert_eq!(point.x_m, 0.70);
    near(point.vertical_force_n, -2.67 * 9.0 * G0);
}

/// Level landing with inclined reactions, 23.479(a)(2)(i): 1000 kg, nose
/// wheel 1 m, main wheel 3 m, centre of gravity 2.6 m and 1.0 m above the
/// ground, n = 3, K = 0.25 (below 3000 lb).
/// Lift 2/3: s = (0.4 + 0.75/(3 - 2/3)) / 2 = 0.36071,
/// V = 2.33333 * 9806.65 * s = 8253.9 N, D = 0.75 * 9806.65 * s = 2653.0 N.
/// No lift: s = (0.4 + 0.25) / 2 = 0.325, V = 9561.5 N, D = 2390.4 N.
#[test]
fn nose_wheel_share_of_the_level_landing() {
    let weight = 1000.0 * G0;
    for (lift, vertical_hand, drag_hand) in [(2.0 / 3.0, 8253.9, 2653.0), (0.0, 9561.5, 2390.4)] {
        let (vertical, drag) = nose_landing_reaction_n(1000.0, 3.0, lift, [1.0, 3.0, 2.6], 1.0);
        near(vertical, vertical_hand);
        near(drag, drag_hand);
        // no moment of both wheels about the centre of gravity
        let main_vertical = (3.0 - lift) * weight - vertical;
        let moment = vertical * 1.6 - main_vertical * 0.4 - 0.25 * 3.0 * weight * 1.0;
        assert!(moment.abs() < 1e-6, "{moment}");
    }
}

fn nose_gear() -> NoseGear {
    NoseGear {
        wheel_x_m: 0.35,
        // two different heights: 0.8 m to the axis, 0.9 m to the CG
        ground_below_axis_m: 0.8,
        main_gear_x_m: 2.62,
        cg_above_ground_m: vec![0.9],
    }
}

/// Nose wheel at 0.35 m, main wheel at 2.62 m, W = 4667.97 N. Moment of
/// canard and free mass per g at the clamp: 9.80665 * (9 * 2.044 + 7 *
/// 2.444) = 348.17 N m.
///
/// 479, no lift: s = (0.12 + 0.9 * 0.25)/2.27 = 0.151982, V = 2.67 W s =
/// 1894.2 N, D = 0.25 V = 473.55 N;
/// M = 1894.2 * 2.394 - 473.55 * 0.8 - 2.67 * 348.17 = 3226.3 N m.
///
/// 479, lift 2/3 W: s = (0.12 + 0.9 * 0.6675/2.003333)/2.27 = 0.184967,
/// V = 2.003333 W s = 1729.8 N, D = 0.6675 W s = 576.35 N. Canard lift at
/// V = 256/sqrt(4.4) = 122.04 km/h, q = 703.93 Pa:
/// ((2/3) W * (-0.8) - q * 5 * 0.76 * 0.05)/(-2.6) = 1008.96 N;
/// M = 1729.8 * 2.394 - 576.35 * 0.8 + 1008.96 * 2.044 - 929.62 = 4812.8 N m:
/// more than without lift.
///
/// 499: V = 2.25 * W * 0.12/2.27 = 555.22 N, without D
/// M = 555.22 * 2.394 - 2.25 * 348.17 = 545.81 N m; (a) -0.8 V * 0.8 =
/// -355.34 N m, (b) +0.4 V * 0.8 = +177.67 N m.
#[test]
fn nose_wheel_cases_at_the_clamp() {
    let cases = loads(
        &canard_aircraft(),
        CantileverContent {
            horizontal_surface: true,
            nose_gear: Some(nose_gear()),
            ..Default::default()
        },
    );
    assert_eq!(cases.len(), 5);
    for (title, hand) in [
        ("479 Bugrad L=0 A", 3226.3),
        ("479 Bugrad L=2/3 A", 4812.8),
        ("499 Bugrad 2.25-fach + hinten", 545.81 - 355.34),
        ("499 Bugrad 2.25-fach + vorn", 545.81 + 177.67),
        ("499 Bugrad 2.25-fach + seitl.", 545.81),
    ] {
        near(nose_up_n_m(by_title(&cases, title)), hand);
    }
    let side = by_title(&cases, "499 Bugrad 2.25-fach + seitl.");
    near(side.horizontal_force_n, 0.7 * 555.22);
    near(side.torsion_moment_n_m, 0.7 * 555.22 * 0.8);
}

/// Nose wheel and main gear on the same cantilever (gear of the two tests
/// around this one): the main wheels carry the rest of the reactions, their
/// contact 2.744 - 2.60 = 0.144 m ahead of the clamp and 0.7 m below the axis.
///
/// 479, no lift: main V = 2.67 W - 1894.2 = 10569.3 N, D = 0.25 V = 2642.3 N:
/// 0.144 V - 0.7 D = -327.6 N m, together 3226.3 - 327.6 = 2898.7 N m.
/// 479, lift 2/3 W: V = 9351.5 - 1729.8 = 7621.7 N, D = 0.6675 W - 576.35 =
/// 2539.5 N: -680.1 N m, together 4132.7 N m.
/// 499: V = 2.25 W - 555.2 = 9947.7 N: +1432.5 N m on 190.47, 723.48 and
/// 545.81 N m.
#[test]
fn nose_wheel_cases_with_the_main_gear_on_the_same_cantilever() {
    let cases = loads(
        &canard_aircraft(),
        CantileverContent {
            horizontal_surface: true,
            nose_gear: Some(nose_gear()),
            main_gear: Some(main_gear()),
            ..Default::default()
        },
    );
    // hand sums of rounded parts: 0.3 N m
    for (title, hand) in [
        ("479 Bugrad L=0 A", 2898.7),
        ("479 Bugrad L=2/3 A", 4132.7),
        ("499 Bugrad 2.25-fach + hinten", 1623.0),
        ("499 Bugrad 2.25-fach + vorn", 2156.0),
        ("499 Bugrad 2.25-fach + seitl.", 1978.3),
    ] {
        let moment = nose_up_n_m(by_title(&cases, title));
        assert!((moment - hand).abs() < 0.3, "{title}: {moment} vs {hand}");
    }
    let side = by_title(&cases, "499 Bugrad 2.25-fach + seitl.");
    near(side.horizontal_force_n, 0.7 * 555.22);
    assert_eq!(side.horizontal_force_x_m, Some(0.35));
}

fn main_gear() -> FuselageMainGear {
    FuselageMainGear {
        attachment_x_m: 2.62,
        contact_x_m: 2.60,
        half_track_m: 0.55,
        ground_below_axis_m: 0.7,
    }
}

/// Main gear on the fuselage at 2.62 m (contact 2.60 m, half track 0.55 m,
/// 0.7 m below the axis). W = 4667.97 N, K = 0.25, masses 348.17 N m per g.
///
/// 479, no lift: V = 2.67 W = 12463.5 N, D = 0.25 V = 3115.9 N;
/// M = V (2.744 - 2.60) - 0.7 D - 2.67 * 348.17 = -1315.9 N m.
/// 479, lift 2/3: V = 2.003333 W = 9351.5 N, M = -1764.1 N m.
/// 481, no lift: without D: 1794.74 - 929.62 = 865.1 N m.
/// 493: V = 1.33 W = 6208.4 N, D = 0.8 V: M = 894.01 - 3476.7 - 463.07 =
/// -3045.8 N m.
/// 485: S = 0.83 W = 3874.4 N, torsion 0.7 S = 2712.1 N m.
/// 483: one side, V = 6231.7 N, n = 1.335, torsion 0.55 V = 3427.5 N m,
/// D = 1557.9 N, yawing 0.55 D = 856.9 N m, M = 897.4 - 1090.6 - 464.81 =
/// -658.0 N m.
#[test]
fn main_gear_on_the_fuselage_at_the_clamp() {
    let cases = loads(
        &canard_aircraft(),
        CantileverContent {
            horizontal_surface: true,
            main_gear: Some(main_gear()),
            ..Default::default()
        },
    );
    // hand sums of rounded parts: 0.3 N m
    for (title, hand) in [
        ("Hauptfwk A 479 eben L=0", -1315.9),
        ("Hauptfwk A 479 eben L=2/3", -1764.1),
        ("Hauptfwk A 481 Heck L=0", 865.1),
        ("Hauptfwk A 493 Bremsen", -3045.8),
        ("483 Hauptrad einseitig A", -658.0),
    ] {
        let moment = nose_up_n_m(by_title(&cases, title));
        assert!((moment - hand).abs() < 0.3, "{title}: {moment} vs {hand}");
    }
    assert_eq!(cases.len(), 7);
    let side = by_title(&cases, "485 Hauptfwk Seite A");
    near(side.horizontal_force_n, 3874.4);
    near(side.torsion_moment_n_m, 2712.1);
    let one = by_title(&cases, "483 Hauptrad einseitig A");
    near(one.torsion_moment_n_m, 3427.5);
    near(one.free_moments[0].yawing_n_m, 856.9);
    near(one.inertia_load_factor, 1.335);
}

fn example(path: &str) -> Built {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    project::load(&root.join(path)).unwrap()
}

fn case<'a>(built: &'a Built, segment: &str, title: &str) -> &'a ResolvedFuselageCase {
    let segments = &built.project.components.fuselage.as_ref().unwrap().segments;
    built
        .loads
        .fuselage
        .iter()
        .find(|c| segments[c.segment].name == segment && c.title.starts_with(title))
        .unwrap_or_else(|| panic!("{segment}: no case {title}"))
}

/// Sum F (x - x_clamp) of what the deck puts on the clamp cut [N m].
fn deck_moment(case: &ResolvedFuselageCase, clamp: f64) -> f64 {
    case.vertical_force_n * (case.vertical_force_x_m - clamp)
        + case
            .point_loads
            .iter()
            .map(|p| p.vertical_force_n * (p.x_m - clamp))
            .sum::<f64>()
}

/// A station beyond every fuselage [m].
const FAR_M: f64 = 1e3;

/// Decks of the examples: the clamp moment is -n g sum m (x - x_clamp) of
/// all fuselage masses on the free side (rows of the mass breakdown), of the
/// canard and the reactions of the wheels, written out here from the
/// project data.
#[test]
fn clamp_moment_of_the_example_decks() {
    for file in [
        "starship/STARSHIP_PROJECT.json",
        "varieze/VARIEZE_PROJECT.json",
    ] {
        let built = example(file);
        let segments = &built.project.components.fuselage.as_ref().unwrap().segments;
        let clamp_of = |name: &str| {
            let s = segments.iter().find(|s| s.name == name).unwrap();
            let forward = name == "forward";
            let cut = if forward {
                s.sections.last()
            } else {
                s.sections.first()
            };
            cut.unwrap().x_m
        };
        let masses = |loading, ground, name: &str| -> f64 {
            let clamp = clamp_of(name);
            let mass = line_mass(&built.project, &built.derived, loading, ground).unwrap();
            // one interval from the clamp to far beyond the free end
            let (cuts, forward) = if name == "forward" {
                ([-FAR_M, clamp], true)
            } else {
                ([clamp, FAR_M], false)
            };
            mass.lumps(&cuts, forward)
                .iter()
                .map(|l| l.mass_kg * (l.x_m - clamp))
                .sum()
        };
        let tail = built.project.components.horizontal_tail.as_ref().unwrap();
        // with the mass balances of its control surfaces, both sides
        let balances = tail.control_surfaces.iter().filter_map(|c| c.mass_balance);
        let canard_kg = tail.mass_kg + 2.0 * balances.map(|b| b.mass_kg).sum::<f64>();
        let canard =
            canard_kg * (built.derived.tail.unwrap().neutral_point_x_m - clamp_of("forward"));
        // rounding of the deck: 1 mm of a station; `scale`: the largest part
        // of the sum
        let agree = |deck: f64, hand: f64, scale: f64, what: &str| {
            assert!(
                (deck - hand).abs() < 1e-3 * scale,
                "{file} {what}: {deck} vs {hand}"
            );
        };
        // landing without canard lift, largest loading
        let hand = -2.67 * G0 * (masses(Loading::Largest, true, "forward") + canard);
        assert!(hand > 0.0);
        agree(
            deck_moment(case(&built, "forward", "473 "), clamp_of("forward")),
            hand,
            hand,
            "473 forward",
        );
        // gust on the rear cantilever, with the masses of its mass case
        let rear = case(&built, "rear", "341 Boe n=+");
        let (n, m) = rear.title["341 Boe n=".len()..]
            .split_once(" Massen ")
            .unwrap();
        let m = built
            .project
            .mass_cases
            .iter()
            .position(|c| c.name == m)
            .unwrap();
        let hand = -n.parse::<f64>().unwrap() * G0 * masses(Loading::Case(m), false, "rear");
        agree(
            deck_moment(rear, clamp_of("rear")),
            hand,
            hand.abs(),
            "341 rear",
        );
        // nose wheel of the level landing without lift
        let landing = case(&built, "forward", "479 Bugrad L=0 ");
        let m = built
            .project
            .mass_cases
            .iter()
            .position(|c| landing.title.ends_with(&format!(" {}", c.name)))
            .unwrap();
        let point = |name: &str| {
            let points = &built.project.reference_points;
            let p = points.iter().find(|p| p.name == name).unwrap();
            (p.x_m, p.z_m)
        };
        let ((nose_x, ground_z), (main_x, _)) = (point("nose_wheel"), point("main_gear"));
        let mass_kg = built.project.mass_cases[m].mass_kg;
        let cg_x = built.derived.cg_limits.as_ref().unwrap().at(mass_kg)[0];
        let cg_z = built.derived.mass_breakdown.as_ref().unwrap().cases[m]
            .cg_m
            .unwrap()[2];
        let k = landing_drag_factor(mass_kg);
        let share = (main_x - cg_x + (cg_z - ground_z) * k) / (main_x - nose_x);
        let vertical = 2.67 * mass_kg * G0 * share;
        let fuselage = built.project.components.fuselage.as_ref().unwrap();
        let axis_z = |x| fuselage.height_at(x).unwrap().axis_z_m;
        // the deck counts nose up negative: sum F (x - x_clamp)
        // the main gear of the VariEze (item and contact at the same x) is on
        // the forward cantilever too and carries the rest
        let main_part = if file.starts_with("varieze") {
            let main = 2.67 * mass_kg * G0 - vertical;
            main * (main_x - clamp_of("forward")) + k * main * (axis_z(main_x) - ground_z)
        } else {
            0.0
        };
        let hand = vertical * (nose_x - clamp_of("forward"))
            + k * vertical * (axis_z(nose_x) - ground_z)
            + main_part
            - 2.67 * G0 * (masses(Loading::Case(m), true, "forward") + canard);
        agree(
            deck_moment(landing, clamp_of("forward")),
            hand,
            vertical * (clamp_of("forward") - nose_x),
            "479 nose wheel",
        );
    }
}

/// Without the mass item of a main gear on the fuselage the program says
/// that its landing loads are missing.
#[test]
fn missing_main_gear_is_reported() {
    let built = example("varieze/VARIEZE_PROJECT.json");
    let found = |built: &Built| {
        built.diagnostics.iter().any(|d| {
            d.check == "landing_gear_loads" && d.severity == project::checks::CheckSeverity::Warning
        })
    };
    assert!(!found(&built));
    let mut project = built.project.clone();
    let regulation = project.load_cases.regulation.as_mut().unwrap();
    regulation.nose_gear.as_mut().unwrap().main_gear_mass = None;
    let without = project::build(&project, "x").unwrap();
    assert!(found(&without));
    assert!(!without
        .loads
        .fuselage
        .iter()
        .any(|c| c.title.starts_with("Hauptfwk")));
}

/// The unsymmetrical tail cases and the lateral conditions of a V-tail are
/// chosen with the masses of their own loading, not by the tail load alone.
///
/// Legacy, 23.427: the largest tail load belongs to the checked manoeuvre
/// 423a, which starts at n = 1. At n+ = 4.4 the tail load is smaller but also
/// downward, so the shear force at the clamp exceeds the inertia of the
/// fuselage masses alone, 4.4 g sum m (about 6.3 kN against 5.4 kN of 423a).
///
/// V-tail, 23.443: mass case A gives the larger torsion (larger panel load),
/// mass case B with its forward centre of gravity the larger bending moment:
/// neither covers the other.
#[test]
fn lateral_cases_chosen_at_the_sections() {
    let legacy = example("legacy/LEGACY_PROJECT.json");
    let clamp_of = |built: &Built| {
        let segments = &built.project.components.fuselage.as_ref().unwrap().segments;
        let rear = segments.iter().find(|s| s.name == "rear").unwrap();
        rear.sections.first().unwrap().x_m
    };
    let clamp = clamp_of(&legacy);
    let loading = Loading::Case(0);
    let mass = line_mass(&legacy.project, &legacy.derived, loading, false).unwrap();
    // baggage and shell between the clamp and the free end
    let mass_kg: f64 = mass
        .lumps(&[clamp, FAR_M], false)
        .iter()
        .map(|l| l.mass_kg)
        .sum();
    let segments = &legacy
        .project
        .components
        .fuselage
        .as_ref()
        .unwrap()
        .segments;
    let largest = legacy
        .loads
        .fuselage
        .iter()
        .filter(|c| segments[c.segment].name == "rear" && c.title.starts_with("427(b)"))
        .map(|c| {
            -c.vertical_force_n
                - c.point_loads
                    .iter()
                    .map(|p| p.vertical_force_n)
                    .sum::<f64>()
        })
        .fold(0.0, f64::max);
    let inertia = 4.4 * G0 * mass_kg;
    assert!(largest > inertia, "{largest} vs {inertia}");

    let v_tail = example("vtail4/VTAIL4_PROJECT.json");
    let clamp = clamp_of(&v_tail);
    let a = case(&v_tail, "rear", "VLW 443+ Boe VC A");
    let b = case(&v_tail, "rear", "VLW 443+ Boe VC B");
    let bending = |c: &ResolvedFuselageCase| {
        let side = c.horizontal_force_n * (c.horizontal_force_x_m.unwrap() - clamp);
        deck_moment(c, clamp).hypot(side)
    };
    assert!(a.torsion_moment_n_m > b.torsion_moment_n_m);
    assert!(bending(b) > bending(a));
}
