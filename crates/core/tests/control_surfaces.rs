//! Control surfaces of the Legacy project (`project::control`,
//! docs/PROJECT.md "Control surfaces"): CS-23 surface loads against hand
//! calculations, equilibrium of the beam on two hinges, reactions fed
//! back to the parent, section analysis with margins, and the geometry
//! checks.

use mulabit_core::consts::{DEG_TO_RAD, G0, KMH_PER_MS};
use mulabit_core::project::control::SurfaceResult;
use mulabit_core::project::regulation::cs23_controls::{
    flap_normal_force_coefficient, SurfaceKindCode, HINGE_PARALLEL_FACTOR_VERTICAL, N_PER_LBF,
    PRESSURE_CENTER_CHORD_FRACTION,
};
use mulabit_core::project::{self, checks::CheckSeverity, Built, Project};
use mulabit_core::tolerance::ROUNDING_NOISE;
use std::path::PathBuf;

/// Relative difference of a computed dynamic pressure from the hand value
/// with the rounded sea-level density 1.225 kg/m^3 [-]: the program uses
/// the ISA density (ISO 2533), the hand value its 4-digit rounding; 1e-3
/// covers that and still catches a wrong speed (1 % in q = 0.5 % in V).
const ISA_DENSITY_ROUNDING: f64 = 1e-3;

/// Relative tolerance of the hand calculations [-]: the beam integrates
/// the chord-proportional load with the midpoint rule on 5 mm strips
/// (second-order error ~1e-6 for the linear chords here) and the
/// thin-airfoil series is truncated (< 1e-4).
const HAND_TOLERANCE: f64 = 1e-4;
/// Tolerance of force and moment equilibrium [N, N m] (sums of a few
/// hundred strip resultants).
const EQUILIBRIUM_TOLERANCE: f64 = 1e-6;
/// Half the 0.01 deg resolution of the elevator angle of the tail cases
/// (`regulation::ELEVATOR_DECIMALS`); the surface uses the unrounded
/// angle [deg].
const ELEVATOR_CARD_ROUNDING_DEG: f64 = 0.005 + 1e-9;

fn project_file(name: &str) -> Project {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/legacy")
        .join(name);
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

fn built(project: &Project) -> Built {
    project::build(project, "LEGACY_PROJECT.json").unwrap()
}

fn surface<'a>(built: &'a Built, name: &str) -> &'a SurfaceResult {
    built.surfaces.iter().find(|s| s.name == name).unwrap()
}

#[test]
fn legacy_surfaces_cases_and_equilibrium() {
    let built = built(&project_file("LEGACY_PROJECT.json"));
    let names: Vec<&str> = built.surfaces.iter().map(|s| s.name.as_str()).collect();
    assert_eq!(names, ["flap", "aileron", "elevator", "rudder"]);
    let kinds: Vec<SurfaceKindCode> = built.surfaces.iter().map(|s| s.kind).collect();
    assert_eq!(
        kinds,
        [
            SurfaceKindCode::Flap,
            SurfaceKindCode::Aileron,
            SurfaceKindCode::Elevator,
            SurfaceKindCode::Rudder
        ]
    );
    // cases per surface: aileron 2 masses x (3 neutral + 2 x 3 rolling)
    // + 23.393; elevator: every HT case + 23.393; flap 2 x 4 + 1 and the
    // slipstream cases 23.345(d)(1), (d)(2) per mass case; rudder
    // 2 full deflections, the same with the 22.5 deg overswing sideslip
    // against them (23.441(a)(2)), 15 deg sideslip, fin gust, 23.393
    let count = |n: &str| surface(&built, n).cases.len();
    assert_eq!(count("aileron"), 19);
    assert_eq!(count("elevator"), built.loads.horizontal_tail.len() + 1);
    // (flap: and 2 x 6 turned up in fast flight)
    assert_eq!(count("flap"), 25);
    assert_eq!(count("rudder"), 7);
    for c in surface(&built, "rudder")
        .cases
        .iter()
        .filter(|c| c.case.paragraph == "23.441(a)(2)")
    {
        // the overswing loads the fin against the rudder deflection
        assert!((c.case.alpha_deg.abs() - 22.5).abs() < 1e-9);
        assert!(c.case.alpha_deg * c.case.deflection_deg < 0.0);
    }
    for s in &built.surfaces {
        for c in &s.cases {
            // force equilibrium: hinges carry air load and inertia
            let sum = c.hinge_reactions_n[0] + c.hinge_reactions_n[1] + c.air_load_n + c.inertia_n;
            assert!(
                sum.abs() < EQUILIBRIUM_TOLERANCE,
                "{} {}: {sum}",
                s.name,
                c.case.title
            );
            // free ends: Q = M = T = 0
            for p in [c.diagram.first().unwrap(), c.diagram.last().unwrap()] {
                assert!(p.shear_n.abs() < EQUILIBRIUM_TOLERANCE);
                assert!(p.bending_n_m.abs() < EQUILIBRIUM_TOLERANCE);
                assert!(p.torsion_n_m.abs() < EQUILIBRIUM_TOLERANCE);
            }
        }
        // actuator defaults to the inner hinge: the feedback at hinge 1
        // carries the actuator, the reaction on the parent is -R
        assert_eq!(s.actuator_y_m, s.hinge_y_m[0]);
        for (k, c) in s.cases.iter().enumerate() {
            let inner = &s.feedback[2 * k];
            let outer = &s.feedback[2 * k + 1];
            assert_eq!(inner.case, c.case.title);
            assert_eq!(inner.normal_force_n, -c.hinge_reactions_n[0]);
            assert_eq!(outer.normal_force_n, -c.hinge_reactions_n[1]);
            assert_eq!(inner.actuator_moment_n_m, Some(c.hinge_moment_n_m));
            assert_eq!(outer.actuator_moment_n_m, None);
            assert_eq!(inner.actuator_force_n, c.actuator_force_n);
        }
    }
    // global hinge points lie on the hinge line of the parent
    let aileron = surface(&built, "aileron");
    let wing = &built.derived.wing;
    let expected = wing.global_point(2.57, 0.75, 0.0);
    assert_eq!(aileron.hinge_global_m[0], expected);
}

/// Rudder, 23.441(a)(1) full deflection at VA without sideslip: no
/// inertia normal to the fin, so the air load is the whole hinge load.
/// Hand calculation with the trapezoidal fin (rudder 35 % of the chord):
/// N = q c_n INT c_f dh, H = q c_n / 4 INT c_f^2 dh.
#[test]
fn rudder_full_deflection_against_hand_calculation() {
    let project = project_file("LEGACY_PROJECT.json");
    let built = built(&project);
    let fin = project.components.vertical_tail.as_ref().unwrap();
    let rudder = surface(&built, "rudder");
    let case = rudder
        .cases
        .iter()
        .find(|c| c.case.title == "441 VA Seitenruder voll ab")
        .unwrap();
    let va = project
        .mass_cases
        .iter()
        .map(|m| m.speeds_kmh["VA"])
        .fold(0.0, f64::max);
    let q = 0.5 * 1.225 * (va / KMH_PER_MS).powi(2);
    assert!((case.case.dynamic_pressure_pa / q - 1.0).abs() < ISA_DENSITY_ROUNDING);
    let q = case.case.dynamic_pressure_pa;
    let c_n = flap_normal_force_coefficient(0.35, 0.0, 25.0 * DEG_TO_RAD);
    assert_eq!(case.case.normal_force_coefficient, c_n);
    let (a, b) = (0.35 * fin.root_chord_m, 0.35 * fin.tip_chord_m);
    let h = fin.height_m;
    let area = 0.5 * (a + b) * h;
    let int_c2 = h / 3.0 * (a * a + a * b + b * b);
    let load = q * c_n * area;
    let moment = q * c_n * PRESSURE_CENTER_CHORD_FRACTION * int_c2;
    assert!((case.air_load_n / load - 1.0).abs() < HAND_TOLERANCE);
    assert!((case.hinge_moment_n_m / moment - 1.0).abs() < HAND_TOLERANCE);
    assert_eq!(case.inertia_n, 0.0);
    // lever rule for the hinges: R2 = -N (y_c - y1)/(y2 - y1), y_c the
    // centroid of the trapezoid c_f(h)
    let y_c = h / 3.0 * (a + 2.0 * b) / (a + b);
    let [y1, y2] = rudder.hinge_y_m[..] else {
        panic!("two hinges");
    };
    let r2 = -load * (y_c - y1) / (y2 - y1);
    assert!((case.hinge_reactions_n[1] / r2 - 1.0).abs() < HAND_TOLERANCE);
    // 23.393: K W parallel to the hinge line, vertical surface K = 24
    let parallel = rudder.cases.last().unwrap();
    assert!(
        (parallel.case.hinge_parallel_n - HINGE_PARALLEL_FACTOR_VERTICAL * 2.0 * G0).abs()
            < ROUNDING_NOISE
    );
    // control system: 1.25 |H| below the pedal force maximum 200 lbf x 0.18 m
    let system = rudder.control_system.as_ref().unwrap();
    let h_max = rudder.max_hinge_moment().unwrap().0.abs();
    assert!((system.design_hinge_moment_n_m - 1.25 * h_max).abs() < ROUNDING_NOISE);
    assert!(
        (system.actuator_force_n.unwrap() - system.design_hinge_moment_n_m / 0.05).abs()
            < ROUNDING_NOISE
    );
    // 23.399 dual pedals (Legacy assumption): F_395 = H / 0.18 m;
    // (a) max(0.75 F_395, 150 lbf), (b) 2 x 0.75 F_395 on the surface drive
    let dual = system.dual_controls.unwrap();
    let f395 = system.design_hinge_moment_n_m / 0.18;
    let min = 150.0 * N_PER_LBF;
    assert!((dual.opposing_pilot_force_n - (0.75 * f395).max(min)).abs() < ROUNDING_NOISE);
    assert_eq!(dual.opposing_minimum_governs, min > 0.75 * f395);
    assert!(
        (dual.same_direction_hinge_moment_n_m - 1.5 * system.design_hinge_moment_n_m).abs()
            < ROUNDING_NOISE
    );
    assert!(
        (system.dual_actuator_force_n.unwrap() - dual.same_direction_hinge_moment_n_m / 0.05).abs()
            < ROUNDING_NOISE
    );
    // a single control: no dual loads
    let mut p = project_file("LEGACY_PROJECT.json");
    for fin in p.components.vertical_tail.iter_mut() {
        for s in fin.control_surfaces.iter_mut() {
            s.pilot_control.as_mut().unwrap().dual = false;
        }
    }
    let single = self::built(&p);
    let system = surface(&single, "rudder").control_system.as_ref().unwrap();
    assert!(system.dual_controls.is_none() && system.dual_actuator_force_n.is_none());
}

/// Elevator, every horizontal-tail case: the tail angle follows from the
/// generated tail lift, the deflection from tau delta / tau.
#[test]
fn elevator_cases_follow_the_tail_cases() {
    let built = built(&project_file("LEGACY_PROJECT.json"));
    let elevator = surface(&built, "elevator");
    let report = built.loads.report.as_ref().unwrap();
    for (case, tail) in elevator.cases.iter().zip(&built.loads.horizontal_tail) {
        assert_eq!(case.case.title, tail.title);
        let tau = mulabit_core::project::regulation::cs23_controls::flap_effectiveness(0.33);
        assert!(
            (case.case.deflection_deg * tau - tail.elevator_effective_deg).abs()
                <= ELEVATOR_CARD_ROUNDING_DEG
        );
        assert!(case.case.speed_kmh > 0.0);
    }
    assert!(report.aero.tail_lift_slope_per_rad > 0.0);
    // the mass balance (0.5 kg, 8 cm ahead) gives a static balance
    assert!(elevator.static_balance_pct.unwrap() > 0.0);
}

#[test]
fn legacy_section_analysis_margins() {
    let built = built(&project_file("LEGACY_PROJECT.json"));
    for name in ["flap", "aileron", "elevator", "rudder"] {
        let s = surface(&built, name);
        assert!(!s.stations.is_empty());
        for station in &s.stations {
            assert!(station.error.is_none(), "{name}: {station:?}");
            let rf = station.reserve_factor.unwrap();
            assert!(rf > 1.0, "{name}: {station:?}");
            assert_eq!(station.margin, Some(rf));
        }
        assert!(s.min_reserve_factor().unwrap() > 1.0);
    }
    // explicit load cases: no surface loads, an info says so
    let explicit = built_explicit();
    assert!(explicit.surfaces.is_empty());
    assert!(explicit
        .diagnostics
        .iter()
        .any(|d| d.check == "control_surface_loads" && d.severity == CheckSeverity::Info));
}

/// Flap slipstream (CS 23.345(d)), Legacy: the take-off case against an
/// independent momentum-theory evaluation, the piecewise air load against
/// q c_n (A + (q_s/q - 1) A_inside), and the run without propeller input:
/// the other cases unchanged, an info note instead.
#[test]
fn legacy_flap_slipstream() {
    let base = project_file("LEGACY_PROJECT.json");
    let with = built(&base);
    let flap = surface(&with, "flap");
    let slip: Vec<_> = flap
        .cases
        .iter()
        .filter(|c| c.case.slipstream.is_some())
        .collect();
    assert_eq!(slip.len(), 4);
    // sea-level density of the generator (ISA, EAS)
    let rho = mulabit_core::consts::isa_density(0.0);
    let radius = 0.5 * 1.829;
    let area = std::f64::consts::PI * radius * radius;
    for c in &slip {
        let r = c.case.slipstream.as_ref().unwrap();
        let v = c.case.speed_kmh / KMH_PER_MS;
        // ideal disc: T = 2 rho A v_i (V + v_i) and P = T (V + v_i)
        let v_i = r.disc_induced_velocity_m_per_s;
        let t = 2.0 * rho * area * v_i * (v + v_i);
        assert!((t / r.thrust_n - 1.0).abs() < 1e-9, "{t} {}", r.thrust_n);
        assert!((r.thrust_n * (v + v_i) / (r.power_kw * 1e3) - 1.0).abs() < 1e-9);
        let power_fraction = if c.case.paragraph.starts_with("23.345(d)(1)") {
            0.75
        } else {
            1.0
        };
        assert!((r.power_kw - power_fraction * 231.167).abs() < 1e-9);
        // contracted radius: continuity between disc and flap
        let v_d = v * r.velocity_ratio - v;
        assert!(
            ((radius * radius * (v + v_i)) / (r.radius_m * r.radius_m * (v + v_d)) - 1.0).abs()
                < 1e-12
        );
        // the low wing (z = -0.3 m + dihedral) cuts the circle about z = 0
        let [a, b] = r.overlap_m.unwrap();
        assert_eq!(a, 0.6);
        let z = with.derived.wing.global_point(b, 0.75, 0.0)[2];
        assert!((b * b + z * z - r.radius_m * r.radius_m).abs() < 1e-9);
        // piecewise air load
        let chord = |y: f64| 0.25 * with.derived.wing.chord_at(y).0;
        let n = 20_000;
        let inside: f64 = (0..n)
            .map(|k| {
                let y = a + (b - a) * (k as f64 + 0.5) / n as f64;
                chord(y) * (b - a) / n as f64
            })
            .sum();
        let pressure = c.case.dynamic_pressure_pa * c.case.normal_force_coefficient;
        let expected = pressure * (flap.area_m2 + (r.dynamic_pressure_ratio - 1.0) * inside);
        assert!((c.air_load_n / expected - 1.0).abs() < HAND_TOLERANCE);
    }
    // slipstream raises the hinge reaction of the head-on gust case
    let gust = |p: &str| {
        flap.cases
            .iter()
            .find(|c| c.case.mass_case.as_deref() == Some("B") && c.case.paragraph.starts_with(p))
            .unwrap()
    };
    let free = gust("23.345(d)(1) ohne");
    let with_slip = gust("23.345(d)(1), ");
    assert!(with_slip.hinge_reactions_n[0].abs() > free.hinge_reactions_n[0].abs());
    assert!(with.diagnostics.iter().any(|d| d.check == "flap_slipstream"
        && d.severity == CheckSeverity::Info
        && d.message.contains("q_s/q")));
    // a separate take-off power acts in (d)(2) only; (d)(1) keeps 75 %
    // of the maximum continuous power
    let mut p = base.clone();
    p.load_cases
        .regulation
        .as_mut()
        .unwrap()
        .engine
        .as_mut()
        .unwrap()
        .takeoff_power_kw = Some(260.0);
    let raised = built(&p);
    for c in surface(&raised, "flap")
        .cases
        .iter()
        .filter_map(|c| c.case.slipstream.as_ref().map(|r| (c, r)))
    {
        let expected = if c.0.case.paragraph.starts_with("23.345(d)(1)") {
            0.75 * 231.167
        } else {
            260.0
        };
        assert!((c.1.power_kw - expected).abs() < 1e-9);
    }
    // without propeller input: no slipstream cases, the others identical
    let mut p = base.clone();
    p.load_cases
        .regulation
        .as_mut()
        .unwrap()
        .engine
        .as_mut()
        .unwrap()
        .propeller = None;
    let without = built(&p);
    let plain = surface(&without, "flap");
    assert_eq!(plain.cases.len(), 21);
    let kept: Vec<_> = flap
        .cases
        .iter()
        .filter(|c| c.case.slipstream.is_none())
        .collect();
    assert_eq!(kept.len(), plain.cases.len());
    for (x, y) in kept.iter().zip(&plain.cases) {
        assert_eq!(*x, y);
    }
    for name in ["aileron", "elevator", "rudder"] {
        assert_eq!(surface(&with, name).cases, surface(&without, name).cases);
    }
    assert!(without
        .diagnostics
        .iter()
        .any(|d| d.check == "flap_slipstream"
            && d.severity == CheckSeverity::Info
            && d.message.contains("kein Propeller")));
}

/// Legacy flap structure (assumption of the example, SOURCES.md): every
/// station has a finite RF over all 25 flap cases, the flap turned
/// up in fast flight governs, both flap zones are checked for
/// buckling against ultimate (sandwich), and a structure-less flap keeps
/// its loads but has no stations.
#[test]
fn legacy_flap_structure() {
    use mulabit_core::aero::cards::RunOptions;
    use mulabit_core::project::buckling::Criterion;
    use mulabit_core::project::summary;
    let base = project_file("LEGACY_PROJECT.json");
    let with = built(&base);
    let flap = surface(&with, "flap");
    assert_eq!(flap.cases.len(), 25);
    assert_eq!(flap.stations.len(), flap.sections.len());
    let reasons: Vec<&str> = flap.stations.iter().map(|s| s.reason.as_str()).collect();
    assert!(reasons.contains(&"Scharnier innen") && reasons.contains(&"Scharnier außen"));
    for station in &flap.stations {
        assert!(station.error.is_none(), "{station:?}");
        assert!(station.reserve_factor.unwrap().is_finite());
    }
    let rf = flap.min_reserve_factor().unwrap();
    assert!(rf.is_finite() && rf > 1.0, "{rf}");
    let governing = flap.governing_station().unwrap();
    assert_eq!(governing.reason, "max. Feldmoment");
    let case = governing.governing_case.as_deref().unwrap();
    let paragraph = &flap
        .cases
        .iter()
        .find(|c| c.case.title == case)
        .unwrap()
        .case;
    // turned up by 10 deg at VD it carries more than deflected in the
    // slipstream at VF
    assert!(case.contains("Klappe hoch VD"), "{case}");
    assert!(paragraph.deflection_deg < 0.0, "{case}");
    assert!(
        with.diagnostics
            .iter()
            .any(|d| d.check == "surface_strength"
                && d.message.starts_with("Ruder flap: kleinste RF"))
    );
    // buckling: sandwich against ultimate (both flap zones), solid against
    // limit (hinge spar of the aileron), finite RF
    let options = RunOptions {
        params: project::params(&with.project),
        ..Default::default()
    };
    let runs = summary::run_decks(&with, &options);
    let report = project::buckling::evaluate(&with, &runs);
    for (surface, zone, criterion) in [
        ("wing/flap", "skin", Criterion::Ultimate),
        ("wing/flap", "hinge_spar", Criterion::Ultimate),
        ("wing/aileron", "hinge_spar", Criterion::Limit),
    ] {
        let z = report
            .zones
            .iter()
            .find(|z| z.component == surface && z.zone == zone)
            .unwrap_or_else(|| panic!("{zone}"));
        assert!(z.panel_count > 0, "{zone}");
        assert_eq!(z.criterion, criterion, "{zone}");
        assert!(z.margin.unwrap().is_finite(), "{zone}");
    }
    // without structure: loads and reactions only
    let mut bare = base.clone();
    let wing_flap = bare
        .components
        .wing
        .control_surfaces
        .iter_mut()
        .find(|s| s.name == "flap")
        .unwrap();
    wing_flap.section = None;
    wing_flap.layup_zones.clear();
    let without = built(&bare);
    let plain = surface(&without, "flap");
    assert!(plain.stations.is_empty());
    assert_eq!(plain.cases, flap.cases);
    assert!(without
        .diagnostics
        .iter()
        .any(|d| d.check == "surface_strength" && d.message.contains("keine Struktur")));
}

fn built_explicit() -> Built {
    built(&project_file("LEGACY_PROJECT_EXPLICIT.json"))
}

fn diagnostics(project: &Project) -> Vec<(CheckSeverity, String)> {
    let derived = project::derive::derive(project, 0.25);
    project::checks::check(project, &derived, None)
        .into_iter()
        .map(|d| (d.severity, d.check))
        .collect()
}

fn has(list: &[(CheckSeverity, String)], severity: CheckSeverity, check: &str) -> bool {
    list.iter().any(|(s, c)| *s == severity && c == check)
}

fn wing_surface<'a>(p: &'a mut Project, name: &str) -> &'a mut project::ControlSurface {
    p.components
        .wing
        .control_surfaces
        .iter_mut()
        .find(|s| s.name == name)
        .unwrap()
}

#[test]
fn control_surface_checks() {
    let base = project_file("LEGACY_PROJECT.json");
    let clean = diagnostics(&base);
    for check in [
        "hinges",
        "hinge_range",
        "actuator_range",
        "hinge_behind_web",
        "surface_overlap",
    ] {
        assert!(!has(&clean, CheckSeverity::Error, check), "{check}");
    }
    assert!(!has(&clean, CheckSeverity::Info, "hinge_overhang"));
    // three hinges are fine; two at one station, a single one, a mixture
    // with a track and a rotational stiffness of a hinge are not
    let hinge = |y_m: f64| project::Hinge {
        y_m,
        ..Default::default()
    };
    let hinge_error = |hinges: &[project::Hinge]| {
        let mut p = base.clone();
        wing_surface(&mut p, "aileron").hinges = hinges.to_vec();
        has(&diagnostics(&p), CheckSeverity::Error, "hinges")
    };
    assert!(!hinge_error(&[hinge(2.57), hinge(3.0), hinge(3.38)]));
    assert!(hinge_error(&[hinge(2.57), hinge(3.38), hinge(3.38)]));
    assert!(hinge_error(&[hinge(2.57)]));
    let track = project::Hinge {
        support: project::SupportKind::Track,
        ..hinge(3.38)
    };
    assert!(hinge_error(&[hinge(2.57), track]));
    let stiff = project::Hinge {
        rotation_stiffness_n_m_per_rad: Some(1.0e4),
        ..hinge(3.38)
    };
    assert!(hinge_error(&[hinge(2.57), stiff]));
    // hinge outside the surface, hinge at the end (info), actuator outside
    let mut p = base.clone();
    let aileron = wing_surface(&mut p, "aileron");
    aileron.hinges[1].y_m = 3.7;
    aileron.hinges[0].y_m = 2.3;
    aileron.actuator = Some(project::Actuator {
        y_m: Some(2.0),
        horn_arm_m: Some(0.03),
    });
    let d = diagnostics(&p);
    assert!(has(&d, CheckSeverity::Error, "hinge_range"));
    assert!(has(&d, CheckSeverity::Info, "hinge_overhang"));
    assert!(has(&d, CheckSeverity::Error, "actuator_range"));
    // overlapping surfaces
    let mut p = base.clone();
    let flap = wing_surface(&mut p, "flap");
    flap.y_end_m = 2.5;
    assert!(has(
        &diagnostics(&p),
        CheckSeverity::Error,
        "surface_overlap"
    ));
    // hinge line ahead of the rear web (72 %): chord 30 % -> hinge at 70 %
    let mut p = base.clone();
    let flap = wing_surface(&mut p, "flap");
    flap.chord_pct = Some(30.0);
    assert!(has(
        &diagnostics(&p),
        CheckSeverity::Error,
        "hinge_behind_web"
    ));
    // the parent is the horizontal tail: same checks there
    let mut p = base.clone();
    p.components
        .horizontal_tail
        .as_mut()
        .unwrap()
        .control_surfaces[0]
        .hinges
        .clear();
    assert!(has(&diagnostics(&p), CheckSeverity::Warning, "hinges"));
}

/// Cut loads (Q, M) at y of a set of point loads outboard of y.
fn cut(points: &[(f64, f64)], y: f64) -> (f64, f64) {
    points
        .iter()
        .filter(|(yp, _)| *yp > y)
        .fold((0.0, 0.0), |(q, m), (yp, f)| (q + f, m + f * (yp - y)))
}

#[test]
fn transfer_set_keeps_the_cuts_at_the_boundaries() {
    use mulabit_core::project::control::{beam::Element, transfer_loads};
    // a distributed load on 1 .. 2 m changing sign, hinge reactions and an
    // actuator moment; the set (negated) is lumped between the boundaries
    let mut elements: Vec<Element> = (0..100)
        .map(|k| {
            let y = 1.0 + 0.01 * (k as f64 + 0.5);
            Element {
                y_m: y,
                force_n: 10.0 * (y - 1.3),
                moment_n_m: 0.1,
            }
        })
        .collect();
    elements.push(Element {
        y_m: 1.1,
        force_n: -3.0,
        moment_n_m: 0.0,
    });
    elements.push(Element {
        y_m: 1.9,
        force_n: -1.5,
        moment_n_m: -10.0,
    });
    let boundaries = [1.0, 1.1, 1.2, 1.4, 1.6, 1.9, 2.0];
    let lumped = transfer_loads(&elements, &boundaries);
    let exact: Vec<(f64, f64)> = elements.iter().map(|e| (e.y_m, -e.force_n)).collect();
    let points: Vec<(f64, f64)> = lumped.iter().map(|p| (p.y_m, p.force_n)).collect();
    for &y in &boundaries {
        let (q, m) = cut(&points, y + 1e-12);
        let (q_exact, m_exact) = cut(&exact, y + 1e-12);
        assert!((q - q_exact).abs() < EQUILIBRIUM_TOLERANCE, "Q at {y}");
        assert!((m - m_exact).abs() < EQUILIBRIUM_TOLERANCE, "M at {y}");
    }
    let torque: f64 = lumped.iter().map(|p| p.moment_n_m).sum();
    let torque_exact: f64 = elements.iter().map(|e| -e.moment_n_m).sum();
    assert!((torque - torque_exact).abs() < EQUILIBRIUM_TOLERANCE);
    // the interval 1.2 .. 1.4 changes sign at 1.3: two points inside
    assert_eq!(
        lumped.iter().filter(|p| p.y_m > 1.2 && p.y_m < 1.4).count(),
        2
    );
}

/// Largest rounding errors on the PKTL cards, half of the last digit: force
/// [N], torsion moment [N m], position [m].
const CARD_ROUNDING: (f64, f64, f64) = (0.05, 0.005, 0.0005);

#[test]
fn surface_loads_enter_the_parent_cases() {
    let built = built(&project_file("LEGACY_PROJECT.json"));
    let parent = |name: &str, title: &str| -> Option<String> {
        surface(&built, name)
            .cases
            .iter()
            .find(|c| c.case.title == title)
            .unwrap()
            .case
            .parent_case
            .clone()
    };
    // aileron: neutral and the rolling direction of the deck distribution
    assert_eq!(
        parent("aileron", "A neutral VA n=+4.4").as_deref(),
        Some("A Manoever VA +4.4")
    );
    assert_eq!(
        parent("aileron", "A Rollen VA voll ab").as_deref(),
        Some("A Rollen VA voll")
    );
    assert_eq!(parent("aileron", "A Rollen VA voll auf"), None);
    assert_eq!(parent("aileron", "B Rollen VC ab"), None);
    assert_eq!(parent("flap", "B Klappen VF Gegenboe"), None);
    assert_eq!(
        parent("flap", "A Klappe hoch VD n=+4.4").as_deref(),
        Some("A Manoever VD +4.4")
    );
    // every elevator case but 23.393 has its tail case
    assert!(surface(&built, "elevator")
        .cases
        .iter()
        .filter(|c| !c.case.paragraph.starts_with("23.393"))
        .all(|c| c.case.parent_case.as_deref() == Some(c.case.title.as_str())));
    assert_eq!(
        parent("rudder", "441 VA Seitenruder voll ab").as_deref(),
        Some("441 SLW Ruder voll VA")
    );
    // the sets on the parent cases are self-equilibrated (to card rounding)
    let sets = built
        .loads
        .wing
        .iter()
        // the ground cases carry the gear reactions, not transfer sets
        .filter(|c| c.landing_lift_fraction.is_none())
        .map(|c| &c.point_loads)
        .chain(built.loads.horizontal_tail.iter().map(|c| &c.point_loads))
        .chain(built.loads.vertical_tail.iter().map(|c| &c.point_loads));
    let mut combined = 0;
    // (the loads of the sweep come first)
    let sets = sets.filter_map(|loads| {
        let start = loads
            .iter()
            .position(|p| p.source.contains("transfer set"))?;
        Some(&loads[start..])
    });
    for loads in sets {
        combined += 1;
        let force: f64 = loads.iter().map(|p| p.force_n).sum();
        let bending: f64 = loads.iter().map(|p| p.force_n * p.y_m).sum();
        let torsion: f64 = loads
            .iter()
            .map(|p| p.torsion_moment_n_m - p.x_m.unwrap() * p.force_n)
            .sum();
        // the residual that rounding alone can leave at most
        let (df, dm, dx) = CARD_ROUNDING;
        let lever = |arm: f64, force: f64| df * arm.abs() + dx * force.abs();
        let count = loads.len() as f64;
        let bending_limit: f64 = loads.iter().map(|p| lever(p.y_m, p.force_n)).sum();
        let torsion_limit: f64 = loads
            .iter()
            .map(|p| dm + lever(p.x_m.unwrap(), p.force_n))
            .sum();
        for (residual, limit) in [
            (force, count * df),
            (bending, bending_limit),
            (torsion, torsion_limit),
        ] {
            assert!(residual.abs() <= limit + 1e-9, "{residual} {limit}");
        }
    }
    // 16 wing (four of them the gusts with flaps), 19 tail, 4 fin cases
    // (every tail case; their number is that of the different extremes of
    // the conditions)
    assert_eq!(built.loads.horizontal_tail.len(), 19);
    assert_eq!(combined, 39);
}
