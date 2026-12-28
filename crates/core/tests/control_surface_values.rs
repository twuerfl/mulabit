//! Control surfaces of the Legacy project against hand values: mass and
//! mass balance about the hinge line, the load cases of aileron and flap,
//! and the transfer of the beam loads to the section of the rudder.

use mulabit_core::project::control::{SurfaceCaseResult, SurfaceLoadCase, SurfaceResult};
use mulabit_core::project::{self, Built, Project};
use mulabit_core::section::SectionStation;
use std::f64::consts::PI;

/// Standard gravity [m/s^2].
const G: f64 = 9.80665;
/// ISA density at sea level [kg/m^3]: p / (R T).
const RHO: f64 = 101_325.0 / (287.052_87 * 288.15);
/// Wing of the Legacy: chord [m] at the root and at the half span [m].
const WING_CHORDS_M: [f64; 2] = [1.28, 0.704];
const HALF_SPAN_M: f64 = 3.886;
/// Flap and aileron chord over the wing chord.
const CHORD_RATIO: f64 = 0.25;
/// Load factors of the project: manoeuvre, flaps extended; two thirds of the
/// positive one while rolling (CS 23.349(a)(2)).
const N_POSITIVE: f64 = 4.4;
const N_NEGATIVE: f64 = -2.2;
const N_FLAPS: f64 = 2.0;
const N_ROLL: f64 = 2.0 / 3.0 * N_POSITIVE;
/// Speeds of the project [km/h].
const VC: f64 = 407.4;
const VD: f64 = 563.8;
const VF: f64 = 222.2;
/// Mass cases of the project: name, mass [kg], VA [km/h].
const MASS_CASES: [(&str, f64, f64); 2] = [("A", 861.8, 292.6), ("B", 998.0, 314.8)];
/// 25 ft/s [m/s].
const GUST: f64 = 25.0 * 0.3048;

/// Relative tolerance of closed formulas [-]; it leaves room for the
/// digits of the ISA constants only.
const FORMULA: f64 = 1e-6;
/// Relative tolerance of integrals over the span [-]: 5 mm strips against
/// the exact integrals of a linear chord.
const STRIPS: f64 = 1e-4;

fn legacy() -> Project {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../examples/legacy/LEGACY_PROJECT.json"
    );
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

fn built(project: &Project) -> Built {
    project::build(project, "LEGACY_PROJECT.json").unwrap()
}

fn surface<'a>(built: &'a Built, name: &str) -> &'a SurfaceResult {
    built.surfaces.iter().find(|s| s.name == name).unwrap()
}

fn case<'a>(surface: &'a SurfaceResult, title: &str) -> &'a SurfaceCaseResult {
    let found = surface.cases.iter().find(|c| c.case.title == title);
    found.unwrap_or_else(|| panic!("{title}"))
}

#[track_caller]
fn assert_close(value: f64, expected: f64, tolerance: f64, what: &str) {
    assert!(
        (value - expected).abs() <= tolerance * expected.abs().max(1e-9),
        "{what}: {value} instead of {expected}"
    );
}

/// Linear chord a + b y; integrals over y0..y1.
#[derive(Clone, Copy)]
struct LinearChord {
    a: f64,
    b: f64,
}

impl LinearChord {
    fn new(inner: f64, outer: f64, length: f64) -> Self {
        LinearChord {
            a: inner,
            b: (outer - inner) / length,
        }
    }

    /// INT c dy.
    fn area(self, y0: f64, y1: f64) -> f64 {
        self.a * (y1 - y0) + self.b * (y1.powi(2) - y0.powi(2)) / 2.0
    }

    /// INT c y dy.
    fn first_moment(self, y0: f64, y1: f64) -> f64 {
        self.a * (y1.powi(2) - y0.powi(2)) / 2.0 + self.b * (y1.powi(3) - y0.powi(3)) / 3.0
    }

    /// INT c^2 dy.
    fn square(self, y0: f64, y1: f64) -> f64 {
        let [c0, c1] = [y0, y1].map(|y| self.a + self.b * y);
        (y1 - y0) * (c0 * c0 + c0 * c1 + c1 * c1) / 3.0
    }
}

/// Chord of flap and aileron [m].
fn wing_surface_chord() -> LinearChord {
    let [root, tip] = WING_CHORDS_M;
    LinearChord::new(CHORD_RATIO * root, CHORD_RATIO * tip, HALF_SPAN_M)
}

// ---------------------------------------------------------------------------
// Mass and mass balance
// ---------------------------------------------------------------------------

/// Load factors of the aileron cases by title.
fn aileron_load_factor(title: &str) -> f64 {
    match title {
        t if t.contains("Rollen") => N_ROLL,
        t if t.contains("neutral VC") => N_NEGATIVE,
        t if t.contains("neutral") => N_POSITIVE,
        _ => 0.0,
    }
}

/// The balance of the Legacy aileron, 0.4 kg at y = 2.4 m and 0.05 m ahead
/// of the hinge line, against a balance without mass. At n = 4.4 its
/// inertia force 4.4 g 0.4 kg = 17.26 N acts downwards ahead of the hinge
/// line and raises the trailing edge with 0.863 N m. The hinges at 2.57 and
/// 3.38 m carry it by the lever rule.
#[test]
fn mass_balance_moment_about_the_hinge_line() {
    let project = legacy();
    let mut unbalanced = project.clone();
    let list = &mut unbalanced.components.wing.control_surfaces;
    let aileron = list.iter_mut().find(|s| s.name == "aileron").unwrap();
    aileron.mass_balance.as_mut().unwrap().mass_kg = 0.0;
    let (with, without) = (built(&project), built(&unbalanced));
    let (with, without) = (surface(&with, "aileron"), surface(&without, "aileron"));
    assert_eq!(with.cases.len(), without.cases.len());
    for (a, b) in with.cases.iter().zip(&without.cases) {
        let title = a.case.title.as_str();
        assert_eq!(title, b.case.title);
        let n = aileron_load_factor(title);
        let force = -n * G * 0.4;
        let near = |value: f64, expected: f64| (value - expected).abs() < 1e-9;
        let moment = a.hinge_moment_n_m - b.hinge_moment_n_m;
        assert!(near(moment, -force * 0.05), "{title}: {moment}");
        assert!(near(a.inertia_n - b.inertia_n, force), "{title}");
        let outer = -force * (2.4 - 2.57) / (3.38 - 2.57);
        for (k, reaction) in [-force - outer, outer].into_iter().enumerate() {
            let change = a.hinge_reactions_n[k] - b.hinge_reactions_n[k];
            assert!(near(change, reaction), "{title}, hinge {k}: {change}");
        }
    }
    let moment = |s: &SurfaceResult| case(s, "A neutral VA n=+4.4").hinge_moment_n_m;
    assert!((moment(with) - moment(without) - 0.863).abs() < 5e-4);
    // balance moment over the moment of 1 kg at 35 % of the mean chord
    let mean_chord = wing_surface_chord().area(2.3, 3.65) / 1.35;
    let percent = 100.0 * 0.4 * 0.05 / (1.0 * 0.35 * mean_chord);
    assert_close(
        with.static_balance_pct.unwrap(),
        percent,
        FORMULA,
        "static balance",
    );
    assert_eq!(without.static_balance_pct, Some(0.0));
}

/// One kilogram more on the aileron, spread with the area: a force
/// -n g and, at 35 % of the local chord, the moment -n g 0.35 INT c^2 / INT c
/// about the hinge line, which lowers the trailing edge at n > 0.
#[test]
fn surface_mass_moment_about_the_hinge_line() {
    let project = legacy();
    let mut heavier = project.clone();
    let list = &mut heavier.components.wing.control_surfaces;
    let aileron = list.iter_mut().find(|s| s.name == "aileron").unwrap();
    aileron.mass.as_mut().unwrap().mass_kg += 1.0;
    let (light, heavy) = (built(&project), built(&heavier));
    let (light, heavy) = (surface(&light, "aileron"), surface(&heavy, "aileron"));
    let chord = wing_surface_chord();
    let arm = 0.35 * chord.square(2.3, 3.65) / chord.area(2.3, 3.65);
    for (a, b) in light.cases.iter().zip(&heavy.cases) {
        let title = a.case.title.as_str();
        assert_eq!(title, b.case.title);
        assert_eq!(a.air_load_n, b.air_load_n, "{title}");
        let force = -aileron_load_factor(title) * G;
        assert!((b.inertia_n - a.inertia_n - force).abs() < 1e-9, "{title}");
        let moment = b.hinge_moment_n_m - a.hinge_moment_n_m;
        assert!(
            (moment - force * arm).abs() <= STRIPS * (force * arm).abs(),
            "{title}: {moment} instead of {}",
            force * arm
        );
    }
}

// ---------------------------------------------------------------------------
// Load cases
// ---------------------------------------------------------------------------

/// Normal-force coefficient of a flap of chord ratio `e` (flap chord) from
/// the pressure jump of the thin airfoil with a kink at the hinge
/// (Glauert), x = (1 - cos t) / 2, hinge at t = h:
/// dcp = 4 (alpha + delta (pi - h) / pi) cot(t / 2)
///       + 4 delta / pi ln|sin((t + h) / 2) / sin((t - h) / 2)|,
/// integrated numerically over the flap. The program sums the Fourier
/// series of the same pressure and states 1e-4 for it.
fn thin_airfoil_flap_coefficient(e: f64, alpha: f64, delta: f64) -> f64 {
    let h = (2.0 * e - 1.0).acos();
    let steps = 100_000;
    let dt = (PI - h) / f64::from(steps);
    let sum: f64 = (0..steps)
        .map(|k| {
            let t = h + (f64::from(k) + 0.5) * dt;
            let plate = 4.0 * (alpha + delta * (PI - h) / PI) / (0.5 * t).tan();
            let kink = ((0.5 * (t + h)).sin() / (0.5 * (t - h)).sin()).abs().ln();
            (plate + 4.0 * delta / PI * kink) * 0.5 * t.sin() * dt
        })
        .sum();
    sum / e
}

/// Aircraft values of the hand formulas.
struct Aircraft {
    /// Wing area [m^2] and lift slope [1/rad] of the program.
    area: f64,
    slope: f64,
}

impl Aircraft {
    fn of(built: &Built) -> Self {
        Aircraft {
            area: built.derived.wing.area_m2,
            slope: built
                .loads
                .report
                .as_ref()
                .unwrap()
                .aero
                .wing_lift_slope_per_rad,
        }
    }

    /// Angle of attack [rad] of the lift n m g at a speed [km/h].
    fn alpha(&self, n: f64, mass: f64, speed: f64) -> f64 {
        n * mass * G / (dynamic_pressure(speed) * self.area * self.slope)
    }

    /// Load factor of a gust U [m/s] at a speed [km/h], sea level
    /// (CS 23.341(c)): mu = 2 (W/S) / (rho c a g), K = 0.88 mu / (5.3 + mu),
    /// dn = K rho U V a / (2 W/S), c = S / b.
    fn gust_increment(&self, mass: f64, gust: f64, speed: f64) -> f64 {
        let loading = mass * G / self.area;
        let chord = self.area / (2.0 * HALF_SPAN_M);
        let mu = 2.0 * loading / (RHO * chord * self.slope * G);
        let relief = 0.88 * mu / (5.3 + mu);
        relief * RHO * gust * speed / 3.6 * self.slope / (2.0 * loading)
    }
}

fn dynamic_pressure(speed_kmh: f64) -> f64 {
    0.5 * RHO * (speed_kmh / 3.6).powi(2)
}

/// Expected values of a case.
struct Expected {
    speed: f64,
    deflection_deg: f64,
    load_factor: f64,
    alpha_rad: f64,
}

/// Compares a case with the hand values; the air load is q c_n A.
#[track_caller]
fn assert_case(result: &SurfaceCaseResult, area: f64, expected: &Expected) {
    let c: &SurfaceLoadCase = &result.case;
    let title = c.title.as_str();
    let q = dynamic_pressure(expected.speed);
    assert_close(c.speed_kmh, expected.speed, FORMULA, title);
    assert_close(c.dynamic_pressure_pa, q, FORMULA, title);
    assert_close(c.deflection_deg, expected.deflection_deg, FORMULA, title);
    assert_close(c.load_factor, expected.load_factor, FORMULA, title);
    let alpha = expected.alpha_rad.to_degrees();
    assert_close(c.alpha_deg, alpha, FORMULA, title);
    let delta = expected.deflection_deg.to_radians();
    let c_n = thin_airfoil_flap_coefficient(CHORD_RATIO, expected.alpha_rad, delta);
    let difference = c.normal_force_coefficient - c_n;
    assert!(difference.abs() < 1e-4, "{title}: c_n {difference} off");
    let load = q * c.normal_force_coefficient * area;
    assert_close(result.air_load_n, load, FORMULA, title);
}

/// The quadrature against closed forms: a plate (e = 1) has 2 pi alpha,
/// a flap of half the chord pi delta.
#[test]
fn flap_coefficient_of_the_hand_calculation() {
    let plate = thin_airfoil_flap_coefficient(1.0, 0.1, 0.0);
    assert_close(plate, 0.2 * PI, 1e-4, "plate");
    let half = thin_airfoil_flap_coefficient(0.5, 0.0, 0.1);
    assert_close(half, 0.1 * PI, 1e-4, "half chord");
}

/// CS 23.455(a): neutral aileron at the corners of the envelope; rolling at
/// 2/3 of the load factor with full deflection (15 deg) at VA, the
/// deflection of the same rate of roll at VC, a third of it at VD.
#[test]
fn aileron_cases_against_hand_values() {
    let built = built(&legacy());
    let aileron = surface(&built, "aileron");
    let aircraft = Aircraft::of(&built);
    let area = wing_surface_chord().area(2.3, 3.65);
    let mut checked = 0;
    for (name, mass, va) in MASS_CASES {
        let mut cases = vec![
            ("neutral VA n=+4.4".to_string(), va, 0.0, N_POSITIVE),
            ("neutral VD n=+4.4".to_string(), VD, 0.0, N_POSITIVE),
            ("neutral VC n=-2.2".to_string(), VC, 0.0, N_NEGATIVE),
        ];
        for (direction, full) in [("ab", 15.0), ("auf", -15.0)] {
            cases.extend([
                (format!("Rollen VA voll {direction}"), va, full, N_ROLL),
                (format!("Rollen VC {direction}"), VC, full * va / VC, N_ROLL),
                (format!("Rollen VD 1/3 {direction}"), VD, full / 3.0, N_ROLL),
            ]);
        }
        for (title, speed, deflection_deg, load_factor) in cases {
            let expected = Expected {
                speed,
                deflection_deg,
                load_factor,
                alpha_rad: aircraft.alpha(load_factor, mass, speed),
            };
            assert_case(case(aileron, &format!("{name} {title}")), area, &expected);
            checked += 1;
        }
    }
    // all but the load parallel to the hinge line
    assert_eq!(checked, aileron.cases.len() - 1);
}

/// CS 23.345: flap down 30 deg at VF with n = 2, with gusts of 25 ft/s
/// about n = 1, and with a head-on gust that raises the speed by 25 ft/s
/// at the angle of level flight at VF. Turned up 10 deg above VA it takes
/// the corners of the envelope at VC and VD.
#[test]
fn flap_cases_against_hand_values() {
    let built = built(&legacy());
    let flap = surface(&built, "flap");
    let aircraft = Aircraft::of(&built);
    let area = wing_surface_chord().area(0.6, 2.3);
    for (name, mass, _) in MASS_CASES {
        let gust = aircraft.gust_increment(mass, GUST, VF);
        for (title, speed, deflection_deg, load_factor) in [
            ("Klappen VF n=+2.0", VF, 30.0, N_FLAPS),
            ("Klappen VF Boe +7.6 m/s", VF, 30.0, 1.0 + gust),
            ("Klappen VF Boe -7.6 m/s", VF, 30.0, 1.0 - gust),
            ("Klappe hoch VD n=+4.4", VD, -10.0, N_POSITIVE),
            ("Klappe hoch VC n=-2.2", VC, -10.0, N_NEGATIVE),
        ] {
            let expected = Expected {
                speed,
                deflection_deg,
                load_factor,
                alpha_rad: aircraft.alpha(load_factor, mass, speed),
            };
            assert_case(case(flap, &format!("{name} {title}")), area, &expected);
        }
        let head_on = Expected {
            speed: VF + 3.6 * GUST,
            deflection_deg: 30.0,
            load_factor: 1.0,
            alpha_rad: aircraft.alpha(1.0, mass, VF),
        };
        let result = case(flap, &format!("{name} Klappen VF Gegenboe"));
        assert_case(result, area, &head_on);
    }
}

// ---------------------------------------------------------------------------
// Section of the rudder
// ---------------------------------------------------------------------------

/// Rudder of the Legacy: 35 % of the fin chord (1.0 m to 0.573 m over
/// 0.89 m), hinges at 0.18 and 0.71 m, actuator at the lower one.
const RUDDER_HEIGHT_M: f64 = 0.89;
const RUDDER_HINGES_M: [f64; 2] = [0.18, 0.71];

fn rudder_chord() -> LinearChord {
    LinearChord::new(0.35, 0.35 * 0.573, RUDDER_HEIGHT_M)
}

/// Q [N], M [N m] and T [N m] about the shear centre, `x` [m] behind the
/// hinge line, of the rudder at a hinge for a pressure of 1 Pa. The rudder has
/// no inertia load normal to the fin, so all loads scale with the pressure. Of
/// the two sides of a hinge the larger value counts; the torsion moves from the
/// hinge line to the shear centre by -Q x on each side.
fn rudder_cut_per_pressure(hinge: usize, x: f64) -> [f64; 3] {
    let chord = rudder_chord();
    let [y1, y2] = RUDDER_HINGES_M;
    let top = RUDDER_HEIGHT_M;
    let larger = |a: f64, b: f64| if a.abs() > b.abs() { a } else { b };
    // reaction of the upper hinge: moments about the lower one
    let r2 = -(chord.first_moment(0.0, top) - y1 * chord.area(0.0, top)) / (y2 - y1);
    // the centre of pressure lies a quarter chord behind the hinge line;
    // the actuator at the lower hinge takes the torsion
    let torsion = |y: f64| 0.25 * chord.square(y, top);
    if hinge == 0 {
        let below = chord.area(0.0, y1);
        let above = chord.area(y1, top) + r2;
        let m = y1 * below - chord.first_moment(0.0, y1);
        let below_torsion = -0.25 * chord.square(0.0, y1) + below * x;
        let t = larger(torsion(y1) - above * x, below_torsion);
        [larger(above, -below), m, t]
    } else {
        let above = chord.area(y2, top);
        let m = chord.first_moment(y2, top) - y2 * above;
        let t = larger(torsion(y2) - (above + r2) * x, torsion(y2) - above * x);
        [larger(above + r2, above), m, t]
    }
}

/// The cut loads of every case and their envelope arrive at the section of
/// both hinges, the torsion about the shear centre (its place is checked by
/// `rudder_section_flows_have_the_moment_about_the_hinge_line`): that of a case nose up (the beam's T is nose down),
/// that of the envelope with the opposite sign.
#[test]
fn rudder_section_gets_the_cut_loads_of_the_lever_rule() {
    let built = built(&legacy());
    let rudder = surface(&built, "rudder");
    for (hinge, y) in RUDDER_HINGES_M.into_iter().enumerate() {
        let section = section_at(rudder, y);
        let input = &section.input;
        let [q, m, t] = rudder_cut_per_pressure(hinge, shear_centre(rudder, y));
        let mut largest = 0.0f64;
        for (k, c) in rudder.cases.iter().enumerate() {
            let p = c.case.dynamic_pressure_pa * c.case.normal_force_coefficient;
            let title = format!("{}, y = {y}", c.case.title);
            assert_close(input.lc_shear_force_n[k + 1], p * q, STRIPS, &title);
            assert_close(input.lc_moment_x_n_m[k + 1], p * m, STRIPS, &title);
            let torsion = -input.lc_torsion_moment_n_m[k + 1];
            assert_close(torsion, p * t, STRIPS, &title);
            largest = largest.max(p.abs());
        }
        assert_eq!(input.lc_shear_force_n.len(), rudder.cases.len() + 1);
        let what = format!("envelope, y = {y}");
        for (value, unit) in [
            (input.shear_force_n, q),
            (input.moment_x_n_m, m),
            (input.torsion_moment_n_m, t),
        ] {
            assert_close(value.abs(), largest * unit.abs(), STRIPS, &what);
        }
        // the envelopes come from one of the cases they name
        for (value, case, unit) in [
            (input.shear_force_n, input.env_lc_shear_force, q),
            (input.moment_x_n_m, input.env_lc_moment_x, m),
            (input.torsion_moment_n_m, input.env_lc_torsion, t),
        ] {
            let c = &rudder.cases[case - 1].case;
            let p = c.dynamic_pressure_pa * c.normal_force_coefficient;
            assert_close(value, p * unit, STRIPS, &what);
        }
    }
}

fn station_index(surface: &SurfaceResult, y: f64) -> usize {
    let mut stations = surface.stations.iter();
    stations.position(|s| (s.y_m - y).abs() < 1e-9).unwrap()
}

fn section_at(surface: &SurfaceResult, y: f64) -> &SectionStation {
    &surface.sections[station_index(surface, y)]
}

/// Reported shear centre behind the hinge line [m].
fn shear_centre(surface: &SurfaceResult, y: f64) -> f64 {
    let station = &surface.stations[station_index(surface, y)];
    station.shear_centre_x_m.unwrap()
}

/// The shear flows of a section have the moment of the cut loads about the
/// hinge line, x = 0 of the section, wherever its shear centre lies:
/// sum q (x1 y2 - x2 y1) = T, sum q (y2 - y1) = Q (sign of the pressure). Rudder with the actuator at
/// 0.25 m between the hinges, so no support force acts at its station: Q is
/// the same on both sides, the loads scale with the pressure p, T for p = 1 is
/// 0.25 INT c^2 of the part above, less that of the whole rudder on the lower
/// side of the actuator.
#[test]
fn rudder_section_flows_have_the_moment_about_the_hinge_line() {
    const ACTUATOR_M: f64 = 0.25;
    let mut project = legacy();
    let fin = project.components.vertical_tail.as_mut().unwrap();
    let mut surfaces = fin.control_surfaces.iter_mut();
    let rudder = surfaces.find(|s| s.name == "rudder").unwrap();
    rudder.actuator.as_mut().unwrap().y_m = Some(ACTUATOR_M);
    let built = built(&project);
    let rudder = surface(&built, "rudder");
    let section = section_at(rudder, ACTUATOR_M);
    let stress = &section.result.as_ref().unwrap().stress;

    let chord = rudder_chord();
    let ([y1, y2], top) = (RUDDER_HINGES_M, RUDDER_HEIGHT_M);
    let r2 = -(chord.first_moment(0.0, top) - y1 * chord.area(0.0, top)) / (y2 - y1);
    let q = chord.area(ACTUATOR_M, top) + r2;
    let above = 0.25 * chord.square(ACTUATOR_M, top);
    let below = above - 0.25 * chord.square(0.0, top);
    // of both sides the one with the larger torsion about the shear centre
    let x = shear_centre(rudder, ACTUATOR_M);
    let moment = if (above - q * x).abs() > (below - q * x).abs() {
        above
    } else {
        below
    };
    // the envelopes of Q and T come from the same case
    let input = &section.input;
    assert_eq!(input.env_lc_shear_force, input.env_lc_torsion);
    let case = &rudder.cases[input.env_lc_shear_force - 1].case;
    let pressure = case.dynamic_pressure_pa * case.normal_force_coefficient;
    let (mut force, mut about_hinge_line) = (0.0, 0.0);
    for s in stress.segments.iter().filter(|s| !s.connector) {
        // (x, y, flow of the shear force) along the wall
        let mut points = vec![(s.x1_cm, s.y1_cm, s.shear_flow_start_n_per_cm)];
        let inside = s.path.iter();
        points.extend(inside.map(|p| (p.x_cm, p.y_cm, p.shear_flow_n_per_cm)));
        points.push((s.x2_cm, s.y2_cm, s.shear_flow_end_n_per_cm));
        for w in points.windows(2) {
            let [(x1, y1, q1), (x2, y2, q2)] = [w[0], w[1]];
            let flow = 0.5 * (q1 + q2) + s.torsion_flow_n_per_cm;
            force += flow * (y2 - y1);
            about_hinge_line += flow * (x1 * y2 - x2 * y1) / 100.0;
        }
    }
    assert_close(
        stress.shear_force_check_n,
        pressure * q,
        1e-3,
        "shear force of the section",
    );
    // the points lie on the outer contour, the program's walls half a
    // thickness inside: 0.18 cm of a half height of 2.9 cm, 6 %. Torsion about
    // the hinge line applied at the shear centre would be 15 % off.
    assert!((q * x / moment).abs() > 0.14);
    assert_close(force, pressure * q, 0.06, "shear force");
    assert_close(about_hinge_line, pressure * moment, 0.06, "moment");
}

/// Section of the rudder by hand [cm, N]: a nose of half an ellipse over
/// 10 % of the chord, straight taper behind the hinge spar, 19 % thick at
/// the spar. Skin: carbon fabric 0, 45 deg, 3 mm core, 45 deg; spar: two
/// plies at 45 deg; plies of 0.218 mm.
struct RudderSection {
    /// Outer half height at the spar.
    half_height: f64,
    /// Enclosed areas of the nose and of the box behind the spar.
    areas: [f64; 2],
    /// Wall lengths of nose, box and spar.
    lengths: [f64; 3],
    /// Shear stiffness G t of skin and spar [N/cm].
    shear: [f64; 2],
    /// Tension stiffness E t of the skin [N/cm] and bending stiffness of
    /// the section [N cm^2].
    skin: f64,
    bending: f64,
}

impl RudderSection {
    fn new(chord_cm: f64) -> Self {
        // carbon fabric [N/cm^2], ply [cm]; at 45 deg
        // 1/E = (1/E1 + 1/E2 + 1/G - 2 nu/E1) / 4, 1/G = 1/E1 + 1/E2 + 2 nu/E1
        let (e1, e2, g, nu, ply) = (5.535e6, 5.396e6, 4.21e5, 0.042, 0.0218);
        let e45 = 4.0 / (1.0 / e1 + 1.0 / e2 + 1.0 / g - 2.0 * nu / e1);
        let g45 = 1.0 / (1.0 / e1 + 1.0 / e2 + 2.0 * nu / e1);
        // centre of stiffness of the skin below the contour
        let depths = [0.5 * ply, 1.5 * ply, 2.5 * ply + 0.3];
        let skin = ply * (e1 + 2.0 * e45);
        let depth = ply * (e1 * depths[0] + e45 * (depths[1] + depths[2])) / skin;
        let half_height = 0.5 * 0.19 * chord_cm;
        let (nose, box_length) = (0.1 * chord_cm, 0.9 * chord_cm);
        // both walls moved inwards by the depth
        let height = half_height - depth * half_height.hypot(box_length) / box_length;
        let taper = height / half_height * box_length;
        let steps = 10_000;
        let dt = 0.5 * PI / f64::from(steps);
        let (mut arc, mut arc_square) = (0.0, 0.0);
        for k in 0..steps {
            let (sin, cos) = ((f64::from(k) + 0.5) * dt).sin_cos();
            let ds = ((nose - depth) * cos).hypot((half_height - depth) * sin) * dt;
            arc += 2.0 * ds;
            arc_square += 2.0 * ds * ((half_height - depth) * cos).powi(2);
        }
        // the skins run to the trailing edge; the piece behind the point
        // where their centre lines meet lies on the chord line
        let side = half_height.hypot(box_length);
        let side_off_chord_line = taper.hypot(height);
        let spar = 2.0 * ply * e45;
        RudderSection {
            half_height,
            areas: [
                0.5 * PI * (nose - depth) * (half_height - depth),
                height * taper,
            ],
            lengths: [arc, 2.0 * side, 2.0 * height],
            shear: [ply * (g + 2.0 * g45), 2.0 * ply * g45],
            skin,
            bending: skin * (arc_square + 2.0 * side_off_chord_line * height.powi(2) / 3.0)
                + spar * 2.0 * height.powi(3) / 3.0,
        }
    }

    /// Bredt: flows [N/cm] of the two cells for a torsion moment [N cm],
    /// from T = 2 (A1 q1 + A2 q2) and the same twist of both cells,
    /// (q1 L1/Gt + (q1 - q2) Ls/Gs) / A1 = (q2 L2/Gt + (q2 - q1) Ls/Gs) / A2.
    fn torsion_flows(&self, torsion: f64) -> [f64; 2] {
        let [a1, a2] = self.areas;
        let [nose, rear, spar] = self.lengths;
        let (nose, rear) = (nose / self.shear[0], rear / self.shear[0]);
        let spar = spar / self.shear[1];
        // q1 u = q2 v
        let u = (nose + spar) / a1 + spar / a2;
        let v = (rear + spar) / a2 + spar / a1;
        let q2 = torsion / (2.0 * (a1 * v / u + a2));
        [q2 * v / u, q2]
    }
}

/// Stresses of the section at both hinges from the cut loads of the lever
/// rule: a positive moment (tip bent to the upper side) presses the upper
/// side with n = M E t y / EI, the torsion gives the flows of the two cells.
/// 0.3 % is for the pieces the program divides the walls into and for its
/// handling of the corners.
#[test]
fn rudder_section_stresses_carry_the_cut_loads() {
    const WALLS: f64 = 0.003;
    let built = built(&legacy());
    let rudder = surface(&built, "rudder");
    for (hinge, y) in RUDDER_HINGES_M.into_iter().enumerate() {
        let section = section_at(rudder, y);
        let stress = &section.result.as_ref().unwrap().stress;
        let pressure = |case: usize| {
            let c = &rudder.cases[case - 1].case;
            c.dynamic_pressure_pa * c.normal_force_coefficient
        };
        let [_, m, t] = rudder_cut_per_pressure(hinge, shear_centre(rudder, y));
        let chord = rudder_chord();
        let hand = RudderSection::new(100.0 * (chord.a + chord.b * y));

        // normal stress of the skin above the spar, N m -> N cm
        let moment = 100.0 * m * pressure(section.input.env_lc_moment_x);
        let upper = stress.segments.iter().find(|s| !s.connector).unwrap();
        assert_close(upper.y1_cm, hand.half_height, 1e-3, "upper side");
        let load = upper.sigma_start_n_per_cm2 * upper.thickness_cm;
        let expected = -moment * hand.skin * hand.half_height / hand.bending;
        assert_close(load, expected, WALLS, &format!("bending, y = {y}"));

        // amounts of the torsion flows
        let torsion = 100.0 * (t * pressure(section.input.env_lc_torsion)).abs();
        assert_eq!(stress.cells.len(), 2);
        for (cell, flow) in stress.cells.iter().zip(hand.torsion_flows(torsion)) {
            let what = format!("torsion flow of cell {}, y = {y}", cell.number);
            assert_close(cell.torsion_flow_n_per_cm.abs(), flow, WALLS, &what);
        }
    }
}
