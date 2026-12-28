//! The public example `examples/starship/` (twin turboprop pusher with
//! forward wing and tip sails after the Beechcraft Starship, SOURCES.md
//! there): masses and centres of gravity against a hand sum, the loading
//! cases against the CG range of the type certificate data sheet, a run
//! without errors, and the wing bending moment against the published limit
//! condition 4A (wide band, the ratios are documented and not tuned).

#[path = "common/starship_outline.rs"]
mod starship_outline;

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::consts::M_PER_IN;
use mulabit_core::output::json::Output;
use mulabit_core::project::{self, checks::CheckSeverity, summary, Built, HorizontalSurfaceRole};
use std::path::PathBuf;

/// Pounds to kilograms.
const KG_PER_LB: f64 = 0.45359237;
/// Maximum weight of the 2000A (FAA TCDS A38CE) [lb].
const MAXIMUM_WEIGHT_LB: f64 = 14_900.0;
/// Basic empty weight of the published specifications [lb].
const EMPTY_WEIGHT_LB: f64 = 10_120.0;
/// CG range of the certificate sheet, landing gear extended: weight [lb],
/// forward and aft limit [fuselage station, in], straight lines.
const CG_RANGE: [(f64, f64, f64); 2] = [(13_450.0, 307.0, 320.0), (14_900.0, 310.9, 320.0)];
/// Rounding of the entered masses (0.1 kg) [kg].
const MASS_ROUNDING_KG: f64 = 0.1;
/// Hand sum against the program [m]: positions entered to the millimetre,
/// the shell integrated with another perimeter formula and step.
const CG_TOLERANCE_M: f64 = 2e-3;
/// Intervals of the numerical integrals of the hand sum.
const INTERVALS: usize = 4000;

/// The concentrated empty masses: kg (both sides), fuselage station [in].
/// The tip sails were one of them (90 kg at 524 in); now they are a
/// component of the same mass ([`surfaces`]).
const EMPTY_ITEMS: [(&str, f64, f64); 23] = [
    ("engine groups", 610.0, 468.0),
    ("propellers", 160.0, 515.0),
    ("nacelles", 120.0, 440.0),
    ("unusable fuel 38 lb", 2.0 * 8.62, 326.0),
    ("fuel system", 60.0, 350.0),
    ("main gear", 210.0, 338.0),
    ("nose gear", 48.0, 64.0),
    ("forward wing drive", 40.0, 78.0),
    ("battery, oxygen", 48.0, 58.0),
    ("avionics", 90.0, 40.0),
    ("cockpit", 95.0, 112.0),
    ("windshield", 80.0, 128.0),
    ("crew seats", 46.0, 143.0),
    ("door, windows", 95.0, 225.0),
    ("cabin seats", 160.0, 280.0),
    ("cabinets", 110.0, 270.0),
    ("interior", 140.0, 265.0),
    ("floor, bulkheads", 150.0, 265.0),
    ("controls", 115.0, 290.0),
    ("hydraulics", 22.0, 300.0),
    ("wiring", 200.0, 290.0),
    ("air conditioning", 100.0, 432.0),
    ("de-icing", 35.0, 300.0),
];
/// Payload stations [in]: crew, rows 1 to 3, couch, baggage forward, aft.
const PAYLOAD_IN: [f64; 7] = [143.0, 215.0, 258.0, 300.0, 340.0, 182.0, 386.0];
/// Fuel station of the flight manual (6-14) for the fuel of the cases [in]: the
/// forward tanks fill first, then the aft ones.
const FUEL_IN: [f64; 5] = [321.0, 302.7, 304.2, 0.0, 305.5];
/// Distance of the fuel centre computed from the tank walls from that station
/// [in]: the manual also has the depth of the fuel and the baffles in it.
const FUEL_TOLERANCE_IN: f64 = 2.5;
/// Case: payload in the order of `PAYLOAD_IN`, fuel [kg].
const LOADING: [(&str, [f64; 7], f64); 5] = [
    ("A", [170.0, 170.0, 111.3, 0.0, 0.0, 0.0, 0.0], 1716.8),
    (
        "B",
        [170.0, 170.0, 170.0, 170.0, 190.0, 16.9, 238.0],
        1043.2,
    ),
    ("C", [200.0, 200.0, 200.0, 0.0, 0.0, 72.5, 0.0], 500.0),
    ("D", [170.0, 170.0, 170.0, 170.0, 170.0, 64.9, 210.0], 0.0),
    ("E", [170.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 300.0),
];

fn example() -> Built {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/starship/STARSHIP_PROJECT.json");
    project::load(&path).unwrap()
}

/// Linear interpolation in a table (x, value).
fn interpolate(table: &[(f64, f64)], x: f64) -> f64 {
    let i = table
        .windows(2)
        .position(|w| x <= w[1].0)
        .unwrap_or(table.len() - 2);
    let ((x0, v0), (x1, v1)) = (table[i], table[i + 1]);
    v0 + (v1 - v0) * (x - x0) / (x1 - x0)
}

/// Mean of `value` weighted with `weight` over a ... b (midpoint rule).
fn weighted_mean(a: f64, b: f64, weight: impl Fn(f64) -> f64, value: impl Fn(f64) -> f64) -> f64 {
    let h = (b - a) / INTERVALS as f64;
    let (mut sum, mut moment) = (0.0, 0.0);
    for i in 0..INTERVALS {
        let s = a + (i as f64 + 0.5) * h;
        sum += weight(s);
        moment += weight(s) * value(s);
    }
    moment / sum
}

/// Chord of a control surface: fraction of the local chord, or metres at
/// its inner and outer end.
enum ControlChord {
    Fraction(f64),
    Metres(f64, f64),
}

/// Wing, forward wing and tip sails with their control surfaces: (mass of
/// both sides [kg], x [m]). Edges as tables butt line, station [in].
fn surfaces() -> Vec<(f64, f64)> {
    struct Surface {
        leading: Vec<(f64, f64)>,
        trailing: Vec<(f64, f64)>,
        half_span_in: f64,
        mass: f64,
        cg_fraction: f64,
        /// y range [m], chord, mass of one side.
        controls: Vec<(f64, f64, ControlChord, f64)>,
        /// Mass balance of one side: kg, y, ahead of the hinge line [m],
        /// chord fraction of its control surface; mass 0: none.
        balance: (f64, f64, f64, f64),
    }
    let wing = Surface {
        leading: WING_LEADING.to_vec(),
        trailing: WING_TRAILING.to_vec(),
        half_span_in: 326.35,
        mass: 900.0,
        cg_fraction: 0.656,
        controls: vec![
            (1.878, 5.176, ControlChord::Metres(0.72, 0.70), 14.0),
            (5.27, 7.82, ControlChord::Fraction(0.32), 9.0),
        ],
        balance: (3.0, 7.7, 0.08, 0.32),
    };
    let canard = Surface {
        leading: CANARD_LEADING.to_vec(),
        trailing: CANARD_TRAILING.to_vec(),
        half_span_in: 131.75,
        mass: 100.0,
        cg_fraction: 0.40,
        controls: vec![(1.00, 3.25, ControlChord::Fraction(0.30), 5.0)],
        balance: (2.0, 3.2, 0.07, 0.30),
    };
    // span station = height above the wing tip, stations from its leading edge
    let sail = Surface {
        leading: vec![
            (0.0, SAIL_ROOT_IN),
            (SAIL_HEIGHT_IN, SAIL_ROOT_IN + 1.207 / M_PER_IN),
        ],
        trailing: vec![
            (0.0, SAIL_ROOT_IN + 1.311 / M_PER_IN),
            (SAIL_HEIGHT_IN, SAIL_ROOT_IN + (1.207 + 0.66) / M_PER_IN),
        ],
        half_span_in: SAIL_HEIGHT_IN,
        mass: 90.0,
        // default of the program, nothing entered
        cg_fraction: 0.40,
        controls: vec![(0.02, 2.035, ControlChord::Metres(0.333, 0.19), 8.0)],
        balance: (0.0, 0.0, 0.0, 0.0),
    };
    let mut rows = Vec::new();
    for s in [wing, canard, sail] {
        let lead = |y: f64| interpolate(&s.leading, y / M_PER_IN) * M_PER_IN;
        let chord = |y: f64| interpolate(&s.trailing, y / M_PER_IN) * M_PER_IN - lead(y);
        let x = |y: f64, fraction: f64| lead(y) + fraction * chord(y);
        let controls: f64 = s.controls.iter().map(|c| 2.0 * c.3).sum();
        rows.push((
            s.mass - controls,
            weighted_mean(
                0.0,
                s.half_span_in * M_PER_IN,
                |y| chord(y).powi(2),
                |y| x(y, s.cg_fraction),
            ),
        ));
        for (y0, y1, control, mass) in &s.controls {
            let depth = |y: f64| match *control {
                ControlChord::Fraction(f) => f * chord(y),
                ControlChord::Metres(inner, outer) => interpolate(&[(*y0, inner), (*y1, outer)], y),
            };
            // 35 % of its chord aft of its leading edge
            let cg = |y: f64| x(y, 1.0) - 0.65 * depth(y);
            rows.push((2.0 * mass, weighted_mean(*y0, *y1, depth, cg)));
        }
        let (mass, y, ahead, fraction) = s.balance;
        rows.push((2.0 * mass, x(y, 1.0 - fraction) - ahead));
    }
    rows
}

/// Centre of gravity of the fuselage shell: perimeter of the ellipse (the
/// first terms of its series in the axis difference).
fn shell_x(built: &Built) -> f64 {
    let fuselage = built.project.components.fuselage.as_ref().unwrap();
    let width: Vec<(f64, f64)> = fuselage
        .half_width_table()
        .iter()
        .map(|p| (p.x_m, p.half_width_m))
        .collect();
    let height: Vec<(f64, f64)> = fuselage
        .outline_stations()
        .iter()
        .map(|p| (p.x_m, 0.5 * (p.upper_m + p.lower_m)))
        .collect();
    let perimeter = |x: f64| {
        let (a, b) = (interpolate(&width, x), interpolate(&height, x));
        if a + b <= 0.0 {
            return 0.0;
        }
        let h = ((a - b) / (a + b)).powi(2);
        std::f64::consts::PI * (a + b) * (1.0 + h / 4.0 + h * h / 64.0)
    };
    weighted_mean(0.0, width.last().unwrap().0, perimeter, |x| x)
}

#[test]
fn masses_and_cg_against_a_hand_sum() {
    let built = example();
    assert_eq!(
        built
            .project
            .components
            .horizontal_tail
            .as_ref()
            .unwrap()
            .role,
        HorizontalSurfaceRole::Canard
    );
    let run = built.derived.mass_breakdown.as_ref().unwrap();
    assert!((run.empty_mass_kg - EMPTY_WEIGHT_LB * KG_PER_LB).abs() < MASS_ROUNDING_KG);

    let mut rows: Vec<(f64, f64)> = EMPTY_ITEMS
        .iter()
        .map(|&(_, kg, station)| (kg, station * M_PER_IN))
        .collect();
    rows.extend(surfaces());
    // the rest is the shell with its finish
    let modelled: f64 = rows.iter().map(|r| r.0).sum();
    rows.push((run.empty_mass_kg - modelled, shell_x(&built)));
    let moment: f64 = rows.iter().map(|(kg, x)| kg * x).sum();
    let empty_x = moment / run.empty_mass_kg;
    assert!(
        (run.empty_cg_m.unwrap()[0] - empty_x).abs() < CG_TOLERANCE_M,
        "{} {empty_x}",
        run.empty_cg_m.unwrap()[0]
    );

    for ((name, payload, fuel), fuel_in) in LOADING.into_iter().zip(FUEL_IN) {
        let mass = run.empty_mass_kg + payload.iter().sum::<f64>() + fuel;
        let payload_moment: f64 = payload
            .iter()
            .zip(PAYLOAD_IN)
            .map(|(kg, station)| kg * station * M_PER_IN)
            .sum();
        let x = (moment + payload_moment + fuel * fuel_in * M_PER_IN) / mass;
        let tolerance = CG_TOLERANCE_M + fuel / mass * FUEL_TOLERANCE_IN * M_PER_IN;
        let case = built
            .derived
            .mass_cases
            .iter()
            .find(|c| c.name == name)
            .unwrap();
        let cases = &built.project.mass_cases;
        let entered_kg = cases.iter().find(|c| c.name == name).unwrap().mass_kg;
        assert!((entered_kg - mass).abs() < MASS_ROUNDING_KG, "{name}");
        assert!(
            (case.cg_x_m - x).abs() < tolerance,
            "{name}: {} {x}",
            case.cg_x_m
        );
        // inside the range of the certificate sheet at the weight of the
        // case (the project has one pair of limits, the outer ones)
        let weight_lb = (entered_kg / KG_PER_LB).max(CG_RANGE[0].0);
        assert!(weight_lb <= MAXIMUM_WEIGHT_LB + MASS_ROUNDING_KG / KG_PER_LB);
        let forward = interpolate(&CG_RANGE.map(|(w, f, _)| (w, f)), weight_lb);
        let aft = interpolate(&CG_RANGE.map(|(w, _, a)| (w, a)), weight_lb);
        let station = case.cg_x_m / M_PER_IN;
        assert!(
            forward < station && station < aft,
            "{name}: {station} in, limits {forward} ... {aft}"
        );
    }
}

/// Plan form of the wing (SOURCES.md, "Wing"): butt line, station [in].
const WING_LEADING: [(f64, f64); 15] = [
    (0.0, 227.3),
    (33.8, 227.3),
    (45.0, 245.0),
    (55.0, 261.4),
    (65.0, 277.9),
    (78.0, 297.9),
    (95.0, 322.4),
    (107.0, 337.3),
    (120.0, 352.4),
    (137.0, 370.7),
    (155.0, 387.6),
    (172.0, 401.5),
    (190.0, 411.6),
    (235.0, 433.4),
    (326.35, 478.2),
];
const WING_TRAILING: [(f64, f64); 10] = [
    (0.0, 449.0),
    (13.3, 449.0),
    (48.3, 443.5),
    (73.9, 430.4),
    (95.0, 437.7),
    (139.0, 452.5),
    (209.0, 476.2),
    (262.0, 494.2),
    (300.0, 506.9),
    (326.35, 515.3),
];
/// Tip sail: height [in] and station of its root leading edge, 33 mm behind
/// that of the wing tip.
const SAIL_HEIGHT_IN: f64 = 2.367 / M_PER_IN;
const SAIL_ROOT_IN: f64 = 478.2 + 0.033 / M_PER_IN;
/// Forward wing, 30 deg aft at the quarter chord: 61.51 sq ft, taper 0.56.
const CANARD_LEADING: [(f64, f64); 2] = [(0.0, 70.6), (131.75, 151.38)];
const CANARD_TRAILING: [(f64, f64); 2] = [(0.0, 113.7), (131.75, 175.51)];

/// Limit condition 4A (J. Tomblin, L. Salah, Wichita State University,
/// 2008): load station [in] along the swept load reference line, bending
/// moment [10^6 in-lb].
const CONDITION_4A: [(f64, f64); 8] = [
    (0.0, 2.58),
    (66.0, 2.18),
    (98.0, 1.80),
    (130.0, 1.37),
    (157.0, 1.03),
    (183.0, 0.75),
    (211.0, 0.50),
    (258.0, 0.23),
];
/// Angle of the load reference line to the centreline [deg] and its
/// fuselage station at the centreline [in] (same drawing).
const REFERENCE_LINE_DEG: f64 = 65.53;
const REFERENCE_STATION_IN: f64 = 340.7;
const N_M_PER_IN_LB: f64 = 0.112_984_829;
/// Documented band of the ratio model / 4A (SOURCES.md, "Validation"): no
/// tuning. Found 0.65 to 0.75 and 0.83 at the last station with the lift of
/// the forward wing taken off the wing (23.331(a)); with n W on the wing 0.97
/// (root) to 0.75, which was partly compensation.
const RATIO_BAND: (f64, f64) = (0.6, 1.1);

/// Bending moment of a load case about the normal of the load reference
/// line [N m]: cut loads turned from the local axis of the deck back to
/// the fuselage axes, torsion moved to the point on the reference line,
/// both turned to its sweep.
fn moment_on_reference_line(output: &Output, case: usize, station_in: f64) -> f64 {
    let axis: Vec<(f64, f64)> = output
        .geometry
        .as_ref()
        .unwrap()
        .shear_centre_line
        .iter()
        .map(|p| (p.y_m, p.value))
        .collect();
    // torsion and bending in fuselage axes at the stations
    let mut shear = Vec::new();
    let mut bending = Vec::new();
    let mut torsion = Vec::new();
    for s in &output.load_cases[case].stations {
        let inboard = (s.y_m - 1e-3).max(0.0);
        let slope = interpolate(&axis, inboard + 1e-3) - interpolate(&axis, inboard);
        let angle = s.x_factor.min(1.0).acos().copysign(slope);
        let (m, t) = (s.bending_moment_n_m, s.torsion_moment_n_m);
        shear.push((s.y_m, s.shear_force_n));
        bending.push((s.y_m, m * angle.cos() + t * angle.sin()));
        torsion.push((s.y_m, t * angle.cos() - m * angle.sin()));
    }
    let sweep = (90.0 - REFERENCE_LINE_DEG).to_radians();
    let along = station_in * M_PER_IN;
    let y = along * sweep.cos();
    let root_x = WING_LEADING[0].1 * M_PER_IN;
    let x = REFERENCE_STATION_IN * M_PER_IN + along * sweep.sin() - root_x;
    let t = interpolate(&torsion, y) + interpolate(&shear, y) * (x - interpolate(&axis, y));
    interpolate(&bending, y) * sweep.cos() - t * sweep.sin()
}

#[test]
fn run_without_errors_and_bending_moment_against_condition_4a() {
    let built = example();
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    let run = summary::summarize(&built, &runs, "STARSHIP_PROJECT.json");
    for component in &run.components {
        assert_eq!(component.run_errors, 0, "{}", component.name);
    }
    for diagnostic in &run.diagnostics {
        // margins below 1 of the lay-ups that were not sized are results
        let expected = match diagnostic.severity {
            CheckSeverity::Error => false,
            // the sail is faired into the tip: longer root chord
            CheckSeverity::Warning => [
                "buckling",
                "ply_strength",
                "damage_tolerance",
                "surface_strength",
                // the hinges lie beside the ribs of the manual
                "load_introduction_on_rib",
                "root_on_wing_tip",
                // the section at the forward bulkhead is not round
                "cabin_pressure",
                // the non-structural cover is a smeared material
                "environments",
                // the web that ends in the inner wing moves the shear centre
                "shear_center",
            ]
            .contains(&diagnostic.check.as_str()),
            CheckSeverity::Info => true,
        };
        assert!(expected, "{diagnostic:?}");
    }
    let modes = run.modes.as_ref().unwrap();
    assert_eq!(modes.modes.iter().filter(|m| m.rigid_body).count(), 6);

    // symmetric flight cases: manoeuvre, gust, flaps
    let wing = &runs
        .iter()
        .find(|r| r.deck.deck_name == "STARSHIP")
        .unwrap()
        .output;
    let symmetric: Vec<usize> = (0..wing.load_cases.len())
        .filter(|&i| {
            let title = &wing.load_cases[i].title;
            ["Manoever", "Boe", "Klappen"]
                .iter()
                .any(|k| title.contains(k))
        })
        .collect();
    assert!(!symmetric.is_empty());
    for (station, published) in CONDITION_4A {
        let largest = symmetric
            .iter()
            .map(|&i| moment_on_reference_line(wing, i, station))
            .fold(f64::NEG_INFINITY, f64::max);
        let ratio = largest / N_M_PER_IN_LB / (published * 1e6);
        println!("station {station} in: {ratio:.2} of condition 4A");
        assert!(
            (RATIO_BAND.0..RATIO_BAND.1).contains(&ratio),
            "station {station} in: ratio {ratio:.2}"
        );
    }
}

/// The named cross section "cabin" gives the same decks and the same run as
/// its numbers at both stations.
#[test]
fn the_named_cabin_changes_no_result() {
    let named = example();
    let mut file = named.input_project().clone();
    starship_outline::cabin_as_own_numbers(&mut file);
    let own = project::build(&file, "STARSHIP_PROJECT.json").unwrap();
    assert_eq!(named.decks.len(), own.decks.len());
    for (a, b) in named.decks.iter().zip(&own.decks) {
        assert!(a.document == b.document, "{}", a.deck_name);
    }
    let run = |built: &Built| {
        let options = RunOptions {
            params: project::params(&built.project),
            ..Default::default()
        };
        let runs = summary::run_decks(built, &options);
        let run = summary::summarize(built, &runs, "STARSHIP_PROJECT.json");
        serde_json::to_string(&run).unwrap()
    };
    assert!(run(&named) == run(&own));
}

/// The sized variant `STARSHIP_OPTIMIZED_PROJECT.json` is the same aircraft
/// (geometry, masses, loads input) with other materials and lay-ups, and
/// every component meets strength, stability and damage tolerance.
#[test]
fn the_optimized_variant_is_the_same_aircraft_with_margins_above_one() {
    let path = |file: &str| {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/starship")
            .join(file)
    };
    let read = |file: &str| -> serde_json::Value {
        // through the model: number formats and written defaults do not count
        let project = project::from_json(&std::fs::read_to_string(path(file)).unwrap()).unwrap();
        serde_json::to_value(&project).unwrap()
    };
    let (original, variant) = (
        read("STARSHIP_PROJECT.json"),
        read("STARSHIP_OPTIMIZED_PROJECT.json"),
    );
    for key in [
        "speeds_kmh",
        "load_factors",
        "cg_limits",
        "mass_cases",
        "mass_breakdown",
        "aerodynamics",
        "load_cases",
        "environments",
        "strength",
    ] {
        assert_eq!(original[key], variant[key], "{key}");
    }
    for component in ["wing", "horizontal_tail", "vertical_tail"] {
        for key in [
            "planform",
            "placement",
            "attachment",
            "sweep_deg",
            "mass_kg",
            "ribs",
        ] {
            let of = |p: &serde_json::Value| p["components"][component][key].clone();
            assert_eq!(of(&original), of(&variant), "{component}.{key}");
        }
    }
    for key in ["half_width", "height", "cross_sections", "frames"] {
        let of = |p: &serde_json::Value| p["components"]["fuselage"][key].clone();
        assert!(of(&original).is_array(), "fuselage.{key}");
        assert_eq!(of(&original), of(&variant), "fuselage.{key}");
    }
    let built = project::load(&path("STARSHIP_OPTIMIZED_PROJECT.json")).unwrap();
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    let run = summary::summarize(&built, &runs, "STARSHIP_OPTIMIZED_PROJECT.json");
    assert!(run
        .diagnostics
        .iter()
        .all(|d| d.severity != CheckSeverity::Error));
    for component in &run.critical_margins {
        for margin in [
            &component.strength,
            &component.stability,
            &component.damage_tolerance,
        ]
        .into_iter()
        .flatten()
        {
            assert!(margin.margin >= 1.0, "{}: {margin:?}", component.component);
        }
    }
}
