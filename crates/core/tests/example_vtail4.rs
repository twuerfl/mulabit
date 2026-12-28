//! The public example `examples/vtail4/` (four-seater with V-tail and
//! fixed gear after the Beechcraft V35B, SOURCES.md there): masses and
//! centres of gravity against a hand sum, the loading cases against the
//! CG range of the type certificate data sheet, landing cases of the
//! fixed gear, tapered airfoil thickness, and a run without errors.

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::consts::M_PER_IN;
use mulabit_core::project::{self, checks::CheckSeverity, summary, Built, HorizontalSurfaceRole};
use std::path::PathBuf;

/// Pounds to kilograms.
const KG_PER_LB: f64 = 0.45359237;
/// Maximum weight of the V35B (FAA TCDS 3A15, section XI) [lb].
const MAXIMUM_WEIGHT_LB: f64 = 3400.0;
/// Standard empty weight of the example [lb].
const EMPTY_WEIGHT_LB: f64 = 2110.0;
/// CG range of the certificate sheet, landing gear extended: weight [lb],
/// forward and aft limit [in], straight lines between the points.
const CG_RANGE: [(f64, f64, f64); 3] = [
    (2900.0, 77.0, 85.7),
    (3000.0, 78.0, 85.7),
    (3400.0, 82.1, 84.4),
];
/// Rounding of the entered masses (0.1 kg) [kg].
const MASS_ROUNDING_KG: f64 = 0.05;
/// Hand sum against the program [m]: positions entered to the millimetre,
/// the shell integrated with another perimeter formula and step.
const CG_TOLERANCE_M: f64 = 1e-3;
/// Intervals of the numerical integrals of the hand sum.
const INTERVALS: usize = 4000;

/// The concentrated empty masses: kg, arm [in].
const EMPTY_ITEMS: [(&str, f64, f64); 17] = [
    ("engine group", 254.0, 24.0),
    ("propeller 63 + 5 lb", 68.0 * KG_PER_LB, 1.0),
    ("nose gear", 15.0, 14.0),
    ("main gear, both", 50.0, 94.0),
    ("battery 25 lb", 25.0 * KG_PER_LB, 45.0),
    ("firewall", 6.0, 1.27 / M_PER_IN),
    ("cabin structure", 75.0, 2.40 / M_PER_IN),
    ("panel, avionics", 27.0, 1.60 / M_PER_IN),
    ("front seats", 20.0, 87.0),
    ("rear seats", 14.0, 123.0),
    ("controls", 16.0, 90.0),
    ("doors, windows", 28.0, 2.45 / M_PER_IN),
    ("interior", 20.0, 2.60 / M_PER_IN),
    ("heating", 6.0, 1.45 / M_PER_IN),
    ("wiring", 9.0, 2.10 / M_PER_IN),
    ("fuel system", 5.0, 74.0),
    ("unusable fuel 2 x 3 gal", 36.0 * KG_PER_LB, 75.0),
];
/// Occupants and baggage: arms of the certificate sheet [in].
const ARM_FRONT_IN: f64 = 85.0;
const ARM_REAR_IN: f64 = 121.0;
const ARM_FUEL_IN: f64 = 75.0;
/// Case: front occupants, rear occupants (both), wing fuel [kg].
const LOADING: [(&str, f64, f64, f64); 4] = [
    ("A", 222.0, 161.7, 201.4),
    ("B", 154.0, 0.0, 201.4),
    ("C", 154.0, 154.0, 30.0),
    ("D", 77.0, 0.0, 30.0),
];

fn example() -> Built {
    let path =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/vtail4/VTAIL4_PROJECT.json");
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

/// Wing and V-tail with their control surfaces: (mass both sides [kg], x
/// [m]). Structure spread with chord squared at its chord fraction, a
/// control surface with its chord at 35 % behind the hinge line.
fn surfaces() -> Vec<(f64, f64)> {
    struct Surface {
        root_x: f64,
        half_span: f64,
        chord: [f64; 2],
        tip_offset: f64,
        mass: f64,
        cg_fraction: f64,
        /// y range, chord fraction, mass of one side.
        controls: &'static [(f64, f64, f64, f64)],
        /// Mass balance of one side: kg, y, ahead of the hinge line.
        balance: (f64, f64, f64, f64),
    }
    let wing = Surface {
        root_x: 83.1 * M_PER_IN - 0.25 * 2.196,
        half_span: 5.105,
        chord: [2.196, 1.098],
        tip_offset: 0.2745,
        mass: 200.0,
        cg_fraction: 0.33,
        controls: &[(0.62, 2.90, 0.25, 4.5), (2.95, 4.85, 0.25, 2.6)],
        balance: (1.2, 4.80, 0.08, 0.25),
    };
    let tail = Surface {
        root_x: 6.468,
        half_span: 68.0 * M_PER_IN,
        chord: [50.5 * M_PER_IN, 35.5 * M_PER_IN],
        tip_offset: 0.45,
        mass: 22.0,
        cg_fraction: 0.35,
        controls: &[(0.18, 1.68, 0.35, 3.0)],
        balance: (1.5, 1.65, 0.10, 0.35),
    };
    let mut rows = Vec::new();
    for s in [wing, tail] {
        let chord = |y: f64| s.chord[0] + (s.chord[1] - s.chord[0]) * y / s.half_span;
        let x =
            |y: f64, fraction: f64| s.root_x + s.tip_offset * y / s.half_span + fraction * chord(y);
        let controls: f64 = s.controls.iter().map(|c| 2.0 * c.3).sum();
        rows.push((
            s.mass - controls,
            weighted_mean(
                0.0,
                s.half_span,
                |y| chord(y).powi(2),
                |y| x(y, s.cg_fraction),
            ),
        ));
        for &(y0, y1, fraction, mass) in s.controls {
            let cg = 1.0 - fraction + 0.35 * fraction;
            rows.push((2.0 * mass, weighted_mean(y0, y1, chord, |y| x(y, cg))));
        }
        let (mass, y, ahead, fraction) = s.balance;
        rows.push((2.0 * mass, x(y, 1.0 - fraction) - ahead));
    }
    rows
}

/// Centre of gravity of the fuselage shell: perimeter of the ellipse (the
/// first terms of its series in the axis difference) aft of the firewall.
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
        let h = ((a - b) / (a + b)).powi(2);
        std::f64::consts::PI * (a + b) * (1.0 + h / 4.0 + h * h / 64.0)
    };
    weighted_mean(1.27, 7.80, perimeter, |x| x)
}

#[test]
fn masses_and_cg_against_a_hand_sum() {
    let built = example();
    let run = built.derived.mass_breakdown.as_ref().unwrap();
    let empty = EMPTY_WEIGHT_LB * KG_PER_LB;
    assert!((run.empty_mass_kg - empty).abs() < MASS_ROUNDING_KG);

    let mut rows: Vec<(f64, f64)> = EMPTY_ITEMS
        .iter()
        .map(|&(_, kg, arm)| (kg, arm * M_PER_IN))
        .collect();
    rows.extend(surfaces());
    // the sill longerons of the cabin opening are a modelled row
    let sill = run.cases[0]
        .rows
        .iter()
        .find(|r| r.name == "cabin_sill_longerons")
        .unwrap();
    rows.push((sill.mass_kg, sill.cg_m.unwrap()[0]));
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

    for (name, front, rear, fuel) in LOADING {
        let mass = run.empty_mass_kg + front + rear + fuel;
        let x = (moment
            + (front * ARM_FRONT_IN + rear * ARM_REAR_IN + fuel * ARM_FUEL_IN) * M_PER_IN)
            / mass;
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
            (case.cg_x_m - x).abs() < CG_TOLERANCE_M,
            "{name}: {} {x}",
            case.cg_x_m
        );
        // inside the range of the certificate sheet at the weight of the
        // case, and the project has this range (entered to 0.1 mm and 0.1 kg)
        let weight_lb = (entered_kg / KG_PER_LB).max(CG_RANGE[0].0);
        assert!(weight_lb <= MAXIMUM_WEIGHT_LB + MASS_ROUNDING_KG / KG_PER_LB);
        let forward = interpolate(&CG_RANGE.map(|(w, f, _)| (w, f)), weight_lb);
        let aft = interpolate(&CG_RANGE.map(|(w, _, a)| (w, a)), weight_lb);
        let arm = case.cg_x_m / M_PER_IN;
        assert!(
            forward < arm && arm < aft,
            "{name}: {arm} in, limits {forward} ... {aft}"
        );
        let entered = built.derived.cg_limits.as_ref().unwrap().at(entered_kg);
        for (entered, sheet) in entered.into_iter().zip([forward, aft]) {
            assert!((entered - sheet * M_PER_IN).abs() < 2e-4, "{name}");
        }
    }
}

#[test]
fn fixed_gear_and_v_tail_cases() {
    let built = example();
    let tail = built.project.components.horizontal_tail.as_ref().unwrap();
    assert_eq!(tail.role, HorizontalSurfaceRole::VTail);
    // fixed gear: flight and landing position are the same point, and the
    // seven landing conditions exist for every mass case
    let items = &built.project.mass_breakdown.as_ref().unwrap().items;
    let gear = items.iter().find(|i| i.name == "main_gear").unwrap();
    assert_eq!(gear.position, gear.extended_position);
    for (name, ..) in LOADING {
        let count = built
            .loads
            .wing
            .iter()
            .filter(|c| {
                ["479", "481", "485", "493"]
                    .iter()
                    .any(|p| c.title.starts_with(&format!("{name} {p}")))
            })
            .count();
        assert_eq!(count, 7, "{name}");
    }
    // both panels' signs and the combined input of AC 23-9
    for prefix in ["441+", "441-", "443+", "443-", "5d+", "5d-", "5f+", "5f-"] {
        assert!(
            built
                .loads
                .horizontal_tail
                .iter()
                .any(|c| c.title.starts_with(prefix)),
            "{prefix}"
        );
    }
}

/// The sized lay-ups: no errors, and every component meets strength,
/// stability and damage tolerance.
#[test]
fn run_without_errors_and_margins_above_one() {
    let built = example();
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    let run = summary::summarize(&built, &runs, "VTAIL4_PROJECT.json");
    for component in &run.components {
        assert_eq!(component.run_errors, 0, "{}", component.name);
    }
    for diagnostic in &run.diagnostics {
        // the posts are not checked for strength, and 23.399 is not
        // evaluated for two control axes
        let expected = match diagnostic.severity {
            CheckSeverity::Error => false,
            CheckSeverity::Warning => {
                ["window_posts", "v_tail_dual_controls"].contains(&diagnostic.check.as_str())
            }
            CheckSeverity::Info => true,
        };
        assert!(expected, "{diagnostic:?}");
    }
    for margin in &run.critical_margins {
        assert!(margin.strength.is_some() && margin.stability.is_some());
        for part in [
            &margin.strength,
            &margin.stability,
            &margin.damage_tolerance,
        ]
        .into_iter()
        .flatten()
        {
            assert!(part.margin >= 1.0, "{}: {part:?}", margin.component);
        }
    }
    let modes = run.modes.as_ref().unwrap();
    let elastic: Vec<f64> = modes
        .modes
        .iter()
        .filter(|m| !m.rigid_body)
        .map(|m| m.frequency_hz)
        .collect();
    assert_eq!(modes.modes.len() - elastic.len(), 6);
    assert!(elastic.windows(2).all(|w| w[0] <= w[1]) && elastic[0] > 1.0);
}
