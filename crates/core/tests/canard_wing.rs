//! Lift of the horizontal surface in the wing cases and wash of a canard on
//! the wing (docs/PROJECT.md "Horizontal surface and wing").

use mulabit_core::aero::nonplanar::{induced_angles, Strip};
use mulabit_core::project::{self, canard::CanardWash, Built};
use serde_json::Value;
use std::f64::consts::PI;
use std::path::PathBuf;

const G0: f64 = 9.80665;

fn example(name: &str) -> Value {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples")
        .join(name);
    serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap()
}

fn built(value: &Value) -> Built {
    project::build(&project::from_json(&value.to_string()).unwrap(), "t").unwrap()
}

/// Far behind an elliptically loaded straight wing the downwash over the
/// span is constant, 2 C_L/(pi A) = 2 (L/q)/(pi b^2).
#[test]
fn downwash_far_behind_an_elliptic_load() {
    let (half_span, count) = (5.0, 200);
    let edge = |k: usize| half_span * (0.5 * PI * k as f64 / count as f64).sin();
    let strip = |y0: f64, y1: f64, x: f64| Strip {
        a: [x, y0, 0.0],
        b: [x, y1, 0.0],
        chord_m: 1.0,
        normal: [0.0, 0.0, 1.0],
        lift_slope_per_rad: 2.0 * PI,
    };
    let strips: Vec<Strip> = (0..count)
        .map(|k| strip(edge(k), edge(k + 1), 0.0))
        .collect();
    let raw: Vec<f64> = strips
        .iter()
        .map(|s| {
            let y = 0.5 * (s.a[1] + s.b[1]) / half_span;
            (1.0 - y * y).sqrt() * (s.b[1] - s.a[1])
        })
        .collect();
    let total = 2.0 * raw.iter().sum::<f64>();
    let unit: Vec<f64> = raw.iter().map(|l| l / total).collect();
    let expected = -2.0 / (PI * (2.0 * half_span).powi(2));
    // control points midway between two wake vortices
    let at: Vec<Strip> = [20, 60, 100, 140]
        .iter()
        .map(|&k| strip(edge(k), edge(k + 1), 1000.0))
        .collect();
    for angle in induced_angles(&strips, &unit, &at) {
        assert!((angle / expected - 1.0).abs() < 0.02, "{angle} {expected}");
    }
}

/// Lift loss, moment arm and upwash against a separate lattice with four
/// rows and 30 strips per half (not part of the program). It was run with the
/// section lift slope 0.95 x 2 pi for every surface, so the examples get it too.
#[test]
fn wash_agrees_with_a_separate_lattice() {
    for (name, loss, arm, upwash) in [
        ("varieze/VARIEZE_PROJECT.json", 0.357, -0.144, 0.059),
        ("starship/STARSHIP_PROJECT.json", 0.637, -1.181, 0.080),
    ] {
        let mut value = example(name);
        for (_, component) in value["components"].as_object_mut().unwrap() {
            if let Some(slope) = component.get_mut("lift_slope_fraction_of_2pi") {
                *slope = 0.95.into();
            }
        }
        let b = built(&value);
        let wash = CanardWash::new(&b.project, &b.derived).unwrap();
        let c = wash.coefficients;
        assert!((c.lift_loss - loss).abs() < 0.03, "{name} {c:?}");
        assert!((c.moment_arm_m / arm - 1.0).abs() < 0.12, "{name} {c:?}");
        assert!((wash.upwash_slope - upwash).abs() < 0.005, "{name}");
    }
}

/// The wing carries n W less the lift of the horizontal surface: the point
/// loads of the half wing (without fins, whose root load comes on top) add
/// up to -L/2 in every symmetric flight case.
#[test]
fn wing_and_horizontal_surface_carry_n_w() {
    for name in ["varieze/VARIEZE_PROJECT.json", "legacy/LEGACY_PROJECT.json"] {
        let mut value = example(name);
        if name.starts_with("varieze") {
            value["components"]
                .as_object_mut()
                .unwrap()
                .remove("vertical_tail");
        }
        let b = built(&value);
        let mut checked = 0;
        for case in &b.loads.wing {
            if case.landing_lift_fraction.is_some()
                || case.tail_correction
                || !(case.title.contains("Manoever") || case.title.contains("Boe"))
            {
                continue;
            }
            let sum: f64 = case.point_loads.iter().map(|l| l.force_n).sum();
            assert!(
                (sum + 0.5 * case.horizontal_lift_n).abs() < 2.0,
                "{name} {}: {sum} {}",
                case.title,
                case.horizontal_lift_n
            );
            let weight = case.load_factor * b.project.mass_cases[case.mass_case].mass_kg * G0;
            let share = case.horizontal_lift_n / weight;
            if case.title.contains("Manoever VA") {
                // canard: part of the lift; aft tail at the forward CG: download
                if name.starts_with("varieze") {
                    assert!(share > 0.05 && share < 0.35, "{share}");
                } else {
                    assert!(share < 0.0 && share > -0.15, "{share}");
                }
            }
            checked += 1;
        }
        assert!(checked >= 5, "{checked}");
    }
}

/// The regulation asks for a flight test of the load distribution; the
/// project check says so for a canard and only there.
#[test]
fn flight_test_is_named_for_a_canard() {
    let has = |name: &str| {
        built(&example(name))
            .diagnostics
            .iter()
            .any(|d| d.check == "canard_flight_test")
    };
    assert!(has("varieze/VARIEZE_PROJECT.json"));
    assert!(!has("legacy/LEGACY_PROJECT.json"));
}

/// Compressibility and altitude of the gusts against hand values: A = 6.8,
/// half-chord sweep 20 deg, M 0.5: (2 + sqrt(4 + 6.8^2 1.13247)) /
/// (2 + sqrt(4 + 6.8^2 0.88247)) = 9.50770 / 8.69292 = 1.09373. ISA at
/// 20 000 ft: 316.0 m/s and 0.6527 kg/m^3 (ISO 2533 tables).
#[test]
fn gust_air_at_altitude() {
    use mulabit_core::consts::{isa_density, isa_speed_of_sound};
    use mulabit_core::project::regulation::cs23::{
        SlopePlanform, GUST_FULL_VELOCITY_ALTITUDE_M as ALTITUDE,
    };
    let planform = SlopePlanform {
        aspect_ratio: 6.8,
        half_chord_sweep_tan: 20f64.to_radians().tan(),
    };
    assert!((planform.compressibility_ratio(0.5) - 1.09373).abs() < 1e-4);
    assert_eq!(planform.compressibility_ratio(0.0), 1.0);
    assert!((isa_speed_of_sound(ALTITUDE) - 316.0).abs() < 0.1);
    assert!((isa_density(ALTITUDE) - 0.6527).abs() < 2e-4);
}
