//! The drag penalties entered in the examples are those of their measured
//! points (`aerodynamics.drag_measurements`).

use mulabit_core::project::{drag_fit, from_json};

/// Largest difference of a share after a small change of the section solver
/// [-]; beyond it the examples and their tables are to be renewed.
const SHARE_TOLERANCE: f64 = 0.03;

fn check(path: &str, largest_deviation: f64) {
    let text = std::fs::read_to_string(format!("../../examples/{path}")).unwrap();
    let project = from_json(&text).unwrap();
    let fit = drag_fit::compute(&project).unwrap();
    let entered = project.aerodynamics.drag_penalty.as_ref().unwrap();
    let induced = entered.induced_fraction.unwrap_or(0.0);
    assert!(
        (fit.fraction - entered.fraction).abs() < SHARE_TOLERANCE
            && (fit.induced_fraction - induced).abs() < SHARE_TOLERANCE,
        "{path}: {} {}",
        fit.fraction,
        fit.induced_fraction
    );
    assert!(
        fit.deviation < largest_deviation,
        "{path}: {}",
        fit.deviation
    );
    let mut applied = project.clone();
    drag_fit::apply(&mut applied, &fit);
    let penalty = applied.aerodynamics.drag_penalty.unwrap();
    assert_eq!(penalty.landing_gear_area_m2, entered.landing_gear_area_m2);
    assert_eq!(penalty.fraction, fit.fraction);
}

#[test]
fn legacy() {
    check("legacy/LEGACY_PROJECT.json", 0.03);
}

#[test]
fn varieze() {
    check("varieze/VARIEZE_PROJECT.json", 0.05);
}

#[test]
fn starship() {
    check("starship/STARSHIP_PROJECT.json", 0.03);
}

#[test]
fn vtail4() {
    check("vtail4/VTAIL4_PROJECT.json", 0.04);
}
