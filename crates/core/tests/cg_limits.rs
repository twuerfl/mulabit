//! Centre-of-gravity limits that depend on the mass (docs/PROJECT.md
//! "Centre-of-gravity limits"): interpolation by hand, the same loads as
//! the constant form for a list of equal points, the limits of the load
//! cases, and the diagnostics.

use mulabit_core::consts::M_PER_IN;
use mulabit_core::project::{
    self, checks::CheckSeverity, CgLimitPoint, CgLimits, CgPosition, ConstantCgLimits, Project,
};
use std::path::PathBuf;

/// Rounding of the hand values [m].
const HAND_TOLERANCE_M: f64 = 1e-12;

fn example() -> Project {
    let path =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/vtail4/VTAIL4_PROJECT.json");
    project::load(&path).unwrap().project
}

fn point(mass_kg: f64, forward_in: f64, aft_in: f64) -> CgLimitPoint {
    CgLimitPoint {
        mass_kg,
        forward: CgPosition::XM(forward_in * M_PER_IN),
        aft: CgPosition::XM(aft_in * M_PER_IN),
    }
}

fn with_limits(limits: CgLimits) -> project::Built {
    let mut project = example();
    project.cg_limits = Some(limits);
    project::build(&project, "").unwrap()
}

#[test]
fn limits_interpolated_by_hand() {
    // entered in any order
    let built = with_limits(CgLimits::ByMass(vec![
        point(1600.0, 82.0, 84.0),
        point(1200.0, 77.0, 86.0),
        point(1400.0, 78.0, 86.0),
    ]));
    let limits = built.derived.cg_limits.as_ref().unwrap();
    for (mass, forward, aft) in [
        (900.0, 77.0, 86.0),  // below the lightest point: constant
        (1200.0, 77.0, 86.0), // a point
        (1250.0, 77.25, 86.0),
        (1400.0, 78.0, 86.0),
        (1550.0, 81.0, 84.5), // 3/4 of the way
        (2000.0, 82.0, 84.0), // above the heaviest point: constant
    ] {
        let [f, a] = limits.at(mass);
        assert!((f - forward * M_PER_IN).abs() < HAND_TOLERANCE_M, "{mass}");
        assert!((a - aft * M_PER_IN).abs() < HAND_TOLERANCE_M, "{mass}");
    }
    let [f, a] = limits.outer_range();
    assert!((f - 77.0 * M_PER_IN).abs() < HAND_TOLERANCE_M);
    assert!((a - 86.0 * M_PER_IN).abs() < HAND_TOLERANCE_M);
}

#[test]
fn equal_points_give_the_loads_of_the_constant_form() {
    let pair = |f: f64, a: f64| (CgPosition::XM(f * M_PER_IN), CgPosition::XM(a * M_PER_IN));
    let (forward, aft) = pair(77.0, 85.7);
    let constant = with_limits(CgLimits::Constant(ConstantCgLimits { forward, aft }));
    let list = with_limits(CgLimits::ByMass(vec![
        point(1000.0, 77.0, 85.7),
        point(1500.0, 77.0, 85.7),
    ]));
    assert_eq!(constant.loads, list.loads);
}

#[test]
fn generator_uses_the_limit_at_the_mass_of_the_case() {
    // the 1542.2 kg of case A lie above the last point, the others below
    // the first: 80 ... 82 in against 78 ... 85 in
    let built = with_limits(CgLimits::ByMass(vec![
        point(1320.0, 78.0, 85.0),
        point(1500.0, 80.0, 82.0),
    ]));
    let report = built.loads.report.as_ref().unwrap();
    let mut seen = [false; 2];
    for case in report.cases.iter().filter(|c| c.component == "V-Leitwerk") {
        let heavy = case.mass_case.as_deref() == Some("A");
        let (forward, aft) = if heavy { (80.0, 82.0) } else { (78.0, 85.0) };
        let expected = if case.detail.contains("SP vorn") {
            forward
        } else {
            aft
        };
        let text = format!("({:.3} m)", expected * M_PER_IN);
        assert!(
            case.detail.contains(&text),
            "{}: {}",
            case.title,
            case.detail
        );
        seen[usize::from(heavy)] = true;
    }
    assert_eq!(seen, [true; 2]);
}

#[test]
fn diagnostics_of_the_points() {
    let check = |points: Vec<CgLimitPoint>| {
        let built = with_limits(CgLimits::ByMass(points));
        project::checks::check(&built.project, &built.derived, Some(&built.loads))
            .into_iter()
            .filter(|d| d.check == "cg_limits")
            .collect::<Vec<_>>()
    };
    let errors = |points| {
        check(points)
            .iter()
            .filter(|d| d.severity == CheckSeverity::Error)
            .count()
    };
    assert_eq!(errors(Vec::new()), 1);
    assert_eq!(errors(vec![point(1542.2, 85.0, 84.0)]), 1);
    assert_eq!(
        errors(vec![point(1542.2, 80.0, 84.0), point(1542.2, 80.0, 84.0)]),
        1
    );
    // a corner without a mass case is named, one with a case is not
    let notes = check(vec![
        point(1312.5, 77.0, 85.7),
        point(1400.0, 78.0, 85.7),
        point(1542.2, 82.1, 84.4),
    ]);
    assert_eq!(notes.len(), 1);
    assert!(
        notes[0].message.contains(": 1400 kg"),
        "{}",
        notes[0].message
    );
}

#[test]
fn both_forms_are_read() {
    let constant: CgLimits =
        serde_json::from_str(r#"{"forward": {"x_m": 2.0}, "aft": {"mac_pct": 25.0}}"#).unwrap();
    assert!(matches!(constant, CgLimits::Constant(_)));
    let list: CgLimits = serde_json::from_str(
        r#"[{"mass_kg": 1000.0, "forward": {"x_m": 2.0}, "aft": {"x_m": 2.2}}]"#,
    )
    .unwrap();
    assert!(matches!(list, CgLimits::ByMass(p) if p.len() == 1));
    let error = serde_json::from_str::<CgLimits>(r#"{"forward": {"x_m": 2.0}}"#).unwrap_err();
    assert!(error.to_string().contains("mass_kg"), "{error}");
}
