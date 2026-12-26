//! Cabin pressure of a project (docs/PROJECT.md "Cabin pressure") on the
//! public example `examples/starship/STARSHIP_OPTIMIZED_PROJECT.json`:
//! superposition on the load cases, the pressure-only case, the range
//! between the bulkheads, input errors.

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::project::{self, ply_strength, summary, Project};
use std::path::PathBuf;

/// Vessel loads against p r with the radius of the computed contour.
const RELATIVE: f64 = 5e-3;

fn example() -> Project {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/starship/STARSHIP_OPTIMIZED_PROJECT.json");
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

fn with_pressure(change: impl FnOnce(&mut project::Pressurization)) -> Project {
    let mut p = example();
    let fuselage = p.components.fuselage.as_mut().unwrap();
    change(fuselage.pressurization.as_mut().unwrap());
    p
}

fn plies(p: &Project) -> ply_strength::PlyStrengthReport {
    let built = project::build(p, "test").unwrap();
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    ply_strength::evaluate(&built, &summary::run_decks(&built, &options))
}

#[test]
fn pressure_is_superposed_between_the_bulkheads() {
    let mut without = example();
    without.components.fuselage.as_mut().unwrap().pressurization = None;
    // a hundred times the pressure: the pressure alone governs everywhere
    let extreme = with_pressure(|p| p.max_differential_kpa *= 100.0);
    let (without, with, extreme) = (plies(&without), plies(&example()), plies(&extreme));
    let (forward, aft, radius, p) = (2.413, 10.554, 889.0, 0.0579);
    let mut pressurized = 0;
    for ((a, b), c) in without
        .stations
        .iter()
        .zip(&with.stations)
        .zip(&extreme.stations)
    {
        assert_eq!((&a.component, a.station_m), (&b.component, b.station_m));
        let inside = matches!(
            b.component.as_str(),
            "fuselage/forward" | "fuselage/carry_through"
        ) && (forward..=aft).contains(&b.station_m);
        if !inside {
            assert_eq!(a, b);
            continue;
        }
        pressurized += 1;
        // the cases without pressure remain
        assert!(b.margin.unwrap() <= a.margin.unwrap() + 1e-12);
        assert_eq!(c.load_case, None, "{c:?}");
        assert_eq!(
            c.load_case_title.as_deref(),
            Some("Innendruck 1.33 Δp allein")
        );
        // radius of the contour: the larger half extent of the section
        let fuselage = example().components.fuselage.unwrap();
        let height = fuselage.height_at(b.station_m).unwrap();
        let half_extent = (fuselage.half_width_at(b.station_m).unwrap())
            .max(0.5 * (height.upper_m + height.lower_m));
        let hoop = 1.33 * p * 1e3 * half_extent;
        let ny = c.ny_n_per_mm.unwrap() / 100.0;
        assert!((ny / hoop - 1.0).abs() < RELATIVE, "{ny} {hoop}");
        if (3.988..=8.23).contains(&b.station_m) {
            let hoop = 1.33 * 100.0 * p * radius;
            let (nx, ny) = (c.nx_n_per_mm.unwrap(), c.ny_n_per_mm.unwrap());
            assert!((ny / hoop - 1.0).abs() < RELATIVE, "{ny} {hoop}");
            assert!((nx / (0.5 * ny) - 1.0).abs() < 1e-12);
        }
    }
    assert!(pressurized > 10);
}

#[test]
fn input_errors_name_the_field() {
    for (change, field) in [
        (
            (|p| p.aft_bulkhead.frame = "nowhere".into()) as fn(&mut project::Pressurization),
            "aft_bulkhead.frame",
        ),
        (
            |p| p.forward_bulkhead.stack = Some("nothing".into()),
            "forward_bulkhead.stack",
        ),
        (
            |p| p.aft_bulkhead.dome_radius_m = Some(0.0),
            "aft_bulkhead.dome_radius_m",
        ),
        (|p| p.max_differential_kpa = -1.0, "max_differential_kpa"),
        (
            |p| std::mem::swap(&mut p.forward_bulkhead, &mut p.aft_bulkhead),
            "aft_bulkhead.frame",
        ),
    ] {
        let errors = project::validate(&with_pressure(change));
        let text = format!("{errors:?}");
        assert!(
            text.contains(&format!("components.fuselage.pressurization.{field}")),
            "{field}: {text}"
        );
    }
}
