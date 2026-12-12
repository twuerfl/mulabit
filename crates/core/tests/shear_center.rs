//! Shear-centre line of the lifting surfaces as a result of their sections
//! (docs/PROJECT.md "Shear-centre line").

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::output::json::SectionRun;
use mulabit_core::project::{self, build::ComponentKind, checks::CheckSeverity, summary, Built};
use std::path::PathBuf;

/// Distance of the line from the computed shear centres [fraction of the
/// local chord]: the tolerance of the fit (0.02) plus the last pass; a knot of
/// the line, where the fit cannot come closer, may lie a little further off
/// beside a step of the lay-up (Starship, y = 4.25 m: 0.0253).
const LINE_TOLERANCE_CHORD: f64 = 0.03;

fn example(file: &str) -> serde_json::Value {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples")
        .join(file);
    serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap()
}

fn built(value: &serde_json::Value) -> Built {
    project::build(&project::from_json(&value.to_string()).unwrap(), "t").unwrap()
}

/// (y, entered x, computed x behind the leading edge / chord) of the wing
fn wing_lines(built: &Built) -> Vec<(f64, f64, f64)> {
    let deck = built
        .decks
        .iter()
        .find(|d| d.kind == ComponentKind::Wing)
        .unwrap();
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let wing = &built.derived.wing;
    summary::run_deck(deck, &options)
        .output
        .sections
        .iter()
        .filter(|s| matches!(s.run, SectionRun::Wing))
        .filter_map(|s| {
            let x = s.solution.as_ref()?.shear_centre_x_cm? / 100.0;
            let y = s.position_m;
            let (chord, x_le) = wing.table_chord_at(y);
            Some((
                y,
                (wing.shear_center_x_at(y) - x_le) / chord,
                (s.leading_edge_x_m + x / s.x_factor - x_le) / chord,
            ))
        })
        .collect()
}

/// The loads of every example refer to the shear centres of its sections.
#[test]
fn line_runs_through_the_computed_shear_centres() {
    for file in [
        "legacy/LEGACY_PROJECT.json",
        "varieze/VARIEZE_PROJECT.json",
        "vtail4/VTAIL4_PROJECT.json",
        "starship/STARSHIP_PROJECT.json",
    ] {
        let lines = wing_lines(&built(&example(file)));
        assert!(lines.len() > 5, "{file}");
        for (y, line, computed) in lines {
            assert!(
                (line - computed).abs() < LINE_TOLERANCE_CHORD,
                "{file} y = {y}: {line} vs {computed}"
            );
        }
    }
}

/// A prescribed line stays as it is and is reported where it misses the
/// sections; the computed one raises no warning.
#[test]
fn prescribed_line_off_the_sections_is_reported() {
    let mut value = example("legacy/LEGACY_PROJECT.json");
    let severity = |value: &serde_json::Value| {
        let built = built(value);
        let options = RunOptions {
            params: project::params(&built.project),
            ..Default::default()
        };
        let runs = summary::run_decks(&built, &options);
        summary::summarize(&built, &runs, "t")
            .diagnostics
            .into_iter()
            .find(|d| d.check == "shear_center" && d.component == "wing")
            .unwrap()
            .severity
    };
    assert_eq!(severity(&value), CheckSeverity::Info);
    value["components"]["wing"]["shear_center_chord_fraction"] = 0.45.into();
    assert_eq!(severity(&value), CheckSeverity::Warning);
    for (_, line, _) in wing_lines(&built(&value)) {
        assert!((line - 0.45).abs() < 1e-3, "{line}");
    }
}

/// Without cross-sections there is nothing to compute the line from.
#[test]
fn surface_without_sections_needs_a_prescribed_line() {
    let mut value = example("legacy/LEGACY_PROJECT.json");
    let wing = value["components"]["wing"].as_object_mut().unwrap();
    wing["structure"]
        .as_array_mut()
        .unwrap()
        .retain(|s| s["type"] != "wing_sections");
    let error = project::build(&project::from_json(&value.to_string()).unwrap(), "t")
        .expect_err("no sections")
        .to_string();
    assert!(error.contains("shear_center_chord_fraction"), "{error}");
}

/// Lay-ups with many plies in many zones: every shell keeps its layers
/// (the original's list of 200 words for all shells dropped them).
#[test]
fn many_ply_groups_keep_their_shells() {
    let mut value = example("legacy/LEGACY_PROJECT.json");
    let smallest = |value: &serde_json::Value| wing_lines(&built(value)).len();
    let stations = smallest(&value);
    for stack in value["laminates"]["stacks"].as_array_mut().unwrap() {
        let layers = stack["layers"].as_array_mut().unwrap();
        // the same plies in many thin groups of alternating direction
        let ply = layers.iter().find(|l| l["ply"].is_string()).cloned();
        if let Some(ply) = ply {
            for k in 0..24 {
                let mut layer = ply.clone();
                layer
                    .as_object_mut()
                    .unwrap()
                    .remove("thickness_distribution");
                layer["count"] = 1.into();
                layer["angle_deg"] = (if k % 2 == 0 { 0.0 } else { 45.0 }).into();
                layers.push(layer);
            }
        }
    }
    assert_eq!(smallest(&value), stations);
}
