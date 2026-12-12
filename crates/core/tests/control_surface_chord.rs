//! Chord of a control surface at both ends and flaps nested under the wing
//! (docs/PROJECT.md "Control surfaces").

use mulabit_core::project::{self, checks::CheckSeverity, Built};
use serde_json::{json, Value};
use std::path::PathBuf;

fn legacy() -> Value {
    let path =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/legacy/LEGACY_PROJECT.json");
    serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap()
}

fn flap(value: &mut Value) -> &mut serde_json::Map<String, Value> {
    value["components"]["wing"]["control_surfaces"]
        .as_array_mut()
        .unwrap()
        .iter_mut()
        .find(|s| s["name"] == "flap")
        .unwrap()
        .as_object_mut()
        .unwrap()
}

fn built(value: &Value) -> Result<Built, String> {
    let project = project::from_json(&value.to_string()).map_err(|e| e.to_string())?;
    project::build(&project, "t").map_err(|e| e.to_string())
}

/// The flap with the chords its percentage gives at the ends of a straight
/// tapered wing is the same flap.
#[test]
fn chords_at_the_ends_equal_the_percentage() {
    let mut value = legacy();
    let reference = built(&value).unwrap();
    let wing = &reference.derived.wing;
    let (pct, y0, y1) = {
        let f = flap(&mut value);
        let get = |k: &str| f[k].as_f64().unwrap();
        (get("chord_pct"), get("y_start_m"), get("y_end_m"))
    };
    let f = flap(&mut value);
    f.remove("chord_pct");
    f.insert(
        "chord_m".into(),
        json!({"inner": pct / 100.0 * wing.chord_at(y0).0, "outer": pct / 100.0 * wing.chord_at(y1).0}),
    );
    let same = built(&value).unwrap();
    let load = |b: &Built| {
        let s = b.surfaces.iter().find(|s| s.name == "flap").unwrap();
        (
            s.area_m2,
            s.cases
                .iter()
                .map(|c| c.hinge_moment_n_m.abs())
                .fold(0.0, f64::max),
        )
    };
    let (a, b) = (load(&reference), load(&same));
    assert!((a.0 / b.0 - 1.0).abs() < 1e-3, "{a:?} {b:?}");
    assert!((a.1 / b.1 - 1.0).abs() < 5e-3, "{a:?} {b:?}");
}

/// A flap of constant chord: area = chord times span; ahead of the rear web
/// only when nested.
#[test]
fn constant_chord_flap_under_the_wing() {
    let mut value = legacy();
    let f = flap(&mut value);
    f.remove("chord_pct");
    f.insert("chord_m".into(), json!({"inner": 0.5, "outer": 0.5}));
    let span = f["y_end_m"].as_f64().unwrap() - f["y_start_m"].as_f64().unwrap();
    let has = |b: &Built, check: &str, severity| {
        b.diagnostics
            .iter()
            .any(|d| d.check == check && d.severity == severity)
    };
    let open = built(&value).unwrap();
    assert!(has(&open, "hinge_behind_web", CheckSeverity::Error));
    flap(&mut value).insert("nested".into(), true.into());
    let nested = built(&value).unwrap();
    assert!(!has(&nested, "hinge_behind_web", CheckSeverity::Error));
    assert!(has(&nested, "nested_flap", CheckSeverity::Info));
    let s = nested.surfaces.iter().find(|s| s.name == "flap").unwrap();
    assert!((s.area_m2 - 0.5 * span).abs() < 1e-6, "{}", s.area_m2);
}

#[test]
fn contradictory_chords_are_errors() {
    let mut value = legacy();
    flap(&mut value).insert("chord_m".into(), json!({"inner": 0.3, "outer": 0.2}));
    assert!(built(&value)
        .unwrap_err()
        .contains("either as chord_pct or as chord_m"));
    flap(&mut value).remove("chord_pct");
    flap(&mut value).insert("chord_m".into(), json!({"inner": 9.0, "outer": 0.2}));
    assert!(built(&value).unwrap_err().contains("chord_m.inner"));
}
