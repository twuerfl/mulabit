//! Synthetic project with a V-tail (public Legacy example, tails replaced).

use serde_json::{json, Value};
use std::path::PathBuf;

/// The Legacy example with a V-tail of round dimensions (no real
/// aircraft).
pub fn v_tail_json(dihedral_deg: f64) -> Value {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/base_projects/legacy/LEGACY_PROJECT.json");
    let mut p: Value = serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
    p["name"] = json!("V-tail test");
    p["components"]
        .as_object_mut()
        .unwrap()
        .remove("vertical_tail");
    p["load_cases"]["regulation"]
        .as_object_mut()
        .unwrap()
        .remove("fin_aspect_ratio_factor");
    if let Some(targets) = p["stiffness_targets"].as_array_mut() {
        targets.retain(|t| t["component"] != "vertical_tail");
    }
    let tail = &mut p["components"]["horizontal_tail"];
    tail["role"] = json!("v_tail");
    tail["placement"]["dihedral_deg"] = json!(dihedral_deg);
    tail["mass_kg"] = json!(12.0);
    tail["planform"]["chord"] =
        json!([{"y_m": 0.0, "chord_m": 0.9}, {"y_m": 1.279, "chord_m": 0.6}]);
    let surface = &mut tail["control_surfaces"][0];
    surface["name"] = json!("ruddervator");
    surface["label"] = json!("V-Ruder");
    surface["deflection_limits_deg"] =
        json!({"trailing_edge_down_deg": 30.0, "trailing_edge_up_deg": 30.0});
    surface["ruddervator"] = json!({
        "elevator_limits_deg": {"trailing_edge_down_deg": 20.0, "trailing_edge_up_deg": 20.0},
        "rudder_limit_deg": 20.0,
        "rudder_pilot_control": {"kind": "pedals", "hinge_moment_per_pilot_force_m": 0.18}
    });
    p
}
