//! In-process JSON-RPC tests of the MCP server on the public example
//! (examples/legacy) and temporary copies of it.

use mulabit_mcp::{serve, Server, PROTOCOL_VERSIONS};
use serde_json::{json, Value};
use std::path::{Path, PathBuf};

fn example(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/legacy")
        .join(name)
}

/// The Legacy before its sizing (crates/core/tests/base_projects/README.md).
fn base_legacy() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../core/tests/base_projects/legacy/LEGACY_PROJECT.json")
}

/// A fresh scratch directory per test.
fn scratch(test: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("mulabit-mcp-{}-{test}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

/// Send one request; the response and the notifications sent meanwhile.
fn request(server: &mut Server, id: u64, method: &str, params: Value) -> (Value, Vec<Value>) {
    let mut notes = Vec::new();
    let line =
        json!({ "jsonrpc": "2.0", "id": id, "method": method, "params": params }).to_string();
    let response = server
        .handle_line(&line, &mut |n| notes.push(n))
        .expect("a request is answered");
    assert_eq!(response["id"], id);
    assert_eq!(response["jsonrpc"], "2.0");
    (response, notes)
}

/// Call a tool; (structuredContent, isError, text).
fn call(server: &mut Server, name: &str, arguments: Value) -> (Value, bool, String) {
    let (response, _) = request(
        server,
        7,
        "tools/call",
        json!({ "name": name, "arguments": arguments }),
    );
    let result = &response["result"];
    let text = result["content"][0]["text"].as_str().unwrap().to_string();
    // text = one summary line + the same JSON
    let (summary, json_text) = text.split_once('\n').unwrap();
    assert!(!summary.is_empty());
    let parsed: Value = serde_json::from_str(json_text).unwrap();
    assert_eq!(parsed, result["structuredContent"]);
    (
        result["structuredContent"].clone(),
        result["isError"].as_bool().unwrap(),
        text,
    )
}

fn p(path: &Path) -> String {
    path.display().to_string()
}

#[test]
fn initialize_and_list_tools() {
    let mut server = Server::new();
    let (r, _) = request(
        &mut server,
        1,
        "initialize",
        json!({ "protocolVersion": "2025-03-26", "capabilities": {}, "clientInfo": { "name": "test", "version": "0" } }),
    );
    assert_eq!(r["result"]["protocolVersion"], "2025-03-26");
    assert_eq!(server.protocol_version(), Some("2025-03-26"));
    assert_eq!(r["result"]["serverInfo"]["name"], "mulabit-mcp");
    assert!(r["result"]["capabilities"]["tools"].is_object());
    // an unknown revision gets the newest
    let (r, _) = request(
        &mut Server::new(),
        1,
        "initialize",
        json!({ "protocolVersion": "1999-01-01" }),
    );
    assert_eq!(r["result"]["protocolVersion"], PROTOCOL_VERSIONS[0]);
    // notifications get no answer
    let note = json!({ "jsonrpc": "2.0", "method": "notifications/initialized" }).to_string();
    assert!(server.handle_line(&note, &mut |_| {}).is_none());
    let (r, _) = request(&mut server, 2, "ping", json!({}));
    assert_eq!(r["result"], json!({}));
    let (r, _) = request(&mut server, 3, "tools/list", json!({}));
    let tools = r["result"]["tools"].as_array().unwrap();
    let names: Vec<&str> = tools.iter().map(|t| t["name"].as_str().unwrap()).collect();
    for expected in [
        "project_check",
        "project_run",
        "project_build",
        "project_get",
        "project_set",
        "library_list",
        "library_show",
        "library_import",
        "optimize",
        "optimize_list_variables",
        "set_inactive_variables",
        "modes",
        "schema",
        "run_deck",
    ] {
        assert!(names.contains(&expected), "{expected} missing in {names:?}");
    }
    for t in tools {
        assert_eq!(t["inputSchema"]["type"], "object", "{}", t["name"]);
        assert!(t["description"].as_str().unwrap().len() > 20);
    }
    // protocol errors
    let (r, _) = request(&mut server, 4, "nonsense", json!({}));
    assert_eq!(r["error"]["code"], -32601);
    let (r, _) = request(&mut server, 5, "tools/call", json!({ "name": "nonsense" }));
    assert_eq!(r["error"]["code"], -32602);
    let r = server.handle_line("{not json", &mut |_| {}).unwrap();
    assert_eq!(r["error"]["code"], -32700);
    // tool argument errors are tool results with a structured error
    let (data, is_error, _) = call(&mut server, "project_run", json!({ "projekt": "x" }));
    assert!(is_error);
    assert_eq!(data["error"]["code"], "invalid_arguments");
    assert_eq!(data["error"]["path"], "arguments.projekt");
    let (data, is_error, _) = call(&mut server, "project_run", json!({}));
    assert!(is_error);
    assert_eq!(data["error"]["path"], "arguments.project");
    let (data, is_error, _) = call(
        &mut server,
        "project_run",
        json!({ "project": "/nowhere/p.json" }),
    );
    assert!(is_error);
    assert_eq!(data["error"]["code"], "io_error");
}

#[test]
fn stdio_transport_answers_line_by_line_and_ends_with_the_input() {
    let input = [
        json!({ "jsonrpc": "2.0", "id": 1, "method": "initialize", "params": { "protocolVersion": "2025-06-18" } }),
        json!({ "jsonrpc": "2.0", "method": "notifications/initialized" }),
        json!({ "jsonrpc": "2.0", "id": 2, "method": "tools/call",
                "params": { "name": "schema", "arguments": { "kind": "library" } } }),
    ]
    .iter()
    .map(Value::to_string)
    .collect::<Vec<_>>()
    .join("\n");
    let mut out = Vec::new();
    serve(input.as_bytes(), &mut out).unwrap();
    let lines: Vec<Value> = String::from_utf8(out)
        .unwrap()
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    assert_eq!(lines.len(), 2);
    assert_eq!(lines[0]["id"], 1);
    assert_eq!(lines[1]["id"], 2);
    assert_eq!(lines[1]["result"]["isError"], false);
    assert!(lines[1]["result"]["structuredContent"]["definitions"].is_array());
}

#[test]
fn project_run_summary_and_component_detail() {
    let mut server = Server::new();
    let project = p(&example("LEGACY_PROJECT.json"));
    let (data, is_error, text) = call(&mut server, "project_run", json!({ "project": project }));
    assert!(!is_error, "{text}");
    assert_eq!(data["margin_kind"], "rf");
    assert_eq!(data["load_basis"], "limit");
    let components = data["components"].as_array().unwrap();
    let keys: Vec<&str> = components
        .iter()
        .map(|c| c["component"].as_str().unwrap())
        .collect();
    assert_eq!(
        keys,
        [
            "wing",
            "horizontal_tail",
            "vertical_tail",
            "fuselage/rear",
            "fuselage/forward",
            "fuselage/carry_through"
        ]
    );
    for c in components {
        assert!(c["governing"]["margin"].as_f64().unwrap() > 1.0, "{c}");
        assert!(c["governing"].get("mos").is_none());
    }
    let governing = data["governing"]["margin"].as_f64().unwrap();
    let smallest = components
        .iter()
        .map(|c| c["governing"]["margin"].as_f64().unwrap())
        .fold(f64::INFINITY, f64::min);
    assert!(governing <= smallest);
    assert_eq!(data["diagnostics"]["counts"]["error"], 0);
    assert!(
        data["modes"]["first_elastic_modes"]
            .as_array()
            .unwrap()
            .len()
            >= 3
    );
    // the default answer stays small
    assert!(text.len() < 20_000, "{}", text.len());

    let (detail, is_error, text) = call(
        &mut server,
        "project_run",
        json!({ "project": project, "component": "wing", "include": ["stations", "buckling"] }),
    );
    assert!(!is_error, "{text}");
    assert_eq!(detail["component"], "wing");
    let stations = detail["stations"].as_array().unwrap();
    assert!(stations.len() > 5);
    let min = stations
        .iter()
        .filter_map(|s| s["margin"].as_f64())
        .fold(f64::INFINITY, f64::min);
    assert_eq!(min, components[0]["governing"]["margin"].as_f64().unwrap());
    assert!(detail["buckling_zones"]
        .as_array()
        .unwrap()
        .iter()
        .any(|z| z["component"] == "wing/aileron"));
    assert!(detail.get("load_cases").is_none());
    // a fuselage segment by its name
    let (detail, is_error, _) = call(
        &mut server,
        "project_run",
        json!({ "project": project, "component": "rear" }),
    );
    assert!(!is_error);
    assert_eq!(detail["component"], "fuselage/rear");
    assert!(!detail["load_cases"].as_array().unwrap().is_empty());
    assert!(!detail["section_loads"].as_array().unwrap().is_empty());
    assert!(!detail["stations"].as_array().unwrap().is_empty());
    let (data, is_error, _) = call(
        &mut server,
        "project_run",
        json!({ "project": project, "component": "canard" }),
    );
    assert!(is_error);
    assert_eq!(data["error"]["code"], "not_found");
}

#[test]
fn set_validate_round_trip_on_a_copy() {
    let dir = scratch("set");
    let file = dir.join("p.json");
    std::fs::copy(example("LEGACY_PROJECT.json"), &file).unwrap();
    let original = std::fs::read(&file).unwrap();
    let mut server = Server::new();
    let project = p(&file);
    let (data, is_error, _) = call(&mut server, "project_check", json!({ "project": project }));
    assert!(!is_error);
    assert_eq!(data["valid"], true);
    assert_eq!(data["counts"]["error"], 0);
    // an invalid value: structured error with the field path, file untouched
    let (data, is_error, _) = call(
        &mut server,
        "project_set",
        json!({ "project": project, "pointer": "/strength/safety_factor", "value": "high", "write": true }),
    );
    assert!(is_error);
    assert_eq!(data["error"]["code"], "invalid_value");
    assert_eq!(data["error"]["path"], "strength.safety_factor");
    assert_eq!(std::fs::read(&file).unwrap(), original);
    // a valid value without write: diff, nothing written
    let (data, is_error, _) = call(
        &mut server,
        "project_set",
        json!({ "project": project, "pointer": "/strength/margin", "value": "mos" }),
    );
    assert!(!is_error);
    assert_eq!(data["written"], false);
    assert_eq!(
        data["diff"][0],
        json!({ "op": "replace", "path": "/strength/margin", "old": "rf", "new": "mos" })
    );
    assert_eq!(std::fs::read(&file).unwrap(), original);
    // with write: saved, previous file kept as .bak
    let (data, is_error, _) = call(
        &mut server,
        "project_set",
        json!({ "project": project, "patch": [{ "op": "replace", "path": "/strength/margin", "value": "mos" }], "write": true }),
    );
    assert!(!is_error);
    assert_eq!(data["written"], true);
    assert_eq!(std::fs::read(dir.join("p.json.bak")).unwrap(), original);
    let (data, _, _) = call(
        &mut server,
        "project_get",
        json!({ "project": project, "pointer": "/strength" }),
    );
    assert_eq!(data["value"]["margin"], "mos");
    let (data, _, _) = call(&mut server, "project_check", json!({ "project": project }));
    assert_eq!(data["valid"], true);
    // the margin kind follows the project: MoS only
    let (data, _, _) = call(
        &mut server,
        "project_run",
        json!({ "project": project, "component": "wing", "include": ["stations"] }),
    );
    assert_eq!(data["margin_kind"], "mos");
    assert!(data["governing"]["margin"].as_f64().unwrap() > 0.0);
    // the whole document comes back as an outline
    let (data, _, _) = call(&mut server, "project_get", json!({ "project": project }));
    assert_eq!(data["truncated"], true);
    assert!(data["outline"]["components"].is_object());
    let _ = std::fs::remove_dir_all(&dir);
}

/// Every zone except the forward fuselage longeron fixed, webs and
/// topology fixed, few iterations: a quick optimizer run.
fn quick_optimizer_settings(server: &mut Server, project: &str) -> Value {
    let (data, _, _) = call(
        server,
        "optimize_list_variables",
        json!({ "project": project }),
    );
    let mut zones: Vec<String> = data["variables"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|v| !v["zone"].is_null())
        .map(|v| {
            format!(
                "{}/{}",
                v["component"].as_str().unwrap(),
                v["zone"].as_str().unwrap()
            )
        })
        .filter(|z| z != "fuselage/forward/longeron")
        .collect();
    zones.dedup();
    json!({ "fixed_zones": zones, "move_webs": false, "change_topology": false, "max_iterations": 3 })
}

#[test]
fn optimize_proposal_does_not_write() {
    let dir = scratch("optimize");
    let file = dir.join("p.json");
    std::fs::copy(base_legacy(), &file).unwrap();
    let mut server = Server::new();
    let project = p(&file);
    let settings = quick_optimizer_settings(&mut server, &project);
    let (_, is_error, text) = call(
        &mut server,
        "project_set",
        json!({ "project": project, "pointer": "/optimizer", "value": settings, "write": true }),
    );
    assert!(!is_error, "{text}");
    let before = std::fs::read(&file).unwrap();
    let (response, notes) = request(
        &mut server,
        9,
        "tools/call",
        json!({ "name": "optimize", "arguments": { "project": project }, "_meta": { "progressToken": "t" } }),
    );
    let data = &response["result"]["structuredContent"];
    assert_eq!(response["result"]["isError"], false, "{response}");
    assert_eq!(data["applied"], false);
    // with the canopy cutout the fixed carry-through and sill caps of the
    // example are below 1: not feasible, the free zone may not get lighter
    assert_eq!(data["feasible"], false);
    assert!(data["mass_optimized_kg"].as_f64().unwrap() > 0.0);
    assert!(data["zones"]
        .as_array()
        .unwrap()
        .iter()
        .any(|z| z["zone"] == "longeron"));
    assert!(notes
        .iter()
        .any(|n| n["method"] == "notifications/progress" && n["params"]["progressToken"] == "t"));
    assert_eq!(std::fs::read(&file).unwrap(), before);
    // inactive variables: unknown ids are rejected, valid ones a dry run
    let (data, is_error, _) = call(
        &mut server,
        "set_inactive_variables",
        json!({ "project": project, "ids": ["wing/nowhere/plies/1"] }),
    );
    assert!(is_error);
    assert_eq!(data["error"]["path"], "arguments.ids[0]");
    let (data, is_error, _) = call(
        &mut server,
        "set_inactive_variables",
        json!({ "project": project, "ids": ["fuselage/forward/longeron/plies/1"], "mode": "add" }),
    );
    assert!(!is_error, "{data}");
    assert_eq!(data["written"], false);
    assert_eq!(std::fs::read(&file).unwrap(), before);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn deck_schema_and_library_tools() {
    let mut server = Server::new();
    // the reference result of the public example (README / skill)
    let (data, is_error, text) = call(
        &mut server,
        "run_deck",
        json!({ "deck": p(&example("LEGACY.DAT")), "include": ["stations"] }),
    );
    assert!(!is_error, "{text}");
    assert_eq!(data["governing"]["load_case"], 11);
    assert!((data["governing"]["margin"].as_f64().unwrap() - 1.354).abs() < 5e-4);
    assert!((data["root_loads"]["bending_moment_n_m"].as_f64().unwrap() - 28531.0).abs() < 1.0);
    assert!(!data["stations"].as_array().unwrap().is_empty());
    let (data, is_error, _) = call(
        &mut server,
        "run_deck",
        json!({ "deck": p(&example("LEGACY.json")) }),
    );
    assert!(!is_error);
    assert_eq!(data["governing"]["load_case"], 11);

    let (data, is_error, _) = call(&mut server, "schema", json!({ "kind": "project" }));
    assert!(!is_error);
    assert!(data["properties"]["components"].is_string());
    let (data, is_error, _) = call(
        &mut server,
        "schema",
        json!({ "kind": "project", "pointer": "/properties/strength" }),
    );
    assert!(!is_error);
    assert!(data["schema"].is_object());

    let (data, is_error, _) = call(&mut server, "library_list", json!({ "kind": "stack" }));
    assert!(!is_error);
    let stacks = data["entries"].as_array().unwrap();
    assert!(!stacks.is_empty());
    assert!(stacks.iter().all(|e| e["kind"] == "stack"));
    let name = stacks[0]["name"].as_str().unwrap();
    let (data, is_error, _) = call(&mut server, "library_show", json!({ "name": name }));
    assert!(!is_error);
    assert_eq!(data["kind"], "stack");
    assert!(data["preview"]["thickness_mm"].as_f64().unwrap() > 0.0);
}
