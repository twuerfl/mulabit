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
        "project_new",
        "definitions",
        "library_list",
        "library_show",
        "library_import",
        "section_values",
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

/// Every string of a JSON value.
fn strings<'a>(value: &'a Value, found: &mut Vec<&'a str>) {
    match value {
        Value::String(text) => found.push(text),
        Value::Array(items) => items.iter().for_each(|v| strings(v, found)),
        Value::Object(fields) => fields.values().for_each(|v| strings(v, found)),
        _ => {}
    }
}

#[test]
fn definitions_list_copy_rename_delete() {
    let dir = scratch("definitions");
    let path = dir.join("p.json");
    std::fs::copy(example("LEGACY_PROJECT.json"), &path).unwrap();
    let project = p(&path);
    let original = std::fs::read_to_string(&path).unwrap();
    let read =
        || -> Value { serde_json::from_str(&std::fs::read_to_string(&path).unwrap()).unwrap() };
    let mut server = Server::new();
    let mut run = |arguments: Value| {
        let mut all = json!({ "project": project });
        for (key, value) in arguments.as_object().unwrap() {
            all[key] = value.clone();
        }
        let (data, is_error, _) = call(&mut server, "definitions", all);
        (data, is_error)
    };

    // list: every stack of the file, with the fields that name it
    let (data, is_error) = run(json!({ "kind": "stack" }));
    assert!(!is_error, "{data}");
    let listed = data["definitions"].as_array().unwrap();
    let stacks = read()["laminates"]["stacks"].as_array().unwrap().len();
    assert_eq!(listed.len(), stacks);
    let zone = "components.wing.layup_zones[0].stack";
    let file = read();
    let skin = file["components"]["wing"]["layup_zones"][0]["stack"]
        .as_str()
        .unwrap();
    let entry = listed.iter().find(|d| d["name"] == skin).unwrap();
    let uses = entry["used_by"].as_array().unwrap().clone();
    assert!(uses.contains(&json!(zone)), "{entry}");
    // all kinds without `kind`
    let (data, _) = run(json!({}));
    for kind in ["stack", "airfoil", "ply", "core", "frame"] {
        let mut all = data["definitions"].as_array().unwrap().iter();
        assert!(all.any(|d| d["kind"] == kind), "{kind} missing");
    }

    // rename: a dry run first, then every reference follows
    let rename =
        json!({ "action": "rename", "kind": "stack", "name": skin, "new_name": "outer skin" });
    let (data, is_error) = run(rename.clone());
    assert!(!is_error, "{data}");
    assert_eq!(
        (&data["changed"], &data["written"]),
        (&json!(true), &json!(false))
    );
    assert_eq!(data["used_by"], json!(uses));
    assert_eq!(std::fs::read_to_string(&path).unwrap(), original);
    let mut write = rename;
    write["write"] = json!(true);
    let (data, _) = run(write);
    assert_eq!(data["written"], true);
    assert!(dir.join("p.json.bak").exists());
    let renamed = read();
    let mut found = Vec::new();
    strings(&renamed["components"], &mut found);
    assert!(!found.contains(&skin));
    assert_eq!(
        found.iter().filter(|s| **s == "outer skin").count(),
        uses.len()
    );

    // refused: in use, name taken, unknown, frames, arguments missing
    let before = std::fs::read_to_string(&path).unwrap();
    let ply = renamed["laminates"]["ply_materials"][0]["name"].clone();
    for (arguments, code, at) in [
        (
            json!({ "action": "delete", "kind": "stack", "name": "outer skin" }),
            "in_use",
            "name",
        ),
        (
            json!({ "action": "delete", "kind": "ply", "name": ply }),
            "in_use",
            "name",
        ),
        (
            json!({ "action": "delete", "kind": "stack", "name": skin }),
            "not_found",
            "name",
        ),
        (
            json!({ "action": "copy", "kind": "stack", "name": skin }),
            "not_found",
            "name",
        ),
        (json!({ "name": "nothing" }), "not_found", "name"),
        (
            json!({ "action": "copy", "kind": "stack", "name": "outer skin", "new_name": "outer skin" }),
            "invalid_arguments",
            "new_name",
        ),
        (
            json!({ "action": "rename", "kind": "stack", "name": "outer skin", "new_name": " " }),
            "invalid_arguments",
            "new_name",
        ),
        (
            json!({ "action": "rename", "kind": "stack", "name": "outer skin" }),
            "invalid_arguments",
            "new_name",
        ),
        (
            json!({ "action": "copy", "kind": "frame", "name": "firewall" }),
            "invalid_arguments",
            "kind",
        ),
        (
            json!({ "action": "delete", "name": "outer skin" }),
            "invalid_arguments",
            "kind",
        ),
        (
            json!({ "action": "delete", "kind": "stack" }),
            "invalid_arguments",
            "name",
        ),
        (
            json!({ "action": "destroy" }),
            "invalid_arguments",
            "action",
        ),
        (json!({ "kind": "rib" }), "invalid_arguments", "kind"),
    ] {
        let mut arguments = arguments;
        arguments["write"] = json!(true);
        let (data, is_error) = run(arguments.clone());
        assert!(is_error, "{arguments}");
        assert_eq!(data["error"]["code"], code, "{arguments}: {data}");
        assert_eq!(data["error"]["path"], format!("arguments.{at}"), "{data}");
    }
    let (data, _) = run(json!({ "action": "delete", "kind": "stack", "name": "outer skin" }));
    assert_eq!(data["error"]["details"]["used_by"], json!(uses));
    assert_eq!(std::fs::read_to_string(&path).unwrap(), before);

    // a copy has no uses and can go again: the file is the one before
    let (data, _) =
        run(json!({ "action": "copy", "kind": "stack", "name": "outer skin", "write": true }));
    assert_eq!(data["new_name"], "outer skin_2");
    assert_eq!(data["used_by"], json!([]));
    let (data, is_error) =
        run(json!({ "action": "delete", "kind": "stack", "name": "outer skin_2", "write": true }));
    assert!(!is_error, "{data}");
    assert_eq!(data["new_name"], Value::Null);
    assert_eq!(std::fs::read_to_string(&path).unwrap(), before);
    // the same name again: nothing to write
    let (data, _) = run(
        json!({ "action": "rename", "kind": "stack", "name": "outer skin", "new_name": "outer skin", "write": true }),
    );
    assert_eq!(
        (&data["changed"], &data["written"]),
        (&json!(false), &json!(false))
    );
    let (data, _) =
        run(json!({ "action": "copy", "kind": "ply", "name": ply, "new_name": "own ply" }));
    assert_eq!(data["new_name"], "own ply");
    std::fs::remove_dir_all(&dir).unwrap();
}

/// The answer of `definitions` and whether it is an error.
fn definitions(server: &mut Server, project: &str, mut arguments: Value) -> (Value, bool) {
    arguments["project"] = json!(project);
    let (data, is_error, _) = call(server, "definitions", arguments);
    (data, is_error)
}

#[test]
fn cross_sections_and_profiles_are_definitions() {
    let dir = scratch("cross_sections");
    let path = dir.join("p.json");
    std::fs::copy(example("../starship/STARSHIP_PROJECT.json"), &path).unwrap();
    let project = p(&path);
    let mut server = Server::new();
    let read = |pointer: &str| -> Value {
        let text = std::fs::read_to_string(&path).unwrap();
        let file: Value = serde_json::from_str(&text).unwrap();
        file.pointer(pointer).cloned().unwrap_or(Value::Null)
    };

    // a cross section: its stations follow the new name
    let (data, _) = definitions(&mut server, &project, json!({ "kind": "cross_section" }));
    let section = data["definitions"][0].clone();
    let uses = section["used_by"].as_array().unwrap();
    assert!(uses.len() > 1, "{section}");
    let arguments = json!({ "action": "rename", "kind": "cross_section",
        "name": section["name"], "new_name": "cabin wide", "write": true });
    let (data, is_error) = definitions(&mut server, &project, arguments);
    assert!(!is_error, "{data}");
    assert_eq!(data["used_by"], section["used_by"]);
    let stations = read("/components/fuselage/height");
    let named = stations.as_array().unwrap().iter();
    let named = named.filter(|s| s["cross_section"] == "cabin wide").count();
    assert_eq!(named, uses.len());

    // a profile that a frame names
    let stack = "fus_cabin";
    let patch = json!([
        { "op": "add", "path": "/laminates/profiles",
          "value": [{ "name": "ring", "width_m": 0.03, "stack": stack,
                      "profile": { "shape": "hat", "flange_width_m": 0.025 } }] },
        { "op": "add", "path": "/components/fuselage/frames/0/profile_name", "value": "ring" },
    ]);
    let arguments = json!({ "project": project, "patch": patch, "write": true });
    let (data, is_error, _) = call(&mut server, "project_set", arguments);
    assert!(!is_error, "{data}");
    let arguments = json!({ "action": "rename", "kind": "section_profile",
        "name": "ring", "new_name": "ring frame", "write": true });
    let (data, is_error) = definitions(&mut server, &project, arguments);
    assert!(!is_error, "{data}");
    let used_by = json!(["components.fuselage.frames[0].profile_name"]);
    assert_eq!(data["used_by"], used_by);
    let name = read("/components/fuselage/frames/0/profile_name");
    assert_eq!(name, "ring frame");
    let arguments = json!({ "action": "delete", "kind": "section_profile", "name": "ring frame" });
    let (data, _) = definitions(&mut server, &project, arguments);
    assert_eq!(data["error"]["code"], "in_use", "{data}");
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn rows_of_the_input_tables_are_definitions() {
    let dir = scratch("rows");
    let path = dir.join("p.json");
    std::fs::copy(example("LEGACY_PROJECT.json"), &path).unwrap();
    let project = p(&path);
    let original = std::fs::read_to_string(&path).unwrap();
    let mut server = Server::new();

    let (data, _) = definitions(&mut server, &project, json!({}));
    let listed = data["definitions"].as_array().unwrap().clone();
    let kinds = [
        "mass_case",
        "mass_item",
        "point",
        "speed",
        "load_factor",
        "crippling_curve",
        "alpha_distribution",
        "fuselage_segment",
    ];
    for kind in kinds {
        assert!(listed.iter().any(|d| d["kind"] == kind), "{kind} missing");
    }
    // the program reads VC by name, a mass item is free
    let entry = |name: &str| listed.iter().find(|d| d["name"] == name).unwrap();
    assert_eq!(entry("VC")["fixed"], true);
    assert_eq!(entry("engine_group")["fixed"], Value::Null);

    // refused
    let long_name = "a mass case with a very long name for a title";
    for (arguments, code, at) in [
        (
            json!({ "action": "rename", "kind": "speed", "name": "VC", "new_name": "cruise" }),
            "invalid_arguments",
            Some("arguments.name"),
        ),
        (
            json!({ "action": "copy", "kind": "speed", "name": "VC", "new_name": "VB" }),
            "invalid_arguments",
            Some("arguments.new_name"),
        ),
        // nothing refers to them, but the load generator needs them
        (
            json!({ "action": "delete", "kind": "speed", "name": "VC" }),
            "build_failed",
            None,
        ),
        (
            json!({ "action": "delete", "kind": "load_factor", "name": "maneuver_positive" }),
            "build_failed",
            None,
        ),
        (
            json!({ "action": "delete", "kind": "mass_item", "name": "occupants" }),
            "in_use",
            Some("arguments.name"),
        ),
        (
            json!({ "action": "copy", "kind": "load_case", "name": "VA n1" }),
            "invalid_arguments",
            Some("arguments.kind"),
        ),
        (
            json!({ "action": "delete", "kind": "fuselage_segment", "name": "rear" }),
            "invalid_arguments",
            Some("arguments.kind"),
        ),
    ] {
        let mut arguments = arguments;
        arguments["write"] = json!(true);
        let (data, is_error) = definitions(&mut server, &project, arguments.clone());
        assert!(is_error, "{arguments}: {data}");
        assert_eq!(data["error"]["code"], code, "{arguments}: {data}");
        if let Some(at) = at {
            assert_eq!(data["error"]["path"], at, "{arguments}: {data}");
        }
    }
    assert_eq!(std::fs::read_to_string(&path).unwrap(), original);

    // a mass item: the keys of the loadings follow
    let uses = entry("occupants")["used_by"].as_array().unwrap().len();
    let arguments = json!({ "action": "rename", "kind": "mass_item",
        "name": "occupants", "new_name": "crew", "write": true });
    let (data, is_error) = definitions(&mut server, &project, arguments);
    assert!(!is_error, "{data}");
    assert_eq!(data["used_by"].as_array().unwrap().len(), uses);
    let text = std::fs::read_to_string(&path).unwrap();
    let file: Value = serde_json::from_str(&text).unwrap();
    let cases = file["mass_cases"].as_array().unwrap().iter();
    assert_eq!(
        cases
            .filter(|c| c["loading_kg"]["crew"].is_number())
            .count(),
        uses
    );

    // a project that cannot be built can still be changed
    let mut broken = file;
    broken["speeds_kmh"].as_object_mut().unwrap().remove("VC");
    std::fs::write(&path, broken.to_string()).unwrap();
    let arguments = json!({ "action": "rename", "kind": "mass_case",
        "name": "A", "new_name": long_name });
    let (data, is_error) = definitions(&mut server, &project, arguments);
    assert!(!is_error, "{data}");
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn a_load_case_title_is_renamed_only() {
    let dir = scratch("titles");
    let path = dir.join("p.json");
    std::fs::copy(example("LEGACY_PROJECT_EXPLICIT.json"), &path).unwrap();
    let project = p(&path);
    let mut server = Server::new();
    let (data, _) = definitions(&mut server, &project, json!({ "kind": "load_case" }));
    let title = data["definitions"][0]["name"].as_str().unwrap().to_string();
    let mut arguments = json!({ "action": "rename", "kind": "load_case",
        "name": title, "new_name": "first case", "write": true });
    let (data, is_error) = definitions(&mut server, &project, arguments.clone());
    assert!(!is_error, "{data}");
    assert!(std::fs::read_to_string(&path)
        .unwrap()
        .contains("\"first case\""));
    arguments["name"] = json!("first case");
    arguments["action"] = json!("copy");
    let (data, _) = definitions(&mut server, &project, arguments);
    assert_eq!(data["error"]["path"], "arguments.kind", "{data}");
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn new_project_from_a_template() {
    let dir = scratch("new");
    let path = dir.join("tourer.json");
    let mut server = Server::new();
    let mut run = |changes: Value| {
        let mut arguments = json!({ "project": p(&path), "template": "vtail4",
            "name": "Tourer", "span_m": 11.0, "take_off_mass_kg": 1600 });
        for (key, value) in changes.as_object().unwrap() {
            arguments[key] = value.clone();
        }
        let (data, is_error, _) = call(&mut server, "project_new", arguments);
        (data, is_error)
    };

    // wrong entries under the names of their arguments
    for (changes, at) in [
        (json!({ "template": "starship" }), "template"),
        (json!({ "template": null }), "template"),
        (json!({ "span_m": null }), "span_m"),
        (json!({ "span_m": 0 }), "span_m"),
        (json!({ "span_m": "11" }), "span_m"),
        (json!({ "name": " " }), "name"),
        (json!({ "vd_kmh": 100 }), "vd_kmh"),
        (json!({ "n_positive": 1.0 }), "n_positive"),
        (json!({ "template": "varieze", "vf_kmh": 120 }), "vf_kmh"),
    ] {
        let (data, is_error) = run(changes.clone());
        assert!(is_error, "{changes}");
        assert_eq!(data["error"]["code"], "invalid_arguments", "{data}");
        assert_eq!(data["error"]["path"], format!("arguments.{at}"), "{data}");
    }

    // a dry run, then the file
    let (data, is_error) = run(json!({ "power_kw": 200.0 }));
    assert!(!is_error, "{data}");
    assert_eq!(data["written"], false);
    assert!(!path.exists());
    assert_eq!(data["values"]["power_kw"], 200.0);
    assert!(data["values"]["vc_kmh"].as_f64().unwrap() > 0.0);
    let (data, _) = run(json!({ "power_kw": 200.0, "write": true }));
    assert_eq!(data["written"], true, "{data}");
    assert_eq!(data["counts"]["error"], 0);
    let text = std::fs::read_to_string(&path).unwrap();
    let file: Value = serde_json::from_str(&text).unwrap();
    assert_eq!(file["name"], "Tourer");
    assert_eq!(file["components"]["wing"]["deck_name"], "TOURER");
    assert_eq!(file["speeds_kmh"]["VC"], data["values"]["vc_kmh"]);

    // never replaced
    let (data, is_error) = run(json!({ "name": "Other", "write": true }));
    assert!(is_error);
    assert_eq!(data["error"]["code"], "already_exists");
    assert_eq!(std::fs::read_to_string(&path).unwrap(), text);
    let project = json!({ "project": p(&path) });
    let (data, is_error, _) = call(&mut server, "project_check", project);
    assert!(!is_error);
    assert_eq!(data["valid"], true);
    std::fs::remove_dir_all(&dir).unwrap();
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
    // a core in a zone that does not exist
    let (data, is_error, _) = call(
        &mut server,
        "optimize",
        json!({ "project": project, "core_allowed_zones": ["wing/nowhere"] }),
    );
    assert!(is_error);
    assert!(data.to_string().contains("core_allowed_zones[0]"), "{data}");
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

/// The section values are a preview until `apply`; then the project holds
/// exactly the computed ones and the note where they come from.
#[test]
fn section_values_preview_and_apply() {
    let dir = scratch("sections");
    let file = dir.join("project.json");
    std::fs::copy(example("LEGACY_PROJECT.json"), &file).unwrap();
    let project = p(&file);
    let before = std::fs::read(&file).unwrap();
    let mut server = Server::new();
    let arguments = json!({ "project": project });
    let (preview, is_error, text) = call(&mut server, "section_values", arguments);
    assert!(!is_error, "{text}");
    assert_eq!(preview["applied"], false);
    assert_eq!(std::fs::read(&file).unwrap(), before);
    let find = |data: &Value, component: &str, field: &str| -> Value {
        let values = data["values"].as_array().unwrap().iter();
        let mut values = values.filter(|v| v["component"] == component && v["field"] == field);
        values.next().cloned().unwrap()
    };
    let old: Value = serde_json::from_slice(&before).unwrap();
    let slope = "lift_slope_fraction_of_2pi";
    let lift = find(&preview, "wing", slope);
    assert_eq!(lift["entered"], old["components"]["wing"][slope]);
    assert!((0.7..1.3).contains(&lift["computed"].as_f64().unwrap()));
    assert!(!preview["sections"].as_array().unwrap().is_empty());

    let arguments = json!({ "project": project, "keep": ["wing/unknown"] });
    let (error, is_error, _) = call(&mut server, "section_values", arguments);
    assert!(is_error);
    assert!(error.to_string().contains("arguments.keep[0]"), "{error}");

    // the lift slope of the horizontal tail stays, everything else is entered
    let keep = "horizontal_tail/lift_slope_fraction_of_2pi";
    let arguments = json!({ "project": project, "apply": true, "keep": [keep] });
    let (applied, is_error, text) = call(&mut server, "section_values", arguments);
    assert!(!is_error, "{text}");
    assert_eq!(applied["applied"], true);
    let mut expected = preview["values"].clone();
    let kept = expected.as_array_mut().unwrap().iter_mut();
    for value in kept.filter(|v| v["id"] == keep) {
        value["entered_by_apply"] = json!(false);
    }
    assert_ne!(expected, preview["values"]);
    assert_eq!(applied["values"], expected);
    let backup = applied["backup"].as_str().unwrap();
    assert_eq!(std::fs::read(backup).unwrap(), before);
    let new: Value = serde_json::from_slice(&std::fs::read(&file).unwrap()).unwrap();
    let wing = &new["components"]["wing"];
    assert_eq!(wing[slope], lift["computed"]);
    let moment = find(&preview, "wing", "profile_cm_half");
    assert_eq!(wing["planform"]["profile_cm_half"], moment["computed"]);
    assert!(wing["section_values"]["reynolds_number"].is_number());
    let tail = &new["components"]["horizontal_tail"];
    assert_eq!(tail[slope], old["components"]["horizontal_tail"][slope]);
    assert_eq!(tail["section_values"]["kept"], json!([slope]));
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
    // 1.354 at the segment ends alone, as in the listing (2026-12-27)
    assert!((data["governing"]["margin"].as_f64().unwrap() - 1.352).abs() < 5e-4);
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
