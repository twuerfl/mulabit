//! MULABIT MCP server: the Model Context Protocol over stdio, so AI agents
//! can work with MULABIT projects and decks (docs/MCP.md).
//!
//! Transport: JSON-RPC 2.0, one message per line on stdin/stdout (MCP
//! "stdio" transport); nothing else is written to stdout. Hand-written on
//! `serde_json` (no async runtime, no further dependencies). Every tool
//! runs in-process over `mulabit-core`; the project JSON stays the single
//! source of truth: tools read the project file on every call and write
//! it only when the call says `write: true` / `apply: true` (the previous
//! file is kept as `<file>.bak`).

mod args;
mod pointer;
mod tools;

use serde_json::{json, Value};
use std::io::{self, BufRead, Write};

pub use tools::{ToolError, ToolResult};

/// Server name reported in `initialize`.
pub const SERVER_NAME: &str = "mulabit-mcp";

/// Protocol revisions this server speaks, newest first. A client asking
/// for another revision gets the newest one (MCP version negotiation).
pub const PROTOCOL_VERSIONS: [&str; 3] = ["2025-06-18", "2025-03-26", "2024-11-05"];

/// JSON-RPC error codes.
const PARSE_ERROR: i64 = -32700;
const INVALID_REQUEST: i64 = -32600;
const METHOD_NOT_FOUND: i64 = -32601;
const INVALID_PARAMS: i64 = -32602;

/// Short usage note for the client (`initialize.instructions`).
const INSTRUCTIONS: &str = "MULABIT computes LIMIT loads (Multhopp lifting line, CS/FAR-23 load \
cases) and composite strength (RF = 1/(j J) or MoS = RF - 1, as the project's strength settings \
say) of aircraft projects. Workflow: project_check -> project_run (summary; `component` for \
details) -> optimize (proposal) -> project_set / optimize apply with write. Paths are relative \
to the server's working directory. Diagnostic messages of the core are German. Tools write files \
only with `write: true` (`apply: true` for optimize); the previous file is kept as <file>.bak.";

/// The MCP server state (one per connection).
#[derive(Debug, Default)]
pub struct Server {
    /// Protocol revision agreed in `initialize`.
    protocol_version: Option<String>,
}

impl Server {
    pub fn new() -> Self {
        Self::default()
    }

    /// Protocol revision agreed in `initialize` (None before it).
    pub fn protocol_version(&self) -> Option<&str> {
        self.protocol_version.as_deref()
    }

    /// Handle one line of the transport: a JSON-RPC message or a batch.
    /// `notify` receives notifications sent while a request runs
    /// (progress). Returns the response, None for notifications.
    pub fn handle_line(&mut self, line: &str, notify: &mut dyn FnMut(Value)) -> Option<Value> {
        let message: Value = match serde_json::from_str(line) {
            Ok(message) => message,
            Err(e) => {
                return Some(error_response(
                    Value::Null,
                    PARSE_ERROR,
                    &format!("parse error: {e}"),
                ))
            }
        };
        match message {
            Value::Array(batch) => {
                let responses: Vec<Value> = batch
                    .iter()
                    .filter_map(|m| self.handle(m, notify))
                    .collect();
                (!responses.is_empty()).then_some(Value::Array(responses))
            }
            message => self.handle(&message, notify),
        }
    }

    /// Handle one JSON-RPC message.
    pub fn handle(&mut self, message: &Value, notify: &mut dyn FnMut(Value)) -> Option<Value> {
        let id = message.get("id").cloned();
        let Some(method) = message.get("method").and_then(Value::as_str) else {
            // a response to a request of ours (none are sent) or garbage
            return match (id, message.get("result").or(message.get("error"))) {
                (Some(id), None) => Some(error_response(id, INVALID_REQUEST, "missing method")),
                _ => None,
            };
        };
        let params = message.get("params").cloned().unwrap_or(json!({}));
        let Some(id) = id else {
            // notifications: initialized, cancelled, ... need no answer
            return None;
        };
        let result = match method {
            "initialize" => Ok(self.initialize(&params)),
            "ping" => Ok(json!({})),
            "tools/list" => Ok(json!({ "tools": tools::definitions() })),
            "tools/call" => self.call(&params, notify),
            _ => Err((METHOD_NOT_FOUND, format!("method not found: {method}"))),
        };
        Some(match result {
            Ok(result) => json!({ "jsonrpc": "2.0", "id": id, "result": result }),
            Err((code, message)) => error_response(id, code, &message),
        })
    }

    fn initialize(&mut self, params: &Value) -> Value {
        let requested = params.get("protocolVersion").and_then(Value::as_str);
        let version = requested
            .filter(|v| PROTOCOL_VERSIONS.contains(v))
            .unwrap_or(PROTOCOL_VERSIONS[0])
            .to_string();
        self.protocol_version = Some(version.clone());
        json!({
            "protocolVersion": version,
            "capabilities": { "tools": { "listChanged": false } },
            "serverInfo": {
                "name": SERVER_NAME,
                "title": "MULABIT",
                "version": env!("CARGO_PKG_VERSION"),
            },
            "instructions": INSTRUCTIONS,
        })
    }

    /// `tools/call`: run the tool; tool failures are results with
    /// `isError` (the agent sees them), unknown tools protocol errors.
    fn call(&self, params: &Value, notify: &mut dyn FnMut(Value)) -> Result<Value, (i64, String)> {
        let name = params
            .get("name")
            .and_then(Value::as_str)
            .ok_or((INVALID_PARAMS, "tools/call needs a tool name".to_string()))?;
        let empty = json!({});
        let arguments = params.get("arguments").unwrap_or(&empty);
        let token = params
            .get("_meta")
            .and_then(|m| m.get("progressToken"))
            .cloned();
        let mut count = 0u64;
        let mut progress = |message: String| {
            if let Some(token) = &token {
                count += 1;
                notify(json!({
                    "jsonrpc": "2.0",
                    "method": "notifications/progress",
                    "params": { "progressToken": token, "progress": count, "message": message },
                }));
            }
        };
        let outcome = tools::call(name, arguments, &mut progress)
            .ok_or((INVALID_PARAMS, format!("unknown tool: {name}")))?;
        Ok(tool_result(outcome))
    }
}

/// MCP `CallToolResult` of a tool outcome: a text block (one summary line,
/// then the compact JSON) and the same JSON as `structuredContent`.
fn tool_result(outcome: ToolResult) -> Value {
    let (summary, data, is_error) = match outcome {
        Ok(answer) => (answer.summary, answer.data, false),
        Err(error) => {
            let summary = match &error.path {
                Some(path) => format!("error {}: {} ({path})", error.code, error.message),
                None => format!("error {}: {}", error.code, error.message),
            };
            (summary, json!({ "error": error.to_value() }), true)
        }
    };
    let text = format!("{summary}\n{data}");
    json!({
        "content": [{ "type": "text", "text": text }],
        "structuredContent": data,
        "isError": is_error,
    })
}

fn error_response(id: Value, code: i64, message: &str) -> Value {
    json!({ "jsonrpc": "2.0", "id": id, "error": { "code": code, "message": message } })
}

/// Serve the stdio transport until the input ends (the client closed the
/// connection); every response and notification is one line.
pub fn serve<R: BufRead, W: Write>(reader: R, mut writer: W) -> io::Result<()> {
    let mut server = Server::new();
    for line in reader.lines() {
        let line = line?;
        if line.trim().is_empty() {
            continue;
        }
        let response = {
            // progress notifications go out while the request runs
            let mut notify = |n: Value| {
                let _ = writeln!(writer, "{n}").and_then(|()| writer.flush());
            };
            server.handle_line(&line, &mut notify)
        };
        if let Some(response) = response {
            writeln!(writer, "{response}")?;
            writer.flush()?;
        }
    }
    Ok(())
}
