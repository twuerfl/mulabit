//! `mulabit-mcp`: the MULABIT MCP server on stdin/stdout (docs/MCP.md).

use std::io::{self, Write};
use std::process::ExitCode;

const USAGE: &str = "mulabit-mcp -- MULABIT MCP server (Model Context Protocol, stdio transport)

Usage: mulabit-mcp            serve JSON-RPC 2.0 messages, one per line, on stdin/stdout
       mulabit-mcp --help     this text
       mulabit-mcp --version  version

Start it from an MCP client (Claude Code: `claude mcp add mulabit -- mulabit-mcp`);
relative paths in tool arguments are relative to the working directory. docs/MCP.md
";

fn main() -> ExitCode {
    match std::env::args().nth(1).as_deref() {
        None => {}
        Some("--help") | Some("-h") => {
            print!("{USAGE}");
            return ExitCode::SUCCESS;
        }
        Some("--version") | Some("-V") => {
            println!("mulabit-mcp {}", env!("CARGO_PKG_VERSION"));
            return ExitCode::SUCCESS;
        }
        Some(other) => {
            let _ = writeln!(
                io::stderr(),
                "mulabit-mcp: unknown argument {other}\n\n{USAGE}"
            );
            return ExitCode::from(2);
        }
    }
    match mulabit_mcp::serve(io::stdin().lock(), io::stdout().lock()) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            let _ = writeln!(io::stderr(), "mulabit-mcp: {e}");
            ExitCode::from(1)
        }
    }
}
