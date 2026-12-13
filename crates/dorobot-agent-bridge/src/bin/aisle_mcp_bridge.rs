//! Standalone lightweight MCP stdio bridge binary (`aisle-mcp-bridge`).
//!
//! Starts in < 5 ms without linking Makepad GPU/windowing frameworks, forwarding
//! MCP `tools/list` and `tools/call` frames over an authenticated owner-only (`0600`)
//! local Unix socket to the running AISLE Studio host.
//!
//! Pass `--standalone-echo` for Phase 0 self-contained spike verification without a running Studio window.

use dorobot_agent_bridge::{
    serve_mcp_stdio, AgentPolicy, BridgeCredentials, EchoTestHandler, HostSecurityDispatcher,
    SocketRequestKind, SocketResponse, ENV_AGENT_CAPABILITY, ENV_CONTROL_SOCK, ENV_FENCE_GEN,
    ENV_SESSION_ID,
};
use std::io::{self, BufReader};
use std::path::PathBuf;
use std::sync::Arc;

fn main() -> io::Result<()> {
    let standalone = std::env::args().any(|a| a == "--standalone-echo");
    let stdin = BufReader::new(io::stdin());
    let stdout = io::stdout();

    if standalone {
        let handler = Arc::new(EchoTestHandler::default());
        let dispatcher = HostSecurityDispatcher::new(
            EchoTestHandler::default_registry(),
            AgentPolicy::PreviewFirst,
            handler,
        );
        return serve_mcp_stdio(stdin, stdout.lock(), |kind| match kind {
            SocketRequestKind::ListTools => SocketResponse {
                ok: true,
                result: Some(dispatcher.list_tools_json()),
                error: None,
                state_rev: None,
            },
            SocketRequestKind::CallTool {
                tool,
                arguments,
                expected_state_rev,
                approval_id,
            } => match dispatcher.dispatch_tool(
                &tool,
                &arguments,
                expected_state_rev,
                approval_id.as_deref(),
            ) {
                Ok((val, rev)) => SocketResponse {
                    ok: true,
                    result: Some(val),
                    error: None,
                    state_rev: Some(rev),
                },
                Err(err) => SocketResponse {
                    ok: false,
                    result: None,
                    error: Some(err),
                    state_rev: None,
                },
            },
        });
    }

    #[cfg(unix)]
    {
        let sock = std::env::var(ENV_CONTROL_SOCK).map_err(|_| {
            io::Error::new(
                io::ErrorKind::InvalidInput,
                format!("missing {ENV_CONTROL_SOCK} (or pass --standalone-echo)"),
            )
        })?;
        let token = std::env::var(ENV_AGENT_CAPABILITY).map_err(|_| {
            io::Error::new(
                io::ErrorKind::InvalidInput,
                format!("missing {ENV_AGENT_CAPABILITY}"),
            )
        })?;
        let session_id = std::env::var(ENV_SESSION_ID).unwrap_or_else(|_| "default".into());
        let fence_generation = std::env::var(ENV_FENCE_GEN)
            .ok()
            .and_then(|s| s.parse::<u64>().ok())
            .unwrap_or(1);

        let creds = BridgeCredentials {
            socket_path: PathBuf::from(sock),
            capability_token: token,
            session_id,
            fence_generation,
        };
        serve_mcp_stdio(stdin, stdout.lock(), |kind| {
            match dorobot_agent_bridge::call_host_socket(&creds, kind) {
                Ok(resp) => resp,
                Err(err) => SocketResponse {
                    ok: false,
                    result: None,
                    error: Some(err),
                    state_rev: None,
                },
            }
        })
    }

    #[cfg(not(unix))]
    {
        Err(io::Error::new(
            io::ErrorKind::Unsupported,
            "local socket MCP bridge requires Unix domain sockets or --standalone-echo",
        ))
    }
}
