#![cfg(unix)]

use dorobot_agent_bridge::{run_native_turn, AgentPolicy, LocalAgentProfile, RuntimeKind};
use std::{env, fs, os::unix::fs::PermissionsExt, sync::mpsc};

// Each mock checks the exact command or session policy the normal entry point supplied.
const MOCK_AGENT: &str = r#"#!/usr/bin/env python3
import json, sys
from pathlib import Path

runtime = Path(sys.argv[0]).name
yolo = Path("expected").read_text() == "yolo"
args = sys.argv[1:]
def emit(msg):
    print(json.dumps(msg), flush=True)

if runtime == "claude":
    assert ("--dangerously-skip-permissions" in args) == yolo
    assert sys.stdin.read().strip() == "check"
    emit({"type":"assistant","session_id":"test","message":{"content":[{"type":"text","text":"ok"}]}})
    emit({"type":"result","session_id":"test","result":"ok","is_error":False})
    sys.exit()

if runtime == "codex":
    prefix = ["--dangerously-bypass-approvals-and-sandbox", "app-server"] if yolo else ["app-server"]
    assert args[:len(prefix)] == prefix
    assert ("--dangerously-bypass-approvals-and-sandbox" in args) == yolo
else:
    assert args[0:2] == ["serve","--stdio"]
    assert ("--solo" in args) == yolo

for line in sys.stdin:
    msg = json.loads(line)
    if "id" not in msg:
        continue
    method, params = msg["method"], msg["params"]
    result = {}
    if method == "client_hello":
        result = {"type":"server_hello","capabilities":{"version":{"protocol":"octos-ui/v1alpha1"}}}
    elif method == "permission/profile/set":
        expected = {"mode":"danger_full_access","network":"allow","approval_policy":"never"} if yolo else {"mode":"read_only","network":"deny","approval_policy":"on-request"}
        assert params["update"] == expected
        result = {"current":expected}
    elif method == "thread/start":
        assert params["approvalPolicy"] == ("never" if yolo else "on-request")
        assert params["sandbox"] == ("danger-full-access" if yolo else "read-only")
        result = {"thread":{"id":"test"}}
    elif method == "turn/start" and runtime == "codex":
        assert params["sandboxPolicy"]["type"] == ("dangerFullAccess" if yolo else "readOnly")
    emit({"jsonrpc":"2.0","id":msg["id"],"result":result})
    if method == "turn/start":
        if runtime == "codex":
            emit({"method":"item/agentMessage/delta","params":{"delta":"ok"}})
            emit({"method":"turn/completed","params":{"turn":{"status":"completed"}}})
        else:
            emit({"method":"projection/envelope","params":{"payload":{"type":"assistant_delta","data":{"delta":"ok"}}}})
            emit({"method":"projection/envelope","params":{"payload":{"type":"turn_terminal","data":{"status":"completed"}}}})
        break
"#;

#[test]
fn old_profiles_default_to_standard_and_saved_yolo_applies_only_to_selected_providers() {
    let dir = dorobot_agent_bridge::security::short_runtime_dir("runtime-permissions").unwrap();
    for runtime in RuntimeKind::ALL {
        let exe = dir.join(runtime.default_binary());
        fs::write(&exe, MOCK_AGENT).unwrap();
        fs::set_permissions(exe, fs::Permissions::from_mode(0o700)).unwrap();
    }
    // This integration-test executable has one test and its own process environment.
    let inherited = env::var_os("PATH").unwrap();
    let paths = std::iter::once(dir.clone()).chain(env::split_paths(&inherited));
    env::set_var("PATH", env::join_paths(paths).unwrap());
    let mut profile: LocalAgentProfile = serde_json::from_str(
        r#"{
        "runtime":"codex","model_or_profile":"default","reasoning_effort":"medium",
        "policy":"preview_first","connected":true,"custom_workspace":null
    }"#,
    )
    .unwrap();
    assert!(profile.yolo_runtimes.is_empty());
    for enabled in [
        vec![],
        vec![RuntimeKind::Codex, RuntimeKind::Octos],
        vec![RuntimeKind::ClaudeCode],
    ] {
        profile.yolo_runtimes = enabled.iter().copied().collect();
        profile = serde_json::from_slice(&serde_json::to_vec(&profile).unwrap()).unwrap();
        assert_eq!(profile.policy, AgentPolicy::PreviewFirst);
        for runtime in RuntimeKind::ALL {
            assert_eq!(
                dorobot_agent_bridge::transports::which_binary(runtime.default_binary()),
                Some(dir.join(runtime.default_binary()))
            );
            profile.runtime = runtime;
            fs::write(
                dir.join("expected"),
                if enabled.contains(&runtime) {
                    "yolo"
                } else {
                    "standard"
                },
            )
            .unwrap();
            let (tx, _rx) = mpsc::channel();
            let reply = run_native_turn(&profile, "check", &dir, "test", &tx, || {}).unwrap();
            assert_eq!(reply, "ok", "{runtime:?}, enabled={enabled:?}");
        }
    }
    env::set_var("PATH", inherited);
    fs::remove_dir_all(dir).unwrap();
}
