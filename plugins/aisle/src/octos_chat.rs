//! Standalone Octos Skill-Calling Chat Module (`aisle_octos`) integrated into AISLE Studio.
//!
//! Connects directly to the local Octos `nano` skill runtime (`http://127.0.0.1:50080/api/auth/solo`
//! + `ws://127.0.0.1:50080/api/ui-protocol/ws`) using zero external crates (`std::net::TcpStream`
//! HTTP + RFC 6455 WebSocket), preserving multi-turn safety-confirmation context and streaming
//! live skill `discover_tools` / `run_tool` events and robot telemetry replies into Makepad.

use dorobot_studio_core::{i18n, ui::frame};
use dorobot_studio_plugin::*;
use serde_json::{json, Value};
use std::{
    fs,
    io::{ErrorKind, Read, Write},
    net::{SocketAddr, TcpStream},
    path::PathBuf,
    process::Command,
    sync::mpsc,
    time::{Duration, SystemTime, UNIX_EPOCH},
};

const OCTOS_ADDR: &str = "127.0.0.1:50080";
const OCTOS_PROFILE: &str = "nano";

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum OctosChatRow {
    User {
        text: String,
    },
    Tool {
        call_id: String,
        title: String,
        detail: String,
        warn: bool,
    },
    Assistant {
        segment_id: String,
        speaker: String,
        text: String,
    },
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub enum OctosChatAction {
    #[default]
    None,
    Send(String),
    NewSession,
    Reconnect,
    RefreshSkills,
    EmergencyStop,
}

enum WorkerCmd {
    SendPrompt(String),
    NewSession,
    Reconnect,
}

enum WorkerEvt {
    Connection {
        online: bool,
        session_id: String,
        note: String,
    },
    Progress(String),
    ToolStart {
        call_id: String,
        name: String,
        args_preview: String,
    },
    ToolEnd {
        call_id: String,
        ok: bool,
        summary: String,
    },
    AssistantDelta {
        segment_id: String,
        text: String,
    },
    AssistantPersisted {
        segment_id: String,
        text: String,
    },
    TurnFinished {
        outcome: String,
        error: Option<String>,
    },
}

#[derive(Clone, Debug)]
struct InstalledSkillInfo {
    id: String,
    version: String,
    tools: Vec<String>,
}

fn make_uuid_v4(seq: u64) -> String {
    let t = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let pid = std::process::id() as u128;
    let hi = (t ^ (pid << 48) ^ ((seq as u128).wrapping_mul(0x9e37_79b9_7f4a_7c15))) as u64;
    let lo = (t.wrapping_mul(0xbf58_476d_1ce4_e5b9) ^ ((seq as u128) << 32) ^ pid) as u64;
    let mut b = [0u8; 16];
    b[..8].copy_from_slice(&hi.to_be_bytes());
    b[8..].copy_from_slice(&lo.to_be_bytes());
    b[6] = (b[6] & 0x0f) | 0x40; // UUID version 4
    b[8] = (b[8] & 0x3f) | 0x80; // RFC 4122 variant
    format!(
        "{:02x}{:02x}{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}",
        b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
        b[8], b[9], b[10], b[11], b[12], b[13], b[14], b[15]
    )
}

fn now_millis() -> u128 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis())
        .unwrap_or(0)
}

fn find_octos_skills_dir() -> Option<PathBuf> {
    let mut candidates = Vec::new();
    if let Ok(home) = std::env::var("OCTOS_HOME") {
        candidates.push(PathBuf::from(home).join("profiles/nano/data/skills"));
    }
    if let Ok(exe) = std::env::current_exe() {
        for anc in exe.ancestors().take(5) {
            candidates.push(anc.join("octos-service/octos-data/profiles/nano/data/skills"));
            candidates.push(anc.join("octos-data/profiles/nano/data/skills"));
        }
    }
    candidates.push(PathBuf::from(r"D:\nano项目\octos-service\octos-data\profiles\nano\data\skills"));
    candidates.push(PathBuf::from(r"D:\nano机器人\octos-data\profiles\nano\data\skills"));
    candidates.into_iter().find(|p| p.is_dir())
}

fn load_installed_skills() -> (String, Vec<InstalledSkillInfo>) {
    let Some(dir) = find_octos_skills_dir() else {
        return ("未找到本地 octos-data/profiles/nano 技能目录".into(), Vec::new());
    };
    let mut out = Vec::new();
    if let Ok(entries) = fs::read_dir(&dir) {
        for entry in entries.flatten() {
            let manifest = entry.path().join("manifest.json");
            if !manifest.is_file() {
                continue;
            }
            if let Ok(bytes) = fs::read(&manifest) {
                if let Ok(val) = serde_json::from_slice::<Value>(&bytes) {
                    let fallback_id = entry.file_name().to_string_lossy().into_owned();
                    let id = val["id"]
                        .as_str()
                        .map(str::to_owned)
                        .unwrap_or(fallback_id);
                    let version = val["version"].as_str().unwrap_or("0.1.0").to_owned();
                    let tools = val["tools"]
                        .as_array()
                        .map(|arr| {
                            arr.iter()
                                .filter_map(|t| t["name"].as_str().map(str::to_owned))
                                .collect::<Vec<_>>()
                        })
                        .unwrap_or_default();
                    out.push(InstalledSkillInfo { id, version, tools });
                }
            }
        }
    }
    out.sort_by(|a, b| a.id.cmp(&b.id));
    (dir.display().to_string(), out)
}

fn try_autostart_octos_backend() {
    if let (Some(bin), Some(home)) = (std::env::var_os("AISLE_OCTOS_BIN"), std::env::var_os("OCTOS_HOME")) {
        let bin = PathBuf::from(bin);
        let home = PathBuf::from(home);
        if bin.is_absolute() && bin.is_file() && home.is_dir() {
            let mut cmd = Command::new(bin);
            cmd.args(["serve", "--solo", "--host", "127.0.0.1", "--port", "50080", "--data-dir"])
                .arg(&home).current_dir(&home);
            #[cfg(windows)]
            {
                use std::os::windows::process::CommandExt;
                cmd.creation_flags(0x08000000);
            }
            if cmd.spawn().is_ok() { return; }
        }
    }
    let scripts = [
        PathBuf::from(r"D:\nano项目\start-octos-backend.cmd"),
        PathBuf::from(r"D:\nano机器人\start-octos.cmd"),
    ];
    for script in scripts {
        if script.is_file() {
            let mut cmd = Command::new("cmd.exe");
            cmd.args(["/C", &script.to_string_lossy()]);
            if let Some(parent) = script.parent() {
                cmd.current_dir(parent);
            }
            #[cfg(windows)]
            {
                use std::os::windows::process::CommandExt;
                cmd.creation_flags(0x08000000); // CREATE_NO_WINDOW
            }
            let _ = cmd.spawn();
            break;
        }
    }
}

fn percent_encode(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 16);
    for b in s.bytes() {
        if b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_' | b'.' | b'~') {
            out.push(b as char);
        } else {
            out.push_str(&format!("%{:02X}", b));
        }
    }
    out
}

fn fetch_solo_token(addr: &str) -> Result<String, String> {
    let sock_addr: SocketAddr = addr.parse().map_err(|e| format!("addr: {e}"))?;
    let mut stream = TcpStream::connect_timeout(&sock_addr, Duration::from_millis(1400))
        .map_err(|e| format!("连接 Octos ({addr}) 失败: {e}"))?;
    let _ = stream.set_read_timeout(Some(Duration::from_secs(4)));
    let _ = stream.set_write_timeout(Some(Duration::from_secs(4)));
    let req = format!(
        "POST /api/auth/solo HTTP/1.1\r\nHost: {addr}\r\nContent-Type: application/json\r\nContent-Length: 2\r\nConnection: close\r\n\r\n{{}}"
    );
    stream
        .write_all(req.as_bytes())
        .map_err(|e| format!("auth write: {e}"))?;
    let mut resp = Vec::new();
    stream
        .read_to_end(&mut resp)
        .map_err(|e| format!("auth read: {e}"))?;
    let text = String::from_utf8_lossy(&resp);
    let (_, body) = text
        .split_once("\r\n\r\n")
        .ok_or_else(|| "invalid HTTP auth response".to_owned())?;
    let json_start = body.find('{').ok_or_else(|| format!("auth body: {body}"))?;
    let json_end = body.rfind('}').ok_or_else(|| format!("auth body: {body}"))?;
    let val: Value = serde_json::from_str(&body[json_start..=json_end])
        .map_err(|e| format!("auth json: {e}"))?;
    val["token"]
        .as_str()
        .map(str::to_owned)
        .ok_or_else(|| "auth token missing".into())
}

struct SimpleWs {
    stream: TcpStream,
    buf: Vec<u8>,
}

impl SimpleWs {
    fn connect(addr: &str, token: &str) -> Result<Self, String> {
        let sock_addr: SocketAddr = addr.parse().map_err(|e| format!("addr: {e}"))?;
        let mut stream = TcpStream::connect_timeout(&sock_addr, Duration::from_millis(1500))
            .map_err(|e| format!("ws connect: {e}"))?;
        let _ = stream.set_nodelay(true);
        let _ = stream.set_write_timeout(Some(Duration::from_secs(5)));
        let _ = stream.set_read_timeout(Some(Duration::from_secs(4)));
        let path = format!("/api/ui-protocol/ws?token={}", percent_encode(token));
        let req = format!(
            "GET {path} HTTP/1.1\r\n\
             Host: {addr}\r\n\
             Upgrade: websocket\r\n\
             Connection: Upgrade\r\n\
             Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n\
             Sec-WebSocket-Version: 13\r\n\r\n"
        );
        stream
            .write_all(req.as_bytes())
            .map_err(|e| format!("ws handshake write: {e}"))?;

        let mut buf = Vec::with_capacity(4096);
        let mut tmp = [0u8; 2048];
        let header_end = loop {
            let n = stream
                .read(&mut tmp)
                .map_err(|e| format!("ws handshake read: {e}"))?;
            if n == 0 {
                return Err("ws handshake EOF".into());
            }
            buf.extend_from_slice(&tmp[..n]);
            if let Some(pos) = buf.windows(4).position(|w| w == b"\r\n\r\n") {
                break pos + 4;
            }
            if buf.len() > 16384 {
                return Err("ws header overflow".into());
            }
        };
        let head = String::from_utf8_lossy(&buf[..header_end]);
        if !head.starts_with("HTTP/1.1 101") {
            return Err(format!(
                "ws upgrade rejected: {}",
                head.lines().next().unwrap_or("")
            ));
        }
        let leftover = buf[header_end..].to_vec();
        let _ = stream.set_read_timeout(Some(Duration::from_millis(75)));
        Ok(Self {
            stream,
            buf: leftover,
        })
    }

    fn send_frame(&mut self, opcode: u8, payload: &[u8]) -> Result<(), String> {
        let mask = [0x37u8, 0xfa, 0x21, 0x3d];
        let mut out = Vec::with_capacity(payload.len() + 14);
        out.push(0x80 | (opcode & 0x0F));
        let len = payload.len();
        if len < 126 {
            out.push(0x80 | (len as u8));
        } else if len <= 65535 {
            out.push(0x80 | 126);
            out.extend_from_slice(&(len as u16).to_be_bytes());
        } else {
            out.push(0x80 | 127);
            out.extend_from_slice(&(len as u64).to_be_bytes());
        }
        out.extend_from_slice(&mask);
        for (i, b) in payload.iter().enumerate() {
            out.push(b ^ mask[i & 3]);
        }
        self.stream
            .write_all(&out)
            .and_then(|_| self.stream.flush())
            .map_err(|e| format!("ws send: {e}"))
    }

    fn send_json(&mut self, val: &Value) -> Result<(), String> {
        let s = serde_json::to_string(val).map_err(|e| e.to_string())?;
        self.send_frame(0x1, s.as_bytes())
    }

    fn try_read_text(&mut self) -> Result<Option<String>, String> {
        let mut tmp = [0u8; 8192];
        loop {
            if let Some((frame_op, payload, consumed)) = Self::parse_one_frame(&self.buf)? {
                self.buf.drain(..consumed);
                match frame_op {
                    0x1 => return Ok(Some(String::from_utf8_lossy(&payload).into_owned())),
                    0x8 => return Err("Octos WebSocket closed".into()),
                    0x9 => {
                        let _ = self.send_frame(0xA, &payload);
                        continue;
                    }
                    _ => continue,
                }
            }
            match self.stream.read(&mut tmp) {
                Ok(0) => return Err("Octos WebSocket EOF".into()),
                Ok(n) => self.buf.extend_from_slice(&tmp[..n]),
                Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {
                    return Ok(None);
                }
                Err(e) => return Err(format!("ws read: {e}")),
            }
        }
    }

    fn parse_one_frame(buf: &[u8]) -> Result<Option<(u8, Vec<u8>, usize)>, String> {
        if buf.len() < 2 {
            return Ok(None);
        }
        let opcode = buf[0] & 0x0F;
        let masked = (buf[1] & 0x80) != 0;
        let mut len = (buf[1] & 0x7F) as usize;
        let mut idx = 2;
        if len == 126 {
            if buf.len() < 4 {
                return Ok(None);
            }
            len = u16::from_be_bytes([buf[2], buf[3]]) as usize;
            idx = 4;
        } else if len == 127 {
            if buf.len() < 10 {
                return Ok(None);
            }
            let mut b8 = [0u8; 8];
            b8.copy_from_slice(&buf[2..10]);
            len = u64::from_be_bytes(b8) as usize;
            idx = 10;
        }
        let mask_len = if masked { 4 } else { 0 };
        if buf.len() < idx + mask_len + len {
            return Ok(None);
        }
        let mut data = buf[idx + mask_len..idx + mask_len + len].to_vec();
        if masked {
            let m = &buf[idx..idx + 4];
            for (i, b) in data.iter_mut().enumerate() {
                *b ^= m[i & 3];
            }
        }
        Ok(Some((opcode, data, idx + mask_len + len)))
    }
}

fn summarize_tool_call(outer_name: &str, args_preview: &str) -> (String, String) {
    if let Ok(v) = serde_json::from_str::<Value>(args_preview) {
        if let Some(inner) = v["name"].as_str() {
            if outer_name == "discover_tools" {
                return (format!("发现技能工具 · {inner}"), "加载工具契约".into());
            }
            if outer_name == "run_tool" {
                let inner_args = if v["arguments"].is_object() {
                    serde_json::to_string(&v["arguments"]).unwrap_or_default()
                } else {
                    String::new()
                };
                return (format!("调用实机技能 · {inner}"), inner_args);
            }
        }
    }
    (format!("工具调用 · {outer_name}"), args_preview.chars().take(90).collect())
}

fn clean_display_markdown(raw: &str) -> String {
    let mut s = raw.replace("**", "").replace('`', "");
    // Convert markdown links `[label](url)` into clean `label: url` for native Makepad text display
    while let Some(lb) = s.find('[') {
        let Some(rb_rel) = s[lb..].find("](") else {
            break;
        };
        let rb = lb + rb_rel;
        let Some( rp_rel ) = s[rb + 2..].find(')') else {
            break;
        };
        let rp = rb + 2 + rp_rel;
        let label = &s[lb + 1..rb];
        let url = &s[rb + 2..rp];
        let rep = format!("【{label}】{url}");
        s.replace_range(lb..=rp, &rep);
    }
    s
}

fn spawn_octos_worker() -> (mpsc::Sender<WorkerCmd>, mpsc::Receiver<WorkerEvt>) {
    let (cmd_tx, cmd_rx) = mpsc::channel::<WorkerCmd>();
    let (evt_tx, evt_rx) = mpsc::channel::<WorkerEvt>();

    std::thread::Builder::new()
        .name("aisle-octos-skill-chat".into())
        .spawn(move || {
            let mut ws: Option<SimpleWs> = None;
            let mut session_id = format!("studio-nano-{}", now_millis());
            let mut req_seq = 1u64;
            let mut autostart_attempted = false;

            let connect_and_open = |session_id: &str, autostart_attempted: &mut bool| -> Result<SimpleWs, String> {
                let token = match fetch_solo_token(OCTOS_ADDR) {
                    Ok(t) => t,
                    Err(e) => {
                        if !*autostart_attempted {
                            *autostart_attempted = true;
                            try_autostart_octos_backend();
                            for _ in 0..8 {
                                std::thread::sleep(Duration::from_millis(650));
                                if let Ok(t2) = fetch_solo_token(OCTOS_ADDR) {
                                    let mut sock = SimpleWs::connect(OCTOS_ADDR, &t2)?;
                                    sock.send_json(&json!({
                                        "jsonrpc": "2.0",
                                        "id": "open",
                                        "method": "session/open",
                                        "params": {
                                            "session_id": session_id,
                                            "profile_id": OCTOS_PROFILE
                                        }
                                    }))?;
                                    return Ok(sock);
                                }
                            }
                        }
                        return Err(e);
                    }
                };
                let mut sock = SimpleWs::connect(OCTOS_ADDR, &token)?;
                sock.send_json(&json!({
                    "jsonrpc": "2.0",
                    "id": "open",
                    "method": "session/open",
                    "params": {
                        "session_id": session_id,
                        "profile_id": OCTOS_PROFILE
                    }
                }))?;
                Ok(sock)
            };

            match connect_and_open(&session_id, &mut autostart_attempted) {
                Ok(s) => {
                    ws = Some(s);
                    let _ = evt_tx.send(WorkerEvt::Connection {
                        online: true,
                        session_id: session_id.clone(),
                        note: format!("已连接 Octos ({OCTOS_ADDR} · Profile: {OCTOS_PROFILE})"),
                    });
                    SignalToUI::set_ui_signal();
                }
                Err(err) => {
                    let _ = evt_tx.send(WorkerEvt::Connection {
                        online: false,
                        session_id: session_id.clone(),
                        note: err,
                    });
                    SignalToUI::set_ui_signal();
                }
            }

            loop {
                while let Ok(cmd) = cmd_rx.try_recv() {
                    match cmd {
                        WorkerCmd::Reconnect => {
                            ws = None;
                            autostart_attempted = false;
                            match connect_and_open(&session_id, &mut autostart_attempted) {
                                Ok(s) => {
                                    ws = Some(s);
                                    let _ = evt_tx.send(WorkerEvt::Connection {
                                        online: true,
                                        session_id: session_id.clone(),
                                        note: format!("已重新连接 Octos ({OCTOS_ADDR} · Profile: {OCTOS_PROFILE})"),
                                    });
                                }
                                Err(err) => {
                                    let _ = evt_tx.send(WorkerEvt::Connection {
                                        online: false,
                                        session_id: session_id.clone(),
                                        note: err,
                                    });
                                }
                            }
                            SignalToUI::set_ui_signal();
                        }
                        WorkerCmd::NewSession => {
                            session_id = format!("studio-nano-{}", now_millis());
                            if let Some(sock) = ws.as_mut() {
                                if sock
                                    .send_json(&json!({
                                        "jsonrpc": "2.0",
                                        "id": format!("open-{}", now_millis()),
                                        "method": "session/open",
                                        "params": {
                                            "session_id": session_id,
                                            "profile_id": OCTOS_PROFILE
                                        }
                                    }))
                                    .is_ok()
                                {
                                    let _ = evt_tx.send(WorkerEvt::Connection {
                                        online: true,
                                        session_id: session_id.clone(),
                                        note: format!("已开启新会话 ({session_id})"),
                                    });
                                    SignalToUI::set_ui_signal();
                                    continue;
                                }
                            }
                            ws = connect_and_open(&session_id, &mut autostart_attempted).ok();
                            let _ = evt_tx.send(WorkerEvt::Connection {
                                online: ws.is_some(),
                                session_id: session_id.clone(),
                                note: if ws.is_some() {
                                    format!("已开启新会话 ({session_id})")
                                } else {
                                    "Octos 未连接，请点击「重连服务」".into()
                                },
                            });
                            SignalToUI::set_ui_signal();
                        }
                        WorkerCmd::SendPrompt(text) => {
                            if ws.is_none() {
                                match connect_and_open(&session_id, &mut autostart_attempted) {
                                    Ok(s) => {
                                        ws = Some(s);
                                        let _ = evt_tx.send(WorkerEvt::Connection {
                                            online: true,
                                            session_id: session_id.clone(),
                                            note: format!("已连接 Octos ({OCTOS_ADDR})"),
                                        });
                                    }
                                    Err(err) => {
                                        let _ = evt_tx.send(WorkerEvt::TurnFinished {
                                            outcome: "failed".into(),
                                            error: Some(format!("无法连接本地 Octos 服务 ({OCTOS_ADDR}): {err}")),
                                        });
                                        SignalToUI::set_ui_signal();
                                        continue;
                                    }
                                }
                            }
                            req_seq += 1;
                            let turn_id = make_uuid_v4(req_seq);
                            let payload = json!({
                                "jsonrpc": "2.0",
                                "id": format!("send-{req_seq}"),
                                "method": "turn/start",
                                "params": {
                                    "session_id": session_id,
                                    "turn_id": turn_id,
                                    "input": [{"kind": "text", "text": text}]
                                }
                            });
                            let send_res = ws.as_mut().unwrap().send_json(&payload);
                            if let Err(err) = send_res {
                                ws = None;
                                let _ = evt_tx.send(WorkerEvt::Connection {
                                    online: false,
                                    session_id: session_id.clone(),
                                    note: format!("发送中断: {err}"),
                                });
                                let _ = evt_tx.send(WorkerEvt::TurnFinished {
                                    outcome: "failed".into(),
                                    error: Some(format!("连接中断，请重连后重试: {err}")),
                                });
                                SignalToUI::set_ui_signal();
                            } else {
                                let _ = evt_tx.send(WorkerEvt::Progress("正在思考与匹配实机 Skill…".into()));
                                SignalToUI::set_ui_signal();
                            }
                        }
                    }
                }

                let Some(sock) = ws.as_mut() else {
                    std::thread::sleep(Duration::from_millis(80));
                    continue;
                };

                match sock.try_read_text() {
                    Ok(Some(raw)) => {
                        if let Ok(msg) = serde_json::from_str::<Value>(&raw) {
                            handle_ws_json(&msg, &evt_tx);
                            SignalToUI::set_ui_signal();
                        }
                    }
                    Ok(None) => {}
                    Err(err) => {
                        ws = None;
                        let _ = evt_tx.send(WorkerEvt::Connection {
                            online: false,
                            session_id: session_id.clone(),
                            note: err,
                        });
                        SignalToUI::set_ui_signal();
                    }
                }
            }
        })
        .expect("spawn aisle-octos-skill-chat thread");

    (cmd_tx, evt_rx)
}

fn handle_ws_json(msg: &Value, evt_tx: &mpsc::Sender<WorkerEvt>) {
    if let Some(err) = msg.get("error") {
        let em = err["message"].as_str().unwrap_or("Octos RPC error").to_owned();
        let _ = evt_tx.send(WorkerEvt::TurnFinished {
            outcome: "failed".into(),
            error: Some(em),
        });
        return;
    }
    let method = msg["method"].as_str().unwrap_or("");
    let params = &msg["params"];
    match method {
        "progress/updated" => {
            let kind = params["metadata"]["kind"].as_str().unwrap_or("");
            if kind == "thinking" {
                let _ = evt_tx.send(WorkerEvt::Progress("Octos 正在规划技能调用…".into()));
            } else if let Some(m) = params["metadata"]["message"].as_str() {
                if !m.is_empty() {
                    let _ = evt_tx.send(WorkerEvt::Progress(m.to_owned()));
                }
            }
        }
        "projection/envelope" => {
            let payload = &params["payload"];
            let ptype = payload["type"].as_str().unwrap_or("");
            let data = &payload["data"];
            match ptype {
                "assistant_delta" => {
                    let seg = data["assistant_segment_id"]
                        .as_str()
                        .or_else(|| params["turn_id"].as_str())
                        .unwrap_or("seg")
                        .to_owned();
                    let text = data["text"].as_str().unwrap_or("").to_owned();
                    if !text.is_empty() {
                        let _ = evt_tx.send(WorkerEvt::AssistantDelta {
                            segment_id: seg,
                            text,
                        });
                    }
                }
                "assistant_persisted" => {
                    let seg = data["assistant_segment_id"]
                        .as_str()
                        .or_else(|| params["turn_id"].as_str())
                        .unwrap_or("seg")
                        .to_owned();
                    let text = data["text"].as_str().unwrap_or("").to_owned();
                    if !text.is_empty() {
                        let _ = evt_tx.send(WorkerEvt::AssistantPersisted {
                            segment_id: seg,
                            text,
                        });
                    }
                }
                "tool_start" => {
                    let call_id = data["tool_call_id"].as_str().unwrap_or("").to_owned();
                    let name = data["name"].as_str().unwrap_or("tool").to_owned();
                    let args_preview = data["arguments_preview"].as_str().unwrap_or("").to_owned();
                    let _ = evt_tx.send(WorkerEvt::Progress(format!("正在执行技能工具: {name}…")));
                    let _ = evt_tx.send(WorkerEvt::ToolStart {
                        call_id,
                        name,
                        args_preview,
                    });
                }
                "tool_end" => {
                    let call_id = data["tool_call_id"].as_str().unwrap_or("").to_owned();
                    let status = data["status"].as_str().unwrap_or("complete");
                    let ok = status == "complete";
                    let dur = data["duration_ms"]
                        .as_u64()
                        .map(|ms| format!(" ({:.1}s)", ms as f64 / 1000.0))
                        .unwrap_or_default();
                    let summary = if ok {
                        format!("执行完成{dur}")
                    } else {
                        let e = data["error"]
                            .as_str()
                            .or_else(|| data["reason"].as_str())
                            .unwrap_or(status);
                        format!("异常: {e}{dur}")
                    };
                    let _ = evt_tx.send(WorkerEvt::ToolEnd {
                        call_id,
                        ok,
                        summary,
                    });
                }
                "turn_terminal" => {
                    let outcome = data["outcome"].as_str().unwrap_or("completed").to_owned();
                    let error = data["error"]["message"].as_str().map(str::to_owned);
                    let _ = evt_tx.send(WorkerEvt::TurnFinished { outcome, error });
                }
                _ => {}
            }
        }
        _ => {}
    }
}

script_mod! {
    use mod.prelude.widgets.*
    use mod.widgets.*

    mod.widgets.OctosSkillPaneBase = #(OctosSkillPane::register_widget(vm))

    let OctosCard = mod.widgets.ux.Card{
        padding: 12.0 spacing: 8.0 flow: Down
        draw_bg +: {light: mod.widgets.ux.LIGHT border_radius: 7.0}
    }

    let QuickActionBtn = mod.widgets.ux.ToolButton{
        width: Fill height: 32 min_height: 32
        align: Align{x: 0.0 y: 0.5}
        padding: Inset{left: 10 right: 10 top: 0 bottom: 0}
        draw_text +: {
            text_style: mod.widgets.ux.FONT_REGULAR{font_size: 11.5}
        }
    }

    let OctosChatInput = TextInput{
        width: Fill height: 38 is_multiline: false
        padding: Inset{left: 12 right: 12 top: 8 bottom: 8}
        empty_text: "输入自然语言调用 Octos 实机 Skill（例如：自动导航过去夹取黑色方块 / 确认无人，可以移动夹取 / 急停）"
        draw_text +: {
            text_style: mod.widgets.ux.FONT_REGULAR{font_size: 12.5}
        }
        draw_bg +: {
            light: instance(0.0)
            pixel: fn() {
                let sdf = Sdf2d.viewport(self.pos * self.rect_size)
                sdf.box(0.5, 0.5, self.rect_size.x - 1.0, self.rect_size.y - 1.0, 6.0)
                let fill = mix(#x1B1D22, #xFFFFFF, self.light)
                let edge0 = mix(#x30343D, #xD9DDE5, self.light)
                let acc = mix(#x0A84FF, #x007AFF, self.light)
                sdf.fill_keep(fill)
                sdf.stroke(mix(edge0, acc, self.focus), 1.2)
                return sdf.result
            }
        }
    }

    mod.widgets.AisleOctos = set_type_default() do mod.widgets.OctosSkillPaneBase{
        width: Fill height: Fill flow: Down spacing: 0

        top_bar := View{
            width: Fill height: 48 flow: Right align: Align{y: 0.5}
            padding: Inset{left: 16 right: 16 top: 0 bottom: 0}
            spacing: 8
            show_bg: true
            draw_bg +: {
                light: instance(0.0)
                pixel: fn() {
                    let base = mix(#x202227, #xF6F7F9, self.light)
                    let edge = mix(#x2B2E36, #xDFE2E8, self.light)
                    let t = step(self.rect_size.y - 1.0, self.pos.y * self.rect_size.y)
                    return mix(base, edge, t)
                }
            }
            conn_badge := Label{
                width: Fill max_lines: 1 text_overflow: Ellipsis
                text: "● Octos 实机技能引擎 · 连接中…"
                draw_text +: {
                    light: instance(0.0)
                    online: instance(0.0)
                    text_style: mod.widgets.ux.FONT_BOLD{font_size: 12.0}
                    get_color: fn() {
                        let good = mix(#x30D158, #x1E8E3E, self.light)
                        let off = mix(#xFF9F0A, #xB25E00, self.light)
                        return mix(off, good, self.online)
                    }
                }
            }
            btn_new_session := mod.widgets.ux.ToolButton{height: 32 min_height: 32 text: "新建对话"}
            btn_refresh_skills := mod.widgets.ux.ToolButton{height: 32 min_height: 32 text: "刷新技能库"}
            btn_reconnect := mod.widgets.ux.ToolButton{height: 32 min_height: 32 text: "重连 Octos"}
            btn_estop := mod.widgets.ux.StopButton{height: 32 min_height: 32 padding: Inset{left: 14 right: 14} text: "■ 全局急停"}
        }

        main_split := View{
            width: Fill height: Fill flow: Right spacing: 12
            padding: Inset{left: 16 right: 16 top: 12 bottom: 12}

            sidebar := ScrollYView{
                width: 312 height: Fill flow: Down spacing: 10

                skills_card := OctosCard{
                    width: Fill height: Fit
                    skills_title := Label{
                        width: Fill text: "已挂载 Octos 实机 Skills (Profile: nano)"
                        draw_text +: {
                            light: instance(0.0)
                            text_style: mod.widgets.ux.FONT_BOLD{font_size: 12.0}
                            get_color: fn() { return mix(#xEEF0F4, #x1C1E23, self.light) }
                        }
                    }
                    skills_body := Label{
                        width: Fill max_lines: 24 text: ""
                        draw_text +: {
                            light: instance(0.0)
                            text_style: mod.widgets.ux.FONT_REGULAR{font_size: 11.0}
                            get_color: fn() { return mix(#xAEB5C2, #x4B525E, self.light) }
                        }
                    }
                    skills_dir_label := Label{
                        width: Fill max_lines: 2 text_overflow: Ellipsis text: ""
                        draw_text +: {
                            light: instance(0.0)
                            text_style: mod.widgets.ux.FONT_REGULAR{font_size: 9.5}
                            get_color: fn() { return mix(#x767E8E, #x7E8694, self.light) }
                        }
                    }
                }

                quick_card := OctosCard{
                    width: Fill height: Fit spacing: 6
                    quick_title := Label{
                        width: Fill text: "一键调用实机 Skill 与安全确认"
                        draw_text +: {
                            light: instance(0.0)
                            text_style: mod.widgets.ux.FONT_BOLD{font_size: 12.0}
                            get_color: fn() { return mix(#xEEF0F4, #x1C1E23, self.light) }
                        }
                    }
                    q_check := QuickActionBtn{text: "✦ 检查机器人连接与三路相机状态"}
                    q_clean_trash := QuickActionBtn{text: "✦ 一键清扫地面垃圾（方块+纸团）"}
                    q_nav_grasp := QuickActionBtn{text: "✦ 自动导航过去夹取黑色方块"}
                    q_confirm_nav := QuickActionBtn{text: "✓ 确认无人，可以移动夹取"}
                    q_static_grasp := QuickActionBtn{text: "✦ 夹取地上的黑色方块（原地右臂）"}
                    q_confirm_static := QuickActionBtn{text: "✓ 确认无人，可以夹取"}
                    q_fold_right := QuickActionBtn{text: "↺ 右臂松开夹爪并折叠归位"}
                    q_valve := QuickActionBtn{text: "✦ 启动左臂关闭阀门任务"}
                }
            }

            chat_column := OctosCard{
                width: Fill height: Fill spacing: 8 padding: 12.0

                session_bar := View{
                    width: Fill height: 24 flow: Right align: Align{y: 0.5} spacing: 8
                    session_label := Label{
                        width: Fill max_lines: 1 text_overflow: Ellipsis
                        text: "Octos Skill 对话控制台 · 实时对接 127.0.0.1:50080"
                        draw_text +: {
                            light: instance(0.0)
                            text_style: mod.widgets.ux.FONT_MEDIUM{font_size: 11.0}
                            get_color: fn() { return mix(#x9DA4B2, #x5E6675, self.light) }
                        }
                    }
                    turn_status := Label{
                        width: Fit max_lines: 1 text: "就绪"
                        draw_text +: {
                            light: instance(0.0)
                            busy: instance(0.0)
                            text_style: mod.widgets.ux.FONT_MEDIUM{font_size: 11.0}
                            get_color: fn() {
                                let idle = mix(#x30D158, #x1E8E3E, self.light)
                                let run = mix(#x64B5FF, #x0066CC, self.light)
                                return mix(idle, run, self.busy)
                            }
                        }
                    }
                }

                octos_chat_list := PortalList{
                    width: Fill height: Fill
                    flow: Down
                    drag_scrolling: true

                    UserMsg := View{
                        width: Fill height: Fit flow: Right align: Align{x: 1.0 y: 0.5}
                        padding: Inset{left: 72 right: 8 top: 4 bottom: 4}
                        bubble := View{
                            width: Fit height: Fit
                            padding: Inset{left: 14 right: 14 top: 8 bottom: 8}
                            show_bg: true
                            draw_bg +: {
                                light: instance(0.0)
                                pixel: fn() {
                                    let sdf = Sdf2d.viewport(self.pos * self.rect_size)
                                    sdf.box(0.5, 0.5, self.rect_size.x - 1.0, self.rect_size.y - 1.0, 10.0)
                                    sdf.fill(mix(#x0A84FF, #x007AFF, self.light))
                                    return sdf.result
                                }
                            }
                            body := Label{
                                width: Fit max_lines: 12 text: ""
                                draw_text +: {
                                    color: #xFFFFFF
                                    text_style: mod.widgets.ux.FONT_REGULAR{font_size: 12.5}
                                }
                            }
                        }
                    }

                    UserMsgWide := View{
                        width: Fill height: Fit flow: Right align: Align{x: 1.0 y: 0.5}
                        padding: Inset{left: 72 right: 8 top: 4 bottom: 4}
                        bubble := View{
                            width: Fill height: Fit
                            padding: Inset{left: 14 right: 14 top: 8 bottom: 8}
                            show_bg: true
                            draw_bg +: {
                                light: instance(0.0)
                                pixel: fn() {
                                    let sdf = Sdf2d.viewport(self.pos * self.rect_size)
                                    sdf.box(0.5, 0.5, self.rect_size.x - 1.0, self.rect_size.y - 1.0, 10.0)
                                    sdf.fill(mix(#x0A84FF, #x007AFF, self.light))
                                    return sdf.result
                                }
                            }
                            body := Label{
                                width: Fill max_lines: 12 text: ""
                                draw_text +: {
                                    color: #xFFFFFF
                                    text_style: mod.widgets.ux.FONT_REGULAR{font_size: 12.5}
                                }
                            }
                        }
                    }

                    ToolRow := View{
                        width: Fill height: Fit
                        padding: Inset{left: 8 right: 32 top: 2 bottom: 2}
                        card := View{
                            width: Fill height: Fit flow: Right align: Align{y: 0.5}
                            padding: Inset{left: 10 right: 10 top: 6 bottom: 6}
                            spacing: 10
                            show_bg: true
                            draw_bg +: {
                                light: instance(0.0)
                                pixel: fn() {
                                    let sdf = Sdf2d.viewport(self.pos * self.rect_size)
                                    sdf.box(0.5, 0.5, self.rect_size.x - 1.0, self.rect_size.y - 1.0, 6.0)
                                    sdf.fill_keep(mix(#x1B1D22, #xF4F6FA, self.light))
                                    sdf.stroke(mix(#x30343D, #xD9DDE5, self.light), 1.0)
                                    return sdf.result
                                }
                            }
                            tool_name := Label{
                                width: Fit max_lines: 1 text: ""
                                draw_text +: {
                                    light: instance(0.0)
                                    text_style: mod.widgets.ux.FONT_MEDIUM{font_size: 11.0}
                                    get_color: fn() { return mix(#xEEF0F4, #x1C1E23, self.light) }
                                }
                            }
                            tool_detail := Label{
                                width: Fill max_lines: 1 text_overflow: Ellipsis align: Align{x: 1.0 y: 0.5} text: ""
                                draw_text +: {
                                    light: instance(0.0)
                                    warn: instance(0.0)
                                    text_style: mod.widgets.ux.FONT_MEDIUM{font_size: 11.0}
                                    get_color: fn() {
                                        let good = mix(#x30D158, #x1E8E3E, self.light)
                                        let wn = mix(#xFF9F0A, #xB25E00, self.light)
                                        return mix(good, wn, self.warn)
                                    }
                                }
                            }
                        }
                    }

                    AssistantMsg := View{
                        width: Fill height: Fit
                        padding: Inset{left: 8 right: 32 top: 4 bottom: 4}
                        card := View{
                            width: Fill height: Fit flow: Down spacing: 5
                            padding: Inset{left: 12 right: 12 top: 9 bottom: 10}
                            show_bg: true
                            draw_bg +: {
                                light: instance(0.0)
                                pixel: fn() {
                                    let sdf = Sdf2d.viewport(self.pos * self.rect_size)
                                    sdf.box(0.5, 0.5, self.rect_size.x - 1.0, self.rect_size.y - 1.0, 8.0)
                                    sdf.fill_keep(mix(#x22242A, #xFFFFFF, self.light))
                                    sdf.stroke(mix(#x30343D, #xD9DDE5, self.light), 1.0)
                                    return sdf.result
                                }
                            }
                            speaker := Label{
                                width: Fill max_lines: 1 text: "Octos · Nano Skill Agent"
                                draw_text +: {
                                    light: instance(0.0)
                                    text_style: mod.widgets.ux.FONT_BOLD{font_size: 10.5}
                                    get_color: fn() { return mix(#x64B5FF, #x0066CC, self.light) }
                                }
                            }
                            body := Label{
                                width: Fill max_lines: 42 text: ""
                                draw_text +: {
                                    light: instance(0.0)
                                    text_style: mod.widgets.ux.FONT_REGULAR{font_size: 12.5}
                                    get_color: fn() { return mix(#xEEF0F4, #x1C1E23, self.light) }
                                }
                            }
                        }
                    }
                }

                thinking_strip := View{
                    visible: false width: Fill height: Fit
                    padding: Inset{left: 8 right: 8 top: 2 bottom: 2}
                    thinking_label := Label{
                        width: Fill max_lines: 1 text_overflow: Ellipsis
                        text: "正在思考..."
                        draw_text +: {
                            light: instance(0.0)
                            text_style: mod.widgets.ux.FONT_REGULAR{font_size: 11.5}
                            get_color: fn() { return mix(#x8E96A4, #x6E7685, self.light) }
                        }
                    }
                }

                composer_row := View{
                    width: Fill height: Fit flow: Right spacing: 8 align: Align{y: 0.5}
                    chat_input := OctosChatInput{}
                    btn_send := mod.widgets.ux.PrimaryButton{
                        height: 38 min_height: 38 padding: Inset{left: 18 right: 18}
                        text: "发送"
                    }
                }
            }
        }
    }
}

#[derive(Script, ScriptHook, Widget)]
pub struct OctosSkillPane {
    #[deref]
    view: View,
    #[rust]
    rows: Vec<OctosChatRow>,
    #[rust]
    applied_theme_rev: u64,
}

impl Widget for OctosSkillPane {
    fn handle_event(&mut self, cx: &mut Cx, event: &Event, scope: &mut Scope) {
        if !self.view.visible {
            return;
        }
        let uid = self.widget_uid();
        let actions = cx.capture_actions(|cx| self.view.handle_event(cx, event, scope));

        if self.view.button(cx, ids!(btn_new_session)).clicked(&actions) {
            cx.widget_action(uid, OctosChatAction::NewSession);
        }
        if self.view.button(cx, ids!(btn_refresh_skills)).clicked(&actions) {
            cx.widget_action(uid, OctosChatAction::RefreshSkills);
        }
        if self.view.button(cx, ids!(btn_reconnect)).clicked(&actions) {
            cx.widget_action(uid, OctosChatAction::Reconnect);
        }
        if self.view.button(cx, ids!(btn_estop)).clicked(&actions) {
            cx.widget_action(uid, OctosChatAction::EmergencyStop);
        }

        let quick_map: &[(&[LiveId], &str)] = &[
            (ids!(q_check), "检查机器人连接"),
            (ids!(q_clean_trash), "清扫垃圾"),
            (ids!(q_nav_grasp), "自动导航过去夹取黑色方块"),
            (ids!(q_confirm_nav), "确认无人，可以移动夹取"),
            (ids!(q_static_grasp), "夹取地上的黑色方块"),
            (ids!(q_confirm_static), "确认无人，可以夹取"),
            (ids!(q_fold_right), "右臂松开并折叠归位"),
            (ids!(q_valve), "关闭阀门"),
        ];
        for (btn_id, prompt) in quick_map {
            if self.view.button(cx, btn_id).clicked(&actions) {
                cx.widget_action(uid, OctosChatAction::Send((*prompt).to_owned()));
            }
        }

        let submitted = self.view.button(cx, ids!(btn_send)).clicked(&actions)
            || self
                .view
                .text_input(cx, ids!(chat_input))
                .returned(&actions)
                .is_some();
        if submitted {
            let input = self.view.text_input(cx, ids!(chat_input));
            let text = input.text().trim().to_owned();
            if !text.is_empty() {
                input.set_text(cx, "");
                cx.widget_action(uid, OctosChatAction::Send(text));
            }
        }

        cx.extend_actions(actions);
    }

    fn draw_walk(&mut self, cx: &mut Cx2d, scope: &mut Scope, walk: Walk) -> DrawStep {
        let light = frame::light_mode();
        let rev = frame::theme_revision();
        if self.applied_theme_rev != rev {
            self.applied_theme_rev = rev;
            frame::apply_light_in(
                cx,
                &mut self.view,
                &[
                    (ids!(top_bar), frame::Themed::Bg),
                    (ids!(btn_new_session), frame::Themed::Both),
                    (ids!(btn_refresh_skills), frame::Themed::Both),
                    (ids!(btn_reconnect), frame::Themed::Both),
                    (ids!(btn_estop), frame::Themed::Both),
                    (ids!(skills_card), frame::Themed::Bg),
                    (ids!(skills_title), frame::Themed::Text),
                    (ids!(skills_body), frame::Themed::Text),
                    (ids!(skills_dir_label), frame::Themed::Text),
                    (ids!(quick_card), frame::Themed::Bg),
                    (ids!(quick_title), frame::Themed::Text),
                    (ids!(q_check), frame::Themed::Both),
                    (ids!(q_clean_trash), frame::Themed::Both),
                    (ids!(q_nav_grasp), frame::Themed::Both),
                    (ids!(q_confirm_nav), frame::Themed::Both),
                    (ids!(q_static_grasp), frame::Themed::Both),
                    (ids!(q_confirm_static), frame::Themed::Both),
                    (ids!(q_fold_right), frame::Themed::Both),
                    (ids!(q_valve), frame::Themed::Both),
                    (ids!(chat_column), frame::Themed::Bg),
                    (ids!(session_label), frame::Themed::Text),
                    (ids!(thinking_label), frame::Themed::Text),
                    (ids!(chat_input), frame::Themed::Bg),
                    (ids!(btn_send), frame::Themed::Both),
                ],
                light,
            );
        }

        while let Some(step) = self.view.draw_walk(cx, scope, walk).step() {
            if let Some(mut list) = step.borrow_mut::<PortalList>() {
                let count = self.rows.len();
                list.set_item_range(cx, 0, count);
                while let Some(k) = list.next_visible_item(cx) {
                    if k >= count {
                        continue;
                    }
                    match &self.rows[k] {
                        OctosChatRow::User { text } => {
                            let is_wide = text.chars().count() > 26 || text.contains('\n');
                            let row = if is_wide {
                                list.item(cx, k, id!(UserMsgWide))
                            } else {
                                list.item(cx, k, id!(UserMsg))
                            };
                            let mut bubble = row.widget(cx, ids!(bubble));
                            script_apply_eval!(cx, bubble, {draw_bg +: {light: #(light)}});
                            row.label(cx, ids!(body)).set_text(cx, text);
                            row.draw_all(cx, &mut Scope::empty());
                        }
                        OctosChatRow::Tool {
                            title,
                            detail,
                            warn,
                            ..
                        } => {
                            let row = list.item(cx, k, id!(ToolRow));
                            let mut card = row.widget(cx, ids!(card));
                            script_apply_eval!(cx, card, {draw_bg +: {light: #(light)}});
                            let mut tn = row.widget(cx, ids!(tool_name));
                            script_apply_eval!(cx, tn, {draw_text +: {light: #(light)}});
                            let w_f = if *warn { 1.0 } else { 0.0 };
                            let mut td = row.widget(cx, ids!(tool_detail));
                            script_apply_eval!(cx, td, {draw_text +: {light: #(light), warn: #(w_f)}});
                            row.label(cx, ids!(tool_name)).set_text(cx, title);
                            row.label(cx, ids!(tool_detail)).set_text(cx, detail);
                            row.draw_all(cx, &mut Scope::empty());
                        }
                        OctosChatRow::Assistant { speaker, text, .. } => {
                            let row = list.item(cx, k, id!(AssistantMsg));
                            let mut card = row.widget(cx, ids!(card));
                            script_apply_eval!(cx, card, {draw_bg +: {light: #(light)}});
                            let mut sp = row.widget(cx, ids!(speaker));
                            script_apply_eval!(cx, sp, {draw_text +: {light: #(light)}});
                            let mut bd = row.widget(cx, ids!(body));
                            script_apply_eval!(cx, bd, {draw_text +: {light: #(light)}});
                            row.label(cx, ids!(speaker)).set_text(cx, speaker);
                            row.label(cx, ids!(body)).set_text(cx, text);
                            row.draw_all(cx, &mut Scope::empty());
                        }
                    }
                }
            }
        }
        DrawStep::done()
    }
}

pub struct OctosSkillPanel {
    root: WidgetRef,
    cmd_tx: mpsc::Sender<WorkerCmd>,
    evt_rx: mpsc::Receiver<WorkerEvt>,
    rows: Vec<OctosChatRow>,
    online: bool,
    busy: bool,
    session_id: String,
    conn_note: String,
    progress_note: String,
    skills_dir: String,
    skills: Vec<InstalledSkillInfo>,
    dirty: bool,
    last_lang_rev: u64,
}

impl OctosSkillPanel {
    pub fn new(vm: &mut ScriptVm) -> Self {
        let value = script_eval!(vm, { use mod.widgets.* AisleOctos{} });
        let root = WidgetRef::script_from_value(vm, value);
        let (cmd_tx, evt_rx) = spawn_octos_worker();
        let (skills_dir, skills) = load_installed_skills();
        let welcome = concat!(
            "已接入本地 Octos 实机技能派发中心（Profile: nano）。\n\n",
            "您可以直接在下方输入自然语言或点击左侧快捷指令调用已封装好的实机 Skill：\n",
            "• 移动寻物与抓取：“自动导航过去夹取黑色方块” → 现场确认后回复 “确认无人，可以移动夹取”\n",
            "• 原地右臂抓取：“夹取地上的黑色方块”（头部云台未见目标时会自动上下左右微步寻物）\n",
            "• 左臂关阀 / 紧急停止：“关闭阀门” 或点击右上角 “■ 全局急停”"
        );
        Self {
            root,
            cmd_tx,
            evt_rx,
            rows: vec![OctosChatRow::Assistant {
                segment_id: "welcome".into(),
                speaker: "Octos · Nano Skill Agent".into(),
                text: welcome.into(),
            }],
            online: false,
            busy: false,
            session_id: "initializing".into(),
            conn_note: "正在连接本地 Octos 服务 (127.0.0.1:50080)…".into(),
            progress_note: "就绪".into(),
            skills_dir,
            skills,
            dirty: true,
            last_lang_rev: u64::MAX,
        }
    }

    fn send_user_prompt(&mut self, text: String) {
        let trimmed = text.trim().to_owned();
        if trimmed.is_empty() {
            return;
        }
        self.rows.push(OctosChatRow::User {
            text: trimmed.clone(),
        });
        self.busy = true;
        self.progress_note = "已发送指令，等待 Octos 响应…".into();
        let _ = self.cmd_tx.send(WorkerCmd::SendPrompt(trimmed));
        self.dirty = true;
    }

    fn drain_events(&mut self) -> bool {
        let mut changed = false;
        while let Ok(evt) = self.evt_rx.try_recv() {
            changed = true;
            match evt {
                WorkerEvt::Connection {
                    online,
                    session_id,
                    note,
                } => {
                    self.online = online;
                    self.session_id = session_id;
                    self.conn_note = note;
                }
                WorkerEvt::Progress(msg) => {
                    self.busy = true;
                    self.progress_note = msg;
                }
                WorkerEvt::ToolStart {
                    call_id,
                    name,
                    args_preview,
                } => {
                    let (title, arg_txt) = summarize_tool_call(&name, &args_preview);
                    let detail = if arg_txt.is_empty() {
                        "⚙ 执行中…".into()
                    } else {
                        format!("⚙ {arg_txt}")
                    };
                    self.rows.push(OctosChatRow::Tool {
                        call_id,
                        title,
                        detail,
                        warn: false,
                    });
                }
                WorkerEvt::ToolEnd {
                    call_id,
                    ok,
                    summary,
                } => {
                    if let Some(OctosChatRow::Tool { detail, warn, .. }) = self
                        .rows
                        .iter_mut()
                        .rev()
                        .find(|r| matches!(r, OctosChatRow::Tool { call_id: id, .. } if *id == call_id))
                    {
                        *warn = !ok;
                        *detail = if ok {
                            format!("✓ {summary}")
                        } else {
                            format!("⚠ {summary}")
                        };
                    }
                }
                WorkerEvt::AssistantDelta { segment_id, text } => {
                    let clean = clean_display_markdown(&text);
                    if let Some(OctosChatRow::Assistant {
                        text: existing, ..
                    }) = self.rows.iter_mut().rev().find(|r| {
                        matches!(r, OctosChatRow::Assistant { segment_id: id, .. } if *id == segment_id)
                    }) {
                        existing.push_str(&clean);
                    } else {
                        self.rows.push(OctosChatRow::Assistant {
                            segment_id,
                            speaker: "Octos · Nano Skill Agent".into(),
                            text: clean,
                        });
                    }
                }
                WorkerEvt::AssistantPersisted { segment_id, text } => {
                    let clean = clean_display_markdown(&text);
                    if let Some(OctosChatRow::Assistant {
                        text: existing, ..
                    }) = self.rows.iter_mut().rev().find(|r| {
                        matches!(r, OctosChatRow::Assistant { segment_id: id, .. } if *id == segment_id)
                    }) {
                        *existing = clean;
                    } else {
                        self.rows.push(OctosChatRow::Assistant {
                            segment_id,
                            speaker: "Octos · Nano Skill Agent".into(),
                            text: clean,
                        });
                    }
                }
                WorkerEvt::TurnFinished { outcome, error } => {
                    self.busy = false;
                    if let Some(err) = error {
                        self.progress_note = format!("执行异常: {outcome}");
                        self.rows.push(OctosChatRow::Assistant {
                            segment_id: format!("err-{}", now_millis()),
                            speaker: "Octos · 系统提示".into(),
                            text: format!("⚠ {err}"),
                        });
                    } else {
                        self.progress_note = "就绪".into();
                    }
                }
            }
        }
        changed
    }

    fn format_skills_summary(&self) -> String {
        if self.skills.is_empty() {
            return "暂未扫描到已安装技能".into();
        }
        self.skills
            .iter()
            .map(|s| {
                let tools_str = if s.tools.is_empty() {
                    "无工具".to_owned()
                } else {
                    s.tools.join(", ")
                };
                format!("• {} (v{})\n  工具: {}", s.id, s.version, tools_str)
            })
            .collect::<Vec<_>>()
            .join("\n\n")
    }
}

impl PluginPanel for OctosSkillPanel {
    fn root(&self) -> WidgetRef {
        self.root.clone()
    }

    fn sync(&mut self, cx: &mut Cx, _context: &PanelContext<'_>) {
        let ev_changed = self.drain_events();
        let lang_rev = i18n::language_revision();
        if !self.dirty && !ev_changed && self.last_lang_rev == lang_rev {
            return;
        }
        self.dirty = false;
        self.last_lang_rev = lang_rev;

        let light = frame::light_mode();
        let online_f = if self.online { 1.0 } else { 0.0 };
        let busy_f = if self.busy { 1.0 } else { 0.0 };

        let badge_txt = if self.online {
            format!("● {}", self.conn_note)
        } else {
            format!("○ Octos 未就绪 · {}", self.conn_note)
        };
        let mut badge = self.root.widget(cx, ids!(conn_badge));
        script_apply_eval!(cx, badge, {draw_text +: {light: #(light), online: #(online_f)}});
        self.root.label(cx, ids!(conn_badge)).set_text(cx, &badge_txt);

        self.root
            .label(cx, ids!(session_label))
            .set_text(cx, &format!("会话 ID: {}  ·  实机控制与仿真回传闭环", self.session_id));

        let mut t_stat = self.root.widget(cx, ids!(turn_status));
        script_apply_eval!(cx, t_stat, {draw_text +: {light: #(light), busy: #(busy_f)}});
        self.root
            .label(cx, ids!(turn_status))
            .set_text(cx, &self.progress_note);

        self.root
            .widget(cx, ids!(thinking_strip))
            .set_visible(cx, self.busy);
        if self.busy {
            let think_txt = if self.progress_note == "就绪" || self.progress_note.is_empty() {
                "正在思考...".to_owned()
            } else {
                format!("正在思考...  ({})", self.progress_note)
            };
            self.root
                .label(cx, ids!(thinking_label))
                .set_text(cx, &think_txt);
        }

        self.root
            .label(cx, ids!(skills_body))
            .set_text(cx, &self.format_skills_summary());
        self.root
            .label(cx, ids!(skills_dir_label))
            .set_text(cx, &format!("目录: {}", self.skills_dir));

        if let Some(mut pane) = self.root.borrow_mut::<OctosSkillPane>() {
            let rows_changed = pane.rows != self.rows;
            if rows_changed {
                pane.rows = self.rows.clone();
                if !pane.rows.is_empty() {
                    let last = pane.rows.len().saturating_sub(1);
                    let list = pane.view.portal_list(cx, ids!(octos_chat_list));
                    list.set_first_id(last);
                    list.keep_index_visible(cx, last);
                }
            }
            pane.view.redraw(cx);
        }
    }

    fn handle_actions(
        &mut self,
        cx: &mut Cx,
        actions: &Actions,
        _backend: &mut dyn dorobot_studio_core::api::Backend,
    ) -> bool {
        let mut changed = self.drain_events();
        let Some(action_item) = actions.find_widget_action(self.root.widget_uid()) else {
            if changed {
                self.dirty = true;
            }
            return changed;
        };
        match action_item.cast::<OctosChatAction>() {
            OctosChatAction::None => {}
            OctosChatAction::Send(text) => {
                self.send_user_prompt(text);
                changed = true;
            }
            OctosChatAction::EmergencyStop => {
                self.send_user_prompt("急停".into());
                changed = true;
            }
            OctosChatAction::NewSession => {
                self.rows.clear();
                self.rows.push(OctosChatRow::Assistant {
                    segment_id: format!("reset-{}", now_millis()),
                    speaker: "Octos · Nano Skill Agent".into(),
                    text: "已开启全新的 Octos 技能对话会话（Profile: nano）。请发送任务指令或点击左侧快捷按钮。".into(),
                });
                self.busy = false;
                self.progress_note = "就绪".into();
                let _ = self.cmd_tx.send(WorkerCmd::NewSession);
                self.dirty = true;
                changed = true;
            }
            OctosChatAction::Reconnect => {
                self.conn_note = "正在重新连接 127.0.0.1:50080…".into();
                let _ = self.cmd_tx.send(WorkerCmd::Reconnect);
                self.dirty = true;
                changed = true;
            }
            OctosChatAction::RefreshSkills => {
                let (dir, sk) = load_installed_skills();
                self.skills_dir = dir;
                self.skills = sk;
                self.dirty = true;
                changed = true;
            }
        }
        if changed {
            self.root.redraw(cx);
        }
        changed
    }
}
