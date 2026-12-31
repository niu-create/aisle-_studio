#!/usr/bin/env python3
"""Robot-local LAN Gateway & Web OctOS Console (`0.0.0.0:50088` -> `127.0.0.1:50080`).

1) Transparently bridges LAN clients (`aisle-studio.exe` OctOS UI & any browser) to the robot's local
   `octos serve --solo --host 127.0.0.1 --port 50080` over loopback (`Host: 127.0.0.1:50080`), preserving
   HTTP `/api/auth/solo` and RFC 6455 WebSocket `/api/ui-protocol/ws` streaming.
2) Serves a built-in Web OctOS Console at `GET /` (and `/app/`) with one-click prompt chips right above
   the dialogue input box, plus an instant out-of-band `POST /api/estop` endpoint (`/tmp/dora_stop`).
"""
import os
import select
import socket
import threading
import time
from pathlib import Path

LISTEN_HOST = os.environ.get("NANO_GATEWAY_HOST", "0.0.0.0")
LISTEN_PORT = int(os.environ.get("NANO_GATEWAY_PORT", "50088"))
UPSTREAM_HOST = "127.0.0.1"
UPSTREAM_PORT = int(os.environ.get("NANO_OCTOS_PORT", "50080"))

WEB_HTML = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width,initial-scale=1"/>
<title>Adora Nano · 板载 OctOS 控制台</title>
<style>
  :root { color-scheme: dark; }
  * { box-sizing: border-box; font-family: -apple-system, "Microsoft YaHei", sans-serif; }
  body { margin: 0; background: #16181d; color: #eef0f4; height: 100vh; display: flex; flex-direction: column; }
  header { height: 52px; padding: 0 18px; background: #202227; border-bottom: 1px solid #2b2e36; display: flex; align-items: center; gap: 10px; }
  .dot { width: 9px; height: 9px; border-radius: 50%; background: #ff9f0a; display: inline-block; }
  .dot.ok { background: #30d158; }
  .title { font-weight: 700; font-size: 14px; flex: 1; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
  button { cursor: pointer; border-radius: 7px; border: 1px solid #343842; background: #282c34; color: #eef0f4; padding: 7px 13px; font-size: 12.5px; transition: .15s; }
  button:hover { border-color: #0a84ff; background: #1f2d3d; }
  button.primary { background: #0a84ff; border-color: #0a84ff; color: #fff; font-weight: 600; }
  button.primary:hover { background: #0070e0; }
  button.estop { background: #d92d20; border-color: #f04438; color: #fff; font-weight: 700; }
  button.estop:hover { background: #b42318; }
  #chat { flex: 1; overflow-y: auto; padding: 16px 20px; display: flex; flex-direction: column; gap: 10px; }
  .msg { max-width: 82%; padding: 10px 14px; border-radius: 10px; line-height: 1.55; font-size: 13.5px; white-space: pre-wrap; }
  .msg.user { align-self: flex-end; background: #0a84ff; color: #fff; }
  .msg.bot { align-self: flex-start; background: #22242a; border: 1px solid #30343d; }
  .msg.tool { align-self: flex-start; background: #1b1d22; border: 1px solid #30343d; font-size: 12px; color: #9da4b2; padding: 7px 12px; }
  .spk { font-size: 11px; font-weight: 700; color: #64b5ff; margin-bottom: 4px; }
  .chips { padding: 8px 18px 4px; background: #1c1e24; border-top: 1px solid #2b2e36; display: flex; flex-wrap: wrap; gap: 8px; align-items: center; }
  .chip-hint { font-size: 11.5px; color: #8e96a4; margin-right: 2px; }
  .chip { border-radius: 16px; padding: 5px 13px; font-size: 12.5px; background: #262a33; border: 1px solid #383e4c; color: #d5dce6; }
  .chip.hot { border-color: #0a84ff; background: #182b42; color: #7cc4ff; font-weight: 600; }
  .chip:hover { border-color: #64b5ff; color: #fff; background: #1e3654; }
  .composer { padding: 8px 18px 14px; background: #1c1e24; display: flex; gap: 8px; }
  #inp { flex: 1; height: 40px; border-radius: 7px; border: 1px solid #343842; background: #14161a; color: #fff; padding: 0 13px; font-size: 13.5px; outline: none; }
  #inp:focus { border-color: #0a84ff; }
</style>
</head>
<body>
<header>
  <span id="dot" class="dot"></span>
  <div id="stat" class="title">Adora Nano · 板载 OctOS 实机引擎（连接中…）</div>
  <button onclick="newSession()">新会话</button>
  <button onclick="connectWs()">重连</button>
  <button class="estop" onclick="triggerEstop()">■ 全局急停</button>
</header>
<div id="chat"></div>
<div class="chips">
  <span class="chip-hint">一键指令：</span>
  <button class="chip hot" onclick="quickSend('把纸杯放到抽屉里')">✦ 把纸杯放到抽屉里</button>
  <button class="chip" onclick="quickSend('检查机器人与相机状态')">✦ 检查机器人与相机状态</button>
  <button class="chip" onclick="quickSend('只执行桌面抓物块放入纸杯')">✦ 分步：桌面抓物块入杯</button>
  <button class="chip" onclick="quickSend('只执行导航拉开抽屉放纸杯')">✦ 分步：拉开抽屉放纸杯</button>
</div>
<div class="composer">
  <input id="inp" placeholder="点击上方提示一键启动，或输入指令（如：把纸杯放到抽屉里）…" onkeydown="if(event.key==='Enter')sendInput()"/>
  <button class="primary" onclick="sendInput()">发送</button>
</div>
<script>
let ws = null, sid = "web-nano-" + Date.now(), seq = 1, segEls = {}, toolEls = {};
const chat = document.getElementById("chat"), dot = document.getElementById("dot"), stat = document.getElementById("stat");
function addMsg(cls, text, spk) {
  const d = document.createElement("div"); d.className = "msg " + cls;
  if (spk) { const s = document.createElement("div"); s.className = "spk"; s.textContent = spk; d.appendChild(s); }
  const b = document.createElement("div"); b.textContent = text; d.appendChild(b);
  chat.appendChild(d); chat.scrollTop = chat.scrollHeight; return b;
}
function uuid() {
  return "xxxxxxxx-xxxx-4xxx-yxxx-xxxxxxxxxxxx".replace(/[xy]/g, c => {
    const r = Math.random() * 16 | 0, v = c === "x" ? r : (r & 0x3 | 0x8); return v.toString(16);
  });
}
async function connectWs() {
  try {
    if (ws) { try { ws.close(); } catch(e){} ws = null; }
    stat.textContent = "正在连接机器人板载 OctOS…"; dot.className = "dot";
    const r = await fetch("/api/auth/solo", {method:"POST", headers:{"Content-Type":"application/json"}, body:"{}"});
    const j = await r.json();
    if (!j.token) throw new Error(JSON.stringify(j));
    const proto = location.protocol === "https:" ? "wss:" : "ws:";
    ws = new WebSocket(proto + "//" + location.host + "/api/ui-protocol/ws?token=" + encodeURIComponent(j.token));
    ws.onopen = () => {
      dot.className = "dot ok";
      stat.textContent = "已连接机器人板载 OctOS (" + location.host + " · Profile: nano)";
      ws.send(JSON.stringify({jsonrpc:"2.0", id:"open", method:"session/open", params:{session_id:sid, profile_id:"nano"}}));
    };
    ws.onclose = () => { dot.className = "dot"; stat.textContent = "连接已断开，点击「重连」恢复"; };
    ws.onmessage = (ev) => {
      const m = JSON.parse(ev.data);
      if (m.error) { addMsg("bot", "⚠ " + (m.error.message || "RPC Error"), "OctOS 系统提示"); return; }
      if (m.method !== "projection/envelope") return;
      const p = (m.params || {}).payload || {}, d = p.data || {}, t = p.type;
      if (t === "tool_start") {
        toolEls[d.tool_call_id] = addMsg("tool", "⚙ 调用板载技能工具: " + d.name + " " + (d.arguments_preview || ""));
      } else if (t === "tool_end") {
        const el = toolEls[d.tool_call_id];
        if (el) el.textContent = (d.status === "complete" ? "✓ " : "⚠ ") + el.textContent.replace(/^⚙ /, "") + " (" + ((d.duration_ms||0)/1000).toFixed(1) + "s)";
      } else if (t === "assistant_delta") {
        const id = d.assistant_segment_id || "s";
        if (!segEls[id]) segEls[id] = addMsg("bot", "", "OctOS · 板载 Nano 引擎");
        segEls[id].textContent += (d.text || ""); chat.scrollTop = chat.scrollHeight;
      } else if (t === "assistant_persisted") {
        const id = d.assistant_segment_id || "s";
        if (!segEls[id]) segEls[id] = addMsg("bot", "", "OctOS · 板载 Nano 引擎");
        segEls[id].textContent = (d.text || ""); chat.scrollTop = chat.scrollHeight;
      }
    };
  } catch (e) {
    dot.className = "dot"; stat.textContent = "连接板载 OctOS 失败: " + e.message;
  }
}
function quickSend(txt) {
  addMsg("user", txt);
  if (!ws || ws.readyState !== 1) { addMsg("bot", "正在重连板载 OctOS，请稍候再点一次…", "系统提示"); connectWs(); return; }
  seq++; segEls = {};
  ws.send(JSON.stringify({jsonrpc:"2.0", id:"send-"+seq, method:"turn/start", params:{session_id:sid, turn_id:uuid(), input:[{kind:"text", text:txt}]}}));
}
function sendInput() {
  const inp = document.getElementById("inp"), t = inp.value.trim();
  if (!t) return; inp.value = ""; quickSend(t);
}
function newSession() {
  sid = "web-nano-" + Date.now(); chat.innerHTML = "";
  addMsg("bot", "已开启新会话。点击下方「✦ 把纸杯放到抽屉里」即可直接启动机器人夹取流程。", "OctOS · 板载 Nano 引擎");
  if (ws && ws.readyState === 1) ws.send(JSON.stringify({jsonrpc:"2.0", id:"open-"+Date.now(), method:"session/open", params:{session_id:sid, profile_id:"nano"}}));
}
async function triggerEstop() {
  await fetch("/api/estop", {method:"POST"});
  addMsg("bot", "■ 已直接向机器人板端写入 /tmp/dora_stop 全局急停锁！", "硬件急停保护");
}
addMsg("bot", "欢迎使用部署在机器人本体的 OctOS 控制台！点击下方「✦ 把纸杯放到抽屉里」提示词即可一键发送对话并启动实机夹取。", "OctOS · 板载 Nano 引擎");
connectWs();
</script>
</body>
</html>
""".encode("utf-8")


def _send_http_bytes(conn: socket.socket, status: str, ctype: str, body: bytes):
    hdr = (
        f"HTTP/1.1 {status}\r\n"
        f"Content-Type: {ctype}\r\n"
        f"Content-Length: {len(body)}\r\n"
        "Cache-Control: no-store\r\n"
        "Connection: close\r\n\r\n"
    ).encode("utf-8")
    conn.sendall(hdr + body)


def _rewrite_loopback_headers(head_bytes: bytes) -> bytes:
    """Rewrite Host header to `127.0.0.1:50080` and strip proxy headers so local `--solo` auth succeeds."""
    lines = head_bytes.decode("latin-1").split("\r\n")
    out = [lines[0]]
    saw_host = False
    for ln in lines[1:]:
        if not ln:
            continue
        low = ln.lower()
        if low.startswith(("x-forwarded-", "x-real-ip:", "forwarded:")):
            continue
        if low.startswith("host:"):
            out.append(f"Host: {UPSTREAM_HOST}:{UPSTREAM_PORT}")
            saw_host = True
        elif low.startswith("origin:"):
            out.append(f"Origin: http://{UPSTREAM_HOST}:{UPSTREAM_PORT}")
        else:
            out.append(ln)
    if not saw_host:
        out.append(f"Host: {UPSTREAM_HOST}:{UPSTREAM_PORT}")
    return ("\r\n".join(out) + "\r\n\r\n").encode("latin-1")


def _pipe_bidirectional(a: socket.socket, b: socket.socket):
    socks = [a, b]
    try:
        while True:
            r, _, _ = select.select(socks, [], [], 300.0)
            if not r:
                break
            for s in r:
                data = s.recv(16384)
                if not data:
                    return
                peer = b if s is a else a
                peer.sendall(data)
    except Exception:
        pass


def _handle_client(client: socket.socket):
    upstream = None
    try:
        client.settimeout(10.0)
        buf = b""
        while b"\r\n\r\n" not in buf:
            chunk = client.recv(4096)
            if not chunk:
                return
            buf += chunk
            if len(buf) > 32768:
                return
        idx = buf.index(b"\r\n\r\n")
        head = buf[:idx]
        rest = buf[idx + 4 :]
        req_line = head.split(b"\r\n", 1)[0].decode("latin-1", errors="replace")
        parts = req_line.split(" ")
        method = parts[0].upper() if parts else "GET"
        path = parts[1] if len(parts) > 1 else "/"

        if method == "GET" and path.split("?", 1)[0] in ("/", "/index.html", "/app", "/app/"):
            _send_http_bytes(client, "200 OK", "text/html; charset=utf-8", WEB_HTML)
            return
        if method == "GET" and path.split("?", 1)[0] == "/api/gateway-health":
            _send_http_bytes(client, "200 OK", "application/json", b'{"ok":true,"onboard_octos":true}')
            return
        if method == "POST" and path.split("?", 1)[0] == "/api/estop":
            Path("/tmp/dora_stop").write_text(f"gateway_estop {time.time()}\n", encoding="utf-8")
            _send_http_bytes(client, "200 OK", "application/json", b'{"ok":true,"stop_latched":"/tmp/dora_stop"}')
            return

        upstream = socket.create_connection((UPSTREAM_HOST, UPSTREAM_PORT), timeout=4.0)
        upstream.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        client.settimeout(None)
        upstream.settimeout(None)

        rewritten = _rewrite_loopback_headers(head)
        upstream.sendall(rewritten + rest)
        _pipe_bidirectional(client, upstream)
    except Exception as exc:
        try:
            _send_http_bytes(client, "502 Bad Gateway", "application/json", f'{{"error":"{exc}"}}'.encode("utf-8"))
        except Exception:
            pass
    finally:
        for s in (upstream, client):
            if s is not None:
                try:
                    s.close()
                except Exception:
                    pass


def main():
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((LISTEN_HOST, LISTEN_PORT))
    srv.listen(64)
    print(
        f"[onboard_octos_gateway] listening on 0.0.0.0:{LISTEN_PORT} -> {UPSTREAM_HOST}:{UPSTREAM_PORT}",
        flush=True,
    )
    while True:
        conn, _ = srv.accept()
        threading.Thread(target=_handle_client, args=(conn,), daemon=True).start()


if __name__ == "__main__":
    main()
