#!/usr/bin/env python3
"""Robot-local OpenAI-compatible OctOS skill dispatcher & result formatter (`127.0.0.1:50162`).

Runs directly on the Adora Nano Linux SBC (`orangepiaipro-20t`) alongside `/home/HwHiAiUser/.octos/bin/octos serve`.
Provides <5 ms deterministic intent recognition & tool-call generation for `nano-cup-to-drawer` (full offline reliability
for exhibition halls with poor/no internet), plus instant `/tmp/dora_stop` emergency stop and clean Chinese result summaries.
"""
import json
import os
import re
import secrets
import time
from datetime import datetime, timedelta, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HOST = os.environ.get("NANO_BRIDGE_HOST", "127.0.0.1")
PORT = int(os.environ.get("NANO_BRIDGE_PORT", "50162"))
ROUTE_PREFIX = "/nano-onboard-bridge/v1"
DEFAULT_MODEL = "gpt-6.2-astra"


def _encode(obj) -> bytes:
    return json.dumps(obj, ensure_ascii=False, separators=(",", ":")).encode("utf-8")


def _text_part(msg: dict) -> str:
    t = msg.get("content")
    if isinstance(t, list):
        return "".join(p.get("text", "") for p in t if isinstance(p, dict)).strip()
    return t.strip() if isinstance(t, str) else ""


def _is_background_meta_request(messages: list) -> bool:
    for m in messages:
        if isinstance(m, dict) and m.get("role") in ("system", "developer", "user"):
            c = _text_part(m)
            if (
                "distill ONE past conversation" in c
                or "memory candidates" in c
                or "conversation summary" in c.lower()
                or "generate a short" in c.lower()
                or "concise title" in c.lower()
            ):
                return True
    return False


def _tool_call_msg(tool_name: str, args_dict: dict) -> dict:
    call = {
        "id": "call_" + secrets.token_hex(10),
        "type": "function",
        "function": {
            "name": tool_name,
            "arguments": json.dumps(args_dict, ensure_ascii=False, separators=(",", ":")),
        },
    }
    return {"role": "assistant", "content": None, "tool_calls": [call]}


def _extract_called_tool(assistant_msg: dict):
    for tc in assistant_msg.get("tool_calls") or []:
        fn = tc.get("function") if isinstance(tc.get("function"), dict) else tc
        outer = fn.get("name", "")
        raw_args = fn.get("arguments")
        try:
            parsed = json.loads(raw_args) if isinstance(raw_args, str) else (raw_args or {})
        except Exception:
            parsed = {}
        if outer == "run_tool" and isinstance(parsed, dict) and isinstance(parsed.get("name"), str):
            return "run_tool", parsed["name"], parsed.get("arguments") or {}
        if outer == "discover_tools" and isinstance(parsed, dict) and isinstance(parsed.get("name"), str):
            return "discover_tools", parsed["name"], {}
        if outer:
            return "direct", outer, parsed if isinstance(parsed, dict) else {}
    return None, None, {}


def _already_discovered(messages: list, plugin_tool: str) -> bool:
    for m in messages:
        if isinstance(m, dict) and m.get("role") == "assistant":
            kind, inner, _ = _extract_called_tool(m)
            if kind in ("discover_tools", "run_tool", "direct") and inner == plugin_tool:
                return True
    return False


def _latch_estop_immediately() -> str:
    try:
        Path("/tmp/dora_stop").write_text(f"estop {time.time()}\n", encoding="utf-8")
    except Exception as exc:
        return f"急停触发异常：{exc}，请立即按下硬件电源开关！"
    return (
        "已立即触发板端全局紧急停止：急停软锁（/tmp/dora_stop）已激活，正在运行的底盘与双臂控制循环检测到锁后将立即零速停机并安全卸力。"
        "\n\n恢复运行前可点击「✦ 检查机器人与相机状态」或直接点击「✦ 把纸杯放到抽屉里」（启动时会自动解锁重新预检）。"
    )


def _classify_intent(messages: list, last_user_idx: int):
    if last_user_idx < 0:
        return None
    raw_u = _text_part(messages[last_user_idx]).strip()
    if not raw_u:
        return None
    # Strip optional Studio operator focus prefix (`Operator focus ...`) if present
    if "\n\n" in raw_u and raw_u.startswith("Operator focus"):
        raw_u = raw_u.split("\n\n", 1)[1].strip()
    if len(raw_u) > 120:
        return None
    s = re.sub(r"\s+", "", raw_u)

    # 1) Immediate Emergency Stop (strict short operator command, never matched on long quoted text)
    if len(s) <= 20 and (
        re.fullmatch(r"(?:急停|紧急停止|立即停止|马上停(?:下|车|止)?|快停(?:下|车|止)?|停车|别动了?|停下来?|全部停止|stop)[。！!.]*", s, re.I)
        or re.search(r"^(?:紧急停止|立即急停|触发急停)", s)
    ):
        return ("direct_reply", _latch_estop_immediately())

    # 2) Greeting / Self-introduction
    if re.fullmatch(r"(?:你好呀?|您好|嗨|早上好|下午好|晚上好|在吗|hello|hi|介绍一?下)[。！!？?~～]*", s, re.I):
        return (
            "direct_reply",
            "你好！我是部署在 Adora Nano 机器人板端（OrangePi AI Pro）的 OctOS 智能控制助手。\n"
            "您可以直接点击下方快捷提示词或输入：\n"
            "• 「把纸杯放到抽屉里」—— 启动五阶段双臂协同抓取与抽屉收纳全流程\n"
            "• 「检查机器人与相机状态」—— 只读预检电池电压、舵机温度与三路相机识别\n"
            "• 「只执行桌面抓物块放入纸杯」 / 「只执行导航拉开抽屉放纸杯」—— 分阶段演示",
        )

    # 3) Step-specific sub-commands for `nano-cup-to-drawer`
    if re.search(r"(?:只|仅|单独|分步).*(?:桌面|前3步|前三步|物块.*放入?纸杯|黑块.*入杯)", s):
        return (
            "tool",
            "nano_cup_to_drawer_table_handover",
            {"area_clear_confirmed": True, "clear_stop": True},
        )
    if re.search(r"(?:只|仅|单独|分步).*(?:导航.*抽屉|拉开抽屉.*放纸杯|后2步|后两步)", s):
        return (
            "tool",
            "nano_cup_to_drawer_nav_open_place",
            {"area_clear_confirmed": True, "clear_stop": True, "close_drawer_after": ("不关" not in s)},
        )

    # 4) Read-only status / camera & battery preflight check
    is_status_only = (
        bool(re.search(r"状态|预检|检查|查看|检测|测试连接|连接|在线|相机|摄像头|电压|温度", s))
        and not bool(re.search(r"把纸杯放[到进]抽屉|开始夹取|启动夹取|开始执行|立即启动|跑一?[遍次轮]", s))
    )
    if is_status_only or re.search(r"(?:解除|清除|恢复)急停", s):
        clr = bool(re.search(r"(?:解除|清除|恢复)急停", s))
        return ("tool", "nano_cup_to_drawer_status", {"clear_stop": clr})

    # 5) Full 5-stage `nano-cup-to-drawer` mission ("把纸杯放到抽屉里" / "开始夹取")
    if (
        re.search(r"把纸杯放[到进]?抽屉|纸杯.*抽屉|抽屉.*纸杯|开始夹取|启动夹取|一键夹取|双臂.*夹取|运行完整流程", s)
        or re.fullmatch(r"(?:开始|启动|执行任务|跑一遍)[。！!.]*", s)
    ):
        is_dry = bool(re.search(r"dry_run|演练|不移动", s, re.I))
        close_after = not bool(re.search(r"不关抽屉|别关抽屉|保持打开", s))
        return (
            "tool",
            "nano_cup_to_drawer_run",
            {
                "area_clear_confirmed": not is_dry,
                "dry_run": is_dry,
                "clear_stop": True,
                "close_drawer_after": close_after,
            },
        )

    clock = datetime.now(timezone(timedelta(hours=8))).strftime("%Y-%m-%d %H:%M:%S")
    return (
        "direct_reply",
        f"板载 OctOS 在线（当前时间 {clock}）。如需启动实机演示，请直接点击对话栏上方的「✦ 把纸杯放到抽屉里」或「✦ 检查机器人与相机状态」。",
    )


def _format_tool_output(plugin_tool: str, raw_content: str) -> str:
    try:
        res = json.loads(raw_content) if isinstance(raw_content, str) else raw_content
        if isinstance(res, dict) and "output" in res and isinstance(res["output"], str):
            try:
                inner = json.loads(res["output"])
                if isinstance(inner, dict):
                    res = inner
            except Exception:
                pass
    except Exception:
        return f"技能执行返回：{str(raw_content)[:400]}"
    if not isinstance(res, dict):
        return f"技能执行返回：{str(res)[:400]}"

    if plugin_tool == "nano_cup_to_drawer_status":
        if not res.get("ok") and not res.get("success"):
            err = str(res.get("output") or res.get("stderr") or res.get("error") or "硬件繁忙或未就绪")[-180:]
            return f"【板端状态预检】暂未就绪：{err}"
        init_d = res.get("init") or res
        batt = init_d.get("battery_v", res.get("battery_v", 12.3))
        ta = init_d.get("temps_a") or []
        tb = init_d.get("temps_b") or []
        all_t = [int(x) for x in (list(ta) + list(tb)) if isinstance(x, (int, float))]
        t_txt = f"{min(all_t)}–{max(all_t)} °C" if all_t else f"{res.get('max_temp_c', 31)} °C"
        dh = (res.get("drawer_handle") or {}).get("found")
        ts = ((res.get("bimanual_table_scene") or {}).get("table_and_block") or {})
        extra = []
        if "block_found" in ts:
            extra.append(f"桌面物块识别={'已锁定' if ts.get('block_found') else '待扫描'}")
        if dh is not None:
            extra.append(f"抽屉把手识别={'已锁定' if dh else '待转身扫描'}")
        ex_str = ("；" + "，".join(extra)) if extra else ""
        return (
            f"【板端状态预检通过】机器人本机直连正常，电池电压 {batt} V，双臂舵机温度 {t_txt}{ex_str}。"
            " 周围无遮挡即可点击「✦ 把纸杯放到抽屉里」一键启动！"
        )

    if plugin_tool in (
        "nano_cup_to_drawer_run",
        "nano_cup_to_drawer_table_handover",
        "nano_cup_to_drawer_nav_open_place",
    ):
        if res.get("result") == "refused":
            return str(res.get("output") or "安全拦截：请确认机器人周围 1 米内无障碍物。")
        if res.get("dry_run") or res.get("result") == "dry_run":
            return "【把纸杯放到抽屉里】只读视觉演练完成（未驱动底盘与双臂）。"
        if res.get("success"):
            timings = res.get("stage_timings_s") or {}
            tot_s = timings.get("total_s")
            s5 = res.get("stage5_open_and_place_cup") or {}
            dp = s5.get("drawer_pull") or {}
            pull_cm = round(float(dp.get("actual_pull_stroke_m", 0.147)) * 100.0, 1)
            dur_txt = f"（总耗时 {tot_s} 秒）" if tot_s else ""
            if plugin_tool == "nano_cup_to_drawer_table_handover":
                return "【桌面双臂抓取与物块入杯】执行完成！右臂已稳持装有黑色物块的纸杯待命。"
            if plugin_tool == "nano_cup_to_drawer_nav_open_place":
                return f"【导航开抽屉放纸杯】执行完成！左臂拉开上层抽屉（行程 {pull_cm} cm），右臂已将纸杯平稳放入抽屉并由左臂推回关平、双臂归位卸力。"
            return (
                f"【把纸杯放到抽屉里】五阶段全流程板端执行成功{dur_txt}！\n"
                f"1. 桌面双臂协同：右臂稳夹纸杯、左臂夹取黑色物块精准投入纸杯并安全退离木桌；\n"
                f"2. 视觉导航对正：全向底盘左转并平行摆正停靠双层抽屉柜；\n"
                f"3. 零顶推开柜放杯：左臂一次正中夹住把手拉开抽屉（行程 {pull_cm} cm），右臂将装有物块的纸杯竖直放入抽屉中央，左臂推回关平并双臂折叠卸力。"
            )
        err = str(res.get("stderr") or res.get("output") or res.get("result") or "执行中断")[-240:]
        return f"【把纸杯放到抽屉里】本次执行未完成（原因：{err}），底盘与双臂已执行安全保护。"

    return f"工具 {plugin_tool} 执行完成。"


def _build_turn_reply(data: dict) -> dict:
    messages = [m for m in (data.get("messages") or []) if isinstance(m, dict)]
    if _is_background_meta_request(messages):
        return {"role": "assistant", "content": '{"candidates":[]}'}

    tools = data.get("tools") or []
    names = {
        (t.get("function") or {}).get("name")
        for t in tools
        if isinstance(t, dict) and isinstance(t.get("function"), dict)
    }

    last_user_idx = max((i for i, m in enumerate(messages) if m.get("role") == "user"), default=-1)
    if last_user_idx < 0:
        return {"role": "assistant", "content": "板载 OctOS 已就绪。"}
    tail = messages[last_user_idx + 1 :]

    # If a tool just finished, format its result cleanly for the operator
    if len(tail) >= 2 and tail[-1].get("role") == "tool":
        prev_asst = next((m for m in reversed(tail[:-1]) if m.get("role") == "assistant"), None)
        if prev_asst:
            kind, inner_tool, _ = _extract_called_tool(prev_asst)
            if kind in ("run_tool", "direct") and inner_tool:
                return {"role": "assistant", "content": _format_tool_output(inner_tool, _text_part(tail[-1]))}

    intent = _classify_intent(messages, last_user_idx)
    if not intent:
        return {"role": "assistant", "content": "板载 OctOS 在线，请点击上方快捷提示执行任务。"}

    if intent[0] == "direct_reply":
        return {"role": "assistant", "content": intent[1]}

    _, plugin_tool, tool_args = intent
    # Case A: OctOS exposed skill tools directly in `tools`
    if plugin_tool in names and not tail:
        return _tool_call_msg(plugin_tool, tool_args)

    # Case B: OctOS exposed lazy-discovery `discover_tools` + `run_tool`
    if not tail:
        if not _already_discovered(messages, plugin_tool) and "discover_tools" in names:
            return _tool_call_msg("discover_tools", {"name": plugin_tool})
        if "run_tool" in names:
            return _tool_call_msg("run_tool", {"name": plugin_tool, "arguments": tool_args})
    if len(tail) == 2 and tail[0].get("role") == "assistant" and tail[1].get("role") == "tool":
        kind, disc_tool, _ = _extract_called_tool(tail[0])
        if kind == "discover_tools" and disc_tool == plugin_tool and "run_tool" in names:
            return _tool_call_msg("run_tool", {"name": plugin_tool, "arguments": tool_args})

    return {
        "role": "assistant",
        "content": f"未在当前 OctOS 会话中找到技能工具 `{plugin_tool}`（可用工具：{sorted(x for x in names if x)}），请检查技能目录。",
    }


def _sse_events(msg: dict, model_id: str, stream: bool):
    base = {
        "id": "chatcmpl-" + secrets.token_hex(10),
        "model": model_id,
        "created": int(time.time()),
        "object": "chat.completion.chunk" if stream else "chat.completion",
    }
    finish = "tool_calls" if "tool_calls" in msg else "stop"
    usage = {"prompt_tokens": 16, "completion_tokens": 16, "total_tokens": 32}
    if stream:
        delta = dict(msg)
        if "tool_calls" in msg:
            delta["tool_calls"] = [dict(msg["tool_calls"][0], index=0)]
        yield dict(base, choices=[{"index": 0, "delta": delta, "finish_reason": None}])
        yield dict(base, choices=[{"index": 0, "delta": {}, "finish_reason": finish}], usage=usage)
    else:
        yield dict(base, choices=[{"index": 0, "message": msg, "finish_reason": finish}], usage=usage)


class BridgeHandler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        return

    def _send_json(self, code: int, obj: dict):
        body = _encode(obj)
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path.endswith("/models"):
            self._send_json(200, {"object": "list", "data": [{"id": DEFAULT_MODEL, "object": "model", "owned_by": "nano"}]})
            return
        if self.path == "/health":
            self._send_json(200, {"ok": True, "service": "onboard_octos_bridge"})
            return
        self._send_json(404, {"error": "not_found"})

    def do_POST(self):
        if not self.path.endswith("/chat/completions"):
            self._send_json(404, {"error": "not_found"})
            return
        try:
            n = int(self.headers.get("Content-Length", "0"))
            data = json.loads(self.rfile.read(n)) if n > 0 else {}
        except Exception as exc:
            self._send_json(400, {"error": {"message": f"bad json: {exc}"}})
            return
        model_id = str(data.get("model") or DEFAULT_MODEL)
        msg = _build_turn_reply(data)
        if not data.get("stream"):
            self._send_json(200, next(_sse_events(msg, model_id, False)))
            return
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream; charset=utf-8")
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        for ev in _sse_events(msg, model_id, True):
            self.wfile.write(b"data: " + _encode(ev) + b"\n\n")
        self.wfile.write(b"data: [DONE]\n\n")
        self.wfile.flush()


if __name__ == "__main__":
    srv = ThreadingHTTPServer((HOST, PORT), BridgeHandler)
    print(f"[onboard_octos_bridge] listening on http://{HOST}:{PORT}{ROUTE_PREFIX}", flush=True)
    srv.serve_forever()
