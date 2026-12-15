"""Operator-triggered Nano test. Only a fixed Octos tool may receive a motion request."""
import json
import math
from pathlib import Path
import re
import subprocess
import sys
import time

# Shared Skill contract. The agent can select this Skill, never change its
# controller, arm, task order or destination via model-supplied parameters.
BIN_TOOL = "nano_right_bin"
BIN_TASK = {"version": 1, "arm": "right", "targets": ["white_paper_ball", "black_block"],
            "destination": "basket", "operation": "full_place", "max_attempts": 1}
TARGETS = {"white_paper_ball": ("白纸团", "white paper ball"), "black_block": ("黑块", "black block")}


def bin_plan(live):
    return dict(status="hardware_plan" if live else "simulation_plan", tool=BIN_TOOL,
                request=dict(BIN_TASK, targets=list(BIN_TASK["targets"]), prepared_at=time.time()))


def bin_steps(plan):
    """Both backends consume these same two ordered calls to the grab-and-place tool."""
    request = plan["request"]
    if plan["tool"] != BIN_TOOL or request != dict(BIN_TASK, prepared_at=request.get("prepared_at")):
        raise ValueError("入盒任务与技能定义不一致。")
    return [(name, dict(operation=request["operation"], target_object=TARGETS[name][1],
                        max_attempts=request["max_attempts"], dry_run="none"))
            for name in request["targets"]]


RIGHT = "usb-1a86_USB_Single_Serial_5B8E112751-if00"
# Inspect files and the running bridge only. Even dry_run=detect on the object
# skill opens the gripper and moves to the camera pose. Never use it as a probe.
PROBE = r"""
set -e
cd "$HOME/.octos/skills/adora-nano-object-operate"
test -x ./main && test -f dataflows/object-task.yaml || exit 2
python3 -B - <<'PY'
import hashlib, json
from pathlib import Path
from urllib.request import ProxyHandler, build_opener
h = Path.home()
config = h / 'object_config.yaml'
port = Path('/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B8E112751-if00')
try:
    with build_opener(ProxyHandler({})).open('http://127.0.0.1:8768/healthz', timeout=2) as r:
        healthy = r.status == 200
except OSError:
    healthy = False
print(json.dumps(dict(healthy=healthy, serial=port.name if port.exists() else '',
    checker=(h/'check_side.py').is_file(),
    config=hashlib.sha256(config.read_bytes()).hexdigest() if config.is_file() else '',
    tools=[t['name'] for t in json.loads(Path('manifest.json').read_bytes())['tools']])))
PY
"""
# The site's read-only fingerprint check must support the installed single arm.
SIDE = 'cd "$HOME" && timeout 8s python3 -B check_side.py'
RUN = r"""
set -e
cd "$HOME/.octos/skills/adora-nano-object-operate"
exec 9>"$HOME/.octos/studio-right-bin.lock"
flock -n 9 || exit 5
exec ./main object_operate_loop
"""


def result(status, message, hint):
    return dict(status=status, text=message + "\n提示：" + hint)


def eligible(trial):
    if not isinstance(trial, dict) or set(trial) != {"status", "tool", "request"} or trial.get("status") != "hardware_plan" or trial.get("tool") != BIN_TOOL:
        return False
    req = trial.get("request")
    if not isinstance(req, dict):
        return False
    stamp = req.get("prepared_at")
    return (type(stamp) in (int, float) and math.isfinite(stamp) and 0 <= time.time()-stamp <= 300
            and req == dict(BIN_TASK, prepared_at=stamp))


def launch(trial, state):
    if not eligible(trial):
        return result("blocked", "实机计划已过期或任务不匹配。", "请在实机模式重新下达任务。")
    cfg = state / "nano-ssh.json"
    if not cfg.is_file():
        return result("blocked", "尚未配置 Nano 的 SSH 连接。", "请检查 Studio 的 nano-ssh.json。")
    try:
        interpreter = json.loads(cfg.read_bytes()).get("ssh_python", sys.executable)
        proc = subprocess.run([interpreter, "-I", "-B", str(Path(__file__).resolve()), str(cfg)],
                              input=json.dumps(trial).encode(), capture_output=True, timeout=750,
                              creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        return json.loads(proc.stdout)
    except (OSError, ValueError, subprocess.TimeoutExpired):
        return result("hardware_unknown", "无法确认测试结果。", "请现场核对右臂状态，勿重复提交。")


def command(client, cmd, data=None, timeout=12):
    stdin, stdout, stderr = client.exec_command(cmd, timeout=timeout)
    if data is not None:
        stdin.write(json.dumps(data))
        stdin.flush()
    stdin.channel.shutdown_write()
    channel = stdout.channel
    deadline = time.monotonic() + timeout
    out = bytearray()
    while True:
        if time.monotonic() >= deadline:
            channel.close()
            raise TimeoutError()
        if channel.recv_ready():
            out.extend(channel.recv(65536))
            del out[:-262144]
        elif channel.recv_stderr_ready():
            channel.recv_stderr(65536)
        elif channel.exit_status_ready():
            break
        else:
            time.sleep(.04)
    if channel.recv_exit_status() != 0:
        raise ValueError("remote command failed")
    return out.decode("utf-8", "replace").strip()


def check(client, cfg):
    report = json.loads(command(client, PROBE))
    issues = []
    if report.get("serial") != RIGHT:
        issues.append("未识别右臂 2751")
    if "object_operate_loop" not in report.get("tools", []):
        issues.append("缺少 Octos 抓放工具")
    if report.get("healthy") is not True:
        issues.append("控制服务未就绪")
    if report.get("checker") is not True:
        issues.append("缺少右臂侧别校验")
    digest = cfg.get("verified_object_config_sha256", "")
    if not re.fullmatch("[a-f0-9]{64}", digest) or digest != report.get("config"):
        issues.append("盒子落点或抓取标定未核验")
    if issues:
        return "、".join(issues)
    if command(client, SIDE).splitlines()[-1:] != ["MAPPING_OK"]:
        return "右臂指纹未通过"
    return None


def perform(client, cfg, trial, confirm):
    if not eligible(trial):
        return result("blocked", "实机计划已过期。", "请重新准备实机任务。")
    reason = check(client, cfg)
    if reason:
        return result("blocked", reason + "。未发动作指令。", "请先核对右臂、控制服务和盒子位置。")
    if not confirm():
        return result("cancelled", "已取消，未发动作指令。", "需要时重新准备实机任务。")
    for name, args in bin_steps(trial):
        label, target = TARGETS[name]
        try:
            if not eligible(trial):
                return result("blocked", label + "确认超时，未启动。", "请重新准备实机任务。")
            reason = check(client, cfg)
            if reason:
                return result("blocked", label + "未启动，" + reason + "。", "请现场检查。")
            raw = command(client, RUN, args, timeout=300)
            answer = json.loads(raw.splitlines()[-1])
            detail = answer.get("detail") or {}
            objects = detail.get("objects") or []
            if not (answer.get("success") is True and detail.get("state") == "DONE"
                    and detail.get("placed") is True and not detail.get("error")
                    and detail.get("attempts") == 1 and len(objects) == 1
                    and objects[0].get("class") == target):
                return result("hardware_failed", label + "入盒未获确认，已停止发送后续任务。", "请检查现场和板端运行记录。")
        except Exception:
            return result("hardware_unknown", label + "状态未知，未重试。", "板端可能仍在运动，请现场核对，必要时急停。")
    return result("hardware_passed", "板端反馈白纸团、黑块已依次入盒。", "请现场确认两件物品都在盒内。")


def connect(cfg_file, trial):
    if not eligible(trial):
        return result("blocked", "没有有效的实机计划。", "请重新下达任务。")
    import paramiko
    from tkinter import Tk, messagebox, simpledialog
    cfg = json.loads(cfg_file.read_bytes())
    host = cfg["host"]
    ui = Tk()
    ui.withdraw()
    ui.attributes("-topmost", True)
    try:
        with paramiko.SSHClient() as client:
            client.load_host_keys(str(cfg_file.parent / cfg["known_hosts"]))
            opts = dict(hostname=host, username=cfg["username"], timeout=6, auth_timeout=8, banner_timeout=6)
            try:
                client.connect(**opts)
            except paramiko.SSHException as exc:
                if not isinstance(exc, paramiko.AuthenticationException) and str(exc) != "No authentication methods available":
                    raise
                client.close()
                password = simpledialog.askstring("Nano SSH", f"{host} 的 SSH 密码（仅本次使用）",
                                                  show="*", parent=ui)
                if not password:
                    return result("cancelled", "已取消连接。", "未发动作指令。")
                client.connect(**opts, password=password, allow_agent=False, look_for_keys=False)
            def confirm():
                return messagebox.askyesno("确认实机测试", f"Nano · {host} · 右臂 2751\n"
                    "将实际运动，原地先抓白纸团，再抓黑块，放入同一标定盒子。\n"
                    "确认盒子与标定位置一致，目标在右臂范围内，无人占用设备，"
                    "运动区域已清空且可立即急停？", default="no", parent=ui)
            return perform(client, cfg, trial, confirm)
    finally:
        ui.destroy()


if __name__ == "__main__":
    try:
        reply = connect(Path(sys.argv[1]), json.load(sys.stdin))
    except ImportError:
        reply = result("blocked", "SSH 组件不可用。", "请检查 Paramiko 和 Tkinter。")
    except Exception:
        reply = result("blocked", "SSH 连接或板端预检失败。", "检查主机公钥、登录和 Octos 抓放工具。")
    print(json.dumps(reply))
