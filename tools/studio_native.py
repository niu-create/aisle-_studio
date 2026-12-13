"""Launch an isolated native Studio and drive its Makepad instrumentation."""

from contextlib import contextmanager
import json
import os
from pathlib import Path
import subprocess
import time

ROOT = Path(__file__).resolve().parents[1]


class NativeStudio:
    def __init__(self, args, folder):
        self.args = args
        self.folder = folder
        self.report = folder / "ui.json"
        self.proc = None

    @contextmanager
    def launch(self):
        if self.proc is not None and self.proc.poll() is None:
            raise RuntimeError(
                "The prior Studio instance is still running in this test session"
            )
        self.report.unlink(missing_ok=True)
        env = os.environ | dict(
            DOROBOT_UX_REPORT=str(self.report),
            DOROBOT_STUDIO_STATE_DIR=str(self.folder / "state"),
            DOROBOT_STUDIO_SOURCE_ROOT=str(ROOT),
        )
        if self.args.backend == "native":
            env.pop("MAKEPAD_HAL_BACKEND", None)
        else:
            env["MAKEPAD_HAL_BACKEND"] = self.args.backend
        with (self.folder / "app.log").open("a") as log:
            self.proc = subprocess.Popen(
                [self.args.studio.resolve(), "--remote"],
                cwd=ROOT,
                env=env,
                stdout=log,
                stderr=subprocess.STDOUT,
            )
            try:
                yield
            finally:
                self.proc.terminate()
                try:
                    self.proc.wait(15)
                except subprocess.TimeoutExpired:
                    self.proc.kill()
                    self.proc.wait()

    def wait(self, predicate, label="UI update", timeout=35):
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            if self.proc.poll() is not None:
                raise RuntimeError(f"Studio exited with {self.proc.returncode}")
            if self.report.exists():
                state = json.loads(self.report.read_bytes())
                if predicate(state):
                    return state
            time.sleep(0.1)
        raise RuntimeError(f"Timed out waiting for {label}. See {self.report}")

    def act(self, command, *fields):
        result = subprocess.run(
            [self.args.remote, "app", str(self.proc.pid), command, *fields],
            text=True,
            capture_output=True,
            check=True,
        )
        for line in result.stdout.splitlines():
            reply = json.loads(line)
            if "err" in reply:
                raise RuntimeError(reply)
        return result.stdout

    def control(self, key):
        def ready(snapshot):
            c = snapshot["controls"].get(key, {})
            return (
                c.get("visible") and c["rect"][2] > 0 and c.get("enabled") is not False
            )

        return self.wait(ready, key)["controls"][key]

    def scroll_to(self, key, viewport, *, whole=False):
        for _ in range(16):
            x, y, w, h = self.control(key)["rect"]
            fx, fy, fw, fh = self.control(viewport)["rect"]
            cy = y + h / 2
            top, bottom = (y, y + h) if whole else (cy, cy)
            margin = 0 if whole else 4
            if fy + margin <= top and bottom <= fy + fh - margin:
                return
            delta = max(-210, min(210, cy - (fy + fh / 2)))
            self.act(
                "mouse",
                "k=scroll",
                "w=0",
                f"x={fx + fw * 0.7}",
                f"y={fy + fh * 0.65}",
                "dx=0",
                f"dy={delta}",
                "wait=1",
            )
            time.sleep(0.16)
        raise RuntimeError(f"{key} is clipped by {viewport}")

    def modeling_menu(self, name, index):
        self.click("aisle_scene.composer."+name+"_menu")
        for code in ["Home"] + ["ArrowDown"] * index + ["ReturnKey"]:
            self.act("key","w=0","c="+code,"wait=1")

    def show_scene_library(self):
        """Make sure the Scene Library bar is showing and return its scene picker.

        The bar is open when the Scene page loads, and File > Scene library… toggles it,
        so the menu is only used when the bar is hidden.
        """
        key = "aisle_scene.composer.library"
        time.sleep(0.3)
        picker = self.wait(lambda s: key in s["controls"], key)["controls"][key]
        if not (picker.get("visible") and picker["rect"][2] > 0):
            self.modeling_menu("file", 1)
        return self.control(key)

    def select_scene_object(self, name):
        pane = "aisle_scene.composer."
        def type_filter():
            self.click(pane + "tree_filter")
            self.act("key", "w=0", "c=KeyA", "logo=1", "wait=1")
            self.act("text", "w=0", "t=" + name, "wait=1")
        type_filter()
        # Opening the expanded editor can finish changing the filter's position
        # between the first reported rectangle and the pointer event.
        def accepted(snapshot):
            return snapshot["controls"][pane + "tree_filter"]["text"] == name
        try:
            self.wait(accepted, "Outliner search text", timeout=3)
        except RuntimeError:
            if self.proc.poll() is not None:
                raise
            type_filter()
            self.wait(accepted, "Outliner search text")
        self.wait(lambda state: state["controls"][pane + "tree_count"]["text"] == "1", name)
        x, y, _, _ = self.control(pane + "outliner")["rect"]
        self.act("click", "w=0", f"x={x+72}", f"y={y+11}", "wait=1")
        self.wait(lambda state: state["controls"][pane + "selected_name"]["text"] == name, name)

    def select_robot(self, robot):
        idx = 1 if robot.lower() == "g1" else 0
        expected = "G1" if idx == 1 else "Nano"
        self.click("aisle_robot.robot_choice")
        for code in ["Home", *(["ArrowDown"] * idx), "ReturnKey"]:
            self.act("key", "w=0", "c=" + code, "wait=1")
        self.wait(
            lambda s: expected
            in (s["controls"].get("aisle_robot.robot_choice", {}).get("selected_label") or ""),
            f"selected robot {expected}",
        )

    def click(self, key, command="click", *fields):
        if key.startswith("tabs.plugin_tab_"):
            state = self.wait(lambda s: key in s["controls"])
            if state["state"].get("page") == key.removeprefix("tabs.plugin_tab_"):
                return
            tab = state["controls"][key]
            if state["state"].get("page") == "aisle_scene" and (not tab["visible"] or tab["rect"][2] <= 0):
                self.click("aisle_scene.composer.focus_editor")
        self.control(key)
        time.sleep(0.15)
        x, y, w, h = self.control(key)["rect"]
        return self.act(
            command, "w=0", f"x={x + w / 2}", f"y={y + h / 2}", *fields, "wait=1"
        )
