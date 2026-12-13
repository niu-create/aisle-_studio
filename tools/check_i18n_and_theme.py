"""Verify dual-theme (Dark/Light) and bilingual (EN/zh-CN) UI across window sizes."""

import argparse
import json
import os
import time
from pathlib import Path

from PIL import Image
from studio_native import NativeStudio

PAGES = ("robot", "scene", "task", "run", "evidence")
SIZES = ((800, 640), (1024, 768), (1280, 800), (1440, 900))
EXPECTED_TABS = {
    "en": {
        "robot": "Robot",
        "scene": "Scene",
        "task": "Task",
        "run": "Run",
        "evidence": "Evidence",
    },
    "zh": {
        "robot": "机器人",
        "scene": "场景",
        "task": "任务",
        "run": "运行",
        "evidence": "证据",
    },
}


def tab(page):
    return "tabs.plugin_tab_aisle_" + page


def wait_page(app, page):
    return app.wait(lambda s: s["state"]["page"] == "aisle_" + page, f"page {page}")


def header_luma(image_path):
    with Image.open(image_path) as im:
        rgb = im.convert("RGB")
        # Sample top-left chrome header strip beside the brand label.
        samples = [
            rgb.getpixel((x, y))
            for x in range(180, 260, 10)
            for y in (12, 24, 36)
        ]
    return sum(0.2126 * r + 0.7152 * g + 0.0722 * b for r, g, b in samples) / len(samples)


def measure_buttons(buttons, page, width):
    checked, issues = {}, {}
    prefixes = (f"aisle_{page}.", "tabs.")
    globals_ = {"lang_toggle", "theme_toggle", "back"}
    for path, control in buttons.items():
        if not (path.startswith(prefixes) or path in globals_):
            continue
        bounds, ink = control["rect"], control.get("label_rect")
        if not control["visible"] or not ink or min(ink[2:]) <= 0:
            continue
        x, y, w, h = bounds
        left, top, vw, vh = control["visible_rect"]
        if min(w, h, vw, vh) <= 0:
            continue
        if not top <= y + h / 2 <= top + vh:
            continue
        u, v, tw, th = ink
        edges = [
            u - x,
            v - y,
            x + w - u - tw,
            y + h - v - th,
            u - max(0, left),
            min(width, left + vw) - u - tw,
        ]
        checked[path] = control["text"]
        if min(edges) < -1.5:
            issues[path] = dict(
                text=control["text"],
                bounds=bounds,
                glyphs=ink,
                visible=control["visible_rect"],
                overrun=round(-min(edges), 2),
            )
    return checked, issues


def set_mode(app, dark, lang):
    target_lang_btn = "中文" if lang == "en" else "EN"
    if app.control("lang_toggle")["text"] != target_lang_btn:
        app.click("lang_toggle")
        app.wait(
            lambda s: s["controls"]["lang_toggle"]["text"] == target_lang_btn,
            f"switch language -> {lang}",
        )
    expected_theme_btn = (
        ("Light" if dark else "Dark")
        if lang == "en"
        else ("浅色" if dark else "深色")
    )
    if app.control("theme_toggle")["text"] != expected_theme_btn:
        app.click("theme_toggle")
        app.wait(
            lambda s: s["controls"]["theme_toggle"]["text"] == expected_theme_btn,
            f"switch theme -> {'dark' if dark else 'light'}",
        )
    # Wait for top tabs to reflect target locale cleanly.
    app.wait(
        lambda s: s["controls"][tab("robot")]["text"] == EXPECTED_TABS[lang]["robot"],
        f"tabs localized to {lang}",
    )
    time.sleep(0.25)


def resize(app, width, height):
    app.act(
        "window",
        "k=resize",
        "w=0",
        f"width={width}",
        f"height={height}",
        "wait=1",
    )
    time.sleep(0.2)


def assert_zero_log_errors(log_path):
    text = log_path.read_text(encoding="utf-8", errors="replace")
    bad = [
        line
        for line in text.splitlines()
        if any(k in line for k in ("Shader error", "no matching", "panicked", "ERROR"))
    ]
    assert not bad, f"Unexpected errors in {log_path}:\n" + "\n".join(bad[:10])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("studio", "remote", "session"):
        parser.add_argument("--" + name, required=True, type=Path)
    parser.add_argument(
        "--backend", choices=("offscreen", "headless"), default="offscreen"
    )
    args = parser.parse_args()
    os.environ["DOROBOT_UX_BUTTON_LAYOUT"] = "1"
    folder = args.session.resolve()
    folder.mkdir(parents=True, exist_ok=False)
    app = NativeStudio(args, folder)
    report = dict(modes={}, sizes={}, round_trip={}, restart_persistence={})

    with app.launch():
        wait_page(app, "robot")
        # 1. Verify fresh defaults: Dark Pro-Studio + English.
        assert app.control("lang_toggle")["text"] == "中文"
        assert app.control("theme_toggle")["text"] == "Light"
        assert app.control(tab("robot"))["text"] == "Robot"

        # Capture baseline user-authored task instruction (must stay untouched in zh-CN).
        app.click(tab("task"))
        wait_page(app, "task")
        baseline_instruction = app.control("aisle_task.instruction")["text"]
        assert baseline_instruction.strip(), "Expected default English task instruction"

        # 2. Sweep all 4 theme × locale modes at 1280×800 across all 5 tabs + sibling Scene views + Edit Mode.
        resize(app, 1280, 800)
        modes = [
            ("dark-en", True, "en"),
            ("dark-zh", True, "zh"),
            ("light-en", False, "en"),
            ("light-zh", False, "zh"),
        ]
        pane = "aisle_scene.composer."
        cube_added = False
        for mode_name, dark, lang in modes:
            set_mode(app, dark, lang)
            lumas = {}
            overruns = {}
            untranslated_all = set()
            captures = {}

            # Verify all 5 top tabs localized cleanly.
            for p in PAGES:
                got = app.control(tab(p))["text"]
                assert got == EXPECTED_TABS[lang][p], (mode_name, p, got)

            # Visit Robot, Task (Controller & Scene binding), Run, Evidence, and Scene (Layout, Edit Mode, Photos & assets, Physics).
            visits = [
                ("robot", None, f"{mode_name}-robot.png"),
                ("task", "aisle_task.task_controller", f"{mode_name}-task.png"),
                ("task", "aisle_task.select_scene", None),
                ("run", "aisle_run.local_run", f"{mode_name}-run.png"),
                ("evidence", "aisle_evidence.trial_mode", f"{mode_name}-evidence.png"),
                ("scene", "aisle_scene.composer_mode", f"{mode_name}-scene-layout.png"),
                ("scene", "aisle_scene.asset_mode", f"{mode_name}-scene-photos.png"),
                ("scene", "aisle_scene.conditions_mode", None),
                ("scene", "aisle_scene.composer_mode", None),
            ]
            for page, sub_btn, png in visits:
                app.click(tab(page))
                wait_page(app, page)
                if sub_btn:
                    app.click(sub_btn)
                time.sleep(0.25)
                shot = folder / (png or f"_tmp-{mode_name}-{page}-{sub_btn}.png")
                app.act("grab", "w=0", "out=" + str(shot))
                state = wait_page(app, page)
                luma = header_luma(shot)
                view_key = f"{page}:{sub_btn or 'default'}"
                lumas[view_key] = round(luma, 1)
                if dark:
                    assert 12.0 <= luma <= 60.0, (mode_name, view_key, luma)
                else:
                    assert luma >= 225.0, (mode_name, view_key, luma)
                _, issues = measure_buttons(state["buttons"], page, 1280)
                if issues:
                    overruns[view_key] = issues
                if lang == "zh":
                    untranslated_all.update(state.get("untranslated", []))
                if page == "task" and sub_btn == "aisle_task.task_controller":
                    assert (
                        state["controls"]["aisle_task.instruction"]["text"]
                        == baseline_instruction
                    ), "User-authored task instruction must not be translated"
                if png:
                    captures[view_key] = png
                else:
                    shot.unlink(missing_ok=True)

            # Verify Scene -> Layout Edit Mode in each mode (add Cube once, enter Edit Mode, check & capture, exit).
            if not cube_added:
                app.modeling_menu("add", 5)
                cube_added = True
            else:
                app.click(pane + "mesh_edit")
            app.wait(
                lambda s: s["controls"][pane + "mesh_model_tab"]["visible"],
                f"enter edit mode ({mode_name})",
            )
            time.sleep(0.25)
            edit_png = folder / f"{mode_name}-scene-edit.png"
            app.act("grab", "w=0", "out=" + str(edit_png))
            state = wait_page(app, "scene")
            lumas["scene:edit_mode"] = round(header_luma(edit_png), 1)
            _, issues = measure_buttons(state["buttons"], "scene", 1280)
            if issues:
                overruns["scene:edit_mode"] = issues
            if lang == "zh":
                untranslated_all.update(state.get("untranslated", []))
                assert state["controls"][pane + "properties_title"]["text"] in (
                    "工具设置",
                    "网格数据属性",
                    "材质属性",
                ), state["controls"][pane + "properties_title"]["text"]
            captures["scene:edit_mode"] = edit_png.name
            # Exit Edit Mode cleanly (Done / Apply mesh).
            app.click(pane + "mesh_apply")
            app.wait(
                lambda s: not s["controls"][pane + "mesh_model_tab"]["visible"],
                f"exit edit mode ({mode_name})",
            )
            time.sleep(0.2)

            luma_delta = max(lumas.values()) - min(lumas.values())
            assert luma_delta <= 30.6, (
                f"{mode_name}: chrome luminance delta {luma_delta:.1f} exceeds 12% limit",
                lumas,
            )
            assert not overruns, f"{mode_name}: button overruns at 1280×800: {overruns}"
            if lang == "zh":
                assert not untranslated_all, (
                    f"{mode_name}: untranslated UI strings: {sorted(untranslated_all)}"
                )
            report["modes"][mode_name] = dict(
                lumas=lumas,
                luma_delta=round(luma_delta, 2),
                untranslated=sorted(untranslated_all),
                captures=captures,
            )

        # 3. Sweep all 4 window sizes (800×640 .. 1440×900) in all 4 modes across Robot, Scene, Task, Run, Evidence.
        for width, height in SIZES:
            resize(app, width, height)
            size_key = f"{width}x{height}"
            report["sizes"][size_key] = {}
            for mode_name, dark, lang in modes:
                set_mode(app, dark, lang)
                checked_count = 0
                mode_issues = {}
                for page in PAGES:
                    app.click(tab(page))
                    wait_page(app, page)
                    time.sleep(0.15)
                    tmp = folder / f"_size-{size_key}-{mode_name}-{page}.png"
                    app.act("grab", "w=0", "out=" + str(tmp))
                    state = wait_page(app, page)
                    tmp.unlink(missing_ok=True)
                    checked, issues = measure_buttons(state["buttons"], page, width)
                    checked_count += len(checked)
                    if issues:
                        mode_issues[page] = issues
                assert not mode_issues, (
                    f"{mode_name} @ {size_key}: button overruns: {mode_issues}"
                )
                report["sizes"][size_key][mode_name] = dict(
                    checked=checked_count, overruns=0
                )

        # 4. Live EN -> ZH -> EN round-trip preserves active Scene object state.
        resize(app, 1280, 800)
        set_mode(app, True, "en")
        app.click(tab("scene"))
        wait_page(app, "scene")
        app.click("aisle_scene.composer_mode")
        time.sleep(0.2)
        header_before = app.control(pane + "header")["text"]
        set_mode(app, True, "zh")
        header_zh = app.control(pane + "header")["text"]
        assert header_zh != header_before, (header_before, header_zh)
        set_mode(app, True, "en")
        header_after = app.control(pane + "header")["text"]
        assert header_after == header_before, (header_before, header_after)
        report["round_trip"] = dict(
            before=header_before, zh=header_zh, after=header_after
        )

        # Leave app in Light + zh-CN to verify restart persistence.
        set_mode(app, False, "zh")
        time.sleep(0.2)

    assert_zero_log_errors(folder / "app.log")

    # 5. Relaunch against same state dir and confirm Light + zh-CN persisted cleanly.
    relaunch_app = NativeStudio(args, folder)
    with relaunch_app.launch():
        relaunch_app.wait(
            lambda s: s["controls"]["lang_toggle"]["text"] == "EN",
            "persisted Chinese language on restart",
        )
        assert relaunch_app.control("theme_toggle")["text"] == "深色"
        assert relaunch_app.control(tab("robot"))["text"] == "机器人"
        persisted_png = folder / "restart-light-zh.png"
        relaunch_app.act("grab", "w=0", "out=" + str(persisted_png))
        persisted_luma = header_luma(persisted_png)
        assert persisted_luma >= 225.0, persisted_luma
        report["restart_persistence"] = dict(
            lang_toggle="EN",
            theme_toggle="深色",
            robot_tab="机器人",
            header_luma=round(persisted_luma, 1),
            image=persisted_png.name,
        )

    assert_zero_log_errors(folder / "app.log")
    (folder / "i18n_theme_report.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    print(
        json.dumps(
            {
                "status": "PASS",
                "modes": {
                    k: {
                        "luma_delta": v["luma_delta"],
                        "untranslated": len(v["untranslated"]),
                    }
                    for k, v in report["modes"].items()
                },
                "sizes": report["sizes"],
                "round_trip": report["round_trip"],
                "restart_persistence": report["restart_persistence"],
            },
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
