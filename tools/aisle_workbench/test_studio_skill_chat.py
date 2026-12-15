"""Local tests for the bounded Studio GPT to Octos simulation adapter."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import studio_skill_chat as chat


class StudioSkillChatTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.package = Path(tmp.name)
        self.req = dict(frame="room_center", white_xy_m=[.5, .3], black_xy_m=[.42, -.22])
        (self.package / "example-request.json").write_text(json.dumps(self.req))
        (self.package / "manifest.json").write_text(json.dumps(
            dict(name=chat.SKILL, tools=[dict(name=chat.TOOL)])))

    def test_no_substitution_for_missing_or_real_task(self):
        for kind in ("unsupported", "missing", "help", "hardware"):
            self.assertIsNone(chat.request_for(dict(intent=kind), self.package))

    def test_explicit_example(self):
        args = dict(intent="example", white=None, black=None)
        self.assertEqual(chat.request_for(args, self.package), self.req)
        with self.assertRaises(ValueError):
            chat.request_for(dict(args, white=[1, 2]), self.package)

    def test_invalid_coordinates(self):
        for xy in (None, [1], [1, 2, 3], [float("nan"), 0], [True, 0], ["0", 1]):
            with self.assertRaises(ValueError):
                chat.request_for(dict(intent="stack", white=xy, black=[.4, -.2]), self.package)

    def test_explicit_points(self):
        self.assertEqual(chat.request_for(dict(intent="stack", white=[.5, .3], black=[.42, -.22]),
                                          self.package), self.req)

    @patch("studio_skill_chat.subprocess.run")
    def test_no_hardware_authority(self, run):
        run.return_value.stdout = json.dumps(dict(success=True, output=json.dumps(
            dict(execution_authorized=True, status="simulation_passed")))).encode()
        with self.assertRaisesRegex(ValueError, "仿真"):
            chat.simulate(self.package, self.req)

    @patch("studio_skill_chat.subprocess.run")
    def test_wrong_package(self, run):
        (self.package / "manifest.json").write_text('{"name":"other"}')
        with self.assertRaises(ValueError):
            chat.simulate(self.package, self.req)
        run.assert_not_called()

    def test_greeting_and_both_examples_are_local(self):
        with patch("studio_skill_chat.request_controller") as model:
            self.assertEqual(chat.respond({"text":"你好！"}, None, None)["text"].splitlines(),
                             ["你好！我在。", "提示：试试「运行双臂仿真」。"])
            for name, arm in [("运行双臂叠放示例", "dual"), ("运行右臂叠放示例", "right")]:
                self.assertEqual(chat.local(name, None)["arm"], arm)
            model.assert_not_called()

    def test_only_explicit_commands_start_simulation(self):
        for name in ["怎么运行双臂仿真？", "不要运行双臂仿真", "运行双臂仿真吗？", "真机运行双臂"]:
            self.assertIsNone(chat.local(name, None))
        obj = chat.local("双臂仿真，白块（0.55，0.32），黑块（0.45，-0.25）", None)
        self.assertEqual((obj["arm"], obj["white"], obj["black"]), ("dual",[.55,.32],[.45,-.25]))

    @patch("studio_skill_chat.simulate")
    @patch("studio_skill_chat.request_controller")
    def test_model_can_answer_question_without_running(self, model, run):
        (self.package/"agent_profile.json").write_text('{"runtime":"codex","connected":true}')
        model.return_value = (dict(intent="answer", answer="左臂先抓白块。", hint="试试双臂仿真。"),"model")
        result = chat.respond({"text":"哪只手先抓？"}, self.package, self.package)
        self.assertEqual(result["text"], "左臂先抓白块。\n提示：试试双臂仿真。")
        run.assert_not_called()

    @patch("studio_skill_chat.simulate")
    def test_dual_will_not_fall_back_to_single(self, run):
        response = chat.respond({"text":"运行双臂仿真"},self.package,self.package)
        self.assertIn(chat.DUAL_SKILL,response["text"])
        run.assert_not_called()

    @patch("studio_skill_chat.subprocess.run")
    def test_dual_must_return_a_supported_stack(self, run):
        (self.package/"manifest.json").write_text(json.dumps(
            dict(name=chat.DUAL_SKILL, tools=[dict(name=chat.DUAL_TOOL)])))
        run.return_value.returncode = 0
        plan = dict(self.req, placements=[dict(passed=True,stable_steps=500,lost_steps=0,final_xy_m=[0,0])]*2,
                    stages=[dict(arm=a, phase=p) for p in ("close","open") for a in ("left","right")],
                    dual_hold_s=1,placement="stack")
        result = dict(status="simulation_passed", simulation_only=True, execution_authorized=False, arm="dual",
                      task_mode="dual_transfer", frame="room_center",plan=plan)
        for key,invalid in [(None,None),("dual_hold_s",0),("placement","side_by_side"),("stages",[])]:
            if key:
                result["plan"]=dict(plan,**{key:invalid})
            run.return_value.stdout=json.dumps(dict(success=True,output=json.dumps(result))).encode()
            if key:
                with self.assertRaises(ValueError):
                    chat.simulate(self.package,self.req,dual=True)
            else:
                self.assertEqual(chat.simulate(self.package,self.req,dual=True)["tool"],chat.DUAL_TOOL)
