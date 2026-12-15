"""Offline checks. No SSH connections or robot processes are opened."""
import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

import nano_bin_ssh as robot
import studio_skill_chat as chat


class BinTest(unittest.TestCase):
    def setUp(self):
        self.trial = robot.bin_plan(True)
        self.cfg = dict(verified_object_config_sha256="a"*64)
        self.probe = dict(healthy=True, serial=robot.RIGHT, checker=True,
                          config="a"*64, tools=["object_operate_loop"])
        self.confirm = Mock(return_value=True)
        self.sent = []
        self.failure = None

    def remote(self, client, cmd, data=None, **kw):
        if cmd == robot.PROBE:
            return json.dumps(self.probe)
        if cmd == robot.SIDE:
            return "MAPPING_OK"
        self.assertEqual(cmd, robot.RUN)
        self.sent.append(data)
        if self.failure:
            if self.failure == "timeout":
                raise TimeoutError()
            return self.failure
        return json.dumps(dict(success=True, detail=dict(
            state="DONE", placed=True, attempts=1, objects=[{"class":data["target_object"]}])))

    def perform(self):
        with patch.object(robot, "command", side_effect=self.remote):
            return robot.perform(None, self.cfg, self.trial, self.confirm)["status"]

    def test_fixed_order_no_pose_replay(self):
        self.assertEqual(self.perform(), "hardware_passed")
        self.assertEqual(self.sent, [dict(target_object=t, operation="full_place",
                                         max_attempts=1, dry_run="none")
                                     for t in ("white paper ball","black block")])
        self.confirm.assert_called_once()

    def test_invalid_or_stale(self):
        for key, value in [("tool","nano_dual_transfer"),("status","simulation_reference"),
                           ("status","simulation_passed"),("status","simulation_failed"),("request",None)]:
            self.assertFalse(robot.eligible(dict(self.trial, **{key:value})))
        for change in [dict(arm="dual"),dict(prepared_at=time.time()-301),
                       dict(destination="platform"),dict(command="exec"),dict(prepared_at=float("nan"))]:
            bad = dict(self.trial["request"], **change)
            self.assertFalse(robot.eligible(dict(self.trial, request=bad)))

    @patch("studio_skill_chat.launch")
    @patch("studio_skill_chat.simulate_bin")
    @patch("studio_skill_chat.request_controller")
    def test_agent_plans_without_simulation_or_connection(self, model, simulate, launch):
        with tempfile.TemporaryDirectory() as tmp, patch.dict("os.environ"):
            path = Path(tmp)
            (path/"agent_profile.json").write_text('{"runtime":"codex","connected":true}')
            model.return_value = (dict(intent="bin", arm="right", white=None, black=None), "")
            msg = dict(text="右臂先把白纸团放进盒子，再把黑块放进去")
            result = chat.respond(msg, path, None, live=True)
            self.assertIn("nano_right_bin", model.call_args.args[1])
            self.assertEqual(result["status"],"hardware_plan")
            self.trial = {k:result[k] for k in ("status","tool","request")}
            self.assertTrue(robot.eligible(self.trial))
            self.assertEqual(self.perform(), "hardware_passed")
            for text in ("不要执行", "运行双臂仿真", "能抓吗？", "使用左臂", "叠放"):
                self.assertNotIn("request",chat.respond(dict(text=text),path,None,live=True))
            model.return_value = (dict(intent="answer", answer="可在现场确认。"), "")
            self.assertNotIn("request",chat.respond(dict(text="如何使用"),path,None,live=True))
        simulate.assert_not_called()
        launch.assert_not_called()

    def test_same_skill_and_distinct_authority(self):
        from types import SimpleNamespace
        with tempfile.TemporaryDirectory() as tmp:
            package = Path(tmp)/chat.SKILL
            package.mkdir()
            (package/"manifest.json").write_text("{}")
            backend = Mock(return_value=({"task_success": True, "unexpected_contacts": [],
                                          "placements": [dict(passed=True, inside=True)]*2},[]))
            with patch.dict("sys.modules",room_transfer=SimpleNamespace(simulate_bin=backend)):
                sim = chat.select_bin(False,Path(tmp))
            live = chat.respond({"text":"准备右臂入盒任务"},None,None,live=True)
            self.assertEqual(sim["tool"],live["tool"])
            self.assertEqual(backend.call_args.args[1],robot.bin_steps(live))
            self.assertFalse(robot.eligible({k:sim[k] for k in ("status","tool","request")}))
            self.assertFalse(robot.eligible(robot.bin_plan(False)))

    def test_cancel(self):
        self.confirm.return_value=False
        self.assertEqual(self.perform(),"cancelled")
        self.assertFalse(self.sent)

    def test_preflight_closed(self):
        for key in self.probe:
            with patch.dict(self.probe, {key:[] if key=="tools" else False}):
                self.assertEqual(self.perform(),"blocked")
        self.cfg.clear()
        self.assertEqual(self.perform(),"blocked")
        self.assertFalse(self.confirm.called or self.sent)

    def test_bad_mapping_or_lost_bridge(self):
        with patch.object(robot,"command",side_effect=[json.dumps(self.probe),"MAPPING_AMBIGUOUS_REFUSE_MOTION"]):
            self.assertTrue(robot.check(None,self.cfg))
        def after_confirm():
            self.probe["healthy"] = False
            return True
        self.confirm.side_effect=after_confirm
        self.assertEqual(self.perform(),"blocked")
        self.assertFalse(self.sent)

    def test_no_retry_or_second_pick_on_uncertainty(self):
        for failure in ["timeout", "invalid", '{"success":true}', json.dumps(dict(
                success=True, detail=dict(state="DONE",placed=True,attempts=1,objects=[{"class":"black block"}])))]:
            self.failure = failure
            self.sent.clear()
            self.assertIn(self.perform(), ("hardware_failed","hardware_unknown"))
            self.assertEqual(len(self.sent),1)

    @patch("studio_skill_chat.launch")
    @patch("studio_skill_chat.simulate_bin")
    @patch("studio_skill_chat.request_controller")
    def test_conversation_never_opens_ssh(self, model, simulate, launch):
        with tempfile.TemporaryDirectory() as tmp, patch.dict("os.environ"):
            path = Path(tmp)
            (path/"agent_profile.json").write_text('{"runtime":"codex","connected":true}')
            model.return_value = (dict(intent="bin",arm="right",answer="通过 SSH 对接。",hint="检查标定。"),"")
            for text in ("运行右臂入盒仿真","你能不能帮我实机测试？","实机测试","--hardware"):
                response = chat.respond(dict(text=text),path,None,chat_only=True)
                self.assertIn("通过 SSH",response["text"])
            self.assertIsNone(chat.respond(dict(text="实机测试"),path,path).get("request"))
        simulate.assert_not_called()
        launch.assert_not_called()

    def test_no_shortcut_from_stack(self):
        self.assertNotEqual(chat.local("运行右臂叠放示例",None)["intent"],"bin")
        self.assertEqual(chat.local("运行右臂入盒仿真",None)["intent"],"bin")
