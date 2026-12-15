"""Regression tests for the two-arm Nano Skill. All geometry is synthetic."""
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import dual_skill
import studio_skill_chat

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE/'mobile_room'))
from dual_transfer import layout, simulate
from room_transfer import NAMES_SCENE


def room(stack=True, white=(.52,.3), black=(.42,-.22)):
    doc = dict(assets=[], scene=dict(instances=[]))
    shapes = [
        (*white, 0, .06, .06, .06),
        (*black, .05, .03, .02, .03),
        (*black, 0, .12, .1, .05),
        (1.86, 0, 0, .08, 2.8, 2),
        (0, 1.36, 0, 3.64, .08, 2),
        (0, -1.36, 0, 3.64, .08, 2),
        (-1.86, .95, 0, .08, .9, 2),
        (-1.86, -.95, 0, .08, .9, 2),
        (-.1, -.6, 0, .13, .10, .085),
    ]
    for i, name in enumerate(NAMES_SCENE + (['放置台'] if stack else [])):
        x,y,z,w,d,h = shapes[i]
        ref = dict(id=str(i), revision=1)
        doc['scene']['instances'].append(dict(asset=ref,name=name,position_m=[x,y,z],yaw_deg=0))
        collider = dict(center_m=[0,0,h/2],size_m=[w,d,h])
        physics = dict(friction=dict(value=.75 if i<2 else .7),mass_kg=dict(value=.25))
        doc['assets'].append(dict(**ref,geometry=dict(colliders=[collider]),physics=physics))
    return layout(doc)


class DualTests(unittest.TestCase):
    def test_verified_order_and_rejected_evidence(self):
        for stack in (True,False):
            with self.subTest(stack=stack):
                boxes,start,goals = room(stack)
                result,rows = simulate(HERE.parents[1]/'data/adora_nano',boxes,start,goals)
                plan = dual_skill.verified_plan(result,rows,boxes,goals)
                self.assertEqual([(s['phase'],s['arm']) for s in plan['stages']
                                  if s['phase'] in ('close','open')],
                                 [('close','left'),('close','right'),('open','left'),('open','right')])
                self.assertTrue(all(len(s['command_rad'])==12 for s in plan['stages']))
                self.assertGreater(result['dual_hold_s'],.5)
                with self.assertRaises(ValueError):
                    dual_skill.verified_plan(result,rows[:-100],boxes,goals)
                hold = next(r for r in rows if r['target']==1 and r['phase']=='hold')
                hold['finger_contacts'][0] = 0
                with self.assertRaisesRegex(ValueError,'two-finger'):
                    dual_skill.verified_plan(result,rows,boxes,goals)

    def test_collision_rejected(self):
        boxes,start,goals = room(True,(.38,.39),(.45,-.35))
        result,rows = simulate(HERE.parents[1]/'data/adora_nano',boxes,start,goals)
        self.assertFalse(result['task_success'])
        self.assertTrue(result['unexpected_contacts'])
        with self.assertRaises(ValueError):
            dual_skill.verified_plan(result,rows,boxes,goals)

    def test_dual_chat_does_not_invoke_right_only_tool(self):
        with patch('studio_skill_chat.simulate') as run:
            answer = studio_skill_chat.respond({'text':'运行双臂搬运'},None,None)
            self.assertIn('没有找到本机技能库',answer['text'])
            run.assert_not_called()

    def test_no_hardware_or_missing_targets(self):
        for req in (dict(frame='room_center',white_xy_m=[.5,.3]),
                    dict(frame='room_center',white_xy_m=[.5,.3],black_xy_m=[.4,-.2],hardware=True)):
            with self.assertRaises(ValueError):
                dual_skill.run(req)


if __name__=='__main__':
    unittest.main()
