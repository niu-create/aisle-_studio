"""Standalone two-arm Studio simulation Skill. Never sends commands to devices."""
import hashlib
from itertools import groupby
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent.parent
TOOL = 'nano_dual_transfer'


def require(ok, message):
    if not ok:
        raise ValueError(message)


def verified_plan(result, rows, boxes, goals):
    from dual_transfer import ARMS, WHITE, BLACK, FLOOR_Z
    stack = len(boxes) == 9
    require(result['task_success'] is True and not result['unexpected_contacts']
            and result['placement'] == ('stack' if stack else 'side_by_side')
            and result['dual_hold_s'] >= .5, 'Unverified dual-arm transfer')
    pickup = 'dock stop descend close lift hold'.split()
    drop = 'raise_clear carry lower open retreat settle'.split()
    expected = [(0, 'entry')] + [(k, phase) for part in (pickup, drop)
                                 for k in range(2) for phase in part]
    order = [(r['target'], r['phase']) for r in rows]
    require([key for key, _ in groupby(order)] == expected, 'Wrong dual-arm phase order')
    stages = []
    for _, group in groupby(rows, key=lambda r: r['segment']):
        part = list(group)
        last = part[-1]
        require(all((r['target'], r['phase']) == (last['target'], last['phase']) for r in part),
                'Mixed transfer segment')
        stages.append(dict(arm=last['arm'], object=['white','black'][last['target']],
                           phase=last['phase'], end_s=last['t'], base_xy_m=last['base_xy_m'],
                           command_rad=last['action'], q_rad=last['q']))
    holding = set()
    settled = [0, 0]
    shared = 0
    for i, r in enumerate(rows):
        k, phase = order[i]
        require(r['arm'] == ARMS[k] and abs(r['t']-(.002+.02*i)) < 1e-5
                and len(r['q']) == len(r['action']) == 12
                and all(map(math.isfinite, r['q'] + r['action'] + r['base_xy_m']
                            + r['objects'][0] + r['objects'][1])), 'Invalid dual-arm samples')
        if phase == 'hold':
            holding.add(k)
        if phase == 'lower':
            holding.discard(k)
        for j in holding:
            require(r['finger_contacts'][j] == 2 and not r['supported'][j]
                    and r['objects'][j][2] > boxes[j].center[2] + .025, 'Missing two-finger hold')
        shared += len(holding) == 2
        if phase == 'settle':
            settled[k] += 1
        for j in range(2):
            if settled[j] > 0 and (j != k or phase == 'settle'):
                obj = r['objects'][j]
                z = FLOOR_Z + boxes[j].size[2]/2
                if stack:
                    z += boxes[8].size[2] + (boxes[0].size[2] if j else 0)
                require(r['placed'][j] and not r['finger_contacts'][j]
                        and math.dist(obj[:2], goals[j]) < .02 and abs(obj[2]-z) < .003,
                        'Missing placement support')
                if stack and j:
                    require(math.dist(obj[:2], r['objects'][0][:2]) < .01, 'Stack offset')
    require(shared >= 25 and min(settled) >= 25, 'Incomplete hold or settle')
    for k, name in enumerate([WHITE, BLACK]):
        stat = result['placements'][k]
        require(stat['arm'] == ARMS[k] and stat['name'] == name and stat['passed'] is True
                and not stat['lost_steps'] and stat['stable_steps'] >= 250 and stat['lift_m'] > .025
                and math.dist(stat['goal_xy_m'], goals[k]) < 1e-6
                and math.dist(rows[0]['objects'][k][:2], boxes[k].center[:2]) < .001
                and math.dist(rows[-1]['objects'][k][:2], stat['final_xy_m']) < .001,
                'Placement evidence mismatch')
    return dict(dual=True, white_xy_m=boxes[0].center[:2].tolist(), black_xy_m=boxes[1].center[:2].tolist(),
                placement=result['placement'], placements=result['placements'], stages=stages,
                dual_hold_s=result['dual_hold_s'], route_length_m=result['route_length_m'])


def extract_dual(trial, result, doc, mission, rows):
    from dual_transfer import ARMS, JOINTS, WHITE, BLACK, layout
    boxes, start, goals = layout(doc)
    require(result['source_sha256'] == mission['input_sha256'] ==
            hashlib.sha256((trial/'scene-task.json').read_bytes()).hexdigest(), 'Scene checksum mismatch')
    require(result['kind'] == 'nano-room-mobile-pick' and result['robot'] == 'Nano'
            and result['arm'] == doc['parameters']['arm'] == 'dual'
            and doc['parameters']['task_mode'] == 'dual_transfer'
            and result['simulation_only'] is True and result['execution_authorized'] is False
            and len(rows) == result['frames'] and mission['arms'] == ARMS
            and mission['joint_names'] == JOINTS and mission['yaw_deg'] == -90
            and mission['targets'] == doc['target_objects'] == [WHITE, BLACK]
            and mission['placement'] == doc['parameters']['placement'] == result['placement']
            and mission['surfaces'] == doc['target_surfaces'] == (['放置台', WHITE] if len(boxes)==9 else [])
            and mission['start_xy_m'] == start.tolist()
            and mission['goals_xy_m'] == [g.tolist() for g in goals], 'Invalid dual-arm mission')
    plan = verified_plan(result, rows, boxes, goals)
    plan['sha256'] = hashlib.sha256((trial/'observations.json').read_bytes()).hexdigest()
    return plan, ('dual_transfer', mission['input_sha256'])


def run(request, fresh=False):
    require(isinstance(request, dict) and set(request)=={'frame','white_xy_m','black_xy_m'}
            and request['frame']=='room_center', 'Use room_center, white_xy_m and black_xy_m')
    white, black = request['white_xy_m'], request['black_xy_m']
    for point in (white, black):
        require(isinstance(point,list) and len(point)==2
                and all(type(x) in (int,float) and math.isfinite(x) for x in point), 'Invalid XY')
    ref, = json.loads((ROOT/'references.json').read_bytes())
    mission = json.loads((ROOT/'mission.json').read_bytes())
    scene = (ROOT/'scene-task.json').read_bytes()
    require(hashlib.sha256(scene).hexdigest() == mission['input_sha256'] and ref['dual']
            and ref['placement'] == mission['placement'] and mission['arms']==['left','right']
            and len(mission['joint_names'])==12, 'Invalid dual-arm reference')
    reply = dict(simulation_only=True, execution_authorized=False, frame='room_center', arm='dual',
                 task_mode='dual_transfer', yaw_deg=-90, joint_order=mission['joint_names'])
    if not fresh and white == ref['white_xy_m'] and black == ref['black_xy_m']:
        return dict(reply, status='simulation_reference', plan=ref)
    if not (.24<=white[0]<=1.14 and .12<=white[1]<=.49 and .25<=black[0]<=1.12 and -.43<=black[1]<=-.16):
        return dict(reply, status='outside_test_region')
    if not fresh: sys.path.insert(0,str(ROOT/'runtime'))
    from dual_transfer import simulate, layout, WHITE, BLACK
    doc = json.loads(scene)
    for obj in doc['scene']['instances']:
        if obj['name']==WHITE:
            obj['position_m'][:2]=white
        if obj['name'] in (BLACK,'小箱子'):
            obj['position_m'][:2]=black
    boxes, start, goals = layout(doc)
    result, rows = simulate(ROOT/'model', boxes, start, goals)
    if not result['task_success']:
        return dict(reply, status='simulation_failed', checks=result)
    return dict(reply, status='simulation_passed', plan=verified_plan(result,rows,boxes,goals))


def main():
    global ROOT
    fresh = len(sys.argv)==3 and sys.argv[1]=='--octos' and Path(__file__).name!='skill.py'
    if fresh:
        ROOT=Path(sys.argv.pop()).resolve()
        here=Path(__file__).resolve().parent
        sys.path[:0]=[str(here),str(here/'mobile_room')]
    octos = sys.argv[1:]==['--octos']
    try:
        raw = sys.stdin.buffer.read() if octos else Path(sys.argv[1]).read_bytes()
        answer = run(json.loads(raw), fresh=fresh)
    except Exception as exc:
        answer = dict(status='invalid_request_or_runtime', execution_authorized=False, reason=str(exc))
    ok = answer['status'] in ('simulation_reference','simulation_passed')
    print(json.dumps(dict(success=ok, output=json.dumps(answer,allow_nan=False)) if octos else answer,
                     allow_nan=False))
    return 0 if ok else 2


if __name__=='__main__':
    sys.exit(main())
