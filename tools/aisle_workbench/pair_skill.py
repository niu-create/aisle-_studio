"""Local Nano room transfer Skill. No hardware access."""
import json
import math
from pathlib import Path
import sys
from itertools import groupby

ROOT = Path(__file__).resolve().parent.parent
TOOL = 'nano_pair_transfer'
STACK_TOOL = 'nano_stack_transfer'


def stack_metrics(result):
    return {key: result[key] for key in ('support_chain', 'stack_offset_m', 'stack_stable_s')}


def stages(rows):
    result = []
    for (k, phase), group in groupby(rows, lambda r: (r['target'], r['phase'])):
        part = list(group)
        last = part[-1]
        result.append(dict(object=['white','black'][k], phase=phase, end_s=last['t'],
                           base_xy_m=last['base_xy_m'], command_rad=last['action'], q_rad=last['q']))
        if phase == 'carry':
            # Two straight segments meet at the clearance waypoint.
            corner = min(part,key=lambda r:math.dist(r['base_xy_m'],[[-.30,.39],[-.31,.11]][k]))
            result[-1]['via_xy_m'] = corner['base_xy_m']
    return result


def run(request, fresh=False):
    if not isinstance(request,dict) or set(request)!={'frame','white_xy_m','black_xy_m'} or request['frame']!='room_center':
        raise ValueError('Use room_center and both block centres, in metres')
    white,black = request['white_xy_m'],request['black_xy_m']
    for point in (white,black):
        if not isinstance(point,list) or len(point)!=2 or not all(type(n) in (int,float) and math.isfinite(n) for n in point):
            raise ValueError('Expected two finite coordinates')
    lib=json.loads((ROOT/'references.json').read_bytes())
    ref=min(lib,key=lambda x:math.dist(white,x['white_xy_m'])+math.dist(black,x['black_xy_m']))
    exact=white==ref['white_xy_m'] and black==ref['black_xy_m']
    if not exact and not (.24<=white[0]<=1.14 and .12<=white[1]<=.49 and .25<=black[0]<=1.12 and -.43<=black[1]<=-.16):
        return dict(status='outside_test_region',execution_authorized=False)
    mission=json.loads((ROOT/'mission.json').read_bytes())
    stack=mission.get('stack')
    if bool(stack) != ('stack' in ref) or (stack and ref['stack'] != stack):
        raise ValueError('Mission and reference differ')
    if fresh: exact=False
    if exact:
        answer=ref
    else:
        if not fresh: sys.path.insert(0,str(ROOT/'runtime'))
        from room_transfer import simulate,layout,WHITE,BLACK
        doc=json.loads((ROOT/'scene-task.json').read_bytes())
        for item in doc['scene']['instances']:
            if item['name']==WHITE:
                item['position_m'][:2]=white
            if item['name'] in (BLACK,'小箱子'):
                item['position_m'][:2]=black
        check,rows=simulate(ROOT/'model',*layout(doc))
        if not check['task_success']:
            return dict(status='simulation_failed',execution_authorized=False,checks=check)
        answer=dict(white_xy_m=white,black_xy_m=black,placements=check['placements'],
                    route_length_m=check['route_length_m'],stages=stages(rows))
        if stack:
            answer.update(stack=stack, **stack_metrics(check))
    return dict(status='simulation_reference' if exact else 'simulation_passed',
                execution_authorized=False,frame='room_center',arm='right',yaw_deg=0,
                task_mode='stack_transfer' if stack else 'pair_transfer',
                joint_order=mission['joint_names'],plan=answer)


def main():
    global ROOT
    fresh = len(sys.argv)==3 and sys.argv[1]=='--octos' and Path(__file__).name!='skill.py'
    if fresh:
        ROOT=Path(sys.argv.pop()).resolve()
        here=Path(__file__).resolve().parent
        sys.path[:0]=[str(here),str(here/'mobile_room')]
    octos=sys.argv[1:]==['--octos']
    try:
        raw=sys.stdin.buffer.read() if octos else Path(sys.argv[1]).read_bytes()
        answer=run(json.loads(raw), fresh=fresh)
    except Exception as exc:
        answer=dict(status='invalid_request_or_runtime',execution_authorized=False,reason=str(exc))
    ok=answer['status'] in ('simulation_reference','simulation_passed')
    print(json.dumps(dict(success=ok,output=json.dumps(answer,allow_nan=False)) if octos else answer,
                     allow_nan=False))
    return 0 if ok else 2


if __name__=='__main__':
    sys.exit(main())
