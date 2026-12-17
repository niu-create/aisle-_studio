"""Export a verified two-target Studio run and its explicit reference split."""
from pathlib import Path
import hashlib
import json
import re
import shutil
import tempfile
import zipfile
import math
import os
from pair_skill import stages, stack_metrics, TOOL, STACK_TOOL

HERE = Path(__file__).resolve().parent
ID = 'nano-pair-transfer'


def check(condition, message):
    if not condition:
        raise ValueError(message)


def load(p):
    check(p.is_file() and p.stat().st_size < 32*1024*1024, 'Invalid input '+p.name)
    return json.loads(p.read_bytes())


def save(p, value):
    p.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False), encoding='utf8')


def stack_spec(doc, mission):
    """Derive both release heights from the pinned colliders in room coordinates."""
    chain = ['放置台', '白色方块', '黑块']
    check(doc['target_objects'] == mission['targets'] == chain[1:]
          and doc['target_surfaces'] == mission['surfaces'] == chain[:2]
          and doc['parameters']['task_mode'] == 'stack_transfer', 'Stack order or support mismatch')
    check(mission['max_stack_offset_m'] == doc['parameters']['max_stack_offset_m'] == .01,
          'Stack tolerance mismatch')
    assets = {(a['id'], a['revision']): a for a in doc['assets']}
    shapes = []
    for name in chain:
        obj, = [i for i in doc['scene']['instances'] if i['name'] == name]
        asset = obj['asset']
        box, = assets[asset['id'], asset['revision']]['geometry']['colliders']
        size = box['size_m']
        check(not obj['yaw_deg'] and len(size) == 3 and all(x > 0 for x in size)
              and math.dist(box['center_m'], [0, 0, size[2]/2]) < 1e-6, 'Unsupported collider')
        shapes.append((obj['position_m'], size))
    (pos, platform), (white, ws), (black, bs) = shapes
    check(math.dist(platform, [.13, .1, .085]) < 1e-6 and math.dist(ws, [.06]*3) < 1e-6
          and math.dist(bs, [.03, .02, .03]) < 1e-6 and abs(pos[2]) < 1e-6
          and abs(white[2]) < 1e-6 and abs(black[2]-.05) < 1e-6, 'Unexpected stack geometry')
    top = pos[2] + platform[2]
    return dict(support_chain=chain, platform_xy_m=pos[:2], platform_size_m=platform,
                goal_bottom_m=[top, top+ws[2]], goal_center_z_m=[top+ws[2]/2, top+ws[2]+bs[2]/2],
                max_stack_offset_m=.01, minimum_stable_s=.5)


def verify_stack(rows, result, mission, spec):
    from nano_grasp_scene import FLOOR_Z
    check(result['support_chain'] == spec['support_chain'] and mission['step_s'] == .002,
          'Wrong support chain or time step')
    white, black = result['placements']
    offset = math.dist(white['final_xy_m'], black['final_xy_m'])
    stable = black['stable_steps'] * mission['step_s']
    check(offset < spec['max_stack_offset_m'] and abs(result['stack_offset_m']-offset) < 1e-6
          and abs(result['stack_stable_s']-stable) < 1e-6 and stable >= spec['minimum_stable_s'],
          'Stack offset or settling time mismatch')
    for k, stat in enumerate((white, black)):
        check(abs(stat['bottom_m']-spec['goal_bottom_m'][k]) < .003, 'Wrong release height')
        samples = [r for r in rows if r['target']==k]
        n = max(25, stat['stable_steps']//10)
        check(len(samples) >= n, 'Missing settling data')
        for row in samples[-n:]:
            check(row['phase']=='settle' and row['finger_contacts']==0 and row['supported'] is True
                  and row['white_on_platform'] is True and row['black_on_white'] is bool(k),
                  'Stack lacks free support after release')
            for idx in range(k+1):
                obj = row['objects'][idx]
                check(abs(obj[2]-FLOOR_Z-spec['goal_center_z_m'][idx]) < .003
                      and math.dist(obj[:2], spec['platform_xy_m']) < .02, 'Stack pose mismatch')
            if k:
                check(math.dist(row['objects'][0][:2], row['objects'][1][:2]) < spec['max_stack_offset_m'],
                      'Stack drifted after release')
        check(math.dist(rows[-1]['objects'][k][:2], stat['final_xy_m']) < .001,
              'Final placement does not match observations')
    check(all(r['white_on_platform'] is True for r in rows if r['target']==1),
          'White block lost support during second transfer')


def extract(t):
    result = load(t/'result.json')
    doc = load(t/'scene-task.json')
    mission = load(t/'mission.json')
    rows = load(t/'observations.json')
    mode=result['task_mode']
    if mode=='dual_transfer':
        import sys
        sys.path.insert(0,str(HERE/'mobile_room'))
        try:
            from dual_skill import extract_dual
            return extract_dual(t,result,doc,mission,rows)
        finally:
            sys.path.pop(0)
    check(mode in ('pair_transfer','stack_transfer') and result['task_success'] is True
          and result['kind']=='nano-room-mobile-pick' and result['robot']=='Nano'
          and result['arm']=='right' and not result['unexpected_contacts'], 'Failed transfer')
    check(result['source_sha256']==mission['input_sha256']==hashlib.sha256((t/'scene-task.json').read_bytes()).hexdigest(),
          'Scene checksum mismatch')
    check(len(rows)==result['frames'] and len(result['placements'])==2, 'Incomplete trace')
    summary = stages(rows)
    current = dict(route_length_m=result['route_length_m'], placements=result['placements'], stages=summary,
                   sha256=hashlib.sha256((t/'observations.json').read_bytes()).hexdigest())
    seq = ['dock','stop','descend','close','lift','hold','carry','lower','open','retreat','settle']
    stack=mode=='stack_transfer'
    starts=[['entry'],['transit']]
    goals=[[-.10,-.6],[0,-.6]]
    if stack:
        spec=stack_spec(doc,mission)
        current.update(stack=spec, **stack_metrics(result))
        goals=[spec['platform_xy_m']]*2
        starts[1].append('reset')
        seq.insert(seq.index('carry'),'raise_clear')
    else:
        check('surfaces' not in mission and not any(i['name']=='放置台' for i in doc['scene']['instances']),
              'Stacked trials cannot be exported as side-by-side transfers')
    expected=[(key,phase) for k,key in enumerate(('white','black')) for phase in starts[k]+seq]
    check([(s['object'],s['phase']) for s in summary]==expected, 'Unexpected phase order')
    check(len(mission['goals_xy_m'])==2 and all(math.dist(a,b)<1e-6
          for a,b in zip(mission['goals_xy_m'],goals)), 'Mission goals mismatch')
    for k,(key,name) in enumerate([('white','白色方块'),('black','黑块')]):
        goal=goals[k]
        segment=[r for r in rows if r['target']==k]
        point,=[x['position_m'][:2] for x in doc['scene']['instances'] if x['name']==name]
        current[key+'_xy_m']=point
        check(math.dist(segment[0]['objects'][k][:2],point)<.001,'Pickup inconsistent')
        stat=result['placements'][k]
        check(stat['passed'] is True and stat['lost_steps']==0 and stat['lift_m']>.025
              and stat['stable_steps']>=250 and math.dist(stat['goal_xy_m'],goal)<1e-6
              and math.dist(stat['final_xy_m'],goal)<.02,'Unverified placement')
        check(stat['name']==name,'Wrong placement order')
        check(all(r['finger_contacts']==2 and not r['supported'] and
                  r['objects'][k][2]-segment[0]['objects'][k][2]>.025
                  for r in segment if r['phase']=='carry'),'Unverified carry')
        check(all(r['phase']=='settle' and r['supported'] and r['finger_contacts']==0
                  and math.dist(r['objects'][k][:2],goal)<.02 for r in segment[-25:])
              and math.dist(rows[-1]['objects'][k][:2],goal)<.02, 'Unstable release')
    check(all(len(r['q'])==len(r['action'])==6 and all(map(math.isfinite,r['q']+r['action']))
              and abs(r['t']-(.002+.02*i))<1e-5 for i,r in enumerate(rows)), 'Invalid joint samples')
    if stack:
        verify_stack(rows,result,mission,spec)
    # Only allow the two pickup locations (including the box) to vary.
    geometry=[]
    for obj in doc['scene']['instances']:
        p=obj['position_m']
        geometry.append((obj['name'],obj['asset'],p[2:] if obj['name'] in ('小箱子','白色方块','黑块') else p,obj['yaw_deg']))
    return current,(mode,geometry,doc['assets'],mission['joint_names'],mission['start_xy_m'])


def export_pair(trial,out,include_refs=True):
    trial=trial.resolve()
    first,signature=extract(trial)
    return archive_pair(trial, out, first, signature, include_refs)


def archive_pair(trial, out, first, signature, include_refs):
    refs=[first]
    index=trial/'pair-reference-runs.json'
    dual=first.get('dual',False)
    if not dual and include_refs and index.is_file():
        names=load(index)
        check(isinstance(names,list) and len(names)<=1000,'Invalid batch')
        for name in names:
            check(re.fullmatch(r'[0-9]+-Nano-run',name) is not None,'Invalid run id')
            path=(trial.parent/name).resolve()
            check(path.parent==trial.parent and path.name==name,'Invalid trial directory')
            item,sig=extract(path)
            check(sig==signature,'Mixed room or robot')
            if not any(all(r[k]==item[k] for k in ('white_xy_m','black_xy_m')) for r in refs):
                refs.append(item)
    out.mkdir(parents=True,exist_ok=True)
    stack='stack' in first
    skill_id='nano-stack-transfer' if stack else ID
    tool=STACK_TOOL if stack else TOOL
    if dual:
        skill_id='nano-dual-transfer'
        tool='nano_dual_transfer'
    target=out/(skill_id+'.zip')
    check(not target.exists(),'Choose an empty export directory')
    with tempfile.TemporaryDirectory(dir=out) as td:
        root=Path(td)/skill_id
        runtime=root/'runtime'
        runtime.mkdir(parents=True)
        shutil.copyfile(HERE/('dual_skill.py' if dual else 'pair_skill.py'),runtime/'skill.py')
        if dual:
            shutil.copyfile(HERE/'mobile_room/dual_transfer.py',runtime/'dual_transfer.py')
        for f in ('nano_grasp_scene.py','mobile_room/nexus_grasp.py','mobile_room/navigation.py','mobile_room/room_transfer.py'):
            shutil.copyfile(HERE/f,runtime/Path(f).name)
        import sys
        sys.path.insert(0,str(HERE/'mobile_room'))
        try:
            from nexus_grasp import worker
            binary=worker()
            shutil.copy2(binary,runtime/binary.name)
        finally:
            sys.path.pop(0)
        model=HERE.parents[1]/'data/adora_nano'
        shutil.copytree(model/'meshes/collision',root/'model/meshes/collision')
        for f in ('adora_nano.urdf','provenance.json','README.md'):
            shutil.copyfile(model/f,root/'model'/f)
        for f in ('mission.json','scene-task.json'):
            shutil.copyfile(trial/f,root/f)
        if stack:
            mission=load(root/'mission.json')
            mission['stack']=first['stack']
            save(root/'mission.json',mission)
        shutil.copyfile(HERE/('dual_skill.md' if dual else 'stack_skill.md' if stack else 'pair_skill.md'),root/'SKILL.md')
        (root/'requirements.txt').write_text('numpy>=1.26\nscipy>=1.11\n')
        if os.name=="nt":
            (root/'main.cmd').write_bytes(b'@echo off\r\npython -I "%~dp0runtime\\skill.py" --octos\r\n')
        else:
            (root/'main').write_bytes(b'#!/bin/sh\nexec python3 -I "$(dirname "$0")/runtime/skill.py" --octos\n')
            (root/'main').chmod(0o755)
        launcher=root/('main.cmd' if os.name=='nt' else 'main')
        example=dict(frame='room_center',white_xy_m=first['white_xy_m'],black_xy_m=first['black_xy_m'])
        save(root/'example-request.json',example)
        save(root/'references.json',refs)
        pair=dict(type='array',items=dict(type='number'),minItems=2,maxItems=2)
        schema=dict(type='object',required=list(example),additionalProperties=False,
                    properties=dict(frame=dict(type='string',enum=['room_center']),white_xy_m=pair,black_xy_m=pair))
        description='Nano right arm, white then black, simulation only; room-centred XY in metres.'
        if stack:
            description='Nano right arm simulation: place white on the platform, then stack black on white. Room-centred XY in metres.'
        if dual:
            description='Nano simulation only. Left holds white, right picks black, release in order. Placement: '+first['placement']
        save(root/'manifest.json',dict(name=skill_id,version='1.0.0',description=description,
             sha256=hashlib.sha256(launcher.read_bytes()).hexdigest(),timeout_secs=60,requires_network=False,
             tools=[dict(name=tool,description=description,input_schema=schema)]))
        tmp=Path(td)/target.name
        with zipfile.ZipFile(tmp,'w',zipfile.ZIP_DEFLATED) as z:
            for p in sorted(root.rglob('*')):
                if p.is_file(): z.write(p,p.relative_to(td))
        with zipfile.ZipFile(tmp) as z:
            check(z.testzip() is None,'ZIP error')
        tmp.rename(target)
    return dict(archive=str(target.resolve()),count=len(refs),skipped=0)
