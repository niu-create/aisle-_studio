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
from pair_skill import stages, TOOL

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


def extract(t):
    result = load(t/'result.json')
    doc = load(t/'scene-task.json')
    mission = load(t/'mission.json')
    rows = load(t/'observations.json')
    check(result['task_mode']=='pair_transfer' and result['task_success'] is True
          and result['arm']=='right' and not result['unexpected_contacts'], 'Failed transfer')
    check(result['source_sha256']==mission['input_sha256']==hashlib.sha256((t/'scene-task.json').read_bytes()).hexdigest(),
          'Scene checksum mismatch')
    check(len(rows)==result['frames'] and len(result['placements'])==2, 'Incomplete trace')
    summary = stages(rows)
    current = dict(route_length_m=result['route_length_m'], placements=result['placements'], stages=summary,
                   sha256=hashlib.sha256((t/'observations.json').read_bytes()).hexdigest())
    seq = ['dock','stop','descend','close','lift','hold','carry','lower','open','retreat','settle']
    for k,(key,name,goal) in enumerate([('white','白色方块',[-.10,-.6]),('black','黑块',[0,-.6])]):
        segment=[r for r in rows if r['target']==k]
        point,=[x['position_m'][:2] for x in doc['scene']['instances'] if x['name']==name]
        current[key+'_xy_m']=point
        check(math.dist(segment[0]['objects'][k][:2],point)<.001,'Pickup inconsistent')
        stat=result['placements'][k]
        check(stat['passed'] is True and stat['lost_steps']==0 and stat['lift_m']>.025
              and stat['stable_steps']>=250 and math.dist(stat['goal_xy_m'],goal)<1e-6
              and math.dist(stat['final_xy_m'],goal)<.02,'Unverified placement')
        check([s['phase'] for s in summary if s['object']==key]==[['entry'],['transit']][k]+seq,'Unexpected phase order')
        check(all(r['finger_contacts']==2 and not r['supported'] and
                  r['objects'][k][2]-segment[0]['objects'][k][2]>.025
                  for r in segment if r['phase']=='carry'),'Unverified carry')
        check(all(r['phase']=='settle' and r['supported'] and r['finger_contacts']==0
                  and math.dist(r['objects'][k][:2],goal)<.02 for r in segment[-25:])
              and math.dist(rows[-1]['objects'][k][:2],goal)<.02, 'Unstable release')
    check(all(len(r['q'])==len(r['action'])==6 and all(map(math.isfinite,r['q']+r['action']))
              and abs(r['t']-(.002+.02*i))<1e-5 for i,r in enumerate(rows)), 'Invalid joint samples')
    # Only allow the two pickup locations (including the box) to vary.
    geometry=[]
    for obj in doc['scene']['instances']:
        p=obj['position_m']
        geometry.append((obj['name'],obj['asset'],p[2:] if obj['name'] in ('小箱子','白色方块','黑块') else p,obj['yaw_deg']))
    return current,(geometry,doc['assets'],mission['joint_names'],mission['start_xy_m'])


def export_pair(trial,out):
    trial=trial.resolve()
    first,signature=extract(trial)
    refs=[first]
    index=trial/'pair-reference-runs.json'
    if index.is_file():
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
    target=out/(ID+'.zip')
    check(not target.exists(),'Choose an empty export directory')
    with tempfile.TemporaryDirectory(dir=out) as td:
        root=Path(td)/ID
        runtime=root/'runtime'
        runtime.mkdir(parents=True)
        shutil.copyfile(HERE/'pair_skill.py',runtime/'skill.py')
        for f in ('nano_grasp_scene.py','mobile_room/full_transfer.py','mobile_room/room_transfer.py'):
            shutil.copyfile(HERE/f,runtime/Path(f).name)
        model=HERE.parents[1]/'data/adora_nano'
        shutil.copytree(model/'meshes/collision',root/'model/meshes/collision')
        for f in ('adora_nano.urdf','adora_nano_floating.xml','provenance.json','README.md'):
            shutil.copyfile(model/f,root/'model'/f)
        for f in ('mission.json','scene-task.json'):
            shutil.copyfile(trial/f,root/f)
        shutil.copyfile(HERE/'pair_skill.md',root/'SKILL.md')
        (root/'requirements.txt').write_text('mujoco==3.17.0\nnumpy==2.5.5\nscipy==1.18.1\nopencv-python-headless>=4.9\n')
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
        save(root/'manifest.json',dict(name=ID,version='1.0.0',description=description,
             sha256=hashlib.sha256(launcher.read_bytes()).hexdigest(),timeout_secs=60,requires_network=False,
             tools=[dict(name=TOOL,description=description,input_schema=schema)]))
        tmp=Path(td)/target.name
        with zipfile.ZipFile(tmp,'w',zipfile.ZIP_DEFLATED) as z:
            for p in sorted(root.rglob('*')):
                if p.is_file(): z.write(p,p.relative_to(td))
        with zipfile.ZipFile(tmp) as z:
            check(z.testzip() is None,'ZIP error')
        tmp.rename(target)
    return dict(archive=str(target.resolve()),count=len(refs),skipped=0)
