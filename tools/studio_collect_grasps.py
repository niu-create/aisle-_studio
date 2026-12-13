"""Operate the installed AISLE Studio UI to collect measured empty-room Nano picks.

Inputs are a saved Studio black-block workcell, seed, and either an episode count
or a byte budget per group. The optional peer arm of the experiment launches
the same MuJoCo recipe in an independent process for the identical scene.
"""
import argparse
import concurrent.futures as pool
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
from types import SimpleNamespace
import zipfile

import numpy as np
import cv2

from studio_native import NativeStudio, ROOT

GROUPS = ('studio', 'mujoco')
def read(path):
    return json.loads(path.read_bytes())

def write(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix('.writing')
    tmp.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf8')
    tmp.replace(path)

def scene_for(template, seq, seed):
    doc = copy.deepcopy(template)
    if len(doc['target_objects']) != 1 or doc['target_surfaces']:
        raise ValueError('Use the saved lift-and-hold scene with one target and its support.')
    names = {v['name'] for v in doc['scene']['instances']}
    if names != {'Small box', 'Black cube', 'Pedestal'}:
        raise ValueError('Expected the empty-room black block, small box, and riser.')
    original = next(i for i in doc['scene']['instances'] if i['name']=='Black cube')
    origin = np.array(original['position_m'][:2])
    old_heading = original['yaw_deg']-22.73501715340723
    rng = np.random.default_rng([seed,seq])
    # Sample six strata in the room's central-coordinate system.
    zone=seq%6
    x0,x1=[(-.67,-.10),(-.10,.64),(.64,1.43)][zone//2]
    y0,y1=(.09,.87) if zone%2==0 else (-.90,-.05)
    target=np.array([rng.uniform(x0,x1),rng.uniform(y0,y1)])
    heading=rng.uniform(35,85) if zone%2==0 else rng.uniform(-17,15)
    turn=math.radians(heading-old_heading)
    matrix=np.array([[math.cos(turn),-math.sin(turn)],[math.sin(turn),math.cos(turn)]])
    for item in doc['scene']['instances']:
        moved=target+matrix@(np.array(item['position_m'][:2])-origin)
        item['position_m'][:2]=moved.tolist()
        item['yaw_deg']+=heading-old_heading
    doc['scene']['id']=f'room-pick-{seed}-{seq:06}'
    doc['scene']['revision']=1
    doc['scene']['parent']=None
    return doc,zone,target.tolist()

def bind(folder,doc):
    survey=folder/'state/aisle/survey'
    for asset in doc['assets']:
        write(survey/'assets'/asset['id']/f"{asset['revision']}.json",asset)
    scene=doc['scene']
    write(survey/'scenes'/scene['id']/'1.json',scene)
    raw=json.dumps(doc,ensure_ascii=False).encode()
    digest=hashlib.sha256(raw).hexdigest()
    (survey/'tasks').mkdir(exist_ok=True)
    (survey/'tasks'/(digest+'.json')).write_bytes(raw)
    (survey/'active-task').write_text(digest)
    return digest

def select_page(app, page):
    for _ in range(5):
        app.click('tabs.plugin_tab_'+page)
        try:
            app.wait(lambda s:s['state'].get('page')==page,page,timeout=2)
            return
        except RuntimeError:
            time.sleep(.3)
    raise RuntimeError('Studio did not switch to '+page)

def click_studio(folder,doc):
    folder.mkdir(parents=True)
    digest=bind(folder,doc)
    app=NativeStudio(SimpleNamespace(remote=ROOT/'.tools/template-remote/target/debug/makepad-remote.exe',
        studio=ROOT/'app/aisle-studio.exe',backend='headless'),folder)
    with app.launch():
        select_page(app,'aisle_run')
        app.control('aisle_run.grasp_mode')
        time.sleep(.4)
        for _ in range(3):
            if any(name in app.control('aisle_run.grasp_mode')['text'] for name in ('mobile pick','移动夹取')):
                break
            app.click('aisle_run.grasp_mode')
            time.sleep(.25)
        else:
            raise RuntimeError('Studio could not select mobile pick')
        app.click('aisle_run.start_run')
        until=time.monotonic()+140
        while time.monotonic()<until:
            if app.proc.poll() is not None:
                raise RuntimeError('Studio exited during simulation')
            results=list((folder/'state/aisle').glob('*-Nano-run/result.json'))
            if results:break
            time.sleep(.25)
        else:
            raise RuntimeError('Studio produced no result; see ui.json and app.log')
        trial=results[0].parent
        result=read(results[0])
        if hashlib.sha256((trial/'scene-task.json').read_bytes()).hexdigest()!=digest:
            raise RuntimeError('Snapshot returned by Studio differs from its requested input')
        if result.get('task_success'):
            select_page(app,'aisle_evidence')
            state=app.wait(lambda r:r['state'].get('page')=='aisle_evidence' and
                r['state'].get('result',{}).get('kind')=='nano-room-mobile-pick','Evidence')
            receipt=dict(pid=app.proc.pid, run=trial.name, page=state['state']['page'],
                         action='aisle_run.start_run', scene_sha256=digest,
                         verdict=state['controls']['aisle_evidence.verdict'].get('text'))
            write(trial/'studio-receipt.json',receipt)
    return trial

def independent(folder, infile):
    folder.mkdir()
    shutil.copyfile(infile,folder/'scene-task.json')
    cmd=[sys.executable,'-B','-X','utf8',str(ROOT/'tools/aisle_workbench/mobile_room/run.py'),
         '--scene',str(folder/'scene-task.json'),'--model-dir',str(ROOT/'data/adora_nano'),'--out',str(folder)]
    with (folder/'worker.log').open('wb') as log:
        child=subprocess.run(cmd,stdout=log,stderr=log,timeout=160)
    if child.returncode and not (folder/'result.json').exists():
        raise RuntimeError('Independent worker exited without a result')
    return folder

def examine(trial):
    result=read(trial/'result.json')
    if not result['task_success']:
        return False,result.get('error') or [k for k,v in result['checks'].items() if not v]
    assert result['kind']=='nano-room-mobile-pick' and result['checks'] and all(result['checks'].values())
    assert result['final_hold_s']>=1 and result['final_lift_m']>.025
    assert result['unexpected_contacts']==0 and result['steps']==3325
    g=trial/'grasp'
    nav=read(trial/'navigation.json')
    obs=read(g/'observations.json')
    frames=read(g/'frames.json')
    assert nav[-1]['phase']=='stopped' and obs[-1]['phase']=='hold' and len(obs)==333
    assert all(len(r['q'])==len(r['action'])==6 for r in obs)
    rgb=np.load(g/'wrist_rgb.npy',mmap_mode='r',allow_pickle=False)
    depth=np.load(g/'wrist_depth_mm.npy',mmap_mode='r',allow_pickle=False)
    assert rgb.shape==(67,320,480,3) and depth.shape==rgb.shape[:3] and len(frames)==67
    assert rgb.dtype==np.uint8 and depth.dtype==np.uint16 and np.any(depth[-1]) and np.any(rgb[-1])
    cap=cv2.VideoCapture(str(trial/'simulation.mp4'))
    try:
        assert cap.isOpened() and int(cap.get(cv2.CAP_PROP_FRAME_COUNT))==result['video_frames']
        for idx in (0,result['video_frames']-1):
            cap.set(cv2.CAP_PROP_POS_FRAMES,idx)
            assert cap.read()[0]
    finally:
        cap.release()
    return True,dict(frames=result['video_frames'],lift_m=result['final_lift_m'],hold_s=result['final_hold_s'],
                     route_m=result['route_length_m'],scene_sha256=result['source_sha256'])

def dataset_files(trial):
    # The JPEG cache duplicates simulation.mp4; ship the full movie once.
    names=['scene-task.json','docked-scene.json','navigation.json','mission.json','result.json','simulation.mp4',
           'grasp/frames.json','grasp/observations.json','grasp/result.json','grasp/wrist_rgb.npy',
           'grasp/wrist_depth_mm.npy','grasp/simulation.mp4']
    if (trial/'studio-receipt.json').is_file():names.append('studio-receipt.json')
    return [trial/n for n in names]

def attempt(args,seq):
    work=args.output/'work'/f'{seq:06}'
    cache=work/'attempt.json'
    if cache.exists():return read(cache)
    # Each restart gets a fresh Studio session and never reuses a partial result.
    work.mkdir(parents=True,exist_ok=True)
    session=work/str(time.time_ns())
    doc,zone,xy=scene_for(args.template,seq,args.seed)
    record=dict(sequence=seq,zone=zone,xy_m=xy,accepted=False,groups={})
    studio=click_studio(session/'studio',doc)
    for group in GROUPS[:2 if args.paired else 1]:
        trial=studio if group=='studio' else independent(session/'mujoco',studio/'scene-task.json')
        ok,detail=examine(trial)
        record['groups'][group]=dict(run=str(trial.relative_to(args.output)),success=ok,detail=detail)
        if not ok:
            write(cache,record)
            return record
        record['groups'][group]['bytes']=sum(p.stat().st_size for p in dataset_files(trial))
    record['accepted']=True
    write(cache,record)
    return record

def main():
    p=argparse.ArgumentParser()
    p.add_argument('--scene',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--paired',action='store_true')
    g=p.add_mutually_exclusive_group(required=True)
    g.add_argument('--count',type=int)
    g.add_argument('--gb-per-group',type=float)
    p.add_argument('--seed',type=int,default=20261212)
    p.add_argument('--workers',type=int,default=3)
    args=p.parse_args()
    args.output=args.output.resolve()
    args.output.mkdir(parents=True,exist_ok=True)
    args.template=read(args.scene)
    args.scene=args.scene.resolve()
    if args.workers<1 or (args.count or args.gb_per_group or 0)<=0: p.error('Invalid positive quota or worker count')
    env=dict(DOROBOT_AISLE_PYTHON=sys.executable,DOROBOT_AISLE_ROOT=str(ROOT.parent/'aisle-workbench-runtime'),
        PYTHONDONTWRITEBYTECODE='1',MAKEPAD_REMOTE='1',AISLE_CAPTURE_RAW_RGBD='1',
        OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',OPENCV_FOR_THREADS_NUM='1')
    os.environ.update(env)
    groups=GROUPS[:2 if args.paired else 1]
    config=dict(seed=args.seed,paired=args.paired,count=args.count,gb=args.gb_per_group,
        template_sha256=hashlib.sha256(args.scene.read_bytes()).hexdigest())
    cfg=args.output/'collection-settings.json'
    if cfg.exists() and read(cfg)!=config:raise ValueError('Select a new output folder for different settings')
    write(cfg,config)
    accepted=[]; attempts=[]; volumes={g:0 for g in groups}
    seq=0
    def done():
        return len(accepted)>=args.count if args.count else min(volumes.values())>=args.gb_per_group*1e9
    with pool.ThreadPoolExecutor(args.workers) as jobs:
        while not done():
            results=list(jobs.map(lambda i:attempt(args,i),range(seq,seq+args.workers)))
            seq+=args.workers
            for row in results:
                attempts.append(row)
                if row['accepted'] and not done():
                    accepted.append(row)
                    for group in groups:volumes[group]+=row['groups'][group]['bytes']
            write(args.output/'progress.json',dict(attempts=len(attempts),accepted=len(accepted),bytes=volumes,
                last_sequence=seq-1,phase='collecting'))
            print(seq,len(accepted),volumes,flush=True)
    metadata=dict(settings=config,accepted=len(accepted),attempts=len(attempts),bytes=volumes,episodes=accepted)
    write(args.output/'index.json',metadata)
    write(args.output/'attempts.json',attempts)
    name='空房间-Studio与MuJoCo配对数据.zip' if args.paired else '空房间-Studio采集.zip'
    final=args.output/name
    partial=final.with_suffix('.partial')
    with zipfile.ZipFile(partial,'w',zipfile.ZIP_STORED,allowZip64=True) as z:
        z.write(args.output/'index.json','index.json')
        z.write(args.output/'attempts.json','attempts.json')
        z.write(args.scene,'base-scene.json')
        z.write(__file__,'tools/studio_collect_grasps.py')
        z.writestr('README.txt','AISLE Studio Nano right-arm empty-room mobile pick. Each sequence is one distinct target in Studio room-centred XY metres. Studio uses the installed GUI start_run action; mujoco runs the same physical task independently. Same sequence across groups is a pair, not an independent training location. Keep both members of each pair in the same train/test split. wrist_rgb.npy is simulation RGB uint8 [T,H,W,3]; wrist_depth_mm.npy is uint16 millimetres [T,H,W], zero invalid. frames.json gives times and camera poses. Joint observations/actions at 50 Hz; wrist RGB-D at 10 Hz. navigation.json contains base poses and velocities. simulation.mp4 shows full navigation and grasp. All training episodes passed the reported checks; attempts.json records rejected trials. The desktop replay JPEG cache is omitted; use the episode MP4 for playback.')
        for row in accepted:
            for group in groups:
                base=args.output/row['groups'][group]['run']
                for f in dataset_files(base):
                    z.write(f,f"{group}/{row['sequence']:06}/"+f.relative_to(base).as_posix())
    with zipfile.ZipFile(partial) as z:
        assert z.testzip() is None
        archived={g:sum(f.file_size for f in z.infolist() if f.filename.startswith(g+'/')) for g in groups}
        assert archived==volumes
    partial.replace(final)
    with final.open('rb') as f:digest=hashlib.file_digest(f,'sha256').hexdigest()
    write(args.output/'verified.json',dict(archive=name,bytes=final.stat().st_size,sha256=digest,
        crc_verified=True,group_bytes=volumes,pairs=len(accepted),tried=len(attempts)))
    print('VERIFIED',final,digest,flush=True)

if __name__=='__main__':
    main()

