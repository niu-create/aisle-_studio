"""Drive the measured Nano through a saved Studio room, then simulate a right-arm pick."""
import argparse
import copy
import json
import math
from pathlib import Path
import sys
import numpy as np

sys.path.insert(1, str(Path(__file__).resolve().parents[1]))
from nano_grasp_scene import Box, FLOOR_Z, GraspScene, vector
from footprint import polys, rectangle
from navigation import Base, plan, rot, wrap
from topdown import ft, topdown
from transit import check

PICK = np.array([.32214351396902574, -.34991006409947994])
TILT, ROLL = 4.893547397388863, 1.7643830742982014

def save(path, data):
    temp = path.with_suffix('.tmp')
    temp.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf8')
    temp.replace(path)

def scene_boundaries(room):
    width, depth = room
    door = min(1., depth)
    return [(0., -door/2, .04, depth-door), (width, 0., .04, depth),
            (width/2, -depth/2, width, .04), (width/2, depth/2, width, .04)]

def add_walls(scene, dock, room):
    for i, (x, y, w, h) in enumerate(scene_boundaries(room)):
        if h <= 0:
            continue
        xy = rot(-dock[2]) @ ([x, y]-dock[:2])
        name = f'room_wall_{i}'
        scene.fixed.append(Box(name, np.r_[xy, FLOOR_Z+.75], np.array([w,h,1.5]),
                               -dock[2], [.36,.41,.43], .65))
        scene.labels[name] = name

def map_shapes(scene, start):
    entries = [(b.center, b.size, b.yaw) for b in scene.fixed]
    entries.append((scene.pick, scene.size, scene.cube_yaw))
    shapes = []
    for center, size, yaw in entries:
        xy = start[:2] + rot(start[2]) @ center[:2]
        z = center[2]-FLOOR_Z
        polygon = rectangle(xy, size[:2], yaw+start[2])
        if z+size[2]/2 > .005:
            shapes.append((polygon, z-size[2]/2, z+size[2]/2))
    return shapes

def drive(start, target, heading, room, rects):
    base = Base(start)
    if base.pose[0] < .48 and base.pose[1] > room[1]/2-1.:
        base.drive([.50, np.clip(base.pose[1], -room[1]/2+.49, room[1]/2-.49)], 'entry', .18)
    dock = target - rot(heading) @ PICK
    pre = dock - rot(heading) @ np.array([.34,0])
    route = plan(base.pose[:2], pre, room, rects, target, margin=.30)
    for waypoint in route[1:]:
        base.drive(waypoint, 'transit')
    base.drive(dock, 'dock', .08)
    base.turn(heading, 'align')
    base.record(0.,0.,'stopped')
    return base

def run(args):
    out = args.out
    doc = json.loads(args.scene.read_bytes())
    if args.dual or (doc.get('parameters') or {}).get('task_mode') == 'dual_transfer':
        if not args.dual or args.pair or args.stationary or doc['parameters']['task_mode'] != 'dual_transfer':
            raise ValueError('双臂任务须选用双臂仿真')
        from dual_transfer import run_dual
        return run_dual(args,doc,save)
    if args.pair:
        from room_transfer import run_pair
        return run_pair(args,doc,save)
    if doc.get("schema") == "aisle-studio-task-v2" and len(doc.get("target_objects") or []) != 1:
        raise ValueError("请在任务页只勾选一个要抓的物块，清空放置面后点击「使用此任务」。")
    original = GraspScene(args.scene)
    if not original.lift_only:
        raise ValueError('移动夹起保持任务请只选抓取物，并清空放置面。')
    room = vector(doc['scene']['room_m'], 2)
    if min(room) <= .6:
        raise ValueError('房间太小，无法容纳底盘和停靠位置。')
    # Studio places its origin at the room centre. Planner x=0 is the left wall.
    offset = np.array([room[0]/2, 0])
    reg = (doc['scene'].get('registration') or {}).get('robot_xy_yaw', [0,0,0])
    start = vector(reg, 3).copy()
    start[:2] += offset
    start[2] = math.radians(start[2])
    target = start[:2] + rot(start[2]) @ original.pick[:2]
    if np.any(np.abs(target-offset) > room/2) or np.any(np.abs(start[:2]-offset)>room/2+1.e-6):
        raise ValueError('请将物块和机器人起点放在房间内。')
    shapes = map_shapes(original, start)
    rects = [[*((p.max(0)+p.min(0))/2), *np.ptp(p,axis=0)] for p,_,_ in shapes]
    # Equivalent parallel-jaw approach headings, scored by travel and steering.
    nominal = wrap(start[2]+original.cube_yaw-math.radians(22.73501715340723))
    candidates = []
    for angle in (() if args.stationary else (nominal, wrap(nominal+math.pi))):
        try:
            base = drive(start, target, angle, room, rects)
        except ValueError:
            continue
        path = np.array([r['pose'] for r in base.rows])
        length = np.linalg.norm(np.diff(path[:,:2],axis=0),axis=1).sum()
        turns = np.abs(np.diff(np.unwrap(path[:,2]))).sum()
        candidates.append((length+.25*turns, float(length), float(turns), base))
    if args.stationary:
        candidates = [(0., 0., 0., Base(start))]
    errors = []
    for _, length, turns, base in sorted(candidates, key=lambda c:c[0]):
        dock = base.pose.copy()
        pinned = copy.deepcopy(doc)
        pinned['scene'].setdefault('registration', {})
        pinned['scene']['registration'] = dict(pinned['scene'].get('registration') or {},
            robot_xy_yaw=[*(dock[:2]-offset), math.degrees(dock[2])])
        pinned['record_video'], pinned['video_fps'] = not args.no_video, 10
        save(out/'docked-scene.json', pinned)
        scene = GraspScene(out/'docked-scene.json')
        try:
            gaps = check(base.rows, polys(scene, args.model_dir, TILT, ROLL), shapes, room)
        except ValueError as exc:
            errors.append(str(exc))
            continue
        break
    else:
        raise ValueError('没有通过整机间隙检查的停靠路线。'+' / '.join(errors))
    add_walls(scene, dock, room)
    result = ft.run(args.model_dir, out/'grasp', not args.no_video, scene, 'right',
                    planner=lambda m,p,g,a:topdown(m,p,TILT,ROLL), package=False)
    mission = dict(room_m=room.tolist(), start_studio_xy_yaw_deg=reg, target_studio_xy_m=(target-offset).tolist(),
                   map_origin_studio_xy_m=(-offset).tolist(), dock_map=dock.tolist(),
                   dock_studio_xy_yaw_deg=[*(dock[:2]-offset),math.degrees(dock[2])],
                   route_length_m=length, total_turn_deg=math.degrees(turns),
                   navigation_sim_s=base.rows[-1]['t'], clearances=gaps,
                   input_sha256=original.digest, input_scene=original.revision)
    save(out/'mission.json', mission)
    save(out/'navigation.json', base.rows)
    frames = 0
    if args.no_video:
        rows = json.loads((out/'grasp/observations.json').read_bytes())
        save(out/'trajectory.json',[dict(t=r['t'],measured_rad=r['q'][1]) for r in rows])
        result['graph_joint'] = 'right_j2_pitch'
    else:
        from replay import render_video
        frames = render_video(out, args.model_dir, scene, room, dock, base.rows)
    result.update(kind='nano-room-stationary-pick' if args.stationary else 'nano-room-mobile-pick', video_frames=frames,video_fps=20,
                  route_length_m=length, navigation_sim_s=mission['navigation_sim_s'],
                  source_scene=original.revision, source_sha256=original.digest,
                  replay_model='nano-urdf-visual', navigation_speedup=2,
                  grasp_start_frame=(len(base.rows)//2+1 if len(base.rows)>1 else 0))
    save(out/'result.json',result)
    return result['task_success']

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    for flag in ('scene','out','model-dir'):
        parser.add_argument('--'+flag, type=Path, required=True)
    parser.add_argument('--stationary', action='store_true')
    parser.add_argument('--no-video', action='store_true')
    parser.add_argument('--dual', action='store_true')
    parser.add_argument('--pair', action='store_true')
    args=parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    if (args.out/'result.json').exists():
        parser.error('请选择新的运行目录')
    try:
        ok=run(args)
    except Exception as exc:
        save(args.out/'result.json',dict(kind='nano-room-stationary-pick' if args.stationary else 'nano-room-mobile-pick',robot='Nano',arm='dual' if args.dual else 'right',
             task_mode='dual_transfer' if args.dual else None,task_success=False,video_trace=False,error=str(exc)))
        raise
    raise SystemExit(0 if ok else 1)
