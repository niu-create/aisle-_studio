"""Studio two-stop room demo. Prescribed planar base, servo arm and free rigid bodies."""
import json
import hashlib
import numpy as np

from nexus_grasp import simulate, STEP, NAMES
from nano_grasp_scene import Box, FLOOR_Z

WHITE, BLACK = '白色方块', '黑块'
NAMES_SCENE = [WHITE, BLACK, '小箱子', '前墙', '左侧墙', '右侧墙', '门洞左侧墙', '门洞右侧墙']


def layout(doc):
    items = doc['scene']['instances']
    names = NAMES_SCENE + (['放置台'] if any(i['name']=='放置台' for i in items) else [])
    if sorted(i['name'] for i in items) != sorted(names):
        raise ValueError('双物块示例需要原房间的五段墙、小箱子、白色方块和黑块')
    assets = {(a['id'], a['revision']): a for a in doc['assets']}
    boxes = []
    for k, name in enumerate(names):
        i = next(x for x in items if x['name'] == name)
        a = assets[i['asset']['id'], i['asset']['revision']]
        collider, = a['geometry']['colliders']
        size = np.array(collider['size_m'])
        pos = np.array(i['position_m'])+collider['center_m']+[0,0,FLOOR_Z]
        if i['yaw_deg'] or not np.isfinite(pos).all() or not np.all(size > 0):
            raise ValueError('双物块示例仅适用于未旋转的长方体')
        color = [[.96,.96,.96],[.04,.04,.05],[.70,.48,.27],[.39,.46,.51]][min(3,k)]
        if k==8: color=[.18,.60,.43]
        label = ['cube','black','stand'][k] if k<3 else ('platform' if k==8 else f'wall{k}')
        boxes.append(Box(label,pos,size,0,color,
                         a['physics']['friction']['value']))
        if k < 2:
            boxes[-1].mass = a['physics']['mass_kg']['value']
    w,b,stand,far,left,right,p1,p2 = boxes[:8]
    if not (np.allclose(w.size,.06) and np.allclose(b.size,[.03,.02,.03])
            and np.allclose(w.center[2],FLOOR_Z+.03) and np.allclose(b.center[2],FLOOR_Z+.065)
            and np.allclose(stand.size,[.12,.1,.05]) and np.allclose(stand.center[:2], b.center[:2])):
        raise ValueError('双物块示例需要地面 6 cm 白块及 5 cm 箱上的 3×2×3 cm 黑块')
    origin = [p1.center[0]-p1.size[0]/2, left.center[1]+left.size[1]/2]
    goal = np.array(origin)+[1.8,-2.]
    start = np.array([p1.center[0], (p1.center[1]+p2.center[1])/2])
    if len(boxes)==9:
        platform=boxes[8]
        if not (np.allclose(platform.size,[.13,.10,.085]) and np.isclose(platform.center[2], FLOOR_Z+.0425)):
            raise ValueError('叠放示例需要地面 13×10×8.5 cm 放置台')
        return boxes,start,[platform.center[:2].copy() for _ in range(2)]
    return boxes,start,[goal,goal+[.10,0]]


def simulate_bin(package, steps, verbose=False):
    """Use the installed Nano room and replace the solid platform with an open bin."""
    if [(name, p["operation"], p["target_object"], p["max_attempts"]) for name, p in steps] != [
            ("white_paper_ball", "full_place", "white paper ball", 1),
            ("black_block", "full_place", "black block", 1)]:
        raise ValueError("入盒仿真仅支持右臂先白后黑各一次。")
    doc = json.loads((package / 'scene-task.json').read_bytes())
    boxes, start, _ = layout(doc)
    if len(boxes) != 9:
        raise ValueError('需要带放置台的 Nano 房间')
    platform = boxes.pop()
    x, y = platform.center[:2]
    w, d, h = platform.size
    t = .004
    white = boxes[0]
    white.size = np.full(3, .045)
    white.center[2] = FLOOR_Z + .05 + .0225
    white.mass = .008
    def panel(name, dx, dy, z, size):
        boxes.append(Box(name, np.array([x+dx, y+dy, FLOOR_Z+z]),
                         np.array(size), 0, platform.color, platform.friction))
    panel('bin_floor', 0, 0, t/2, [w,d,t])
    for sign in (-1, 1):
        panel(f'bin_x{sign}', sign*(w-t)/2, 0, h/2, [t,d,h])
        panel(f'bin_y{sign}', 0, sign*(d-t)/2, h/2, [w-2*t,t,h])
    boxes.append(Box('paper_stand', np.array([*white.center[:2], FLOOR_Z+.025]),
                     np.array([.12,.1,.05]), 0, boxes[2].color, boxes[2].friction))
    goals = [np.array([x+offset, y]) for offset in (-.026,.027)]
    return simulate(package / 'model', boxes, start, goals, verbose, bin_steps=steps)


def run_pair(args, doc, save):
    out=args.out
    boxes,start,goals=layout(doc)
    result,rows=simulate(args.model_dir,boxes,start,goals)
    digest=hashlib.sha256(args.scene.read_bytes()).hexdigest()
    mission=dict(input_sha256=digest,start_xy_m=start.tolist(),
         origin="Studio room centre, +X inward, +Y left, nominal outer walls",
         targets=[WHITE,BLACK],goals_xy_m=[v.tolist() for v in goals],
         kinematics=result['kinematics'],
         joint_names=NAMES,step_s=STEP,position_tolerance_m=.02,minimum_settle_s=.50)
    if len(boxes)==9:
        mission.update(surfaces=['放置台',WHITE],max_stack_offset_m=.010)
    save(out/'mission.json',mission)
    (out/'observations.json').write_text(json.dumps(rows,separators=(',',':')),encoding='utf8')
    frames=0
    if args.no_video:
        save(out/'trajectory.json',[dict(t=r['t'],measured_rad=r['q'][1]) for r in rows])
    else:
        from nexus_replay import render
        frames=render(out,args.model_dir,boxes,rows)
    result.update(kind='nano-room-mobile-pick',task_mode='stack_transfer' if len(boxes)==9 else 'pair_transfer',robot='Nano',arm='right',
                  source_scene=doc['scene']['id'],revision=doc['scene']['revision'],source_sha256=digest,
                  frames=len(rows),video_frames=frames,video_fps=20,video_trace=bool(frames),
                  graph_joint=NAMES[1],simulation_only=True)
    save(out/'result.json',result)
    return result['task_success']
