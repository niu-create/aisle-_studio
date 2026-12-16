"""Two independent grippers in a single continuous Nano Nexus3D world."""
import hashlib
import json
import numpy as np
from room_transfer import layout, WHITE, BLACK, FLOOR_Z
from nexus_grasp import STEP, NAMES, simulate as simulate_native

ARMS = ['left', 'right']
JOINTS = [j.replace('right', arm) for arm in ARMS for j in NAMES]
MODE = 'dual_transfer'


def simulate(folder, boxes, start, goals, verbose=False):
    return simulate_native(folder, boxes, start, goals, verbose, dual=True)


def run_dual(args, doc, save):
    out = args.out
    boxes, start, goals = layout(doc)
    placement = 'stack' if len(boxes)==9 else 'side_by_side'
    params = doc['parameters']
    if (params.get('arm') != 'dual' or params.get('placement') != placement
            or doc['target_objects'] != [WHITE, BLACK]
            or doc.get('target_surfaces', []) != (['放置台', WHITE] if placement=='stack' else [])):
        raise ValueError('双臂任务与当前场景或放置顺序不符')
    result, rows = simulate(args.model_dir, boxes, start, goals)
    digest = hashlib.sha256(args.scene.read_bytes()).hexdigest()
    mission = dict(input_sha256=digest, start_xy_m=start.tolist(), yaw_deg=-90,
                   origin='Studio room centre, +X inward, +Y left', targets=[WHITE, BLACK],
                   arms=ARMS, placement=placement, surfaces=doc.get('target_surfaces', []),
                   goals_xy_m=[v.tolist() for v in goals], joint_names=JOINTS, step_s=STEP,
                   kinematics=result['kinematics'],
                   minimum_settle_s=.5, minimum_dual_hold_s=.5, position_tolerance_m=.02)
    save(out/'mission.json', mission)
    (out/'observations.json').write_text(json.dumps(rows,separators=(',',':'),allow_nan=False),encoding='utf8')
    frames = 0
    if args.no_video:
        save(out/'trajectory.json',[dict(t=r['t'],measured_rad=r['q'][1]) for r in rows])
    else:
        from nexus_replay import render
        frames = render(out,args.model_dir,boxes,rows)
    result.update(kind='nano-room-mobile-pick', task_mode=MODE, robot='Nano', arm='dual',
                  source_scene=doc['scene']['id'], revision=doc['scene']['revision'], source_sha256=digest,
                  frames=len(rows), video_frames=frames, video_fps=20, video_trace=bool(frames),
                  graph_joint=JOINTS[1], simulation_only=True, execution_authorized=False)
    save(out/'result.json', result)
    if result['task_success']:
        from export_pair import export_pair
        try:
            result['skill'] = export_pair(out, out/'Skill', include_refs=False)
        except Exception as exc:
            result['skill_error'] = str(exc)
        save(out/'result.json', result)
    return result['task_success']
