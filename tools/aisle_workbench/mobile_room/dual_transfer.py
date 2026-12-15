"""Two independent grippers in a single continuous Nano MuJoCo world."""
import hashlib
import json
import numpy as np
from room_transfer import layout, build, WHITE, BLACK, pose, FLOOR_Z
from full_transfer import mj, STEP, joint_names

ARMS = ['left', 'right']
JOINTS = joint_names('left') + joint_names('right')
MODE = 'dual_transfer'


def left(b=.34, tilt=0., j=-.28):
    return np.array([-1.53, b, 1.627184, np.pi/2-b-1.627184+tilt, .038359, j])


def build_dual(folder, boxes, goals, visual=False):
    m, speeds = build(folder, boxes, goals, visual, dual=True)
    m.body('base_link').quat[:]=[2**-.5,0,0,-2**-.5]
    m.jnt_axis[:2]=[[0,1,0],[-1,0,0]]
    mj.mj_setConst(m,mj.MjData(m))
    return m, speeds


def simulate(folder, boxes, start, goals, verbose=False):
    m, speeds = build_dual(folder, boxes, goals)
    d = mj.MjData(m)
    assert [m.joint(i).name for i in range(2,14)] == [m.actuator(i).name for i in range(12)] == JOINTS
    lo, hi = m.jnt_range[2:14].T
    park = [left(), pose()]
    d.qpos[:2] = start
    d.qpos[2:14] = d.ctrl[:] = np.concatenate(park)
    stacking = len(boxes) == 9
    floor, stand = m.geom('floor').id, m.geom('stand').id
    ids = [m.geom(x).id for x in ('cube','black')]
    dest = [m.geom('platform').id, ids[0]] if stacking else [floor,floor]
    height = [float(boxes[8].size[2]),float(boxes[8].size[2]+boxes[0].size[2])] if stacking else [0.,0.]
    fingers = [{m.body(side+'_finger_'+f).id for f in 'ab'} for side in ARMS]
    names = [m.geom(i).name or m.body(m.geom_bodyid[i]).name for i in range(m.ngeom)]
    positions = d.qpos[14:].reshape(2,7)
    velocity = d.qvel[14:].reshape(2,6)
    stats = [dict(name=name,arm=ARMS[i],goal_xy_m=goals[i].tolist(),lift_m=0.,lost_steps=0,stable_steps=0)
             for i,name in enumerate([WHITE,BLACK])]
    contacts, rows = set(), []
    distance, step, overlap = 0., 0, 0
    segment = 0
    carrying = set()
    released = set()

    def move(k,phase,seconds=0.,end=None,q=None):
        nonlocal distance, step, overlap, segment
        segment += 1
        base = d.qpos[:2].copy()
        end = base if end is None else np.asarray(end)
        delta = end-base
        length = np.linalg.norm(delta)
        distance += float(length)
        prev = d.ctrl.copy()
        goal = prev.copy()
        if q is not None:
            goal[6*k:6*k+6] = q
        if np.any(goal < lo) or np.any(goal > hi):
            raise ValueError('Joint command outside Nano ranges')
        n = int(np.ceil(max(seconds, 1.51*length/.38, max(1.51*abs(goal-prev)/speeds))/STEP))
        if n==0: return
        for i in range(n):
            u = i/n
            frac = u*u*(3-2*u)
            d.qpos[:2] = base+delta*frac
            d.qvel[:2] = delta*(6*u*(1-u)/(STEP*n))
            d.ctrl[:] = prev+(goal-prev)*frac
            mj.mj_step(m,d)
            step += 1
            if not np.all(np.isfinite(d.qpos)) or abs(step*STEP-d.time)>1e-5:
                raise ValueError('Invalid simulation')
            actual = d.qpos[2:14]
            for j in np.flatnonzero((actual < lo-.002) | (actual > hi+.002)):
                contacts.add('joint_limit '+JOINTS[j])
            touch = [set(),set()]
            supported = [False,False]
            placed = [False,False]
            for c in d.contact:
                if c.dist>0: continue
                a,b = map(int,c.geom)
                if b in ids and (a not in ids or b==ids[1]): a,b=b,a
                if a in ids:
                    idx = ids.index(a)
                    body = int(m.geom_bodyid[b])
                    if body in fingers[idx] and idx not in released and (idx in carrying or (idx==k and phase in ('descend','close','lift','open','retreat'))):
                        touch[idx].add(body)
                        continue
                    if b==dest[idx] and (idx in released or (idx==k and phase in ('lower','open','retreat','settle'))):
                        placed[idx]=supported[idx]=True
                        continue
                    if b==[floor,stand][idx] and idx not in carrying and idx not in released and not (idx==k and phase in ('lower','open','retreat','settle')):
                        supported[idx]=True
                        continue
                if floor in (a,b) and any(names[x].startswith('wheel') for x in (a,b)):
                    continue
                contacts.add(phase+' '+names[a]+'/'+names[b])
            held = [touch[j]==fingers[j] and not supported[j] for j in range(2)]
            if all(held): overlap+=1
            for j in range(2):
                if held[j]:
                    stats[j]['lift_m']=max(stats[j]['lift_m'], float(positions[j,2]-boxes[j].center[2]))
                if j in carrying and not held[j] and not (k==j and phase=='lower' and placed[j]):
                    stats[j]['lost_steps']+=1
                if j in released:
                    stable = (placed[j] and not touch[j] and np.linalg.norm(velocity[j])<.02
                              and np.linalg.norm(positions[j,:2]-goals[j])<.02
                              and abs(positions[j,2]-FLOOR_Z-boxes[j].size[2]/2-height[j])<.003
                              and d.geom(ids[j]).xmat[8]>.995)
                    stats[j]['stable_steps'] = stats[j]['stable_steps']+1 if stable else 0
                    if not placed[j] and j!=k: contacts.add('lost_support '+ARMS[j])
            if step%10==1:
                rows.append(dict(t=round(d.time,4),segment=segment,target=k,arm=ARMS[k],phase=phase,base_xy_m=d.qpos[:2].tolist(),
                     q=actual.tolist(),action=d.ctrl.tolist(),tcp_m=[d.site(x).xpos.tolist() for x in ('left_tcp','tcp')],
                     objects=positions.tolist(),finger_contacts=list(map(len,touch)),supported=supported,placed=placed))
        d.qpos[:2]=end
        d.qvel[:2]=0
        d.ctrl[:]=goal
        if verbose:
            print(k,phase, end.round(3), positions[:,:3].round(4).ravel(),list(map(len,touch)),sorted(contacts)[:4],
                 [s['lost_steps'] for s in stats],flush=True)
    move(0,'entry',end=[-1.25,0])
    for k in range(2):
        offset = [[.130,.312],[.08816,-.32347]][k]
        point = boxes[k].center[:2]-np.array([offset[1],-offset[0]])
        if k==0:
            move(k,'dock',end=[-1.25,point[1]])
        else:
            lane=max(.33,boxes[0].center[1]+.13)
            move(k,'dock',end=[d.qpos[0],lane])
            move(k,'dock',end=[point[0],lane])
        move(k,'dock',end=point)
        move(k,'stop',.35)
        low = left(-.215,.062) if k==0 else pose(-.06,1.68,.02)
        close = [.36,.87][k]
        move(k,'descend',.8,q=low)
        move(k,'close',.9,q=np.r_[low[:5],close])
        move(k,'lift',.8,q=np.r_[park[k][:5],close])
        carrying.add(k)
        move(k,'hold',.55)
    for k in range(2):
        close = [.36,.87][k]
        high = left(.66,.21) if k==0 else pose(.66,1.61,.21)
        land = (left(.405) if k==0 else pose(.57,1.61,.15)) if stacking else (left(-.215,.062) if k==0 else pose(-.22,1.69,.035))
        offset = ([[.123,.3575],[.066,-.3825]] if stacking else [[.130,.312],[.095,-.306]])[k]
        move(k,'raise_clear',.85,q=np.r_[high[:5],close])
        point=goals[k]-np.array([offset[1],-offset[0]])
        for corner in [[d.qpos[0],-.98],[point[0],-.98]]:
            move(k,'carry',end=corner)
        move(k,'carry',end=point)
        move(k,'lower',.8,q=np.r_[land[:5],close])
        carrying.remove(k)
        move(k,'open',.9,q=land)
        move(k,'retreat',.8,q=high)
        released.add(k)
        move(k,'settle',2. if k==1 else .85)
        if stats[k]['stable_steps']<250:
            contacts.add('not_settled '+ARMS[k])
    for k,s in enumerate(stats):
        pt=positions[k,:3]
        s.update(final_xy_m=pt[:2].tolist(),error_m=float(np.linalg.norm(pt[:2]-goals[k])),
                 bottom_m=float(pt[2]-boxes[k].size[2]/2-FLOOR_Z))
        s['passed']=bool(s['lift_m']>.025 and not s['lost_steps'] and s['stable_steps']>=250 and s['error_m']<.02)
    offset=float(np.linalg.norm(positions[0,:2]-positions[1,:2]))
    return dict(task_success=not contacts and all(s['passed'] for s in stats) and overlap>=250
                and (not stacking or offset<.01),placements=stats,dual_hold_s=overlap*STEP,
                unexpected_contacts=sorted(contacts),route_length_m=distance,steps=step,
                placement='stack' if stacking else 'side_by_side',center_distance_m=offset),rows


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
                   kinematics='Prescribed XY base, fixed yaw, two dynamic arms and free objects',
                   minimum_settle_s=.5, minimum_dual_hold_s=.5, position_tolerance_m=.02)
    save(out/'mission.json', mission)
    (out/'observations.json').write_text(json.dumps(rows,separators=(',',':'),allow_nan=False),encoding='utf8')
    frames = 0
    if args.no_video:
        save(out/'trajectory.json',[dict(t=r['t'],measured_rad=r['q'][1]) for r in rows])
    else:
        from replay import render_pair
        frames = render_pair(out,build_dual(args.model_dir,boxes,goals,True)[0],rows)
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
