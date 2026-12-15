"""Studio two-stop room demo. Prescribed planar base, servo arm and free rigid bodies."""
import json
import hashlib
from types import SimpleNamespace
import xml.etree.ElementTree as ET
import numpy as np

from full_transfer import recipe, mj, STEP, vector, NAMES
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


def build(folder,boxes,goals,visual=False,dual=False,bin_task=False):
    w,b = boxes[:2]
    scene = SimpleNamespace(pick=w.center, place=None, edge=w.size[2], size=w.size, mass=w.mass,
                            color=w.color, cube_yaw=0, friction=w.friction, fixed=boxes[2:])
    def configure(world,base):
        if bin_task:
            # A rigid round proxy with rolling friction for the crumpled paper.
            world.find(".//geom[@name='cube']").attrib.update(
                type='sphere', size='.0225', condim='6', friction='1.2 .005 .003')
        for i, axis in enumerate(('1 0 0','0 1 0')):
            ET.SubElement(base,'joint',name=f'base{i}',type='slide',axis=axis,armature='1000')
        body=ET.SubElement(world,'body',name='black',pos=vector(b.center))
        ET.SubElement(body,'freejoint',name='black_free')
        ET.SubElement(body,'geom',type='box',name='black',size=vector(b.size/2),mass=str(b.mass),
                      friction=vector([b.friction,.005,.0001]),rgba=vector([*b.color,1]))
        for xy in goals if len(boxes)==8 else []:
            ET.SubElement(world,'site',type='box',size='.042 .042 .0002',
                          pos=vector([*xy,FLOOR_Z+.0002]),rgba='.14 .63 .48 .8')
    m,limits=recipe(folder,scene,configure_world=configure,replay_visuals=visual,dual=dual)
    m.opt.cone=mj.mjtCone.mjCONE_ELLIPTIC
    m.opt.impratio=10
    m.opt.noslip_iterations=3
    actuated = [m.actuator(i).name for i in range(m.nu)]
    return m,np.array([float(limits[n].get('velocity')) for n in actuated])


def pose(b=.34,c=1.61,tilt=0,j=-.28):
    return np.array([-1.28,b,c,np.pi/2-b-c+tilt,.29,j])


def simulate(folder,boxes,start,goals,verbose=False,*,bin_steps=None):
    bin_task = bin_steps is not None
    m,speeds=build(folder,boxes,goals,bin_task=bin_task)
    d=mj.MjData(m)
    d.qpos[:2]=start
    d.qpos[2:8]=d.ctrl[:]=pose()
    fingers={m.body('right_finger_'+f).id for f in 'ab'}
    cubes=[m.geom(name).id for name in ['cube','black']]
    floor=m.geom('floor').id
    stand=m.geom('stand').id
    stacking=len(boxes)==9
    platform=m.geom('platform').id if stacking else None
    heights=[float(boxes[8].size[2]),float(boxes[8].size[2]+boxes[0].size[2])] if stacking else [0.,0.]
    if bin_task:
        heights = [.004,.004]
        bin_floor = m.geom('bin_floor').id
    names=[m.geom(i).name or m.body(m.geom_bodyid[i]).name for i in range(m.ngeom)]
    rows=[]
    contacts=set()
    stats=[]
    dist=0.
    step=0
    def move(phase,seconds=0.,end=None,q=None):
        nonlocal dist,step
        base=d.qpos[:2].copy()
        end=base if end is None else np.asarray(end)
        delta=end-base
        length=np.linalg.norm(delta)
        dist+=float(length)
        prev=d.ctrl.copy()
        q=prev if q is None else q
        lo,hi=m.jnt_range[2:8].T
        if np.any(q<lo) or np.any(q>hi):
            raise ValueError('joint target outside range')
        n=int(np.ceil(max(seconds,1.51*length/.38,max(1.51*abs(q-prev)/speeds))/STEP))
        for i in range(n):
            u=i/n
            scale=u*u*(3-2*u)
            d.qpos[:2]=base+delta*scale
            d.qvel[:2]=delta*(6*u*(1-u)/(STEP*n))
            d.ctrl[:]=prev+(q-prev)*scale
            mj.mj_step(m,d)
            step+=1
            if not np.all(np.isfinite(d.qpos)):
                raise ValueError('invalid simulation')
            if np.any(d.qpos[2:8]<lo-.002) or np.any(d.qpos[2:8]>hi+.002):
                contacts.add('joint_limit_'+phase)
            touching=set()
            supported=False
            on_platform=on_white=False
            for c in d.contact:
                if c.dist>0: continue
                g,h=map(int,c.geom)
                if h in cubes: g,h=h,g
                if g in cubes:
                    if g==cubes[k] and m.geom_bodyid[h] in fingers:
                        touching.add(int(m.geom_bodyid[h]))
                        continue
                    if bin_task and g==cubes[0] and names[h]=='paper_stand':
                        if k==0: supported=True
                        continue
                    if bin_task and h==bin_floor:
                        if g==cubes[k]: supported=True
                        continue
                    if stacking and g==cubes[0] and h==platform:
                        on_platform=True
                        if k==0: supported=True
                        continue
                    if stacking and h in cubes and k==1 and phase in ('lower','open','retreat','settle'):
                        on_white=supported=True
                        continue
                    if (h==floor and (not stacking or (g==cubes[0] and k==0 and phase in ('entry','dock','stop','descend','close','lift')))) or (g==cubes[1] and h==stand):
                        if g==cubes[k]: supported=True
                        continue
                if floor in (g,h) and any(names[x].startswith('wheel') for x in (g,h)):
                    continue
                contacts.add(phase+' '+names[g]+'/'+names[h])
            xyz=d.qpos[8+k*7:11+k*7]
            held=touching==fingers and not supported
            if held:
                stat['lift_m']=max(stat['lift_m'],float(xyz[2]-boxes[k].center[2]))
            if phase=='carry' and not held:
                stat['lost_steps']+=1
            if phase=='settle':
                stable=(not touching and supported and np.linalg.norm(xyz[:2]-goals[k])<.02
                        and np.linalg.norm(d.qvel[8+k*6:14+k*6])<.02)
                if stacking:
                    stable=stable and on_platform and (k==0 or on_white)
                    if k==1:
                        stable=stable and np.linalg.norm(d.qpos[15:17]-d.qpos[8:10])<.010
                    for idx in range(k+1):
                        pt=d.qpos[8+idx*7:11+idx*7]
                        stable=(stable and abs(pt[2]-FLOOR_Z-boxes[idx].size[2]/2-heights[idx])<.003
                                and np.linalg.norm(d.qvel[8+idx*6:14+idx*6])<.02 and d.geom(cubes[idx]).xmat[8]>.995)
                stat['stable_steps']=stat['stable_steps']+1 if stable else 0
            if step%10==1:
                rows.append(dict(t=round(d.time,4),target=k,phase=phase,base_xy_m=d.qpos[:2].tolist(),
                                 q=d.qpos[2:8].tolist(),action=d.ctrl.tolist(),tcp_m=d.site('tcp').xpos.tolist(),
                                 objects=d.qpos[8:].reshape(2,7).tolist(),finger_contacts=len(touching),
                                 supported=supported))
                if stacking:
                    rows[-1].update(white_on_platform=on_platform,black_on_white=on_white)
        d.qpos[:2]=end
        d.qvel[:2]=0
        d.ctrl[:]=q
        if verbose: print(k,phase,d.qpos[:2].round(3),xyz.round(5),contacts,stat['lost_steps'],flush=True)

    targets = (0, 1) if not bin_task else tuple({"white_paper_ball":0, "black_block":1}[name] for name, _ in bin_steps)
    for k in targets:
        stat=dict(name=NAMES_SCENE[k],goal_xy_m=goals[k].tolist(),lift_m=0.,lost_steps=0,stable_steps=0)
        stats.append(stat)
        if k==0:
            move('entry',end=[-1.25,0])
        else:
            move('transit',end=[-.32,.11])
            if stacking or bin_task: move('reset',.75,q=pose())
        offset=[[.10928,-.30636],[.08816,-.32347]][k]
        if bin_task and k==0:
            offset=[.095,-.32347]
        move('dock',end=boxes[k].center[:2]-offset)
        move('stop',.35)
        low=pose(-.22,1.69,.035) if k==0 else pose(-.06,1.68,.02)
        close=[.36,.87][k]
        if bin_task and k==0:
            stat['name']='白色纸团'
            low=pose(-.09,1.68,.035)
            close=.55
        move('descend',.8,q=low)
        move('close',.9,q=np.r_[low[:5],close])
        move('lift',.8,q=pose(j=close))
        move('hold',.4)
        if stacking or bin_task:
            high=pose(.66,1.61,.21)
            land=pose(.405,1.61,.0) if k==0 else pose(.57,1.61,.15)
            # Offsets of the held object's centre from the base at release.
            offset=[[.096,-.3452],[.071,-.3817]][k]
            move('raise_clear',.85,q=np.r_[high[:5],close])
        else:
            high=pose()
            land=pose(-.22,1.69,.035)
            offset=[[.109,-.306],[.095,-.306]][k]
        if bin_task:
            # Release above the rim. Measure the held object's offset before travelling.
            offset=d.qpos[8+k*7:10+k*7].copy()-d.qpos[:2]
            land=high
        move('carry',end=[-.30,.39] if k==0 else [-.31,.11])
        move('carry',end=goals[k]-offset)
        move('lower',.8,q=np.r_[land[:5],close])
        move('open',.9,q=land)
        move('retreat',.8,q=high)
        move('settle',2.0 if stacking and k==1 else .85)
        if bin_task and (contacts or stat['stable_steps']<250 or stat['lost_steps'] or stat['lift_m']<=.025):
            break
    for k,stat in enumerate(stats):
        xyz=d.qpos[8+k*7:11+k*7]
        stat.update(final_xy_m=xyz[:2].tolist(),error_m=float(np.linalg.norm(xyz[:2]-goals[k])),
                    bottom_m=float(xyz[2]-boxes[k].size[2]/2-FLOOR_Z))
        if bin_task:
            half_extent = boxes[k].size/2 if k==0 else abs(d.geom(cubes[k]).xmat.reshape(3,3)) @ (boxes[k].size/2)
            inside = np.abs(xyz[:2]-boxes[8].center[:2])+half_extent[:2] < boxes[8].size[:2]/2-.004
            stat['inside']=bool(inside.all() and xyz[2]+half_extent[2] < FLOOR_Z+.085
                                and np.linalg.norm(d.qvel[8+k*6:14+k*6]) < .02)
        stat['passed']=bool(stat.get('inside',True) and stat['lift_m']>.025 and not stat['lost_steps'] and stat['stable_steps']>=250
                            and stat['error_m']<.02 and abs(stat['bottom_m']-heights[k])<.003)
    details={}
    if stacking:
        details.update(stack_offset_m=float(np.linalg.norm(d.qpos[15:17]-d.qpos[8:10])),
                       stack_stable_s=stats[1]['stable_steps']*STEP,
                       support_chain=['放置台',WHITE,BLACK])
    return dict(**details,task_success=len(stats)==2 and not contacts and all(s['passed'] for s in stats),placements=stats,
                unexpected_contacts=sorted(contacts),route_length_m=dist,steps=step),rows

def run_pair(args, doc, save):
    out=args.out
    boxes,start,goals=layout(doc)
    result,rows=simulate(args.model_dir,boxes,start,goals)
    digest=hashlib.sha256(args.scene.read_bytes()).hexdigest()
    mission=dict(input_sha256=digest,start_xy_m=start.tolist(),
         origin="Studio room centre, +X inward, +Y left, nominal outer walls",
         targets=[WHITE,BLACK],goals_xy_m=[v.tolist() for v in goals],
         kinematics="prescribed planar translation, fixed yaw, dynamic arm and two free bodies",
         joint_names=NAMES,step_s=STEP,position_tolerance_m=.02,minimum_settle_s=.50)
    if len(boxes)==9:
        mission.update(surfaces=['放置台',WHITE],max_stack_offset_m=.010)
    save(out/'mission.json',mission)
    (out/'observations.json').write_text(json.dumps(rows,separators=(',',':')),encoding='utf8')
    frames=0
    if args.no_video:
        save(out/'trajectory.json',[dict(t=r['t'],measured_rad=r['q'][1]) for r in rows])
    else:
        from replay import render_pair
        frames=render_pair(out,build(args.model_dir,boxes,goals,True)[0],rows)
    result.update(kind='nano-room-mobile-pick',task_mode='stack_transfer' if len(boxes)==9 else 'pair_transfer',robot='Nano',arm='right',
                  source_scene=doc['scene']['id'],revision=doc['scene']['revision'],source_sha256=digest,
                  frames=len(rows),video_frames=frames,video_fps=20,video_trace=bool(frames),
                  graph_joint=NAMES[1],simulation_only=True)
    save(out/'result.json',result)
    return result['task_success']
