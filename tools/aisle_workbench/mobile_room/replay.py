from contextlib import contextmanager
"""Evidence frames and MP4 share the same stationary camera azimuth and timestamps."""
import json
from pathlib import Path
import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from full_transfer import recipe, mj
from navigation import rot

def render_video(out, model_dir, scene, room, dock, nav):
    samples=json.loads((out/'grasp/observations.json').read_bytes())
    wrists=json.loads((out/'grasp/frames.json').read_bytes())
    m,_=recipe(model_dir,scene,'right',replay_visuals=True)
    d=mj.MjData(m)
    m.vis.headlight.ambient[:]=.50
    m.vis.headlight.diffuse[:]=.56
    m.vis.headlight.specular[:]=.12
    m.vis.global_.offwidth=1152
    m.vis.global_.offheight=400
    robot={i for i in range(m.ngeom) if m.geom_type[i]==mj.mjtGeom.mjGEOM_MESH or m.geom(i).name=='measured_chassis'}
    floor=m.geom('floor').id
    walls={m.geom(b.name).id for b in scene.fixed if b.name.startswith('room_wall_')}
    A=rot(-dock[2])
    q_times=np.array([s['t'] for s in samples])
    def frame(renderer,pose,sample,grasp):
        x,y,heading=pose
        d.qpos[:6]=sample['q']
        d.qpos[6:9]=sample['cube_m']
        d.qpos[9:13]=sample['cube_quat_wxyz']
        mj.mj_forward(m,d)
        cam=mj.MjvCamera()
        cam.azimuth=142
        if grasp:
            cam.lookat[:]=[.20,-.23,.285]
            cam.elevation=-16
            cam.distance=.91
        else:
            cam.lookat[:]=[*(A@(np.array([x,y])-dock[:2])),.20]
            cam.elevation=-24
            cam.distance=2.02
        renderer.update_scene(d,camera=cam)
        # The Nano display and cover include single-sided surfaces.
        renderer.scene.flags[mj.mjtRndFlag.mjRND_CULL_FACE]=0
        orient=np.eye(3)
        orient[:2,:2]=rot(heading-dock[2])
        shift=np.r_[A@(np.array([x,y])-dock[:2]),0.]
        for g in renderer.scene.geoms[:renderer.scene.ngeom]:
            if int(g.objtype)!=int(mj.mjtObj.mjOBJ_GEOM):
                continue
            if g.objid==floor:
                g.type=mj.mjtGeom.mjGEOM_BOX
                g.size[:]=[room[0]/2+.10,room[1]/2+.10,.022]
                g.pos[:]=[*(A@(np.array([room[0]/2,0])-dock[:2])),-.0343-.022]
                world=np.eye(3)
                world[:2,:2]=A
                g.mat[:]=world
                g.rgba[:3]=[.26,.29,.31]
            elif g.objid in walls:
                h=.035 if grasp else .18
                g.size[2]=.5*h
                g.pos[2]=-.0343+h/2
            elif not grasp and g.objid in robot:
                g.pos[:]=orient@g.pos+shift
                g.mat[:]=orient@g.mat
        return Image.fromarray(renderer.render().copy())

    labels=dict(start='起步',entry='进入房间',transit='前往工位',align='对正',dock='停靠',
                stopped='停车',approach='俯抓对正',descend='下降',close='闭爪',lift='提起',hold='保持')
    wrist=cv2.VideoCapture(str(out/'grasp/simulation.mp4'))
    try:
        if not wrist.isOpened() or not wrists:
            raise IOError('无法打开腕部录像')
        with recorder(out,labels) as emit, mj.Renderer(m,height=384,width=1152) as wide,mj.Renderer(m,height=384,width=576) as close:
            if len(nav)>1:
                for row in nav[:-1:2]:
                    emit(frame(wide,row['pose'],samples[0],False),row['phase'],row['t'])
                emit(frame(wide,nav[-1]['pose'],samples[0],False),'stopped',nav[-1]['t'])
            for record in wrists:
                ok,view=wrist.read()
                if not ok:
                    raise IOError('腕部录像不完整')
                sample=samples[int(np.argmin(abs(q_times-record['t'])))]
                outer=frame(close,dock,sample,True)
                inner=Image.fromarray(cv2.cvtColor(view,cv2.COLOR_BGR2RGB))
                for _ in range(2):
                    emit(outer,sample['phase'],nav[-1]['t']+record['t'],inner)
    finally:
        wrist.release()
    return len(list((out/'camera').glob('*.jpg')))


@contextmanager
def recorder(out,labels):
    try:
        font=ImageFont.truetype('msyh.ttc',21)
    except OSError:
        font=ImageFont.load_default()
    folder=out/'camera'
    folder.mkdir()
    count=0
    movie=cv2.VideoWriter(str(out/'simulation.mp4'),cv2.VideoWriter_fourcc(*'mp4v'),20,(1152,432))
    def emit(image,phase,t,second=None):
        nonlocal count
        canvas=Image.new('RGB',(1152,432),'#111517')
        draw=ImageDraw.Draw(canvas)
        title=labels.get(phase,phase)
        if second is not None:
            title={'start':'准备抓取','align':'抬高并对正'}.get(phase,title)
        draw.text((12,6),'Nano 整机 · '+title,font=font)
        draw.text((590,6),'腕部相机 · 同步仿真 RGB' if second is not None else '导航 ×2',font=font)
        draw.text((965,6),f'仿真 {t:.1f} 秒',font=font)
        canvas.paste(image,(0,40))
        if second is not None:
            canvas.paste(second.resize((576,384),Image.Resampling.BILINEAR),(576,40))
        rgb=cv2.cvtColor(np.asarray(canvas),cv2.COLOR_RGB2BGR)
        if count % 4 == 0 or phase == 'stopped':
            # Same pixels as the evidence movie. A viewer holding an old
            # preview on Windows must never abort a simulation.
            try:
                tmp=out/'preview.rgb.tmp'
                tmp.write_bytes((count+1).to_bytes(4,'big')+canvas.tobytes())
                tmp.replace(out/'preview.rgb')
            except OSError:
                pass
        movie.write(rgb)
        ok,data=cv2.imencode('.jpg',rgb,[cv2.IMWRITE_JPEG_QUALITY,85])
        if not ok:
            raise IOError('回放帧编码失败')
        (folder/f'{count:05d}.jpg').write_bytes(data.tobytes())
        count+=1
    try:
        if not movie.isOpened():
            raise IOError('无法打开视频编码器')
        yield emit
    finally:
        movie.release()
    # Do not publish successful evidence if the encoded movie lost any frames.
    check=cv2.VideoCapture(str(out/'simulation.mp4'))
    try:
        if not check.isOpened() or not count or int(check.get(cv2.CAP_PROP_FRAME_COUNT))!=count:
            raise IOError('整机回放不完整')
    finally:
        check.release()


def render_pair(out,m,rows):
    """Replay measured free-body poses, including the first object during the second trip."""
    d=mj.MjData(m)
    m.vis.headlight.ambient[:]=.56
    m.vis.headlight.diffuse[:]=.52
    m.vis.headlight.specular[:]=.12
    m.vis.global_.offwidth=1152
    m.vis.global_.offheight=400
    stacking=any(m.geom(i).name=='platform' for i in range(m.ngeom))
    walls={m.geom(i).id for i in range(m.ngeom) if m.geom(i).name.startswith('wall')}
    floor=m.geom('floor').id
    labels=dict(entry='从门口出发',transit='前往小箱子',dock='接近物块',stop='停靠',
                descend='下降',close='闭爪',lift='提起',hold='确认提起',carry='搬运',
                lower='降低',open='松爪',retreat='撤离',settle='落稳',
                raise_clear='抬高避让',reset='准备取黑块')
    # The virtual optical centre is inside the CAD housing. Suppress only
    # its own shell for this view, retaining fingers, targets and floor.
    external=mj.MjvOption()
    external.geomgroup[5]=1
    wrist_options=mj.MjvOption()
    wrist_options.geomgroup[5]=0
    for i in range(m.ngeom):
        if m.geom(i).name.startswith(('visual_right_wrist','visual_left_wrist')):
            m.geom_group[i]=5
    def frame(renderer,camera):
        if isinstance(camera,str) and camera.endswith('wrist_top'):
            renderer.update_scene(d,camera=camera,scene_option=wrist_options)
        else:
            renderer.update_scene(d,camera=camera,scene_option=external)
        renderer.scene.flags[mj.mjtRndFlag.mjRND_CULL_FACE]=0
        for g in renderer.scene.geoms[:renderer.scene.ngeom]:
            if int(g.objtype)!=int(mj.mjtObj.mjOBJ_GEOM):
                continue
            if g.objid==floor:
                g.type=mj.mjtGeom.mjGEOM_BOX
                g.size[:]=[2.,1.5,.01]
                g.pos[:]=[0,0,-.0443]
            elif g.objid in walls:
                g.size[2]=.05
                g.pos[2]=.0157
        return Image.fromarray(renderer.render().copy())
    with recorder(out,labels) as emit, mj.Renderer(m,height=384,width=1152) as wide, mj.Renderer(m,height=384,width=576) as close:
        for row in rows[::5]:
            xy=np.array(row['base_xy_m'])
            d.qpos[:2]=xy
            end=2+len(row['q'])
            d.qpos[2:end]=row['q']
            d.qpos[end:]=np.ravel(row['objects'])
            mj.mj_forward(m,d)
            cam=mj.MjvCamera()
            cam.azimuth=114
            drive=row['phase'] in ('entry','transit','dock','carry')
            if drive:
                cam.lookat[:]=[*(xy*.72),.12]
                cam.elevation=-36
                cam.distance=2.12
                if end==14 and row['phase']=='carry':
                    cam.lookat[:]=[*xy,.18]
                    cam.azimuth=100
                    cam.distance=1.25
                outer=frame(wide,cam)
                wrist=None
            else:
                cam.lookat[:]=[*(xy+[.085,-.29]),.115]
                cam.elevation=-18
                cam.distance=.66
                if stacking and row['phase'] in ('lower','open','retreat','settle'):
                    cam.lookat[:]=[*(xy+[.085,-.36]),.125]
                    cam.elevation=-12
                    cam.distance=.48
                if end==14:
                    cam.lookat[:]=np.array(row['objects'][row['target']][:3])+[0,0,.06]
                    cam.azimuth=108 if row['target']==0 else 72
                    cam.distance=.93
                    cam.elevation=-23
                outer=frame(close,cam)
                wrist=frame(close,'left_wrist_top' if row.get('arm')=='left' else 'wrist_top')
            for _ in range(1 if drive else 2):
                emit(outer,({'left':'左臂 · ','right':'右臂 · '}.get(row.get('arm'),''))+('白块' if row['target']==0 else '黑块')+' · '+labels[row['phase']],row['t'],wrist)
    return len(list((out/'camera').glob('*.jpg')))
