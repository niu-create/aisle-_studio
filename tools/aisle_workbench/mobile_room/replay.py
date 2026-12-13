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
    m,_=recipe(model_dir,scene,'right')
    d=mj.MjData(m)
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
            cam.lookat[:]=[.18,-.21,.24]
            cam.elevation=-16
            cam.distance=.85
        else:
            cam.lookat[:]=[*(A@(np.array([x,y])-dock[:2])),.20]
            cam.elevation=-24
            cam.distance=2.4
        renderer.update_scene(d,camera=cam)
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
    try:
        font=ImageFont.truetype('msyh.ttc',21)
    except OSError:
        font=ImageFont.load_default()
    folder=out/'camera'
    folder.mkdir()
    count=0
    movie=cv2.VideoWriter(str(out/'simulation.mp4'),cv2.VideoWriter_fourcc(*'mp4v'),20,(1152,432))
    wrist=cv2.VideoCapture(str(out/'grasp/simulation.mp4'))
    def emit(image,phase,second=None):
        nonlocal count
        canvas=Image.new('RGB',(1152,432),'#111517')
        draw=ImageDraw.Draw(canvas)
        draw.text((12,6),'Nano · '+labels.get(phase,phase),font=font)
        draw.text((590,6),'腕部相机 · 同步仿真 RGB' if second is not None else '导航 ×2',font=font)
        canvas.paste(image,(0,40))
        if second is not None:
            canvas.paste(second.resize((576,384),Image.Resampling.BILINEAR),(576,40))
        rgb=cv2.cvtColor(np.asarray(canvas),cv2.COLOR_RGB2BGR)
        movie.write(rgb)
        ok,data=cv2.imencode('.jpg',rgb,[cv2.IMWRITE_JPEG_QUALITY,85])
        if not ok:
            raise IOError('回放帧编码失败')
        (folder/f'{count:05d}.jpg').write_bytes(data.tobytes())
        count+=1
    try:
        if not movie.isOpened() or not wrist.isOpened():
            raise IOError('无法打开回放编码器或腕部录像')
        with mj.Renderer(m,height=384,width=1152) as wide,mj.Renderer(m,height=384,width=576) as close:
            for row in nav[::2]:
                emit(frame(wide,row['pose'],samples[0],False),row['phase'])
            for record in wrists:
                ok,view=wrist.read()
                if not ok:
                    raise IOError('腕部录像不完整')
                sample=samples[int(np.argmin(abs(q_times-record['t'])))]
                outer=frame(close,dock,sample,True)
                inner=Image.fromarray(cv2.cvtColor(view,cv2.COLOR_BGR2RGB))
                for _ in range(2):
                    emit(outer,sample['phase'],inner)
    finally:
        movie.release()
        wrist.release()
    return count
