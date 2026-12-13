import numpy as np
from scipy.spatial import ConvexHull
from navigation import rot
from topdown import topdown, ft

def rectangle(xy,sz,yaw=0.):
    return (np.asarray(xy)+np.array([[-1,-1],[1,-1],[1,1],[-1,1]])*(np.asarray(sz)/2)@rot(yaw).T).astype('float32')
def polys(scene, model_dir, tilt, roll):
    model,_=ft.recipe(model_dir,scene,'right')
    d=ft.mj.MjData(model);d.qpos[:6]=topdown(model,scene.pick,tilt,roll)[0][1];ft.mj.mj_forward(model,d)
    groups=[]
    for i in range(model.ngeom):
        if model.geom_type[i]!=ft.mj.mjtGeom.mjGEOM_MESH:continue
        mesh=model.mesh(int(model.geom_dataid[i]));start=mesh.vertadr[0]
        verts=model.mesh_vert[start:start+mesh.vertnum[0]]@d.geom_xmat[i].reshape(3,3).T+d.geom_xpos[i]
        xy=verts[:,:2]
        groups.append((xy[ConvexHull(xy).vertices],verts[:,2].min()+.0343,verts[:,2].max()+.0343))
    chassis=model.geom("measured_chassis")
    half=model.geom_size[chassis.id]
    assert np.allclose(half[:2],[.19,.19])
    groups.append((rectangle([0,0],2*half[:2]),.0343,.0343+2*half[2]))
    return groups
