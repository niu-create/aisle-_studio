"""Batch the same height-banded convex projection tests over all navigation poses."""
import math
import numpy as np
from scipy.spatial import ConvexHull

def check(rows,groups,barriers,room):
    pos=np.array([r['pose'] for r in rows]);c=np.cos(pos[:,2]);s=np.sin(pos[:,2])
    hull=np.vstack([g[0] for g in groups]);hull=hull[ConvexHull(hull).vertices]
    wx=pos[:,0,None]+c[:,None]*hull[:,0]-s[:,None]*hull[:,1]
    wy=pos[:,1,None]+s[:,None]*hull[:,0]+c[:,None]*hull[:,1]
    # Left wall covers y=-1.4..0.4, door continues to the upper left corner.
    left=np.maximum(wx.min(1),wy.min(1)-(room[1]/2-1.))
    wall=float(np.min([left,room[0]-wx.max(1),room[1]/2-wy.max(1),wy.min(1)+room[1]/2]))
    if wall<.005:raise ValueError('wall clearance below 5 mm')
    mindist=10.
    for poly,zmin,zmax in barriers:
        dx=poly[None,:,0]-pos[:,0,None];dy=poly[None,:,1]-pos[:,1,None]
        local=np.stack((dx*c[:,None]+dy*s[:,None],dy*c[:,None]-dx*s[:,None]),axis=2)
        low=local.min(1);high=local.max(1)
        for g,lo,hi in groups:
            if hi<zmin-.005 or lo>zmax+.005:continue
            fast=np.maximum(low-g.max(0),g.min(0)-high).max(1)
            sel=fast<=.02
            if (~sel).any():mindist=min(mindist,float(fast[~sel].min()))
            if not sel.any():continue
            p=local[sel]
            ed=np.roll(g,-1,axis=0)-g
            ed=ed[np.linalg.norm(ed,axis=1)>1e-8]
            axis=ed[:,[1,0]]/np.linalg.norm(ed,axis=1)[:,None];axis[:,0]*=-1
            a=g@axis.T;b=p@axis.T
            sep=np.maximum(a.min(0)-b.max(1),b.min(1)-a.max(0)).max(1)
            # Rectangle edges supply the second set of separating axes.
            side=p[:,:2]-p[:,1:3]
            v=side[:,:,[1,0]]/np.linalg.norm(side,axis=2)[:,:,None];v[:,:,0]*=-1
            a=g@v.transpose(0,2,1);b=p@v.transpose(0,2,1)
            sep=np.maximum(sep,np.maximum(a.min(1)-b.max(1),b.min(1)-a.max(1)).max(1))
            mindist=min(mindist,float(sep.min()))
            if mindist<.005:raise ValueError('robot/prop separation below 5 mm')
    return dict(min_wall_clearance_m=wall,min_prop_separation_lower_bound_m=mindist,poses_checked=len(rows),method='50 ms height-banded hulls, upper-left open doorway')

