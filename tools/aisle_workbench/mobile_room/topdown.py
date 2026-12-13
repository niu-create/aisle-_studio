import numpy as np
from scipy.optimize import least_squares
import full_transfer as ft

def topdown(m,p,tilt,roll,base_z=.1657):
 angle=np.radians(tilt);v=np.array([-np.sin(angle),0,np.cos(angle)]);d=ft.mj.MjData(m)
 def solve(xyz,seed,w=.24):
  def err(q):
   d.qpos[:5]=q;ft.mj.mj_kinematics(m,d);tcp=d.site('tcp')
   return np.r_[tcp.xpos-xyz,w*(tcp.xmat.reshape(3,3)[:,2]-v),.001*(q[4]-roll)]
  l,h=m.jnt_range[:5].T;r=least_squares(err,np.clip(seed,l+1e-9,h-1e-9),bounds=(l,h),max_nfev=70)
  if np.linalg.norm(err(r.x)[:3])>.003:raise ValueError('ik '+str(np.round(xyz,3)))
  return r.x
 seed=np.array([.12,1.45,-1.65,1.45,roll]);gp=solve(p+[0,0,.019],seed)
 hover=solve(p+[0,0,.084],gp)
 initial=p.copy();initial[0]-=.12;initial[2]=base_z
 try:start=solve(initial,hover,.008)
 except ValueError:start=solve(initial,np.array([.2,-1,1.1,.6,roll]),.00001)
 high=initial.copy();high[2]=p[2]+.063
 mid=solve(high,hover,.05)
 def q(x,j):return np.r_[x,j]
 o=-.25;c=.86
 return [('start',q(start,o),.3),('align',q(mid,o),1.25),('align',q(hover,o),1.25),('approach',q(hover,o),.4),('descend',q(gp,o),.8),('close',q(gp,c),.85),('lift',q(hover,c),.8),('hold',q(hover,c),1.)]
