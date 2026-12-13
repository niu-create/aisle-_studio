"""Room-frame route planner and a planar closed-loop velocity simulation (metres/radians)."""
import heapq
import math
from itertools import count
import numpy as np

def rot(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c,-s],[s,c]])

def wrap(a):
    return math.atan2(math.sin(a),math.cos(a))

def segment_box_gap(a,b,rect):
    # Conservative line test against an inflated axis-aligned box (Liang-Barsky).
    center=np.array(rect[:2]); half=np.array(rect[2:])/2
    v=b-a; low, high=0.,1.
    for axis in range(2):
        lower,upper=center[axis]-half[axis],center[axis]+half[axis]
        if abs(v[axis])<1e-10:
            if a[axis]<lower or a[axis]>upper:return True
        else:
            i,j=sorted(((lower-a[axis])/v[axis],(upper-a[axis])/v[axis]))
            low,high=max(low,i),min(high,j)
            if high<low:return True
    return False

def plan(start,goal,room,obstacles,box,margin=.48,step=.1):
    start,goal=np.array(start,float),np.array(goal,float)
    bounds=np.array([[margin,-room[1]/2+margin],[room[0]-margin,room[1]/2-margin]])
    rects=[[*r[:2],r[2]+2*margin,r[3]+2*margin] for r in obstacles]
    # The support is arbitrarily rotated; its circumscribing circle bounds it.
    radius=margin+math.hypot(.06,.05)
    def clear(a,b):
        if np.any(np.minimum(a,b)<bounds[0]-1e-9) or np.any(np.maximum(a,b)>bounds[1]+1e-9):return False
        v=b-a; t=np.clip(np.dot(box-a,v)/max(1e-12,np.dot(v,v)),0,1)
        return np.linalg.norm(a+t*v-box)>radius and all(segment_box_gap(a,b,r) for r in rects)
    if clear(start,goal):return [start,goal]
    def near(p):return tuple(np.rint((p-bounds[0])/step).astype(int))
    def pt(n):return bounds[0]+step*np.asarray(n)
    seeds=[(a,b) for a in range(near(start)[0]-1,near(start)[0]+2) for b in range(near(start)[1]-1,near(start)[1]+2) if clear(start,pt((a,b)))]
    costs={};parents={};heap=[];seq=count()
    for n in seeds:
        g=np.linalg.norm(pt(n)-start);costs[n]=g;parents[n]=None
        heapq.heappush(heap,(g+np.linalg.norm(pt(n)-goal),next(seq),g,n))
    while heap:
        _,_,g,n=heapq.heappop(heap)
        if g>costs[n]:continue
        p=pt(n)
        if clear(p,goal):
            rev=[goal,p]
            while parents[n] is not None:
                n=parents[n];rev.append(pt(n))
            path=[start,*reversed(rev)];short=[path[0]];i=0
            while i<len(path)-1:
                j=len(path)-1
                while not clear(short[-1],path[j]):j-=1
                short.append(path[j]);i=j
            return short
        for di,dj in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
            nn=(n[0]+di,n[1]+dj);q=pt(nn);ng=g+math.hypot(di,dj)*step
            if ng<costs.get(nn,float('inf'))-1e-8 and clear(p,q):
                costs[nn]=ng;parents[nn]=n
                heapq.heappush(heap,(ng+np.linalg.norm(q-goal),next(seq),ng,nn))
    raise ValueError('No clear path to pre-dock pose')

class Base:
    dt=.05
    def __init__(self,start):
        self.pose=np.array(start,float);self.rows=[];self.record(0.,0.,'start')
    def record(self,v,w,phase):
        self.rows.append(dict(t=round(len(self.rows)*self.dt,3),pose=self.pose.tolist(),v_m_s=v,w_rad_s=w,phase=phase))
    def update(self,v,w,phase):
        yaw=self.pose[2]
        self.pose[:2]+=rot(yaw)[:,0]*v*self.dt
        self.pose[2]=wrap(yaw+w*self.dt)
        self.record(v,w,phase)
    def turn(self,yaw,phase):
        for _ in range(800):
            err=wrap(yaw-self.pose[2])
            if abs(err)<.0007:return
            self.update(0.,float(np.clip(4*err,-.8,.8)),phase)
        raise ValueError('turn timeout')
    def drive(self,p,phase,speed=.28):
        p=np.array(p)
        if np.linalg.norm(p-self.pose[:2])<.00025:return
        v=p-self.pose[:2];self.turn(math.atan2(v[1],v[0]),phase)
        for _ in range(2000):
            v=p-self.pose[:2];dist=np.linalg.norm(v)
            if dist<.00025:return
            err=wrap(math.atan2(v[1],v[0])-self.pose[2])
            self.update(float(min(speed,dist*4)),float(np.clip(5*err,-.6,.6)),phase)
        raise ValueError('translation timeout')

