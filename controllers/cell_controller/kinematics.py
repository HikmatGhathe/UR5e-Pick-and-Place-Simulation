"""Standard UR5e DH chain, metres/radians, z-up base frame."""
import numpy as np
from math import sin, cos, pi
DH = [(0,.1625,pi/2),(-.425,0,0),(-.3922,0,0),(0,.1333,pi/2),(0,.0997,-pi/2),(0,.0996,0)]
TOOL = .105
DOWN = np.diag([1.,-1.,-1.])
LIMIT = 2*pi

def frames(q):
    out=[np.eye(4)]
    for t,(a,d,al) in zip(q,DH):
        c,s,ca,sa=cos(t),sin(t),cos(al),sin(al)
        out.append(out[-1] @ np.array([[c,-s*ca,s*sa,a*c],[s,c*ca,-c*sa,a*s],[0,sa,ca,d],[0,0,0,1.]]))
    tool=np.eye(4); tool[2,3]=TOOL
    return out+[out[-1]@tool]

def fk(q): return frames(q)[-1]

def jacobian(q):
    f=frames(q); p=f[-1][:3,3]
    return np.column_stack([np.r_[np.cross(t[:3,2],p-t[:3,3]),t[:3,2]] for t in f[:6]])

def rotation_error(target,current):
    r=target @ current.T
    angle=np.arccos(np.clip((np.trace(r)-1)/2,-1,1))
    v=np.array([r[2,1]-r[1,2],r[0,2]-r[2,0],r[1,0]-r[0,1]])
    if angle<1e-6: return v/2
    if pi-angle<1e-4:
        _,vec=np.linalg.eigh((r+r.T)/2); return angle*vec[:,-1]
    return v*angle/(2*sin(angle))

def ik(position,seed,orientation=DOWN):
    p=np.asarray(position,float); seed=np.asarray(seed,float)
    if np.linalg.norm(p)>1.12 or p[2]<.02: raise ValueError('TCP outside configured workspace')
    starts=[seed, np.array([0,-1.3,1.8,-2.1,-pi/2,0]),np.array([pi,-1.3,1.8,-2.1,pi/2,0])]
    for start in starts:
        q=start.copy()
        for _ in range(160):
            t=fk(q); ep=p-t[:3,3]; er=rotation_error(orientation,t[:3,:3])
            if np.linalg.norm(ep)<.00025 and np.linalg.norm(er)<.002:
                q=seed+(q-seed+pi)%(2*pi)-pi
                if np.max(np.abs(q))<LIMIT: return q
                break
            e=np.r_[ep, .5*er]; j=jacobian(q); j[3:]*=.5
            delta=j.T @ np.linalg.solve(j@j.T+.003**2*np.eye(6),e)
            q+=delta/max(1,np.max(np.abs(delta))/.20)
    raise ValueError(f'IK failed for {p.round(3)}')
