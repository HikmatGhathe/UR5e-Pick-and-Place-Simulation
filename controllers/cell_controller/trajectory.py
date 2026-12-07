"""Quintic joint trajectories; conservative limits and preflight guard."""
import numpy as np
from kinematics import frames, LIMIT

def duration(a,b,speed,accel):
    delta=float(np.max(np.abs(np.asarray(b)-a)))
    return max(.45,1.875*delta/speed,(5.774*delta/accel)**.5)

def interpolate(a,b,u):
    u=np.clip(u,0,1); s=10*u**3-15*u**4+6*u**5
    return np.asarray(a)+(np.asarray(b)-a)*s

def guard(q):
    if not np.all(np.isfinite(q)) or np.max(np.abs(q))>=LIMIT: raise ValueError('Joint limit')
    pts=np.array([t[:3,3] for t in frames(q)])
    # Conservative guard against arm links below the work surface; TCP may approach boxes.
    if np.min(pts[1:-1,2])<.025 or pts[-1,2]<.04: raise ValueError('Work-surface clearance')
    if np.linalg.norm(pts[-1,:2])>1.05: raise ValueError('TCP radial limit')
    # Sample nonadjacent main links for proximity; not a full mesh collision checker.
    for i,j in [(1,3),(1,4),(1,5),(2,5)]:
        a=np.linspace(pts[i],pts[i+1],12); b=np.linspace(pts[j],pts[j+1],12)
        if np.min(np.linalg.norm(a[:,None,:]-b[None,:,:],axis=2))<.055:
            raise ValueError('Nonadjacent link clearance')

def validate_path(a,b):
    for u in np.linspace(0,1,51): guard(interpolate(a,b,u))
