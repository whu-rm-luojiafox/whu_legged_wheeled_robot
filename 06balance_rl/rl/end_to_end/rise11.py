"""Bounded adjustment of the last two waypoints on the rear-folded R routine."""
import numpy as np
from recovery_search import interpolate

LIMITS=np.array([[.35,.27,9.],[.36,.19,8.]])
STANDARD=np.array([[-.65,-.92,0.],[-.18,-.59,-2.]])

def set_path(s,gain):
    if gain.shape!=LIMITS.shape or not np.isfinite(gain).all() or (abs(gain)>LIMITS).any():
        raise ValueError('Bad fold target')
    s.path=interpolate(s.p,[[-.58,-.10,0.],*(STANDARD+gain)],[18,20,10])

def attach(s,gain):
    previous=s.enable
    def enable():
        previous()
        if (s.phase!='RISE' or not s.op.enabled or s.guard or s.index or s.kind!='normal'
                or getattr(s,'rearm7_tag','')!='base' or s.path is None):
            return
        p=s.p
        q=p.d.qpos[p.qp].reshape(2,3)[:,(0,2)]
        x,y,z=p.d.xmat[p.base,6:9]
        if (x>0 and z>.9 and abs(y)<.1 and np.max(abs(q[0]-q[1]))<.30
                and np.all((q[:,1]<-.55)&(q[:,1]>-1.85)) and np.max(abs(q[:,0]))<1.65
                and np.linalg.norm(p.d.sensor('chassis_gyro').data)<1.5):
            set_path(s,gain)
            s.rearm7_tag='rear_fold11'
    s.enable=enable
