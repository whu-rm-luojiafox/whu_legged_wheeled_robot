"""Simulation only: proprioceptive F-climb feedback on the frozen V9 PPO actor."""
from functools import lru_cache
from pathlib import Path
import json
import numpy as np
from climb9 import SCALE
from drive import R

SCHEMA='climb10-proprio-v1'
DIM=19

@lru_cache(None)
def load(path):
    c=json.loads(Path(path).read_bytes())
    params=np.array(c['params'],np.float64)
    if (c['schema']!=SCHEMA or params.shape!=(DIM,) or not np.isfinite(params).all()
            or np.max(abs(params))>2.):raise ValueError('Unexpected climb10 calibration')
    params.setflags(write=False)
    return params

class Feedback:
    """No scene id, elapsed time, trajectory index, contact sensor or simulation truth."""
    def __init__(self,base,params):
        self.base=base
        self.params=params
        self.early=False

    def __call__(self,x):
        u,confidence=self.base(x)
        if confidence>.50:return u,confidence
        f=x.reshape(2,5,25)[:,-1]/SCALE
        p=self.params
        # Exit when the ankles have swung past the frame and pitch is reversing.
        gyro=f[0,1]
        swing=f[:,6].mean()
        compressed=f[:,7].mean()-swing
        threshold=-.32+.30*p[-1]
        self.early=bool(gyro<threshold and compressed>1.2 and swing<-.15 and f[0,3]>.1)
        if self.early:return u,1.
        # Shared left/right body-frame gain matrix. Roll and wheel lag can differ.
        gains=p[:-1].reshape(3,6)
        wheel=R*f[:,11]
        z=np.array([max(0.,gyro)/5.,f[0,3]/.34,max(0.,-gyro)/3.,
                    (f[0,16]-wheel.mean())/2.,np.clip(compressed/1.6,0.,1.)])
        d=np.tanh(gains[:,:5]@z)
        skew=np.tanh((wheel[1]-wheel[0])*.5+f[0,0]*.4+f[0,5]*4.)
        correction=np.stack((d+skew*gains[:,5],d-skew*gains[:,5])).clip(-1.,1.)
        c,e,w=(correction*[.22,.19,10.]).T
        action=u.reshape(2,3)+np.stack((c+e,w,c-e),axis=1)
        return action.clip([-1.12,-2.4,-.12],[1.1,42.,2.1]).reshape(6),confidence

class Guarded(Feedback):
    """Keep the reference actor when recent wheel or IMU asymmetry is severe."""
    def __init__(self,skill,params):
        super().__init__(skill.actor,params)
        self.skill=skill
        self.weight=1.

    def __call__(self,x):
        if self.skill.k==0:self.weight=1.
        history=x[0].reshape(5,25)/SCALE
        yaw=np.max(np.abs(history[:,2]-history[:,17]))
        mismatch=R*np.max(np.abs(history[:,11]-history[:,14]))
        confidence=np.clip(min((2.3-yaw)/.85,(1.75-mismatch)/.65),0.,1.)
        self.weight=min(self.weight,float(confidence))
        if not self.weight:
            self.early=False
            return self.base(x)
        u,release=super().__call__(x)
        if self.weight>=1.:return u,release
        base,conf=self.base(x)
        if self.early:
            self.early=False
            return base,conf
        return base+self.weight*(u-base),conf

def attach(s,path):
    """Call once after runtime9.install. Preserve interlocks, handover and power handling."""
    if s.driver is None:return None
    if isinstance(s.perch.actor,Feedback):raise RuntimeError('Duplicate F feedback')
    cfg=json.loads(Path(path).read_bytes())
    if cfg.get('asymmetry_guard',False):
        s.perch.actor=Guarded(s.perch,load(path))
    else:s.perch.actor=Feedback(s.perch.actor,load(path))
    return s.perch
