"""Bounded independent standing-jump residual. IMU + jump phase only."""
from functools import lru_cache
from hashlib import sha256
import json
import numpy as np
from drive import ROOT
from manual_prior import REST

SHAPE=(4,3,2)
LIMIT=np.array([.19,.15,8.])

@lru_cache(None)
def load(path,digest):
    raw=path.read_bytes()
    if sha256(raw).hexdigest()!=digest:raise ValueError('Cushion checkpoint changed')
    gain=np.array(json.loads(raw)['best'],float)
    if gain.shape!=SHAPE or not np.isfinite(gain).all() or np.max(abs(gain))>3.:
        raise ValueError('Bad cushion gains')
    gain.flags.writeable=False
    return gain

def attach(s,gain,*,blend=True):
    prev=s.command
    s.hold_touchdown_ref=True
    s.cushion_scale11=0. if blend else 1.
    def command():
        i=s.index
        u,on=prev()
        if blend and s.phase=='JUMP' and s.mode==REST and s.index==12:
            # Leave the nominal low-pitch repeat to the stock controller.
            # Blend in the fitted residual for a rearward pitch excursion.
            s.cushion_scale11=float(np.clip((s.p.d.xmat[s.p.base,6]-.09)/.018,0.,1.))
        if (not on or s.phase not in ('JUMP','LAND') or not s.motion or s.mode!=REST
                or not s.op.enabled or s.guard or s.support.fault or not s.support.airborne
                or not 12<=i<36 or s.index!=i+1):
            return u,on
        p=s.p
        pitch=-float(p.d.xmat[p.base,6])
        rate=float(p.d.sensor('chassis_gyro').data[1])
        x=np.array([pitch/.15,rate/2.])
        # Fade as the unassisted landing controller takes over.
        a,b,w=LIMIT*np.tanh(gain[(i-12)//6]@x)*min(1.,(36-i)/4.)*s.cushion_scale11
        return u+np.array([a+b,w,a-b]*2),on
    s.command=command
    return s
