"""Compact, two-hop residual controller. Only the supervisor uses simulation range."""
import json,hashlib
from functools import lru_cache
import numpy as np
from drive import ROOT
from step_skill import StepPolicy

COUNT=25
SIZE=COUNT+3*8+2
SCALE=np.array([.155,.14,5.5],np.float32)

class DoublePolicy(StepPolicy):
    segments=COUNT
    size=SIZE
    scale=SCALE

# These two constants describe the measured straight faces on either side of the arena.
SPAWN=(-6.075,0.,0.)
MIN_GAP=.54
MAX_GAP=.68
ENTRY_SPEED=1.83

def centre(p):
    x,y=p.d.qpos[:2]
    direction=1. if x<0 else -1.
    heading=p.d.xmat[p.base]
    if (not 4.82<abs(x)<6.32 or abs(y)>.14 or direction*heading[0]<.98
            or abs(heading[3])>.065):return None
    return np.array([direction,0.]),-4.82,.20

def gap(p,edge):
    return float(edge[1]-max(p.d.xpos[p.wheels,:2]@edge[0])-.068)

class Rebound(StepPolicy):
    scale=np.array([.032,.046,2.],np.float32)

    def __init__(self,speed,model=None):
        policy,prior=selected_pair()
        super().__init__(model or policy,speed,.22)
        with np.load(prior) as data:
            self.targets=data['path']
            self.feedback=data['feedback']
        if self.targets.shape!=(50,6) or self.feedback.shape!=(5,3):raise ValueError('Invalid pair reference')

    def command(self,p,index,prior):
        if index<22:return prior
        if index==22:
            pitch=-p.d.xmat[p.base,6]
            gyro=p.d.sensor('chassis_gyro').data[1]
            self.error=np.clip(pitch-.025+.035*(gyro-.25),-.075,.075)
        if index<32:
            c,e,w=self.feedback[(index-22)//2]*self.error
            prior=prior+np.array([c+e,w,c-e]*2)
        return super().command(p,index-22,prior)

@lru_cache(None)
def selected_pair():
    spec=json.loads((ROOT/'rl/double.json').read_text())
    files=[]
    for key in ('policy','prior'):
        f=ROOT/spec[key]
        if hashlib.sha256(f.read_bytes()).hexdigest()!=spec[key+'_sha256']:
            raise ValueError('Two-hop file mismatch')
        files.append(f)
    return tuple(files)
