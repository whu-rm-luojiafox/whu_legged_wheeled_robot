"""Simulation-only V9 climbing actor. No map, trajectory or phase clock inputs."""
from functools import lru_cache
import numpy as np
from drive import ROOT, R

FILE=ROOT/'runs/climb9c/policy.npz'
# Encoded imu, projected gravity, joint angles, shaft rates, reference and last actions.
SCALE=np.array([.18,.18,.18,3,1,3,1,1,1,1,.055,.03,.055,.055,.03,.055,
                .5,.4,2,1,.04,1,1,.04,1],np.float32)
MIRROR=[0,1,2,3,4,5,8,9,6,7,13,14,15,10,11,12,16,17,18,22,23,24,19,20,21]
OFFSET=np.array([0.,20.,1.],np.float32)
GAIN=np.array([1.,20.,1.],np.float32)
MAX_STROKE=25  # safety timeout, not a sequence length

def features(frames):
    x=np.clip(frames*SCALE,-3.,3.)
    opposite=x[:,MIRROR].copy()
    opposite[:,[0,2,5,17]]*=-1.
    return np.stack((x.flatten(),opposite.flatten())).astype(np.float32)

def unpack(y):
    # Joint position targets (rad), wheel speed (rad/s), same downstream limits.
    return (np.clip(y[:,:3],-1.12,1.1)*GAIN+OFFSET).reshape(6).astype(float)

def predict(params,x):
    a,b,c,d,e,f=params
    y=np.tanh(np.tanh(x@a+b)@c+d)@e+f
    if not np.isfinite(y).all():raise ValueError('Invalid climb9 output')
    return unpack(y),float(1./(1.+np.exp(-np.clip(float(y[:,3].mean()),-30.,30.))))

@lru_cache(None)
def load(path=FILE):
    with np.load(path,allow_pickle=False) as data:
        if data['schema'].item()!='climb9-proprio-v1':raise ValueError('Unknown climb9 actor')
        result=tuple(data[k] for k in 'abcdef')
    for x,shape in zip(result,((125,48),(48,),(48,32),(32,),(32,4),(4,))):
        if x.shape!=shape or not np.isfinite(x).all():raise ValueError('Invalid climb9 actor')
    return result

def impact(s):
    d=s.driver
    w=R*s.p.d.qvel[s.p.qv[1::3]]
    return (d.height>.285 and d.speed>1.2 and abs(d.turn)<.55 and
            s.p.d.sensor('chassis_gyro').data[1]>.55 and
            d.speed-np.mean(w)>.52 and np.min(w)<.86)

class Climb:
    def __init__(self,s,actor):
        self.s=s
        self.actor=actor
        self.start=self.armed_at=None
        self.k=self.blocked_drop=0
        self.armed=False
        self.state='idle'
        self.reason=''
        self.confidence=0.
        self.base_key=s.key
        self.base_command=s.command
        self.old_defer=getattr(s.driver,'defer_descent',None)
        s.driver.defer_descent=self.defer
        s.key=self.key
        s.command=self.command

    def raised(self):
        return self.armed and self.s.op.height>=.315 and self.s.p.d.time-self.armed_at>=2.4

    def defer(self,unloaded):
        # Drop detection runs at the end of the physics tick, one phase before
        # command arbitration. Let a simultaneous authorised curb event win.
        pending=(self.state=='armed' and self.available() and
                 'W' in self.s.op.held and impact(self.s))
        if self.state=='active' or pending:
            self.blocked_drop+=1
            return True
        return self.old_defer(unloaded) if self.old_defer else False

    def finish(self,state,reason):
        self.armed=False
        self.state=state
        self.reason=reason

    def available(self):
        s=self.s
        return (s.phase=='DRIVE' and s.op.enabled and not s.guard and not s.button.down
                and not s.op.spin and s.drop_index<0 and not s.cooldown
                and not getattr(getattr(s,'recovery9',None),'active',False))

    def key(self,key,down=True):
        s=self.s
        if key=='F':
            if not down:return
            if self.armed:
                if not self.k:s.op.length=self.previous_length
                self.finish('cancelled','F')
            elif self.available() and not s.op.held.intersection(('C','X','Q','E','S')):
                self.k=self.blocked_drop=0
                self.start=None
                self.confidence=0.
                self.previous_length=s.op.length
                self.armed_at=float(s.p.d.time)
                s.op.length=.32
                self.armed=True
                self.state='armed'
                self.reason=''
            else:
                self.finish('rejected','not_ready')
                s.message('Climb unavailable  |  check power and balance')
            return
        if self.armed and ((down and key in ('7','R',' ','S','Q','E','X','C','Z')) or
                           (key=='W' and not down)):
            self.finish('cancelled','release_W' if key=='W' else 'stop' if key==' ' else key)
        self.base_key(key,down)

    def command(self):
        s=self.s
        if self.armed and not self.available():self.finish('aborted','interlock')
        base,on=self.base_command()  # also maintains the rolling H5 observations
        if not self.armed:return base,on
        if not on or not self.available():
            self.finish('aborted','interlock')
            return base,on
        if self.state=='armed':
            if 'W' not in s.op.held or not impact(s):return base,on
            self.start=float(s.p.d.time)
            self.state='active'
        if 'W' not in s.op.held or abs(s.op.turn)>.6:
            self.finish('aborted','direction')
            return base,on
        u,self.confidence=self.actor(features(s.driver.frames))
        if self.confidence>.50 or self.k>=MAX_STROKE:
            if self.confidence>.50:self.finish('handoff','policy')
            else:self.finish('aborted','timeout')
            return base,on
        self.k+=1
        return u,on

def attach(s,actor=None):
    if s.driver is None:return None
    if actor is None:
        weights=load()
        def actor(x):return predict(weights,x)
    s.perch=Climb(s,actor)
    return s.perch
