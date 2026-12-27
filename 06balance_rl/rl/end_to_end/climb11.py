"""Simulation only. Operator-authorised feedback climb, followed by a quiet descent to drive height."""
import json
from functools import lru_cache
from pathlib import Path
import numpy as np
from drive import R
from climb9 import Climb,features,MAX_STROKE

SCHEMA='climb11-feedback-v1'
DIM=20
REST=.22
DEFAULT=None  # candidates must pass paired evaluation before promotion

@lru_cache(None)
def read(path):
    cfg=json.loads(Path(path).read_bytes())
    z=np.asarray(cfg['params'],dtype=float)
    if cfg['schema']!=SCHEMA or z.shape!=(DIM,) or not np.all(np.isfinite(z)) or np.max(abs(z))>3.:
        raise ValueError('Invalid V11 climbing feedback')
    z.setflags(write=False)
    return z

class Skill(Climb):
    def __init__(self,s,prior,params,chain):
        s.key=prior.base_key
        s.command=prior.base_command
        s.driver.defer_descent=prior.old_defer
        super().__init__(s,prior.actor)
        self.params=params
        self.chain=chain
        self.count=self.cool=self.balance=0
        self.previous_length=s.op.length
        self.lowering=self.balanced=False
        self.second=False
        self.saved_input=s.command_input
        s.command_input=self.command_input

    def command_input(self):
        v,y=self.saved_input()
        if self.armed:
            y=float(np.clip(y,-.42,.42))
        return v,y

    def raised(self):
        return self.armed and self.s.op.height>=.307

    def key(self,key,down=True):
        s=self.s
        if key=='F' and down and self.armed:
            self.finish('cancelled','F')
            return
        if key=='F' and down and self.available() and not s.op.held.intersection(('C','X','S','Q','E')):
            self.cool=self.balance=self.count=0
            self.second=self.lowering=False
        if down and key in ('X','C','Z','7','Q','E','R',' '):
            if self.lowering:s.op.length=REST
            self.lowering=False
        super().key(key,down)
        if key=='R' and down:
            self.lowering=False
            self.cool=self.balance=0
            s.op.length=REST
            self.armed=False
            self.state='idle'

    def finish(self,state,reason):
        super().finish(state,reason)
        self.lowering=state=='handoff'
        self.balanced=False
        self.balance=self.cool=0
        if state in ('cancelled','aborted'):
            self.s.op.length=REST

    def impact(self):
        s=self.s
        d=s.driver
        if not (d.active and d.height>.282 and d.speed>1.05 and abs(d.turn)<.56):
            return False
        v=R*s.p.d.qvel[s.p.qv[1::3]]
        pitch=s.p.d.sensor('chassis_gyro').data[1]
        if self.count:
            return (pitch>.60 and d.speed-v.mean()>.65 and v.min()<.43
                    and abs(s.p.d.xmat[s.p.base,6])<.24)
        return pitch>.55 and d.speed-v.mean()>.52 and v.min()<.86

    def defer(self,unloaded):
        if self.armed and 'W' in self.s.op.held and self.available() and (
                self.state=='active' or self.impact() or self.cool>0 and unloaded<=8
                or self.count==0 and unloaded<4 and self.s.driver.height>.28):
            self.blocked_drop+=1
            return True
        return self.old_defer(unloaded) if self.old_defer else False

    def quiet(self):
        s=self.s
        p=s.p
        gyro=p.d.sensor('chassis_gyro').data
        z=p.d.sensor('chassis_accel').data[2]
        return (s.phase=='DRIVE' and s.op.enabled and not s.guard and s.drop_index<0
                and not getattr(s.recovery9,'active',False)
                and p.d.xmat[p.base,8]>.994 and np.linalg.norm(gyro)<.8 and 6.<z<14.)

    def adapt(self,u,transfer=False):
        p=self.s.p
        rates=p.d.sensor('chassis_gyro').data
        pitch=-p.d.xmat[p.base,6]
        q=p.d.qpos[p.qp]
        a=q[::3].mean()
        b=q[2::3].mean()
        if transfer:
            z=np.array([pitch/.26,rates[1]/4.,(b-a)/1.5,1.])
            delta=np.tanh(self.params[12:].reshape(2,4)@z)
            c,e=delta*[.25,.21]
            return (u.reshape(2,3)+[c+e,0,c-e]).clip([-1.12,-2.4,-.12],[1.1,42.,2.1]).reshape(6)
        z=np.array([pitch/.26,rates[1]/4.,(b-a)/1.5,1.])
        delta=np.tanh(self.params[:12].reshape(3,4)@z)*[.34,.27,12.]
        c,e,w=delta
        return (u.reshape(2,3)+[c+e,w,c-e]).clip([-1.12,-2.4,-.12],[1.1,42.,2.1]).reshape(6)

    def command(self):
        s=self.s
        if self.armed and not self.available():
            if self.cool and s.drop_index>=0:self.finish('handoff','descent')
            else:self.finish('aborted','interlock')
        if self.lowering:
            self.balance=self.balance+1 if self.quiet() else 0
            if self.balance>=8:self.balanced=True
            if self.balanced and (s.p.d.xmat[s.p.base,8]<.98 or s.drop_index>=0):
                self.balanced=False
            s.op.length=REST if self.balanced else s.op.height
            if self.balanced and abs(s.op.height-REST)<.0001:self.lowering=False
        if self.armed and self.state=='armed' and self.count==0 and self.available():
            d=s.driver
            if d.active and d.height<.315 and s.p.d.xmat[s.p.base,8]>.985 and d.speed>.35:
                d.height=min(.315,d.height+.00125)
        base,on=self.base_command()
        if not self.armed:return base,on
        if not on or not self.available():
            self.finish('aborted','interlock')
            return base,on
        if self.state=='armed':
            if 'W' not in s.op.held:return base,on
            if self.cool:
                self.cool-=1
                if self.cool<=21 and self.impact():pass
                elif self.cool==0:
                    self.finish('handoff','settled')
                    return base,on
                elif self.params is not None and self.cool>=14:
                    return self.adapt(base,True),on
                else:return base,on
            if not self.impact():return base,on
            self.start=float(s.p.d.time)
            self.state='active'
            self.count+=1
            self.second=self.count>1
            self.cool=0
            self.k=0
        if 'W' not in s.op.held or abs(s.op.turn)>.65:
            self.finish('aborted','direction')
            return base,on
        u,self.confidence=self.actor(features(s.driver.frames))
        if self.second and self.params is not None:
            u=self.adapt(u)
        elif self.k>=14 and self.params is not None:
            u=self.adapt(u,True)
        if self.confidence>.50 or self.k>=MAX_STROKE:
            if self.confidence<=.50:self.finish('aborted','timeout')
            elif self.chain and not self.second:
                self.state='armed'
                self.cool=24
                if self.params is not None:return self.adapt(base,True),on
            else:self.finish('handoff','policy')
            return base,on
        self.k+=1
        return u,on

def attach(s,path=DEFAULT,chain=True):
    if getattr(s,'perch',None) is None:return None
    if isinstance(s.perch,Skill):raise ValueError('Duplicate F handler')
    params=read(path) if path is not None else None
    s.perch=Skill(s,s.perch,params,chain)
    return s.perch
