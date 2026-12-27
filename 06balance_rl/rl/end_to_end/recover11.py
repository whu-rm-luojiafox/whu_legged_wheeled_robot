"""V11 native preview only. Proprioceptive recovery of settled offset supports.
Keep the existing R/Space/guard protocol. Never release a guard in this module.
"""
from functools import lru_cache
import json
import numpy as np
from drive import R, ROOT
from recover9 import HIPS

SCHEMA='recover11-side-feedback-v1'
INIT=np.array([.16,.81,4.,30.,.12,.9,.05,.45,.80,.055])
SIGMA=np.array([.13,.13,2.,5.,.055,.55,.14,.28,.65,.045])
LOW=np.array([-.18,.48,-2.,16.,.01,-.5,-.32,0.,.05,0.])
HIGH=np.array([.54,1.,8.,39.,.26,2.1,.4,1.,2.4,.16])

@lru_cache(None)
def policy(tag='recover11e'):
    if not tag.isalnum() or not tag.startswith('recover11'):raise ValueError(tag)
    obj=json.loads((ROOT/'runs'/tag/'policy.json').read_bytes())
    p=np.asarray(obj['params'],float)
    if (obj['schema']!=SCHEMA or p.shape!=INIT.shape or not np.isfinite(p).all()
            or (p<LOW).any() or (p>HIGH).any()):
        raise ValueError('Invalid V11 recovery feedback')
    return p


class Side:
    def __init__(self,s,params):
        self.s=s
        self.r=s.recovery9
        self.params=params
        self.previous=s.perch.base_command
        self.reset()
        s.perch.base_command=self.command
        key=s.perch.base_key
        def interrupt(name,down=True):
            if down and name in ('R',' '):self.reset()
            return key(name,down)
        s.perch.base_key=interrupt

    def reset(self):
        self.engaged=False
        self.count=0
        self.trim=0.
        self.live=False

    def command(self):
        s,r=self.s,self.r
        if (not s.op.enabled or s.severe or s.phase!='DRIVE' or s.drop_index>=0
                or s.perch.armed or (r.active and not self.engaged)):
            self.reset()
            return self.previous()
        p,d=s.p,s.p.d
        pitch,roll,up=d.xmat[p.base,6:9]
        pitch=-pitch
        gyro=d.sensor('chassis_gyro').data
        z=d.sensor('chassis_accel').data[2]
        q=d.qpos[p.qp]
        v=d.qvel[p.qv]
        legs=q[HIPS].reshape(2,2)
        moving=(s.op.held or s.button.down or s.op.spin or abs(s.op.speed)>=.015 or abs(s.op.turn)>=.015)
        quiet=(np.linalg.norm(gyro)<.22 and max(abs(v[1::3]))*R<.09 and
               max(abs(v[HIPS]))<.4 and 7.<z<13.)
        if not self.engaged:
            front=(.16<pitch<.43 and np.all((legs[:,0]>.20)&(legs[:,0]<.76)
                   &(legs[:,1]>.60)&(legs[:,1]<1.30)))
            rear=(-.47<pitch<-.03 and np.all((legs[:,0]<-.27)&(legs[:,0]>-1.0)
                  &(legs[:,1]>.0)&(legs[:,1]<.72)))
            eligible=(s.guard and not r.latched and s.driver.active and not moving and not s.cooldown
                      and quiet and up>.86 and .055<abs(roll)<.21 and (front or rear)
                      and np.max(abs(legs[0]-legs[1]))<.34)
            self.count=self.count+1 if eligible else 0
            if self.count<12:
                u,on=self.previous()
                if not self.live:return u,on
                if moving or not on or s.guard:
                    self.reset()
                    return u,on
                return self.level(u,roll,gyro),on
            self.count=0
            self.engaged=self.live=True
            self.trim=0.
            r.quiet=r.tick_count=r.still=0
            r.active=r.latched=True
            r.attempts+=1
            r.direction=1 if front else -1
            r.start=q.copy()
            r.start[1::3]=0.
            r.reason='side front' if front else 'side rear'
            r.state='UNLOAD' if front else 'SETTLE'
            s.motion=False
            s.button.release()
            s.op.stop()
            self.anchor()
        if not r.active:
            self.reset()
            return self.previous()
        r.tick_count+=1
        r.quiet=r.quiet+1 if quiet and up>.998 else 0
        if r.quiet>=25 and not s.guard:
            r.finish('upright')
            r.latched=False
            self.engaged=False
        if r.tick_count>=185 or up<.82 or abs(roll)>.26:
            r.finish('unsettled')
            self.reset()
            return r.original()
        c,h,w,span,lead,skew,twist,gain,*_=self.params
        if r.state=='UNLOAD':
            if (r.tick_count>span or ((r.tick_count>13 or pitch<.1)
                  and pitch+lead*gyro[1]<.06)):
                self.anchor()
                r.state='SETTLE'
            else:
                u,on=r.original()
                a=r.tick_count/span
                diff=skew*roll
                target=np.array([c-h-diff,w+twist*roll*15.,c+h+diff,
                                 c-h+diff,w-twist*roll*15.,c+h-diff])
                return r.start+(target-r.start)*a*a*(3.-2.*a),on
        u,on=r.original()
        return self.level(u,roll,gyro),on

    def anchor(self):
        s=self.s
        p=s.p
        m=p.d.xmat[p.base]
        s.driver.ref=float(p.d.qpos[p.qp[1::3]].mean())
        s.driver.heading=float(np.arctan2(m[3],m[0]))

    def level(self,u,roll,gyro):
        k,g,d=self.params[-3:]
        y=np.clip(g*roll+d*gyro[0],-.095,.095)
        self.trim+=np.clip(k*(y-self.trim),-.012,.012)
        return u+np.array([-self.trim,0.,self.trim,self.trim,0.,-self.trim])


def attach(s,params=None):
    if s.driver is not None and not hasattr(s,'side11'):
        s.side11=Side(s,policy() if params is None else params)
    return s
