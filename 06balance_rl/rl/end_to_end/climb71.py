"""V7.1 DRIVE-only reflex. No orientation in the world, range or contact flags."""
import numpy as np
from drive import R,ROOT
from landing62 import LandingDrive
from rearm7 import rearm
import json
from functools import lru_cache
from hashlib import sha256
from reflex71 import impact,correct
from lip71 import mild,pulse

@lru_cache(None)
def coefficients(mode):
    path,digest={
        'A':('reflex71_a/iter_9','719327edf78dcfbb62cf9dac57065da03715f1814a63f57a9a70fcdeadd07083'),
        'B':('reflex71_b/iter_13','cdb5fe1bc75c57a44d5dd43110daba1ad799aaefbcbce1a1f5a512de904d6709')
    }[mode]
    data=(ROOT/'runs'/f'{path}.json').read_bytes()
    if sha256(data).hexdigest()!=digest:raise ValueError('Unexpected drive reflex parameters')
    x=np.asarray(json.loads(data)['best'])
    if x.shape!=(3,3) or not np.isfinite(x).all() or (np.abs(x)>[.17,.22,9.]).any():
        raise ValueError('Invalid drive reflex')
    return x

class AccelWindow:
    def __init__(self,other):
        self.other=other
        self.xmin=0.
        self.samples=0
    def observe(self,p):
        ax=p.d.sensor('chassis_accel').data[0]
        # Ignore a partial or invalid IMU window instead of reading a NaN
        # as a saturated deceleration.
        if np.isfinite(ax):
            self.xmin=min(self.xmin,max(-156.,float(ax)))
            self.samples+=1
        if self.other is not None:self.other.observe(p)


class ReactiveDrive(LandingDrive):
    rearm=staticmethod(rearm)
    candidate='limit'

    def clear(self,*args,**kwargs):
        super().clear(*args,**kwargs)
        self.reset_reflex()
        self.triggers=0
        self.limits=0

    def reset_reflex(self):
        self.lip=-1
        self.cool=0
        self.brake=False
        self.axmin=0.
        self.pulse=-1
        self.window=0
        self.lockout=0
        self.block=0
        self.assist=''
        self.capped=False
        self.hit_type=''

    def step(self,p,reference,previous=None,noise=None):
        s=self.owner
        if (not self.active or self.candidate=='off' or s.phase!='DRIVE' or s.guard or not s.op.enabled
             or s.cooldown or s.drop_index>=0 or s.drop_delay or s.op.spin or s.button.down
             or (s.motion and s.since_launch<100) or reference[0]<0 or abs(reference[1])>.05):
            self.reset_reflex()
            return super().step(p,reference,previous,noise)
        self.assist=''
        self.capped=False
        self.lockout=max(0,self.lockout-1)
        q=p.d.qpos[p.qp]
        w=p.d.qvel[p.qv]
        speed=R*w[1::3].mean()
        error=self.speed-speed
        debt=(self.ref-q[1::3].mean())*R
        roll,pitch,yaw=p.d.sensor('chassis_gyro').data
        x,_,z=p.d.sensor('chassis_accel').data
        if not np.isfinite([roll,pitch,yaw,x,z,speed,debt]).all():
            self.reset_reflex()
            raise ValueError('Invalid proprioceptive input')
        moving=self.speed>.8 and abs(self.turn)<.25 and abs(yaw)<1.3
        sudden=moving and pitch>1.0 and (error>.38 or abs(x)>5.5 or abs(z-9.81)>7.)
        slow=moving and error>.83 and debt>.34
        release=self.candidate in ('release','softlift')
        selective=release or self.candidate.startswith('v71')
        adaptive=selective or self.candidate=='auto'
        hard=(self.speed>.8 and abs(self.turn)<.25 and self.axmin< -145. and abs(error)<.7
              if selective else moving and self.axmin< -135. and abs(error)<.37)
        if adaptive and not self.brake and hard:
            self.brake=True
            self.triggers+=1
            self.speed=0.
            self.ref=q[1::3].mean()
            self.pulse=-1
            self.window=0
        if self.brake:
            if reference[0]<=0:
                self.reset_reflex()
            else:
                self.assist='unload'
                return super().step(p,(0.,reference[1],reference[2]),previous,noise)
        if self.candidate=='softlift':
            self.cool=max(0,self.cool-1)
            if not self.cool and not self.lockout and moving and mild(p,self):
                self.cool=40
                self.lip=0
                self.triggers+=1
            if self.lip>=0:
                self.assist='lift'
                u=super().step(p,reference,previous,noise)
                u=pulse(u,self.lip,.07,0.)
                self.lip=self.lip+1 if self.lip<4 else -1
                return u
        if self.candidate in ('A','B') or adaptive:
            if release:
                wheel_event=2.25<pitch<4.2 and min(w[1::3])*R>.35
            else:
                wheel_event=not selective or pitch<3.8
            if not self.lockout and moving and impact(p,self.speed) and wheel_event:
                self.pulse=0
                self.lockout=24
                self.triggers+=1
            if self.pulse>=0:
                self.assist='tuck'
                u=super().step(p,reference,previous,noise)
                mode='B' if adaptive else self.candidate
                u=correct(u,coefficients(mode),self.pulse)
                self.pulse=self.pulse+1 if self.pulse<6 else -1
                return u
            if not adaptive:return super().step(p,reference,previous,noise)
        self.block=self.block+1 if slow else 0
        if not self.lockout and (sudden or self.block>=2):
            self.triggers+=1
            self.window=18
            self.lockout=28
            self.hit_type='impact' if sudden else 'blocked'
        if self.window:
            self.assist=self.hit_type
            self.window-=1
        cap={'v71low':.21,'v71high':.4}.get(self.candidate,.32)
        if (adaptive or self.candidate in ('limit','liftlimit')) and moving and debt>cap and (self.block or self.window):
            self.ref=q[1::3].mean()+cap/R
            self.capped=True
            self.limits+=1
        if self.assist and (self.candidate in ('lift','liftlimit','auto') or
                            (selective and self.hit_type=='blocked')):
            reference=(*reference[:2],max(reference[2],.22 if selective and not release else .24))
        u=super().step(p,reference,previous,noise)
        if self.candidate=='tuck' and self.assist and self.window>=13:
            # Symmetric differential leg target. Forward and rear shafts use opposite signs.
            u=u.copy()
            amount=min(.12,max(0.,(self.height-.17)*3.))
            u[[0,3]]-=amount
            u[[2,5]]+=amount
        return u


def attach(s,model,mode):
    prev=s.driver
    if prev is None:return s
    d=ReactiveDrive(s,model)
    d.h5=prev.h5
    d.candidate=mode
    s.driver=d
    if not hasattr(s,'tick_plain71'):
        s.tick_plain71=s.tick
        def tick():
            p=s.p
            drive=s.driver
            if s.phase!='DRIVE' or not s.op.enabled or s.guard or s.drop_index>=0:
                drive.reset_reflex()
                return s.tick_plain71()
            old=p.monitor
            window=AccelWindow(old)
            p.monitor=window
            try:
                result=s.tick_plain71()
                drive.axmin=window.xmin if window.samples==16 else 0.
                return result
            finally:
                p.monitor=old
        s.tick=tick
    return s
