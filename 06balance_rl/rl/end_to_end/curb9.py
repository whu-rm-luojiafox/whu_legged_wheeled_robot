"""Proprioceptive response to loss of wheel speed. Native simulation, no terrain inputs."""
import numpy as np
from drive import R

def impact(p,speed):
    rate=p.d.sensor('chassis_gyro').data[1]
    wheels=p.d.qvel[p.qv[1::3]]*R
    return rate>1.2 and speed-wheels.mean()>.36 and wheels.min()>-.85

def correction(u,d,coef):
    f=d.frames[-1]
    rate=f[1]
    pitch=f[3]
    slip=f[16]-.5*R*(f[11]+f[14])
    # A compact feedback layer, no trajectory index or elapsed time.
    x=np.array([max(0.,rate)/6.,pitch/.32,slip/1.5,max(0.,-rate)/5.])
    a,b,w=np.tanh(coef@x)*[.32,.32,16.]
    return u+np.array([a+b,w,a-b]*2)

class Curb:
    def __init__(self,s,coef):
        self.s=s
        self.coef=coef
        self.remaining=0
        self.count=0
        self.active=False
        self.step0=s.driver.step
        s.driver.step=self.step

    def step(self,p,reference,previous=None,noise=None):
        u=self.step0(p,reference,previous,noise)
        s=self.s
        d=s.driver
        self.active=False
        if (not d.using_trial or s.phase!='DRIVE' or s.guard or not s.op.enabled or
                s.drop_index>=0 or s.drop_delay or s.cooldown or s.button.down or s.op.spin or
                (s.motion and s.since_launch<100) or abs(d.turn)>.35 or
                getattr(getattr(s,'perch',None),'armed',False) or
                getattr(getattr(s,'recovery9',None),'active',False)):
            self.remaining=0
            return u
        if not self.remaining and d.height<.25 and d.speed>.9 and impact(p,d.speed):
            self.remaining=12
            self.count+=1
        if self.remaining:
            self.remaining-=1
            self.active=True
            return correction(u,d,self.coef)
        return u

def attach(s,coef):
    if s.driver is not None:
        if coef.shape!=(3,4) or not np.isfinite(coef).all():raise ValueError('Invalid feedback')
        s.curb9=Curb(s,coef)
