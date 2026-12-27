"""Simulation only. Dynamic landing to rebound, using the original pair network."""
from functools import lru_cache
import json
import numpy as np

from double_skill import Rebound
from drive import ROOT, R
from manual_prior import RAMP


@lru_cache(None)
def base_params():
    cfg=json.loads((ROOT/'rl/double.json').read_text())
    return np.asarray(cfg['pitch_fit']), np.asarray(cfg['landing'])


@lru_cache(None)
def parameters():
    cfg=json.loads((ROOT/'rl/chain5.json').read_text())
    x=np.asarray(cfg['offsets'],dtype=float)
    if x.shape!=(5,3) or not np.isfinite(x).all():
        raise ValueError('Invalid rebound calibration')
    return x


def rebound_command(p,k,skill,x):
    """k=20 is the first transition action, 400ms after first launch."""
    fit,landing=base_params()
    u=skill.command(p,k,skill.targets[k].copy())
    if k<30:
        c,e,w=x[(k-20)//2]
        u+=np.array([c+e,w,c-e]*2)
    if k==29:
        q=p.d.qpos[p.qp].reshape(2,3).mean(0)
        pred=fit@[-p.d.xmat[p.base,6],p.d.sensor('chassis_gyro').data[1],q[0],q[2],1.]
        u[[0,2,3,5]]+=np.clip(.33*(pred+.038),-.04,.09)
    if k>=44:
        j=3*((k-44)//2)
        c,e,w=landing[j:j+3]
        u+=np.array([c+e,w,c-e]*2)
    return u


class ChainMixin:
    """Optional continuation within a rolling jump. No change to the initial takeoff."""
    chain_active=False
    chain_enabled=True

    def can_chain(self):
        if (not self.chain_enabled or self.guard or not self.op.enabled or self.cooldown
                or not self.button.down or not self.button.repeat or not self.motion
                or self.phase!='JUMP' or self.mode!=RAMP or self.index!=20
                or not 1.75<=self.jump_speed<=1.96 or self.op.spin or 'W' not in self.op.held
                or self.op.held.intersection(('A','D','Q','E','S','X','C'))
                or self.support.fault or not self.support.landed or not self.support.airborne):
            return False
        p=self.p
        m=p.d.xmat[p.base]
        gyro=p.d.sensor('chassis_gyro').data
        z=p.d.sensor('chassis_accel').data[2]
        q=p.d.qpos[p.qp].reshape(2,3)
        dq=p.d.qvel[p.qv].reshape(2,3)
        # Refuse asymmetric loading and braked/spinning wheels after an edge
        # strike. The vertical pulse alone can outlast the bilateral stance.
        rolling=dq[:,1]*R/self.jump_speed
        return (np.min(rolling)>.92 and np.max(rolling)<1.20
                and m[8]>.996 and abs(m[7])<.036 and abs(gyro[0])<.70 and abs(gyro[1])<1.55
                and abs(gyro[2])<.60 and 10.<z<35.
                and np.max(abs((q[:,0]-q[:,2])+1.17))<.10
                and np.max(abs(dq[:,0]-dq[:,2]))<3.0 and abs(dq[0,1]-dq[1,1])<5.0)

    def power(self):
        self.chain_active=False
        super().power()

    def command(self):
        if not self.chain_active:
            if not self.can_chain():
                return super().command()
            self.chain_active=True
            self.chain_skill=Rebound(self.jump_speed)
            self.button.count+=1
            self.index=self.since_launch=0
            self.event='REBOUND'
            self.support.reset()
            self.jump_time=self.p.d.time
            self.launch_z=self.wheel_bottom  # telemetry only
            self.peak=0.
            self.lift_time=None
        k=self.index+20
        self.index+=1
        if k<50:
            return rebound_command(self.p,k,self.chain_skill,parameters()),True
        if k==50:
            self.phase='LAND'
            self.event='RECOVER'
            landing=base_params()[1]
            self.driver.clear(landing[9] if self.command_input()[0]>0 else 1.15, landing[10])
        if self.index>=44:
            self.chain_active=False
        return self.drive_tick()
