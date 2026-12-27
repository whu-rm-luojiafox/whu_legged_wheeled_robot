"""Independent V7.1 candidate. True loads, terrain and velocity are labels only."""
import numpy as np
import torch
from focus6 import FocusTask
from drive_env import attitude, velocity
from manual_v5 import ManualV5


def capture_low(path):
    """Collect reachable low-stance states by continuous H5 driving."""
    rows=[]
    for j,h in enumerate([.17,.18,.18,.19,.19,.20,.21,.22,.22,.24,.26,.30,.32]):
        s=ManualV5('1',seed=71600+j)
        s.op.length=h
        for k in range(-115,118):
            if k==0:
                if j in (2,4,8,10):s.key('SHIFT')
                s.key('W')
            s.tick()
            if k in (34,43,51,63,74,85,93,98,102,106,110,117):
                d=s.driver
                assert not s.guard and s.phase=='DRIVE'
                rows.append(np.r_[s.p.d.qpos,s.p.d.qvel,s.last_u,
                                  d.ref,d.speed,d.height,d.heading,s.op.drive_speed])
    np.save(path,np.array(rows,dtype='f'))


class BlockingTask(FocusTask):
    defer_reset=False
    def __init__(self,n,curriculum,dest,stairs=False):
        self.growing=torch.zeros(n,device='cuda')
        self.block=torch.zeros_like(self.growing)
        self.penetrated=torch.zeros_like(self.growing)
        super().__init__(n,curriculum,dest,stairs=stairs)

    def reset(self,ids):
        # Parent.step returns its terminal mask but normally resets immediately.
        # We consume the last physical state before resetting the union once.
        if self.defer_reset or not len(ids):return
        super().reset(ids)
        self.block[ids]=0.
        self.growing[ids]=0.
        self.penetrated[ids]=0.
        cold=ids[~self.hot[ids]]
        low=(self.lane[cold]!=0)&(torch.rand(len(cold),device='cuda')<.5)
        self.leg[cold]=torch.where(low,.17+.035*torch.rand(len(cold),device='cuda'),self.leg[cold])
        # Preserve ordinary approaches, but present occasional taller, blocking
        # faces on the existing training lanes. No scene lookup at inference.
        pick=torch.rand(len(ids),device='cuda')
        hard=ids[self.hot[ids]&(pick<.21)]
        if len(hard):
            lane=torch.randint(5,8,(len(hard),),device='cuda')
            self.lane[hard]=lane
            self.edge[hard]=self.levels[lane]
            self.finish[hard]=0.
            self.w.data.qpos[hard,1]=lane.float()*5.
            self.w.sim.forward()

    def step(self,targets):
        self.defer_reset=True
        try:
            reward,done,stats=super().step(targets)
        finally:
            self.defer_reset=False
        q,v=self.w.data.qpos,self.w.data.qvel
        yaw,g=attitude(q)
        vx=velocity(v,yaw)[:,0]
        pitch=g[:,0]
        rate=v[:,4]
        trend=(pitch+.10*rate).abs().clamp_max(1.)
        struggling=(self.lane!=0)&(self.speed>.8)&(vx<.25)
        self.block=torch.where(struggling,self.block+1.,0.)
        loading=(self.block>=3)|(stats[:,4]>0.)
        growing=(pitch*rate>0.)&(trend>.16)
        self.growing=torch.where(growing,self.growing+1.,0.)
        # Keep brief, recoverable scrapes. End persistent load or divergent tilt,
        # and do not award a collision as a successful crossing.
        self.penetrated=.85*self.penetrated+stats[:,3]
        unsafe=(self.penetrated>3.6)|((self.growing>=3)&(trend>.34))|(g[:,1]<.917)
        danger=(trend-.09).relu()
        extra=3.5*danger+loading*(10.*danger+.32*rate.abs().clamp_max(6.)+
               .45*(vx<-.08)+.22*(self.block>6))
        extra+=stats[:,3]*(1.5+3.*loading.float())
        extra+=.09*stats[:,9].clamp_max(60.)+18.*(unsafe&~done)
        slow_upright=loading&(trend<.075)&(stats[:,5]>0.)&(stats[:,3]==0)&(self.block<=8)
        reward=torch.where(stats[:,-1]>0.,reward,reward-extra+.35*slow_upright)
        done=done|unsafe
        stats[:,0]=reward
        stats[:,6]=torch.maximum(stats[:,6],unsafe.float())
        stats[:,8]=done.float()
        self.reset(self.ids[done])
        return reward,done,stats
