"""Offline V11 PPO. Prioritize dynamic balance before tracking speed and height."""
import argparse
from unittest.mock import patch
import torch
import drive_env
from geometry10 import geometry
from rollers10 import config
from train_terrain10 import (Terrain10, RollerWorlds, capture, Drive8, LEVELS,
                            ppo, focus6, rough6, attitude)


class Terrain11(Terrain10):
    hold_reset=False

    def __init__(self,n,curriculum,dest,stairs=False):
        self.edge_case=torch.zeros(n,device='cuda',dtype=torch.bool)
        super().__init__(n,curriculum,dest,stairs)

    def reset(self,ids):
        if self.hold_reset or not len(ids):return
        super().reset(ids)
        # Enter near either lateral end of a riser. The low tyre can remain
        # on the ground; preserve actual geometry, the X finish line and all
        # stability/contact tests. Never teleport within a rollout.
        lane=self.lane[ids]
        level=min(1.,self.it/max(1,self.curriculum))
        side=self.hot[ids]&(lane>=2)&(lane<=7)&(torch.rand(len(ids),device='cuda')<(.09+.11*level))
        self.edge_case[ids]=side
        edges=ids[side]
        if not len(edges):return
        sign=torch.where(torch.rand(len(edges),device='cuda')<.5,-1.,1.)
        self.w.data.qpos[edges,1]=self.lane[edges].float()*5.+sign*(1.59+.22*torch.rand(len(edges),device='cuda'))
        self.edge[edges]=0.  # either wheel may be on the lower floor
        self.w.sim.forward()

    @staticmethod
    def risk(q,v):
        _,g=attitude(q)
        tilt=g[:,[0,2]].norm(dim=1)
        future=torch.stack((g[:,0]+.06*v[:,4],g[:,2]+.06*v[:,3]),1).norm(dim=1)
        return torch.maximum(tilt,future).clamp_max(.8)

    def step(self,targets):
        q,v=self.w.data.qpos,self.w.data.qvel
        before=self.risk(q,v)
        self.hold_reset=True
        try:r,done,m=super().step(targets)
        finally:self.hold_reset=False
        risk=self.risk(q,v)
        # At 0.21 (~12 deg) predicted tilt, track only 10% of the direct
        # height reward and 25% of the direct forward speed objective.
        drop=((risk-.06)/.15).clamp(0.,1.)
        drop=drop.square()*(3.-2.*drop)
        dv,dh=m[:,1],m[:,2]
        length=.55*torch.exp(-17.*dh)
        speed=1.3*torch.exp(-2.*dv)-.35*dv.clamp_max(3.)
        suppressed=drop*(.90*length+.75*speed)
        # Keep all legacy falls, actuator limits, clean progress and impact
        # terms. Counter residual motion near the tilt limit and reward actual
        # decreases of predictive risk during recovery.
        err=(risk-.07).relu()
        swing=(v[:,3:5].norm(dim=1)-.65).relu().clamp_max(7.)
        settle=(before-risk).clamp(-.16,.16)*drop
        loss=6.*err+.22*swing*drop-3.*settle
        quiet=(m[:,5]>0)&(m[:,3]==0)&(risk<.075)&(swing<.2)
        regained=quiet&((self.transient>0)|(self.hit>0))
        valid=m[:,-1]==0
        r=torch.where(valid,r-suppressed-loss+.85*regained,r)
        m[:,0]=r
        extra=torch.stack((drop,regained.float(),self.edge_case.float()),1)
        extra=torch.where(valid[:,None],extra,0.)
        out=torch.cat((m[:,:-1],extra,m[:,-1:]),1)
        self.reset(self.ids[done])
        return r,done,out


def main():
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    for key,val in dict(n=256,seed=113707,save=20,iters=80,curriculum=30,
                        lr=.00016,std=.115,floor=.005,init='runs/terrain10_g2/checkpoint_60.pt').items():
        cli.add_argument('--'+key,type=type(val),default=val)
    cli.set_defaults(task='terrain11',geometry='guides',focus=True,stairs=False,clean_landing=True,
                     clearance_m=.042,max_contact_s=.12,stable_ticks=15)
    a=cli.parse_args()
    a.rollers=config()
    Drive8.floor=a.floor
    metrics=ppo.METRICS[:-1]+('first_over','stable200','near_body','clean300','recovered300',
                            'overload','after_face','hard_hit','priority','rebalanced','side_edge','invalid')
    with geometry(a.geometry),patch.object(drive_env,'Worlds',RollerWorlds),\
         patch.object(focus6,'FocusTask',Terrain11),patch.object(focus6,'capture',capture),\
         patch.object(ppo,'Driver6',Drive8),patch.object(ppo,'METRICS',metrics),\
         patch.object(rough6,'LEVELS',LEVELS),patch.object(ppo,'LEVELS',LEVELS):
        ppo.train(a)


if __name__=='__main__':main()
