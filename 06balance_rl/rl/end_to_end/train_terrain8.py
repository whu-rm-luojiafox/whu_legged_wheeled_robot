"""V8 rough drive PPO. The actor gets only the 128 existing H5 channels."""
import argparse
from unittest.mock import patch

import torch
import train_drive6 as ppo
import focus6
import rough6
from drive_env import attitude, velocity
from rough71 import capture_low
from driver6 import Driver6

# Lane indices 8..10 are drops. Last lane is a staircase.
LEVELS=(0.,.02,.03,.04,.045,.05,.055,.06,-.04,-.10,-.20,.03)


class Drive8(Driver6):
    """Continuous low residual gain below threshold; use the same matrix at export."""
    floor=.025
    def load_state_dict(self,*args,**kwargs):
        result=super().load_state_dict(*args,**kwargs)
        # One constant ReLU row keeps PPO gradients alive in quiet approaches.
        # This row used to test the oldest frame's positive roll rate.
        self.detect[0].zero_()
        self.deadband[0]=self.floor
        # Let earlier small disturbances activate correction. Do not compound
        # the change when continuing an existing v8 run.
        self.deadband[1:]=Driver6().deadband[1:].to(self.deadband.device)*.81
        return result


class Terrain8(focus6.FocusTask):
    defer_reset=False
    def __init__(self,n,curriculum,dest,stairs=False):
        self.post=torch.zeros(n,device='cuda')
        self.reached=torch.zeros_like(self.post)
        self.clear_run=torch.zeros_like(self.post)
        super().__init__(n,curriculum,dest,stairs=stairs)

    def reset(self,ids):
        if self.defer_reset or not len(ids):return
        super().reset(ids)
        self.post[ids]=self.reached[ids]=self.clear_run[ids]=0.
        ids=ids[self.hot[ids]]
        if not len(ids):return
        rng=torch.rand(len(ids),device='cuda')
        level=min(1.,self.it/max(1,self.curriculum))
        lanes=torch.where(rng<.10,2,torch.where(rng<.24,3,torch.where(rng<.45,4,5)))
        lanes=torch.where(rng>.87-.13*level,6,lanes)
        lanes=torch.where(rng>.93-.055*level,7,lanes)
        lanes=torch.where(rng>.95,rough6.REPEAT,lanes)
        self.lane[ids]=lanes
        self.edge[ids]=torch.where(lanes==rough6.REPEAT,self.climb_m,self.levels[lanes])
        self.finish[ids]=torch.where(lanes==rough6.REPEAT,self.run_m,0.)
        self.w.data.qpos[ids,1]=lanes.float()*5.
        self.w.sim.forward()

    def step(self,targets):
        self.defer_reset=True
        try:r,done,stats=super().step(targets)
        finally:self.defer_reset=False
        q,v=self.w.data.qpos,self.w.data.qvel
        yaw,g=attitude(q)
        vx=velocity(v,yaw)[:,0]
        wheels=self.w.data.xpos[:,self.wheel_ids]
        trailing=wheels[:,:,0].amin(1)-self.finish
        above=wheels[:,:,2].amin(1)>self.edge+rough6.R-.014
        terrain=self.lane>0
        after=terrain & (trailing>.1) & above
        first=after & (self.reached==0)
        self.reached=torch.maximum(self.reached,after.float())
        self.post=torch.where(after,self.post+1.,0.)
        balance=(stats[:,5]>0)&(stats[:,1]<.35)&(g[:,1]>.995)&(v[:,5].abs()<.5)&(self.hit==0)
        self.clear_run=torch.where(after&balance,self.clear_run+1.,0.)
        verified=(self.clear_run==10)
        # Give time to restore speed after impact. Reducing speed is acceptable
        # in the transition only. An impact cannot earn clean passage.
        near=terrain&(q[:,0]>-.20)&(trailing<.25)
        risk=((g[:,0]+.065*v[:,4]).abs()-.09).relu().clamp_max(.55)
        extra=near*(.5*stats[:,1].clamp_max(1.3)-5.*risk)
        extra+=after*(2.*balance.float()-4.*risk-.48*stats[:,1].clamp_max(3))
        extra+=first*1.5+verified*22.-2.2*stats[:,3]-.14*stats[:,9].clamp_max(45.)
        extra-=.12*terrain*(vx<.08)*(self.speed>.8)
        r=torch.where(stats[:,-1]>0.,r,r+extra)
        stats[:,0]=r
        # Extend the old 86 cm cutoff so a single crossing has to survive
        # the guard window. Retain physical terminations and numerical checks.
        failed=(stats[:,6]>0)|(stats[:,-1]>0)
        limit=torch.where(self.hot,85.+45.*(self.lane==rough6.REPEAT),230.)
        done=torch.where(terrain,failed|(self.age>=limit)|(trailing>1.5),done)
        stats[:,8]=done.float()
        stats=torch.cat((stats[:,:-1],first.float()[:,None],verified.float()[:,None],stats[:,-1:]),1)
        self.reset(self.ids[done])
        return r,done,stats


def main():
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--iters',type=int,default=100)
    cli.add_argument('--save',type=int,default=25)
    cli.add_argument('--n',type=int,default=320)
    cli.add_argument('--floor',type=float,default=.025)
    cli.add_argument('--seed',type=int,default=801719)
    cli.add_argument('--lr',type=float,default=.00042)
    cli.add_argument('--std',type=float,default=.19)
    cli.add_argument('--init',default='runs/rough61_b/checkpoint_80.pt')
    cli.set_defaults(focus=True,stairs=False,clean_landing=True,curriculum=45,
                     task='terrain8',rolling='capture_low',stable_ticks=10)
    args=cli.parse_args()
    assert 0<=args.floor<=.1 and args.init
    Drive8.floor=args.floor
    metrics=ppo.METRICS[:-1]+('first_over','stable200','invalid')
    with patch.object(focus6,'FocusTask',Terrain8),patch.object(focus6,'capture',capture_low), \
            patch.object(ppo,'Driver6',Drive8),patch.object(ppo,'METRICS',metrics), \
            patch.object(rough6,'LEVELS',LEVELS),patch.object(ppo,'LEVELS',LEVELS):
        ppo.train(args)

if __name__=='__main__':main()
