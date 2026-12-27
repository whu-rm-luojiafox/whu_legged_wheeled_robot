"""V9 MJLab training. Surface heights and real contact forces are reward labels only."""
import argparse
from itertools import product
from unittest.mock import patch
import numpy as np
import torch
import mujoco as mj
from train_terrain8 import Terrain8, Drive8, LEVELS, capture_low, ppo, focus6, rough6, attitude


def floor_points(model):
    """All corners of the segmented chassis boxes in base coordinates."""
    out=[]
    base=model.body('base_link').id
    for i in range(model.ngeom):
        if model.geom_bodyid[i]!=base or model.geom_type[i]!=mj.mjtGeom.mjGEOM_BOX:continue
        if not (model.geom_contype[i] or model.geom_conaffinity[i]):continue
        rot=np.empty(9)
        mj.mju_quat2Mat(rot,model.geom_quat[i])
        corners=np.array(list(product([-1,1],repeat=3)))*model.geom_size[i]
        out.append(corners@rot.reshape(3,3).T+model.geom_pos[i])
    return np.concatenate(out)


class Terrain9(Terrain8):
    evaluating=False

    def __init__(self,n,curriculum,dest,stairs=False):
        self.stop_at=torch.zeros(n,device='cuda')
        self.on_target=torch.zeros_like(self.stop_at)
        self.contact_time=torch.zeros_like(self.stop_at)
        super().__init__(n,curriculum,dest,stairs)
        self.points=torch.as_tensor(floor_points(self.w.m),device='cuda',dtype=torch.float32)
        low=self.bank[(self.bank[:,49]>=.18)&(self.bank[:,49]<=.24)]
        self.bank=torch.cat((self.bank,low))

    def reset(self,ids):
        if self.evaluating or not len(ids):return
        super().reset(ids)
        self.on_target[ids]=self.contact_time[ids]=0.
        self.stop_at[ids]=9999.
        moving=ids[self.hot[ids]]
        if not len(moving):return
        # A brake command is sampled at reset, never triggered by a world position.
        r=lambda:torch.rand(len(moving),device='cuda')
        self.stop_at[moving]=torch.where(r()<.27,7.+(r()*22).floor(),9999.)
        # Include rolling drops and single-wheel-first entry. Height changes only at reset.
        pick=r()
        drop=pick<.12
        lane=torch.where(drop,torch.where(pick<.045,10,torch.where(pick<.09,9,8)),self.lane[moving])
        self.lane[moving]=lane
        self.edge[moving]=torch.where(drop,0.,self.edge[moving])
        self.finish[moving]=torch.where(drop,0.,self.finish[moving])
        q=self.w.data.qpos
        q[moving,1]=lane.float()*5.+(r()-.5)*.25
        q[moving,2]+=(-self.levels[lane]).clamp_min(0.)
        self.w.sim.forward()

    def obs(self,it):
        self.goal=torch.where(self.age>=self.stop_at,0.,self.goal)
        return super().obs(it)

    def clearance(self,q):
        # Per-corner surface accounts for the two sides of a lip. Only used for shaping.
        a,b,c,d=q[:,3:7].unbind(1)
        rotation=torch.stack((1-2*(c*c+d*d),2*(b*c-a*d),2*(b*d+a*c),
                              2*(b*c+a*d),1-2*(b*b+d*d),2*(c*d-a*b),
                              2*(b*d-a*c),2*(c*d+a*b),1-2*(b*b+c*c)),1)
        xyz=rotation.view(-1,3,3)@self.points.T+q[:,:3,None]
        x,y,z=xyz.unbind(1)
        h=self.levels[self.lane,None]
        inside=(y-self.lane[:,None]*5.).abs()<1.7
        stair=((x/.35).floor()+1.).clamp(0,self.risers)*h
        top=torch.where(self.lane[:,None]==rough6.REPEAT,stair,torch.where(x>=0,h.relu(),(-h).relu()))
        return (z-top*inside).amin(1)

    def step(self,targets):
        self.evaluating=True
        try:r,done,stats=super().step(targets)
        finally:self.evaluating=False
        q,v=self.w.data.qpos,self.w.data.qvel
        valid=stats[:,-1]==0
        gap=self.clearance(q)
        _,g=attitude(q)
        angular=v[:,3:5].norm(dim=1)
        risk=torch.stack((g[:,0]+.06*v[:,4],g[:,2]+.06*v[:,3]),1).norm(dim=1)
        contact=self.samples[:,:rough6.SUBSTEPS]>1.
        duration=contact.float().mean(1)
        self.contact_time+=duration*.02
        # Charge prolonged loading, while allowing time to learn recovery after a scrape.
        near=((.042-gap)/.042).clamp(0.,2.)
        rolling=(self.lane>0)&(self.w.data.xpos[:,self.wheel_ids,0].amin(1)>self.finish+.10)
        steady=rolling&(stats[:,5]>0)&(stats[:,1]<.35)&(g[:,1]>.996)&(angular<.75)&(duration==0)
        self.on_target=torch.where(steady,self.on_target+1.,0.)
        verified=(self.on_target==15)&(self.hit==0)
        recovered=(self.on_target==15)&(self.hit>0)
        cost=1.25*near.square()+.48*near*angular.clamp_max(7.)+3.5*(risk-.15).relu().clamp_max(1.)
        cost+=duration*4.+.065*stats[:,9].clamp_max(60.)
        cost+=.32*(self.labels[:,0]-self.labels[:,1]).abs()*(risk>.13)
        unsafe=(self.contact_time>=.12)&(self.lane>0)
        extra=verified*16.+recovered*2.+.6*steady-cost-(unsafe&~done)*9.
        r=torch.where(valid,r+extra,r)
        done=done|unsafe
        stats[:,0]=r
        stats[:,6]=torch.maximum(stats[:,6],unsafe.float())
        stats[:,8]=done.float()
        diagnostics=torch.stack((near>0,verified,recovered,unsafe),1).float()
        stats=torch.cat((stats[:,:-1],diagnostics,stats[:,-1:]),1)
        self.reset(self.ids[done])
        return r,done,stats


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--tag',required=True)
    for name,val in dict(n=320,seed=930117,save=20,iters=100,curriculum=35,
                         lr=.00026,std=.135,floor=.005,init='runs/terrain8_b/checkpoint_20.pt').items():
        parser.add_argument('--'+name,type=type(val),default=val)
    parser.set_defaults(task='terrain9',focus=True,stairs=False,clean_landing=True,
                        clearance_m=.042,max_contact_s=.12,stable_ticks=15)
    a=parser.parse_args()
    Drive8.floor=a.floor
    metrics=ppo.METRICS[:-1]+('first_over','stable200','near_body','clean300','recovered300','overload','invalid')
    with patch.object(focus6,'FocusTask',Terrain9),patch.object(focus6,'capture',capture_low),\
         patch.object(ppo,'Driver6',Drive8),patch.object(ppo,'METRICS',metrics),\
         patch.object(rough6,'LEVELS',LEVELS),patch.object(ppo,'LEVELS',LEVELS):
        ppo.train(a)

if __name__=='__main__':main()
