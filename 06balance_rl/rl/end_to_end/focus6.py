"""Short rolling-start curriculum. New state is set only at episode reset."""
import numpy as np
import torch
from rough6 import RoughTask, REPEAT
from rolling6 import capture

class FocusTask(RoughTask):
    def __init__(self,n,curriculum,dest,stairs=False):
        file=dest/'rolling.npy'
        capture(file)
        self.bank=torch.as_tensor(np.load(file),device='cuda')
        self.hot=torch.zeros(n,dtype=torch.bool,device='cuda')
        if stairs:
            # Mix forward, late-ramp and cruise snapshots at the default leg height.
            normal=self.bank[(self.bank[:,49]-.22).abs()<.002]
            self.bank=torch.cat((self.bank,normal.repeat(4,1)))
        super().__init__(n,curriculum,stairs=stairs)

    def reset(self,ids):
        super().reset(ids)
        if not len(ids):return
        ids0=ids
        self.hot[ids0]=torch.rand(len(ids0),device='cuda')<.86
        ids=ids[self.hot[ids]]
        if not len(ids):return
        w=self.w
        r=lambda:torch.rand(len(ids),device='cuda')
        level=min(1.,self.it/max(1,self.curriculum))
        row=self.bank[(r()*len(self.bank)).long()]
        q=row[:,:21].clone()
        v=row[:,21:41].clone()
        pick=r()
        lane=torch.where(pick<.13,2,torch.where(pick<.51,3,4))
        lane=torch.where(pick>.91,REPEAT,lane)
        lane=torch.where((pick>.91-.1*level)&(pick<=.91),5,lane)
        if self.stairs:
            lane=torch.where(pick<.08,2,torch.where(pick<.24,3,torch.where(pick<.60,4,REPEAT)))
        self.lane[ids]=lane
        self.finish[ids]=torch.where(lane==REPEAT,self.run_m,0.)
        self.edge[ids]=torch.where(lane==REPEAT,self.climb_m,self.levels[lane])
        yaw=(r()-.5)*(.04+level*.18)
        if self.stairs:
            yaw=torch.where(r()<.45,0.,yaw)
        cy,sy=(.5*yaw).cos(),(.5*yaw).sin()
        a,b,c,d=q[:,3:7].unbind(1)
        q[:,3:7]=torch.stack((cy*a-sy*d,cy*b-sy*c,cy*c+sy*b,cy*d+sy*a),1)
        vx,vy=v[:,0],v[:,1]
        v[:,:2]=torch.stack((vx*yaw.cos()-vy*yaw.sin(),vy*yaw.cos()+vx*yaw.sin()),1)
        x=-.34-.32*r()
        q[:,0]=x
        q[:,1]=lane*5.
        # V10 appends eight free guide bearings after the original joint layout.
        # Replayed drive snapshots only own the chassis and leg state.
        if w.m.nq!=21 or w.m.nv!=20:
            assert w.m.nq==29 and w.m.nv==28 and all(
                w.m.joint(i).name.startswith('roller_') for i in range(w.m.njnt-8,w.m.njnt))
            w.data.qpos[ids,21:]=0.
            w.data.qvel[ids,20:]=0.
        w.data.qpos[ids,:21]=q
        w.data.qvel[ids,:20]=v
        self.prev[ids]=row[:,41:47]
        w.data.ctrl[ids,:6]=self.prev[ids]
        self.ref[ids],self.speed[ids],self.height[ids]=row[:,47:50].unbind(1)
        self.yaw_ref[ids]=row[:,50]+yaw
        self.goal[ids]=row[:,51]
        self.leg[ids]=self.height[ids]
        self.hold[ids]=0.
        self.progress[ids]=x
        w.sim.forward()
