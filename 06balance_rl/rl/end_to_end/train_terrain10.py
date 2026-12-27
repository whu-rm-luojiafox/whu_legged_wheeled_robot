"""V10 MJLab PPO. Split CAD collision volumes and impact-window stabilization."""
from unittest.mock import patch
import argparse
import torch
import numpy as np
from geometry10 import geometry
from train_terrain9 import Terrain9, Drive8, LEVELS, capture_low, ppo, focus6, rough6, attitude
import drive_env

class RollerWorlds(drive_env.Worlds):
    def __init__(self,n,njmax,nconmax,model):
        # Warp builds the initial buffer at qpos0, before applying the home key.
        if model.nq>21:njmax,nconmax=max(1024,njmax),max(224,nconmax)
        super().__init__(n,njmax,nconmax,model)

class Terrain10(Terrain9):
    def __init__(self,n,curriculum,dest,stairs=False):
        self.transient=torch.zeros(n,device='cuda')
        self.collecting=False
        super().__init__(n,curriculum,dest,stairs)
        assert self.w.m.geom('nose_plate').id>0
        if self.w.m.nq>21:
            # For clearance labels only. Bottom and side extrema of passive guides.
            pts=[]
            for i in range(self.w.m.nbody):
                b=self.w.m.body(i)
                if not b.name.startswith('roller_'):continue
                g=self.w.m.geom(b.name)
                rad,half=g.size[:2]
                for a in np.arange(12)*np.pi/6:
                    for j in (-1,1):
                        x,y,z=rad*np.cos(a),rad*np.sin(a),half*j
                        pts.append(b.pos+[x,z,y])
            self.points=torch.cat((self.points,torch.as_tensor(np.array(pts),device='cuda',dtype=torch.float32)))

    def reset(self,ids):
        if self.collecting or not len(ids):return
        super().reset(ids)
        self.transient[ids]=0.

    def step(self,targets):
        self.collecting=True
        try:r,done,metrics=super().step(targets)
        finally:self.collecting=False
        q,v=self.w.data.qpos,self.w.data.qvel
        _,g=attitude(q)
        hit_face=metrics[:,4]>0
        self.transient=torch.where(hit_face,14.,(self.transient-1.).clamp_min(0.))
        active=(self.transient>0)&(self.lane>0)
        # Following tyre impact, avoid pitching the long front plate down.
        predicted=(g[:,0]+.052*v[:,4]).relu().clamp_max(.8)
        roll=(g[:,2]+.045*v[:,3]).abs().clamp_max(.8)
        peak=self.samples[:,:rough6.SUBSTEPS].amax(1)
        weighted=(predicted+.67*roll)
        upright=((weighted<.115)&(metrics[:,5]>0)&(self.hit==0)&(metrics[:,1]<.55))
        loss=active*(6.*weighted+1.4*(v[:,5].abs()-.5).relu().clamp_max(2.)-1.3*upright)
        loss+=2.5*torch.log1p(peak.clamp(0.,3.e4)/1100.)
        # All modifications act on reward only. No contact or position in actor inputs.
        r=torch.where(metrics[:,-1]>0,r,r-loss)
        metrics[:,0]=r
        result=torch.cat((metrics[:,:-1],active[:,None].float(),(peak>2500)[:,None].float(),metrics[:,-1:]),1)
        self.reset(self.ids[done])
        return r,done,result

def capture(path):
    capture_low(path)
    data=np.load(path)
    extra=(data.shape[1]-52)//2
    if extra:
        # Keep the original 52-field buffer and the new free roller state separate.
        assert data.shape[1]==52+extra*2
        np.save(path,np.c_[data[:,:21],data[:,21+extra:41+extra],data[:,41+2*extra:]])

def main():
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--geometry',default='split',choices=('split','guides'))
    for name,val in dict(n=320,seed=1009337,save=20,iters=100,curriculum=35,lr=.00023,std=.135,
                         floor=.005,init='runs/terrain9_a/checkpoint_100.pt').items():
        cli.add_argument('--'+name,type=type(val),default=val)
    cli.set_defaults(task='terrain10',focus=True,stairs=False,clean_landing=True,
                     clearance_m=.042,max_contact_s=.12,stable_ticks=15)
    args=cli.parse_args()
    if args.geometry=='guides':
        from rollers10 import config
        args.rollers=config()
    Drive8.floor=args.floor
    metrics=ppo.METRICS[:-1]+('first_over','stable200','near_body','clean300','recovered300',
                            'overload','after_face','hard_hit','invalid')
    with geometry(args.geometry),patch.object(drive_env,'Worlds',RollerWorlds),\
         patch.object(focus6,'FocusTask',Terrain10),patch.object(focus6,'capture',capture),\
         patch.object(ppo,'Driver6',Drive8),patch.object(ppo,'METRICS',metrics),\
         patch.object(rough6,'LEVELS',LEVELS),patch.object(ppo,'LEVELS',LEVELS):
        ppo.train(args)
if __name__=='__main__':main()
