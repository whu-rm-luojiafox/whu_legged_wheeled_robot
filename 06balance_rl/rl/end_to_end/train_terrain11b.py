"""Short V11-B rolling-stop curriculum. The runtime route and exported actor stay identical."""
import argparse
from unittest.mock import patch
import torch
from train_terrain11 import (Terrain11, RollerWorlds, capture, Drive8, LEVELS, ppo,
                             focus6, rough6, attitude, config, geometry, drive_env)


class Routed(Drive8):
    exporting=False

    def gate(self,x):
        raw=super().gate(x)
        # During rollouts, match the external H5 handoff below 0.6 m/s.
        # Column 91 is the previous frame's ramped speed reference, as in
        # TrialDrive.step. Export the regular graph; the runtime owns routing.
        if self.exporting:return raw
        return raw*(x[:,91:92]>.6)

    def export(self,path):
        self.exporting=True
        try:return super().export(path)
        finally:self.exporting=False


class TerrainB(Terrain11):
    hold_b=False

    def reset(self,ids):
        if self.hold_b or not len(ids):return
        super().reset(ids)
        lane=self.lane[ids]
        eligible=self.hot[ids]&(lane>=2)&(lane<=7)
        # Concentrate asymmetric and stopping starts on 4-6 cm curbs.
        r=lambda:torch.rand(len(ids),device='cuda')
        side=eligible&(self.edge_case[ids]|(r()<.36))
        extra=ids[side]
        if not len(extra):return
        self.edge_case[extra]=True
        p=lambda:torch.rand(len(extra),device='cuda')
        lane=torch.where(p()<.67,5,torch.randint(3,8,(len(extra),),device='cuda'))
        self.lane[extra]=lane
        self.edge[extra]=self.finish[extra]=0.
        self.stop_at[extra]=torch.where(p()<.80,(p()*17).floor()+4.,9999.)
        sign=torch.where(p()<.5,1.,-1.)
        self.w.data.qpos[extra,1]=lane.float()*5.+sign*(1.64+.12*p())
        self.w.sim.forward()

    def step(self,targets):
        self.hold_b=True
        try:r,done,m=super().step(targets)
        finally:self.hold_b=False
        q,v=self.w.data.qpos,self.w.data.qvel
        _,g=attitude(q)
        braking=self.hot&(self.age>self.stop_at)
        edge=self.edge_case
        wheels=self.w.data.xpos[:,self.wheel_ids]
        x=wheels[:,:,0].amin(1)
        split=(wheels[:,0,2]-wheels[:,1,2]).abs()>.032
        side_ok=(split&edge&(m[:,5]>0)&(m[:,3]==0)&(x>.1))
        # Give the closed-loop H5 a full stop after the residual relinquishes
        # authority. Preserve every physical failure and numerical termination.
        failed=(m[:,6]>0)|(m[:,-1]>0)
        done=torch.where(edge&braking,failed|(self.age>=118)|(x>4.7),done)
        m[:,8]=done.float()
        # Side-height differences can support an upright robot with unequal
        # extension. Avoid yaw spin, body loading and rapid pitch at handover.
        risk=self.risk(q,v)
        yaw_err=(v[:,5]-self.turn).abs()
        swing=v[:,3:5].norm(dim=1)
        calm=(risk<.115)&(swing<.65)&(yaw_err<.48)
        release=(self.speed<.75)&braking
        disturbance=(risk-.105).relu()*8.+.68*(swing-.7).relu().clamp_max(5.)
        disturbance+=.8*(yaw_err-.4).relu().clamp_max(4.)
        cost=disturbance*(edge|braking)
        cost+=release*(1.4*(m[:,1]-.15).relu().clamp_max(2.)+3.*(risk-.08).relu())
        stopped=release&(self.speed<.01)&calm&(m[:,1]<.16)&side_ok
        bonus=.85*(side_ok&calm)+1.25*stopped
        # For split support, discourage losing the loaded high tyre while
        # over the curb. No reward for bypassing the lateral edge on flat ground.
        cost+=.75*(edge&(x>.15)&(~split))
        r=torch.where(m[:,-1]>0,r,r+bonus-cost)
        m[:,0]=r
        labels=torch.stack((braking,side_ok,stopped),1).float()
        result=torch.cat((m[:,:-1],labels,m[:,-1:]),1)
        self.reset(self.ids[done])
        return r,done,result


def main():
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    for key,val in dict(n=256,seed=113921,save=16,iters=48,curriculum=15,
                        lr=.000081,std=.092,floor=.005,init='runs/terrain10_g2/checkpoint_60.pt').items():
        cli.add_argument('--'+key,type=type(val),default=val)
    cli.set_defaults(task='terrain11b',geometry='guides',focus=True,stairs=False,clean_landing=True,
                     clearance_m=.042,max_contact_s=.12,stable_ticks=15)
    a=cli.parse_args()
    a.rollers=config()
    Routed.floor=a.floor
    metrics=ppo.METRICS[:-1]+('first_over','stable200','near_body','clean300','recovered300',
                            'overload','after_face','hard_hit','priority','rebalanced','side_edge',
                            'braking','split_support','split_stopped','invalid')
    with geometry(a.geometry),patch.object(drive_env,'Worlds',RollerWorlds),\
         patch.object(focus6,'FocusTask',TerrainB),patch.object(focus6,'capture',capture),\
         patch.object(ppo,'Driver6',Routed),patch.object(ppo,'METRICS',metrics),\
         patch.object(rough6,'LEVELS',LEVELS),patch.object(ppo,'LEVELS',LEVELS):
        ppo.train(a)


if __name__=='__main__':main()
