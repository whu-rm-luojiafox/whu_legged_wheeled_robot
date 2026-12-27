"""V6.2 late flight, touchdown and handoff PPO. Driving and takeoff are frozen."""
import argparse, copy, hashlib
import xml.etree.ElementTree as ET
import mujoco
import torch
import warp as wp
import numpy as np
from drive import ROOT, R, selected
from train_manual import ManualTask
from manual_prior import LAUNCH, RAMP, CRUISE, LIMITS, SEGMENTS
from drive_env import DriveTask, DEFAULT, spring_plant_xml, attitude
from manual_live import selected_manual
from history_policy import Actor
from step_skill import selected_step, NORM, SCALE
from train_step import cuda, make_net, train
from land_features62 import START, SPAN, WIDTH, DIFF, GAIN, mix, taper

class LandingTask(ManualTask):
    mixed=True
    lower=False
    def __init__(self,n):
        levels=(.20,.10,.06,0.,-.075,-.12,-.16,-.20,-.24)
        root=DEFAULT.apply_xml(ET.fromstring(spring_plant_xml()))
        world=root.find('worldbody')
        box=world.find("geom[@name='step']")
        # A lower landing is a raised take-off deck behind the axle.
        for i,h in enumerate(levels):
            if not h:continue
            g=box if not i else copy.deepcopy(box)
            if i:
                g.set('name',f'deck_{i}')
                world.append(g)
            g.set('pos',f'{4 if h>0 else -4} {i*5} {abs(h)-.1}')
            g.set('size','4 1.96 .1')
        model=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
        DriveTask.__init__(self,n,5,model)
        kinds=self._kind.numpy().copy()
        kinds[self.ground]=4
        self._kind=wp.array(kinds,dtype=int,device=self.w.sim.wp_device)
        self._contacts=(*self._contacts[:-1],self._kind)
        self.levels=cuda(levels)
        data=np.load(ROOT/'runs/landing62_mixed.npz')
        assert data['drive'].item()==hashlib.sha256((ROOT/'runs/impact61/final.onnx').read_bytes()).hexdigest()
        self.bank={k:cuda(data[k]) for k in ('q','v','speed','mode','prev','hist','plan')}
        path=selected()
        self.drive=Actor(5).cuda().eval()
        self.drive.load_state_dict(torch.load(path.with_name(path.stem.replace('drive','checkpoint')+'.pt'),
                                   map_location='cuda',weights_only=True)['actor'])
        self.old=make_net(76,3).cuda().eval()
        self.old.load_state_dict(torch.load(selected_manual().with_suffix('.pt'),map_location='cuda',weights_only=True))
        self.step=make_net(40,3).cuda().eval()
        self.step.load_state_dict(torch.load(selected_step().with_suffix('.pt'),map_location='cuda',weights_only=True))
        self.scale,self.norm=cuda(SCALE),cuda(NORM)
        self.noise=cuda([.008,.006,.002,.002,.004,.004,.006,.004,.004,.004])
        self.basis=torch.eye(SEGMENTS,device='cuda')*2.
        self.limits,self.gain,self.diff=cuda(LIMITS),cuda(GAIN),cuda(DIFF)
        self.axes=[model.body(k).id for k in ('link_007','link_014')]

    def initialize(self,it):
        w=self.w
        q,v=w.data.qpos,w.data.qvel
        w.sim.reset(self.ids)
        rand=lambda:torch.rand(self.n,device='cuda')
        idx=torch.randint(len(self.bank['speed']),(self.n,),device='cuda')
        # Replay and perturb the actual incident. The rest are randomized keyboard launches.
        incident=rand()<.19
        idx=torch.where(incident,0,idx)
        for k in ('prev','speed','mode','hist','plan'):
            setattr(self,k,self.bank[k][idx])
        self.goal=torch.where(self.speed>2.05,2.2,2.)
        lane=torch.where(incident,0,(rand()*len(self.levels)).long())
        if self.lower:
            lane=4+(rand()*4.95).long()
        self.z=self.levels[lane]
        q[:]=self.bank['q'][idx]
        v[:]=self.bank['v'][idx]
        q[:,0]+=torch.where(incident,-.038+.13*(rand()-.5),
                         torch.where(self.z>0.,-.1+.28*rand(),.12+.21*rand()))
        q[:,1]=lane*5.+.2*(rand()-.5)
        q[:,2]+=(-self.z).relu()+(rand()-.5)*.013
        # Body x rotation changes which wheel meets the ground first.
        a,b,c,d=q[:,3:7].clone().unbind(1)
        half=(rand()-.5)*.052
        u,h=half.cos(),half.sin()
        q[:,3:7]=torch.stack((u*a-h*b,u*b+h*a,u*c+h*d,u*d-h*c),1)
        v[:,3]+=(rand()-.5)*.58
        v[:,4]+=(rand()-.5)*.35
        v[:,5]+=(rand()-.5)*.55
        self.friction=.81+.34*rand()
        self.spring=.945+.11*rand()
        self.derate=1.-.055*rand()
        self.delay=(rand()<.11)[:,None]
        self.model.geom_friction[:,:,0]=self.friction[:,None]
        self.model.actuator_biasprm[:,6:8,0]=100*self.spring[:,None]
        self.bounds[:]=self.signs*self.specs[0]
        w.data.ctrl[:,:6]=self.prev
        w.sim.forward()
        self.release=torch.where(rand()<.56,18.+rand()*30.,999.)
        self.steer=torch.where(rand()<.15,(rand()-.5)*2.,0.)
        self.history.zero_()
        for k in ('touchdown','contact','strike','worst','maxz'):
            setattr(self,k,torch.zeros_like(self.speed))
        self.obs(START)

    def state(self,k):
        i=k+START//2
        x,p=super().state(i)
        c,e,w=(self.old(x).tanh()*self.limits[i]).unbind(1)
        self.delta=torch.stack((c+e,w,c-e),1).repeat(1,2)
        if i<LAUNCH//2:
            base=torch.cat((self.basis[i,:14].expand(self.n,-1),self.hist[:,-3:,:8].flatten(1),
                            ((self.speed-2.1)*5)[:,None],torch.zeros_like(self.speed[:,None])),1)
            c,e,w=(self.step(base).tanh()*self.scale).unbind(1)
            self.delta+=torch.stack((c+e,w,c-e),1).repeat(1,2)*(self.mode==CRUISE)[:,None]
        w=self.w
        a,b=w.data.qpos[:,w.qp].reshape(-1,2,3).unbind(1)
        v,u=w.data.qvel[:,w.qv].reshape(-1,2,3).unbind(1)
        extra=torch.cat(((a-b)[:,[0,2]],v-u),1)*self.diff
        extra+=torch.randn_like(extra)*.006
        return torch.cat((x,extra),1),torch.cat((x,extra,p[:,76:]),1)

    def frame_reward(self,t,u):
        w=self.w
        body,load,duration=self.advance_frame(u,torch.where(self.delay,self.prev,u))
        self.prev=u
        q,v=w.data.qpos,w.data.qvel
        _,g=attitude(q)
        tilt=g[:,[0,2]].norm(dim=1)
        self.worst=torch.maximum(self.worst,tilt)
        self.contact=torch.maximum(self.contact,body.float())
        self.strike=torch.maximum(self.strike,(tilt>.34).float())
        self.touchdown+=load.float()
        bottom=w.data.xpos[:,self.axes,2].amin(1)-R
        self.maxz=torch.maximum(self.maxz,bottom)
        rate=v[:,3:5].norm(dim=1)
        score=.6*load+.55*torch.exp(-13.*tilt)-5.*tilt-10.*(tilt-.14).relu()
        score-=.17*rate+.09*v[:,5].abs()+.26*load*v[:,2].abs()+5.*body+6.*duration
        return score

    def apply(self,k,a):
        du=torch.stack(mix((a.tanh()*self.gain*taper(k)).T),1)
        rew=-.08*a.square().sum(1)
        for t in (START+k*2,START+k*2+1):
            prior=self.plan[:,t-START] if t<LAUNCH else self.drive_command(t)
            rew+=self.frame_reward(t,prior+self.delta+du)
            if t+1<START+2*SPAN:self.obs(t+1)
        if k==SPAN-1:
            # Score the frozen drive after the last learned correction.
            for t in range(START+2*SPAN,60):
                rew+=.45*self.frame_reward(t,self.drive_command(t))
            g=attitude(self.w.data.qpos)[1]
            ok=(self.contact==0)&(self.strike==0)&(self.touchdown>=12)&(g[:,1]>.985)
            rew+=9.*ok-9.*self.contact-10.*self.worst
            self.metrics=torch.stack((ok.float(),self.contact,self.strike,self.worst,self.maxz,self.touchdown),1)
        return rew

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--tag',required=True)
    p.add_argument('--n',type=int,default=384)
    p.add_argument('--iters',type=int,default=100)
    p.add_argument('--seed',type=int,default=76263)
    p.add_argument('--std',type=float,default=.18)
    p.add_argument('--init')
    p.add_argument('--lr',type=float,default=.00065)
    train(p.parse_args(),task=LandingTask,segments=SPAN,nin=WIDTH,outputs=6)
