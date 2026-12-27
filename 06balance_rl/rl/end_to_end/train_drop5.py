"""PPO for passive ledge descents. Actor sees only the history of the frozen driver."""
import argparse,hashlib,copy
import xml.etree.ElementTree as ET
import numpy as np
import torch
import mujoco
import warp as wp
from drive import ROOT,R,selected
from drive_env import DriveTask,DEFAULT,spring_plant_xml,attitude,velocity
from history_policy import Actor
from train_step import train,cuda
from drop_features5 import STEPS,WIDTH,IDX,SCALE,LIMIT

class DropTask(DriveTask):
    def __init__(self,n):
        xml=DEFAULT.apply_xml(ET.fromstring(spring_plant_xml()))
        world=xml.find('worldbody')
        box=world.find("geom[@name='step']")
        for i,h in enumerate((.1,.2,.25)):
            g=copy.deepcopy(box) if i else box
            if i:
                g.set('name','deck'+str(i))
                world.append(g)
            g.set('pos',f'-2 {i*4} {h-.1}')
        super().__init__(n,5,mujoco.MjModel.from_xml_string(ET.tostring(xml,encoding='unicode')))
        labels=self._kind.numpy().copy()
        labels[self.ground]=4
        self._kind=wp.array(labels,dtype=int,device=self.w.sim.wp_device)
        self._contacts=(*self._contacts[:-1],self._kind)
        with np.load(ROOT/'runs/drop5_bank.npz') as b:
            assert b['drive_hash'].item()==hashlib.sha256(selected().read_bytes()).hexdigest()
            self.bank={k:cuda(b[k]) for k in b.files if k!='drive_hash'}
        path=selected()
        self.drive=Actor(5).cuda().eval()
        self.drive.load_state_dict(torch.load(path.with_name(path.stem.replace('drive','checkpoint')+'.pt'),map_location='cuda',weights_only=True)['actor'])
        self.basis=torch.eye(STEPS,device='cuda')*2.
        self.sc=cuda(SCALE)
        self.lim=cuda(LIMIT)
    def initialize(self,it):
        w=self.w
        w.sim.reset(self.ids)
        rand=lambda:torch.rand(self.n,device='cuda')
        pick=torch.randint(len(self.bank['q']),(self.n,),device='cuda')
        for k,v in self.bank.items():
            setattr(self,k,v[pick])
        high=(self.depth>.15)&(rand()<.22)
        self.q[:,1]+=4.*((self.depth>.15).float()+high.float())
        self.q[:,2]+=.05*high.float()
        w.data.qpos[:]=self.q
        w.data.qvel[:]=self.v
        self.friction=.8+.35*rand()
        self.spring=.95+.1*rand()
        self.derate=.94+.06*rand()
        self.delay=rand()<.13
        self.model.geom_friction[:,:,0]=self.friction[:,None]
        self.model.actuator_biasprm[:,6:8,0]=100*self.spring[:,None]
        w.data.ctrl[:,:6]=self.prev
        self.bounds[:]=self.signs*self.specs[0]
        w.sim.forward()
        self.release=torch.where(rand()<.3,rand()*18,999.)
        self.yawcmd=(rand()-.5)*1.4*(rand()<.18)
        self.peak=torch.zeros_like(self.speed)
        self.body=self.peak.clone()
        self.loaded=self.peak.clone()
        self.observe(0)
    def observe(self,t):
        q,v=self.w.data.qpos,self.w.data.qvel
        yaw,g=attitude(q)
        last=self.speed
        self.speed=last+(self.goal*(self.release>t)-last).clamp(-.03,.03)
        self.turn=self.turn+(self.yawcmd-self.turn).clamp(-.08,.08)
        wheel=q[:,self.wheels].mean(1)
        self.ref=self.ref+(last!=0)*.025*(wheel-self.ref)
        self.ref=torch.where((self.speed==0)&((last!=0)|(self.turn!=0)),wheel,self.ref)+self.speed*.02/R
        self.yaw_ref=self.yaw_ref+self.turn*.02
        cmd=torch.stack((self.speed,self.turn,self.height),1)
        f=torch.cat((v[:,3:6],g,q[:,self.hip],v[:,self.w.qv],cmd,self.prev),1)
        f+=torch.randn_like(f)*self.sigma*.52
        self.history=self.history.roll(-1,1)
        self.history[:,-1]=f
        err=self.yaw_ref-yaw
        more=torch.stack(((wheel-self.ref)*R,torch.atan2(err.sin(),err.cos()),((self.speed==0)&(self.turn==0)).float()),1)
        self.u=self.drive(torch.cat((self.history.flatten(1),more),1))
    def state(self,k):
        f=(self.history[:,:,IDX]*self.sc).clamp(-4,4)
        a=torch.cat((self.basis[k].expand(self.n,-1),f.flatten(1),self.history[:,-1,16:18]*.5),1)
        q,v=self.w.data.qpos,self.w.data.qvel
        extra=torch.stack((q[:,0],q[:,2],v[:,0],v[:,2],self.depth,self.friction,self.derate,self.spring,self.body,self.delay),1)
        return a,torch.cat((a,extra),1)
    def advance(self,t,du):
        if t%2 or t>=2*STEPS:self.observe(t)
        u=self.u+du
        body,load,frac=self.advance_frame(u,torch.where(self.delay[:,None],self.prev,u))
        slew=((u-self.prev)*self.slew_scale).abs().mean(1)
        self.prev=u
        q,v=self.w.data.qpos,self.w.data.qvel
        yaw,g=attitude(q)
        vel=velocity(v,yaw)
        tilt=(1.-g[:,1]).clamp_min(0.).sqrt()*1.4142
        self.peak=torch.maximum(self.peak,tilt)
        self.body=torch.maximum(self.body,body.float())
        if t>=10:self.loaded+=load.float()
        error=(vel[:,0]-self.speed).abs()
        r=1.45*torch.exp(-10*tilt)+.3*load-5.*tilt-10*(tilt-.20).relu()-.14*v[:,3:5].abs().sum(1)
        r-=.25*error+.09*(v[:,5]-self.turn).abs()+5.*body+4.*frac+.16*slew
        if t>=9:r-=.23*vel[:,2].abs()
        return r
    def apply(self,k,a):
        c,e,w,r,b,t=(a.tanh()*self.lim*min(1.,(STEPS-k)/3)).unbind(1)
        du=torch.stack((c+e+r+b,w+t,c-e+r-b,c+e-r-b,w-t,c-e-r+b),1)
        reward=self.advance(2*k,du)+self.advance(2*k+1,du)-.07*a.square().sum(1)
        if k<STEPS-1:self.observe(k*2+2)
        else:
            for j in range(2*STEPS,43):reward+=.22*self.advance(j,0.)
            g=attitude(self.w.data.qpos)[1]
            ok=(self.body==0)&(self.peak<.3)&(self.loaded>=16)&(g[:,1]>.992)
            reward+=9.*ok-14.*self.body-13.*self.peak.clamp(max=.9)
            self.metrics=torch.stack((ok.float(),self.body,self.delay.float(),self.peak,self.depth,self.loaded),1)
        return reward

if __name__=='__main__':
    a=argparse.ArgumentParser()
    a.add_argument('--tag',required=True)
    a.add_argument('--n',type=int,default=512)
    a.add_argument('--iters',type=int,default=160)
    a.add_argument('--seed',type=int,default=59281)
    a.add_argument('--std',type=float,default=.16)
    a.add_argument('--lr',type=float,default=.0007)
    a.add_argument('--init')
    train(a.parse_args(),DropTask,STEPS,WIDTH,outputs=6)
