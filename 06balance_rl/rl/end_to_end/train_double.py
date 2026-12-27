"""MJLab PPO for one operator-requested two-hop skill. Train only on box profiles."""
import argparse,json,hashlib
import torch, mujoco
import numpy as np
from xml.etree import ElementTree as ET
from train_step import Steps,train,cuda
from drive_env import DriveTask, spring_plant_xml, DEFAULT, attitude
from drive import ROOT,R,selected
from history_policy import Actor
from fit_double import stairs,approach
from step_skill import NORM
from double_skill import COUNT,SIZE,SCALE

class Double(Steps):
    rebound=False
    def __init__(self,n):
        geometry=stairs(DEFAULT.apply_xml(ET.fromstring(spring_plant_xml())))
        m=mujoco.MjModel.from_xml_string(ET.tostring(geometry,encoding='unicode'))
        DriveTask.__init__(self,n,5,model=m)
        self.step_ids=[m.geom(k).id for k in ('step','crest','upper')]
        self.legs=[m.body(k).id for k in ('link_007','link_014')]
        rng=np.random.default_rng(825)
        bank=[approach(t,rng.uniform(.88,1.1),850+i,wait=int(rng.integers(60)),gas=rng.uniform(98,102)) for i,t in enumerate(list(range(57,67))*4)]
        self.q,self.v,_,_,self.last,_=map(lambda a:cuda(np.stack(a)),zip(*bank))
        self.ticks=cuda(list(range(57,67))*4)
        self.norm=cuda(NORM)
        self.noise=cuda([.006,.006,.002,.002,.004,.004,.006,.004])
        self.enc=torch.eye(COUNT,device='cuda')*2
        self.scale=cuda(SCALE)
        self.prior=cuda(np.load(ROOT/'runs/second04.npz')['path'])
        if self.rebound:
            data=json.loads((ROOT/'results/rebound1.json').read_text())['params']
            profile=cuda(data[:42]).reshape(14,3)
            c,e,r=profile.unbind(1)
            self.prior[22:]=torch.stack((c+e,r,c-e),1).repeat(1,2).repeat_interleave(2,dim=0)
            self.feedback=cuda(data[42:]).reshape(5,3)
            self.scale=cuda([.032,.046,2.])
            self.enc=torch.eye(14,device='cuda')*2
        self.drive=Actor(5).cuda()
        path=selected()
        self.drive.load_state_dict(torch.load(path.with_name(path.stem.replace('drive','checkpoint')+'.pt'),map_location='cpu',weights_only=True)['actor'])

    def initialize(self,it):
        w=self.w
        w.sim.reset(self.ids)
        rand=lambda:torch.rand(self.n,device='cuda')
        progress=min(1.,it/95)
        idx=torch.randint(4,(self.n,),device='cuda')*10+4+((rand()-.4)*(4+4*progress)).round().long()
        idx.clamp_(0,len(self.q)-1)
        if self.rebound:idx=idx//10*10+4
        self.speed=self.ticks[idx]*.03
        self.initial=torch.full_like(self.speed,.22)
        self.z=torch.full_like(self.speed,.30)
        self.prev=self.last[idx]
        self.friction=.90+.20*rand()
        self.spring=1+(.012+.025*progress)*(2*rand()-1)
        self.derate=1-.021*progress*rand()
        if self.rebound:
            self.spring=1+(.009+.016*progress)*(2*rand()-1)
            self.derate=1-.007*progress*rand()
        self.model.geom_friction[:,:,0]=self.friction[:,None]
        self.model.actuator_biasprm[:,6:8,0]=100*self.spring[:,None]
        self.bounds[:]=self.signs*self.specs[0]
        w.data.qpos[:]=self.q[idx]
        w.data.qvel[:]=self.v[idx]
        w.data.qpos[:,0]-=(.59+(rand()-.5)*.08 if self.rebound else .64+(rand()-.5)*(.023+.031*progress))
        w.data.ctrl[:,:6]=self.prev
        w.sim.forward()
        self.hist=torch.zeros(self.n,3,8,device='cuda')
        for k in ('contact','strike','worst','maxz','touchdown','foot'):
            setattr(self,k,torch.zeros_like(self.z))
        if self.rebound:
            for t in range(22):self.step_frame(self.prior[t].expand(self.n,-1),t)
            self.delta=(attitude(w.data.qpos)[1][:,0]-.025+.035*(w.data.qvel[:,4]-.25)).clamp(-.075,.075)
        self.obs(0)

    def step_frame(self,u,t):
        w=self.w
        q,v=w.data.qpos,w.data.qvel
        body,support,duration=self.advance_frame(u)
        _,g=attitude(q)
        pos=w.data.xpos[:,self.legs,:]
        z=pos[:,:,2].amin(1)-R
        x=pos[:,:,0].amax(1)+R
        first=support&(x>.095)&(x<.72)&(z>.191)&(z<.213)
        top=support&(x>1.03)&(z>.291)&(z<.31)
        strike=((x>0)&(x<.10)&(z<.18))|((x>.8)&(x<.91)&(z<.33))
        self.foot+=first.float()
        self.touchdown+=top.float()
        tilt=g[:,[0,2]].norm(dim=1)
        self.contact=torch.maximum(self.contact,body.float())
        self.strike=torch.maximum(self.strike,strike.float())
        self.worst=torch.maximum(self.worst,tilt)
        self.maxz=torch.maximum(self.maxz,z)
        smooth=((u-self.prev)*self.slew_scale).abs().mean(1)
        self.prev=u
        cost=3*tilt+6*(tilt-.13).relu()+.061*v[:,4].abs()+.09*smooth
        cost+=2.8*body+duration+2*strike+.32*(v[:,0]-1.62).abs().clamp_max(3)
        clear=torch.exp(-80*(x-.04).square())*torch.tanh(24*(z-.228))
        clear+=torch.exp(-50*(x-.91).square())*torch.tanh(16*(z-.386))
        r=1.35*clear-cost-.03*v[:,2].square()-1.7*(g[:,1]<.6)
        r+=.9*first+.8*top+.68*torch.exp(-10*tilt)
        r-=.48*(x-(-.64+t*.036)).abs().clamp_max(1)
        if t==22:r+=5*(self.foot>1)-3*self.contact-12*tilt
        if t<49:self.obs(t+1)
        if self.rebound and t>=22:
            r-=3.5*support*(x<1.048)
            r+=torch.exp(-85*(x-1.00).square())*torch.tanh(26*(z-.395))
            r+=.5*torch.exp(-6*(v[:,0]-1.8).abs())
        return r.clamp(-16,6)

    def apply(self,k,a):
        c,e,r=(a.tanh()*self.scale).unbind(1)
        delta=torch.stack((c+e,r,c-e),1).repeat(1,2)
        score=-.05*a.square().sum(1)
        if self.rebound:
            if k<5:
                mc,me,mw=self.feedback[k]
                delta+=self.delta[:,None]*torch.stack((mc+me,mw,mc-me)).repeat(2)
            k+=11
        for t in [2*k,2*k+1]:
            score+=self.step_frame(self.prior[t]+delta,t)
        if k==COUNT-1:
            self.speed.fill_(1.55)
            score+=self.recover()
        return score

    def recover(self):
        # Drive handoff, identical measured inputs; test both rolling and released W.
        w=self.w
        q,v=w.data.qpos,w.data.qvel
        wheel=lambda:q[:,self.wheels].mean(1)
        ref=wheel()
        heading=attitude(q)[0]
        speed=self.speed
        brake=(torch.rand(self.n,device='cuda')<.5).float()
        score=0
        for j in range(18):
            speed+=torch.where(brake>0,-.03 if not j else -.049,.03)
            mean=wheel()
            ref+=.025*(mean-ref)+speed*.02/R
            yaw,g=attitude(q)
            prev=self.prev
            if not j:
                prev=q[:,w.qp].clone()
                prev[:,1::3]=0.
            frame=torch.cat((v[:,3:6],g,q[:,self.hip],v[:,w.qv],torch.stack((speed,speed*0,self.initial),1),prev),1)
            if not j:self.history[:]=frame[:,None]
            else:
                self.history=self.history.roll(-1,1)
                self.history[:,-1]=frame
            extra=torch.stack(((mean-ref)*R,heading-yaw,speed*0),1)
            u=self.drive(torch.cat((self.history.flatten(1),extra),1))
            score+=self.step_frame(u,50+j)
        ok=(self.contact==0)&(self.strike==0)&(self.touchdown>=6)&(self.foot>1)&(self.worst<.36)&(q[:,0]>1.08)&(attitude(q)[1][:,1]>.985)
        self.metrics=torch.stack((ok.float(),self.contact,self.strike,self.worst,self.maxz,self.touchdown),1)
        return score*.54+14.*ok-6*self.contact-4*self.strike-8*self.worst

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--n',type=int,default=256)
    cli.add_argument('--iters',type=int,default=160)
    cli.add_argument('--seed',type=int,default=8401)
    cli.add_argument('--std',type=float,default=.115)
    cli.add_argument('--init')
    cli.add_argument('--lr',type=float,default=.0006)
    cli.add_argument('--rebound',action='store_true')
    a=cli.parse_args()
    Double.rebound=a.rebound
    train(a,Double,14 if a.rebound else COUNT,40 if a.rebound else SIZE)
