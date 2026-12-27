"""V7 independent takeoff PPO, short variable-duration loaded stroke to flight.
Teacher states are only loss targets. MJLab never resets at the handoff.
"""
import argparse
from hashlib import sha256
import json
import numpy as np
import torch
from drive import ROOT, R
from drive_env import attitude
from train_manual import ManualTask
from train_step import train, cuda
from stroke7 import SPAN, NIN, SCALE, length, planned, history, FILE, ACCEL
from bank7 import BANK

DECISIONS=18


class StrokeTask(ManualTask):
    accelerating=False
    def __init__(self,n):
        super().__init__(n)
        b=np.load(BANK)
        self.bank={k:cuda(b[k]) for k in ('q','v','speed','height','mode','goal','target','last')}
        plans,ns=[],[]
        for j,(mode,h,v,teacher) in enumerate(zip(b['mode'],b['height'],b['speed'],b['path'])):
            x=planned(mode,h,v,self.accelerating)
            n=len(x)-8
            ns.append(n)
            if self.accelerating and mode==1 and n:
                change=min(2.2-v,.03*(n+2))
                teacher=teacher.copy()
                teacher[:,1::3]+=change/R
                self.bank['target'][j,:,2]+=change
            # All worlds run for 28 frames. For a short stroke hold the end of
            # the teacher only after its final scored frame.
            plans.append(np.concatenate((x,teacher[8:],np.tile(teacher[-1],(DECISIONS-8-n,1)))))
        self.bank['plan']=cuda(np.array(plans))
        self.bank['n']=cuda(ns).long()
        self.bank['hist']=cuda(np.stack([history(f,v) for f,v in zip(b['history'],b['speed'])]))
        self.basis=cuda(np.eye(SPAN)*2)
        self.scale=cuda(SCALE)
        self.weight=cuda([36.,50.,4.,5.,3.])
        self.neg=cuda([1.,.04,1.]*2)

    def initialize(self,it):
        w=self.w
        w.sim.reset(self.ids)
        idx=torch.randint(len(self.bank['speed']),(self.n,),device='cuda')
        for k in ('speed','height','mode','goal','target','hist','plan'):
            setattr(self,k,self.bank[k][idx])
        self.pre=self.bank['n'][idx]
        self.prev=self.bank['last'][idx]
        self.last_delta=torch.zeros_like(self.prev)
        self.contact=torch.zeros_like(self.speed)
        self.worst=self.contact.clone()
        self.maxz=self.contact.clone()
        self.hit=self.contact.clone()
        self.good=self.contact.clone()
        q,v=w.data.qpos,w.data.qvel
        q[:]=self.bank['q'][idx]
        v[:]=self.bank['v'][idx]
        q[:,0]=-3.
        q[:,1]=-4.   # flat lane, no surface location in policy inputs
        rand=lambda: torch.rand(self.n,device='cuda')
        c=min(1.,(it+10)/70.)
        self.friction=.82+.36*rand()
        self.spring=1.+.035*c*(2*rand()-1)
        self.derate=1.-.025*c*rand()
        self.delay=rand()<.06*c
        self.model.geom_friction[:,:,0]=self.friction[:,None]
        self.model.actuator_biasprm[:,6:8,0]=100*self.spring[:,None]
        self.bounds[:]=self.signs*self.specs[0]
        w.data.ctrl[:,:6]=self.prev
        w.sim.forward()
        self.obs(1)

    def state(self,k):
        q,v=self.w.data.qpos,self.w.data.qvel
        extra=torch.stack((self.speed/2.2,(self.height-.22)*8,self.mode-1,self.goal/2.2),1)
        x=torch.cat((self.basis[min(k,SPAN-1)].expand(self.n,-1),self.hist.flatten(1),extra),1)
        priv=torch.stack((q[:,2],v[:,0],v[:,2],self.pre*.1,self.friction,self.spring,
                          self.derate,self.delay.float(),self.contact,self.worst),1)
        return x,torch.cat((x,priv),1)

    def advance7(self,t,delta):
        k=t-self.pre
        w=self.w
        u=self.plan[:,t]+delta
        diff=(u-self.prev)*self.neg
        jerk=(diff-self.last_delta).abs()
        smooth=.18*diff.abs().mean(1)+.12*jerk[:,[0,2,3,5]].mean(1)+.04*jerk[:,[1,4]].mean(1)
        self.last_delta=diff
        body,_,duration=self.advance_frame(u,torch.where(self.delay[:,None],self.prev,u))
        self.prev=u
        q,v=w.data.qpos,w.data.qvel
        _,g=attitude(q)
        tilt=g[:,[0,2]].norm(dim=1)
        bottom=w.data.xpos[:,self.axes,2].amin(1)-R
        self.contact=torch.maximum(self.contact,body.float())
        self.worst=torch.maximum(self.worst,tilt)
        self.maxz=torch.maximum(self.maxz,bottom)
        state=torch.stack((q[:,2],-g[:,0],v[:,0],v[:,2],v[:,4]),1)
        err=((state-self.target[self.ids,k.clamp(0,19),:5])*self.weight).abs()
        # Track the *moving* launch, emphasizing the airborne attitude and
        # angular velocity. There is no fixed leg-length target or height test.
        track=err.clamp_max(8.).mean(1)
        cost=6.*body+8.*duration+8.*(tilt-.23).relu()+smooth+.3*tilt
        r=-cost-torch.where(k>=7,1.1*track,torch.where(k>=3,.15*track,0.))
        r+=(k>=8)*(.6*torch.tanh(14*(bottom-.13))+.4*torch.exp(-track))
        final=k==17
        self.hit=torch.where(final,track,self.hit)
        self.good=torch.where(final,((bottom>.20)&(tilt<.14)&(v[:,4].abs()<1.4)&(self.contact==0)).float(),self.good)
        r+=final*(5*self.good-4*self.contact-3*track-6*(.23-self.maxz).relu())
        if t<DECISIONS-1:self.obs(t+1)
        return torch.where(k<=17,r,0.)

    def apply(self,k,a):
        c,e,w=(a.tanh()*self.scale).unbind(1)
        active=(k<self.pre+8)
        delta=torch.stack((c+e,w,c-e),1).repeat(1,2)*active[:,None]
        r=self.advance7(k,delta)-.10*a.square().sum(1)
        if k==DECISIONS-1:
            for t in range(DECISIONS,DECISIONS+10):
                r+=self.advance7(t,0.)
            self.metrics=torch.stack((self.good,self.contact,self.hit,self.worst,self.maxz,
                                      self.pre.float()),1)
        return r


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',default='launch7_a')
    cli.add_argument('--n',type=int,default=384)
    cli.add_argument('--iters',type=int,default=120)
    cli.add_argument('--seed',type=int,default=71045)
    cli.add_argument('--std',type=float,default=.096)
    cli.add_argument('--lr',type=float,default=.00045)
    cli.add_argument('--init')
    cli.add_argument('--accelerating',action='store_true')
    cli.set_defaults(stroke_sha=sha256(FILE.read_bytes()).hexdigest(),
        bank_sha=sha256(BANK.read_bytes()).hexdigest(),
        metrics_note='success_proxy is airborne state only. edge = normalized flight error. support_ticks = extra prefix ticks.')
    args=cli.parse_args()
    if args.accelerating:
        DECISIONS=22
        StrokeTask.accelerating=True
        args.acceleration_sha=sha256(ACCEL.read_bytes()).hexdigest()
    train(args,StrokeTask,DECISIONS,NIN)
