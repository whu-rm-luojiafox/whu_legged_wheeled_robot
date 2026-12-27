"""PPO on randomized stationary launches on a world-independent incline.

The 5-frame V3b, STEP02 and driving weights are frozen. New feedback is
trained against the nominal body motion on both level and sloping ground.
"""
import argparse,hashlib,math
import numpy as np
import torch
from train_manual import ManualTask
from train_step import train,cuda,make_net
from drive_env import attitude,velocity
from drive import ROOT,R
from manual_prior import REST,LAUNCH,SEGMENTS,NIN,reference
from bank_incline import incline,SLOPE,DECK
from landing_feedback import GAIN,SCALE4,REF
from manual_live import selected_manual

class LandingTask(ManualTask):
    def scene(self,xml):
        world=xml.find('worldbody')
        for name in ('platform1','platform2'):world.remove(world.find(f"geom[@name='{name}']"))
        deck=world.find("geom[@name='step']")
        deck.set('pos',f'0 8 {DECK-.1}')
        deck.set('size','3 3 .1')
        return incline(xml)

    def __init__(self,n):
        super().__init__(n)
        with np.load(ROOT/'runs/incline_starts.npz') as b:
            self.states={k:cuda(b[k]) for k in ('q','v','last','flat')}
        with np.load(REF) as ref:
            assert ref['base_hash'].item()==hashlib.sha256(selected_manual().read_bytes()).hexdigest()
            self.nom=cuda(ref['history'])
        self.base=make_net(NIN,3).cuda().eval()
        self.base.load_state_dict(torch.load(selected_manual().with_suffix('.pt'),map_location='cuda',weights_only=True))
        self.priors=cuda(reference(REST,0.))[None].expand(n,-1,-1)
        self.gain=cuda(GAIN)
        self.range4=cuda(SCALE4)
        self.noise*=.55

    def initialize(self,it):
        super().initialize(it)
        pick=torch.randint(len(self.states['q']),(self.n,),device='cuda')
        w=self.w
        w.data.qpos[:]=self.states['q'][pick]
        w.data.qvel[:]=self.states['v'][pick]
        self.flat=self.states['flat'][pick].bool()
        self.prev=self.states['last'][pick]
        self.speed.zero_()
        self.mode.zero_()
        self.goal.zero_()
        self.steer.zero_()
        self.prior=self.priors
        self.z=torch.where(self.flat,DECK,w.data.qpos[:,1]*math.tan(SLOPE))
        w.data.ctrl[:,:6]=self.prev
        w.sim.forward()
        self.obs(0)
        self.maxerr=torch.zeros_like(self.speed)

    def state(self,k):
        x,priv=super().state(k)
        self.baseobs=x
        diff=((self.hist-self.nom[k])*self.gain).clamp(-4.,4.)
        q=self.w.data.qpos[:,self.w.qp].reshape(self.n,2,3)
        lr=(q[:,0]-q[:,1])[:,[0,2]]*12.
        a=torch.cat((x[:,:SEGMENTS],diff.flatten(1),lr,x[:,[-3,-2]]),1)
        return a,torch.cat((a,priv[:,-10:]),1)

    def drive_command(self,t):
        if 36<=t<44:self.ref=self.w.data.qpos[:,self.wheels].mean(1)
        return super().drive_command(t)

    def simulate(self,t,delta):
        w=self.w
        u=(self.priors[:,t] if t<LAUNCH else self.drive_command(t))+delta
        body,both,duration=self.advance_frame(u)
        self.prev=u
        q,v=w.data.qpos,w.data.qvel
        yaw,g=attitude(q)
        vel=velocity(v,yaw)
        z=w.data.xpos[:,self.axes,2].amin(1)-R-self.z
        tilt=g[:,[0,2]].norm(dim=1)
        self.worst=torch.maximum(self.worst,tilt)
        self.contact=torch.maximum(self.contact,body.float())
        if t<=20:self.maxz=torch.maximum(self.maxz,z)
        if t>=24:self.touchdown+=both.float()
        reward=-6.*body-4.*duration-14.*(tilt-.20).relu()
        if t<21:
            # Track the nominal pitch and pitch rate to avoid large angular
            # momentum even before the first tyre touches the ground.
            k=(t+2)//2
            target=self.nom[k,-1 if t%2 else -2]
            err=(g[:,0]-target[0]/7.).abs()
            rate=(v[:,4]-target[1]/.4).abs()
            reward+=1.2*torch.exp(-24*err-1.1*rate)-3*err-.24*rate
            if t==15:reward+=2*torch.tanh(15*(z-.23))
        else:
            reward+=1.15*torch.exp(-13*tilt)+.42*both-5*tilt-.18*v[:,4].abs()
            reward-=.11*vel[:,0].abs()+.12*v[:,5].abs()+.1*vel[:,2].abs()
            self.maxerr=torch.maximum(self.maxerr,tilt)
        if t<2*SEGMENTS-1:self.obs(t+1)
        return reward

    def apply(self,k,a):
        c,e,w=(self.base(self.baseobs).tanh()*self.limits[k]+a.tanh()*self.range4[k]).unbind(1)
        du=torch.stack((c+e,w,c-e),1).repeat(1,2)
        r=self.simulate(k*2,du)+self.simulate(k*2+1,du)-.08*a.square().sum(1)
        if k==SEGMENTS-1:
            for t in range(2*SEGMENTS,72):r+=.24*self.simulate(t,0.)
            up=attitude(self.w.data.qpos)[1][:,1]
            ok=(self.contact==0)&(self.touchdown>=28)&(self.maxz>.2)&(self.worst<.34)&(up>.99)
            r+=9*ok-14*self.contact-12*self.maxerr-10*(self.maxz<.20)
            self.metrics=torch.stack((ok.float(),self.contact,self.strike,self.worst,self.maxz,self.touchdown),1)
        return r

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--n',type=int,default=384)
    cli.add_argument('--iters',type=int,default=100)
    cli.add_argument('--seed',type=int,default=45497)
    cli.add_argument('--std',type=float,default=.073)
    cli.add_argument('--lr',type=float,default=.00049)
    cli.add_argument('--init')
    train(cli.parse_args(),LandingTask,SEGMENTS,NIN)
