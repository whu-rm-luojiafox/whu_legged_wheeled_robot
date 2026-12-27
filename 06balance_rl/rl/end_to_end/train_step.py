"""PPO residual over the existing launch prior. MJLab + per-substep shaft envelopes."""
import argparse, json, time, copy, hashlib
import numpy as np
import torch
from torch import nn
import mujoco
import xml.etree.ElementTree as ET
from drive import ROOT, R, selected
from drive_env import DriveTask, DEFAULT, spring_plant_xml, attitude, velocity
from history_policy import Actor
from step_skill import SEGMENTS, WIDTH, HISTORY, NIN, SCALE, NORM

def make_net(dim,outputs):
    return nn.Sequential(nn.Linear(dim,48),nn.Tanh(),nn.Linear(48,32),nn.Tanh(),nn.Linear(32,outputs))

def cuda(x):
    return torch.as_tensor(x,dtype=torch.float32,device='cuda')

class Steps(DriveTask):
    def __init__(self,n):
        xml=DEFAULT.apply_xml(ET.fromstring(spring_plant_xml()))
        world=xml.find('worldbody')
        step=world.find("geom[@name='step']")
        step.set('pos','2 0 .10')
        for lane,z in enumerate((0.,-.04),1):
            item=copy.deepcopy(step)
            item.set('name',f'lane_{lane}')
            item.set('pos',f'2 {lane*4} {z}')
            world.append(item)
        model=mujoco.MjModel.from_xml_string(ET.tostring(xml,encoding='unicode'))
        super().__init__(n,5,model=model)
        self.step_ids=[model.geom(name).id for name in ('step','lane_1','lane_2')]
        bank=np.load(ROOT/'runs'/'step_bank.npz')
        assert bank['drive_hash'].item()==hashlib.sha256(selected().read_bytes()).hexdigest()
        self.bank={k:cuda(bank[k]) for k in bank.files if k!='drive_hash'}
        self.drive=Actor(5).cuda()
        path=selected()
        self.drive.load_state_dict(torch.load(path.with_name(path.stem.replace('drive','checkpoint')+'.pt'),map_location='cpu',weights_only=True)['actor'])
        self.scale=cuda(SCALE)
        self.norm=cuda(NORM)
        self.enc=torch.eye(SEGMENTS,device='cuda')*2
        self.legs=[model.body(k).id for k in ['link_007','link_014']]
        self.zs=cuda([.2,.10,.06])
        self.noise=cuda([.008,.006,.002,.002,.004,.004,.006,.004])

    def initialize(self,it):
        w=self.w
        q,v=w.data.qpos,w.data.qvel
        w.sim.reset(self.ids)
        progress=min(1.,it/45)
        rand=lambda:torch.rand(self.n,device='cuda')
        idx=torch.randint(len(self.bank['speed']),(self.n,),device='cuda')
        get=lambda k:self.bank[k][idx]
        self.speed=get('speed')
        self.initial=get('height')
        lane=(rand()<.28).long()*(1+(rand()<.5).long())
        self.z=self.zs[lane]
        self.prior=get('prior')
        self.prev=get('last')
        self.friction=.78+.37*rand()
        self.spring=1+(.025+.025*progress)*(2*rand()-1)
        self.derate=1-.04*progress*rand()
        self.model.geom_friction[:,:,0]=self.friction[:,None]
        self.model.actuator_biasprm[:,6:8,0]=100*self.spring[:,None]
        self.bounds[:]=self.signs*self.specs[0]
        q[:]=get('q')
        v[:]=get('v')
        # Launch begins after a physically simulated preparation, not from rest.
        gap=self.speed*(.334+.02*get('ticks'))-get('dist')+(rand()-.5)*(.055+.07*progress)
        q[:,0]=get('offset')-gap
        q[:,1]=lane*4.
        w.data.ctrl[:,:6]=self.prev
        w.sim.forward()
        self.hist=torch.zeros(self.n,HISTORY,WIDTH,device='cuda')
        self.contact=torch.zeros_like(self.z)
        self.strike=torch.zeros_like(self.z)
        self.worst=torch.zeros_like(self.z)
        self.maxz=torch.zeros_like(self.z)
        self.touchdown=torch.zeros_like(self.z)
        self.obs(0)

    def obs(self,t):
        w=self.w
        q,v=w.data.qpos,w.data.qvel
        _,g=attitude(q)
        a,b,c=q[:,w.qp].reshape(-1,2,3).mean(1).unbind(1)
        u,r,s=v[:,w.qv].reshape(-1,2,3).mean(1).unbind(1)
        f=torch.stack((g[:,0],v[:,4],a,c,u,s,r*R-self.speed,g[:,2]),1)*self.norm
        f+=torch.randn_like(f)*self.noise
        if t==0:self.hist[:]=f[:,None]
        else:
            self.hist=self.hist.roll(-1,1)
            self.hist[:,-1]=f

    def state(self,k):
        w=self.w
        q,v=w.data.qpos,w.data.qvel
        extra=torch.stack(((self.speed-2.1)*5,(self.initial-.22)*8),1)
        x=torch.cat((self.enc[k].expand(self.n,-1),self.hist.flatten(1),extra),1)
        priv=torch.stack((q[:,0],q[:,2],v[:,0],v[:,2],self.z,self.friction,self.derate,self.spring,
                          self.contact,self.strike),1)
        return x,torch.cat((x,priv),1)

    def step_frame(self,u,t):
        w=self.w
        q,v=w.data.qpos,w.data.qvel
        body,support,duration=self.advance_frame(u)
        yaw,g=attitude(q)
        vel=velocity(v,yaw)
        pos=w.data.xpos[:,self.legs,:]
        z=pos[:,:,2].amin(1)-R
        edge=pos[:,:,0].amax(1)+R
        strike=(edge>0)&(edge<.12)&(z<self.z-.018)
        support=support&(z>self.z-.006)&(edge>.105)
        tilt=g[:,[0,2]].norm(dim=1)
        self.contact=torch.maximum(self.contact,body.float())
        self.strike=torch.maximum(self.strike,strike.float())
        self.worst=torch.maximum(self.worst,tilt)
        self.maxz=torch.maximum(self.maxz,z)
        self.touchdown+=support.float()
        smooth=((u-self.prev)*self.slew_scale).abs().mean(1)
        self.prev=u
        cost=3.5*tilt+9*(tilt-.14).relu()+.055*v[:,4].abs()+.12*smooth
        cost+=2.2*body+duration+1.4*strike+.38*(vel[:,0]-self.speed).abs().clamp_max(3)
        # Encourage clearance near the edge and controlled landing, not excess height.
        clear=torch.exp(-55*(edge-.045).square())*torch.tanh(16*(z-self.z-.025))
        reward=1.1*clear-cost-.045*vel[:,2].square()-.7*(g[:,1]<.7)
        if t>=17:
            reward+=.52*support+.5*torch.exp(-12*tilt)-.09*v[:,4].abs()
        if t>=28:
            reward+=.45*torch.exp(-2.8*(vel[:,0]-self.speed).abs())
        if t<27:self.obs(t+1)
        return reward

    def recover(self):
        w=self.w
        q,v=w.data.qpos,w.data.qvel
        wheel=lambda:q[:,self.wheels].mean(1)
        ref=wheel()
        heading=attitude(q)[0]
        height=torch.full_like(self.z,.25)
        score=0
        self.touchdown.zero_()
        for t in range(24):
            height+=(self.initial-height).clamp(-.0015,.0015)
            mean=wheel()
            ref+=.025*(mean-ref)+self.speed*.02/R
            yaw,g=attitude(q)
            cmd=torch.stack((self.speed,self.speed*0,height),1)
            prev=self.prev
            if not t:
                prev=q[:,w.qp].clone()
                prev[:,1::3]=0.
            frame=torch.cat((v[:,3:6],g,q[:,self.hip],v[:,w.qv],cmd,prev),1)
            if not t:self.history[:]=frame[:,None]
            else:
                self.history=self.history.roll(-1,1)
                self.history[:,-1]=frame
            extra=torch.stack(((mean-ref)*R,heading-yaw,self.speed*0),1)
            u=self.drive(torch.cat((self.history.flatten(1),extra),1))
            score+=self.step_frame(u,28+t)
        ok=(self.contact==0)&(self.strike==0)&(self.touchdown>=9)&(self.worst<.34)&(q[:,0]>.38)&(attitude(q)[1][:,1]>.985)
        score=score*.42+7.*ok-7*self.contact-6*self.strike-15*self.worst
        self.metrics=torch.stack((ok.float(),self.contact,self.strike,self.worst,self.maxz,self.touchdown),1)
        return score

    def apply(self,k,a):
        c,e,r=(a.tanh()*self.scale).unbind(1)
        delta=torch.stack((c+e,r,c-e),1).repeat(1,2)
        reward=-.05*a.square().sum(1)
        for t in (k*2,k*2+1):
            reward+=self.step_frame(self.prior[:,t]+delta,t)
        if k==SEGMENTS-1:reward+=self.recover()
        return reward

def save(net,folder,i,nin=NIN):
    model=nn.Sequential(net,nn.Tanh()).cpu().eval()
    torch.onnx.export(model,torch.zeros(1,nin),folder/f'step_{i}.onnx',input_names=['proprio'],
                      output_names=['correction'],opset_version=12,dynamo=False)
    torch.save(net.state_dict(),folder/f'step_{i}.pt')
    net.cuda().train()


def train(args,task=Steps,segments=SEGMENTS,nin=NIN,outputs=3):
    dest=ROOT/'runs'/args.tag
    dest.mkdir(exist_ok=False)
    torch.manual_seed(args.seed)
    env=task(args.n)
    policy=make_net(nin,outputs).cuda()
    nn.init.zeros_(policy[-1].weight)
    nn.init.zeros_(policy[-1].bias)
    if args.init:policy.load_state_dict(torch.load(ROOT/'runs'/args.init,map_location='cuda',weights_only=True))
    value=make_net(nin+10,1).cuda()
    opt=torch.optim.Adam([dict(params=policy.parameters(),lr=args.lr),dict(params=value.parameters(),lr=.002)])
    (dest/'config.json').write_text(json.dumps(vars(args),indent=2))
    start=time.perf_counter()
    for i in range(args.iters+1):
        data=[]
        std=max(.032,args.std-.00032*i)
        logp=lambda mu,a:-.5*((mu-a)/std).square().sum(-1)
        with torch.no_grad():
            env.initialize(i)
            for k in range(segments):
                x,p=env.state(k)
                mu=policy(x)
                a=mu+torch.randn_like(mu)*std if i else mu
                score=env.apply(k,a)
                data.append((x,p,a,logp(mu,a),score,value(p).flatten()))
            x,p,a,old,r,v=(torch.stack(x) for x in zip(*data))
            # A diverged world must never contaminate the other GAE targets.
            bad=~torch.isfinite(p).all(-1).all(0)|~torch.isfinite(r).all(0)|(r.abs().amax(0)>2000)
            invalid=int(bad.sum().item())
            if invalid>args.n*.01:raise ArithmeticError('unstable rollouts')
            if invalid:
                for z in (x,p,a,old,r,v):z[:,bad]=0.
                r[-1,bad]=-60.
                env.metrics[bad]=0.
            gae=future=0.
            adv=torch.zeros_like(r)
            for k in reversed(range(segments)):
                gae=r[k]+.995*(future+.96*gae)-v[k]
                future=v[k]
                adv[k]=gae
            target=(adv+v).flatten()
            adv=((adv-adv.mean(1,keepdim=True))/(adv.std(1,keepdim=True)+1e-6)).flatten()
            x,p,a,old=(t.flatten(0,1) for t in [x,p,a,old])
        if i:
            valid=(~bad).repeat(segments).nonzero(as_tuple=True)[0]
            for _ in range(4):
                for j in valid[torch.randperm(len(valid),device='cuda')].chunk(4):
                    mu=policy(x[j])
                    delta=logp(mu,a[j])-old[j]
                    ratio=delta.clamp(-12,12).exp()
                    actor=-torch.minimum(ratio*adv[j],ratio.clamp(.83,1.17)*adv[j]).mean()+.02*mu.square().mean()
                    critic=nn.functional.smooth_l1_loss(value(p[j]).flatten(),target[j])
                    opt.zero_grad(set_to_none=True)
                    (actor+critic).backward()
                    for net in [policy,value]:
                        nn.utils.clip_grad_norm_(net.parameters(),.7,error_if_nonfinite=True)
                    opt.step()
        row=dict(zip(('success_proxy','body','edge','peak_sin','rise','support_ticks'),env.metrics.mean(0).tolist()))
        row.update(iteration=i,seconds=round(time.perf_counter()-start,2),reward=r.sum(0).mean().item(),
                   episodes=i*args.n,std=std,invalid=invalid)
        with (dest/'metrics.jsonl').open('a') as fp:print(json.dumps(row,allow_nan=False),file=fp)
        if i%5==0:print(row,flush=True)
        if i%20==0 or i==args.iters:save(policy,dest,i,nin)

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--tag',required=True)
    parser.add_argument('--n',type=int,default=256)
    parser.add_argument('--iters',type=int,default=120)
    parser.add_argument('--seed',type=int,default=7827)
    parser.add_argument('--std',type=float,default=.11)
    parser.add_argument('--init')
    parser.add_argument('--lr',type=float,default=.0004)
    train(parser.parse_args())
