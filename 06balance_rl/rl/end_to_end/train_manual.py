"""Manual V3: joint launch + immediate landing PPO, frozen H5 driving baseline."""
import argparse,copy,hashlib
import xml.etree.ElementTree as ET
import torch
import mujoco
from manual_prior import *
from drive import selected
from drive_env import DriveTask,DEFAULT,spring_plant_xml,attitude,velocity
from history_policy import Actor
from step_skill import selected_step,NORM,SCALE
from train_step import cuda,make_net,train

class ManualTask(DriveTask):
    mixed=False
    def scene(self,xml):
        return xml
    def __init__(self,n):
        xml=DEFAULT.apply_xml(ET.fromstring(spring_plant_xml()))
        world=xml.find('worldbody')
        box=world.find("geom[@name='step']")
        for i,h in enumerate((.2,.1,.06)):
            g=copy.deepcopy(box) if i else box
            if i:
                g.set('name',f'platform{i}')
                world.append(g)
            g.set('pos',f'4 {4*i} {h-.1}')
            g.set('size','4 1.65 .1')
        model=mujoco.MjModel.from_xml_string(ET.tostring(self.scene(xml),encoding='unicode'))
        super().__init__(n,5,model=model)
        # Flat landings and raised platforms both count as support.
        import warp as wp
        kinds=self._kind.numpy().copy()
        kinds[self.ground]=4
        self._kind=wp.array(kinds,dtype=int,device=self.w.sim.wp_device)
        self._contacts=(*self._contacts[:-1],self._kind)
        path=selected()
        bank=np.load(ROOT/'runs/manual_bank_v3.npz')
        assert bank['drive_hash'].item()==hashlib.sha256(path.read_bytes()).hexdigest()
        self.bank={k:cuda(bank[k]) for k in bank.files if k!='drive_hash'}
        self.drive=Actor(5).cuda().eval()
        self.drive.load_state_dict(torch.load(path.with_name(path.stem.replace('drive','checkpoint')+'.pt'),
                                   map_location='cuda',weights_only=True)['actor'])
        self.old=make_net(40,3).cuda().eval()
        self.old.load_state_dict(torch.load(selected_step().with_suffix('.pt'),map_location='cuda',weights_only=True))
        self.scale,self.norm=cuda(SCALE),cuda(NORM)
        self.noise=cuda([.008,.006,.002,.002,.004,.004,.006,.004,.004,.004])
        self.basis=torch.eye(SEGMENTS,device='cuda')*2.
        self.limits=cuda(LIMITS)
        self.axes=[model.body(k).id for k in ('link_007','link_014')]
        self.levels=cuda([.2,.1,.06,0.])

    def initialize(self,it):
        w=self.w
        q,v=w.data.qpos,w.data.qvel
        w.sim.reset(self.ids)
        rand=lambda:torch.rand(self.n,device='cuda')
        idx=torch.randint(len(self.bank['speed']),(self.n,),device='cuda')
        for name in ('speed','mode','goal','prior'):
            setattr(self,name,self.bank[name][idx])
        self.prev=self.bank['last'][idx]
        # Never select the prior or policy observation by terrain.
        lane=torch.where((self.mode==CRUISE)&(rand()<.68),
                         (rand()<.27).long()*(1+(rand()<.50).long()),3)
        if self.mixed:
            # Randomized 6/10/20 cm touchdown during acceleration. Keep the
            # very slow launches on flat ground; at low speeds a vertical
            # face may already be inside the chassis at the first frame.
            ramp=(self.mode==RAMP)&(self.speed>1.33)&(rand()<.77)
            alt=torch.where(rand()<.75,0,1+(rand()<.5).long())
            lane=torch.where(ramp,alt,lane)
        self.z=self.levels[lane]
        q[:]=self.bank['q'][idx]
        v[:]=self.bank['v'][idx]
        q[:,0]=self.bank['offset'][idx]-(.334+(rand()-.5)*.034)*self.speed
        if self.mixed:
            q[:,0]+=torch.where(self.mode==RAMP,self.speed*.038,0.)
        q[:,1]=lane*4.+(rand()-.5)*.20
        p=min(1.,(it+12)/56.)
        self.friction=.84+.30*rand()
        self.spring=1+.04*p*(rand()*2-1)
        self.derate=1-.035*p*rand()
        self.model.geom_friction[:,:,0]=self.friction[:,None]
        self.model.actuator_biasprm[:,6:8,0]=100*self.spring[:,None]
        self.bounds[:]=self.signs*self.specs[0]
        w.data.ctrl[:,:6]=self.prev
        w.sim.forward()
        self.release=torch.where(rand()<.55,3.+rand()*44.,999.)
        if self.mixed:
            self.release=torch.where(rand()<.56,1.+rand()*19.,self.release)
        self.steer=torch.where(rand()<.24,(rand()-.5)*2.,0.)
        self.history.zero_()
        self.touchdown=torch.zeros_like(self.speed)
        self.contact=torch.zeros_like(self.speed)
        self.strike=torch.zeros_like(self.speed)
        self.worst=torch.zeros_like(self.speed)
        self.maxz=torch.zeros_like(self.speed)
        self.hist=torch.zeros(self.n,HISTORY,WIDTH,device='cuda')
        self.obs(0)

    def obs(self,t):
        w=self.w
        q,v=w.data.qpos,w.data.qvel
        _,g=attitude(q)
        a,_,b=q[:,w.qp].reshape(-1,2,3).mean(1).unbind(1)
        u,r,s=v[:,w.qv].reshape(-1,2,3).mean(1).unbind(1)
        f=torch.stack((g[:,0],v[:,4],a,b,u,s,r*R-self.speed,g[:,2]),1)*self.norm
        f=torch.cat((f,v[:,[3,5]]*.35),1)
        f+=torch.randn_like(f)*self.noise
        if not t:self.hist[:]=f[:,None]
        else:
            self.hist=self.hist.roll(-1,1)
            self.hist[:,-1]=f

    def requested(self,t):
        return self.goal*(self.release>t), self.steer*float(t>=34)

    def state(self,k):
        q,v=self.w.data.qpos,self.w.data.qvel
        goal,turn=self.requested(k*2)
        extra=torch.stack((self.speed/2.2,goal/2.2,turn*.5,self.mode-1),1)
        x=torch.cat((self.basis[k].expand(self.n,-1),self.hist.flatten(1),extra),1)
        priv=torch.stack((q[:,0],q[:,2],v[:,0],v[:,2],self.z,self.friction,self.derate,
                          self.spring,self.contact,self.strike),1)
        return x,torch.cat((x,priv),1)

    def drive_command(self,t):
        w=self.w
        q,v=w.data.qpos,w.data.qvel
        yaw,g=attitude(q)
        wheel=q[:,self.wheels].mean(1)
        goal,turn=self.requested(t)
        if t==LAUNCH:
            self.ref=wheel
            self.yaw_ref=yaw
            self.height=.24+.01*(self.mode==CRUISE)
            self.drive_v=self.speed
            self.turn=torch.zeros_like(self.speed)
            last=q[:,w.qp].clone()
            last[:,1::3]=0.
        else:
            last=self.prev
        if self.mixed:
            brake=(self.mode==CRUISE)&(goal==0.)&(turn==0.)
            new_v=(self.drive_v-.45).clamp_min(0.) if t==LAUNCH else torch.where(
                self.drive_v>.03,(self.drive_v-.030).clamp_min(.03),self.drive_v)
            self.drive_v=torch.where(brake,new_v,self.drive_v)
        prev=self.drive_v
        self.drive_v=prev+(goal-prev).clamp(-.03,.03)
        self.turn+=(turn-self.turn).clamp(-.08,.08)
        self.height+=(.22-self.height).clamp(-.0015,.0015)
        self.ref=self.ref+(prev!=0)*.025*(wheel-self.ref)
        self.ref=torch.where((self.drive_v==0)&((prev!=0)|(self.turn!=0)),wheel,self.ref)+self.drive_v*.02/R
        self.yaw_ref=self.yaw_ref+self.turn*.02
        cmd=torch.stack((self.drive_v,self.turn,self.height),1)
        f=torch.cat((v[:,3:6],g,q[:,self.hip],v[:,w.qv],cmd,last),1)
        if t==LAUNCH:self.history[:]=f[:,None]
        else:
            self.history=self.history.roll(-1,1)
            self.history[:,-1]=f
        error=self.yaw_ref-yaw
        extra=torch.stack(((wheel-self.ref)*R,torch.atan2(error.sin(),error.cos()),
                           ((self.drive_v==0)&(self.turn==0)).float()),1)
        return self.drive(torch.cat((self.history.flatten(1),extra),1))

    def advance(self,t,delta):
        w=self.w
        if t<LAUNCH:
            if t%2==0:
                x=torch.cat((self.basis[t//2,:14].expand(self.n,-1),self.hist[:,-3:,:8].flatten(1),
                           ((self.speed-2.1)*5)[:,None],torch.zeros_like(self.speed[:,None])),1)
                c,e,r=(self.old(x).tanh()*self.scale).unbind(1)
                self.correction=torch.stack((c+e,r,c-e),1).repeat(1,2)*(self.mode==CRUISE)[:,None]
            u=self.prior[:,t]+self.correction+delta
        else:u=self.drive_command(t)+delta
        smooth=((u-self.prev)*self.slew_scale).abs().mean(1)
        self.prev=u
        body,load,duration=self.advance_frame(u)
        q,v=w.data.qpos,w.data.qvel
        yaw,g=attitude(q)
        vel=velocity(v,yaw)
        pos=w.data.xpos[:,self.axes]
        bottom=pos[:,:,2].amin(1)-R
        edge=pos[:,:,0].amax(1)+R
        strike=(self.z>.01)&(edge>0)&(edge<.11)&(bottom<self.z-.016)
        tilt=g[:,[0,2]].norm(dim=1)
        self.worst=torch.maximum(self.worst,tilt)
        self.contact=torch.maximum(self.contact,body.float())
        self.strike=torch.maximum(self.strike,strike.float())
        if t<LAUNCH:self.maxz=torch.maximum(self.maxz,bottom)
        support=load&(bottom>=self.z-.008)&((self.z<.01)|(edge>.10))
        if t>=LAUNCH:self.touchdown+=support.float()
        cost=4.*tilt+11.*(tilt-.145).relu()+.05*v[:,4].abs()+.11*smooth+4*body+3*duration+2*strike
        reward=-cost-.04*vel[:,2].square()
        if t<=17:reward+=.65*float(np.exp(-.16*(t-15)**2))*torch.tanh(15*(bottom-.21))
        if t>17:
            reward+=.5*support+.52*torch.exp(-12*tilt)-.11*v[:,4].abs()
            reward-=.12*(load*vel[:,2].abs())
        if t>=LAUNCH:
            reward+=.4*torch.exp(-2.*(vel[:,0]-self.drive_v).abs())-.07*(v[:,5]-self.turn).abs()
        if self.mixed and t>=LAUNCH:
            stop=self.release<=t
            excess=(vel[:,0].abs()-self.drive_v.abs()).relu()
            reward-=stop*(.55*excess+.14*vel[:,0].abs())
            reward-=.45*load*vel[:,2].abs()
            # The critic and score may use displacement. The exported actor
            # only sees sensor history and the current operator reference.
            reward-=stop*(self.z>.0)*1.6*(q[:,0]-1.65).relu()
        if t<LAUNCH+RECOVER-1:self.obs(t+1)
        return reward

    def apply(self,k,a):
        c,e,w=(a.tanh()*self.limits[k]).unbind(1)
        delta=torch.stack((c+e,w,c-e),1).repeat(1,2)
        r=-.12*a.square().sum(1)
        for t in (2*k,2*k+1):r+=self.advance(t,delta)
        if k==SEGMENTS-1:
            tail_score=0.
            for t in range(LAUNCH+RECOVER,LAUNCH+80):
                tail_score+=self.advance(t,0.)
            up=attitude(self.w.data.qpos)[1][:,1]
            ok=((self.contact==0)&(self.strike==0)&(self.touchdown>=36)&
                (self.maxz>.2)&(self.worst<.34)&(up>.99))
            if self.mixed:
                v=velocity(self.w.data.qvel,attitude(self.w.data.qpos)[0])[:,0]
                stopped=(self.release<20.)&(self.z>0.)
                ok=ok&(~stopped|((self.w.data.qpos[:,0]<1.92)&(v.abs()<.25)))
            r+=.22*tail_score+12*ok-15*self.contact-7*self.strike-20*self.worst-12*(self.maxz<.20)
            self.metrics=torch.stack((ok.float(),self.contact,self.strike,self.worst,self.maxz,self.touchdown),1)
        return r

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--n',type=int,default=256)
    cli.add_argument('--iters',type=int,default=100)
    cli.add_argument('--seed',type=int,default=24613)
    cli.add_argument('--std',type=float,default=.070)
    cli.add_argument('--lr',type=float,default=.00032)
    cli.add_argument('--init')
    cli.add_argument('--mixed',action='store_true',help='Accelerating platform entries and operator braking')
    args=cli.parse_args()
    ManualTask.mixed=args.mixed
    train(args,ManualTask,SEGMENTS,NIN)
