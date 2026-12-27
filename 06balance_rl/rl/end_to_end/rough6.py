"""V6 blind rough driving. Terrain, loads and base motion are training-only labels."""
import copy
import xml.etree.ElementTree as ET
import mujoco as mj
import torch
import warp as wp
from drive_env import DriveTask,DEFAULT,spring_plant_xml,attitude,velocity,envelope,SUBSTEPS
from drive import DT,R,LEAK

# Signed obstacle height, upward and downward lanes. Last lane has four risers.
LEVELS=(0.,.012,.02,.03,.04,.06,.08,.10,-.04,-.10,-.20,.025)
REPEAT=len(LEVELS)-1

def terrain_model(levels=LEVELS,risers=4):
    xml=DEFAULT.apply_xml(ET.fromstring(spring_plant_xml()))
    world=xml.find('worldbody')
    box=world.find("geom[@name='step']")
    world.remove(box)
    for i,h in enumerate(levels):
        if i==0:continue
        count=risers if i==REPEAT else 1
        for j in range(count):
            g=copy.deepcopy(box)
            x0=-5 if h<0 else j*.35
            x1=0 if h<0 else (j+1)*.35 if j+1<count else 6
            g.set('name','step' if i==1 else f'lane_{i}_{j}')
            g.set('size',f'{(x1-x0)/2} 1.7 .10')
            g.set('pos',f'{(x1+x0)/2} {i*5} {abs(h)*(j+1)-.10}')
            world.append(g)
    return mj.MjModel.from_xml_string(ET.tostring(xml,encoding='unicode'))

@wp.kernel
def _contacts6(pairs:wp.array(dtype=wp.vec2i), world:wp.array(dtype=int),
               dist:wp.array(dtype=float), count:wp.array(dtype=int),
               kind:wp.array(dtype=int), frame:wp.array(dtype=wp.mat33),
               addr:wp.array2d(dtype=int), forces:wp.array2d(dtype=float),
               dim:wp.array(dtype=int), tick:int, out:wp.array2d(dtype=float)):
    i=wp.tid()
    if i>=count[0] or dist[i]>0.0:
        return
    w=world[i]
    a=pairs[i][0]
    b=pairs[i][1]
    if w<0 or w>=out.shape[0] or a<0 or b<0:
        return
    lo=wp.min(kind[a],kind[b])
    hi=wp.max(kind[a],kind[b])
    if hi<3 or lo>2:
        return
    # Pyramidal friction. The sum of the nonnegative edge forces is the normal force.
    n=wp.max(1,2*(dim[i]-1))
    f=float(0.)
    for j in range(n):
        k=addr[i,j]
        if k>=0 and k<forces.shape[1]:
            f+=forces[w,k]
    if f<=1.0:
        return
    if lo==0:
        wp.atomic_add(out,w,tick,f)
    elif wp.abs(frame[i][0,2])>.80:
        wp.atomic_max(out,w,SUBSTEPS+lo-1,float(tick+1))
    else:
        wp.atomic_max(out,w,SUBSTEPS+2,f)

class RoughTask(DriveTask):
    def __init__(self,n,curriculum=100,stairs=False):
        self.clean_landing=False
        self.stable_steps=torch.zeros(n,device='cuda')
        self.curriculum=curriculum
        self.it=0
        self.stairs=stairs
        self.risers=5 if stairs else 4
        levels=LEVELS[:-1]+(.03,) if stairs else LEVELS
        self.run_m=.35*(self.risers-1)
        self.climb_m=levels[REPEAT]*self.risers
        self.levels=torch.tensor(levels,device='cuda')
        self.lane=torch.zeros(n,dtype=torch.long,device='cuda')
        for k in ('hold','stuck','bad','crossed','hit','progress','finish','edge','hit_age'):
            setattr(self,k,torch.zeros(n,device='cuda'))
        self.labels=torch.zeros(n,5,device='cuda')
        super().__init__(n,5,terrain_model(levels,self.risers))
        assert self.w.m.opt.cone==mj.mjtCone.mjCONE_PYRAMIDAL
        c=self.w.data.struct.contact
        self._args=(*self._contacts,c.frame,c.efc_address,self.w.data.struct.efc.force,c.dim)
        self.samples=torch.zeros(n,SUBSTEPS+3,device='cuda')
        self._out=wp.from_torch(self.samples)
        self.wheel_ids=[self.w.m.body(k).id for k in ('link_007','link_014')]

    def reset(self,ids):
        if not len(ids):return
        super().reset(ids)
        w=self.w
        r=lambda:torch.rand(len(ids),device='cuda')
        level=min(1.,self.it/max(1,self.curriculum))
        pick=r()
        lane=(1+r()*(4+int(3*level+.01))).long()
        lane=torch.where(pick<.20,0,lane)
        lane=torch.where((pick>=.20)&(pick<.32),REPEAT,lane)
        lane=torch.where((pick>=.32)&(pick<.46),8+(r()*(1+int(2*level+.01))).long(),lane)
        self.lane[ids]=lane
        h=self.levels[lane]
        self.finish[ids]=torch.where(lane==REPEAT,self.run_m,0.)
        self.edge[ids]=torch.where(lane==REPEAT,self.climb_m,h.clamp_min(0))
        yaw=(r()-.5)*(.14+level*.38)*(lane>0)
        pitch=(r()-.5)*.035
        cy,sy=(.5*yaw).cos(),(.5*yaw).sin()
        cp,sp=pitch.cos(),pitch.sin()
        x=-.75-1.94*r()
        q=w.data.qpos
        q[ids,0]=x
        q[ids,1]=lane*5.+x*yaw.tan()+.24*(r()-.5)
        q[ids,2]+=(-h).clamp_min(0.)
        q[ids,3:7]=torch.stack((cy*cp,-sy*sp,cy*sp,sy*cp),1)
        self.yaw_ref[ids]=yaw
        self.leg[ids]=torch.where(r()<.36,.22,.19+.135*r())
        self.hold[ids]=10+24*r()
        self.goal[ids]=torch.where(r()<.45,2.,.9+1.30*r())
        self.spin[ids]=0.
        self.until[ids]=0.
        for buf in (self.bad,self.stuck,self.hit,self.crossed,self.hit_age,self.stable_steps):
            buf[ids]=0.
        self.progress[ids]=x
        self.labels[ids]=0.
        self.prev[ids]=w.nominal[w.qp]
        w.data.ctrl[ids,:6]=self.prev[ids]
        self.bounds[ids]=self.signs*self.specs[0]
        w.sim.forward()

    def obs(self,it):
        self.it=it
        w=self.w
        q,v=w.data.qpos,w.data.qvel
        r=lambda:torch.rand(self.n,device='cuda')
        flat=self.lane==0
        switch=(self.age>=self.until)&flat
        mode=r()
        sign=torch.where(r()<.5,-1.,1.)
        self.goal=torch.where(switch,sign*((mode>.25)&(mode<.85))*2.2*r(),self.goal)
        self.spin=torch.where(switch,(mode<.25)*sign*(.6+7.4*r()),self.spin)
        self.leg=torch.where(switch,.17+.17*r(),self.leg)
        self.until=torch.where(switch,self.age+70+85*r(),self.until)
        old=self.speed
        self.speed=old+(self.goal*(self.age>=self.hold)-old).clamp(-.03,.03)
        self.turn+=(self.spin-self.turn).clamp(-.08,.08)
        self.height+=(self.leg-self.height).clamp(-.0015,.0015)
        mean=q[:,self.wheels].mean(1)
        self.ref+=(old!=0)*LEAK*(mean-self.ref)
        self.ref=torch.where((self.speed==0)&((old!=0)|(self.turn!=0)),mean,self.ref)+self.speed*DT/R
        self.yaw_ref+=self.turn*DT
        yaw,g=attitude(q)
        err=self.yaw_ref-yaw
        cmd=torch.stack((self.speed,self.turn,self.height),1)
        frame=torch.cat((v[:,3:6],g,q[:,self.hip],v[:,w.qv],cmd,self.prev),1)
        frame+=torch.randn_like(frame)*self.sigma
        self.history=torch.roll(self.history,-1,1)
        self.history[:,-1]=frame
        self.history=torch.where((self.age==0)[:,None,None],frame[:,None],self.history)
        extra=torch.stack(((mean-self.ref)*R,torch.atan2(err.sin(),err.cos()),((self.speed==0)&(self.turn==0)).float()),1)
        x=torch.cat((self.history.flatten(1),extra),1)
        truth=velocity(v,yaw)
        params=torch.stack((self.friction,self.spring,self.derate,self.delay),1)
        # The critic knows the terrain. The observation tensor ends at the three drive flags.
        route=torch.stack((self.levels[self.lane]*5,q[:,0].clamp(-1,1),self.finish,
                           self.hit,self.crossed,self.bad/8,flat.float()),1)
        priv=torch.cat((truth,params,w.data.ten_length[:,:2],w.data.actuator_force[:,:6]*.05,route,self.labels),1)
        return x,priv

    def step(self,targets):
        w=self.w
        q,v=w.data.qpos,w.data.qvel
        u=torch.where(((self.delay>0)&(self.age>0))[:,None],self.prev,targets)
        self.samples.zero_()
        w.data.ctrl[:,:6]=u
        with wp.ScopedStream(wp.stream_from_torch(torch.cuda.current_stream())):
            for j in range(SUBSTEPS):
                if j==4:w.data.ctrl[:,:6]=targets
                self.bounds[:]=envelope(v[:,w.qv],self.signs,self.specs)*self.derate[:,None,None]
                w.sim.step()
                wp.launch(_contacts6,dim=len(self._args[0]),inputs=(*self._args,j,self._out),device=w.sim.wp_device)
        self.age+=1
        yaw,g=attitude(q)
        vel=velocity(v,yaw)
        force=self.samples[:,:SUBSTEPS]
        body=(force>1.).any(1)
        duration=(force>1.).float().mean(1)
        impulse=force.sum(1)*.00125
        face=self.samples[:,-1]>1.
        foot=self.samples[:,SUBSTEPS:SUBSTEPS+2]==SUBSTEPS
        both=foot.all(1)
        wheel=v[:,[w.qv[1],w.qv[4]]]*R
        self.labels=torch.cat((foot.float(),(wheel-vel[:,:1]).clamp(-3,3),vel[:,2:3].clamp(-3,3)),1)
        rough=self.lane!=0
        x=q[:,0]
        dv=(vel[:,0]-self.speed).abs()
        dw=(v[:,5]-self.turn).abs()
        dh=(w.data.ten_length[:,:2]-self.height[:,None]).abs().mean(1)
        torque=w.data.actuator_force[:,:6]
        cap=torch.where(torque>0,self.bounds[:,:,1],-self.bounds[:,:,0])
        sat=(torque.abs()>.98*cap.clamp_min(.05)).float().mean(1)
        power=(torque*v[:,w.qv]).abs().sum(1)
        slew=((targets-self.prev)*self.slew_scale).abs().mean(1)
        self.prev=targets.clone()
        tilt=g[:,[0,2]].norm(dim=1)
        self.bad=torch.where(g[:,1]<.955,self.bad+1,0.)
        self.stuck=torch.where(rough&(self.speed>.8)&(vel[:,0]<.16)&(x>-.5),self.stuck+1,0.)
        new_hit=body&(self.hit==0)
        self.hit=torch.maximum(self.hit,body.float())
        self.hit_age=torch.where(body,self.hit_age+1.,0.)
        feet=w.data.xpos[:,self.wheel_ids]
        top=(feet[:,:,0].amin(1)>self.finish+.10)&(feet[:,:,2].amin(1)>self.edge+R-.02)
        stable=both&(~body)&(tilt<.135)&(dv<.6)&(v[:,3:5].norm(dim=1)<1.05)
        crossed=rough&top&stable&(self.crossed==0)
        if self.clean_landing:
            # Require 80 ms of loaded, controlled progress past the last riser.
            # A scraped crossing can earn recovery reward but never clean credit.
            qualify=rough&top&stable&(dv<.4)&(dw<.6)&(tilt<.10)
            self.stable_steps=torch.where(qualify,self.stable_steps+1.,0.)
            crossed=qualify&(self.stable_steps>=4)&(self.hit==0)&(self.crossed==0)
        self.crossed=torch.maximum(self.crossed,crossed.float())
        progress=(x-self.progress).clamp(0,.065)
        self.progress=torch.maximum(x,self.progress)
        fall=(g[:,1]<.64)|(q[:,2]<.09)|(self.bad>=8)|(self.stuck>=30)|(self.hit_age>=14)
        zone=rough&(x>-.16)&(x<self.finish+.65)
        r=(1.3*torch.exp(-2*dv)+.5*torch.exp(-1.6*dw)+.55*torch.exp(-17*dh)+
           .7*torch.exp(-6*tilt)-.35*dv.clamp_max(3)-.1*dw.clamp_max(6)-
           .07*v[:,3:5].norm(dim=1).clamp_max(9)-.5*slew-.00065*power.clamp_max(800)-.25*sat)
        r+=zone*(32.*progress+.65*stable-.5*face-.6*(self.stuck>3)-.22*vel[:,2].abs())
        r+=crossed*(8.+6.*(self.hit==0))-3.*new_hit-1.6*body-3.*duration
        r-=.15*impulse.clamp_max(45.)+3.*(tilt-.20).relu()+12.*fall
        if hasattr(self,'hot'):
            # Penalise forward tipping before the chassis strikes the riser.
            r+=self.hot*(1.2*torch.exp(-9*tilt)-7*tilt-.42*v[:,4].abs()
                         -1.8*face+45.*progress-5.*new_hit+16.*crossed)
        if self.clean_landing:
            # Current gyro and gravity predict forward pitch growth over the
            # next few ticks. Never use terrain or contacts at inference.
            ahead=(g[:,0]+.065*v[:,4]).abs()
            risk=(ahead-.115).relu().clamp_max(.55)
            rebound=(vel[:,2].abs()-.5).relu().clamp_max(3.)
            recover=(self.hit>0)&stable
            r+=rough*(1.2*stable+.8*recover-9.*risk-.55*rebound-.28*dw.clamp_max(3.))
            r+=zone*(.6*both-.85*(~foot.any(1))-.35*(wheel.mean(1)-vel[:,0]).abs().clamp_max(3))
            r-=10.*new_hit+1.5*body+.21*impulse.clamp_max(45.)+6.*fall
        done=fall|(self.age>=torch.where(rough,205.,320.))|(rough&(x>self.finish+1.10))
        if hasattr(self,'hot'):
            done|=self.hot&((x>self.finish+.86)|(self.age>=60+35*(self.lane==REPEAT)))
        metrics=torch.stack((r,dv,dh,body.float(),face.float(),both.float(),fall.float(),crossed.float(),done.float(),impulse),1)
        # Rare solver blow-ups must end the affected episode before the
        # critic sees the next observation. Preserve counters and fail loudly
        # upstream if these become frequent or if network outputs are invalid.
        states=torch.cat((q[:],v[:],torque,w.data.ten_length[:,:2],metrics),1)
        invalid=~torch.isfinite(states).all(1)|(v.abs().amax(1)>500.)|(q.abs().amax(1)>1e4)
        done|=invalid
        r=torch.where(invalid,-25.,r)
        metrics=torch.where(invalid[:,None],metrics.new_tensor(
            [-25.,0.,0.,0.,0.,0.,1.,0.,1.,0.]),metrics)
        metrics=torch.cat((metrics,invalid.float()[:,None]),1)
        self.reset(self.ids[done])
        return r,done,metrics
