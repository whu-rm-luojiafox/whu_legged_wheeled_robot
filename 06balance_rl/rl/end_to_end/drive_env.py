"""Flat drive task. MJLab Simulation + MuJoCo Warp with per-world actuation limits."""
import os, sys
import xml.etree.ElementTree as ET
from pathlib import Path
import torch
import warp as wp
import mujoco
from drive import ROOT, R, DT, WIDTH, HIPS, LEAK
sys.path.insert(0, str(ROOT/'rl'))
import paths
from worlds import Worlds, spring_plant_xml
from motor_limits import DEFAULT

CACHE = Path('D:/StackForce/SimReady/training-data/runtime-cache/warp')
if CACHE.exists():
    wp.config.kernel_cache_dir = str(CACHE)
if os.environ.get('WARP_CACHE_PATH'):
    wp.config.kernel_cache_dir = os.environ['WARP_CACHE_PATH']


SUBSTEPS = 16


@wp.kernel
def _sample_contact(pairs: wp.array(dtype=wp.vec2i),
                    world: wp.array(dtype=int), dist: wp.array(dtype=float),
                    nacon: wp.array(dtype=int), kind: wp.array(dtype=int),
                    tick: int, samples: wp.array2d(dtype=float)):
    """One bit per world and substep, even when multiple chassis boxes hit."""
    i = wp.tid()
    if i >= nacon[0] or dist[i] > 0.0:
        return
    w = world[i]
    a, b = pairs[i][0], pairs[i][1]
    if w < 0 or w >= samples.shape[0] or a < 0 or b < 0:
        return
    # 0 = body, 1/2 = tyres, 3 = ground, 4 = raised surface.
    lo = wp.min(kind[a], kind[b])
    hi = wp.max(kind[a], kind[b])
    if lo == 0 and hi >= 3:
        wp.atomic_max(samples, w, tick, 1.0)
    elif tick == SUBSTEPS - 1 and hi == 4 and (lo == 1 or lo == 2):
        # Keep support as a simultaneous, end-of-frame two-tyre measurement.
        wp.atomic_max(samples, w, SUBSTEPS + lo - 1, 1.0)


def envelope(rate, signs, specs):
    peak,rated,knee,free = specs
    s = (rate[:,:,None]*signs).relu()
    low = peak - (peak-rated).relu()*s/knee
    high = rated*((free-s)/(free-knee)).relu()
    return signs * torch.minimum(low,high).clamp_min(0)


def attitude(q):
    a,b,c,d = q[:,3:7].unbind(1)
    yaw = torch.atan2(2*(a*d+b*c),1-2*(c*c+d*d))
    gravity = torch.stack((2*(a*c-b*d),1-2*(b*b+c*c),2*(a*b+c*d)),1)
    return yaw, gravity


def velocity(v,yaw):
    s,c = yaw.sin(),yaw.cos()
    return torch.stack((v[:,0]*c+v[:,1]*s, -v[:,0]*s+v[:,1]*c, v[:,2]),1)


class DriveTask:
    def __init__(self,n,h,model=None):
        if model is None:
            root = DEFAULT.apply_xml(ET.fromstring(spring_plant_xml()))
            model = mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
        self.w = w = Worlds(n,512,128,model)
        w.sim.expand_model_fields(('actuator_forcerange','geom_friction','actuator_biasprm'))
        self.model = w.sim.model
        self.bounds = self.model.actuator_forcerange[:,:6]
        self.signs = torch.tensor([-1.,1.],device='cuda')
        self.specs = torch.tensor(DEFAULT.channels(),device='cuda').T[:,:,None].contiguous()
        self.sigma = torch.tensor([.012]*3 + [.002]*3 + [.001]*4 + [.03,.10,.03]*2 + [0.]*9,device='cuda')
        self.slew_scale = self.sigma.new_tensor([1.,.04,1.]*2)
        self.n, self.h = n,h
        self.ids = torch.arange(n,device='cuda')
        self.history = torch.zeros(n,h,WIDTH,device='cuda')
        self.prev = torch.zeros(n,6,device='cuda')
        self.hip = [w.qp[i] for i in HIPS]
        self.wheels = [w.qp[1],w.qp[4]]
        self.ground = model.geom('floor').id
        self.tires = [i for i in range(model.ngeom) if model.geom_type[i]==mujoco.mjtGeom.mjGEOM_CYLINDER
                      and model.body(model.geom_bodyid[i]).name in ('link_007','link_014')]
        assert len(self.tires)==2
        # All terrain in the three training scenes is attached to the world.
        # Derive indices after compilation so CAD proxy changes cannot shift them.
        kind = [4 if body == 0 else 0 for body in model.geom_bodyid]
        kind[self.ground] = 3
        kind[self.tires[0]], kind[self.tires[1]] = 1, 2
        self._kind = wp.array(kind, dtype=int, device=w.sim.wp_device)
        self.samples = torch.zeros(n, SUBSTEPS+2, device='cuda')
        self._samples = wp.from_torch(self.samples)
        contact = w.data.struct.contact
        self._contacts = (contact.geom,contact.worldid,contact.dist,w.data.struct.nacon,self._kind)
        for k in 'age speed turn height yaw_ref ref goal spin leg until friction spring derate delay'.split():
            setattr(self,k,torch.zeros(n,device='cuda'))
        self.reset(self.ids)

    def reset(self,ids):
        if not len(ids):
            return
        w = self.w
        w.sim.reset(ids)
        r = lambda: torch.rand(len(ids),device='cuda')
        w.data.qpos[ids] = w.nominal
        w.data.qvel[ids] = 0
        pitch = (r()-.5)*.035
        w.data.qpos[ids,3],w.data.qpos[ids,5] = pitch.cos(),pitch.sin()
        w.data.qvel[ids,4] = .2*(r()-.5)
        self.friction[ids] = .72+.45*r()
        self.spring[ids] = .90+.20*r()
        self.derate[ids] = .88+.12*r()
        self.delay[ids] = (r()<.15).float()
        self.model.geom_friction[ids,:,0] = self.friction[ids,None]
        self.model.actuator_biasprm[ids,6:8,0] = 100*self.spring[ids,None]
        for t in (self.age,self.speed,self.turn,self.yaw_ref,self.ref,self.until):
            t[ids] = 0.
        self.height[ids] = .25
        self.prev[ids] = w.nominal[w.qp]
        w.sim.forward()

    def obs(self,it):
        w = self.w
        q,v = w.data.qpos,w.data.qvel
        r = lambda: torch.rand(self.n,device='cuda')
        switch = self.age>=self.until
        mode = r()
        spin = (mode<.30)
        stop = (mode>.83)
        sign = torch.where(r()<.5,-1.,1.)
        self.goal = torch.where(switch,sign*(~spin & ~stop)*torch.where(r()<.6,2.+.2*r(),2.*r()),self.goal)
        cap = 2.+6.*min(1.,it/32)
        self.spin = torch.where(switch,spin*sign*(.5+(cap-.5)*r()),self.spin)
        self.leg = torch.where(switch,torch.where(r()<.5,.22,.17+.17*r()),self.leg)
        self.until = torch.where(switch,self.age+95+95*r(),self.until)
        old = self.speed
        self.speed = old+(self.goal-old).clamp(-.03,.03)
        self.turn += (self.spin-self.turn).clamp(-.08,.08)
        self.height += (self.leg-self.height).clamp(-.0015,.0015)
        mean = q[:,self.wheels].mean(1)
        self.ref += (old!=0)*LEAK*(mean-self.ref)
        self.ref = torch.where((self.speed==0)&((old!=0)|(self.turn!=0)),mean,self.ref)+self.speed*DT/R
        self.yaw_ref += self.turn*DT
        yaw,g = attitude(q)
        err = self.yaw_ref-yaw
        cmd = torch.stack((self.speed,self.turn,self.height),1)
        frame = torch.cat((v[:,3:6],g,q[:,self.hip],v[:,w.qv],cmd,self.prev),1)
        frame += torch.randn_like(frame)*self.sigma
        self.history = torch.roll(self.history,-1,1)
        self.history[:,-1] = frame
        self.history = torch.where((self.age==0)[:,None,None],frame[:,None],self.history)
        extra = torch.stack(((mean-self.ref)*R,torch.atan2(err.sin(),err.cos()),((self.speed==0)&(self.turn==0)).float()),1)
        x = torch.cat((self.history.flatten(1),extra),1)
        truth = velocity(v,yaw)
        params = torch.stack((self.friction,self.spring,self.derate,self.delay),1)
        priv = torch.cat((truth,params,w.data.ten_length[:,:2],w.data.actuator_force[:,:6]*.05),1)
        return x,priv

    def advance_frame(self, targets, initial=None):
        """Run 20 ms of physics and score the duration of non-wheel contact."""
        w = self.w
        v = w.data.qvel
        self.samples.zero_()
        w.data.ctrl[:,:6] = targets if initial is None else initial
        with wp.ScopedStream(wp.stream_from_torch(torch.cuda.current_stream())):
            for j in range(SUBSTEPS):
                if j == 4 and initial is not None:  # optional 5 ms transport delay
                    w.data.ctrl[:,:6] = targets
                self.bounds[:] = envelope(v[:,w.qv],self.signs,self.specs)*self.derate[:,None,None]
                w.sim.step()
                wp.launch(_sample_contact, dim=len(self._contacts[0]),
                          inputs=(*self._contacts,j,self._samples), device=w.sim.wp_device)
        # A full 20 ms of contact costs one additional reward unit.
        fraction = self.samples[:,:SUBSTEPS].mean(dim=1)
        support = (self.samples[:,SUBSTEPS:] > 0).all(dim=1)
        return fraction > 0, support, fraction

    def step(self,targets):
        w = self.w
        q,v = w.data.qpos,w.data.qvel
        first = (self.delay>0)&(self.age>0)
        u = torch.where(first[:,None],self.prev,targets)
        contact,_,duration = self.advance_frame(targets,u)
        self.age += 1
        yaw,g = attitude(q)
        vel = velocity(v,yaw)
        dv = (vel[:,0]-self.speed).abs()
        dw = (v[:,5]-self.turn).abs()
        dh = (w.data.ten_length[:,:2]-self.height[:,None]).abs().mean(1)
        torque = w.data.actuator_force[:,:6]
        cap = torch.where(torque>0,self.bounds[:,:,1],-self.bounds[:,:,0])
        sat = (torque.abs()>.98*cap.clamp_min(.05)).float().mean(1)
        power = (torque*v[:,w.qv]).abs().sum(1)
        slew = ((targets-self.prev)*self.slew_scale).abs().mean(1)
        self.prev = targets.clone()
        fall = (g[:,1]<.66)|(q[:,2]<.105)|contact
        reward = (2.4*(-3*dv).exp()+1.3*(-1.4*dw).exp()+1.1*(-28*dh).exp()
                  +.9*(-8*g[:,[0,2]].norm(dim=1)).exp()-.6*dv.clamp_max(3)
                  -.14*dw.clamp_max(8)-.035*v[:,3:5].norm(dim=1).clamp_max(10)
                  -.8*slew-.001*power.clamp_max(600)-.35*sat-8.*fall-duration)
        push = (self.age==80)*(.26*torch.rand_like(dv)-.13)
        v[:,0] += push
        done = fall|(self.age>=360)
        metrics = torch.stack((reward,dv,dw,dh,sat,fall.float(),contact.float()),1)
        self.reset(self.ids[done])
        return reward,done,metrics
