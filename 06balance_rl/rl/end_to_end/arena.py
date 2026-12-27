"""Native MuJoCo for fast policy search, with always-on tendon forces at the gas pins."""
import math, functools
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj
from tracking import Plant, Operator, OUTPUT, session
import chassis
from motor_limits import Envelope

def spring_model(source):
    root = source(False)
    for side in 'LR':
        name = 'gas_push_' + side
        t = ET.SubElement(root.find('tendon'), 'spatial', name=name)
        for link in ('thigh','shank'):
            ET.SubElement(t, 'site', site=f'gas_{side}_{link}')
        ET.SubElement(root.find('actuator'), 'general', name=name, tendon=name,
                      gainprm='0', biastype='affine', biasprm='100 0 0')
    return root

class Arena(Plant):
    tunnel_geometry=False
    def __init__(self, height=0., edge=1., friction=1., *, field=None, motors=None):
        self.monitor=None
        self.footing=None
        self.field=field
        self.motors=motors
        xml=spring_model(chassis.model_xml)
        if motors is not None:motors.apply_xml(xml)
        if field:
            from rmuc2027 import field as uc
            uc.configure(xml,detailed=motors is not None,centre=field!='J',lanes=field=='F')
            if self.tunnel_geometry:
                from rmuc2027 import tunnel5
                tunnel5.configure(xml)
        super().__init__(height,edge,friction,xml=xml)
        if field:
            uc.install(self,centre=field!='J',lanes=field=='F')
            if self.tunnel_geometry:tunnel5.install(self)
        self.qp,self.qv=self.qp[:6],self.qv[:6]
        self.ref=self.ref[:6]
        self.envelope=Envelope(self,motors) if motors is not None else None
        self.gains=self.m.actuator_gainprm[:6].copy()
        self.bias=self.m.actuator_biasprm[:6].copy()
    def advance(self,ctrl,enabled=True):
        self.d.ctrl[:6]=ctrl
        self.m.actuator_gainprm[:6]=self.gains if enabled else 0
        self.m.actuator_biasprm[:6]=self.bias if enabled else 0
        if self.envelope is None:
            mj.mj_step(self.m,self.d,nstep=16)
        else:
            for _ in range(16):self.substep()
            self.envelope.update()
        mj.mj_forward(self.m,self.d)
    def substep(self):
        if self.envelope is not None:self.envelope.update()
        mj.mj_step(self.m,self.d)
        if self.monitor is not None:self.monitor.observe(self)
        if self.footing is not None:self.footing.observe(self)
    def reset(self,pitch=0.,roll=0.,seed=0,drop=False,spawn=None):
        m,d=self.m,self.d
        mj.mj_resetDataKeyframe(m,d,0)
        rng=np.random.default_rng(seed)
        pitch+=rng.uniform(-.025,.025)
        roll+=rng.uniform(-.015,.015)
        cp,sp=math.cos(pitch/2),math.sin(pitch/2)
        cr,sr=math.cos(roll/2),math.sin(roll/2)
        d.qpos[3:7]=[cp*cr,cp*sr,sp*cr,-sp*sr]
        d.qvel[4]=rng.uniform(-.1,.1)
        if drop:d.qpos[2]=.48
        if self.field:
            from rmuc2027.field import SPAWNS,level
            x,y,yaw=spawn if spawn is not None else SPAWNS[self.field]
            # Begin just above both contact patches, including the cross-slope
            # and the randomized initial roll. Let gravity settle the wheels.
            d.qpos[:3]+=[x,y,level(x,y)+.015]
            mj.mju_mulQuat(d.qpos[3:7],np.array([math.cos(yaw/2),0.,0.,math.sin(yaw/2)]),d.qpos[3:7].copy())
        if self.envelope is not None:self.envelope.update()
        mj.mj_forward(m,d)
        if drop:
            for _ in range(70): self.advance(np.zeros(6),False)
    def other_contact(self):
        if not self.field:return super().other_contact()
        for c in self.d.contact:
            a,b=c.geom
            if c.dist<=0. and ((a in self.surfaces and b not in self.wheel_geoms) or
                                (b in self.surfaces and a not in self.wheel_geoms)):
                return True
        return False

    def on_top(self):
        if not self.field:return super().on_top()
        if self.field!='J':return False
        from rmuc2027.field import ROAD_Y
        return all(any(w in c.geom and self.deck_id in c.geom and
                       c.pos[1]>ROAD_Y+.02 and c.pos[1]<7.45 and c.pos[2]>0.
                       and abs(c.frame[2])>.85 for c in self.d.contact)
                   for w in self.wheel_geoms)

    def tilt(self):
        return math.degrees(math.acos(np.clip(self.d.xmat[self.base,8],-1.,1.)))

@functools.lru_cache(maxsize=12)
def net(name):
    return session(OUTPUT/name)
@functools.lru_cache(maxsize=12)
def world(height=0.,edge=1.,friction=1.):
    return Arena(height,edge,friction)

if __name__=='__main__':
    import time
    p=world()
    policy=net('policy_4000.onnx')
    for a,b in [(0,0),(.4,0),(-.4,0),(1.5,0),(-1.5,0),(0,1.57),(0,-1.57),(3.14,0)]:
        p.reset(a,b,drop=bool(a or b))
        op=Operator(p,policy)
        print('start',a,b,p.d.xmat[p.base,6:].round(2),p.d.qpos[p.qp].round(2),p.d.ten_length[:2].round(2))
        if a or b: op.power_on_ticks=100
        start=time.time()
        for t in range(200):
            u,on=op.tick()
            p.advance(u,on)
        print('end',round(p.tilt(),2),p.d.ten_length[:2].round(3),p.d.qpos[p.qp].round(2),u.round(2),p.other_contact(),round(time.time()-start,2))
