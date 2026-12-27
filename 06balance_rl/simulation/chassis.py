from pathlib import Path
import json
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj

ROOT=Path(__file__).resolve().parent
RADIUS=.068
TRACK=.45789282
DT=.02
LEG_IDS=[0,2,3,5]
WHEEL_IDS=[1,4]
BASE='base_link'
WHEELS=['link_007','link_014']
HIPS=['link_001','link_008']

def model_xml(passive_payload=False, *, segmented=True):
    root=ET.parse(ROOT/'chassis.xml').getroot()
    if segmented and not passive_payload:
        if __package__:
            from .body_proxy import apply
        else:
            from body_proxy import apply
        apply(root)
    if passive_payload:
        # Mechanical comparison using a concentric, unpowered instrument case.
        body=root.find(".//body[@name='link_015']")
        body.remove(body.find('inertial'))
        body.remove(body.find('geom'))
        ET.SubElement(body,'inertial',mass='5',pos='0 0 .13',diaginertia='.033 .033 .032')
        ET.SubElement(body,'joint',name='payload_bearing',type='hinge',axis='0 0 1',limited='false',damping='0',frictionloss='0')
        ET.SubElement(body,'geom',name='instrument_case',type='box',pos='0 0 .13',size='.11 .09 .09',mass='0',contype='1',conaffinity='2',rgba='.15 .38 .49 1')
        key=root.find('.//key')
        key.set('qpos',key.get('qpos')+' 0')
    return root

class Plant:
    def __init__(self,height=0,edge=1.0,friction=1.0,gas_springs=False,passive_payload=False,*,xml=None):
        self.passive_payload=passive_payload
        if xml is None:xml=model_xml(passive_payload)
        spec=mj.MjSpec.from_string(ET.tostring(xml,encoding='unicode'))
        spec.geom('step').pos=[edge+2,0,height-.1 if height else -.102]
        self.m=spec.compile()
        self.d=mj.MjData(self.m)
        self.wheels=[self.m.body(n).id for n in WHEELS]
        self.hips=[self.m.body(n).id for n in HIPS]
        self.base=self.m.body(BASE).id
        self.ax=self.m.actuator_trnid[:,0]
        self.qp=self.m.jnt_qposadr[self.ax]
        self.qv=self.m.jnt_dofadr[self.ax]
        self.ref=self.m.key_qpos[0,self.qp].copy()
        self.height=height;self.edge=edge
        step=self.m.geom('step').id
        self.m.geom_pos[step]=[edge+2,0,height-.1 if height else -.102]
        # Static world geometry locations enter the broad phase at compilation.
        self.m.geom_friction[:,0]=friction
        mj.mj_setConst(self.m,self.d)
        mj.mj_resetDataKeyframe(self.m,self.d,0);mj.mj_forward(self.m,self.d)
        self.wheel_geoms=[np.flatnonzero((self.m.geom_bodyid==b)&(self.m.geom_type==mj.mjtGeom.mjGEOM_CYLINDER))[0] for b in self.wheels]
        self.step_id=step;self.floor_id=self.m.geom('floor').id
        self.gas_springs=gas_springs
        self.spring_sites=[(self.m.site('gas_'+side+'_thigh').id,self.m.site('gas_'+side+'_shank').id) for side in ('L','R')]
        self.passive_hinges=np.setdiff1d(np.arange(6,self.m.nv),self.qv)
        if passive_payload:
            self.passive_hinges=self.passive_hinges[self.passive_hinges!=self.m.joint('payload_bearing').dofadr[0]]
        self.leg_kinematics=mj.MjData(self.m) if gas_springs else None
        self.spring_force=np.zeros(self.m.nv)
        self.zero_torque=np.zeros(3)
        self.last_tau_peak=0
    def advance(self,ctrl,enabled=True):
        self.m.opt.disableflags=int(mj.mjtDisableBit.mjDSBL_ACTUATION) if not enabled else 0
        self.d.ctrl[:]=ctrl
        if self.gas_springs:
            # Apply the passive push at its two pins even with the motors disabled.
            external=self.d.qfrc_applied.copy()
            for _ in range(16):
                mj.mj_step1(self.m,self.d)
                self.spring_force.fill(0.)
                for thigh_pin,shank_pin in self.spring_sites:
                    a,b=self.d.site_xpos[[thigh_pin,shank_pin]]
                    separation=b-a
                    force=100.*separation/max(np.linalg.norm(separation),1e-9)
                    for site,point,load in ((thigh_pin,a,-force),(shank_pin,b,force)):
                        mj.mj_applyFT(self.m,self.d,load,self.zero_torque,point,self.m.site_bodyid[site],self.spring_force)
                self.d.qfrc_applied[:]=external+self.spring_force
                mj.mj_step2(self.m,self.d)
            self.d.qfrc_applied[:]=external
        else:
            mj.mj_step(self.m,self.d,nstep=16)
        mj.mj_forward(self.m,self.d)
    def spring_servo_offset(self):
        # A local linkage calculation. Only hinge angles enter from the simulation.
        m=self.m
        d=self.leg_kinematics
        d.qpos[7:]=self.d.qpos[7:]
        mj.mj_kinematics(m,d)
        mj.mj_comPos(m,d)
        active=self.qv[LEG_IDS]
        passive=self.passive_hinges
        first=np.empty((3,m.nv))
        second=np.empty_like(first)
        rows=[]
        for a,b in zip(m.eq_obj1id,m.eq_obj2id):
            mj.mj_jacSite(m,d,first,None,a)
            mj.mj_jacSite(m,d,second,None,b)
            rows.append(first-second)
        jac=np.vstack(rows)
        coupling=np.linalg.lstsq(jac[:,passive],-jac[:,active],rcond=1e-4)[0]
        load=np.zeros(m.nv)
        for a,b in self.spring_sites:
            vector=d.site_xpos[b]-d.site_xpos[a]
            mj.mj_jacSite(m,d,first,None,a)
            mj.mj_jacSite(m,d,second,None,b)
            load+=(second-first).T@(100.*vector/max(np.linalg.norm(vector),1e-9))
        torque=load[active]+coupling.T@load[passive]
        return np.clip(-torque/m.actuator_gainprm[LEG_IDS,0],-.09,.09)

    def measure(self):
        d=self.d;rot=d.xmat[self.base].reshape(3,3);w=d.xpos[self.wheels]
        links=(w-d.xpos[self.hips])@rot
        lens=np.linalg.norm(links[:,[0,2]],axis=1)
        return dict(time=d.time,x=d.qpos[0],y=d.qpos[1],z=d.qpos[2],vx=d.qvel[0],vy=d.qvel[1],
          pitch=np.arcsin(np.clip(-rot[2,0],-1,1)),roll=np.arctan2(rot[2,1],rot[2,2]),yaw=np.arctan2(rot[1,0],rot[0,0]),
          leg_l=lens[0],leg_r=lens[1],wheel_x=w[:,0].mean(),wheel_z=w[:,2].mean(),wheel_l_z=w[0,2],wheel_r_z=w[1,2],
          torque=np.max(abs(d.actuator_force)),other=self.other_contact(),top=self.on_top())
    def other_contact(self):
        surface={self.step_id,self.floor_id}
        for c in self.d.contact:
            g1,g2=c.geom
            if g1 in surface and g2 not in self.wheel_geoms or g2 in surface and g1 not in self.wheel_geoms:
                if c.dist<=0:return True
        return False
    def on_top(self):
        d=self.d
        if self.height<=0:return False
        return all(any(w in c.geom and self.step_id in c.geom and c.pos[2]>self.height-.002 and abs(c.frame[2])>.8 for c in d.contact) for w in self.wheel_geoms)
