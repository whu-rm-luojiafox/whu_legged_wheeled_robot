"""Rolling F incident. Only the offline harness sees poses, geometry and forces."""
import json, math
from functools import lru_cache
from unittest.mock import patch
import numpy as np
import mujoco as mj
from drive import ROOT,R
from explore7 import Preview7
import replay5

CONTACT=ROOT/'results/incident71_last_contact_3e19caf9d572.json'
JUMP=ROOT/'results/incident71_last_jump_8947cbda0b0d.json'
ROWS=json.loads(CONTACT.read_bytes())

@lru_cache(None)
def original():
    return Preview7().controller('F',31)

def restore(s,i=37,offset=(0.,0.),rows=ROWS):
    r=rows[i]
    p=s.p
    s.op.stop()
    s.reset_transitions()
    s.motion=s.guard=s.chain_active=False
    s.stroke=None
    s.event=r['event']
    s.recheck=None
    mj.mj_resetData(p.m,p.d)
    with patch.object(replay5,'log',lambda _:rows):
        replay5.restore(s,'F',index=i,offset=offset)
    b=r['drive_state']
    d=s.driver
    d.frames[:]=b['frames']
    d.active=True
    s.last_u=np.asarray(b['applied'])
    for key in ('ref','speed','turn','height','heading'):
        setattr(d,key,b[key])
        setattr(s.op,key,b[key])
    s.op.target_heading=b['heading']
    s.op.length=b['length']
    s.unloaded=b['unloaded']
    s.drop_delay=b['drop_delay']
    s.recent_imu=[(v['gravity'][1],v['accel'][2],*v['gyro'],v['gravity'][2]) for v in rows[max(0,i-4):i+1]]
    s.tilt_ticks=0
    s.op.drive_speed=2.2 if 'SHIFT' in s.op.held else 2.
    s.op.spin=0
    return s

class Contact:
    def __init__(self):
        self.peak=0.
        self.impulse=0.
        self.ms=0.
        self.first=None
        self.parts=set()
        self.frame=0.
        self.loaded=0
        self.step=0
        self.force=np.zeros(6)
        self.streak=0.
        self.longest=0.
    def observe(self,p):
        self.step+=1
        net=0.
        bits=0
        for j,c in enumerate(p.d.contact):
            a,b=map(int,c.geom)
            if b in p.surfaces:a,b=b,a
            if a not in p.surfaces or c.dist>0.:continue
            mj.mj_contactForce(p.m,p.d,j,self.force)
            val=float(self.force[0])
            if val<=1.:continue
            if b in p.wheel_geoms:
                if abs(c.frame[2])>.8:bits|=1<<list(p.wheel_geoms).index(b)
            else:
                name=p.m.geom(b).name or p.m.body(p.m.geom_bodyid[b]).name
                if not self.first:self.first=[round(p.d.time,5),name,p.m.geom(a).name]
                self.parts.add(name)
                self.peak=max(self.peak,val)
                net+=val
        self.loaded+=int(bits==3)
        ms=1000.*p.m.opt.timestep
        self.frame+=ms*bool(net)
        self.ms+=ms*bool(net)
        self.streak=self.streak+ms if net else 0.
        self.longest=max(self.longest,self.streak)
        self.impulse+=ms*.001*net

def run(s=None,start=37,stop=259,extra=0,dx=0.,dy=0.,hook=None,keys=None,mu=1.,gas=100.,details=False):
    s=restore(original() if s is None else s,start,(dx,dy))
    p=s.p
    p.m.geom_friction[list(p.wheel_geoms),0]=mu
    p.m.actuator_biasprm[6:8,0]=gas
    monitor=p.monitor=Contact()
    tail=[]
    data=[]
    maxerr=0.
    guard=None
    max_tilt=0.
    low=0.
    loaded=0
    near=0
    for i in range(start+1,stop+extra+1):
        r=ROWS[i] if i<=stop else None
        edges=(r['keys'] if r else []) if keys is None else keys.get(i,[])
        for edge in edges:s.key(edge[1:],edge[0]=='+')
        if hook:hook(s,i)
        monitor.frame=0.
        if i==stop+extra-14:loaded=monitor.loaded
        s.tick()
        if r:
            maxerr=max(maxerr,float(abs(p.d.qpos-r['plant_state']['qpos']).max()))
        tilt=float(p.tilt())
        max_tilt=max(max_tilt,tilt)
        if s.guard and guard is None:guard=i
        v=float(p.d.qvel[:2]@p.d.xmat[p.base,[0,3]])
        if i>stop+extra-15:tail.append((tilt,v))
        y=p.d.qpos[1]
        if details:
            data.append([i,*p.d.qpos[:3],tilt,v,s.op.speed,s.op.height,
                monitor.frame,*p.d.xmat[p.base,6:8],p.d.qvel[4],p.d.qvel[p.qv[1::3]].mean()*R,
                (p.d.qpos[p.qp[1::3]].mean()-s.driver.ref)*R,*s.last_u[:3]])
    x,y,z=p.d.qpos[:3]
    support=(monitor.loaded-loaded)/240.
    tail_max=float(np.max(np.array(tail)[:,0]))
    mean_v=float(np.mean(np.array(tail)[:,1]))
    stable=guard is None and tail_max<=6. and support>=.8 and s.phase=='DRIVE'
    out=dict(guard=guard,peak=round(monitor.peak,2),ms=monitor.ms,impulse=round(monitor.impulse,3),
             longest=monitor.longest,first=monitor.first,parts=sorted(monitor.parts),
             peak_tilt=round(max_tilt,3),tail_tilt=round(tail_max,3),tail_v=round(mean_v,3),
             support=round(support,3),stable=stable,clean=bool(stable and monitor.ms==0),
             end=[round(float(f),4) for f in (x,y,z)],y_max=float(max([d[2] for d in data],default=y)),
             err=maxerr,phase=s.phase,air=s.button.count,drop=s.drop_count)
    if details:out['trace']=np.round(data,5).tolist()
    return out

if __name__=='__main__':
    for k in (0,37,85,110,134):
        print(k,run(start=k))
