"""Replay from a saved pre-key frame. Offline counterfactuals only."""
from hashlib import sha256
import json
from unittest.mock import patch
import numpy as np
import mujoco as mj
from drive import ROOT,DT,R
from manual_prior import CRUISE
from explore62 import Preview62
import replay5

SOURCE=ROOT/'results/incident63_8ebb08cac8ca.json'
rows=json.loads(SOURCE.read_bytes())
press=next(i for i,r in enumerate(rows) if '+7' in r['keys'])

def restore(frame):
    r=rows[frame]
    s=Preview62().controller(r['course'],31)
    with patch.object(replay5,'log',lambda _:rows):
        replay5.restore(s,'F',index=frame)
    b=r['drive_state']
    d=s.driver
    d.frames[:]=b['frames']
    d.active=True
    s.last_u=np.asarray(b['applied'])
    for k in ('ref','speed','turn','height','heading'):
        setattr(d,k,b[k])
        setattr(s.op,k,b[k])
    s.op.target_heading=b['heading']
    s.op.length=b['length']
    s.op.drive_speed=2.2 if 'SHIFT' in s.op.held else 2.
    s.unloaded=b['unloaded']
    s.drop_delay=b['drop_delay']
    s.recent_imu=[(v['gravity'][1],v['accel'][2],*v['gyro'],v['gravity'][2]) for v in rows[frame-4:frame+1]]
    return s

def run(variant,advance=0,mu=None):
    first=press-advance
    s=restore(first-1)
    p=s.p
    if mu:p.m.geom_friction[list(p.wheel_geoms),0]=mu
    t0=p.d.time
    initial=dict(leg_ref_cm=100*s.op.height,operator_cm=100*s.op.length,
                 measured_cm=(p.d.ten_length[:2]*100).tolist(),drive_v=s.op.speed,
                 vx=rows[first-1]['vx'],pitch_term=float(p.d.xmat[p.base,6]),
                 encoder_speed=float(p.d.qvel[p.qv[1::3]].mean()*R))
    normal=s.launch_mode
    def decision():
        if variant=='skip_reference':
            h=s.op.height
            # Instrument only the numeric height comparison, never change qpos or commands.
            s.op.height=.22
            try:return normal()
            finally:s.op.height=h
        if variant=='immediate_cruise':
            # Negative control: deliberately test whether the frozen cruise
            # trajectory can absorb this initial state, in isolated replay only.
            return CRUISE
        return normal()
    s.launch_mode=decision
    contacts=[]
    loads=[]
    mu_seen=set()
    force=np.zeros(6)
    class Probe:
        def observe(self,p):
            load=0
            for c,ct in enumerate(p.d.contact):
                a,b=map(int,ct.geom)
                if b in p.surfaces:a,b=b,a
                if a not in p.surfaces or ct.dist>0.:continue
                mj.mj_contactForce(p.m,p.d,c,force)
                if force[0]<=1.:continue
                if b in p.wheel_geoms:
                    mu_seen.add(round(float(ct.friction[0]),6))
                    if abs(ct.frame[2])>.80:load+=1
                else:
                    contacts.append(dict(ms=round((p.d.time-t0)*1000,3),
                        part=p.m.geom(b).name or p.m.body(p.m.geom_bodyid[b]).name,
                        surface=p.m.geom(a).name,n=round(float(force[0]),2),
                        xyz=ct.pos.round(5).tolist(),normal=ct.frame[:3].round(5).tolist(),
                        phase=s.phase,reference_cm=round(100*s.op.height,4)))
            loads.append([round((p.d.time-t0)*1000,3),load,float(min(p.d.xpos[p.wheels,2])-R)])
    p.monitor=Probe()
    events={}
    error=0.
    errq=0.
    mismatch=[]
    for i,r in enumerate(rows[first:],first):
        if i==first:s.key('7')
        if i==first+10:s.key('7',False)
        for edge in r['keys']:
            if edge[1:]!='7':s.key(edge[1:],edge[0]=='+')
        s.tick()
        t=(i-first+1)*20
        if s.button.count:events.setdefault('motion_ms',t-20)
        if abs(s.op.height-.22)<.002:events.setdefault('height_band_end_ms',t)
        if s.guard:events.setdefault('guard_ms',t)
        if s.event=='CANCELLED':events.setdefault('cancel_ms',t)
        if s.event=='BALANCED':events.setdefault('balance_ms',t)
        if s.phase!=r['mode']:mismatch.append(i)
        error=max(error,float(np.max(abs(p.d.qpos[:3]-r['xyz']))))
        if r['plant_state']:
            errq=max(errq,float(np.max(abs(p.d.qpos-r['plant_state']['qpos']))))
    a=np.asarray(loads)
    fl=[]
    for lo,hi in np.flatnonzero(np.diff(np.r_[False,a[:,1]==0,False].astype(int))).reshape(-1,2):
        rise=float(a[lo:hi,2].max()-a[max(0,lo-1),2])
        if hi-lo>=32 and rise>.08:fl.append([float(a[lo,0]),round(rise*100,2)])
    return dict(variant=variant,earlier_ms=advance*20,mu=mu,observed_mu=sorted(mu_seen),
                start_time=t0,initial=initial,events=events,flights_ms_cm=fl,count=s.button.count,
                contact=contacts[0] if contacts else None,peak_n=max((c['n'] for c in contacts),default=0.),
                phase=s.phase,guard=s.guard,tail_deg=round(s.p.tilt(),3),mismatch=len(mismatch),
                xyz_deviation_m=error,qpos_difference=errq)

if __name__=='__main__':
    path=ROOT/'results/probe_incident63.json'
    if path.exists():raise FileExistsError(path)
    tests=[('base',0,None),('skip_reference',0,None),('immediate_cruise',0,None),
           ('base',0,1.2),('base',0,1.4)]
    tests+=[('base',k,None) for k in [4,8,12,16,20]]
    trials=[]
    for args in tests:
        r=run(*args)
        print(args,r['events'],r['flights_ms_cm'],r['contact'],r['guard'],r['mismatch'],r['qpos_difference'],flush=True)
        trials.append(r)
    out=dict(source=SOURCE.name,source_sha256=sha256(SOURCE.read_bytes()).hexdigest(),
             model_sha256=sha256(Preview62().model.read_bytes()).hexdigest(),
             input_index=press,logged_end_of_first_tick=rows[press]['t'],
             trials=trials)
    with path.open('x') as f:json.dump(out,f,indent=2,allow_nan=False)
