"""Replay saved incident states, command interruptions, and perturbation tests.
Inputs to the live policy remain inertial, joint/wheel encoders and operator state.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from hashlib import sha256
import json
import numpy as np
from drive import ROOT
import incident11
from train_recover11 import PHOTOS,FRONT,REAR,policy

@lru_cache(None)
def snapshot(case):
    return next(r for r in incident11.take(case[0],case[2]) if r['t']==case[1])

def replay(job):
    case,version,gas,interrupt,hold,*override=job
    s,_=incident11.restore(*case)
    row=snapshot(case)
    p=s.p
    s.recovery9.unconfirmed=row['v9']['unconfirmed']
    if version=='side':policy.attach(s,override[0] if override else None)
    if gas!=100:p.m.actuator_biasprm[6:8,0]=gas
    start=p.d.qpos[:2].copy()
    before=s.recovery9.attempts
    r=s.recovery9
    arcs=[];motion=[];path=[]
    peak=travel=impulse=second=first_lift=0.
    clear=0;again=0
    off_peak=0.
    begin=None
    for i in range(hold):
        if interrupt and i==18:
            assert r.active,(case,r.state)
            s.key(interrupt);s.key(interrupt,False)
        s.tick()
        if interrupt and i>=18:
            if interrupt=='R':
                assert not s.op.enabled and not r.active and r.attempts==0
                off_peak=max(off_peak,s.trace9.motor_peak)
            else:
                assert not r.active and r.reason=='operator stop'
            if i==42:
                assert off_peak==0.
                return dict(case=case,interrupt=interrupt,reason=r.reason,
                    attempts=r.attempts,off_peak_Nm=off_peak if interrupt=='R' else None,
                    substeps=400,ok=True)
        tilt=p.tilt()
        speed=float(np.linalg.norm(p.d.qvel[:2]))
        dist=float(np.linalg.norm(p.d.qpos[:2]-start))
        if r.active and begin is None:begin=i
        if not arcs or arcs[-1][1]!=r.state:
            arcs.append([i,r.state,round(tilt,2),r.reason])
        if begin is not None:
            if not s.trace9.active:
                clear+=1
                if clear==4:first_lift=round((i-3-begin)*.02,4)
            elif clear>=4:
                again+=1
                second=max(second,max(c['peak_n'] for c in s.trace9.pairs.values()))
            else:clear=0
            impulse+=sum(sum(c['normal_n']) for c in s.trace9.pairs.values())*s.trace9.dt
        travel=max(travel,dist)
        peak=max(peak,speed)
        path.append((tilt,speed,s.trace9.both/16,int(s.trace9.active)))
    end=np.asarray(path[-25:])
    stable=(s.phase=='DRIVE' and s.op.enabled and not s.guard and not r.active and
            max(end[:,0])<4 and end[:,1].mean()<.15 and np.mean(end[:,2])>.8
            and not end[:,3].any())
    out=dict(case=case,version=version,gas=gas,guard=bool(s.guard),recovered=bool(stable),
             trajectory=arcs,attempts=r.attempts-before,initial_tilt=row['tilt'],
             tail_tilt_deg=round(max(end[:,0]),3),tail_speed=round(end[:,1].mean(),3),
             support=round(end[:,2].mean(),3),drift_m=round(travel,4),peak_speed=round(peak,3),
             active_tick=begin,off_support_s=first_lift,secondary_ticks=again,
             secondary_peak_N=round(second,2),guide_load_ms_N=s.load10['guide'].copy(),
             body_load_ms_N=s.load10['body'].copy(),recovery_Ns=round(impulse,3),
             delta_wheel_z_mm=round(1000*float(np.ptp(p.d.xpos[p.wheels,2])),2))
    if stable:
        # From the very same posture, test heading control and return to quiet.
        peak_yaw=follow=0.
        for i in range(88):
            if i==0:s.key('A')
            if i==7:s.key('A',False)
            s.tick()
            peak_yaw=max(peak_yaw,float(p.d.sensor('chassis_gyro').data[2]))
            if s.trace9.active:
                follow=max(follow,max(v['peak_n'] for v in s.trace9.pairs.values()))
        out.update(yaw_response=round(peak_yaw,3),after_yaw_tilt=round(p.tilt(),3),
                   after_yaw_locked=bool(s.guard),yaw_nonwheel_peak_N=round(follow,2))
    return out

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--model',default='recover11e')
    cli.add_argument('--hold',type=int,default=200)
    a=cli.parse_args()
    dest=ROOT/f'results/recover11_{a.tag}.json'
    if not a.tag.isalnum() or dest.exists():raise FileExistsError(dest)
    if not a.model.isalnum():raise ValueError(a.model)
    model=ROOT/'runs'/a.model/'policy.json'
    jobs=[(c,v,100,None,a.hold) for c in PHOTOS for v in ('side','base')]
    jobs.extend((c,'side',100,k,60) for c in PHOTOS for k in ('R',' '))
    jobs.extend((c,'side',g,None,a.hold) for c in PHOTOS for g in (96,104))
    jobs.extend((c,'side',100,None,a.hold) for c in (
        (4,15.18,FRONT[2]),(10,44.62,FRONT[2]),(75,423.20,REAR[2]),(79,444.,REAR[2])))
    params=np.asarray(json.loads(model.read_bytes())['params'])
    jobs=[(*j,params) for j in jobs]
    data=dict(sha256=sha256(model.read_bytes()).hexdigest(),model=a.model,hold=a.hold,
              caveat='Based on these incidents. D/E include the front photo itself in calibration. No extrapolation to new terrain.',
              rows=[])
    with ProcessPoolExecutor(3) as pool:
        for row in pool.map(replay,jobs):
            print(row,flush=True)
            data['rows'].append(row)
    with dest.open('x') as f:json.dump(data,f,indent=2,allow_nan=False,default=float)
