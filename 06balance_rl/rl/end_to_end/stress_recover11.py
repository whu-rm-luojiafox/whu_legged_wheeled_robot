"""Offline pressure test on a long 50 mm shelf.
Transpose the same support state away from the corner onto a straight edge.
Some mirrored perturbations can be outside the safe set. Check penetration,
never project an invalid snapshot into the floor or count an unsupported pose.
"""
import argparse,json
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import mujoco as mj
from drive import ROOT
from train_recover11 import PHOTOS,policy
import incident11

def turn(s,mirror,deg):
    p=s.p;d=p.d
    q=d.qpos;v=d.qvel;b=s.driver
    old=np.arctan2(d.xmat[p.base,3],d.xmat[p.base,0])
    angle=np.deg2rad(deg)-old
    a=np.array([np.cos(angle/2),0.,0.,np.sin(angle/2)])
    mj.mju_mulQuat(q[3:7],a,q[3:7].copy())
    q[:2]=[4.25,-1.16]
    b.heading+=angle
    mat=np.array([[np.cos(angle),-np.sin(angle)],[np.sin(angle),np.cos(angle)]])
    for vector in (v,d.qacc_warmstart):vector[:2]=mat@vector[:2]
    if mirror:
        q[[1,4,6]]*=-1
        for vector in (v,d.qacc_warmstart):vector[[1,3,5]]*=-1
        for vec,offset in [(v,6),(d.qacc_warmstart,6),(q,7)]:
            vec[offset:offset+14]=vec[offset:offset+14].reshape(2,7)[::-1].flatten()
            vec[offset+14:]=vec[offset+14:].reshape(4,2)[:,::-1].flatten()
        b.frames[:,[0,2,5,17]]*=-1
        for lo,k in [(6,2),(10,3),(19,3)]:
            b.frames[:,lo:lo+2*k]=b.frames[:,lo:lo+2*k].reshape(-1,2,k)[:,::-1].reshape(-1,2*k)
        b.heading=-b.heading
        d.ctrl[:6]=d.ctrl[:6].reshape(2,3)[::-1].flatten()
        s.last_u=s.last_u.reshape(2,3)[::-1].flatten()
    s.op.heading=s.op.target_heading=b.heading
    p.envelope.update()
    mj.mj_forward(p.m,d)
    low=float(min(c.dist for c in d.contact))
    assert low>-.0001,low
    assert abs(np.ptp(d.xpos[p.wheels,2])-.05)<.0001
    return low

def run(job):
    mirror,deg,variant,*override=job
    s,_=incident11.restore(*PHOTOS[0])
    if variant:policy.attach(s,override[0] if override else None)
    low=turn(s,mirror,deg)
    p=s.p
    origin=p.d.qpos[:2].copy()
    tail=[];travel=clear=again=0
    for i in range(200):
        s.tick()
        travel=max(travel,float(np.linalg.norm(p.d.qpos[:2]-origin)))
        if s.trace9.active:
            if clear>=4:again+=1
            else:clear=0
        else:clear+=1
        tail.append((p.tilt(),np.linalg.norm(p.d.qvel[:2]),s.trace9.both/16,s.trace9.active))
    t=np.array(tail[-25:])
    ok=not s.guard and not s.recovery9.active and s.op.enabled and t[:,0].max()<4 and t[:,1].mean()<.15 and t[:,2].mean()>.8 and not t[:,3].any()
    return dict(mirror=mirror,angle=deg,side=variant,initial_penetration_mm=-1000*low,success=bool(ok),
                guard=bool(s.guard),attempts=s.recovery9.attempts,tail_tilt=float(t[:,0].max()),
                dy_mm=float(1000*np.ptp(p.d.xpos[p.wheels,2])),support=t[:,2].mean(),drift_m=travel,
                secondary_ticks=again,body=s.load10['body'],guide=s.load10['guide'])

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--model',default='recover11e')
    a=cli.parse_args()
    dest=ROOT/f'results/recover11_stress_{a.tag}.json'
    if not a.tag.isalnum() or dest.exists():raise FileExistsError(dest)
    if not a.model.isalnum():raise ValueError(a.model)
    params=np.asarray(json.loads((ROOT/'runs'/a.model/'policy.json').read_bytes())['params'])
    jobs=[(m,angle,v,params) for m in (False,True) for angle in (-5,0,5) for v in (True,False)]
    with ProcessPoolExecutor(3) as pool:
        rows=list(pool.map(run,jobs))
    for r in rows:print(r)
    with dest.open('x') as f:json.dump(rows,f,indent=2,allow_nan=False,default=float)
