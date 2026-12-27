"""Offline native MuJoCo fit for an unexpectedly early landing in the drive ramp.
Snapshots and contact costs stay here. No terrain data enter the live recovery.
"""
import argparse,json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
import mujoco as mj
from manual_live import ManualLive
from drive import ROOT

def capture(case):
    i,tag=case
    rng=np.random.default_rng(74344+i)
    s=ManualLive('T',seed=31+i,friction=float(rng.uniform(.91,1.09)),
                 manual_path=ROOT/'runs'/tag)
    if i==0:s=ManualLive('T',manual_path=ROOT/'runs'/tag)
    p=s.p
    p.m.actuator_biasprm[6:8,0]=rng.uniform(97.,103.) if i else 100.
    for _ in range((65,48,75,90,35)[i%5]):s.tick()
    s.key('W')
    for _ in range([63,62,61,60,63][i%5]):s.tick()
    s.key('7')
    s.key('7',False)
    for j in range(21):
        if j==6:s.key('W',False)
        s.tick()
        if s.support.landed:
            return p.d.qpos.copy(),p.d.qvel.copy(),p.d.qacc_warmstart.copy(),p.m.actuator_biasprm[6,0],p.m.geom_friction[:,0].copy(),j+1
    return None

def init(states):
    global p,d,net,data
    s=ManualLive('T')
    p=s.p
    p.footing=None
    d=p.d
    net=s.driver
    data=states

def run(x,i,end):
    state=data[i]
    d.qpos[:],d.qvel[:],d.qacc_warmstart[:]=state[:3]
    p.m.actuator_biasprm[6:8,0]=state[3]
    p.m.geom_friction[:,0]=state[4]
    p.envelope.update()
    mj.mj_forward(p.m,d)
    net.clear(x[10],x[9])
    c,e,w=x[:9].reshape(-1,3).T.copy()
    pitch=-d.xmat[p.base,6]+.04
    rate=d.sensor('chassis_gyro').data[1]+.7
    w[0]+=np.clip(x[11]*pitch+x[12]*rate,-6.,6.)
    w[1]+=np.clip(x[13]*pitch+x[14]*rate,-6.,6.)
    targets=np.repeat(np.stack([c+e,w,c-e]*2,1),3,axis=0)
    peak=cost=0.
    far=0.
    for t in range(end):
        if t<len(targets):u=targets[t]
        else:u=net.step(p,(0.,0.,.22),u if net.active else None)
        p.advance(u)
        tilt=p.tilt()
        peak=max(peak,tilt)
        pos=d.qpos[0]+4.82
        cost+=.025*tilt+.06*abs(d.qvel[4])+.055*abs(d.qvel[0])
        if p.other_contact() or tilt>24:
            return 70+cost+peak+1.4*(end-t)
        far=max(far,max(d.xpos[p.wheels,0])+4.82+.068)
        cost+=25*max(0.,far-.73)+5*max(0.,pos-.49)
    return cost+30*(far>.797)+.52*peak+1.8*tilt+17*abs(d.qvel[0])+46*abs(pos-.31)+9*abs(d.qvel[4])

def score(job):
    x,ids,end=job
    values=[run(x,i,end) for i in ids]
    return np.mean(values)+.65*max(values)

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',default='manual_v3b/step_100.onnx')
    cli.add_argument('--out',default='early_support_brake')
    cli.add_argument('--workers',type=int,default=5)
    cli.add_argument('--iters',type=int,default=22)
    args=cli.parse_args()
    rng=np.random.default_rng(2808)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        bank=[s for s in pool.map(capture,[(i,args.tag) for i in range(10)]) if s is not None]
    print('landing frames',[s[-1] for s in bank],flush=True)
    if not bank:raise RuntimeError("No early support observations")
    spec=json.loads((ROOT/'results/early_support_feedback.json').read_text())
    mu=np.array(spec['params'])
    sigma=np.r_[np.tile([.045,.027,1.9],3),.012,.22,22.,2.,22.,2.]
    floor=sigma*.06
    low=np.r_[np.tile([-.95,-.79,-8.],3),.22,-2.0,-160.,-16.,-160.,-16.]
    high=np.r_[np.tile([.65,.18,50.],3),.34,1.7,190.,16.,190.,16.]
    best=mu
    with ProcessPoolExecutor(max_workers=args.workers,initializer=init,initargs=(bank,)) as pool:
        for it in range(args.iters):
            batch=np.clip(rng.normal(mu,sigma,(30,len(mu))),low,high)
            batch[0],batch[1]=mu,best
            ids=([0,4] if it<7 else [0,2,4,6] if it<14 else
                 [0,2,4,6,8,it%len(bank)])
            costs=np.array(list(pool.map(score,[(x,ids,32 if it<10 else 43) for x in batch])))
            elite=batch[costs.argsort()[:7]]
            best=elite[0]
            mu=.15*mu+.85*elite.mean(0)
            sigma=np.maximum(floor,.65*elite.std(0)+.35*sigma)
            print(it,round(costs.min(),3),flush=True)
            (ROOT/f'results/{args.out}.json').write_text(json.dumps(dict(tag=args.tag,iteration=it,loss=costs.min(),params=best.tolist())))
