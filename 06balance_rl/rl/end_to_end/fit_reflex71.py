"""Native short-horizon CEM on synthetic risers, initialized from rolling states."""
import argparse, json, time
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import mujoco as mj
from functools import lru_cache
from unittest.mock import patch
from check_climb71 import base, default, ROOT
from reflex71 import impact,correct
from drive import R

@lru_cache(maxsize=12)
def scene(cm,h,edge,yaw):
    key='up'+str(cm).zfill(2)
    c=dict(name=key,edge_m=edge,ref_cm=h,seed=7145,yaw_deg=yaw,mu=1.,gas_N=100.)
    with patch.dict(base.TERRAIN,{key:cm}):
        s=base.setup(c,default())
        p=s.p
        d=s.driver
        for j in range(-115,150):
            if j==0:s.key('W')
            if j>55 and impact(p,d.speed):break
            s.tick()
        if j>=149 or s.guard:return None
        state={field:getattr(p.d,field).copy() for field in ('qpos','qvel','qacc_warmstart','ctrl')}
        state['time']=p.d.time
        state['applied']=s.last_u.copy()
        state['driver']={k:getattr(d,k) for k in ('heading','ref','speed','height','turn','recent_bump')}
        state['obs']=d.obs.copy()
        p.footing=None
        return s,state,base.Score(p,key)

def loss(job):
    case,params=job
    item=scene(*case)
    if item is None:return 50.
    s,a,score=item
    p=s.p
    d=s.driver
    for name in ('qpos','qvel','qacc_warmstart','ctrl'):
        getattr(p.d,name)[:]=a[name]
    p.d.time=a['time']
    p.envelope.update()
    mj.mj_forward(p.m,p.d)
    p.d.qacc_warmstart[:]=a['qacc_warmstart']
    d.obs[:]=a['obs']
    for name,v in a['driver'].items():setattr(d,name,v)
    p.monitor=score
    score.__init__(p,'up'+str(case[0]).zfill(2))
    score.target=p.step_id
    u=a['applied']
    smooth=0.
    ang=[]
    rate=[]
    for j in range(25):
        target=correct(d.step(p,(2.,0.,case[1]/100),u),params,j)
        smooth+=np.abs((u-target)*np.array([1.,.04,1.]*2)).mean()
        u=target
        p.advance(u)
        ang.append(np.linalg.norm(p.d.xmat[p.base,6:8]))
        rate.append(np.linalg.norm(p.d.qvel[3:5]))
        if ang[-1]>.45 or score.n>65:break
    x=min(p.d.xpos[p.wheels,0])-case[2]
    return (16.*max(ang)+10.*np.mean(ang)+14.*ang[-1]+.25*np.mean(rate)+.08*max(rate)+
            4.*(score.n>0)+.14*min(80,score.n)+.14*min(score.impulse,50.)+.001*min(6000.,score.peak)+
            11.*max(0.,.6-x)+1.4*abs(p.d.qvel[0]-2.)+2.*max(0.,.75-sum(score.support)/240.)+
            .08*smooth+9.*(len(ang)<25))

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',default='reflex71_a')
    cli.add_argument('--iters',type=int,default=10)
    cli.add_argument('--workers',type=int,default=4)
    cli.add_argument('--small',action='store_true')
    args=cli.parse_args()
    dst=ROOT/'runs'/args.tag
    dst.mkdir(exist_ok=False)
    rng=np.random.default_rng(71039)
    cases=[(4,22,2.25,0),(4,18,2.25,0),(4,26,2.32,0),(6,22,2.25,0),
           (6,20,2.21,0),(4,24,2.24,2),(6,26,2.25,0),(3,20,2.27,-2)]
    if args.small:
        cases=[(4,18,2.25,0),(4,22,2.25,0),(4,26,2.32,0),(4,20,2.1,3),
               (4,30,2.28,0),(4,24,2.24,2),(3,20,2.27,-2),(4,23,2.32,-3)]
    mean=np.array([[0.,-.12,2.],[0.,-.06,1.],[0.,0.,0.]])
    scale=np.array([[.075,.09,4.]]*3)
    lo=np.array([-.17,-.22,-8.])
    hi=np.array([.17,.18,9.])
    best=np.inf
    start=time.perf_counter()
    with ProcessPoolExecutor(args.workers) as pool:
        for it in range(args.iters):
            samples=(mean+rng.standard_normal((18,3,3))*scale).clip(lo,hi)
            samples[0]=mean
            if it==0:samples[1]=0.
            grid=[(c,a) for c in cases for a in samples]
            results=np.array(list(pool.map(loss,grid,chunksize=len(samples)))).reshape(len(cases),-1)
            totals=results.mean(0)+.25*results.max(0)
            elite=samples[np.argsort(totals)[:5]]
            mean=.2*mean+.8*elite.mean(0)
            scale=.25*scale+.75*np.maximum(elite.std(0),[.008,.012,.35])
            if totals.min()<best:
                best=totals.min()
                champion=samples[totals.argmin()]
            elapsed=round(time.perf_counter()-start,2)
            print(it,elapsed,np.round(results[:,0],1),round(totals.min(),2),round(best,2),flush=True)
            with (dst/f'iter_{it}.json').open('x') as f:
                json.dump(dict(cases=cases,mean=mean.tolist(),best=champion.tolist(),cost=float(best),seconds=elapsed,
                               scores=results.tolist()),f,indent=2)
