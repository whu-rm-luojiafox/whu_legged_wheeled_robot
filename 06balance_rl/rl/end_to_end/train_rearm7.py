"""CPU trajectory and feedback fitting from whole V6.2 approach states."""
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import json
import argparse
import numpy as np

from drive import ROOT
from check_rearm61 import CASES, DRIVE, tap
from explore62 import Preview62
from train_rearm62 import branch


TIMING=[(c, dt, wait) for c in (10,13,17) for dt in (-4,0,4,8)
        for wait in (40,65,90,120)]
FOLDER=ROOT/'runs/rearm7'


@lru_cache(None)
def source(n):
    c, dt, off = n if isinstance(n, tuple) else TIMING[n]
    course, seed, wait, fast, hold = CASES[c]
    s = Preview62().controller(course, seed)
    for j in range(-wait, DRIVE + dt):
        if hold and j == -wait:
            s.key('X')
        if hold and j == hold-wait:
            s.key('X', False)
        if j == 0:
            if fast:
                s.key('SHIFT')
            s.key('W')
        s.tick()
    s.key('W', False)
    if fast:
        s.key('SHIFT', False)
    tap(s, 'A')
    tap(s, 'R')
    for _ in range(max(42,off)):
        s.tick()
    assert not s.op.enabled
    return s


def start(n):
    s = branch(source(n))
    s.footing.reset()
    return s


def rollout(s, debug=False, tail=60):
    p=s.p
    stop=len(s.path)
    peak=travel=rate=contact=0.
    last=p.d.qpos[p.qp[[0,2,3,5]]]
    errors=[]
    for j in range(stop+tail):
        u,on = s.tick()
        gx,gy,gz=p.d.xmat[p.base,6:]
        gyro=p.d.sensor('chassis_gyro').data
        q=p.d.qpos[p.qp].reshape(2,3)
        hips=q[:,[0,2]].ravel()
        travel+=float(abs(hips-last).mean())
        last=hips
        peak=max(peak,s.footing.worst)
        contact+=(s.footing.frame_run>0)
        rate=max(rate,float(np.linalg.norm(gyro)))
        if j==stop-1:release=p.tilt()
        if debug and (j%8==0 or j==stop-1):
            print(j,s.phase, 'g', np.round([gx,gy,gz],2),'Y',round(gyro[1],2),'q',np.round(hips,2),
                  'c',s.footing.current,'V',p.d.qvel[p.qv[1::3]].round(1),'u',np.round(u[:3],1))
        if j>=stop:
            errors.append(p.tilt())
            if s.phase=='OFF' or s.guard:break
    ok=s.phase=='DRIVE' and not s.guard and max(errors[-8:])<6 and not s.footing.frame_run
    return dict(ok=bool(ok),release=float(release),final=float(np.mean(errors[-8:])),
                rate=rate,peak=float(peak),travel=travel,contact=contact)


def cost(job):
    from rearm7 import rise_path
    x, ids=job
    results=[]
    for n in ids:
        s=start(n)
        s.path=rise_path(s.p,x)
        b=rollout(s)
        results.append(b)
    loss=[(0 if b['ok'] else 28.)+min(b['final'],65)+.4*b['release']+
          .0015*b['peak']+.65*b['rate']+1.5*b['travel']+.1*b['contact'] for b in results]
    return float(np.mean(loss)+.2*max(loss)), results


def train(name):
    FOLDER.mkdir(exist_ok=True)
    out=FOLDER/(name+'.json')
    if out.exists():raise FileExistsError(out)
    rng=np.random.default_rng(74324)
    mean=np.array([.45,-.58,5.,.3,-.81,4.,.2,-.59,0.,-.1,.01,-9.,2.])
    sigma=np.array([.6,.24,7.,.4,.15,7.,.17,.1,5.,.4,.06,10.,2.])
    lower=np.array([-.8,-1.,-10.,-.6,-1.1,-12.,-.13,-.81,-8.,-.9,-.1,-25.,-4.])
    upper=np.array([1.,-.1,14.,.8,-.41,14.,.5,-.4,8.,.9,.1,22.,6.])
    base=sigma.copy()
    ids=(21,22,38,31)
    best=None
    epochs=[]
    with ProcessPoolExecutor(3) as pool:
        for i in range(7):
            pop=np.clip(rng.normal(mean,sigma,size=(18,len(mean))), lower, upper)
            pop[0]=mean
            rows=list(pool.map(cost, [(x,ids) for x in pop]))
            rank=np.argsort([b[0] for b in rows])
            elite=pop[rank[:5]]
            top=rank[0]
            entry=dict(iteration=i, cost=rows[top][0], cases=rows[top][1], param=pop[top].tolist())
            epochs.append(entry)
            if best is None or entry['cost']<best['cost']:best=entry
            print(i, round(best['cost'],3), [r['ok'] for r in best['cases']], np.round(best['param'],3),flush=True)
            sigma=np.maximum(.08*base,.28*sigma+.72*elite.std(0))
            mean=.2*mean+.8*elite.mean(0)
    with out.open('x') as f:
        json.dump(dict(best=best, cases=[TIMING[i] for i in ids], epochs=epochs), f, indent=2, allow_nan=False)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('tag', help='alphanumeric name under runs/rearm7')
    name=parser.parse_args().tag
    if not name.isalnum():parser.error('use a fresh alphanumeric tag')
    train(name)
