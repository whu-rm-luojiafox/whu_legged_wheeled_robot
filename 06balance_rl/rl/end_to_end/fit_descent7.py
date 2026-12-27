"""CPU-only fit for direct drive-off. Clone the naturally unloaded state."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import json
import time
from unittest.mock import patch

import numpy as np

from drive import ROOT
from fit_landing7 import branch, Manual7
from probe_drop63 import viewer, DROPS, TESTS
import explore6

@lru_cache(maxsize=64)
def source(h, leg, index, start=9):
    seed, boost, release = TESTS[index]
    with patch.object(explore6, 'ManualV5', Manual7):
        s = viewer().controller(DROPS[h],seed)
    delta = leg - 22
    key = 'X' if delta>0 else 'C'
    for k in range(-164, 205):
        t = k+130
        if 0 <= t < 8*abs(delta) and t%8 in (0,1):
            s.key(key, t%8==0)
        if k == 0:
            if boost:
                s.key('SHIFT')
            s.key('W')
        if k == release:
            s.key('W',False)
            if boost:
                s.key('SHIFT',False)
        if s.drop_index == start:
            return s
        s.tick()
    raise ValueError((h,leg,index))


def evaluate(x, job):
    s=branch(source(*job))
    s.descent7_params=x
    low,tilt,rate,end = 9.,0.,0.,0.
    p=s.p
    for t in range(26):
        s.tick()
        low=min(low,p.d.qpos[2])
        tilt=max(tilt,p.tilt())
        rate=max(rate,abs(p.d.sensor('chassis_gyro').data[1]))
        if t>=20:
            end += p.tilt()
        if s.guard or tilt>42.:
            return 170.
    return (50.*(s.footing.worst>1.) + .004*s.footing.worst +
            24.*(tilt > 20.) + 1.8*tilt + .32*end + .65*rate +
            290.*max(.17-low,0.))


LIMITS=np.array([.17,.22,5.])
def score(arg):
    x,jobs=arg
    costs=[evaluate(x,c) for c in jobs]
    smooth=np.mean((np.diff(x,axis=0)/LIMITS)**2)
    return np.mean(costs)+.25*max(costs)+4*smooth+3*np.mean((x/LIMITS)**2)


def train(tag, epochs, size):
    out=ROOT/'runs'/('descent7_'+tag)
    out.mkdir(exist_ok=False)
    rng=np.random.default_rng(77751)
    start=time.perf_counter()
    best=np.zeros((4,3))
    mean=best.copy()
    mean[:,1]=[.13,.12,.09,.02]
    dev=np.broadcast_to(.48*LIMITS,(4,3))
    with ProcessPoolExecutor(2) as pool:
        for i in range(epochs):
            jobs=[(35,leg,(i+j)%4) for j,leg in enumerate((17,22,26,30,34))]
            jobs.extend([(30,17,(i+3)%4), (30,34,(i+2)%4)])
            pop=np.clip(rng.normal(mean,dev,(size,4,3)),-LIMITS,LIMITS)
            pop[0],pop[1],pop[2]=best,mean,0
            y=np.asarray(list(pool.map(score,[(x,jobs) for x in pop])))
            elite=pop[y.argsort()[:max(4,size//5)]]
            best=elite[0].copy()
            mean=.22*mean+.78*elite.mean(0)
            dev=np.maximum(.05*LIMITS,.3*dev+.70*elite.std(0))
            row=dict(iteration=i,jobs=jobs,top=y.min(),base=y[2],current=y[1],best=best.tolist(),mean=mean.tolist(),
                     seconds=round(time.perf_counter()-start,2))
            print(i, row['seconds'], round(y.min(),3), round(y[2],3), round(y[1],3),flush=True)
            with (out/'metrics.jsonl').open('a') as f:
                print(json.dumps(row,allow_nan=False),file=f)
    with (out/'policy.json').open('x') as f:
        json.dump(row,f,indent=2,allow_nan=False)


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--epochs',type=int,default=13)
    cli.add_argument('--size',type=int,default=22)
    args=cli.parse_args()
    if not args.tag.isalnum() or args.size<5 or args.epochs<1:
        cli.error('Use alphanumeric tag, size >= 5, epochs >= 1')
    train(args.tag,args.epochs,args.size)
