"""Offline CPU CEM search. Copies independent states 560 ms after manual launch."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from copy import copy, deepcopy
from functools import lru_cache
from weakref import proxy
import json
import time
from unittest.mock import patch

import numpy as np

import check_transition62 as base
from drive import ROOT
from explore6 import candidate
from landing7 import Landing7Mixin
from manual_v5 import ManualV5
from motor_limits import Envelope


class Manual7(Landing7Mixin, ManualV5):
    pass


@lru_cache(maxsize=32)
def source(route, cm):
    # Use only the original transition training routes (not holdout62).
    scene = dict(list(base.cases())[14*route], height_cm=-cm)
    with patch.object(base, 'ManualV5', Manual7):
        s = base.setup(scene, candidate(ROOT/'rl/drive62.json'))
    for k in range(-scene['drive_ticks']-scene['idle_ticks'], 28):
        if k == -scene['drive_ticks']:
            if scene['boost']:
                s.key('SHIFT')
            s.key('W')
        if k == 0:
            s.key('7')
        if k == 2:
            s.key('7',False)
        s.tick()
    return s


def branch(model):
    s = copy(model)
    p = s.p = copy(model.p)
    p.d = copy(model.p.d)
    p.envelope = Envelope(p,p.motors)
    s.footing = p.footing = deepcopy(model.footing)
    s.op = copy(model.op)
    s.op.held = set(model.op.held)
    s.driver = copy(model.driver)
    s.driver.owner = proxy(s)
    s.driver.obs = model.driver.obs.copy()
    s.driver.frames = s.driver.obs[:-3].reshape(5,25)
    s.button = deepcopy(model.button)
    s.support = deepcopy(model.support)
    s.recent_imu = list(model.recent_imu)
    s.residual = copy(model.residual)
    s.residual.obs = model.residual.obs.copy()
    s.residual.hist = model.residual.hist.copy()
    return s


def evaluate(x, job):
    i,h,release = job
    s=branch(source(i,h))
    s.landing7_params = x
    low,tilt,rate,end = 9.,0.,0.,0.
    p=s.p
    for t in range(24):
        if t==release:
            s.key('W',False)
            s.key('SHIFT',False)
        s.tick()
        low=min(low,p.d.qpos[2])
        tilt=max(tilt,p.tilt())
        rate=max(rate,abs(p.d.sensor('chassis_gyro').data[1]))
        if t>=18:
            end += p.tilt()
        if s.guard or tilt>40.:
            return 160.
    return (40.*(s.footing.worst>1.) + .003*s.footing.worst +
            24.*(tilt > 25.) + 1.25*tilt + .16*end + .7*rate +
            280.*max(.17-low,0.) + 3.*(not s.support.landed))


LIMITS=np.array([.24,.26,7.])
def score(arg):
    x,jobs=arg
    costs=[evaluate(x,c) for c in jobs]
    smooth=np.mean((np.diff(x,axis=0)/LIMITS)**2)
    return np.mean(costs)+.2*max(costs)+5*smooth+2*np.mean((x/LIMITS)**2)


def train(tag, epochs, size):
    out=ROOT/'runs'/('landing7_'+tag)
    out.mkdir(exist_ok=False)
    rng=np.random.default_rng(7907)
    start=time.perf_counter()
    best=np.zeros((5,3))
    mean=best.copy()
    mean[:,1]=[.11,.12,.12,.09,.04]
    dev=np.broadcast_to(.48*LIMITS,(5,3))
    with ProcessPoolExecutor(2) as pool:
        for i in range(epochs):
            jobs=[(j,35 if i%3 or j%2==0 else 30,8 if (j+i)%2 else None) for j in range(4)]
            jobs.append((i%4,25+5*(i%2),None))
            pop=np.clip(rng.normal(mean,dev,(size,5,3)),-LIMITS,LIMITS)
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
    cli.add_argument('--epochs',type=int,default=16)
    cli.add_argument('--size',type=int,default=28)
    args=cli.parse_args()
    if not args.tag.isalnum() or args.size<5 or args.epochs<1:
        cli.error('Use alphanumeric tag, size >= 5, epochs >= 1')
    train(args.tag,args.epochs,args.size)
