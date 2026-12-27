"""Native MuJoCo CPU cross-entropy search on pre-launched branches only."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from copy import copy
from functools import lru_cache
import json
from time import perf_counter

import mujoco as mj
import numpy as np

from drive import ROOT, R
from explore7 import Preview7
from explore9 import Preview9
from fit_landing7 import branch
import jump10

# Different idle time, sub-tick translations and seeds from the 65/31 scan.
# The 50 Hz input and output clocks are not modified.
CASES = (('9',155,.014), ('9',156,.021), ('9',157,.019), ('9',158,.025),
         ('9',160,.022), ('9',164,.016), ('9',166,.014),
         ('1',151,.008), ('1',114,.025))

@lru_cache(None)
def viewer():
    return Preview9()


def model_context(variant):
    from geometry10 import geometry
    return geometry(variant)


@lru_cache(maxsize=16)
def source(case,variant):
    course,ticks,dx = case
    with model_context(variant):
        s = Preview7.controller(viewer(), course, 72016+ticks)
    p = s.p
    if variant=='guides':
        assert p.m.nq==29 and p.m.nv==28
    p.d.qpos[0] += dx
    mj.mj_forward(p.m,p.d)
    s.configure_drive()
    for _ in range(68):
        s.tick()
    s.key('W')
    for _ in range(ticks):
        s.tick()
    s.key('7')
    for i in range(16):
        if i == 1:
            s.key('7', False)
        if i == 6 and course == '9':
            s.key('W', False)
        s.tick()
    assert s.phase == 'JUMP' and s.index == 16 and s.skill is not None
    return s


def fork(s):
    u = branch(s)
    u.op.plant = u.p
    u.skill = copy(s.skill)
    u.skill.history = s.skill.history.copy()
    u.skill.obs = s.skill.obs.copy()
    return u


def evaluate(scene,x,long=False):
    s = jump10.attach(fork(scene), x)
    p = s.p
    platform = s.course == '9'
    edge = p.m.geom_pos[p.step_id,0] - p.m.geom_size[p.step_id,0] if platform else -100.
    angle = rate = tilt = worst = 0.
    clearance = .1
    bad = False
    descent = s.course == 'O'
    for t in range(84 if long else 37 if descent else 22):
        if descent and t == 4:
            s.key('W', False)
        s.tick()
        z = p.d.xpos[p.wheels,2].min()-R
        gap = p.d.xpos[p.wheels,0].min()-edge
        # Distance to the step corner enters the training loss only.
        if platform and gap <= 0:
            clearance = min(clearance, np.hypot(gap,max(0.,z+R-.20))-R)
        tilt = max(tilt,p.tilt())
        angle += p.tilt()
        rate = max(rate,abs(p.d.sensor('chassis_gyro').data[1]))
        worst = max(worst,s.footing.worst)
        if worst > 0. or s.guard or tilt > 25. or gap < -.1 and t >= 10:
            bad = True
            break
    fail = bool(bad or z < (.19 if platform else -.002) or not s.support.landed or
                (long and (s.phase!='DRIVE' or p.tilt()>8.)))
    return (60.*fail + 20.*(worst>0.) + .001*worst + .55*tilt +
            .033*angle + .9*rate + 110.*max(.006-clearance,0.) +
            2.*abs(p.d.qvel[0]-2.) + .35*p.tilt() + 10.*s.guard)


def score(job):
    case,variant,pop,long = job
    s = source(case,variant)
    return [evaluate(s,x,long) for x in pop]


def train(args):
    out = ROOT/'runs'/('jump10_'+args.tag)
    out.mkdir(exist_ok=False)
    rng = np.random.default_rng(args.seed)
    limits = jump10.LIMITS
    mean = np.zeros(jump10.SHAPE)
    mean[:,1] = [-.01,-.105,-.12,-.03]
    if args.init:
        mean = jump10.load(ROOT/args.init)
    best = mean.copy()
    sd = np.broadcast_to(limits*args.scale,mean.shape)
    start = perf_counter()
    variant = args.geometry
    with ProcessPoolExecutor(args.workers) as pool:
        for n in range(args.epochs):
            pop = np.clip(rng.normal(mean,sd,(args.pop,*mean.shape)),-limits,limits)
            pop[0], pop[1], pop[2] = best, mean, 0.
            if args.mix:
                second = jump10.load(ROOT/args.mix)
                pop = np.array([np.zeros_like(second)] +
                               [a*((1.-b)*mean+b*second) for a in (.5,.65,.8,1.)
                                for b in (0.,.25,.5,.75,1.)])
            y = np.asarray(list(pool.map(score,[(case,variant,pop,args.long) for case in CASES])))
            loss = y.mean(0) + .09*y.max(0) + 2.*np.mean((pop/limits)**2,axis=(1,2))
            # Never promote a gain that breaks the flat jump or the centre
            # and late windows of the original single step.
            loss += 65.*np.any(y[(3 if args.long else 4):]>=60.,axis=0)
            base = 0 if args.mix else 2
            top = pop[loss.argsort()[:max(3,args.pop//4)]]
            best = top[0].copy()
            mean = .18*mean + .82*top.mean(0)
            sd = np.maximum(.025*limits,.28*sd+.72*top.std(0))
            row = dict(iter=n,elapsed=round(perf_counter()-start,3),score=loss.min(),base=loss[base],
                       args=vars(args),losses=loss.tolist(),costs=y.tolist(),
                       geometry=variant,seed=args.seed,cases=CASES,best=best.tolist(),mean=mean.tolist(),
                       best_cost=y[:,loss.argmin()].tolist(),base_cost=y[:,base].tolist())
            with (out/'metrics.jsonl').open('a') as f:
                print(json.dumps(row,allow_nan=False),file=f)
            print(n,row['elapsed'],round(row['score'],3),round(row['base'],3),
                  y[:,loss.argmin()].round(1),flush=True)
    with (out/'policy.json').open('x') as f:
        json.dump(row,f,indent=2,allow_nan=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--tag',required=True)
    parser.add_argument('--workers',type=int,choices=(1,2),default=2)
    parser.add_argument('--epochs',type=int,default=12)
    parser.add_argument('--pop',type=int,default=16)
    parser.add_argument('--seed',type=int,default=178702)
    parser.add_argument('--scale',type=float,default=.4)
    parser.add_argument('--init')
    parser.add_argument('--long',action='store_true')
    parser.add_argument('--mix')
    parser.add_argument('--geometry',choices=('split','guides','v9'),default='guides')
    parser.add_argument('--descent',action='store_true')
    args = parser.parse_args()
    if not args.tag.isalnum() or args.epochs<1 or args.pop<6:
        parser.error('Use an alphanumeric tag, >=1 epoch, >=6 population')
    if args.descent:
        CASES = CASES + (('O',76,.002),('O',77,.021),('O',82,.017),('O',94,.013))
    if args.mix:
        args.epochs = 1
        args.long = True
    train(args)
