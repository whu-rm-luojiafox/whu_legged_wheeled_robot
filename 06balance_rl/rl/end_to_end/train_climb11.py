"""Native MuJoCo CEM on feedback at the first-to-second ledge transition.
Only the scorer receives terrain position and contact data. No GPU, no live IO.
"""
from climb11_cases import cases,setup,approach,ROOT,climb11
import time,json
from concurrent.futures import ProcessPoolExecutor
from argparse import ArgumentParser
from functools import lru_cache
import numpy as np
import mujoco as mj
from train_climb10 import snapshot,restore
from check_drive6 import Score

@lru_cache(None)
def bank(c):
    s=setup(c,'base',False)
    for i in approach(s,c):
        s.tick()
        if s.guard:return None
        if s.perch.k==14 and s.perch.state=='active':break
    else:return None
    p=s.p
    state=np.empty(mj.mj_stateSize(p.m,mj.mjtState.mjSTATE_INTEGRATION))
    mj.mj_getState(p.m,p.d,state,mj.mjtState.mjSTATE_INTEGRATION)
    fields=[(o,snapshot(o)) for o in (s,s.driver,s.op,s.perch,s.button,s.recovery9,s.curb9)]
    return s,state,fields

def episode(data,c,params,horizon):
    s=restore(data)
    p=s.p
    s.perch.params=params
    sc=p.monitor=Score(p,'up10')
    sc.surfaces.update(s.footing.surfaces)
    if c[-1]:sc.target=p.m.geom('upper11').id
    tilt=0.
    max_tilt=0.
    for j in range(horizon):
        s.tick()
        tilt+=max(p.tilt()-9.,0.)
        max_tilt=max(max_tilt,p.tilt())
        if s.guard or sc.n>360:break
    v=p.d.qvel
    x=min(p.d.xpos[p.wheels,0])-c[1]-c[-1]
    z=min(p.d.xpos[p.wheels,2])-.068
    fired=s.perch.count
    good=x>.23 and sum(sc.support)>190 and not s.guard and p.tilt()<6.
    target=.30 if c[-1] else .20
    # Smooth score even on failed candidates. Separately penalise guide and structural loads.
    body=any(not part.startswith('roller_') for part in sc.parts)
    return (45.*s.guard+20.*(fired!=(2 if c[-1] else 1))+5.*(s.perch.state=='aborted')
            +35.*body+6.*(sc.n>0)+.004*sc.peak+.11*sc.impulse+.025*sc.n
            +.035*tilt+.43*p.tilt()+.17*max_tilt+.75*abs(v[4])+.55*abs(v[5])
            +60.*max(.38-x,0.)+87.*max(target-z,0.)+3.*abs(v[0]-2.)
            +18.*(1.-sum(sc.support)/240.)-25.*good+.14*params@params)

def evaluate(job):
    c,candidates,horizon=job
    data=bank(c)
    if data is None:return None
    return [episode(data,c,z,horizon) for z in candidates]

def main(a):
    out=ROOT/'runs'/a.tag
    if not a.tag.startswith('climb11') or not a.tag.isalnum():raise ValueError(a.tag)
    out.mkdir(exist_ok=False)
    rng=np.random.default_rng(a.seed)
    pool=list(cases(a.n,a.seed))+list(cases(a.singles,a.seed+100,False))
    mean=np.zeros(climb11.DIM)
    if a.init:mean=climb11.read(ROOT/a.init).copy()
    sigma=np.full(climb11.DIM,a.sigma)
    best=np.inf
    start=time.perf_counter()
    with ProcessPoolExecutor(a.workers) as workers:
        for it in range(a.iters):
            batch=(mean+rng.normal(size=(a.pop,climb11.DIM))*sigma).clip(-2,2)
            batch[0]=mean
            if it:batch[1]=winner
            results=list(workers.map(evaluate,[(c,batch,a.horizon) for c in pool]))
            valid=[i for i,v in enumerate(results) if v is not None]
            losses=np.asarray([results[i] for i in valid])
            # Optional extra weight for difficult single ledges, evaluated separately in the audit.
            losses[np.array([not pool[i][-1] for i in valid])]*=a.single_weight
            cost=losses.mean(0)+.09*losses.max(0)
            elite=batch[cost.argsort()[:max(3,a.pop//4)]]
            mean=.82*elite.mean(0)+.18*mean
            sigma=.28*sigma+.72*elite.std(0).clip(.022,.7)
            if cost.min()<best:
                best=float(cost.min())
                winner=batch[cost.argmin()].copy()
            report=dict(schema=climb11.SCHEMA,params=winner.tolist(),cases=pool,valid=valid,
                        args=vars(a),scores=results,cost=best,seconds=round(time.perf_counter()-start,2))
            with (out/f'iter_{it}.json').open('x') as f:json.dump(report,f,allow_nan=False)
            print(it,round(best,2),report['seconds'],losses[:,cost.argmin()].round(1),flush=True)

if __name__=='__main__':
    cli=ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--seed',type=int,default=184245)
    cli.add_argument('--init')
    cli.add_argument('--workers',type=int,choices=(1,2,3),default=2)
    cli.add_argument('--n',type=int,default=6)
    cli.add_argument('--singles',type=int,default=2)
    cli.add_argument('--single-weight',type=float,default=1.)
    cli.add_argument('--pop',type=int,default=14)
    cli.add_argument('--iters',type=int,default=12)
    cli.add_argument('--sigma',type=float,default=.47)
    cli.add_argument('--horizon',type=int,default=52)
    main(cli.parse_args())
