"""CPU native-MuJoCo CEM of a small feedback head on the frozen V9 PPO actor.
The optimiser may observe geometry and impulse. The controller cannot.
"""
import os
os.environ['CUDA_VISIBLE_DEVICES']='-1'
os.environ['OMP_NUM_THREADS']='1'
os.environ['OPENBLAS_NUM_THREADS']='1'
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import json,time
import numpy as np
import mujoco as mj
from drive import ROOT
from fit_perch8 import snapshot
from climb9 import impact
from climb10 import Feedback,SCHEMA,DIM
from audit_climb10 import create,ac,variant
from check_drive6 import Score

@lru_cache(None)
def endpoint(case,legacy,drive):
    s=create(case,legacy,drive)
    for _ in range(100):s.tick()
    ac.tap(s,'F')
    for _ in range(150):s.tick()
    if case[-2]:s.key('SHIFT')
    s.key('W')
    for i in range(330):
        if case[-1] and i in (30,31):s.key('D',i==30)
        if s.perch.state=='armed' and impact(s):break
        s.tick()
    else:return
    if s.guard or not s.perch.available():return
    p=s.p
    state=np.empty(mj.mj_stateSize(p.m,mj.mjtState.mjSTATE_INTEGRATION))
    mj.mj_getState(p.m,p.d,state,mj.mjtState.mjSTATE_INTEGRATION)
    objects=(s,s.driver,s.op,s.perch,s.button,s.recovery9,s.curb9)
    saved=[(o,snapshot(o)) for o in objects]
    s.perch.actor=Feedback(s.perch.actor,np.zeros(DIM))
    return s,state,saved

def restore(bank):
    s,state,saved=bank
    for obj,fields in saved:
        for k,v in fields.items():
            if isinstance(v,np.ndarray):getattr(obj,k)[:]=v
            else:setattr(obj,k,v.copy() if hasattr(v,'copy') else v)
    s.footing.reset()
    p=s.p
    mj.mj_setState(p.m,p.d,state,mj.mjtState.mjSTATE_INTEGRATION)
    p.envelope.update()
    mj.mj_forward(p.m,p.d)
    mj.mj_setState(p.m,p.d,state,mj.mjtState.mjSTATE_INTEGRATION)
    return s

def cost(bank,case,params,horizon,guides=False):
    s=restore(bank)
    p=s.p
    sc=p.monitor=Score(p,'up10')
    s.perch.actor.params=params
    s.perch.actor.early=False
    target=2.2 if case[-2] else 2.
    worst=tilt_cost=0.
    limit=260 if guides else 126
    for j in range(horizon):
        s.tick()
        tilt=p.tilt()
        worst=max(worst,tilt)
        tilt_cost+=max(0.,tilt-10.)*.015
        if s.guard or sc.n>limit:break
    v=p.d.qvel
    forward=p.d.xpos[p.wheels,0].min()-case[1]
    wheel_z=p.d.xpos[p.wheels,2].min()-.068
    failed=s.guard or s.perch.state!='handoff' or sc.n>limit
    # All non-wheel contacts still get the full original penalty. Additionally
    # penalize any impact with a non-roller part and extreme point loads.
    safety=0.
    if guides:
        safety=35.*any(not part.startswith('roller_') for part in sc.parts)+.004*sc.peak
    # Penalise every unapproved non-wheel contact and its impulse. No positive
    # contact reward. Speed error is relaxed during the compression itself.
    return (safety+22.*failed + 9.*(sc.n>0)+.05*sc.n+.18*sc.impulse+.0016*sc.peak+
            .10*worst+tilt_cost+.36*tilt+.45*abs(v[4])+.2*abs(v[5])+
            19.*max(.33-forward,0.)+25.*max(.2-wheel_z,0.)+2.*abs(v[0]-target)+
            4.*max(.5-sum(sc.support)/240.,0.)+.05*params@params)

def population(job):
    case,legacy,drive,candidates,horizon=job
    bank=endpoint(case,legacy,drive)
    if not bank:return np.full(len(candidates),100.)
    return [cost(bank,case,z,horizon,legacy=='guides') for z in candidates]

def train(a):
    out=ROOT/'runs'/a.tag
    if not a.tag.startswith('climb10') or not a.tag.isalnum():raise ValueError('bad run tag')
    out.mkdir(exist_ok=False)
    if a.guard_from:
        parent=json.loads((ROOT/a.guard_from).read_bytes())
        result=dict(schema=SCHEMA,params=parent['params'],asymmetry_guard=True,
                    calibration=a.guard_from,args=vars(a))
        with (out/'guard.json').open('x') as f:json.dump(result,f,allow_nan=False,indent=2)
        return
    rng=np.random.default_rng(a.seed)
    cases=list(ac.fresh(a.n,a.seed))
    mean=np.zeros(DIM)
    if a.init:mean=np.asarray(json.loads((ROOT/a.init).read_bytes())['params'])
    scale=np.full(DIM,a.sigma)
    scale[-1]=.8
    best=np.inf
    start=time.perf_counter()
    with ProcessPoolExecutor(max_workers=a.workers) as pool:
        for it in range(a.iters):
            cand=np.clip(mean+scale*rng.normal(size=(a.pop,DIM)),-2.,2.)
            cand[0]=mean
            if it:cand[1]=winner
            losses=np.array(list(pool.map(population,[(c,a.legacy,a.drive,cand,a.horizon) for c in cases])))
            scores=losses.mean(0)+.08*losses.max(0)
            elite=cand[scores.argsort()[:max(3,a.pop//4)]]
            mean=mean*.2+elite.mean(0)*.8
            scale=scale*.25+.75*elite.std(0).clip(.025,.65)
            if scores.min()<best:
                best=float(scores.min())
                winner=cand[scores.argmin()]
            report=dict(schema=SCHEMA,params=winner.tolist(),cases=cases,args=vars(a),
                        scores=losses.tolist(),best=best,seconds=round(time.perf_counter()-start,2))
            with (out/f'iter_{it}.json').open('x') as f:json.dump(report,f,allow_nan=False)
            print(it,round(best,2),report['seconds'],losses[:,scores.argmin()].round(1),flush=True)

if __name__=='__main__':
    cli=ArgumentParser()
    cli.add_argument('--tag',default='climb10a')
    variant(cli)
    cli.add_argument('--n',type=int,default=8)
    cli.add_argument('--seed',type=int,default=616147)
    cli.add_argument('--pop',type=int,default=14)
    cli.add_argument('--iters',type=int,default=16)
    cli.add_argument('--workers',type=int,choices=[1,2],default=2)
    cli.add_argument('--horizon',type=int,default=35)
    cli.add_argument('--drive')
    cli.add_argument('--init')
    cli.add_argument('--guard-from')
    cli.add_argument('--sigma',type=float,default=.32)
    train(cli.parse_args())
