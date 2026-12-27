"""Fit a separate compact closed-loop impact response on native MuJoCo."""
import argparse,json,time
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from unittest.mock import patch
import numpy as np
import mujoco as mj
import fit_reflex71 as sim
from drive import ROOT
from curb9 import impact,correction

CASES=((5,22,2.25,0),(5,19,2.35,1),(5,24,2.16,-1),(5,21,2.28,0),
       (5,20,2.41,-2),(5,26,2.25,3),(4,19,2.21,1),(4,22,2.23,-3),
       (5.5,23,2.34,0),(6,22,2.28,-2),(6,19,2.18,0),(4.8,22,2.39,1))
@lru_cache(maxsize=16)
def setup(case,model):
    with patch.object(sim,'default',lambda:ROOT/model),patch.object(sim,'impact',impact):
        return sim.scene.__wrapped__(*case)

def fit_case(job):
    case,model,params=job
    scene=setup(case,model)
    if scene is None:return np.full(len(params),75.)
    s,a,score=scene
    p=s.p
    d=s.driver
    costs=[]
    for coef in params:
        for name in ('qpos','qvel','qacc_warmstart','ctrl'):
            getattr(p.d,name)[:]=a[name]
        p.d.time=a['time']
        p.envelope.update()
        mj.mj_forward(p.m,p.d)
        p.d.qacc_warmstart[:]=a['qacc_warmstart']
        d.obs[:]=a['obs']
        for name,v in a['driver'].items():setattr(d,name,v)
        p.monitor=score
        score.__init__(p,'up10')
        u=a['applied']
        pitch=[]
        slew=0.
        for j in range(26):
            base=d.step(p,(2.,0.,case[1]/100),u)
            v=correction(base,d,coef) if j<12 else base
            slew+=np.abs((v-u)*[1.,.04,1.,1.,.04,1.]).mean()
            u=v
            p.advance(u)
            pitch.append(np.linalg.norm(p.d.xmat[p.base,6:8]))
            if pitch[-1]>.53 or score.n>40:break
        x=min(p.d.xpos[p.wheels,0])-case[2]
        costs.append(23.*max(pitch)+14.*np.mean(pitch)+14.*pitch[-1]+
            10.*(score.n>0)+.18*min(50,score.n)+.24*min(score.impulse,45.)+.001*min(6000.,score.peak)+
            22.*max(0.,.62-x)+2.*abs(p.d.qvel[0]-2.)+2.*max(0.,.75-sum(score.support)/240.)+
            .10*slew+12.*(len(pitch)<26)+.30*abs(p.d.qvel[4]))
    return costs

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',default='curb9_a')
    cli.add_argument('--drive',default='runs/terrain9_a/combo_60.onnx')
    cli.add_argument('--iters',type=int,default=18)
    cli.add_argument('--workers',type=int,default=3)
    cli.add_argument('--low',action='store_true')
    cli.add_argument('--init')
    args=cli.parse_args()
    out=ROOT/'runs'/args.tag
    out.mkdir(exist_ok=False)
    rng=np.random.default_rng(917531)
    if args.low:
        CASES=((5,22,2.25,0),(5,19,2.35,1),(5,24,2.16,-1),(5,21,2.28,0),
               (5,20,2.41,-2),(5,22,2.27,3),(4,19,2.21,1),(4,22,2.23,-3),
               (5.4,23,2.34,0),(5,22,2.25,-2),(5,18,2.18,0),(4.8,22,2.39,1))
    mean=np.asarray(json.loads((ROOT/args.init).read_bytes())['coef']) if args.init else np.zeros((3,4))
    scale=np.full_like(mean,.15 if args.init else .6)
    best=np.inf
    t=time.perf_counter()
    with ProcessPoolExecutor(args.workers) as pool:
        for i in range(args.iters):
            cand=np.clip(mean+scale*rng.normal(size=(18,3,4)),-2.,2.)
            cand[0]=mean
            scores=np.asarray(list(pool.map(fit_case,[(c,args.drive,cand) for c in CASES])))
            cost=scores.mean(0)+.12*scores.max(0)
            top=cand[np.argsort(cost)[:5]]
            mean=.20*mean+.8*top.mean(0)
            scale=.2*scale+.8*top.std(0).clip(.018 if args.low else .05)
            if cost.min()<best:
                best=cost.min()
                winner=cand[cost.argmin()]
            report=dict(cases=CASES,drive=args.drive,loss=float(best),coef=winner.tolist(),
                        scores=scores.tolist(),seconds=round(time.perf_counter()-t,2))
            with (out/f'iter_{i}.json').open('x') as f:json.dump(report,f,allow_nan=False)
            print(i,report['seconds'],round(best,2),scores[:,cost.argmin()].round(1),flush=True)
