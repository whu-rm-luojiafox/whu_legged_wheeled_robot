"""Offline MuJoCo cross-entropy optimization for standing jumps only."""
import argparse,json,time
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import numpy as np
from drive import ROOT
from fit_landing7 import branch
import cushion11
import incident11

# Include a reproduced incident as a training case, never as a holdout.
CASES=('incident72',17,19,22,28,33)

@lru_cache(None)
def source(case):
    if case=='incident72':
        s,rows=incident11.restore(72,420.62)
        release=6
    else:
        s=incident11.baseline().controller('1',40100+case)
        s.op.length=case*.01
        s.p.m.actuator_biasprm[6:8,0]=[98.,102.] if case in (17,33) else [100.,100.]
        for _ in range(109):s.tick()
        release=2
    s.key('7')
    for j in range(70):
        if j==release:s.key('7',False)
        s.tick()
        if s.phase=='JUMP' and s.index==12:break
    assert s.phase=='JUMP' and s.index==12
    # Drop only the viewer's contact trace hook before cloning this branch.
    del s.footing.observe
    return s

def cost(s,gains):
    b=branch(s)
    for name in ('tick','key','command'):delattr(b,name)
    del b.driver.step
    b.op.plant=b.p
    cushion11.attach(b,gains,blend=False)
    p=b.p
    start=p.d.qpos[:2].copy()
    peak=rate=total=0.
    for k in range(40):
        b.tick()
        a=p.tilt()
        total+=a
        if k>=12:
            rate=max(rate,abs(p.d.sensor('chassis_gyro').data[1]))
            peak=max(peak,a)
        if b.guard or a>24. or b.footing.worst>1.:break
    dx=np.linalg.norm(p.d.qpos[:2]-start)
    return (70.*b.guard+45.*(b.footing.worst>1.)+.003*b.footing.worst+30.*(not b.support.landed)
            +.85*peak+.024*total+1.2*a+14.*dx+5.*np.linalg.norm(p.d.qvel[:2])+.45*rate)

def evaluate(job):
    case,pop=job
    s=source(case)
    return [cost(s,g) for g in pop]

def train(a):
    out=ROOT/'runs'/('cushion11_'+a.tag)
    out.mkdir(exist_ok=False)
    t=time.perf_counter()
    rng=np.random.default_rng(a.seed)
    best=mean=np.zeros(cushion11.SHAPE)
    sd=.36
    with ProcessPoolExecutor(a.workers) as pool:
        for epoch in range(a.epochs):
            pop=np.clip(rng.normal(mean,sd,(a.pop,*mean.shape)),-3.,3.)
            pop[0],pop[1],pop[2]=best,mean,0.
            y=np.asarray(list(pool.map(evaluate,[(c,pop) for c in CASES])))
            loss=y.mean(0)+.45*y.max(0)+.30*y[0]+2.*np.mean(pop**2,axis=(1,2,3))
            elite=pop[np.argsort(loss)[:max(3,a.pop//4)]]
            best=elite[0].copy()
            mean=.2*mean+.8*elite.mean(0)
            sd=np.maximum(.035,.25*sd+.75*elite.std(0))
            row=dict(epoch=epoch,seconds=round(time.perf_counter()-t,2),args=vars(a),
                     best=best.tolist(),cases=CASES,loss=loss.min(),base=loss[2],
                     costs=y[:,loss.argmin()].tolist(),baseline=y[:,2].tolist())
            with (out/'metrics.jsonl').open('a') as f:print(json.dumps(row,allow_nan=False),file=f)
            print(epoch,row['seconds'],round(loss.min(),2),round(loss[2],2),np.round(row['costs'],2),flush=True)
    (out/'policy.json').write_text(json.dumps(row,allow_nan=False,indent=2))

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--tag',required=True)
    parser.add_argument('--epochs',type=int,default=10)
    parser.add_argument('--pop',type=int,default=16)
    parser.add_argument('--seed',type=int,default=180734)
    parser.add_argument('--workers',type=int,default=3)
    a=parser.parse_args()
    if not a.tag.isalnum() or a.epochs<1 or a.pop<6:parser.error('invalid settings')
    train(a)
