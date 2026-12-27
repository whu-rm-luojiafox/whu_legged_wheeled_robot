"""Offline restart search. Includes the whole end of lift and balance handoff."""
import json,time
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import numpy as np
from drive import ROOT
from fit_landing7 import branch
import rise11,incident11
from unittest.mock import patch

@lru_cache(None)
def source(case):
    s,rows=incident11.restore(*case)
    for r in rows:
        for k in r['keys']:s.key(k[1:],k[0]=='+')
        if s.phase=='SETTLING' and s.off_ticks>=s.settle_ticks:
            s.enable()
            break
        s.tick()
    assert s.phase=='RISE' and not s.index
    s.op.length=s.saved_length=.22
    del s.footing.observe
    return s

def score(s,gain):
    b=branch(s)
    for k in ('tick','command','key','enable'):delattr(b,k)
    del b.driver.step
    b.op.plant=b.p
    b.op.length=.22
    rise11.set_path(b,gain)
    p=b.p
    peak=rate=force=total=0.
    for i in range(len(b.path)+38):
        b.tick()
        if not b.op.enabled:return 160.+p.tilt()
        if b.phase=='DRIVE':
            peak=max(peak,p.tilt())
            rate=max(rate,abs(p.d.sensor('chassis_gyro').data[1]))
            total+=p.tilt()
            if b.guard:break
        elif i>30:force=max(force,b.footing.worst)
        if b.phase=='RISE' and b.index==len(b.path):b.footing.reset()
    return (60.*b.guard+.8*peak+rate+.04*total+1.5*p.tilt()+6.*np.linalg.norm(p.d.qvel[:2])
            +.001*force+38.*(b.footing.worst>1.)+.005*b.footing.worst)

def run(job):
    case,pop=job
    return [score(source(case),x) for x in pop]

if __name__=='__main__':
    t=time.perf_counter()
    cases=[(57,81.10),(61,84.14)]
    rng=np.random.default_rng(71141)
    out=ROOT/'runs/rise11a'
    out.mkdir(exist_ok=False)
    mean=best=np.zeros_like(rise11.LIMITS)
    sd=.55*rise11.LIMITS
    with ProcessPoolExecutor(2) as pool:
        for ep in range(9):
            pop=np.clip(rng.normal(mean,sd,(14,*mean.shape)),-rise11.LIMITS,rise11.LIMITS)
            pop[0],pop[1],pop[2]=best,mean,0.
            cost=np.array(list(pool.map(run,[(c,pop) for c in cases])))
            loss=cost.mean(0)+.4*cost.max(0)+5.*((pop/rise11.LIMITS)**2).mean((1,2))
            elite=pop[loss.argsort()[:4]]
            best=elite[0].copy()
            mean=.12*mean+.88*elite.mean(0)
            sd=np.maximum(.04*rise11.LIMITS,.25*sd+.75*elite.std(0))
            row=dict(epoch=ep,seconds=round(time.perf_counter()-t,2),cases=cases,best=best.tolist(),
                     base=cost[:,2].tolist(),cost=cost[:,loss.argmin()].tolist())
            with (out/'metrics.jsonl').open('a') as f:print(json.dumps(row,allow_nan=False),file=f)
            print(ep,row['seconds'],row['base'],row['cost'],flush=True)
    (out/'policy.json').write_text(json.dumps(row,allow_nan=False,indent=2))
