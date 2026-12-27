"""Compare the former righting logic with V10 on identical guide geometry."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import json
from unittest.mock import patch
from explore10 import Preview10, ROOT
from contextlib import nullcontext
from collections import Counter
import righting10

@lru_cache(None)
def viewer():
    return Preview10()

def trial(job):
    course,seed,mode,cut=job
    ctx=nullcontext() if mode=='candidate' else patch.object(righting10,'attach',lambda s:None)
    with ctx:s=viewer().controller(course,seed)
    for _ in range(100):s.tick()
    assert not s.op.enabled
    start=s.p.d.xmat[s.p.base,6:9].tolist()
    s.key('R')
    s.key('R',False)
    tag=getattr(s,'rearm7_tag',None)
    support=[]
    limits={'roller':0.,'body':0.}
    peaks=[]
    previous=s.phase
    events=[]
    for i in range(400 if cut is None else cut+30):
        if i==cut:
            s.key('R')
            s.key('R',False)
        s.tick()
        if cut is not None and i>=cut:
            assert not s.op.enabled and s.trace9.motor_peak==0.
        if previous!=s.phase:
            events.append([i,s.phase,s.p.tilt(),s.notice])
            previous=s.phase
        for pair in s.trace9.pairs.values():
            name='roller' if pair['geom'].startswith('roller_') else 'body'
            limits[name]=max(limits[name],pair['peak_n'])
        support.append(s.trace9.both/16.)
        peaks.append(s.p.tilt())
    ok=bool(s.phase=='DRIVE' and s.op.enabled and not s.guard and
           max(peaks[-25:])<6 and sum(support[-25:])>=20)
    return dict(course=course,seed=seed,mode=mode,cut=cut,tag=tag,imu=start,ok=ok,events=events,
                end=s.phase,tail_tilt=max(peaks[-25:]),support=sum(support[-25:])/25,peak_N=limits)

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    args=cli.parse_args()
    dest=ROOT/f'results/righting10_{args.tag}.json'
    if dest.exists():raise FileExistsError(dest)
    jobs=[(c,seed,k,None) for c in '23456' for seed in [31,32,33,230,610,8456,30491]
          for k in ('legacy','candidate')]
    jobs.extend((c,31,'candidate',cut) for c in '3456' for cut in [1,63,126])
    with ProcessPoolExecutor(4) as pool:
        rows=list(pool.map(trial,jobs))
    print(Counter((r['mode'],r['course']) for r in rows if r['ok']))
    with dest.open('x') as f:json.dump(rows,f,indent=2,allow_nan=False,default=float)
