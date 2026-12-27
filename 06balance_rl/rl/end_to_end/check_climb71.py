"""Paired blind approach suite. No key 7 in any of these tests."""
import argparse
import json
from functools import lru_cache
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
import numpy as np
import check_drive6 as base
from drive import ROOT
from explore7 import Preview7
from manual7 import ManualV7
from climb71 import attach

@lru_cache(None)
def default():
    return Preview7().model

def run(job):
    c,mode,model=job
    setup=base.setup
    events=[]
    def create(row,path):
        s=setup(row,path)
        if mode!='off':
            attach(s,path,mode)
        tick=s.tick
        def watch():
            r=tick()
            if getattr(s.driver,'assist','') or getattr(s.driver,'capped',False):
                events.append([round(s.p.d.time,4),s.driver.assist,s.driver.capped])
            return r
        s.tick=watch
        return s
    with patch.object(base,'ManualV5',ManualV7),patch.object(base,'setup',create),patch.dict(base.TERRAIN,{'up03':3,'up20':20}):
        row=base.run((c,ROOT/model if model else default()))
    return dict(**row,mode=mode,interventions=len(events),first_trigger=events[0] if events else None)

def scenarios(group):
    if group=='original':
        yield from base.cases(True)
        return
    rng=np.random.default_rng({'fit':71185,'fresh':736511,'holdout':763921}[group])
    heights={'fit':[18,20,22,26], 'fresh':[17,19,21,22,24,25,27,30],
             'holdout':[18,19,20,21,22,23,24,25,26,27,28,30]}[group]
    for j,h in enumerate(heights):
        c=dict(seed=int(rng.integers(200000,900000)),ref_cm=h,
               yaw_deg=float(rng.uniform(-4,4)) if group!='fit' else 0,
               mu=float(rng.uniform(.88,1.09)) if group!='fit' else 1.,
               gas_N=float(rng.uniform(95.,105.)) if group!='fit' else 100.,
               edge_m=float(rng.uniform(2.13,2.57)) if group!='fit' else 2.25,
               wait_ticks=110,boost=bool(j%3==2 and group!='fit'))
        for name in ('up03','up04','up06','up10','up20'):
            yield dict(c,name=name)

def summary(rows):
    return dict(n=len(rows),clean=sum(r['clean'] for r in rows),crossed=sum(r['crossed'] for r in rows),
                guard=sum(r['guard'] for r in rows),body=sum(r['body_peak_n']>0 for r in rows),
                affected=sum(r['interventions']>0 for r in rows),max_n=max(r['body_peak_n'] for r in rows))

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--group',default='fit',choices=['fit','fresh','original','holdout'])
    cli.add_argument('--modes',nargs='+',default=['off','tuck','lift','limit','liftlimit'])
    cli.add_argument('--workers',type=int,default=3)
    cli.add_argument('--model',default='')
    args=cli.parse_args()
    out=ROOT/f'results/climb71_{args.tag}.json'
    if out.exists():raise FileExistsError(out)
    jobs=[(c,m,args.model) for c in scenarios(args.group) for m in args.modes]
    with ProcessPoolExecutor(args.workers) as pool:
        rows=list(pool.map(run,jobs))
    scores={m:summary([r for r in rows if r['mode']==m]) for m in args.modes}
    with out.open('x') as f:json.dump(dict(settings=vars(args),scores=scores,rows=rows),f,allow_nan=False,indent=2)
    print(scores)
