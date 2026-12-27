"""Offline counterfactual. Give the test rig exact body-on-step timing, never the viewer."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from unittest.mock import patch
import numpy as np
from check_climb71 import base, ROOT, default, scenarios, ManualV7
from climb71 import coefficients
from reflex71 import correct


def run(job):
    c, mode=job
    setup=base.setup
    pulse=[]
    def instrument(row, model):
        s=setup(row,model)
        driver=s.driver
        original=driver.step
        def step(p, reference, previous=None, noise=None):
            u=original(p,reference,previous,noise)
            first=p.monitor.first
            if (first is None or first['surface']!=p.m.geom(p.step_id).name
                    or s.phase!='DRIVE' or s.guard or len(pulse)>=7):
                return u
            k=len(pulse)
            pulse.append([round(float(p.d.time),5),round(float(p.d.ten_length[:2].mean()*100),3)])
            if mode=='short':
                # Pure symmetric compression for 100 ms. Retain normal wheel commands.
                if k<5:
                    u=u.copy()
                    u[[0,3]]-=.12
                    u[[2,5]]+=.12
            elif mode=='fitted':
                u=correct(u,coefficients('B'),k)
            return u
        driver.step=step
        return s
    with patch.object(base,'ManualV5',ManualV7),patch.object(base,'setup',instrument),patch.dict(base.TERRAIN,{'up20':20}):
        r=base.run((c,default()))
    return dict(**r,mode=mode,available_ticks=pulse)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tag',required=True)
    parser.add_argument('--workers',type=int,default=4)
    a=parser.parse_args()
    out=ROOT/f'results/touch71_{a.tag}.json'
    if out.exists():raise FileExistsError(out)
    modes=['off','short','fitted']
    jobs=[(c,m) for c in scenarios('holdout') if c['name'] in ('up04','up06','up10','up20') for m in modes]
    with ProcessPoolExecutor(a.workers) as pool:
        rows=list(pool.map(run,jobs))
    for i in range(0,len(rows),3):
        assert all(r['first']==rows[i]['first'] for r in rows[i:i+3])
    with out.open('x') as f:json.dump(dict(rows=rows),f,indent=2,allow_nan=False)
    for h in ('up04','up06','up10','up20'):
        for m in modes:
            g=[r for r in rows if r['name']==h and r['mode']==m]
            print(h,m,sum(bool(r['available_ticks']) for r in g),sum(r['crossed'] for r in g),
                  sum(r['ok'] for r in g),sum(r['guard'] for r in g),sum(r['body_ms'] for r in g))
