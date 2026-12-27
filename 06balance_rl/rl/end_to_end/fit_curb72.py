"""Offline 4 to 5.3 cm curb fit. Retains the bounded V7.1 action basis."""
from concurrent.futures import ProcessPoolExecutor
import argparse
import json
import time
import numpy as np
from fit_reflex71 import loss, ROOT
from climb71 import coefficients

CASES=[(5,22,2.25,0),(5,26,2.25,0),(5,30,2.25,0),(5,19,2.3,0),
       (5,21,2.36,2),(5,24,2.17,-2),(5,27,2.4,3),(5,29,2.13,-1),
       (4,21,2.3,0),(4.5,25,2.24,2),(5.3,26,2.22,0),(4.8,23,2.4,-1)]

def fit(args):
    out=ROOT/'runs'/args.tag
    out.mkdir(exist_ok=False)
    rng=np.random.default_rng(721051)
    mu=coefficients('B').copy()
    scale=np.array([[.075,.08,3.]]*3)
    low=np.array([-.17,-.22,-8.])
    high=np.array([.17,.18,9.])
    start=time.perf_counter()
    best=np.inf
    with ProcessPoolExecutor(args.workers) as pool:
        for k in range(args.iters):
            candidates=(mu+scale*rng.standard_normal((20,3,3))).clip(low,high)
            candidates[0]=mu
            if k==0:candidates[1]=0
            costs=np.array(list(pool.map(loss,[(c,a) for c in CASES for a in candidates],
                                        chunksize=len(candidates)))).reshape(len(CASES),-1)
            obj=costs.mean(0)+.12*costs.max(0)
            elite=candidates[np.argsort(obj)[:5]]
            mu=.2*mu+.8*elite.mean(0)
            scale=.2*scale+.8*np.maximum(elite.std(0),[.009,.015,.4])
            if obj.min()<best:
                best=float(obj.min())
                champion=candidates[obj.argmin()]
            elapsed=round(time.perf_counter()-start,2)
            with (out/f'iter_{k}.json').open('x') as f:
                json.dump(dict(cases=CASES,mean=mu.tolist(),best=champion.tolist(),cost=best,
                         scores=costs.tolist(),seconds=elapsed),f,indent=2,allow_nan=False)
            print(k,elapsed,round(best,2),np.round(champion,3).ravel(),flush=True)

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',default='curb72_a')
    cli.add_argument('--iters',type=int,default=18)
    cli.add_argument('--workers',type=int,default=5)
    fit(cli.parse_args())
