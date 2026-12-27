"""Offline only. Compare V7, V7.1 and a replacement pulse under the identical V7.1 detector."""
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from unittest.mock import patch
import argparse
import json
import numpy as np
import climb71
import check_climb71
from check_climb71 import ROOT, base, run, summary


@lru_cache(None)
def candidate():
    a=json.loads((ROOT/'runs/curb72_a/iter_17.json').read_bytes())
    p=np.array(a['best'])
    if p.shape!=(3,3) or not np.isfinite(p).all() or (np.abs(p)>[.17,.22,9.]).any():
        raise ValueError('Invalid candidate')
    return p


def test(job):
    c,variant=job
    fn=climb71.correct
    attach=climb71.attach
    pulses=[]
    def instrument(s,path,mode):
        attach(s,path,mode)
        if variant not in ('wide','wide_fit'):return s
        d=s.driver
        original=d.step
        # Ablation restricted to the straight, forward, no-jump evaluation.
        # Use the detector which was used to collect fitting states.
        def step(p,reference,previous=None,noise=None):
            if (s.phase=='DRIVE' and s.op.enabled and d.active and not s.guard
                and not s.button.down and not s.motion and not s.cooldown
                and s.drop_index<0 and not s.drop_delay and not s.op.spin
                and reference[0]>0 and abs(reference[1])<.05 and d.speed>.8
                and abs(d.turn)<.25 and not d.brake and not d.lockout
                and abs(p.d.sensor('chassis_gyro').data[2])<1.3 and climb71.impact(p,d.speed)):
                d.pulse=0
                d.lockout=24
            return original(p,reference,previous,noise)
        d.step=step
        return s
    def action(u,params,k):
        pulses.append(k)
        return fn(u,candidate() if variant in ('fit','wide_fit') else params,k)
    with patch.dict(base.TERRAIN,{'up05':5}),patch.object(climb71,'correct',action),patch.object(check_climb71,'attach',instrument):
        r=run((c,'off' if variant=='v7' else 'release',''))
    r['mode']=variant
    r['pulse_ticks']=len(pulses)
    return r


def cases():
    rng=np.random.default_rng(723594)
    for j in range(24):
        c=dict(seed=int(rng.integers(5000,800000)),ref_cm=[18,20,22,24,26,28,30,32][j%8],
               yaw_deg=float(rng.uniform(-4,4)),mu=float(rng.uniform(.88,1.09)),
               gas_N=float(rng.uniform(95,105)),edge_m=float(rng.uniform(2.13,2.57)),
               wait_ticks=int(rng.integers(90,121)),boost=(j%3==2))
        for cm in [4,5,6]:
            yield dict(c,name=f'up{cm:02d}')


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--workers',type=int,default=5)
    cli.add_argument('--wide',action='store_true')
    args=cli.parse_args()
    path=ROOT/f'results/curb72_{args.tag}.json'
    if path.exists():raise FileExistsError(path)
    modes=['wide','wide_fit'] if args.wide else ['v7','v71','fit']
    candidate()
    with ProcessPoolExecutor(args.workers) as pool:
        rows=list(pool.map(test,[(c,m) for c in cases() for m in modes]))
    scores={}
    for h in ('up04','up05','up06'):
        for m in modes:
            g=[r for r in rows if r['name']==h and r['mode']==m]
            scores[h+'_'+m]=s=dict(**summary(g),pulse=sum(r['pulse_ticks']>0 for r in g),
                                   ok=sum(r['ok'] for r in g))
            print(h,m,s,flush=True)
    with path.open('x') as f:
        json.dump(dict(scores=scores,rows=rows),f,indent=2,allow_nan=False)
