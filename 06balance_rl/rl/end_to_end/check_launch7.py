"""End-to-end no-teleport manual jump assessment with substep contact scoring."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from hashlib import sha256
import json
from unittest.mock import patch
import numpy as np
import probe_height63 as baseline
from drive import ROOT
from explore7 import Preview7


@lru_cache(None)
def setup(actor,gain):
    return Preview7(experiment=(ROOT/actor,gain)) if actor else Preview7()


def run(job):
    h,r,seed,actor,gain=job
    preview=setup(actor,gain)
    with patch.object(baseline,'preview',lambda:preview):
        return baseline.run((h,r,seed))


def summary(g):
    def median(name):
        vals=[r[name] for r in g if r[name] is not None]
        return float(np.median(vals)) if vals else None
    return dict(n=len(g),clean=sum(r['clean_recovery'] for r in g),
                body=sum(r['body_ms'] is not None for r in g),
                guard=sum(r['guard_ms'] is not None for r in g),
                launched=sum(bool(r['jumps']) for r in g),
                flight=sum(r['lift_ms'] is not None for r in g),
                action_ms=median('action_ms'),lift_ms=median('lift_ms'))


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--seeds',nargs='+',type=int,default=[31])
    cli.add_argument('--routes',nargs='+',default=['rest','ramp','cruise','shift'])
    cli.add_argument('--heights',type=int,nargs='+',default=baseline.HEIGHTS)
    cli.add_argument('--actor',default='')
    cli.add_argument('--gain',type=float,default=1.)
    cli.add_argument('--workers',type=int,default=4)
    a=cli.parse_args()
    dest=ROOT/f'results/launch7_{a.tag}.json'
    if dest.exists():raise FileExistsError(dest)
    jobs=[(h,r,i,a.actor,a.gain) for i in a.seeds for r in a.routes for h in a.heights]
    with ProcessPoolExecutor(a.workers) as pool:
        rows=list(pool.map(run,jobs))
    groups={'all':summary(rows)}
    for r in a.routes:
        g=[x for x in rows if x['route']==r]
        groups[r]=summary(g)
        print(r,groups[r],flush=True)
        for x in g:
            if x['seed']==a.seeds[0] or not x['clean_recovery']:
                print(x['requested_cm'],x['seed'],x['action_ms'],x['lift_ms'],x['clean_recovery'],x['body_ms'],x['first_part'])
    for h in a.heights:
        groups[str(h)]=summary([r for r in rows if r['requested_cm']==h])
    actor=setup(a.actor,a.gain).actor
    with dest.open('x') as f:
        json.dump(dict(sha256=sha256(actor.read_bytes()).hexdigest(),settings=vars(a),
                       summary=groups,rows=rows),f,indent=2,allow_nan=False)
    print(groups['all'])
