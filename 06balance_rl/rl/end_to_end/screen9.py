"""V9 development screen on the existing V8 grid. Never a holdout result."""
import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
import numpy as np
import screen8
from drive import ROOT
import curb9

def one(job):
    c,path,correction=job
    setup=screen8.base.setup
    def create(row,model):
        s=setup(row,model)
        if correction is not None:curb9.attach(s,correction)
        return s
    with patch.object(screen8.base,'setup',create):
        return screen8.one((c,'off',path))

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--feedback',default='runs/curb9_a/iter_17.json')
    cli.add_argument('--steps',type=int,nargs='+',default=[60,100])
    args=cli.parse_args()
    coef=np.asarray(json.loads((ROOT/args.feedback).read_bytes())['coef'])
    out=ROOT/f'results/screen9_{args.tag}.json'
    if out.exists():raise FileExistsError(out)
    results={}
    with ProcessPoolExecutor(3) as pool:
        for k in args.steps:
            path=ROOT/f'runs/terrain9_a/combo_{k}.onnx'
            rows=list(pool.map(one,[(c,path,coef) for c in screen8.grid()]))
            results[k]=dict(score=screen8.score(rows),rows=rows)
            print(k,results[k]['score'],flush=True)
    with out.open('x') as f:json.dump(dict(feedback=args.feedback,runs=results),f,indent=2,allow_nan=False)
