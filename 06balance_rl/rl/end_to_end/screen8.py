"""Development cases only. Never select a snapshot on the blind test."""
import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from unittest.mock import patch
import numpy as np
from check_climb71 import run,default,base,ROOT
from check_curb72 import cases

def one(job):
    with patch.dict(base.TERRAIN,{'up05':5}):
        return run(job)

def grid():
    for j,c in enumerate(cases()):
        if j//3<10 and c['name']!='up06' or j//3<4:yield c
    for height in (18,22,26,30):
        yield dict(name='up05',seed=31,ref_cm=height,mu=1.,gas_N=100.,edge_m=2.25,
                   yaw_deg=0.,wait_ticks=110,boost=False)
    yield from (r for r in base.cases(True) if r['name'] in ('forward','height','spin','fast') and r['seed']==168100)

def score(rows):
    out={}
    for group in ('up04','up05','up06','flat'):
        g=[r for r in rows if r['name']==group or (group=='flat' and r['name'] in base.FLAT)]
        out[group]=[len(g),*[sum(r[k] for r in g) for k in ('clean','crossed','guard','body')],
                    round(np.mean([r['peak_tilt'] for r in g]),2)]
    return out

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--steps',nargs='*',type=int)
    cli.add_argument('--mode',choices=['off','release'],default='off')
    cli.add_argument('--workers',type=int,default=3)
    args=cli.parse_args()
    with ProcessPoolExecutor(args.workers) as pool:
        for k in (args.steps or [0]):
            output=ROOT/f'results/screen8_{args.tag}_{k}_{args.mode}.json'
            if output.exists():raise FileExistsError(output)
            model=ROOT/f'runs/{args.tag}/combo_{k}.onnx' if k else default()
            if not model.exists():
                from pack_drive71 import pack
                pack(k,args.tag)
            jobs=[(c,args.mode,model) for c in grid()]
            rows=list(pool.map(one,jobs))
            s=score(rows)
            print(k,args.mode,s,flush=True)
            with output.open('x') as f:json.dump(dict(model=str(model.relative_to(ROOT)),score=s,rows=rows),f,indent=2,allow_nan=False)
