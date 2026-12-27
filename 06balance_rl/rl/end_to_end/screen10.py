"""Development grid, native physics only. Does not choose a model from held-out scores."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import json
import numpy as np
from geometry10 import geometry
from drive import ROOT
import screen8,screen9
from pack_drive71 import pack

@lru_cache(None)
def weights(ref):
    return None if ref=='none' else np.array(json.loads((ROOT/ref).read_bytes())['coef'])

def run(job):
    variant,case,model,feedback=job
    with geometry(variant):
        return screen9.one((case,model,weights(feedback)))

def score(rows):
    return dict(rates=screen8.score(rows),peak=max(r['body_peak_n'] for r in rows),
                hard=sum(any(not p.startswith('roller_') for p in r['parts']) for r in rows),
                guards=sum(r['guard'] for r in rows))

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--tag',required=True)
    p.add_argument('--models',nargs='+',required=True)
    p.add_argument('--geometry',default='guides')
    p.add_argument('--feedback',default='runs/curb9_b/iter_23.json')
    p.add_argument('--workers',type=int,default=3)
    a=p.parse_args()
    out=ROOT/f'results/screen10_{a.tag}.json'
    if out.exists():raise FileExistsError(out)
    results={}
    with ProcessPoolExecutor(a.workers) as pool:
        for item in a.models:
            name,step=item.split('/')
            model=ROOT/f'runs/{name}/combo_{step}.onnx'
            if not model.is_file():pack(int(step),name)
            rows=list(pool.map(run,[(a.geometry,c,model,a.feedback) for c in screen8.grid()]))
            results[item]=dict(score=score(rows),rows=rows)
            print(item,results[item]['score'],flush=True)
    with out.open('x') as f:json.dump(dict(geom=a.geometry,feedback=a.feedback,sets=results),f,indent=2)
