"""Fixed independent post-selection panel. Same poses and keys for both models."""
from concurrent.futures import ProcessPoolExecutor
import json
from hashlib import sha256
import numpy as np
from drive import ROOT
from explore6 import candidate
from check_rough61 import SCENES, run, summary
from check_drive6 import run as drop_run

def evaluate(job):
    c,model=job
    if c['name'] in SCENES:
        return run(job)
    r=drop_run(job)
    r['drop']=r['drop_triggers']>0
    r['clean_no_drop']=r['clean'] and not r['drop']
    return r

def cases():
    for name in (*SCENES,'down10','down20'):
        for j in range(10):
            seed=861500+j
            rng=np.random.default_rng(seed)
            yield dict(seed=seed,name=name,ref_cm=22,
                       yaw_deg=float(rng.uniform(-5.,5.)),boost=j%3==1,
                       mu=float(rng.uniform(.78,1.11)),gas_N=float(rng.uniform(93,107)),
                       edge_m=float(rng.uniform(1.94,2.55)),wait_ticks=int(rng.integers(55,110)))

if __name__=='__main__':
    report={}
    with ProcessPoolExecutor(4) as pool:
        for name in ['6','61']:
            path=candidate(ROOT/f'rl/drive{name}.json')
            rows=list(pool.map(evaluate,[(c,path) for c in cases()]))
            groups={k:summary([r for r in rows if r['name']==k]) for k in (*SCENES,'down10','down20')}
            groups['up']=summary([r for r in rows if r['name'] in SCENES])
            groups['down']=summary([r for r in rows if r['name'] not in SCENES])
            report[name]=dict(sha256=sha256(path.read_bytes()).hexdigest(),groups=groups,rows=rows)
            print(name,{k:[v['clean'],v['body'],v['guard']] for k,v in groups.items()},flush=True)
    with (ROOT/'results/holdout61.json').open('x') as f:
        json.dump(report,f,indent=2,allow_nan=False)
