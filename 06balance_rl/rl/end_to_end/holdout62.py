"""Independent random commands and approaches, specified before selecting a final model."""
import argparse,json
from hashlib import sha256
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from drive import ROOT
from check_transition62 import run, summary
from check_chain61 import run as chain

def cases():
    for i in range(12):
        seed=125577+i
        rng=np.random.default_rng(seed)
        ticks,edge,boost=[(42,.67,False),(55,1.08,False),(108,3.31,False),(134,4.60,True)][i%4]
        args=dict(seed=seed,route=f'run{ticks}',drive_ticks=ticks,boost=boost,
                  yaw_deg=float(rng.uniform(-9.,9.)),edge_m=edge+float(rng.uniform(-.06,.06)),
                  mu=float(rng.uniform(.84,1.14)),gas_n=float(rng.uniform(95.,105.)),
                  idle_ticks=int(rng.integers(55,101)))
        for j,h in enumerate([0,12,20,-10,-15,-20]):
            yield dict(**args,scene=str(h),height_cm=h,
                       bank_deg=float(rng.uniform(-1.7,1.7)) if h>0 else 0.,
                       release_tick=int(rng.integers(30,48)) if (i//4+j+i)%2 else None)

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--model',required=True)
    cli.add_argument('--workers',default=4,type=int)
    opt=cli.parse_args()
    path=ROOT/'results'/f'holdout62_{opt.tag}.json'
    if path.exists():raise FileExistsError(path)
    model=ROOT/opt.model
    digest=sha256(model.read_bytes()).hexdigest()
    with ProcessPoolExecutor(opt.workers) as pool:
        rows=list(pool.map(run,[(c,model) for c in cases()]))
        timing=list(pool.map(chain,[(model,n,seed) for n in (58,60,61,62,63,64,66)
                                   for seed in range(69301,69305)]))
    groups={'all':summary(rows)}
    for h in (0,12,20,-10,-15,-20):
        groups[str(h)]=summary([r for r in rows if r['height_cm']==h])
    assert sha256(model.read_bytes()).hexdigest()==digest
    stats=dict(passed=sum(r['ok'] for r in timing),body=sum(r['body'] for r in timing),
               premature=sum('premature' in r['fail'] for r in timing),total=len(timing))
    print(groups['all'],stats)
    result=dict(model=str(model),sha256=digest,summary=groups,rows=rows,chain=stats,timing=timing)
    with path.open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
