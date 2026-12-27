"""Replay original F keys from the last settled frame, then paired variations."""
import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from replay71 import *
from climb71 import attach
from check_climb71 import default

def replay(job):
    c,mode,model=job
    s=original()
    attach(s,ROOT/model if model else default(),mode)
    r=run(s,details=True,**c)
    history=r.pop('trace')
    r['y_max']=round(r['y_max'],3)
    r['ascended']=bool(min(h[2] for h in history[-15:])>-.30)
    r['stationary']=abs(r['tail_v'])<.25
    r['passage']=r['ascended'] and r['stable']
    return dict(**c,mode=mode,triggers=s.driver.triggers,limits=s.driver.limits,**r)

def scenarios(n,seed=717694):
    yield dict(dx=0.,dy=0.,mu=1.,gas=100.)
    rng=np.random.default_rng(seed)
    for _ in range(n):
        yield dict(dx=float(rng.uniform(-.08,.08)),dy=float(rng.uniform(-.035,.035)),
         mu=float(rng.uniform(.90,1.09)),gas=float(rng.uniform(96,104)))

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--n',type=int,default=0)
    cli.add_argument('--extra',type=int,default=0)
    cli.add_argument('--seed',type=int,default=717694)
    cli.add_argument('--model',default='')
    cli.add_argument('--modes',nargs='+',default=['off','tuck','lift','limit','liftlimit'])
    cli.add_argument('--workers',type=int,default=2)
    args=cli.parse_args()
    out=ROOT/f'results/block71_{args.tag}.json'
    if out.exists():raise FileExistsError(out)
    jobs=[(dict(c,extra=args.extra),m,args.model) for c in scenarios(args.n,args.seed) for m in args.modes]
    with ProcessPoolExecutor(args.workers) as pool:rows=list(pool.map(replay,jobs))
    with out.open('x') as f:json.dump(dict(settings=vars(args),rows=rows),f,indent=2,allow_nan=False)
    for m in args.modes:
        g=[r for r in rows if r['mode']==m]
        print(m,[(k,sum(bool(r[k]) for r in g)) for k in ('passage','stable','guard','ms','stationary')],
              [g[0][k] for k in ('err','peak_tilt','ms','peak','tail_tilt','tail_v','end')])
