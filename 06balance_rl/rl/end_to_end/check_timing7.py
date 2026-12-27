"""Fresh single-tap roll-in timings. Only the operator schedule changes."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from unittest.mock import patch
import numpy as np
from check_launch7 import baseline, setup, summary, ROOT
from functools import lru_cache
from explore62 import Preview62

reference=lru_cache(None)(Preview62)


def run(job):
    h,t,route,seed,legacy=job
    with patch.object(baseline, 'preview', reference if legacy else lambda:setup('',1.)), patch.dict(baseline.TIMINGS,{route:t}):
        return dict(**baseline.run((h,route,seed)),ticks_to_press=t)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--tag',required=True)
    parser.add_argument('--seed',type=int,default=197307)
    parser.add_argument('--v62',action='store_true')
    args=parser.parse_args()
    dest=ROOT/f'results/timing7_{args.tag}.json'
    if dest.exists():raise FileExistsError(dest)
    rng=np.random.default_rng(args.seed)
    jobs=[(h,int(rng.integers(lo,hi)),route,int(rng.integers(100000,999999)),args.v62)
          for route,lo,hi in [('ramp',29,65),('cruise',86,159),('shift',90,166)]
          for h in range(17,35) for _ in range(2)]
    with ProcessPoolExecutor(4) as pool:
        rows=list(pool.map(run,jobs))
    report={r:summary([x for x in rows if r=='all' or x['route']==r]) for r in ('all','ramp','cruise','shift')}
    with dest.open('x') as f:
        json.dump(dict(seed=args.seed,v62=args.v62,summary=report,rows=rows),f,indent=2,allow_nan=False)
    print(report)
    print([(r['requested_cm'],r['route'],r['ticks_to_press'],r['first_part']) for r in rows if not r['clean_recovery']])
