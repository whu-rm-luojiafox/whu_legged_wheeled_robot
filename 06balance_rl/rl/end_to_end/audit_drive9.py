"""Paired holdout from fresh start states. Full V9 assembly vs stock B20."""
import argparse, json
from functools import lru_cache
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
from collections import Counter
import check_blind8 as b
from runtime9 import Model,install,CONFIG,ROOT
from explore7 import checked
from explore_terrain8 import PATH
import numpy as np

SEED=93731425
@lru_cache(None)
def weights():
    return Model.checked(),checked()

def run(job):
    c,variant=job
    if variant=='B20':
        row=b.run((c,'off',PATH))
        return row
    original=b.base.setup
    config,(actor,gain)=weights()
    meta={}
    def create(r,m):
        s=original(r,m)
        s.model7,s.gain7=actor,gain
        install(s,config,diagnose=False)
        meta['s']=s
        return s
    with patch.object(b.base,'setup',create):
        row=b.run((c,'off',config.drive))
    s=meta['s']
    assert not s.perch.armed and not s.perch.k and not s.button.count
    row.update(recovery=s.recovery9.attempts,curb=s.curb9.count if config.curb else 0,
               phase=s.phase,locked=bool(s.guard))
    return row

def scenarios(seed):
    with patch.object(b,'SEED',seed):
        for c in b.cases():
            yield c
            if c['name']=='up06' and c['seed']<seed+8:yield dict(c,name='up10')

def summarize(rows):
    out={}
    for name in (*b.ORDER,'up10'):
        tests=[x for x in rows if ('flat' if x['name'] in b.base.FLAT else x['name'])==name]
        if not tests:continue
        out[name]=dict(n=len(tests),pass_count=sum(x.get('post_clean',x['clean']) for x in tests),
            crossed=sum(x['crossed'] for x in tests),guard=sum(x['guard'] or
                 any(z['guard'] for z in x.get('follow',[])) for x in tests),
            hit=sum(x['whole_body_ms']>0 for x in tests),
            peak_N=max(x['whole_peak_n'] for x in tests),
            avg_ms=round(float(np.mean([x['whole_body_ms'] for x in tests])),2),
            triggers=sum(x.get('curb',0) for x in tests),
            failures=dict(Counter(why for x in tests for why in x['fail'])))
    return out

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--seed',type=int,default=SEED)
    cli.add_argument('--workers',type=int,default=4)
    args=cli.parse_args()
    out=ROOT/f'results/drive9_{args.tag}.json'
    if out.exists():raise FileExistsError(out)
    config=CONFIG.read_bytes()
    cases=list(scenarios(args.seed))
    names=['B20','V9']
    jobs=[(c,variant) for c in cases for variant in names]
    with ProcessPoolExecutor(args.workers) as pool:
        result=[]
        for row in pool.map(run,jobs):
            result.append(row)
            if len(result)%40==0:print(len(result),len(jobs),flush=True)
    assert config==CONFIG.read_bytes()
    Model.checked()
    groups={name:result[i::2] for i,name in enumerate(names)}
    stats={name:summarize(rows) for name,rows in groups.items()}
    report=dict(seed=args.seed,config=json.loads(config),scores=stats,groups=groups,
        note='5 cm includes stop / reverse / stop. Other upward or drop tests cover approach and driving on. All exclude any non-wheel support. No F or 7.')
    with out.open('x') as f:json.dump(report,f,indent=2,allow_nan=False)
    for name,items in stats.items():
        print(name,{k:(v['pass_count'],v['n'],v['hit'],v['guard']) for k,v in items.items()})
