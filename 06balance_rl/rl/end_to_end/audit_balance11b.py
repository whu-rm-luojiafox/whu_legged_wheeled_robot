"""Freeze B on a development split. Reuse A's paired test and check new split-height starts."""
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import argparse
import json
import numpy as np
from audit_balance11 import BASE, ROOT, blind, side_run, rank


def summary(rows):
    counts={k:sum(row[k] for row in rows) for k in ('loaded_split','crossed','guard','stable','clean')}
    for a in ('body','guide'):
        counts[a+'_count']=sum(x['load'][a][0]>0 for x in rows)
        counts[a+'_peak_N']=max(x['load'][a][1] for x in rows)
    return counts


def main():
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--screen',required=True)
    cli.add_argument('--seed',type=int,default=4836219)
    a=cli.parse_args()
    out=ROOT/f'results/balance11_{a.tag}.json'
    if out.exists() or not a.tag.isalnum():raise ValueError(out)
    ref=json.loads((ROOT/'results/balance11_a.json').read_bytes())
    src=ROOT/f'results/screen10_{a.screen}.json'
    dev=json.loads(src.read_bytes())['sets']
    report=dict(seed=a.seed,development=src.name,reference=BASE,rerun_of='balance11_a.json',
                development_sides={},ranks={},sets={})
    with ProcessPoolExecutor(2) as pool:
        for name,data in dev.items():
            jobs=[(name,a.seed-100+h,h,s*.968) for h in (19,23,26) for s in (-1,1)]
            rows=list(pool.map(side_run,jobs))
            stats=summary(rows)
            report['development_sides'][name]=dict(rows=rows,stats=stats)
            flat,safe,clean,guards,peak,tilt=rank(data['score'])
            report['ranks'][name]=(flat,safe,stats['clean'],stats['stable']-stats['guard'],clean,guards,peak,tilt)
        choice=max((key for key in dev if key!=BASE),key=report['ranks'].get)
        report['trial']=choice
        print('Frozen development choice',choice,report['ranks'],flush=True)
        # Pure pairing with unchanged G60. Validate test keys and model checksum.
        g=ref['sets'][BASE]
        assert g['sha256']==sha256(blind.selection(BASE)[0].drive.read_bytes()).hexdigest()
        cases=[c for c in blind.old.scenarios(ref['seed']) if c['name'] in ('up05','up06','down20','forward','height','spin','fast')
               and (c['name']!='up05' or c['seed']<ref['seed']+16)]
        assert len(cases)==len(g['rows']) and all(all(r[k]==v for k,v in c.items()) for c,r in zip(cases,g['rows']))
        fixed=[(r['seed'],r['ref_cm'],r['start_y']) for r in g['side_rows']]
        rng=np.random.default_rng(a.seed)
        fresh=[(a.seed+i,h,side*float(rng.uniform(.935,1.065)))
               for i,h in enumerate((18,20,22,24,26,28)) for side in (-1,1)]
        for name in (BASE,choice):
            main_rows=g['rows'] if name==BASE else list(pool.map(blind.run,[(c,'guides',name) for c in cases]))
            split_rows=g['side_rows'] if name==BASE else list(pool.map(side_run,[(name,*parts) for parts in fixed]))
            extra=list(pool.map(side_run,[(name,*parts) for parts in fresh]))
            stats=blind.summary(main_rows)
            print(name,{k:[v['pass_count'],v['n'],v['guard'],v['body_count'],v['guide_only']] for k,v in stats.items()},flush=True)
            print('Original side set',summary(split_rows),'Fresh side set',summary(extra),flush=True)
            report['sets'][name]=dict(stats=stats,rows=main_rows,side_stats=summary(split_rows),side_rows=split_rows,
                                     fresh_stats=summary(extra),fresh_rows=extra,
                                     sha256=sha256(blind.selection(name)[0].drive.read_bytes()).hexdigest())
    with out.open('x') as f:json.dump(report,f,allow_nan=False,indent=2)


if __name__=='__main__':main()
