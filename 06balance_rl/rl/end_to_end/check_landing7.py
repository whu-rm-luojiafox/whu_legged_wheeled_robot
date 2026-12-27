"""Replay V6.2 and V7 through identical physical controls with only landing changed."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import json
from unittest.mock import patch

import numpy as np
import check_transition62 as base
from drive import ROOT
from explore6 import candidate
from holdout62 import cases
from probe_grip63 import jobs
from landing7 import Landing7Mixin
from manual_v5 import ManualV5


def suite(which):
    if which == 'regression':
        yield from cases()
        return
    if which == 'probe':
        for c in cases():
            if c['height_cm'] == -20:
                for h in (25,30,35):
                    yield dict(c,scene=str(-h),height_cm=-h)
        return
    if which == 'fit':
        for kind, c in jobs():
            if kind == 'jump':
                yield c
        return
    if which == 'new':
        for seed in range(723550,723562):
            rng = np.random.default_rng(seed)
            n, x, boost = [(46,.67,False), (54,.92,False), (105,3.02,False), (126,4.12,True)][seed%4]
            episode = dict(seed=seed, route=f'run{n}', drive_ticks=n, boost=boost,
                           yaw_deg=float(rng.uniform(-9.,9.)), edge_m=x+float(rng.uniform(-.045,.045)),
                           mu=float(rng.uniform(.84,1.14)), gas_n=float(rng.uniform(95.,105.)),
                           idle_ticks=int(rng.integers(55,101)), bank_deg=0.,
                           release_tick=int(rng.integers(26,46)) if (seed+seed//4)%2 else None)
            for h in (22,27,32,35):
                yield dict(**episode, scene=str(-h), height_cm=-h)
        return
    raise ValueError(which)


def run(job):
    model, c, trial, params = job
    waits = []
    class Manual7(Landing7Mixin, ManualV5):
        def command(self):
            out = super().command()
            if self.landing7_step >= 0:
                waits.append(self.landing7_wait)
            return out
    if params is not None:
        Manual7.landing7_params = params
    with patch.object(base, 'ManualV5', Manual7 if trial else ManualV5):
        row = base.run((c, model))
    return dict(**row, activated=bool(waits), hold=max(waits, default=0))


def summarize(pairs):
    return dict(n=len(pairs), base=sum(a['ok'] for a,b in pairs), trial=sum(b['ok'] for a,b in pairs),
                lost=sum(a['ok'] and not b['ok'] for a,b in pairs), activated=sum(b['activated'] for a,b in pairs),
                body=[sum(r['body'] for r in g) for g in zip(*pairs)],
                guard=[sum(r['guard_s'] is not None for r in g) for g in zip(*pairs)])


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--fit',default='')
    cli.add_argument('--suites',nargs='+',default=['probe','fit','regression','new'])
    args=cli.parse_args()
    if not args.tag.isalnum() or (args.fit and not args.fit.isalnum()):
        cli.error('Alphanumeric tag required')
    path=ROOT/'results'/f'landing7_{args.tag}.json'
    if path.exists():
        raise FileExistsError(path)
    params=None
    if args.fit:
        params=np.asarray(json.loads((ROOT/'runs'/('landing7_'+args.fit)/'policy.json').read_bytes())['mean'])
    model=candidate(ROOT/'rl/drive62.json')
    report=dict(sha256=sha256(model.read_bytes()).hexdigest(),fit=args.fit,groups={})
    with ProcessPoolExecutor(2) as pool:
        for name in args.suites:
            if name == 'regression':
                ref = json.loads((ROOT / 'results/holdout62_v62final.json').read_bytes())
                assert ref['sha256'] == report['sha256']
                samples = list(suite(name))
                for c, row in zip(samples, ref['rows'], strict=True):
                    assert all(row[k] == v for k, v in c.items())
                trials = list(pool.map(run, [(model,c,True,params) for c in samples]))
                pairs = list(zip(ref['rows'], trials, strict=True))
            else:
                rows=list(pool.map(run,[(model,c,k,params) for c in suite(name) for k in (False, True)]))
                pairs=list(zip(rows[::2],rows[1::2]))
            summary={str(h):summarize([(a,b) for a,b in pairs if a['height_cm']==h])
                     for h in sorted(set(r['height_cm'] for r, _ in pairs))}
            summary['all']=summarize(pairs)
            report['groups'][name]=dict(summary=summary,pairs=pairs)
            print(name,summary,flush=True)
    with path.open('x',encoding='utf-8') as f:
        json.dump(report,f,indent=2,allow_nan=False)
