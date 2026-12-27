"""V7 drive-off ablation against V6.2. Only the landing adapter may change."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import json
from unittest.mock import patch

import numpy as np

import check_drop62 as base
import explore6
import probe_drop63 as probe
from drive import ROOT
from landing7 import Landing7Mixin
from manual_v5 import ManualV5


def collect(mode):
    if mode=='probe':
        data=json.loads((ROOT/'results/probe_drop63_v62.json').read_bytes())
        for row in data['pairs']:
            c={k:row[k] for k in ('course','drop_cm','leg_cm','seed','boost','release_tick','idle_ticks')}
            yield c, row['v62']
    elif mode=='normal':
        data=json.loads((ROOT/'results/drop62_v62final.json').read_bytes())
        assert data['sha256']==sha256(probe.viewer().model.read_bytes()).hexdigest()
        for c,row in zip(base.cases(),data['rows'],strict=True):
            assert all(row[k]==v for k,v in c.items())
            yield c, row
    elif mode=='new':
        for cm in (25,32,35):
            for leg in (18,22,26,29,33):
                for seed in (825708,825709):
                    yield dict(course='stress'+str(cm),drop_cm=cm,leg_cm=leg,seed=seed,boost=bool(seed%2),
                               release_tick=None if seed%2 else 111,idle_ticks=164), None
    else:
        raise ValueError(mode)


def run(job):
    c, old, params = job
    log = []
    class Manual7(Landing7Mixin,ManualV5):
        def command(self):
            out = super().command()
            if getattr(self, 'descent7_active', False):
                log.append(self.drop_index-1)
            return out
    if params is not None:
        Manual7.descent7_params=params
    if 'leg_cm' in c:
        probe.viewer().steps[c['course']] = -c['drop_cm']/100
        if old is None:
            old=probe.episode(c,False)[0]
        with patch.object(explore6,'ManualV5',Manual7):
            new=probe.episode(c,False)[0]
    else:
        with patch.object(explore6,'ManualV5',Manual7):
            new=base.run((c,probe.viewer().model))
    new.update(variant='landing7',applied=log)
    return old,new


def summarize(rows):
    return dict(n=len(rows), base=sum(a['ok'] for a,b in rows), trial=sum(b['ok'] for a,b in rows),
                identical=sum(a['command_sha256']==b['command_sha256'] for a,b in rows),
                lost=sum(a['ok'] and not b['ok'] for a,b in rows), active=sum(bool(b['applied']) for a,b in rows),
                body=[sum(r['first_body_s'] is not None for r in g) for g in zip(*rows)],
                guard=[sum(r['guard_s'] is not None for r in g) for g in zip(*rows)])


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--fit',default='')
    cli.add_argument('--suites',nargs='+',default=['probe','normal','new'])
    args=cli.parse_args()
    if not args.tag.isalnum() or (args.fit and not args.fit.isalnum()):
        cli.error('Alphanumeric tag required')
    path=ROOT/'results'/f'descent7_{args.tag}.json'
    if path.exists():
        raise FileExistsError(path)
    params=None
    if args.fit:
        params=np.asarray(json.loads((ROOT/'runs'/('descent7_'+args.fit)/'policy.json').read_bytes())['mean'])
    report=dict(sha256=sha256(probe.viewer().model.read_bytes()).hexdigest(),
                fit=args.fit,groups={})
    with ProcessPoolExecutor(2) as pool:
        for name in args.suites:
            pairs=list(pool.map(run,[(c,old,params) for c,old in collect(name)]))
            summary={str(h):summarize([(a,b) for a,b in pairs if a['drop_cm']==h])
                     for h in sorted(set(r['drop_cm'] for r,b in pairs))}
            summary['all']=summarize(pairs)
            report['groups'][name]=dict(summary=summary,pairs=pairs)
            print(name,summary,flush=True)
    with path.open('x',encoding='utf-8') as f:
        json.dump(report,f,indent=2,allow_nan=False)
