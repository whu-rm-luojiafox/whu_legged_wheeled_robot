"""Full ManualV7 MRO with the V6.2 drive and identical continuous key controls."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import json
from pathlib import Path
from unittest.mock import patch

import check_landing7 as jump
import check_descent7 as coast
import explore6
from drive import ROOT
from manual7 import ManualV7


def active(c):
    with patch.object(jump.base,'ManualV5',ManualV7):
        return jump.base.run((c, explore6.candidate(ROOT/'rl/drive62.json')))


def passive(c):
    with patch.object(explore6,'ManualV5',ManualV7):
        if 'leg_cm' in c:
            coast.probe.viewer().steps[c['course']] = -c['drop_cm']/100
            row = coast.probe.episode(c,False)[0]
            row.update(variant='ManualV7')
            return row
        return coast.base.run((c,coast.probe.viewer().model))


def fingerprints():
    return {k:sha256(Path(k).read_bytes()).hexdigest() for k in (
        'manual7.py', 'support7.py', 'landing7.py', 'descent7.py')}


def summarize(old, trial, isolated, direct):
    exact = [a['command_sha256'] == b['command_sha256'] if direct
             else all(b[k] == v for k,v in a.items())
             for a,b in zip(trial,isolated,strict=True)]
    return dict(n=len(old), passed=[sum(r['ok'] for r in g) for g in (old, trial)],
                body=[sum(r['first_body_s'] is not None if direct else r['body'] for r in g)
                      for g in (old, trial)],
                lost=sum(a['ok'] and not b['ok'] for a,b in zip(old,trial,strict=True)),
                matched_isolated=sum(exact))


def test(pool, kind, name):
    direct=kind=='passive'
    ref='descent7_a' if direct else 'landing7_a' if name=='probe' else 'landing7_final'
    archive=json.loads((ROOT/'results'/f'{ref}.json').read_bytes())
    assert archive['sha256']==sha256(explore6.candidate(ROOT/'rl/drive62.json').read_bytes()).hexdigest()
    pairs=archive['groups'][name]['pairs']
    samples=[c for c,_ in coast.collect(name)] if direct else list(jump.suite(name))
    old,iso=zip(*pairs)
    for c,r in zip(samples,old,strict=True):
        assert all(r[k]==v for k,v in c.items())
    rows=list(pool.map(passive if direct else active,samples))
    stats=summarize(old,rows,iso,direct)
    print(kind,name,stats,flush=True)
    return dict(stats=stats,reference=ref,rows=rows)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--tag',required=True)
    args=parser.parse_args()
    if not args.tag.isalnum():
        parser.error('Use alphanumeric tag')
    path=ROOT/'results'/f'integrated_landing7_{args.tag}.json'
    if path.exists():
        raise FileExistsError(path)
    data=dict(sha256=sha256(explore6.candidate(ROOT/'rl/drive62.json').read_bytes()).hexdigest(),
              code=fingerprints(),groups={})
    with ProcessPoolExecutor(2) as pool:
        for kind,name in [('active','regression'), ('active','new'), ('passive','new'),
                          ('active','probe'), ('passive','probe'), ('passive','normal')]:
            data['groups'][kind+'_'+name]=test(pool,kind,name)
    data['end_code']=fingerprints()
    with path.open('x',encoding='utf-8') as f:
        json.dump(data,f,indent=2,allow_nan=False)
