"""Paired blind 20 cm approaches at fixed W-to-7 times, with and without W release."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import json
from unittest.mock import patch

from drive import ROOT
import check_transition62 as test
from explore7 import Preview7
from manual7 import ManualV7
from probe_height63 import HEIGHTS

preview = lru_cache(None)(Preview7)


def compare(item):
    c, height, new = item
    model = preview().model
    init = test.setup

    def setup(config, m):
        s = init(config, m)
        if new:
            s.model7, s.gain7 = preview().actor, preview().gain
        s.op.length = height / 100.
        return s

    with patch.object(test, 'ManualV5', ManualV7 if new else test.ManualV5), patch.object(test, 'setup', setup):
        row = test.run((c, model))
    row.update(leg_cm=height, version='v7' if new else 'v62')
    return row


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--tag', required=True)
    parser.add_argument('--workers', type=int, default=4)
    args = parser.parse_args()
    dest = ROOT/f'results/platform7_{args.tag}.json'
    if dest.exists():
        raise FileExistsError(dest)
    jobs = [(dict(c, idle_ticks=c['idle_ticks']+120), h, new)
            for c in test.cases() if c['scene']=='up20' for h in HEIGHTS for new in (False, True)]
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(compare, jobs))
    totals = {}
    for version in ('v62', 'v7'):
        subset = [r for r in rows if r['version']==version]
        totals[version] = test.summary(subset)
        print(version, totals[version])
        print([(h, sum(r['ok'] for r in subset if r['leg_cm']==h)) for h in HEIGHTS])
    with dest.open('x') as f:
        json.dump(dict(summary=totals, rows=rows), f, indent=2, allow_nan=False, default=float)
