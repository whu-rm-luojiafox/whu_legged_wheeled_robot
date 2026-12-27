"""Paired comparison of the optional early handoff, with identical launch inputs."""
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
import argparse
import json

import manual7
import check_platform7 as platform
import probe_incident63 as inc
from early7 import early_handoff
from explore7 import Preview7
from drive import ROOT


def test(item):
    advance, case, cm, active = item
    times = []
    base = manual7.ManualV7.command

    def command(s):
        k = s.index
        if active and early_handoff(s):
            times.append(k)
        return base(s)

    with patch.object(manual7, 'early_handoff', lambda s: False, create=True), \
            patch.object(manual7.ManualV7, 'command', command):
        if case is None:
            with patch.object(inc, 'Preview62', Preview7):
                row = inc.run('base', advance)
            row['scene'] = 'F'
            row['ok'] = bool(row['flights_ms_cm'] and row['contact'] is None
                             and 'balance_ms' in row['events'] and 'guard_ms' not in row['events']
                             and row['tail_deg'] < 6.)
        else:
            row = platform.compare((case, cm, True))
    row.update(early_enabled=active, early_indices=times)
    return row


if __name__ == '__main__':
    cli = argparse.ArgumentParser()
    cli.add_argument('--tag', required=True)
    cli.add_argument('--incident-only', action='store_true')
    a = cli.parse_args()
    dest = ROOT / f'results/early7_{a.tag}.json'
    if dest.exists():
        raise FileExistsError(dest)
    tasks = [(k, None, None, mode) for k in (0,1,2,3,4,5,6,7,8) for mode in (False, True)]
    tasks += [(0, dict(c, idle_ticks=c['idle_ticks']+120), cm, mode)
              for c in platform.test.cases() if not a.incident_only and c['scene'] in ('flat','up20')
              and c['route'] in ('cruise','fast')
              for cm in (*platform.HEIGHTS, 18, 19, 24) for mode in (False, True)]
    with ProcessPoolExecutor(2) as pool:
        rows = []
        for i, r in enumerate(pool.map(test, tasks)):
            if r['scene'] == 'F' or r['early_indices']:
                print(i, r['scene'], r.get('leg_cm'), r.get('events'), r.get('peak_n'),
                      r['early_indices'], r['ok'], flush=True)
            rows.append(r)
    for scene in ('F', 'flat', 'up20'):
        subset = [x for x in rows if x['scene']==scene]
        pairs = list(zip(subset[::2], subset[1::2]))
        print(scene, len(pairs), sum(x['ok'] for x,y in pairs), sum(y['ok'] for x,y in pairs),
              'regressions', sum(x['ok'] and not y['ok'] for x,y in pairs))
    with dest.open('x') as f:
        json.dump(rows, f, indent=2, allow_nan=False, default=float)
