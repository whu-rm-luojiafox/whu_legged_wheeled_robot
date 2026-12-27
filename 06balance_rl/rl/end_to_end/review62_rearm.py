"""Replay the V6.2 manual R cycle with changed stop and restart timings."""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import json
from unittest.mock import patch

import mujoco as mj

import check_rearm61 as base
from check_rearm62 import episode
from drive import ROOT
from explore62 import Preview62


def run(job):
    case, shift, wait = job
    with patch.object(base, 'OFF', wait):
        row, before = episode(Preview62(), case, shift, True)
    before.pop('mjSTATE_INTEGRATION')
    return dict(case=case, stop_shift_ms=shift * 20, off_ms=wait * 20,
                pre_enable=before, result=row)


def summarize(rows):
    return dict(total=len(rows), passed=sum(r['result']['ok'] for r in rows),
                special_path=sum(r['result']['paths'][0]['changed'] for r in rows),
                fail_flags=Counter(x for r in rows for x in r['result']['fail']))


def main():
    path = ROOT / 'results/review62_rearm.json'
    if path.exists():
        raise FileExistsError(path)
    jobs = [(c, dt, wait) for c in (10, 13, 17) for dt in (-4, 0, 4, 8)
            for wait in (40, 65, 90, 120)]
    with ProcessPoolExecutor(3) as pool:
        rows = list(pool.map(run, jobs))
    subsets = dict(all=rows)
    for low, high in [(0, 45), (45, 90), (90, 135), (135, 181)]:
        subsets[f'tilt_{low}_to_{high}'] = [
            r for r in rows if low <= r['pre_enable']['tilt'] < high]
    for k in sorted(set(r['pre_enable']['kind'] for r in rows)):
        subsets[k] = [r for r in rows if r['pre_enable']['kind'] == k]
    by_group = {k: summarize(v) for k, v in subsets.items()}
    report = dict(model_sha256=sha256(Preview62().model.read_bytes()).hexdigest(),
                  mujoco=mj.__version__, summary=by_group,
                  note='Timing stress test on 3 known difficult approach families. '
                       'Repeated conditions are correlated. Pre-enable tilt is measured '
                       'in degrees before the first active target. Group upper bounds exclusive. '
                       'A manual R re-enable is required. Fail flags overlap.',
                  rows=rows)
    with path.open('x', encoding='utf-8') as f:
        json.dump(report, f, indent=2, allow_nan=False)
    print(by_group)


if __name__ == '__main__':
    main()
