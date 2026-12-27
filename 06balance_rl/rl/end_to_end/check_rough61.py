"""Native MuJoCo paired regression for default-height W-only steps.
python -B check_rough61.py --model runs/rough6_e/drive_120.onnx --tag v6
"""
import argparse
from drive6_runtime import routing
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import json
from pathlib import Path
import re
from time import perf_counter

import mujoco
import numpy as np

import check_drive6 as base
import check_micro6 as micro
from drive import ROOT, selected

# Use the same physical scenes and success criteria as the two existing suites.
SCENES = ('up025', 'up030', 'up035', 'up04', 'four025', 'stairs03')
SEEDS = range(761701, 761707)


def approaches():
    """Pair every scene and candidate by seed. All start normal to the edge."""
    for i, seed in enumerate(SEEDS):
        rng = np.random.default_rng(seed)
        yield dict(seed=seed, ref_cm=22, yaw_deg=0, boost=False,
                   mu=1. if i < 2 else float(rng.uniform(.78, 1.11)),
                   gas_N=100. if i < 2 else float(rng.uniform(93., 107.)),
                   edge_m=float(rng.uniform(2.1, 2.42)), wait_ticks=int(rng.integers(81, 119)))


def run(job):
    # Both suites route through base.setup -> trial_drive. No policy or guard overrides.
    name = job[0]['name']
    if name in micro.STEPS_MM:
        row = micro.run(job)
    else:
        row = base.run(job)
        row.update(height_mm=base.TERRAIN[name] * 10, risers=5 if name == 'stairs03' else 1)
    row['drop'] = row['drop_triggers'] > 0
    row['clean_no_drop'] = row['clean'] and not row['drop']
    return row


def summary(rows):
    stats = base.summary(rows)
    for key in ('drop', 'drop_triggers', 'clean_no_drop'):
        stats[key] = sum(row[key] for row in rows)
    stats['median'] = {key: round(float(np.median([r[key] for r in rows])), 4)
                       for key in ('peak_tilt', 'body_ms', 'body_peak_n', 'body_impulse_ns', 'support', 'v_mae')}
    return stats


def main():
    start = perf_counter()
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--model', type=Path, required=True)
    cli.add_argument('--tag', required=True)
    cli.add_argument('--workers', type=int, default=3)
    args = cli.parse_args()
    if not re.fullmatch('[A-Za-z0-9_-]+', args.tag):
        cli.error('Invalid tag')
    output = ROOT / 'results' / f'rough61_{args.tag}.json'
    if output.exists():
        raise FileExistsError(output)
    path = next((p.resolve() for p in (args.model, ROOT / args.model, ROOT / 'runs' / args.model)
                 if p.is_file()), None)
    if not path:
        cli.error('Cannot locate ONNX file')
    digest = sha256(path.read_bytes()).hexdigest()
    jobs = [(dict(c, name=name), str(path)) for name in SCENES for c in approaches()]
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(run, jobs))
    if sha256(path.read_bytes()).hexdigest() != digest:
        raise RuntimeError('Model changed while testing')
    groups = {name: summary([r for r in rows if r['name'] == name]) for name in SCENES}
    groups['single'] = summary([r for r in rows if r['risers'] == 1])
    groups['stairs'] = summary([r for r in rows if r['risers'] > 1])
    groups['all'] = summary(rows)
    data = dict(evaluator='rough61-v1', routing=routing(path), model=str(path), sha256=digest,
                base_sha256=sha256(selected().read_bytes()).hexdigest(), mujoco=mujoco.__version__,
                criteria='Paired straight W only at 22 cm, no SHIFT or 7. Six seeds per scene, first two nominal friction and gas. '
                         'Single 3.06 s, stairs 3.60 s with 35 cm pitch. ok requires no guard, peak tilt <=45 deg, '
                         'final DRIVE with no active drop, no jump, and last 300 ms both wheels >20 cm past final edge, '
                         'dual support >=80%, tilt <=6 deg, speed MAE <=0.35 m/s and yaw MAE <=0.5 rad/s. '
                         'body, guard and drop count overlapping cases with loaded nonwheel contact, guard activation '
                         'and drop recovery activation respectively. clean = ok without body. clean_no_drop excludes all drop activations too.',
                summary=groups, rows=rows)
    with output.open('x', encoding='utf8') as f:
        json.dump(data, f, indent=2, allow_nan=False)
    for name, group in groups.items():
        print(name, ' '.join(f'{key}={group[key]}' for key in
                            ('n', 'ok', 'clean', 'body', 'guard', 'drop', 'clean_no_drop', 'stuck')))
    print(output, f'{perf_counter()-start:.2f}s')


if __name__ == '__main__':
    main()
