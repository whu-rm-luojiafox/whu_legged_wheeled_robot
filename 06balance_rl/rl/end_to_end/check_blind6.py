"""Run the V5 paired single-jump benchmark with a simulation-only DRIVE trial.

--model selects the drive graph. The jump and landing models remain unchanged.
Omit --model for the selected H5 baseline. Default is 3 x 4 routes x 4 worlds.
"""
import argparse
from drive6_runtime import routing
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import json
import os
import re
from unittest.mock import patch

import check_blind_step as blind
import manual_v5
from drive import ROOT, selected
from drive6_runtime import trial_drive


def run_pair(job):
    model, pair, route, manual, seed = job
    original = manual_v5.ManualV5

    def create(*args, **kwargs):
        s = original(*args, **kwargs)
        s.driver = trial_drive(s, model)
        return s

    # run_one imports ManualV5 inside the worker. Only swap its constructor
    # for this pair, retaining the V5 terrain block, inputs and prefix check.
    with patch.object(manual_v5, 'ManualV5', create):
        return blind.group((pair, route, manual, seed, True))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--model', help='Absolute or 06balance_rl-relative DRIVE ONNX file')
    cli.add_argument('--tag', required=True)
    cli.add_argument('--seed', type=int, default=921184)
    cli.add_argument('--n', type=int, default=3, help='16 episodes per replicate')
    cli.add_argument('--workers', type=int, choices=(1, 2, 3), default=2)
    cli.add_argument('--strict', action='store_true')
    args = cli.parse_args()
    if not re.fullmatch('[a-zA-Z0-9_-]+', args.tag) or args.n < 1:
        cli.error('Invalid tag or repeat count')
    path = ROOT / 'results' / f'blind6_{args.tag}.json'
    if path.exists():
        cli.error(f'{path} already exists, choose another --tag')
    os.environ['CUDA_VISIBLE_DEVICES'] = '-1'
    model = (ROOT / args.model).resolve() if args.model else selected()
    digest = sha256(model.read_bytes()).hexdigest()
    manual = blind.selected_manual()
    jobs = [(model, i, route, manual, args.seed + i)
            for i, route in enumerate(blind.ROUTES * args.n)]
    with ProcessPoolExecutor(max_workers=args.workers) as executor:
        rows = [r for batch in executor.map(run_pair, jobs) for r in batch]
    report = dict(
        controller='ManualV5', routing=routing(model), model=str(model), sha256=digest,
        manual_model=str(manual), manual_sha256=sha256(manual.read_bytes()).hexdigest(),
        active_manifest=json.loads((ROOT / 'rl/manual.json').read_text(encoding='utf8')),
        options=vars(args), control_dt_s=blind.DT, wait_ticks=blind.WAIT,
        release_w_ticks=blind.RELEASE, observed_ticks=blind.END, terrain_blocked=True,
        metrics=blind.metrics(rows),
        heights={str(h): blind.metrics([r for r in rows if r['height_cm'] == h])
                 for _, h in blind.TERRAINS},
        routes={k: blind.metrics([r for r in rows if r['route'] == k])
                for k, *_ in blind.ROUTES},
        rows=rows)
    with path.open('x', encoding='utf8') as f:
        json.dump(report, f, indent=2, allow_nan=False)
    print(path.name, report['metrics'])
    for k, m in report['heights'].items():
        print(k, 'cm', m)
    if args.strict and report['metrics']['passed'] != len(rows):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
