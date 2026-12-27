"""V7 rebound regression. Fixed keyboard timings. Truth is used for scoring only."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import json
from unittest.mock import patch

import check_chain5_timing as suite
from drive import ROOT
from drive6_runtime import trial_drive
from explore62 import Preview62
from manual_v5 import ManualV5
from support7 import Support7Mixin


class Candidate(Support7Mixin, ManualV5):
    pass


def evaluate(args):
    n, seed, variant, model = args
    if variant == 'integrated':
        from manual7 import ManualV7
        ctrl = ManualV7
    else:
        ctrl = Candidate if variant == 'candidate' else ManualV5
    records = []

    def create(*args, **kwargs):
        s = ctrl(*args, **kwargs)
        s.driver = trial_drive(s, model)
        check = s.can_chain

        def traced():
            accepted = check()
            if s.phase == 'JUMP' and s.button.count == 1 and 18 <= s.index <= 22:
                records.append(dict(index=s.index, accepted=bool(accepted),
                                    support=bool(s.support.landed),
                                    burst=bool(getattr(s.support, 'from_burst', False)),
                                    load_ms=1000 * s.footing.loaded * s.p.m.opt.timestep))
            return accepted
        s.can_chain = traced
        return s

    with patch.object(suite, 'ManualV5', create):
        row = suite.check((n, seed))
    row.update(checks=records, variant=variant)
    return row


def stats(rows):
    return dict(total=len(rows), passed=sum(r['ok'] for r in rows),
                started_two=sum(len(r['starts']) == 2 for r in rows),
                body=sum(r['body'] for r in rows),
                face=sum(r['face'] for r in rows),
                premature=sum('premature' in r['fail'] for r in rows),
                burst=sum(any(c['accepted'] and c['burst'] for c in r['checks']) for r in rows),
                timing=Counter(str(r['starts'][1]) for r in rows if len(r['starts'])>1))


def main():
    cli = argparse.ArgumentParser()
    cli.add_argument('--group', choices=['review', 'legacy', 'fresh', 'target'], default='review')
    cli.add_argument('--tag', required=True)
    cli.add_argument('--baseline', action='store_true')
    cli.add_argument('--integrated', action='store_true',
                     help='Exercise full ManualV7 instead of the observer in isolation.')
    cli.add_argument('--model', help='Optional 06-relative V7 drive graph with landing62 routing.')
    cli.add_argument('--workers', type=int, default=3, choices=range(1, 4))
    args = cli.parse_args()
    if not args.tag.replace('_', '').isalnum():
        cli.error('Bad tag')
    path = ROOT/'results'/f'chain7_{args.group}_{args.tag}.json'
    if path.exists():
        cli.error('Use a new tag')
    reference = Preview62().model
    model = (ROOT/args.model).resolve() if args.model else reference
    if not model.is_relative_to(ROOT) or model.suffix != '.onnx' or not model.is_file():
        cli.error('Expected a local drive ONNX')
    active = 'integrated' if args.integrated else 'candidate'
    schedule = {
        'review': (range(57, 68), range(81251, 81257)),
        'legacy': ((58,60,61,62,63,64,66), range(69301,69305)),
        'fresh': (range(57, 68), range(175113,175121)),
        'target': (range(59, 65), [81253])
    }
    ticks, seeds = schedule[args.group]
    variants = ['baseline', active] if args.baseline else [active]
    cases = [(n, seed, mode, reference if mode=='baseline' else model)
             for n in ticks for seed in seeds for mode in variants]
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(evaluate, cases))
    summaries = {v:stats([r for r in rows if r['variant']==v]) for v in variants}
    print(summaries)
    by_timing = {}
    for n in ticks:
        t = round(.02 * n, 2)
        group = [r for r in rows if r['w_to_7_s'] == t and r['variant']==active]
        by_timing[t] = stats(group)
        print(t, by_timing[t])
    with path.open('x', encoding='utf-8') as f:
        json.dump(dict(summary=summaries, by_timing=by_timing, rows=rows,
                       model_sha256=sha256(model.read_bytes()).hexdigest(),
                       baseline_sha256=sha256(reference.read_bytes()).hexdigest(),
                       logic_sha256=sha256((ROOT/'rl/end_to_end/support7.py').read_bytes()).hexdigest()),
                  f, indent=2, allow_nan=False)


if __name__ == '__main__':
    main()
