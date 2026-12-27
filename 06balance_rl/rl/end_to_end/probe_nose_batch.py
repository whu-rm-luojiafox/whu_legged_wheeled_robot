"""Matched comparison for the blue roadway replay, varying stance, yaw and controls.

Run once with --legacy, once with --old-controller and once without flags.
Uses the same 12 starts and logged key edges for each variant. "turn=False"
removes the left turn after wheel contact; all pre-jump key presses remain.
"""
from concurrent.futures import ProcessPoolExecutor
import argparse
import json
import numpy as np
from probe_nose import RESULTS, select_archive, replay


def cases():
    # Cover the full heading interval in each stance and steering group.
    rng=np.random.default_rng(261747)
    for low,high in [(-1.5,-.5),(-.5,.5),(.5,1.5)]:
        for length in (.2095,.22):
            state=dict(length=length,yaw=-110.51+float(rng.uniform(low,high)),
                       seed=int(rng.integers(500,9000)),mu=float(rng.uniform(.90,1.10)),
                       gas=float(rng.uniform(97.,103.)))
            for turn in (False,True):
                yield dict(state=state,turn=turn,reverse=True)


def main():
    cli=argparse.ArgumentParser()
    mode=cli.add_mutually_exclusive_group()
    mode.add_argument('--legacy',action='store_true',help='Archived controller and collision geometry')
    mode.add_argument('--old-controller',action='store_true',help='Archived controller, current geometry')
    cli.add_argument('--workers',type=int,default=3)
    args=cli.parse_args()
    name='legacy' if args.legacy else 'geometry' if args.old_controller else 'current'
    versions=args.legacy or args.old_controller,args.legacy
    with ProcessPoolExecutor(max_workers=args.workers,initializer=select_archive,initargs=versions) as pool:
        rows=list(pool.map(replay,cases()))
    counts={k:sum(row[k] for row in rows) for k in ('ok','face','body','guard')}
    counts['jump']=sum('jump' in row for row in rows)
    out=dict(variant=name,n=len(rows),counts=counts,rows=rows)
    (RESULTS/f'probe_nose_batch_{name}.json').write_text(json.dumps(out,indent=2),encoding='utf-8')
    for i,r in enumerate(rows):
        print(i,r['case']['state']['length'],r['case']['turn'],r['key']['yaw'],
              r.get('jump_i'),r['end']['event'],r['part'],r['peak_tilt'],r['end']['tilt'],r['ok'])
    print(name,counts)


if __name__=='__main__':
    main()
