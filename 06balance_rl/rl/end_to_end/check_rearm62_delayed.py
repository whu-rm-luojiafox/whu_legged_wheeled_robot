"""Unseen key timings and explicit R interrupts, V6.1 plant and V6.2 restart."""
from concurrent.futures import ProcessPoolExecutor
import argparse
from hashlib import sha256
import json
from unittest.mock import patch
import numpy as np
from check_rearm62 import pair, count, base
from rearm62 import rearm, FIT, SIDE
from train_rearm62 import source, FAILURES
from drive import ROOT


def replay(job):
    case, shift, wait = job
    with patch.object(base, 'OFF', wait):
        row = pair((case, shift))
    row.update(training=False, manual_off_ticks=wait)
    return row


def interrupt(case, at):
    # Run the same physical key sequence up to the last passive tick.
    s = source(case)
    source.cache_clear()
    s.driver.rearm = rearm
    for _ in range(at):
        s.tick()
    phase = s.phase
    assert phase in ('RISE','RIGHTING')
    base.tap(s,'R')
    peak = np.zeros(6)
    substep = s.p.substep
    samples = 0

    def probe():
        nonlocal samples
        substep()
        np.maximum(peak, abs(s.p.d.actuator_force[:6]),out=peak)
        samples += 1
    with patch.object(s.p,'substep',probe):
        for _ in range(25):
            _, on = s.tick()
            assert not on and not s.op.enabled and s.phase=='OFF'
    return dict(case=case, active_ticks=at, phase=phase, peak_nm=peak.tolist(),
                substeps=samples, ok=bool(samples==400 and np.max(peak)<1e-8))


if __name__=='__main__':
    cli = argparse.ArgumentParser()
    cli.add_argument('--tag',default='delayed_final',type=str)
    tag=cli.parse_args().tag
    if not tag.replace('_','').isalnum():
        cli.error('Invalid tag')
    out=ROOT/'results'/f'rearm62_{tag}.json'
    if out.exists():
        cli.error('Choose another --tag')
    jobs = [(10,0,t) for t in [43,44,45,46,47,48,52,60]]
    jobs += [(i,dt,28) for i in FAILURES for dt in [-3,-1,1,3]]
    jobs += [(i,0,t) for i in (13,17) for t in (43,46,50)]
    with ProcessPoolExecutor(3) as pool:
        rows = list(pool.map(replay,jobs))
    tests = [interrupt(i,t) for i in FAILURES for t in (1,35)]
    report = dict(sha256=sha256(FIT.read_bytes()).hexdigest(),
                  side_sha256=sha256(SIDE.read_bytes()).hexdigest(), rows=rows,
                  all=count(rows), shifted=count([r for r in rows if r['stop_shift_ticks']]),
                  delayed=count([r for r in rows if not r['stop_shift_ticks']]), interrupts=tests)
    with out.open('x',encoding='utf8') as f:
        json.dump(report,f,indent=2,allow_nan=False)
    print(report['all'],report['shifted'],report['delayed'])
    for r in rows:
        a,b=r['original'],r['candidate']
        if b['paths'][0]['changed']:
            print(r['case'],r['stop_shift_ticks'],r['manual_off_ticks'],a['ok'],b['ok'],
                  round(a['paths'][0]['peak_point_n']),round(b['paths'][0]['peak_point_n']))
    print('Interrupts:',sum(t['ok'] for t in tests))
