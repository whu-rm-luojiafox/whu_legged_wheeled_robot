"""Paired simulation replays of V6.1 and the bounded restart path.

Keep check_rearm61's steering probe, OFF timing, tail and success criteria.
Shift the manual stop in separate held-out episodes. Snapshot the exact
pre-movement state for diagnosis only. Nothing is replayed into the controller.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import json
import re
from unittest.mock import patch

import mujoco as mj
import numpy as np
import check_rearm61 as base
from drive import ROOT
from explore61 import Preview61
from rearm62 import rearm, FIT, SIDE
from train_rearm62 import FAILURES


def state(s):
    p = s.p
    spec = mj.mjtState.mjSTATE_INTEGRATION
    values = np.empty(mj.mj_stateSize(p.m, spec))
    mj.mj_getState(p.m, p.d, values, spec)
    return dict(sim_s=p.d.time, mjSTATE_INTEGRATION=values.tolist(),
                phase=s.phase, tilt=p.tilt(), kind=s.kind, leg_m=s.op.length,
                gravity=p.d.xmat[p.base,6:].tolist(),
                joints=p.d.qpos[p.qp].tolist(), rates=p.d.qvel[p.qv].tolist(),
                gyro=p.d.sensor('chassis_gyro').data.tolist())


class Trace:
    def __init__(self, p, duration):
        self.end = p.d.time + duration
        self.peak_rate = self.hip_travel = self.peak = self.contact_s = 0.
        self.peak_geom = ''
        self.force = np.empty(6)
        self.hips = p.qv[[0,2,3,5]]

    def observe(self, p):
        if p.d.time > self.end + 1e-8:
            return
        self.peak_rate = max(self.peak_rate, np.linalg.norm(p.d.sensor('chassis_gyro').data))
        self.hip_travel += np.abs(p.d.qvel[self.hips]).mean()*p.m.opt.timestep
        hit = False
        for i, c in enumerate(p.d.contact):
            a, b = c.geom
            if b in p.footing.surfaces:
                a, b = b, a
            if a not in p.footing.surfaces or b in p.footing.wheels or c.dist > 0:
                continue
            mj.mj_contactForce(p.m,p.d,i,self.force)
            hit |= self.force[0] > 1.
            if self.force[0] > self.peak:
                self.peak = float(self.force[0])
                self.peak_geom = p.m.body(p.m.geom_bodyid[b]).name
        if hit:
            self.contact_s += p.m.opt.timestep

    def report(self):
        return dict(peak_point_n=self.peak, peak_body=self.peak_geom,
                    non_wheel_ms=1000*self.contact_s, gyro_peak_rad_s=self.peak_rate,
                    mean_hip_travel_rad=self.hip_travel)


def episode(preview, case, shift, trial):
    s = preview.controller(*base.CASES[case][:2])
    traces = []

    def on_enable(ctrl):
        before = state(ctrl)
        changed = trial and rearm(ctrl)
        duration = len(ctrl.path)*base.DT if ctrl.path is not None else 0.
        monitor = Trace(ctrl.p, duration)
        ctrl.p.monitor = monitor
        traces.append((before, changed, duration, monitor))

    s.driver.rearm = on_enable

    class Scene:
        @staticmethod
        def controller(course, seed):
            return s

    with patch.object(base, 'DRIVE', base.DRIVE+shift):
        row = base.run(Scene(), *base.CASES[case])
    assert traces, 'Missing optional ManualV5.enable() hook'
    row['paths'] = [dict(changed=bool(changed), duration_s=duration, **monitor.report())
                    for _, changed, duration, monitor in traces]
    return row, traces[0][0]


def pair(job):
    case, shift = job
    preview = Preview61()
    old, a = episode(preview,case,shift,False)
    new, b = episode(preview,case,shift,True)
    assert a == b and old['before'] == new['before']
    return dict(case=case, stop_shift_ticks=shift, training=case in FAILURES and not shift,
                state=a, original=old, candidate=new)


def count(rows):
    return dict(total=len(rows), baseline=sum(r['original']['ok'] for r in rows),
                candidate=sum(r['candidate']['ok'] for r in rows),
                changed=sum(r['candidate']['paths'][0]['changed'] for r in rows),
                losses=sum(r['original']['ok'] and not r['candidate']['ok'] for r in rows))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--tag', default='rolling')
    args = cli.parse_args()
    if not re.fullmatch('[A-Za-z0-9_-]+',args.tag):
        cli.error('Invalid tag')
    out = ROOT/'results'/f'rearm62_{args.tag}.json'
    if out.exists():
        cli.error('Choose another --tag')
    jobs = [(i,0) for i in range(len(base.CASES))]
    jobs += [(i,dt) for i in FAILURES for dt in (-5,-2,2,5)]
    with ProcessPoolExecutor(3) as pool:
        rows = list(pool.map(pair,jobs))
    groups = dict(nominal=count([r for r in rows if not r['stop_shift_ticks']]),
                  shifted=count([r for r in rows if r['stop_shift_ticks']]),
                  untrained=count([r for r in rows if not r['training']]))
    report = dict(drive_sha256=sha256(Preview61().model.read_bytes()).hexdigest(),
                  path_sha256=sha256(FIT.read_bytes()).hexdigest(), mujoco=mj.__version__,
                  side_sha256=sha256(SIDE.read_bytes()).hexdigest(),
                  metrics=groups, rows=rows)
    out.write_text(json.dumps(report, indent=2, allow_nan=False), encoding='utf8')
    print(out, groups)
    for r in rows:
        a, b = r['original'], r['candidate']
        if b['paths'][0]['changed'] or not b['ok']:
            print(r['case'],r['stop_shift_ticks'],a['ok'],b['ok'],
                  a['paths'][0]['peak_point_n'],b['paths'][0]['peak_point_n'])


if __name__=='__main__':
    main()
