"""Reproduce preview falls and a manual R-off / R-on on the same MuJoCo plant.

W is released at a fixed time. A one-tick key-state probe (no physics between
press and release) distinguishes an ignored command from physical immobility.
Classify the approach separately from whether manual recovery actually worked.
"""
import argparse
from collections import Counter
from hashlib import sha256
import json
import re

import numpy as np
from drive import ROOT, DT
from explore6 import Preview
from check_manual_routes import speed


# The eight preview timings from check_preview6, plus raised-leg and clean controls.
TIMINGS = [(31,100,False), (31,0,False), (31,44,False), (32,82,False),
           (33,128,False), (34,15,True), (35,72,True), (36,115,True)]
CASES = [(key, seed, wait, fast, 0) for key in 'LU' for seed, wait, fast in TIMINGS]
CASES += [('U', 35, 100, False, hold) for hold in (0, 46)]
CASES += [(key, 31, 100, False, 0) for key in 'KY']
DRIVE, OFF, RECOVERY, TAIL = 180, 28, 300, 15


def tap(s, key):
    s.key(key)
    held = key in s.op.held
    s.key(key, False)
    return held


def run(preview, course, seed, wait, fast, hold):
    s = preview.controller(course, seed)
    p = s.p
    first_guard = None
    peak_tilt = 0.
    for i in range(-wait, DRIVE):
        if hold and i == -wait:
            s.key('X')
        if hold and i == hold-wait:
            s.key('X', False)
        if i == 0:
            if fast:
                s.key('SHIFT')
            s.key('W')
        s.tick()
        peak_tilt = max(peak_tilt, p.tilt())
        if s.guard and first_guard is None:
            first_guard = round((i+1)*DT, 4)
    s.key('W', False)
    if fast:
        s.key('SHIFT', False)
    before = dict(phase=s.phase, guard=s.guard, severe=s.severe, first_guard_s=first_guard,
                  peak_tilt_deg=peak_tilt, tilt_deg=p.tilt(), speed_m_s=speed(p),
                  peak_point_n=s.footing.worst, body_part=s.footing.name,
                  body_ms=s.footing.longest*p.m.opt.timestep*1000,
                  a_accepted=tap(s, 'A'))
    tap(s, 'R')
    off_ok = True
    for _ in range(OFF):
        _, enabled = s.tick()
        off_ok &= bool(s.phase == 'OFF' and not enabled and not s.op.enabled and
                       np.max(abs(p.d.actuator_force[:6])) < 1e-8)
    tap(s, 'R')
    phase = None
    transitions, tail = [], []
    for i in range(RECOVERY):
        _, enabled = s.tick()
        status = (s.phase, s.guard)
        if phase != status:
            transitions.append(dict(t_s=round((i+1)*DT, 4), phase=s.phase,
                                    kind=s.kind, tilt_deg=p.tilt(), guard=s.guard,
                                    notice=s.notice if s.notice_ticks else ''))
            phase = status
        if i >= RECOVERY-TAIL:
            n = round(DT/p.m.opt.timestep)
            tail.append((s.phase == 'DRIVE' and enabled and s.op.enabled and s.recheck is None,
                         s.guard, p.tilt(), abs(speed(p)), s.footing.frame_run > 0,
                         np.mean(list(s.footing.recent)[-n:])))
    drive, guard, tilt, velocity, body, both = np.asarray(tail, dtype=float).T
    accepted = tap(s, 'A')
    tests = dict(off=off_ok, drive=drive.all(), unlocked=not guard.any(), tilt=tilt.max()<=6,
                 speed=velocity.max()<=.25, clearance=not body.any(), support=both.mean()>=.8,
                 steering=accepted)
    failed = [key for key, ok in tests.items() if not ok]
    return dict(course=course, seed=seed, wait=wait, fast=fast, hold_x=hold,
                before=before, r_off=off_ok, after_r_on=transitions,
                final_phase=s.phase, final_guard=s.guard, final_tilt_deg=p.tilt(),
                final_a_accepted=accepted, tail_body=bool(body.any()),
                tail_support=float(both.mean()), tail_max_speed=float(velocity.max()),
                tail_max_tilt=float(tilt.max()), ok=not failed, fail=failed)


def summary(rows):
    guarded = [r for r in rows if r['before']['guard']]
    return dict(total=len(rows), passed=sum(r['ok'] for r in rows),
                body_before=sum(bool(r['before']['body_part']) for r in rows),
                guarded_before=len(guarded),
                guarded_rejected_a=sum(not r['before']['a_accepted'] for r in guarded),
                guarded_recovered=sum(r['ok'] for r in guarded),
                failures=dict(Counter(k for r in rows for k in r['fail'])))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', help='Absolute or 06-relative ONNX path. Default: preview V6.')
    parser.add_argument('--tag', required=True)
    args = parser.parse_args()
    if not re.fullmatch('[a-zA-Z0-9_-]+', args.tag):
        parser.error('Invalid tag')
    path = ROOT / 'results' / f'rearm61_{args.tag}.json'
    if path.exists():
        parser.error('Result exists. Use another --tag.')
    preview = Preview()
    if args.model:
        preview.trial = (ROOT / args.model).resolve()
    digest = sha256(preview.model.read_bytes()).hexdigest()
    rows = [run(preview, *c) for c in CASES]
    report = dict(model=str(preview.model), sha256=digest, dt_s=DT, drive_ticks=DRIVE,
                  off_ticks=OFF, after_on_ticks=RECOVERY, tail_ticks=TAIL,
                  criteria='Recovery only. Final 0.30 s enabled and unlocked DRIVE, no pending '
                           'recheck, max tilt <= 6 deg, abs forward speed <= 0.25 m/s, both wheels '
                           'supported >= 80%, no body contact > 1 N, and A accepted. Controls '
                           'without a fall are also power-cycled. Body duration is longest streak.',
                  metrics=summary(rows), courses={k: summary([r for r in rows if r['course']==k])
                                                 for k in 'LUKY'}, rows=rows)
    text = json.dumps(report, indent=2, allow_nan=False)
    with path.open('x', encoding='utf8') as f:
        f.write(text)
    print(path.name, report['metrics'])
    for name, group in report['courses'].items():
        print(name, group)
    for row in rows:
        if not row['ok']:
            print(row['course'], row['seed'], row['wait'], row['hold_x'], row['fail'])


if __name__ == '__main__':
    main()
