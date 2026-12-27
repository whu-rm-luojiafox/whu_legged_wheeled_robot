"""Native MuJoCo regression of a DRIVE candidate inside the unmodified ManualV5.

Run with --tag baseline or --tag trial --model runs/.../drive.onnx.
All keyboard inputs are scheduled by clock, including key releases. MuJoCo
contacts and actuator forces are used only by the independent scorer.
"""
import argparse
from drive6_runtime import routing
import hashlib
import json
import re
from unittest.mock import patch

import mujoco as mj
import numpy as np

from check_manual_routes import Case, ContactLog, speed
from drive import DT, ROOT, Drive, selected
from manual_v5 import ManualV5
from drive6_runtime import trial_drive


def scene(model, ticks, course='1'):
    s = ManualV5(course, seed=31)
    s.driver = trial_drive(s,model)
    if s.driver.h != 5:
        raise ValueError('This suite requires DRIVE 06 H5-compatible observations')
    s.configure_drive()
    for _ in range(65):
        s.tick()
    if ticks:
        s.key('W')
    for _ in range(ticks):
        s.tick()
    return s


def jump(model, label, drive_ticks, release, hops=1, stop=None, course='1'):
    s = scene(model, drive_ticks, course)
    p = s.p
    c = Case(label, course, speed=2. if drive_ticks else 0., hops=hops)
    log = ContactLog(p, c, 0, -4.82 if course=='T' else None)
    before = speed(p)
    issues = set()
    if s.guard or s.phase!='DRIVE' or s.button.count:
        issues.add('invalid_approach')
    starts, recovered, repeats = [], [], []
    substep = p.substep

    def observe():
        substep()
        log.observe(p)

    s.key('7')
    if s.phase!='PRELOAD' or not s.button.down:
        issues.add('request_rejected')
    with patch.object(p, 'substep', observe):
        for j in range(release+160):
            if j==release:
                s.key('7', False)
            if j==stop:
                s.key('W', False)
            count = s.button.count
            loaded_ms = 1000*p.m.opt.timestep*s.footing.loaded
            loaded = s.support.airborne and s.support.landed and not s.support.fault
            previous = s.event
            s.tick()
            if s.guard:
                issues.add('guard')
            if j>=release and (s.button.down or s.button.repeat):
                issues.add('release_not_cleared')
            if s.button.count>count:
                starts.append(round(j*DT, 4))
                if count:
                    dynamic = s.event=='REBOUND'
                    repeats.append(dict(dynamic=dynamic, loaded_ms=round(loaded_ms, 3)))
                    if j>=release:
                        issues.add('repeat_after_release')
                    if len(log.arcs)<count or log.arcs[count-1]['both_s'] is None:
                        issues.add('repeat_before_touchdown')
                    elif dynamic:
                        if not loaded or loaded_ms<5 or log.arcs[count-1]['both_s']>j*DT-.01:
                            issues.add('premature_rebound')
                    elif len(recovered)<count:
                        issues.add('repeat_before_balance')
            if s.event=='BALANCED' and previous!='BALANCED':
                recovered.append(round((j+1)*DT, 4))
    result = log.result(p, c.speed if stop is None else 0.)
    issues.update(result['fail'])
    if label=='release_midair' and not any(
            a['lift_s'] < release*DT < (a['touch_s'] or 0.) for a in log.arcs):
        issues.add('missed_midair_release')
    if len(starts)!=hops:
        issues.add('command_count')
    if not recovered or not starts or recovered[-1]<=starts[-1] or s.phase!='DRIVE':
        issues.add('missing_recovery')
    if course=='T' and not any(r['dynamic'] for r in repeats):
        issues.add('missed_rebound')
    result.update(label=label, course=course, ok=not issues, fail=sorted(issues),
                  press_speed_mps=round(before, 4), w_ticks=drive_ticks, expected_hops=hops,
                  first_action_ms=None if not starts else round(starts[0]*1000, 3),
                  first_lift_ms=None if not log.arcs else round(log.arcs[0]['lift_s']*1000, 3),
                  release_7_tick=release, release_w_tick=stop, starts_s=starts, repeats=repeats,
                  balanced_s=recovered, phase=s.phase, event=s.event)
    return result


def interrupt(model, label, course, tick, action):
    """A release veto only tests the rebound boundary, not the rest of the climb."""
    s = scene(model, 61, course)
    p = s.p
    failures = []
    if tick:
        s.key('7')
        for _ in range(tick):
            s.tick()
    phase = s.phase
    eligible = bool(s.can_chain())
    if s.guard or phase!=('JUMP' if tick else 'DRIVE') or s.button.count!=int(tick>0):
        failures.append('missed_test_state')
    if label=='disable_jump' and (not s.support.airborne or s.support.landed or s.footing.loaded):
        failures.append('missed_midair_disable')
    if course=='T' and not eligible:
        failures.append('missing_rebound_opportunity')
    if action=='release':
        s.key('7', False)
        for _ in range(5):
            s.tick()
            if s.button.down or s.button.repeat or s.button.count!=1 or s.chain_active:
                failures.append('repeat_after_release')
        return dict(label=label, ok=not failures, fail=sorted(set(failures)),
                    can_chain_before=eligible, before=phase, after=s.phase)

    s.key('R')
    peak = np.zeros(6)
    gas_min = np.full(2, np.inf)
    substep = p.substep
    samples = 0

    def observe_off():
        nonlocal samples
        substep()
        samples += 1
        np.maximum(peak, np.abs(p.d.actuator_force[:6]), out=peak)
        np.minimum(gas_min, p.d.actuator_force[6:8], out=gas_min)

    with patch.object(p, 'substep', observe_off):
        for j in range(25):
            if j==2:
                s.key('7')  # Disabled input must neither start nor queue a new hop.
            _, enabled = s.tick()
            if (enabled or s.phase!='OFF' or s.op.held or s.button.down or s.button.repeat
                    or s.button.count or s.drop_index>=0 or s.chain_active or s.motion):
                failures.append('off_not_cleared')
    if samples!=25*16 or not np.all(peak<1.e-8):
        failures.append('drive_force_when_off')
    if not np.all(gas_min>0):
        failures.append('gas_disabled')
    return dict(label=label, ok=not failures, fail=sorted(set(failures)),
                before=phase, after=s.phase, can_chain_before=eligible, samples=samples,
                peak_abs_nm=peak.tolist(), min_gas_n=gas_min.tolist())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', help='Absolute or 06balance_rl-relative ONNX file')
    parser.add_argument('--tag', required=True)
    parser.add_argument('--strict', action='store_true', help='Exit nonzero on regression')
    args = parser.parse_args()
    if not re.fullmatch('[A-Za-z0-9_-]+', args.tag):
        parser.error('Invalid result tag')
    model = (ROOT/args.model).resolve() if args.model else selected()
    sha = hashlib.sha256(model.read_bytes()).hexdigest()
    rows = [
        jump(model, 'tap_still', 0, 1),
        jump(model, 'tap_accel', 36, 1),
        jump(model, 'tap_cruise', 150, 1),
        jump(model, 'release_w', 150, 1, stop=6),
        jump(model, 'release_midair', 61, 15),
        jump(model, 'hold_still', 0, 130, hops=3),
        jump(model, 'hold_moving', 150, 130, hops=3),
        jump(model, 'double', 61, 33, hops=2, stop=33, course='T'),
        interrupt(model, 'release_before_rebound', 'T', 20, 'release'),
        interrupt(model, 'disable_drive', '1', 0, 'power'),
        interrupt(model, 'disable_jump', '1', 15, 'power'),
        interrupt(model, 'disable_before_rebound', 'T', 20, 'power'),
    ]
    report = dict(controller='ManualV5', routing=routing(model), model=str(model), sha256=sha, mujoco=mj.__version__,
                  seed=31, wait_ticks=65, period_s=DT, total=len(rows), passed=sum(r['ok'] for r in rows),
                  rows=rows)
    out = ROOT/'results'/f'handoff6_{args.tag}.json'
    with out.open('x', encoding='utf8') as f:
        json.dump(report, f, indent=2, allow_nan=False)
    print(out.name, report['passed'], '/', len(rows))
    for row in rows:
        print(row['label'], row['fail'] or 'PASS', row.get('starts_s', row.get('peak_abs_nm')))
    if args.strict and report['passed']!=len(rows):
        raise SystemExit(1)


if __name__=='__main__':
    main()
