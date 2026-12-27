"""No-7 drive-off regression through Preview62. Compare exact keyboard replays.
python -B check_drop62.py --model runs/impact61/final.onnx --tag v61
python -B check_drop62.py --model runs/path/trial.onnx --tag trial --compare v61
"""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from hashlib import sha256
import json
from pathlib import Path
import re

import mujoco
import numpy as np

from check_rearm61 import TIMINGS
from check_transition62 import Log, speed, TAIL
from drive import DT, ROOT
from drive6_runtime import routing
from explore62 import Preview62

# One of the original preview timings per seed, half with SHIFT.
APPROACHES = TIMINGS[:1] + TIMINGS[3:]
END = 265


def cases():
    for key in ',I.O/':
        for seed, wait, boost in APPROACHES:
            for release in (None, 106 + seed % 3 * 6):
                yield dict(course=key, drop_cm=round(-100 * Preview62.steps[key]), seed=seed,
                           idle_ticks=wait, boost=boost, release_tick=release)


@lru_cache(None)
def preview(model):
    # Use the actual preview constructor even for a candidate without a manifest.
    ui = Preview62(reference=True, manifest=ROOT/'rl/drive62.json')
    ui.trial, ui.h5 = model, False
    return ui


def run(job):
    c, model = job
    s = preview(model).controller(c['course'], c['seed'])
    p = s.p
    assert abs(p.height - c['drop_cm']*.01) < 1e-8
    # The native step is the approach, the lower floor is the target.
    log = p.monitor = Log(p, dict(height_cm=0, drive_ticks=0, idle_ticks=c['idle_ticks']))
    edge = p.m.geom(p.step_id).pos[0] + p.m.geom(p.step_id).size[0]
    release = c['release_tick']
    goal = 0. if release is not None else 2.2 if c['boost'] else 2.
    guard = assist = None
    takeovers, exits, rows = [], [], []
    commands = sha256()
    for k in range(-c['idle_ticks'], END):
        if k == 0:
            if c['boost']:
                s.key('SHIFT')
            s.key('W')
        if k == release:
            s.key('W', False)
            if c['boost']:
                s.key('SHIFT', False)
        descending = s.drop_index >= 0
        u, on = s.tick()
        commands.update(np.asarray([*u, on], dtype='<f8').tobytes())
        t = round((k+1)*DT, 5)
        if s.guard and guard is None:
            guard = t
        if getattr(s.driver, 'land_active', False) and assist is None:
            assist = round(k*DT, 5)
        if not descending and s.drop_index >= 0:
            takeovers.append(t)
        if descending and s.drop_index < 0:
            exits.append(t)
        if k >= 0:
            drive = (on and s.op.enabled and not s.guard and s.phase == 'DRIVE'
                     and not descending and s.drop_index < 0)
            rows.append((speed(p), p.d.sensor('chassis_gyro').data[2], min(p.d.xpos[p.wheels, 0]), drive))

    assert s.drop_count == len(takeovers)
    trace = np.asarray(log.rows)
    assert len(trace) == log.zero + END*log.n and np.isfinite(trace).all()
    load, floor, _, face, body, tilt = trace.T
    v, yaw, x, drive = np.asarray(rows).T
    def at(i):
        return round((int(i)+1-log.zero)*log.dt, 6)
    def first(test):
        ix = np.flatnonzero(test)
        return at(ix[0]) if ix.size else None

    touch = first(floor)
    both = first(floor == 3)
    hit = first(body)
    # Last loaded platform substep before first floor touch. Short drops can
    # have no unloaded interval; unloading is never a pass requirement.
    top = np.flatnonzero(load[:np.argmax(floor > 0)] > 0)
    last_top = at(top[-1]) if top.size else None
    def window(end):
        i = slice(end-TAIL, end)
        j = slice(log.zero + (end-TAIL)*log.n, log.zero + end*log.n)
        support = float(np.mean(floor[j] == 3))
        mae = float(np.mean(abs(v[i] - goal)))
        tests = dict(support=support >= .8, speed=mae <= (.35 if goal else .2),
                     yaw=np.mean(abs(yaw[i])) <= .5, tilt=max(tilt[j]) <= 6.,
                     clear=not body[j].any(), drive=drive[i].all(),
                     progress=min(x[i]) > edge + .20)
        return [k for k, ok in tests.items() if not ok], round(support, 5), round(mae, 4)
    fail, support, v_mae = window(END)
    recovered = None
    if touch is not None:
        start = max(release or 0, int(np.ceil(touch/DT))) + TAIL
        recovered = next((round(k*DT, 5) for k in range(start, END+1) if not window(k)[0]), None)
    if guard is not None:
        fail.append('guard')
    if hit is not None:
        fail.append('body')
    if max(tilt) > 45:
        fail.append('excess_tilt')
    if s.button.count:
        fail.append('unrequested_jump')
    if assist is not None:
        fail.append('jump_assist')
    return dict(**c, ok=not fail, fail=fail, jumps=s.button.count, command_sha256=commands.hexdigest(),
                takeovers_s=takeovers, exits_s=exits, jump_assist_s=assist, last_top_s=last_top,
                touch_s=touch, both_s=both, recovered_s=recovered, guard_s=guard,
                first_body_s=hit, first_part=log.first_part, first_surface=log.first_surface,
                body_ms=round(int(np.count_nonzero(body))*log.dt*1000, 3),
                longest_ms=round(log.longest*log.dt*1000, 3), peak_part=log.part,
                body_peak_n=round(log.peak, 2), body_ns=round(float(body.sum())*log.dt, 4),
                face_s=first(face), peak_tilt=round(float(max(tilt)), 3), support=support,
                tail_v=round(float(np.mean(v[-TAIL:])), 4), target_v=goal, v_mae=v_mae,
                tail_phase=s.phase, event=s.event)


def summary(rows):
    return dict(n=len(rows), passed=sum(r['ok'] for r in rows),
                takeover=sum(bool(r['takeovers_s']) for r in rows),
                body=sum(r['first_body_s'] is not None for r in rows),
                guard=sum(r['guard_s'] is not None for r in rows),
                recovered=sum(r['recovered_s'] is not None for r in rows),
                issues=dict(Counter(k for r in rows for k in r['fail'])))


def report_path(tag):
    if not re.fullmatch('[a-zA-Z0-9_-]+', tag):
        raise ValueError('Bad tag')
    return ROOT / 'results' / f'drop62_{tag}.json'


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--model', type=Path, required=True)
    ap.add_argument('--tag', required=True)
    ap.add_argument('--compare', help='Prior drop62 report tag')
    ap.add_argument('--workers', type=int, choices=(1, 2, 3), default=3)
    args = ap.parse_args()
    path = report_path(args.tag)
    if path.exists():
        ap.error('Tag already used')
    reference = json.loads(report_path(args.compare).read_text()) if args.compare else None
    model = (ROOT/args.model).resolve()
    digest = sha256(model.read_bytes()).hexdigest()
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(run, [(c, model) for c in cases()]))
    if sha256(model.read_bytes()).hexdigest() != digest:
        raise RuntimeError('Model changed during test')
    groups = {'all': summary(rows)}
    for cm in sorted({r['drop_cm'] for r in rows}):
        g = [r for r in rows if r['drop_cm'] == cm]
        groups[str(cm)] = summary(g)
        for mode, stop in [('stop', True), ('hold', False)]:
            groups[f'{cm}_{mode}'] = summary([r for r in g if (r['release_tick'] is not None) == stop])
    for key, group in groups.items():
        print(key, group)
    report = dict(evaluator='drop62-v1', model=str(model), sha256=digest, routing=routing(model),
                  mujoco=mujoco.__version__, dt=DT, end_ticks=END, tail_ticks=TAIL,
                  criteria='Native Preview62. W at 0, fixed release tick or held, no 7. Times relative to W. '
                           'Takeover is DESCENT activation, exit can be completion or cancellation. '
                           'Recovered is end of first stable 300 ms after touch and any W release. '
                           'Pass requires final 300 ms in enabled DRIVE without descent, >20 cm past edge, '
                           'no body contact, tilt <=6 deg, dual wheel support >=80%, speed MAE <=.35 m/s '
                           'or .20 stopped, yaw MAE <=.5 rad/s. Whole trace: no guard, nonwheel load, '
                           'jump or jump assist, peak tilt <=45 deg. Recovery cannot erase contact.',
                  summary=groups, rows=rows)
    if reference:
        pairs = list(zip(reference['rows'], rows, strict=True))
        for case, (old, new) in zip(cases(), pairs, strict=True):
            if any(old[k] != v or new[k] != v for k, v in case.items()):
                raise ValueError('Reference cases differ')
        report['comparison'] = dict(tag=args.compare, sha256=reference['sha256'],
            identical_commands=sum(a['command_sha256'] == b['command_sha256'] for a, b in pairs),
            gained=sum(not a['ok'] and b['ok'] for a, b in pairs),
            lost=sum(a['ok'] and not b['ok'] for a, b in pairs))
        print(report['comparison'])
    payload = json.dumps(report, indent=2, allow_nan=False)
    with path.open('x', encoding='utf8') as f:
        f.write(payload)
    print(path)


if __name__ == '__main__':
    main()
