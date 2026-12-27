"""Paired flat/step test. Only the simulation clock schedules W and 7.

For a given pair ID, all four worlds have identical driver inputs, seeds,
friction and spring force. The floor height and xy position of the obstacle
are set before compilation. Any distance below is a diagnostic measurement.
No recording is fed back to the controller. Compare the entire motor command
prefix against flat ground up to first physical interaction with the box.
"""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from contextlib import ExitStack
import hashlib
import json
import os
import re
from unittest.mock import patch

import mujoco as mj
import numpy as np

from check_manual_routes import Case, ContactLog, speed
from drive import ROOT, DT, R
from manual_live import ManualLive, selected_manual

# (name, commanded speed, W-to-7 ticks, absolute world x of box lip in m).
# These constant coordinates are test fixtures, never updated from a rollout.
ROUTES = [('ramp', 2., 60, 1.22), ('transition', 2., 74, 1.76),
          ('cruise', 2., 130, 4.06), ('fast', 2.2, 145, 4.96)]
TERRAINS = [('1', 0), ('0', 6), ('8', 10), ('9', 20)]
WAIT, RELEASE, END = 65, 42, 190


def run_one(pair, route, terrain, model, seed, mu, gas, yaw, edge, v5=False):
    name, target, n, _ = route
    key, cm = terrain
    controller = ManualLive
    if v5:
        from manual_v5 import ManualV5
        controller = ManualV5
    s = controller(key, edge=edge, friction=mu, seed=seed, manual_path=model)
    p = s.p
    p.m.actuator_biasprm[6:8, 0] = gas
    mj.mju_mulQuat(p.d.qpos[3:7],
                   np.array([np.cos(yaw/2), 0., 0., np.sin(yaw/2)]),
                   p.d.qpos[3:7].copy())
    mj.mj_forward(p.m, p.d)
    assert abs(p.height - cm*.01) < 1e-6
    assert abs(p.m.geom_pos[p.step_id, 0]-p.m.geom_size[p.step_id, 0]-edge) < 1e-6
    commands = []

    def tick():
        u, enabled = s.tick()
        commands.append([*u, float(enabled)])

    for _ in range(WAIT):
        tick()
    s.key('W')
    if target > 2:
        s.key('SHIFT')
    for _ in range(n):
        tick()
    actual = float(edge-max(p.d.xpos[p.wheels, 0])-R) if cm else None
    if cm and actual <= 0:
        raise RuntimeError('Invalid fixture: obstacle reached before the scheduled key press')
    row = dict(pair=pair, route=name, height_cm=cm, seed=seed, mu=mu, spring_n=gas,
               yaw=yaw, edge_x=edge if cm else None, observed_gap_m=actual,
               press_speed_m_s=speed(p), target_m_s=target, drive_ticks=n)
    score = ContactLog(p, Case(name, key), 0, edge if cm else None)
    substep = p.substep
    first_box = first_body = first_wheel_face = None

    def observe():
        nonlocal first_box, first_body, first_wheel_face
        substep()
        prior_face = score.face
        score.observe(p)
        if score.face and not prior_face:
            first_wheel_face = round(p.d.time-score.t0, 6)
        if score.first_hit is not None and first_body is None:
            first_body = score.part
        if cm and first_box is None and any(
                p.step_id in c.geom and c.dist <= 0 for c in p.d.contact):
            first_box = float(p.d.time-score.t0)

    start = recovery = None
    before = p.d.qpos.copy()
    s.key('7')
    row['key_phase'] = s.phase
    s.key('7', False)
    assert np.array_equal(before, p.d.qpos)
    with patch.object(p, 'substep', observe):
        for j in range(END):
            if j == RELEASE:
                s.key('W', False)
            tick()
            if s.button.count and start is None:
                start = round(j*DT, 5)
            if s.event == 'BALANCED' and recovery is None:
                recovery = round((j+1)*DT, 5)
    row.update(score.result(p, 0.))
    # Preserve all unloaded arcs in score.result, including passive bounces.
    # A wheel lifted by the wall before the controller acted is not a jump.
    flights = [a for a in score.arcs if start is not None and a['lift_s'] >= start]
    lift = flights[0]['lift_s'] if flights else None
    both = flights[0]['both_s'] if flights else None
    row.update(start_s=start, lift_s=lift, balanced_s=recovery, first_body_part=first_body,
               wheel_face_s=first_wheel_face,
               contact_before_command=bool(first_box is not None and
                                           (start is None or first_box <= start)),
               contact_before_lift=bool(first_box is not None and
                                        (lift is None or first_box <= lift)),
               first_box_s=round(first_box, 6) if first_box is not None else None,
               command_count=s.button.count, phase=s.phase, event=s.event,
               post_touch_body=bool(both is not None and score.first_hit is not None
                                    and score.first_hit >= both))
    if s.button.count != 1:
        row['fail'].append('command_count')
    if start is None:
        row['fail'].append('no_start')
    if lift is None:
        row['fail'].append('no_flight')
    if recovery is None or both is None or recovery < both or s.phase != 'DRIVE':
        row['fail'].append('recovery')
    if s.event == 'UNCONFIRMED' or (start is None and s.preparing >= 140):
        row['fail'].append('timeout')
    row['ok'] = not row['fail']
    return row, np.array(commands)


def group(job):
    from check_manual_policy import block_terrain
    pair, route, model, seed, *opt = job
    rng = np.random.default_rng(seed)
    mu, gas, yaw = map(float, (rng.uniform(.90, 1.10), rng.uniform(97., 103.),
                              rng.uniform(-.015, .015)))
    edge = route[-1] + float(rng.uniform(-.14, .14))
    rows = []
    with ExitStack() as stack:
        block_terrain(stack)
        for terrain in TERRAINS:
            row, commands = run_one(pair, route, terrain, model, seed, mu, gas, yaw, edge, *opt)
            if not row['height_cm']:
                flat = commands
            else:
                first = row['first_box_s']
                # The command for the frame with the first collision was also
                # computed before that collision. Include it in the comparison.
                stop = len(flat) if first is None else WAIT + route[2] + round(
                    np.ceil(first/DT - 1e-8))
                err = float(np.max(np.abs(commands[:stop] - flat[:stop])))
                row.update(prefix_frames=stop, max_abs_cmd_error=err)
                if err > 1e-6:
                    row['fail'].append('prefix_mismatch')
                    row['ok'] = False
            rows.append(row)
    return rows


def metrics(rows):
    delays = [r['lift_s'] for r in rows if r['lift_s'] is not None]
    return dict(total=len(rows), passed=sum(r['ok'] for r in rows),
                issues=dict(Counter(k for r in rows for k in r['fail'])),
                contact_before_command=sum(r['contact_before_command'] for r in rows),
                contact_before_lift=sum(r['contact_before_lift'] for r in rows),
                post_touch_body=sum(r['post_touch_body'] for r in rows),
                median_lift_s=float(np.median(delays)) if delays else None,
                max_lift_s=max(delays, default=None))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--model', help='ONNX path relative to 06 root')
    cli.add_argument('--tag', default='current')
    cli.add_argument('--seed', type=int, default=921184)
    cli.add_argument('--n', type=int, default=3, help='16 episodes per replicate')
    cli.add_argument('--workers', type=int, choices=(1, 2, 3), default=2)
    cli.add_argument('--v5', action='store_true')
    cli.add_argument('--strict', action='store_true')
    args = cli.parse_args()
    if not re.fullmatch('[a-zA-Z0-9_-]+', args.tag) or args.n < 1:
        cli.error('Invalid tag or repeat count')
    os.environ['CUDA_VISIBLE_DEVICES'] = '-1'
    model = ROOT/args.model if args.model else selected_manual()
    jobs = [(i, r, model, args.seed + i, args.v5) for i, r in enumerate(ROUTES * args.n)]
    with ProcessPoolExecutor(max_workers=args.workers) as executor:
        rows = [r for batch in executor.map(group, jobs) for r in batch]
    report = dict(model=str(model), sha256=hashlib.sha256(model.read_bytes()).hexdigest(),
                  active_manifest=json.loads((ROOT/'rl/manual.json').read_text(encoding='utf8')),
                  options=vars(args), control_dt_s=DT, wait_ticks=WAIT,
                  release_w_ticks=RELEASE, observed_ticks=END,
                  terrain_blocked=True, metrics=metrics(rows),
                  heights={str(h):metrics([r for r in rows if r['height_cm']==h])
                           for _,h in TERRAINS},
                  routes={k:metrics([r for r in rows if r['route']==k]) for k,*_ in ROUTES},
                  rows=rows)
    path = ROOT/f'results/blind_step_{args.tag}.json'
    path.write_text(json.dumps(report, indent=2, allow_nan=False), encoding='utf8')
    print(path.name, report['metrics'])
    for k, m in report['routes'].items():
        print(k, m)
    if args.strict and report['metrics']['passed'] != len(rows):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
