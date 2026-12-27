"""ManualV5 moving single tap, blind landings. Inputs depend only on elapsed ticks.
python -B check_transition62.py --model runs/impact61/final.onnx --tag v61
"""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from contextlib import ExitStack
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import re
from unittest.mock import patch
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

import arena
from drive import ROOT, R, DT
from drive6_runtime import trial_drive, routing
from manual_v5 import ManualV5

# Static fixture coordinates set before compilation. No position-based events.
# Two ramp speeds, normal cruise, Shift cruise. Pair by initial conditions,
# not controller state. All paths reproduce the real drive-to-jump transition.
ROUTES = [('ramp46', 46, .685, False, 3.), ('ramp54', 54, .915, False, -4.),
          ('cruise', 105, 3.03, False, 5.), ('fast', 126, 4.12, True, -2.)]
SCENES = [('flat', 0, 0.), ('up10', 10, 0.), ('up20', 20, 0.),
          ('bank18', 18, 1.25), ('bank20', 20, -2.), ('down08', -8, 0.), ('down16', -16, 0.)]
END = 190
TAIL = 15


def cases():
    for i, (route, ticks, x, boost, yaw) in enumerate(ROUTES):
        seed = 962307 + i
        rng = np.random.default_rng(seed)
        start = dict(seed=seed, route=route, drive_ticks=ticks, boost=boost,
                     yaw_deg=yaw, edge_m=x + float(rng.uniform(-.018, .018)),
                     mu=float(rng.uniform(.91, 1.09)), gas_n=float(rng.uniform(97., 103.)),
                     idle_ticks=int(rng.integers(60, 87)))
        for scene, cm, bank in SCENES:
            for release in (None, 36):
                yield dict(**start, scene=scene, height_cm=cm, bank_deg=bank, release_tick=release)


def setup(c, model):
    edge = c['edge_m']
    h = .01 * c['height_cm']
    a = math.radians(c['bank_deg'])
    source = arena.spring_model

    def fixture(xml):
        tree = source(xml)
        if h:
            world = tree.find('worldbody')
            attrs = world.find("geom[@name='step']").attrib
            # Extended top avoids a second unintended drop during continued W.
            # Anchor the banked top face at z=h for y=0. Positive bank lifts +y.
            x = edge + (6. if h > 0 else -6.)
            z = abs(h) - .10 / math.cos(a)
            ET.SubElement(world, 'geom', dict(attrs, name='deck62', size='6 3 .10',
                                             pos=f'{x} 0 {z}', euler=f'{a} 0 0'))
        return tree

    with patch.object(arena, 'spring_model', fixture):
        s = ManualV5('1', seed=c['seed'], edge=18., friction=c['mu'])
    s.driver = trial_drive(s, model)
    p = s.p
    p.m.actuator_biasprm[6:8, 0] = c['gas_n']
    p.d.qpos[2] += max(0., -h)
    yaw = math.radians(c['yaw_deg']) / 2
    mj.mju_mulQuat(p.d.qpos[3:7], np.array([math.cos(yaw), 0., 0., math.sin(yaw)]),
                   p.d.qpos[3:7].copy())
    mj.mj_forward(p.m, p.d)
    return s


class Log:
    """Observe without modifying the plant. All timestamps use end of substep."""
    def __init__(self, p, c):
        self.dt = p.m.opt.timestep
        self.n = round(DT / self.dt)
        self.zero = (c['idle_ticks'] + c['drive_ticks']) * self.n
        self.wheels = {int(g): 1 << i for i, g in enumerate(p.wheel_geoms)}
        self.surfaces = {p.floor_id, p.step_id}
        self.target = p.floor_id
        if c['height_cm']:
            deck = p.m.geom('deck62').id
            self.surfaces.add(deck)
            if c['height_cm'] > 0:
                self.target = deck
        self.force = np.zeros(6)
        self.rows = []
        self.parts = set()
        self.part = self.first_part = self.first_surface = None
        self.peak = self.longest = self.streak = 0

    def observe(self, p):
        load = target = 0
        body = 0.
        face = False
        for i, contact in enumerate(p.d.contact):
            a, b = contact.geom
            if b in self.surfaces:
                a, b = b, a
            if a not in self.surfaces or contact.dist > 0:
                continue
            mj.mj_contactForce(p.m, p.d, i, self.force)
            f = float(self.force[0])
            if f <= 0:
                continue
            if b in self.wheels:
                if f > 1.:
                    if abs(contact.frame[2]) > .80:
                        load |= self.wheels[b]
                        if a == self.target:
                            target |= self.wheels[b]
                    else:
                        face = True
                continue
            body += f
            part = p.m.geom(b).name or p.m.body(p.m.geom_bodyid[b]).name
            if self.first_part is None:
                self.first_part = part
                self.first_surface = p.m.geom(a).name
            self.parts.add(part)
            if f > self.peak:
                self.peak, self.part = f, part
        self.streak = self.streak + 1 if body else 0
        self.longest = max(self.longest, self.streak)
        z = min(p.d.xpos[p.wheels, 2]) - R
        tilt = math.degrees(math.acos(max(-1., min(1., float(p.d.xmat[p.base, 8])))))
        self.rows.append((load, target, z, face, body, tilt))

    def score(self, start, land, balanced, guard):
        data = np.asarray(self.rows)
        assert len(data) == self.zero + END * self.n and np.isfinite(data).all()
        load, target, z, face, body, tilt = data.T
        def time(i):
            return None if i is None else round((i + 1 - self.zero) * self.dt, 6)
        def first(mask, offset=0):
            hits = np.flatnonzero(mask[offset:])
            return int(offset + hits[0]) if hits.size else None

        # Launch requires a genuine unsupported arc, not just a command or a bump.
        lift = touch = both = lag_ms = None
        rise = 0.
        if start is not None:
            offset = self.zero + start * self.n
            free = (load[offset:] == 0).astype(int)
            gaps = np.flatnonzero(np.diff(np.r_[0, free, 0])).reshape(-1, 2) + offset
            for lo, hi in gaps:
                dz = float(max(z[lo:hi]) - z[lo-1])
                if (hi-lo)*self.dt >= .040 and dz > .08:
                    lift = int(lo)
                    rise = dz
                    if hi < len(data):
                        touch = int(hi)
                        both = first(target == 3, touch)
                        loads = target.astype(int)
                        times = [first(loads & bit, touch) for bit in (1, 2)]
                        if None not in times:
                            lag_ms = round(abs(times[1]-times[0])*self.dt*1000, 3)
                    break
        split = touch if touch is not None else len(data)
        ts = time(touch)
        tw = time(both)
        first_body = time(first(body))
        terminal = target[-self.n*TAIL:]
        ms = self.dt*1000.
        before = []
        if start is None:
            before.append('no_launch')
        elif lift is None:
            before.append('no_flight')
        elif touch is None:
            before.append('no_touch')
        elif not target[touch]:
            before.append('wrong_surface')
        if lift is not None and rise < .20:
            before.append('low')
        if np.any(face[:split+1]):
            before.append('wheel_face')
        if np.any(body[:split]):
            before.append('body_before')
        if max(tilt[:split]) > 25.:
            before.append('tilt_before')
        if guard is not None and (ts is None or guard < ts):
            before.append('guard_before')
        after = []
        if touch is not None:
            if both is None:
                after.append('no_dual_load')
            if land is None:
                after.append('no_land_control')
            if balanced is None:
                after.append('unconfirmed')
            elif tw is None or balanced < tw:
                after.append('premature_balance')
            if guard is not None and guard >= ts:
                after.append('guard')
            if np.any(body[split:]):
                after.append('body_after')
            if np.any(face[split+1:]):
                after.append('face_after')
            if max(tilt[split:]) > 25.:
                after.append('tilt_after')
        support = float(np.mean(terminal == 3))
        if support < .8:
            after.append('support')
        if max(tilt[-len(terminal):]) > 6.:
            after.append('tail_tilt')
        return dict(pre_fail=before, post_fail=after, lift_s=time(lift), rise_m=round(rise, 4),
                    touch_s=ts, both_s=tw, skew_ms=lag_ms,
                    first_wheel=None if touch is None else int(load[touch]),
                    handoff_minus_touch_ms=None if ts is None or land is None else round((land-ts)*1000, 3),
                    support=round(support, 5), face=bool(np.any(face)), face_s=time(first(face)),
                    peak_tilt_deg=round(float(max(tilt)), 3),
                    tail_tilt_deg=round(float(max(tilt[-len(terminal):])), 3),
                    body=bool(np.any(body)), body_s=first_body, first_part=self.first_part, first_surface=self.first_surface,
                    peak_part=self.part, parts=sorted(self.parts), body_peak_n=round(self.peak, 2),
                    body_ns=round(float(body.sum()) * self.dt, 4),
                    body_ms=round(int(np.count_nonzero(body))*ms, 3), longest_ms=round(self.longest*ms, 3),
                    after_body_ms=round(int(np.count_nonzero(body[split:]))*ms, 3),
                    physics_steps=len(data))


def speed(p):
    x = p.d.xmat[p.base]
    return float(p.d.qvel[:2] @ x[[0, 3]] / max(.01, math.hypot(x[0], x[3])))


def episode(c, model):
    s = setup(c, model)
    p = s.p
    log = p.monitor = Log(p, c)
    start = land = balanced = guard = estimated = None
    target = 0. if c['release_tick'] is not None else 2.2 if c['boost'] else 2.
    tail = []
    for k in range(-c['drive_ticks'] - c['idle_ticks'], END):
        if k == -c['drive_ticks']:
            if c['boost']:
                s.key('SHIFT')
            s.key('W')
        if k == 0:
            press_speed = speed(p)
            s.key('7')
            accepted = s.phase == 'PRELOAD'
        if k == 2:
            s.key('7', False)
        if k == c['release_tick']:
            s.key('W', False)
            if c['boost']:
                s.key('SHIFT', False)
        _, enabled = s.tick()
        t = round((k+1)*DT, 5)
        if s.guard and guard is None:
            guard = t
        if s.button.count and start is None:
            start = k
        if s.support.landed and estimated is None:
            estimated = t
        if s.phase == 'LAND' and land is None:
            land = round(k*DT, 5)
        if s.event == 'BALANCED' and balanced is None:
            balanced = t
        if k >= END - TAIL:
            ready = enabled and s.op.enabled and not s.guard and s.phase == 'DRIVE' and s.drop_index < 0
            tail.append((speed(p), p.d.sensor('chassis_gyro').data[2], ready))
    v, w, ready = np.asarray(tail).T
    row = log.score(start, land, balanced, guard)
    pre, post = row['pre_fail'], row['post_fail']
    if not accepted or s.button.count != 1:
        pre.append('request')
    if press_speed < .5:
        pre.append('not_moving')
    if not ready.all():
        post.append('not_drive')
    if np.mean(abs(v-target)) > (.35 if target else .20):
        post.append('speed')
    if np.mean(abs(w)) > .5:
        post.append('yaw')
    # Keep all failures but count handoff failures only on a clean entry.
    row.update(**c, press_speed=round(press_speed, 4), target_v=target, accepted=accepted,
               jumps=s.button.count, start_s=None if start is None else round(start*DT, 5),
               estimated_s=estimated, land_s=land, balanced_s=balanced, guard_s=guard,
               phase=s.phase, event=s.event, drop_triggers=s.drop_count,
               tail_speed=round(float(v.mean()), 4), tail_v_mae=round(float(np.mean(abs(v-target))), 4),
               tail_yaw_mae=round(float(np.mean(abs(w))), 4), eligible=not pre, handoff_failed=not pre and bool(post),
               fail=pre + post, ok=not pre and not post)
    return row


def run(job):
    from check_manual_policy import block_terrain
    with ExitStack() as stack:
        block_terrain(stack)
        return episode(*job)


def summary(rows):
    eligible = [r for r in rows if r['eligible']]
    one = [r for r in rows if r['skew_ms'] is not None and r['skew_ms'] >= 2.5]
    return dict(n=len(rows), passed=sum(r['ok'] for r in rows), pre_failed=len(rows)-len(eligible),
                eligible=len(eligible), handoff_failed=sum(r['handoff_failed'] for r in rows),
                body=sum(r['body'] for r in rows), post_body=sum(bool(r['after_body_ms'] > 0) for r in eligible),
                guard=sum(r['guard_s'] is not None for r in rows), skewed=len(one),
                skewed_passed=sum(r['ok'] for r in one),
                pre_issues=dict(Counter(f for r in rows for f in r['pre_fail'])),
                post_issues=dict(Counter(f for r in eligible for f in r['post_fail'])))


def main():
    os.environ['CUDA_VISIBLE_DEVICES'] = '-1'
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--model', type=Path, required=True)
    ap.add_argument('--tag', required=True)
    ap.add_argument('--workers', type=int, choices=(1, 2, 3), default=3)
    args = ap.parse_args()
    if not re.fullmatch('[A-Za-z0-9_-]+', args.tag):
        ap.error('Invalid tag')
    out = ROOT / 'results' / f'transition62_{args.tag}.json'
    if out.exists():
        ap.error('Tag exists, choose another')
    model = (ROOT / args.model).resolve()
    digest = sha256(model.read_bytes()).hexdigest()
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(run, [(c, model) for c in cases()]))
    if sha256(model.read_bytes()).hexdigest() != digest:
        raise RuntimeError('Model changed while testing')
    groups = {'all': summary(rows)}
    for key in ('scene', 'route'):
        for name in sorted({r[key] for r in rows}):
            groups[name] = summary([r for r in rows if r[key] == name])
    for name, release in [('stop', True), ('continue', False)]:
        groups[name] = summary([r for r in rows if (r['release_tick'] is not None) == release])
    for k, group in groups.items():
        print(k, group['passed'], '/', group['n'], 'pre', group['pre_failed'],
              'handoff', group['handoff_failed'], 'body', group['body'], 'guard', group['guard'])
    report = dict(evaluator='transition62-v1', model=str(model), sha256=digest, routing=routing(model),
                  mujoco=mj.__version__, control_dt_s=DT, end_ticks=END, tail_ticks=TAIL, terrain_blocked=True,
                  criteria='All times relative to 7. W held or released at +720 ms. Clock only. '
                           'Pre: moving >=0.5 m/s, single requested jump, >=40 ms free with >=20 cm rise, '
                           'first top wheel contact on target, no wheel face through first touch. '
                           'Post: contact through recovery, both wheels loaded before BALANCED, LAND and '
                           'BALANCED observed, no wheel face, final 300 ms enabled DRIVE, both on target '
                           '>=80%, max tilt <=6 deg, speed MAE <=0.35 moving or <=0.2 stopped, yaw MAE <=0.5. '
                           'Both stages require tilt <=25 deg, no guard or loaded nonwheel contact. '
                           'skewed means first separate tire loads on target >=2.5 ms apart. '
                           'Post failure counts exclude unclean entries. First wheel bit mask 1,2,3. '
                           'Positive handoff_minus_touch_ms means LAND started after touch. '
                           'Counts are paired test cases, not independent estimates.',
                  summary=groups, rows=rows)
    payload = json.dumps(report, indent=2, allow_nan=False)
    with out.open('x', encoding='utf8') as f:
        f.write(payload)
    print(out)


if __name__ == '__main__':
    main()
