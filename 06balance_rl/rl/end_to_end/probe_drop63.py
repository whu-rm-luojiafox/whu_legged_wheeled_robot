"""Blind drive-off probes with unchanged V6.2 model and actual X/C taps.

python -B probe_drop63.py --tag v62
The no-extension ablation suppresses just LandingDrive's extend_drop callback.
"""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
from functools import lru_cache
from hashlib import sha256
import json
import re
from unittest.mock import patch

import mujoco
import numpy as np

import check_drop62 as base
from check_transition62 import Log, speed
from drive import DT, ROOT
from explore62 import Preview62
import landing62


# Control ticks relative to W. All conditions use the same time schedule per seed.
LIMITS = (17, 22, 26, 30, 34)
TESTS = ((31, False, None), (32, False, 112), (35, True, None), (36, True, 108))
DROPS = {30: '/', 20: 'O', 35: 'stress35'}


@lru_cache(None)
def viewer():
    ui = Preview62()
    ui.steps = dict(ui.steps, stress35=-.35)
    return ui


class Observer(Log):
    peak_s = None
    top_cm = None
    top_v = None
    first_floor_cm = None

    def observe(self, p):
        peak = self.peak
        super().observe(p)
        if self.peak > peak:
            self.peak_s = round((len(self.rows)-self.zero)*self.dt, 6)
        wheels, floor = self.rows[-1][:2]
        if self.first_floor_cm is None:
            if floor:
                self.first_floor_cm = round(float(p.d.ten_length[:2].mean())*100, 3)
            elif wheels:
                self.top_cm = round(float(p.d.ten_length[:2].mean())*100, 3)
                self.top_v = round(speed(p), 4)


class Input:
    def __init__(self, c):
        self.c = c
        self.ext = []
        self.windows = []
        self.commands = []

    def controller(self, course, seed):
        s = self.s = viewer().controller(course, seed)
        if not s.driver.combined or not s.driver.limit_drop:
            raise ValueError('Expected bounded long descent in V6.2')
        tick = s.tick
        self.k = -self.c['idle_ticks']
        delta = self.c['leg_cm'] - 22
        key = 'X' if delta > 0 else 'C'

        def timed_tick():
            # One real 20 ms keypress per cm; let the existing height ramp
            # catch up for seven more ticks. No feedback into the key schedule.
            j = self.k + 130
            if 0 <= j < 8*abs(delta) and j % 8 in (0, 1):
                s.key(key, j % 8 == 0)
            if self.k == 0:
                self.cmd_cm = round(float(s.op.length)*100, 3)
                if abs(self.cmd_cm-self.c['leg_cm']) > .01:
                    raise ValueError((self.c, self.cmd_cm))
            if s.drop_index == 8:
                z = [r[1] for r in s.recent_imu]
                self.windows.append(dict(t_s=round(self.k*DT, 5),
                                         h_cm=round(float(s.op.height)*100, 4),
                                         vertical_max=round(max(z), 3),
                                         vertical_mean=round(float(np.mean(z)), 3),
                                         upright=round(float(s.recent_imu[-1][0]), 6)))
            u, on = tick()
            self.commands.append([*u, on])
            if getattr(s.driver, 'extend_active', False):
                self.ext.append(round(self.k*DT, 5))
            self.k += 1
            return u, on
        s.tick = timed_tick
        return s


def episode(c, ablate):
    inputs = Input(c)
    suppress = patch.object(landing62, 'extend_drop', lambda driver, u, on: u)
    with patch.object(base, 'Log', Observer), patch.object(base, 'preview', lambda model: inputs), (
            suppress if ablate else nullcontext()):
        row = base.run((c, viewer().model))
    log = inputs.s.p.monitor
    row.update(variant='no_extension' if ablate else 'v62', leg_command_cm=inputs.cmd_cm,
               leg_at_exit_cm=log.top_cm, speed_at_exit=log.top_v, leg_at_touch_cm=log.first_floor_cm,
               body_peak_s=log.peak_s, extension_ticks_s=inputs.ext, gate_windows=inputs.windows)
    return row, np.asarray(inputs.commands)


def pair(c):
    actual, u = episode(c, False)
    off, v = episode(c, True)
    delta = np.flatnonzero(np.any(u != v, axis=1))
    onset = round((int(delta[0])-c['idle_ticks'])*DT, 5) if delta.size else None
    expected = next(iter(actual['extension_ticks_s']), None)
    if onset != expected or off['extension_ticks_s']:
        raise AssertionError(('Unexpected first command change', onset, expected))
    return dict(**c, v62=actual, no_extension=off, first_difference_s=onset)


def summary(pairs):
    on = [r['v62'] for r in pairs]
    off = [r['no_extension'] for r in pairs]
    out = dict(v62=base.summary(on), no_extension=base.summary(off),
               active=sum(bool(r['extension_ticks_s']) for r in on),
               gained=sum(a['ok'] and not b['ok'] for a, b in zip(on, off)),
               lost=sum(not a['ok'] and b['ok'] for a, b in zip(on, off)))
    for name, rows in [('v62', on), ('no_extension', off)]:
        contacts = [r for r in rows if r['first_body_s'] is not None]
        delays = [(r['first_body_s']-r['touch_s'])*1000 for r in contacts if r['touch_s'] is not None]
        out[name].update(first_parts=dict(Counter(r['first_part'] for r in contacts)),
                         median_first_ms=round(float(np.median(delays)), 3) if delays else None,
                         peak_n=max(r['body_peak_n'] for r in rows),
                         peak_tilt=max(r['peak_tilt'] for r in rows))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--tag', required=True)
    ap.add_argument('--workers', type=int, choices=(1, 2, 3), default=3)
    args = ap.parse_args()
    if not re.fullmatch('[a-zA-Z0-9_-]+', args.tag):
        ap.error('Invalid tag')
    dest = ROOT/'results'/f'probe_drop63_{args.tag}.json'
    if dest.exists():
        ap.error('Tag already used')
    model = viewer().model
    digest = sha256(model.read_bytes()).hexdigest()
    pairs, groups = [], {}
    with ProcessPoolExecutor(args.workers) as pool:
        for h, key in DROPS.items():
            jobs = [dict(course=key, drop_cm=h, leg_cm=leg, seed=seed, boost=boost,
                         release_tick=release, idle_ticks=164)
                    for leg in LIMITS for seed, boost, release in TESTS]
            rows = list(pool.map(pair, jobs))
            pairs.extend(rows)
            groups[str(h)] = summary(rows)
            for leg in LIMITS:
                stats = summary([r for r in rows if r['leg_cm'] == leg])
                groups[f'{h}_{leg}'] = stats
                print('drop', h, 'leg', leg, 'active', stats['active'], 'on/off',
                      stats['v62']['passed'], stats['no_extension']['passed'],
                      'body', stats['v62']['body'], 'guard', stats['v62']['guard'], flush=True)
    if sha256(model.read_bytes()).hexdigest() != digest:
        raise RuntimeError('Model changed during test')
    groups['all'] = summary(pairs)
    report = dict(model=str(model), sha256=digest, mujoco=mujoco.__version__, dt=DT,
                  criteria='Paired Preview62 single drive-offs, no 7. X/C taps before W; times relative to W. '
                           '35 cm uses the same passive box geometry with a taller drop. '
                           'Ablation removes only extend_drop. Motor and enable prefixes checked through '
                           'the frame before first extension. check_drop62 pass and recovery rules. '
                           'body_peak_n and body_peak_s are the largest individual simulated normal force and its time. '
                           'Leg readings are mean virtual tendon lengths. Four input/seed combinations per cell.',
                  summary=groups, pairs=pairs)
    payload = json.dumps(report, indent=2, allow_nan=False)
    with dest.open('x', encoding='utf8') as f:
        f.write(payload)
    print(dest)


if __name__ == '__main__':
    main()
