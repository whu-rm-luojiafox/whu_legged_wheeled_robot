"""Compare two native MuJoCo systems, not isolated policy weights.

Keep both local adapters and chassis. The second protocol aligns the starting
distance and approximate approach speed before comparing on a common stretch.
No map-aware commands. Only the offline scorer considers position.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
from hashlib import sha256
import importlib.util
import json
from pathlib import Path
from unittest.mock import patch

import mujoco as mj
import numpy as np

from drive import ROOT
from explore62 import Preview62


def adapter(path):
    spec = importlib.util.spec_from_file_location('v14', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def trial(job):
    path, task, mode, distance, aligned = job
    ours = mode.startswith('V62')
    command = 1.8 if mode.endswith('_slow') else 2.
    if ours:
        s = Preview62().controller(task, 31)
        p = s.p
        m, d = p.m, p.d
        wheels = set(map(int, p.wheel_geoms))
        if mode == 'V62_mu14':
            m.geom_friction[list(wheels), 0] = 1.4
        world = set(map(int, s.footing.surfaces))
        edge = 2.25
    else:
        s = adapter(path).Sim(1 if task == 'U' else 4, 1)
        m, d = s.m, s.d
        wheels = {m.geom(side + '_wheel_link_collision').id for side in ('left', 'right')}
        world = {m.geom('floor').id}
        world.update(m.geom(k).id for k in (['step'+str(i) for i in range(5)] if task == 'U' else ['drop']))
        if mode.startswith('V14_mu1'):
            m.geom_friction[list(wheels), 0] = 1.
        edge = 2.50

    # Set a common base-to-edge spawn distance. Never adjust pose after reset.
    # Constant drift over 100 idle ticks from the first protocol.
    drift = (.0243 if ours else (.2053 if 'mu1' in mode else .2132)) if task == 'U' else (
             .0244 if ours else (.2125 if 'mu1' in mode else .2141))
    d.qpos[0] = edge - distance + (drift if aligned else 0.)
    mj.mj_forward(m, d)
    for _ in range(100):
        s.tick() if ours else s.step()
    at_w = float(edge - d.qpos[0])
    start = d.time
    f = np.zeros(6)
    mu = set()
    hits = 0
    first = None

    def measure():
        nonlocal hits, first
        hit = False
        for i, c in enumerate(d.contact):
            a, b = map(int, c.geom)
            if b in world:
                a, b = b, a
            if a not in world or c.dist > 0:
                continue
            mj.mj_contactForce(m, d, i, f)
            if f[0] <= 1:
                continue
            if b in wheels:
                mu.add(round(float(c.friction[0]), 4))
                continue
            hit = True
            if first is None:
                first = dict(t_s=round(d.time-start, 5), geom=m.geom(b).name, ground=m.geom(a).name)
        hits += int(hit)

    class Monitor:
        def observe(self, plant):
            measure()

    if ours:
        assert not s.guard
        p.monitor = Monitor()
        s.key('W')
        probe = nullcontext()
    else:
        original = mj.mj_step2

        def watched(m, d):
            original(m, d)
            measure()
        probe = patch.object(mj, 'mj_step2', watched)
    tilt = []
    speed = []
    approach = None
    with probe:
        for _ in range(210 if aligned else 160):
            s.tick() if ours else s.step(command)
            tilt.append(p.tilt() if ours else s.tilt)
            speed.append(float(d.qvel[0]))
            if approach is None and d.qpos[0] > edge - .2:
                approach = round(speed[-1], 4)
            if aligned and min(d.geom_xpos[list(wheels), 0]) > edge + (1.4 if task == 'U' else 0.) + .80:
                break
    margin = float(min(d.geom_xpos[list(wheels), 0]) - edge - (1.4 if task == 'U' else 0.))
    ok = bool(margin > .3 and max(tilt[-10:]) < 10 and min(speed[-10:]) > 1.)
    return dict(mode=mode, task=task, cmd=command, elapsed_s=round(d.time-start, 4),
                distance_m=distance, distance_at_w_m=round(at_w, 4),
                approach_m_s=approach, final_margin_m=round(margin, 4),
                final_speed_m_s=round(speed[-1], 4), max_tilt_deg=round(max(tilt), 3),
                tail_max_tilt_deg=round(max(tilt[-10:]), 3), wheel_mu=sorted(mu),
                first_nonwheel=first, contact_ms=round(hits*m.opt.timestep*1000, 3),
                motion=ok, clean=ok and not hits)


def main():
    cli = argparse.ArgumentParser()
    cli.add_argument('adapter', type=Path, help='Path to scut_playground/v14.py')
    cli.add_argument('--aligned', action='store_true')
    args = cli.parse_args()
    path = args.adapter.resolve(strict=True)
    out = ROOT / 'results' / ('review62_aligned.json' if args.aligned else 'review62_compare.json')
    if out.exists():
        raise FileExistsError(out)
    modes = ('V62', 'V14', 'V14_mu1')
    if args.aligned:
        modes += ('V62_mu14', 'V14_slow', 'V14_mu1_slow')
    groups = [(task, mode) for task in ('U', 'O') for mode in modes]
    jobs = [(path, task, mode, distance, args.aligned) for task, mode in groups
            for distance in (2.05, 2.14, 2.23, 2.32, 2.41, 2.50, 2.59, 2.68)]
    with ProcessPoolExecutor(3) as pool:
        rows = list(pool.map(trial, jobs))
    summary = {}
    for task, mode in groups:
        sample = [r for r in rows if (r['task'], r['mode']) == (task, mode)]
        summary[task+'_'+mode] = dict(n=len(sample), motion=sum(r['motion'] for r in sample),
                                       clean=sum(r['clean'] for r in sample),
                                       body=sum(r['first_nonwheel'] is not None for r in sample),
                                       wheel_mu=sorted(set(mu for r in sample for mu in r['wheel_mu'])))
    with out.open('x', encoding='utf-8') as f:
        json.dump(dict(mujoco=mj.__version__, aligned=args.aligned,
                       sha256={f.name:sha256(f.read_bytes()).hexdigest()
                       for f in (path, adapter(path).MODELS['Stair 1k'], Preview62().model)},
                       summary=summary, rows=rows), f, indent=2, allow_nan=False)
    print(summary)


if __name__ == '__main__':
    main()
