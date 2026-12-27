"""Brake on the 0.80 m first shelf instead of committing to a second hop.

The live branch uses one gravity observation after the first touchdown.
Offline CEM uses saved MuJoCo entry states and never resets a live simulation.
Run `python first_shelf.py --check` to replay those states through the H5 handoff.
"""
import json
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from drive import ROOT

SPLIT = 22
SPEC = ROOT / 'rl/jump.json'
BANK = ROOT / 'runs/pair_tune.npz'


def _load():
    spec = json.loads(SPEC.read_text())['shelf']
    x = np.asarray(spec['params'], dtype=float)
    if spec['split'] != SPLIT or x.shape != (11,) or not np.isfinite(x).all():
        raise ValueError('Unexpected first-shelf controller')
    return x


def _targets(p, params):
    # Three 60 ms segments of common hip angle, half separation and wheel speed.
    c, e, w = np.asarray(params[:-2]).reshape(3, 3).T.copy()
    # More nose-down pitch on landing requires the wheels to move further
    # forward under the chassis. This uses the same gravity channel as H5.
    pitch = -p.d.xmat[p.base, 6]
    w[0] += np.clip(145. * (pitch - .042), -6., 3.)
    return np.repeat(np.stack([c+e, w, c-e]*2, axis=1), 3, axis=0)


def start(p):
    """Return 9 commands and H5 initial height and speed for a zero-speed stop."""
    params = _load()
    return _targets(p, params), *params[-2:]


class Strike:
    """Conservative geometry test over every substep of a calibration trial."""
    def __init__(self):
        self.body = self.face = False

    def observe(self, p):
        for c in p.d.contact:
            if c.dist > 0:
                continue
            a, b = c.geom
            if b in p.surfaces:
                a, b = b, a
            if a in p.surfaces:
                if b not in p.wheel_geoms:
                    self.body = True
                elif abs(c.frame[0]) > .45:
                    self.face = True


def init(data):
    from live_control import Live
    from double_feedback import load
    global p, driver, bank, reset
    s = Live('T')
    driver, p, bank, reset = s.driver, s.p, data, load


def trial(x, i, ticks, report=False):
    reset(p, bank[i], 0.)
    p.monitor = Strike()
    controls = _targets(p, x)
    driver.clear(x[-1], x[-2])
    d = p.d
    cost = peak = pos = 0.
    for j in range(ticks):
        if j < len(controls):
            u = controls[j]
        else:
            previous = None if j == len(controls) else u
            u = driver.step(p, (0., 0., .22), previous)
        p.advance(u)
        # Only offline scoring uses the measured location of the first lip.
        xx = float(max(d.xpos[p.wheels, 0]) + 4.82 + .068)
        vel = float(d.qvel[0])
        tilt = p.tilt()
        peak = max(peak, tilt)
        pos = max(pos, xx)
        cost += .024*tilt + .09*max(0., tilt-10.) + .036*abs(d.qvel[4]) + .16*abs(vel)
        cost += 5*max(0., xx-.71)
        if p.monitor.body or p.monitor.face or tilt > 25:
            if report:
                break
            return 90 + 2.1*(ticks-j) + .6*cost + .42*peak + 10*abs(vel) + 25*max(0., xx-.69)
    if report:
        from step_assist import supported
        both = supported(p, (np.array([1., 0.]), -4.82, .20)) and xx < .8
        passed = (both and not p.monitor.body and not p.monitor.face and peak <= 25
                  and tilt < 4 and abs(vel) < .05)
        return dict(case=i, passed=bool(passed), both_supported=bool(both),
                    body=p.monitor.body, face=p.monitor.face, peak_deg=round(peak, 3),
                    final_deg=round(tilt, 3), final_vx=round(vel, 4),
                    peak_edge_m=round(pos, 4), final_edge_m=round(xx, 4))
    return cost + .65*peak + .62*tilt + 12*abs(vel) + 50*max(0., pos-.62) + 32*abs(xx-.47)


def score(job):
    x, indices, ticks = job
    vals = [trial(x, i, ticks) for i in indices]
    return np.mean(vals) + .55*max(vals)


def check_trial(i):
    return trial(_load(), i, 120, report=True)


def search(a):
    if BANK.exists():
        with np.load(BANK) as temp:
            data = list(zip(*(temp[k] for k in temp.files)))
    else:
        from tune_pair import capture
        with ProcessPoolExecutor(max_workers=5) as pool:
            data = [st for st in pool.map(capture, range(36)) if st]
    with ProcessPoolExecutor(max_workers=5, initializer=init, initargs=(data,)) as pool:
        if a.check:
            rows = list(pool.map(check_trial, range(len(data))))
            result = dict(split=SPLIT, seconds_after_split=2.4, tested=len(rows),
                          passed=sum(r['passed'] for r in rows), cases=rows)
            (ROOT/'results/first_shelf_report.json').write_text(json.dumps(result, indent=2)+'\n')
            print(result['passed'], '/', result['tested'], 'saved landing states passed')
            return
        # CEM refines a separate candidate. It cannot replace the deployed profile.
        rng = np.random.default_rng(a.seed)
        center = _load()
        sd = np.r_[np.tile([.19, .1, 7.], 3), [.035, .62]] * a.sigma
        low = np.r_[np.tile([-.95, -.79, -8.], 3), [.22, -2.]]
        hi = np.r_[np.tile([.7, .18, 50.], 3), [.34, 1.9]]
        floor = sd*.055
        for k in range(a.iters):
            pts = np.clip(center + sd*rng.normal(size=(a.pop, len(sd))), low, hi)
            pts[0] = center
            if k:
                pts[1:4] = elite[:3]
            group = [0, *rng.choice(range(1, len(data)), 3, replace=False)]
            if k == a.iters-1:
                group = range(len(data))
            scores = np.array(list(pool.map(score, [(x, group, 75) for x in pts])))
            elite = pts[scores.argsort()[:max(5, a.pop//5)]]
            center = .15*center + .85*elite.mean(0)
            sd = np.maximum(floor, .42*sd + .58*elite.std(0))
            print(k, round(scores.min(), 2), round(np.median(scores), 2), flush=True)
            result = dict(split=SPLIT, params=elite[0].tolist(), score=scores.min(), iteration=k)
            (ROOT/'results/first_shelf_candidate.json').write_text(json.dumps(result, indent=2)+'\n')


if __name__ == '__main__':
    import argparse
    cli = argparse.ArgumentParser()
    cli.add_argument('--seed', type=int, default=816)
    cli.add_argument('--sigma', type=float, default=.22)
    cli.add_argument('--iters', type=int, default=16)
    cli.add_argument('--pop', type=int, default=24)
    cli.add_argument('--check', action='store_true')
    search(cli.parse_args())
