"""CPU-only cross-entropy path search from continuous keyboard replays."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from copy import copy, deepcopy
from functools import lru_cache
import json
from weakref import proxy

import numpy as np
from check_rearm61 import CASES, DRIVE, tap
from drive import ROOT
from explore61 import Preview61
from motor_limits import Envelope
from rearm62 import LIMIT, apply, eligible


FOLDER = ROOT/'runs/rearm62'
FAILURES = [10, 13, 17]


@lru_cache(None)
def source(case, shift=0):
    """At the last passive tick before enable(), no positional modifications."""
    course, seed, wait, fast, hold = CASES[case]
    s = Preview61().controller(course, seed)
    for j in range(-wait, DRIVE + shift):
        if hold and j == -wait:
            s.key('X')
        if hold and j == hold-wait:
            s.key('X', False)
        if j == 0:
            if fast:
                s.key('SHIFT')
            s.key('W')
        s.tick()
    s.key('W', False)
    if fast:
        s.key('SHIFT', False)
    tap(s, 'A')
    tap(s, 'R')
    for _ in range(28):
        s.tick()
    tap(s, 'R')
    while s.phase == 'SETTLING' and s.off_ticks < s.settle_ticks:
        s.tick()
    assert s.phase == 'SETTLING'
    return s


def branch(model):
    """Independent MuJoCo state for each optimizer rollout, no mid-run reset."""
    s = copy(model)
    p = s.p = copy(model.p)
    p.d = copy(model.p.d)
    p.envelope = Envelope(p, p.motors)
    s.footing = p.footing = deepcopy(model.footing)
    s.op = copy(model.op)
    s.op.held = set()
    s.driver = copy(model.driver)
    s.driver.owner = proxy(s)
    s.driver.obs = model.driver.obs.copy()
    s.driver.frames = s.driver.obs[:-3].reshape(5,25)
    s.button = deepcopy(model.button)
    s.support = deepcopy(model.support)
    s.recent_imu = []
    s.enable()
    return s


def evaluate(s, delta):
    assert apply(s, delta)
    p = s.p
    peak, travel = 0., 0.
    stop = len(s.path)
    tail = []
    for k in range(stop + 46):
        s.tick()
        q = p.d.qvel[p.qv][[0,2,3,5]]
        travel += .02*np.abs(q).mean()
        peak = max(peak, np.linalg.norm(p.d.sensor('chassis_gyro').data))
        if k == stop-1:
            release = p.tilt()
        if k >= stop:
            tail.append(p.tilt())
            if s.phase == 'OFF' or s.guard:
                break
    ok = s.phase == 'DRIVE' and not s.guard
    return (float(np.mean(tail[-10:])) + (0 if ok else 20) + .14*release
            + .0007*s.footing.worst + .32*peak + .3*travel + 5*(s.footing.frame_run>0))


def cost(delta):
    scores = [evaluate(branch(source(i)), delta) for i in FAILURES[1:]]
    return float(np.mean(scores) + .25*max(scores) + .6*np.mean(abs(delta/LIMIT)))


def train(args):
    FOLDER.mkdir(exist_ok=True)
    out = FOLDER / (args.tag + '.json')
    if out.exists():
        raise FileExistsError(out)
    rng = np.random.default_rng(6210)
    mean, sigma = np.zeros_like(LIMIT), LIMIT*.63
    best, history = None, []
    with ProcessPoolExecutor(3) as pool:
        for epoch in range(args.epochs):
            samples = np.clip(rng.normal(mean, sigma, (args.pop,3,3)), -LIMIT, LIMIT)
            samples[0] = mean
            scores = np.array(list(pool.map(cost, samples)))
            order = scores.argsort()
            elite = samples[order[:max(3,args.pop//5)]]
            if best is None or scores[order[0]] < best['cost']:
                best = dict(epoch=epoch, cost=float(scores[order[0]]), delta=elite[0].tolist())
            history.append(dict(epoch=epoch, median=float(np.median(scores)),
                                top=float(scores[order[0]]), delta=elite[0].tolist()))
            mean = .8*elite.mean(0) + .2*mean
            sigma = np.maximum(.07*LIMIT, .72*elite.std(0)+.28*sigma)
            print(epoch, 'median', np.median(scores), 'best', best, flush=True)
    with out.open('x', encoding='utf8') as f:
        json.dump(dict(**best, history=history, training=FAILURES[1:], seed=6210,
                       pop=args.pop, epochs=args.epochs), f, indent=2, allow_nan=False)


if __name__ == '__main__':
    cli = argparse.ArgumentParser()
    cli.add_argument('--tag', default='rolling')
    cli.add_argument('--epochs', type=int, default=7)
    cli.add_argument('--pop', type=int, default=15)
    args = cli.parse_args()
    if not args.tag.replace('_','').isalnum() or args.pop < 3 or args.epochs < 1:
        cli.error('Use an alphanumeric tag, at least 3 samples and a positive epoch count')
    train(args)
