"""Simulation-only fit of bounded restart targets for two fallen poses.

Called immediately after the original enable() selects its path. Only the
RISE / RIGHTING targets change. Activation, abort and OFF stay with ManualV5.
"""
import json
from functools import lru_cache
from hashlib import sha256
import numpy as np
from drive import ROOT
from recovery_search import interpolate


FIT = ROOT / 'runs/rearm62/rolling.json'
SIDE = ROOT / 'runs/rearm62/side.json'
LIMIT = np.array([[.5, .28, 12.], [.45, .3, 12.], [.25, .15, 6.]])
PRIOR = np.array([[.95, -.57, 7.], [.53, -.91, 6.], [.3325, -.5875, 3.]])


def eligible(s):
    if s.phase != 'RISE' or s.kind != 'normal' or not s.op.enabled or s.guard or s.index:
        return False
    p = s.p
    x, y, z = p.d.xmat[p.base, 6:9]
    wheels = p.d.qvel[p.qv[1::3]]
    return bool(x > .16 and z > .86 and abs(y) < .10 and min(wheels) > 16.)


def apply(s, delta):
    if not eligible(s):
        return False
    delta = np.asarray(delta, float)
    if delta.shape != LIMIT.shape or not np.isfinite(delta).all() or (abs(delta)>LIMIT).any():
        raise ValueError('Invalid bounded RISE correction')
    s.path = interpolate(s.p, PRIOR + delta, [16, 16, 10])
    return True


@lru_cache(None)
def parameters():
    data = FIT.read_bytes()
    if sha256(data).hexdigest() != 'bb38ec94a22d2fbc7eb020c5a0dd7510ebd2ec1d31c85c487a843d21cdd3ee31':
        raise ValueError('Unverified rolling restart policy')
    return json.loads(data)['delta']


@lru_cache(None)
def side_parameters():
    data = SIDE.read_bytes()
    if sha256(data).hexdigest() != 'edae3622068b0b4be253c94b82e864efbf41833f81d9ace50a7e03bede8ae41b':
        raise ValueError('Unverified side restart policy')
    params = json.loads(data)[0]['params']
    bounds = [(-2.55,-1.55),(-.55,.55),(-.10,.235),(-6.,6.),(5,14),(32,49)]
    if len(params)!=6 or not all(a<=x<=b for x,(a,b) in zip(params,bounds)):
        raise ValueError('Invalid rolling side parameters')
    return params


def negative_side(s):
    if (s.phase!='RIGHTING' or s.kind!='right' or s.guard or not s.op.enabled
            or s.index or s.recheck is None):
        return False
    p = s.p
    x,y,z = p.d.xmat[p.base,6:]
    hips = p.d.qpos[p.qp].reshape(2,3)[:,[0,2]]
    # The shallower band (-.65 <= z < -.55) increased peak body loading
    # on two validation replays. Keep the original maneuver there.
    return bool(-.2<x<.28 and -.85<y<-.60 and -.83<z<-.65
                and np.all(abs(hips[:,0]-hips[:,1]-.48)<.10)
                and np.all(abs(hips.mean(axis=1)+1.9)<.65)
                and np.linalg.norm(p.d.sensor('chassis_gyro').data)<4.)


def rearm(s):
    """Optional driver hook, after the normal enable() selected a recovery path."""
    if eligible(s):
        return apply(s, parameters())
    if negative_side(s):
        from righting5 import _suffix
        from tipped_recovery import POINTS, PERIODS
        c, asym, width, wheel, hold, sweep = side_parameters()
        points = [[c,width,wheel,asym,0.]] + list(POINTS[:4]) + _suffix()
        s.path = interpolate(s.p, points, [hold, sweep]+list(PERIODS[1:]))
        s.recheck = len(s.path)+64
        s.message('Simulation only   |   side recovery on front support')
        return True
    return False
