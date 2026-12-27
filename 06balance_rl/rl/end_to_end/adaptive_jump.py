"""Closed-loop preload followed by short CEM-optimized motor commands."""
import json
from functools import lru_cache

import numpy as np
from skills import OUT, OUTPUT

ROOT = OUT/'adaptive'
MODEL = (OUTPUT/'preview.txt').read_text().strip()
RADIUS = .068
STEP_FILE = {'9':'rise20b', '8':'rise10b', '0':'rise6'}


def preload(height, stair, high=False):
    # At the lower stop there is no further travel to preload.
    down = 14 if stair else max(4, int(np.ceil((height-.17)/.012)))
    extension = 16 if stair else 8
    return np.concatenate((np.linspace(height,.17,down+1)[1:],np.full(4,.17),
                           np.linspace(.17,.322 if stair else .25,extension+1)[1:],
                           np.full(6 if high else 0,.32)))


def prepare(op,initial,heights,i,moving,stair):
    if stair and i==8:
        # Feed forward the wheel angle error of the moving PPO at a short leg.
        op.ref=op.wheel_angle+4.55-10*(initial-.17)
    if not stair and i==len(heights)-12:
        op.ref=op.wheel_angle+(4.4 if moving else 0.)
    op.height=op.length=float(heights[i])
    return op.tick()


def expand(points,durations):
    return np.repeat([[c+h,w,c-h]*2 for c,h,w in points],durations,axis=0)


@lru_cache(None)
def impulse(profile):
    folder=OUT/'drive' if profile.startswith('drive_') else ROOT
    spec=json.loads((folder/(profile.removeprefix('drive_')+'.json')).read_text())
    if spec['model']!=MODEL:
        raise ValueError('Jump and preview policies do not match')
    return expand(spec['params'],spec['durations'])
