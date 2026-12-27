"""Terrain-blind launch references. Units and channels match the 06 drive contract."""
import json
import numpy as np
from functools import lru_cache
from drive import ROOT, R
from fit_quick import quick_prior
from rolling_jump import first, tail, landing

REST,RAMP,CRUISE=range(3)
LAUNCH=28
RECOVER=16
SEGMENTS=(LAUNCH+RECOVER)//2
HISTORY=5
WIDTH=10
NIN=SEGMENTS+HISTORY*WIDTH+4
# Corrections are symmetric swing, leg differential and wheel angular rate.
LIMITS=np.array([[.020,.023,1.1]]*6+[[.045,.050,2.1]]*8+
                [[.034,.036,1.5]]*6+[[.020,.022,1.0],[.010,.011,.5]],np.float32)

@lru_cache(None)
def coefficients():
    return json.loads((ROOT/'rl/step.json').read_text())['quick22']

def reference(mode,v):
    if mode==RAMP:
        return np.concatenate([first(None,v),tail(landing(),v)])[:LAUNCH].copy()
    return quick_prior(v,.22,coefficients()).copy()
