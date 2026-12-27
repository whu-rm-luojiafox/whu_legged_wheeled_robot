"""A variable takeoff stroke, no height gate, no measured terrain inputs."""
from functools import lru_cache
import json
import numpy as np
from drive import ROOT, R
from manual_prior import REST, RAMP, CRUISE

FILE = ROOT/'runs/stroke7.json'
SPAN = 20
# The 20 ms motor targets are corrected by a bounded 50 Hz network.
SCALE = np.array([.036,.055,2.8],np.float32)
NIN = 5*10+SPAN+4


def length(h):
    # Additional time for the loaded stroke. Short postures push immediately.
    return 0 if h <= .225 else 6 if h <= .271 else 10


@lru_cache(None)
def library():
    return json.loads(FILE.read_bytes())


ACCEL=ROOT/'runs/accel7.json'
FAST=ROOT/'runs/fast7.json'


@lru_cache(None)
def compact_library():
    return json.loads(FAST.read_bytes())


@lru_cache(None)
def acceleration_library():
    return json.loads(ACCEL.read_bytes())


def stage(mode,h):
    if mode == RAMP and h > .225:
        return 6 if h<=.262 else 10 if h<.31 else 14
    return length(h)


def planned(mode,h,speed,accelerating=False,compact=False):
    n=length(h)
    source=library()
    if accelerating and mode==RAMP and h>.225:
        n=stage(mode,h)
        source=[r for r in acceleration_library() if r['err']<1.]
    if compact and mode==CRUISE and speed>2.1 and h<=.2105:
        n=2
        source=compact_library()
    grid=[r for r in source if r['mode']==mode and r['n']==n]
    if len(grid)<2:raise ValueError('Missing usable launch anchors')
    i=np.clip(np.searchsorted([r['height'] for r in grid],h),1,len(grid)-1)
    lo,hi=grid[i-1],grid[i]
    f=np.clip((h-lo['height'])/(hi['height']-lo['height']),0.,1.)
    plan=np.array(lo['targets'])*(1.-f)+np.array(hi['targets'])*f
    plan[:,1]+=(speed-lo['speed'])/R
    return np.tile(plan,2)


def history(frames,speed):
    q=(frames[:,6:8]+frames[:,8:10])*.5
    v=(frames[:,10:13]+frames[:,13:16])*.5
    return np.column_stack((frames[:,3]*7,frames[:,1]*.4,q,v[:,0]*.09,v[:,2]*.09,
                            (v[:,1]*R-speed)*.7,frames[:,5]*3,frames[:,0]*.35,
                            frames[:,2]*.35)).astype(np.float32)
