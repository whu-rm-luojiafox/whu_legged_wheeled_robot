"""Fit an encoder / IMU feedback law on collected launch states in native dynamics."""
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import json
import numpy as np
import mujoco as mj

from bank7 import ROOT, BANK, R
from explore7 import Preview7
from manual7 import Stroke
from pitch7 import features

@lru_cache(None)
def init():
    return Preview7(), dict(np.load(BANK))

def sample(idx):
    preview, b = init()
    s = preview.controller('1', int(b['seed'][idx]))
    s.pitch_feedback = False
    p = s.p
    # Initialize independent training worlds only. No state restore during execution.
    p.d.qpos[:], p.d.qvel[:] = b['q'][idx], b['v'][idx]
    p.d.qacc_warmstart[:] = 0.
    mj.mj_forward(p.m, p.d)
    s.driver.frames[:] = b['history'][idx]
    s.op.height, s.op.speed = b['height'][idx], b['speed'][idx]
    s.op.length = s.op.height
    if b['goal'][idx] > 0:
        s.key('W')
    if b['goal'][idx] > 2.1:
        s.key('SHIFT')
    s.last_u = b['last'][idx].copy()
    mode = int(b['mode'][idx])
    s.key('7')
    s.key('7',False)
    s.custom_mode = lambda:mode
    if abs(s.op.height-.22)<.002:
        return None
    post = []
    base = Stroke.target
    for delta in (0.,1.5,-1.5):
        if post:
            p.d.qpos[:], p.d.qvel[:] = q, v
            p.d.qacc_warmstart[:] = warm
            mj.mj_forward(p.m,p.d)
            s.index = 4
            s.stroke.k = s.stroke.prefix+4
            s.stroke.hist[:] = hist
            s.residual.hist[:] = res
            s.last_u = u.copy()
        else:
            while s.index<4:
                s.tick()
                if not s.motion: return None
            x = features(s)
            q, v, warm = p.d.qpos.copy(),p.d.qvel.copy(),p.d.qacc_warmstart.copy()
            hist, res, u = s.stroke.hist.copy(),s.residual.hist.copy(),s.last_u.copy()
        def cmd(c):
            out=base(s.stroke,c)
            out[1::3]+=delta
            return out
        s.stroke.target=cmd
        while s.index<12:
            s.tick()
        post.append([p.d.xmat[p.base,6], p.d.qvel[4], p.d.qvel[2]])
    return mode,x,np.array(post),b['target'][idx,11,[1,4,3]]

if __name__=='__main__':
    with ProcessPoolExecutor(5) as pool:
        rows = [r for r in pool.map(sample,range(len(np.load(BANK)['q']))) if r]
    with (ROOT/'runs/pitch7_samples.npz').open('xb') as f:
        np.savez(f, **dict(zip(('mode','x','post','goal'),map(np.stack,zip(*rows)))))
    for m in range(3):
        x,p,y = map(np.stack, zip(*[r[1:] for r in rows if r[0]==m]))
        print(m, len(p),'median',np.median(p[:,0],0),'sensitivity',np.quantile((p[:,1]-p[:,2])/3,[.1,.5,.9],axis=0))
