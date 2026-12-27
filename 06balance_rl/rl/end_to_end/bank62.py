"""Collect unrepaired pre-touchdown states from normal V6.1 commands."""
import json,hashlib
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from drive import ROOT
from explore61 import Preview61
from manual_prior import RAMP
from incident61 import restore, LOG

def snapshot(s,origin):
    p=s.p
    d=p.d
    x=float(d.xpos[p.wheels,0].mean())
    q=d.qpos.copy()
    q[0]-=x
    q[1]=0.
    if origin:
        # The recorded car is already on the lower deck. The top deck is
        # about 0.33 m above the arena origin. Retain orientation and rates.
        q[2]-=.13
    return dict(q=q,v=d.qvel.copy(),prev=s.last_u.copy(),speed=s.jump_speed,mode=s.mode,
                hist=s.residual.hist.copy(),plan=s.targets[18:28].copy(),
                fcase=float(origin),air=float(s.support.airborne),old_x=x)

def collect(i):
    rng=np.random.default_rng(78621+i)
    view=Preview61()
    if i==0:
        s,rows=restore(view.model)
        for row in rows[:18]:
            for e in row['keys']:s.key(e[1:],e[0]=='+')
            s.tick()
    else:
        s=view.controller('1',78621+i)
        s.p.m.geom_friction[:,0]=rng.uniform(.80,1.14)
        s.p.m.actuator_biasprm[6:8,0]=rng.uniform(94.,106.)
        for _ in range(int(rng.integers(56,103))):s.tick()
        s.key('W')
        if i>84 and i%2:s.key('SHIFT')
        ticks=int(rng.integers(28,65) if i<=84 else rng.integers(85,145))
        for _ in range(ticks):s.tick()
        s.key('7')
        for j in range(48):
            if j==1:s.key('7',False)
            s.tick()
            if s.phase=='JUMP' and s.index==18:break
    if s.phase!='JUMP' or s.index!=18 or s.guard:return
    return snapshot(s,i==0)

if __name__=='__main__':
    path=ROOT/'runs/landing62_mixed.npz'
    if path.exists():raise FileExistsError(path)
    with ProcessPoolExecutor(3) as pool:
        states=[r for r in pool.map(collect,range(133)) if r]
    assert states[0]['fcase'] and len(states)>14
    np.savez_compressed(path,**{k:np.stack([r[k] for r in states]) for k in states[0]},
        source=np.array(hashlib.sha256(LOG.read_bytes()).hexdigest()),
        drive=np.array(hashlib.sha256(Preview61().model.read_bytes()).hexdigest()))
    print(path,len(states),min(r['speed'] for r in states),max(r['speed'] for r in states))
