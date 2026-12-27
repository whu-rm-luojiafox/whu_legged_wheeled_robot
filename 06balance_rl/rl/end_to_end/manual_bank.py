"""Collect physically approached launch states. No runtime playback."""
from concurrent.futures import ProcessPoolExecutor
import hashlib
import numpy as np
from manual_prior import *
from live_control import Live
from drive import selected

def sample(i):
    rng=np.random.default_rng(39631+i)
    mode=[REST,RAMP,CRUISE,CRUISE,RAMP,CRUISE][i%6]
    s=Live('1',seed=i+3260,friction=float(rng.uniform(.87,1.11)))
    p=s.p
    p.m.actuator_biasprm[6:8,0]=rng.uniform(97,103)
    # Start with a short rest before applying the actual keyboard acceleration.
    for _ in range(int(rng.integers(40,72))):s.tick()
    goal=0.
    if mode!=REST:
        goal=2. if rng.random()<.5 else 2.2
        s.key('W')
        if goal>2:s.key('SHIFT')
        ticks=int(rng.integers(23,int(goal/.03))) if mode==RAMP else int(rng.integers(120,175))
        for _ in range(ticks):s.tick()
    v=s.op.speed
    prior=reference(mode,v)
    return dict(mode=mode,speed=v,goal=goal,prior=prior,last=s.last_u.copy(),
                q=p.d.qpos.copy(),v=p.d.qvel.copy(),
                offset=p.d.qpos[0]-max(p.d.xpos[p.wheels,0])-.068)

if __name__=='__main__':
    dest=ROOT/'runs/manual_bank_v3.npz'
    if dest.exists():raise FileExistsError(dest)
    with ProcessPoolExecutor(max_workers=5) as pool:rows=list(pool.map(sample,range(120)))
    np.savez(dest,drive_hash=hashlib.sha256(selected().read_bytes()).hexdigest(),
             **{k:np.stack([r[k] for r in rows]) for k in rows[0]})
    print('Saved',len(rows),dest)
