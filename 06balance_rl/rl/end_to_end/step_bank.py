"""Offline states at the end of a continuously simulated preload, never used by the viewer."""
from pathlib import Path
import numpy as np
from live_control import Live
from drive import ROOT, selected
import hashlib

def collect(dest,n=96):
    rng=np.random.default_rng(1807)
    data=[]
    for i in range(n):
        speed = 2.2 if i%2 else 2.
        height = float(rng.choice([.17,.22,.28,.34])) if i%4 else rng.uniform(.17,.34)
        p=Live('1',seed=i+452,friction=rng.uniform(.80,1.1))
        p.p.m.actuator_biasprm[6:8,0]=rng.uniform(96,104)
        p.op.length=height
        p.key('W')
        if speed>2:p.key('SHIFT')
        for _ in range(int(rng.integers(116,214))):p.tick()
        # This bank is specifically for STEP's height-dependent preload.
        # The interactive flat 7 key can select a completely different prior.
        if not p.flat_ready():continue
        p.start_step()
        assert len(p.heights)>0 and p.phase=='PRELOAD'
        start=p.gap
        while p.index<len(p.heights):p.tick()
        data.append((p.p.d.qpos.copy(),p.p.d.qvel.copy(),p.op.speed,p.initial,
                     p.targets.copy(),p.last_u.copy(),start-p.gap,len(p.heights),
                     p.p.d.qpos[0]-max(p.p.d.xpos[p.p.wheels,0])-.068))
    arrays={k:np.stack(a) for k,a in zip(('q','v','speed','height','prior','last','dist','ticks','offset'),zip(*data))}
    np.savez(dest,**arrays,drive_hash=hashlib.sha256(selected().read_bytes()).hexdigest())
    print('bank',len(data),'of',n)
    print('distance minus assumed',np.percentile(arrays['dist']-arrays['speed']*arrays['ticks']*.02,[0,25,50,75,100]))
    print('offset',arrays['offset'].mean(),arrays['offset'].std())

if __name__=='__main__':
    collect(ROOT/'runs'/'step_bank.npz')
