"""Collect live H5 handoffs from synthetic decks; no game arena or test records."""
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import hashlib
import numpy as np
import mujoco as mj
from drive import ROOT,selected
from manual_live import ManualLive

def collect(i):
    rng=np.random.default_rng(15341+i)
    lane=i%3
    key=('8','9','9')[lane]
    s=ManualLive(key,seed=i+5124,edge=-4.,friction=rng.uniform(.86,1.10))
    p,d=s.p,s.p.d
    depth=(.10,.20,.20)[lane]
    yaw=rng.uniform(-.29,.29) if i%5 else 0.
    x=-rng.uniform(1.27,2.76)
    d.qpos[:3]=[x,-x*np.tan(yaw),d.qpos[2]+depth+.008]
    mj.mju_mulQuat(d.qpos[3:7],np.array([np.cos(yaw/2),0,0,np.sin(yaw/2)]),d.qpos[3:7].copy())
    mj.mj_forward(p.m,d)
    s.op.length=float(rng.uniform(.175,.294))
    if i%7==0:s.op.length=.22
    for _ in range(70):s.tick()
    s.key('W')
    fast=rng.random()<.25
    if fast:s.key('SHIFT')
    count=0
    for _ in range(162):
        s.tick()
        z=d.sensor('chassis_accel').data[2]
        count=count+1 if z<6.6 else 0
        if count>=3 or (count>=2 and z<2.75):
            if s.guard or abs(d.qpos[0])>.34:return
            a=s.driver
            return dict(q=d.qpos.copy(),v=d.qvel.copy(),prev=s.last_u.copy(),history=a.frames.copy(),
                        ref=a.ref,yaw_ref=a.heading,speed=a.speed,height=a.height,turn=a.turn,
                        goal=2.2 if fast else 2.,depth=depth)
if __name__=='__main__':
    out=ROOT/'runs/drop5_bank.npz'
    if out.exists():raise FileExistsError(out)
    with ProcessPoolExecutor(3) as pool:
        rows=[r for r in pool.map(collect,range(108)) if r is not None]
    print('Collected',len(rows))
    np.savez(out,drive_hash=hashlib.sha256(selected().read_bytes()).hexdigest(),
             **{k:np.stack([r[k] for r in rows]) for k in rows[0]})
