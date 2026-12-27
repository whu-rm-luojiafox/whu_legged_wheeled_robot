"""Physically settled training snapshots on a synthetic incline and flat surface."""
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
import math,hashlib
import numpy as np
import mujoco as mj
import arena
from manual_live import ManualLive
from manual_prior import REST
from drive import ROOT,selected
SLOPE=math.radians(1.5)
DECK=0.55
def incline(xml):
    floor=xml.find("worldbody/geom[@name='floor']")
    floor.set('quat',f'{math.cos(SLOPE/2)} {math.sin(SLOPE/2)} 0 0')
    return xml

def sample(i):
    rng=np.random.default_rng(95310+i)
    old=arena.chassis.model_xml
    flat=(i%4==0)
    yaw=rng.uniform(-np.pi,np.pi)
    with patch.object(arena.chassis,'model_xml',lambda x:old(x) if flat else incline(old(x))):
        s=ManualLive('1',seed=1312+i,friction=rng.uniform(.89,1.1),use_feedback=False)
    p=s.p
    p.m.actuator_biasprm[6:8,0]=rng.uniform(97,103)
    mj.mju_mulQuat(p.d.qpos[3:7],np.array([math.cos(yaw/2),0.,0.,math.sin(yaw/2)]),p.d.qpos[3:7].copy())
    p.d.qpos[2]+=.014
    mj.mj_forward(p.m,p.d)
    low=i%3!=0
    if low:s.op.length=rng.uniform(.17,.195)
    for _ in range(int(rng.integers(62,117))):s.tick()
    s.key('7')
    s.key('7',False)
    s.op.length=.22
    for _ in range(140):
        if s.phase=='PRELOAD' and s.launch_mode()==REST:break
        if s.phase!='PRELOAD':return None
        s.tick()
    else:return None
    q=p.d.qpos.copy()
    if flat:q[:3]+=[0.,8.,DECK]
    return dict(q=q,v=p.d.qvel.copy(),last=s.last_u.copy(),flat=flat,low=low,gyro=p.d.sensor('chassis_gyro').data.copy())
if __name__=='__main__':
    dest=ROOT/'runs/incline_starts.npz'
    if dest.exists():raise FileExistsError(dest)
    with ProcessPoolExecutor(max_workers=4) as pool:
        rows=[row for row in pool.map(sample,range(256)) if row]
    print(len(rows),'flat',sum(r['flat'] for r in rows),'low',sum(r['low'] for r in rows))
    if len(rows)<100:raise RuntimeError('Insufficient matched states')
    np.savez(dest,drive_hash=hashlib.sha256(selected().read_bytes()).hexdigest(),
             **{k:np.stack([r[k] for r in rows]) for k in rows[0]})
