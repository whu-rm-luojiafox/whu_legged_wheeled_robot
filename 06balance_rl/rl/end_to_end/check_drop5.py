"""Blind descent at the red deck, 1.2s follow-up. No key 7 and no state resets."""
import json,sys
from drive import ROOT
from concurrent.futures import ProcessPoolExecutor
from manual_live import ManualLive
from live_control import SPAWNS
from unittest.mock import patch
from check_manual_routes import speed
from drive import R
import numpy as np
import mujoco as mj
from rmuc2027.field import level
def fieldtest(case):
    version,h,angle,seed=case
    y0=6.72 if angle in (-12,7) else 7.20
    from manual_v5 import ManualV5
    cls=ManualV5 if version==5 else ManualLive
    a=np.deg2rad(angle)
    x0=5.77-(y0-5.405)*np.tan(a)
    with patch.dict(SPAWNS,{'F':(x0,y0,-np.pi/2+a)}):
        s=cls('F',seed=seed)
    p=s.p
    s.op.length=h
    for _ in range(115):s.tick()
    assert s.phase=='DRIVE' and not s.guard, (case,"unstable spawn")
    s.key('W')
    edge=None
    tilt=0
    ps=set()
    ever=False
    first_hit=None
    tbegin=None
    for i in range(240):
        s.tick()
        ps.add(s.phase)
        ever|=s.guard
        if first_hit is None and s.footing.frame_run:first_hit=i
        if edge is None and p.d.qpos[1]<=5.405:
            edge=[round(speed(p),2),np.round(p.d.qpos[:2],2).tolist(),round(s.op.height,3)]
            tbegin=i
        if edge:
            tilt=max(tilt,p.tilt())
            if i>=tbegin+60:break
    assert edge is not None and not s.button.count,(case,"approach failed")
    return dict(version=version,h=h,yaw=angle,seed=seed,edge=edge,peak=round(tilt,3),end=round(p.tilt(),3),
                guard=ever,part=s.footing.name,body=first_hit is not None,hit_tick=first_hit,edge_tick=tbegin,
                final_xy=p.d.qpos[:2].round(3).tolist(),triggers=getattr(s,'drop_count',0),
                phase=s.phase,final_speed=round(speed(p),3))

if __name__=='__main__':
    extra='--extra' in sys.argv
    seeds=(62117,62118,62119,62120) if extra else (31,38619,38620)
    angles=(-12,7) if extra else (0,12)
    with ProcessPoolExecutor(3) as pool:
        rows=list(pool.map(fieldtest,[(v,h,a,k) for v in (4,5) for a in angles for h in (.18,.22,.28) for k in seeds]))
    for v in (4,5):
        for a in angles:
            g=[r for r in rows if r['version']==v and r['yaw']==a]
            print(v,a,len(g),{k:sum(r[k] for r in g) for k in ('body','guard','triggers')},[r['peak'] for r in g])
    (ROOT/'results'/('drop5_extra.json' if extra else 'drop5_native.json')).write_text(json.dumps(rows,indent=1))
