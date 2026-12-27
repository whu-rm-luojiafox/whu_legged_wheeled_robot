"""Reconstruct the two return runs logged after driving beyond the training step.
The yaw and starting pose are inferred, never replayed into a moving plant.
"""
import json
import numpy as np
import mujoco as mj
from live_control import Live
from jump_terrain import survey
from drive import ROOT

def run(tag,n,xy,deg):
    keys=json.loads((ROOT/f'results/jump_{tag}.json').read_text())
    index=next(i for i,r in enumerate(keys) if '+7' in r['keys'])
    s=Live('9')
    p=s.p
    angle=np.radians(deg)
    p.d.qpos[:2]=xy
    mj.mju_mulQuat(p.d.qpos[3:7],np.array([np.cos(angle/2),0.,0.,np.sin(angle/2)]),p.d.qpos[3:7].copy())
    mj.mj_forward(p.m,p.d)
    for _ in range(60):s.tick()
    s.key('W')
    for _ in range(n):s.tick()
    r=survey(p)
    result=dict(tag=tag,key_gap=r.gap,old_gap=keys[index]['gap'],original_speed=keys[index]['vx'])
    peak=0.
    hit=False
    for i in range(200):
        if index+i<len(keys):
            events=keys[index+i]['keys']
            if '+R' in events:break
            for key in events:s.key(key[1:],key[0]=='+')
        s.tick()
        if not i:
            result.update(speed=float(p.d.qvel[:2]@p.d.xmat[p.base,[0,3]]),offset_mm=round(1000*np.linalg.norm(
                p.d.qpos[:2]-keys[index]['xyz'][:2]),2))
        peak=max(peak,p.tilt())
        hit|=s.footing.impact
    a=p.monitor
    result.update(event=s.event,peak=peak,final=p.tilt(),body=bool(hit),hops=s.button.count,
                  face=bool(a and a.face),ok=bool(a and s.event=='TOP' and a.ok and not hit and
                  not a.face and not a.body and s.button.count==1 and p.tilt()<6 and peak<20))
    return result

if __name__=='__main__':
    rows=[run('1751',83,(13.107,-.293),177.3),run('1752',61,(12.132,.071),179.35)]
    print(rows)
    (ROOT/'results/return_runs.json').write_text(json.dumps(rows,indent=2))
