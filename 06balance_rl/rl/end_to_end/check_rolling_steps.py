"""Physical keyboard regression: no calling start_step, pose changes or forced triggers."""
from concurrent.futures import ProcessPoolExecutor
from drive import ROOT
import json
import numpy as np
from live_control import Live,SPAWNS

def run(c):
    route,shift,delay,keys=c
    scene='F' if route=='F-road' else route
    old=SPAWNS['F']
    if route=='F-road':SPAWNS['F']=(5.77,.20,np.pi/2)
    try:s=Live(scene)
    finally:SPAWNS['F']=old
    p=s.p
    s.key('W')
    if shift:s.key('SHIFT')
    speed=2.2 if shift else 2.
    for _ in range(210):
        gap=(5.405-max(p.d.xpos[p.wheels,1])-.068 if route=='F-road' else s.gap)
        if gap<=delay*speed:break
        s.tick()
    if keys=='stop_first':s.key('W',False)
    if keys=='coast':
        s.key('W',False)
        for _ in range(2):s.tick()
    at=p.d.time
    before=p.d.qpos.copy()
    v=float(p.d.qvel[:2]@p.d.xmat[p.base,[0,3]])
    s.key('7')
    s.key('7',False)
    if keys=='stop_after':s.key('W',False)
    assert np.array_equal(before,p.d.qpos)
    tilt=0.
    touch=False
    loaded=False
    for i in range(205):
        if keys=='drive' and (s.phase=='PRELOAD' or (s.phase=='JUMP' and s.index==6)):
            s.key('W',False)
        s.tick()
        tilt=max(tilt,p.tilt())
        touch|=s.footing.impact
        loaded|=s.footing.touch is not None
        if tilt>30 or s.event in ('UNSTABLE','REJECTED','CANCELLED','TOO_LATE'):break
    m=p.monitor
    ok=bool(s.button.count==1 and s.event=='TOP' and s.lift_time is not None and loaded
            and m and m.ok and not (touch or m.face or m.body) and tilt<25 and p.tilt()<6 and s.top_ticks>=20)
    return dict(route=route,shift=shift,requested_s=delay,keys=keys,actual=round(v,3),trigger=s.key_gap,launch=s.last_gap,
                lift_ms=round(1000*(s.lift_time-at)) if s.lift_time is not None else None,
                body=bool(touch),face=bool(m and m.face),peak=round(tilt,2),final=round(p.tilt(),2),event=s.event,ok=ok)

if __name__=='__main__':
    cases=[(route,shift,t,k) for route in ('0','8','9','J','F-road') for shift in (False,True)
           for t,k in [(.49,'drive'),(.34,'drive'),(.34,'stop_first'),(.34,'stop_after'),(.68,'drive')]]
    cases.extend(('9',shift,t,'coast') for shift in [False,True] for t in [.36,.38,.72])
    with ProcessPoolExecutor(max_workers=5) as pool:rows=list(pool.map(run,cases))
    (ROOT/'results/rolling_steps.json').write_text(json.dumps(rows,indent=2,allow_nan=False))
    print('STEP',sum(r['ok'] for r in rows),'of',len(rows))
    for r in rows:
        if not r['ok']:print(r)
    assert all(r['ok'] for r in rows)
