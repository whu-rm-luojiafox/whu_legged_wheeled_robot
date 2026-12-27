"""Replay late operator presses through Live rather than bypassing its state machine."""
from concurrent.futures import ProcessPoolExecutor
from drive import ROOT
from live_control import Live
import json,itertools

def case(args):
    v,t,mu,gas,seed=args
    s=Live('9',seed,friction=mu)
    p=s.p
    p.m.actuator_biasprm[6:8,0]=gas
    s.key('W')
    if v>2:s.key('SHIFT')
    for _ in range(230):
        if s.gap<=t*v:break
        s.tick()
    key=p.d.time
    s.key('7')
    s.key('7',False)
    lift=travel=None
    peak=0.
    for i in range(230):
        if s.phase=='JUMP' and s.index==8:s.key('W',False)
        s.tick()
        if s.jump_time is not None:
            if lift is None and s.wheel_bottom>.005:
                lift=round(p.d.time-key,3)
                travel=round(s.last_gap-s.gap,4)
            peak=max(peak,p.tilt())
            if p.d.time-s.jump_time>4:break
        elif i>20:break
    a=p.monitor
    ok=bool(s.quick and a and a.ok and not a.body and not a.face and p.on_top() and peak<25 and p.tilt()<6)
    return dict(v=v,mu=mu,seed=seed,gas=gas,key=s.key_gap,start=s.last_gap,event=s.event,
                key_to_lift=lift,travel=travel,peak=peak,end=p.tilt(),ok=ok)

if __name__=='__main__':
    cases=list(itertools.product((2.,2.2),(.321,.34,.38,.49),(.89,1.07),(97,103),(1733,1824)))
    with ProcessPoolExecutor(max_workers=6) as pool:rows=list(pool.map(case,cases))
    print('quick',sum(x['ok'] for x in rows),'of',len(rows))
    (ROOT/'results/quick_keys.json').write_text(json.dumps(rows,indent=2,allow_nan=False))
