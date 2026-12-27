"""Offline sweep of the existing launch policy at different edges."""
from concurrent.futures import ProcessPoolExecutor
from drive import ROOT
from live_control import Live
import json

def sample(case):
    k,v,ratio,seed,mu,gas=case
    s=Live(k,seed,friction=mu)
    s.p.m.actuator_biasprm[6:8,0]=gas
    s.key('W')
    if v>2:s.key('SHIFT')
    for _ in range(209):
        if s.gap<=v*ratio:break
        s.tick()
    gap=s.gap
    s.quick=True
    s.start_step()
    mx=0.
    for i in range(146):
        if i==8:s.key('W',False)
        s.tick()
        mx=max(mx,s.p.tilt())
        if s.footing.impact or mx>25:break
    ok=s.p.monitor.ok and not s.p.monitor.face and not s.footing.impact and s.p.on_top() and mx<25 and s.p.tilt()<6
    return dict(k=k,v=v,ratio=ratio,gap=gap,tilt=mx,body=s.footing.impact,face=s.p.monitor.face,ok=bool(ok))

if __name__=='__main__':
    cases=[(k,v,r,31,1.,100.) for k in '980' for v in (2.,2.2) for r in (.26,.28,.30,.32,.34,.36,.38,.40,.42)]
    with ProcessPoolExecutor(max_workers=5) as pool:
        rows=list(pool.map(sample,cases))
    for k in '980':
        for v in (2.,2.2):print(k,v,[(round(r['gap'],2),r['ok'],r['body'],r['face']) for r in rows if r['k']==k and r['v']==v])
    (ROOT/'results/quick_limits.json').write_text(json.dumps(rows,indent=2))
