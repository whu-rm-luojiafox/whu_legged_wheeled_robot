"""Regression for 06 drive/steps, flat jumping and the separate recovery skills."""
import json
import itertools
import numpy as np
from live_control import Live, OUT

def moving(speed, height, delay, seed, mu):
    s = Live(seed=seed,friction=mu)
    s.op.length=height
    s.key('W')
    if speed>2:s.key('SHIFT')
    for _ in range(delay):s.tick()
    s.key('7')
    s.key('7',False)
    peak=0.
    touch=False
    for i in range(192):
        if i==65:s.key('W',False)
        s.tick()
        peak=max(peak,s.p.tilt())
        touch=touch or s.p.other_contact() or s.footing.impact
    ok=s.phase=='DRIVE' and s.peak>=.20 and s.p.tilt()<6 and peak<25 and not touch
    return dict(speed=speed,height=height,delay=delay,seed=seed,mu=mu,
                rise=float(s.peak),max_tilt=float(peak),touch=bool(touch),
                final_tilt=float(s.p.tilt()),ok=bool(ok))

def skills():
    for k in '23456':
        s=Live(k)
        for _ in range(90):s.tick()
        s.key('R')
        for _ in range(260):s.tick()
        yield dict(course=k,phase=s.phase,final_tilt=float(s.p.tilt()),ok=s.phase=='DRIVE' and bool(s.p.tilt()<6.))
    for k in '089J':
        s=Live(k)
        s.key('W')
        for _ in range(230):
            if s.ready:break
            s.tick()
        assert s.jump_time is None
        s.key('7')
        s.key('7',False)
        for i in range(240):
            if (k=='J' and s.phase=='PRELOAD' and not s.release_requested) or (k!='J' and i==96):
                s.key('W',False)
            s.tick()
        yield dict(course=k,phase=s.phase,final_tilt=float(s.p.tilt()),top=int(s.top_ticks),ok=bool(s.top_ticks>=25 and s.p.monitor.ok and not s.p.monitor.body and not s.p.monitor.face))

if __name__=='__main__':
    results=list(skills())
    print(results,flush=True)
    rows=[]
    for v,h in itertools.product([2.,2.2],[.17,.22,.28,.34]):
        group = [moving(v,h,d,seed,mu) for d,seed,mu in ((95,31,1.),(175,31,1.),(240,35,1.),(140,22,.8),(200,37,1.1),(78,76,.94),(130,96,.77),(185,80,1.14))]
        print(v,h,sum(r['ok'] for r in group),[round(r['max_tilt']) for r in group],flush=True)
        rows.extend(group)
    (OUT/'maneuvers_step.json').write_text(json.dumps(dict(reference=results,moving=rows),indent=2))
    if not all(r['ok'] for r in results+rows):raise SystemExit('Incomplete skill coverage. See maneuvers_step.json')
