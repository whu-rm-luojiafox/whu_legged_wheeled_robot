"""T-hold regression with only clock-based keyboard inputs.

This harness never uses edge distance or the timing of actual takeoffs to
schedule key presses or releases. The surface observer is diagnostic only.
"""
from concurrent.futures import ProcessPoolExecutor
from collections import Counter
from unittest.mock import patch
import json
import numpy as np

from check_manual_routes import Case,ContactLog,speed
from drive import ROOT,DT,R
from manual_v5 import ManualV5


def check(job):
    ticks,seed=job
    rng=np.random.default_rng(seed)
    mu=float(rng.uniform(.90,1.10))
    gas=float(rng.uniform(97,103))
    wait=int(rng.integers(42,90))
    s=ManualV5('T',seed=seed,friction=mu)
    p=s.p
    p.m.actuator_biasprm[6:8,0]=gas
    for _ in range(wait):s.tick()
    s.key('W')
    for _ in range(ticks):s.tick()
    c=Case('T-keyboard','T',speed=2.,hops=2,drive_ticks=ticks)
    score=ContactLog(p,c,0,-4.82)
    distance=float(-4.82-max(p.d.xpos[p.wheels,0])-R)
    press_speed=float(speed(p))
    substep=p.substep
    def observe():
        substep()
        score.observe(p)
    starts=[]
    stances=[]
    recoveries=[]
    s.key('7')
    with patch.object(p,'substep',observe):
        for j in range(193):
            if j==33:
                s.key('7',False)
                s.key('W',False)
            previous=s.event
            observed=s.support.landed and not s.support.fault and s.support.airborne
            both=s.footing.loaded
            s.tick()
            if s.button.count>len(starts):
                starts.append(round(j*DT,4))
                if len(starts)>1:
                    stances.append(dict(observed=bool(observed),
                                        both_ms=round(1000*both*p.m.opt.timestep,3),
                                        request=bool(s.button.down and s.button.repeat)))
            if s.event=='BALANCED' and previous!=s.event:
                recoveries.append(round((j+1)*DT,4))
            if score.tilt>42:break
    row=score.result(p,0.)
    if len(starts)!=2:row['fail'].append('command_count')
    if len(starts)>=2 and (
            not stances[0]['observed'] or stances[0]['both_ms']<5.
            or not stances[0]['request'] or not score.arcs or score.arcs[0]['both_s'] is None
            or score.arcs[0]['both_s']>starts[1]-.010):
        row['fail'].append('premature')
    if not recoveries or s.event!='BALANCED' or s.guard or s.phase!='DRIVE':
        row['fail'].append('recovery')
    row.update(ok=not row['fail'],w_to_7_s=round(ticks*DT,3),release_s=.66,seed=seed,
               wait=wait,mu=mu,gas=gas,press_speed=round(press_speed,4),gap_at_key=round(distance,5),
               starts=starts,stances=stances,recoveries=recoveries,event=s.event,
               surfaces=len(p.surfaces),arena=type(p).__name__)
    return row


if __name__=='__main__':
    timing=[58,60,61,62,63,64,66]
    jobs=[(n,seed) for n in timing for seed in range(69301,69305)]
    with ProcessPoolExecutor(max_workers=3) as pool:rows=list(pool.map(check,jobs))
    summary={}
    for n in timing:
        g=[r for r in rows if r['w_to_7_s']==round(n*DT,3)]
        summary[n]=dict(n=len(g),passed=sum(r['ok'] for r in g),
                        body=sum(r['body'] for r in g),dynamic=sum(bool(r['stances']) for r in g),
                        failures=dict(Counter(k for r in g for k in r['fail'])))
    print(summary)
    (ROOT/'results/chain5_timing.json').write_text(json.dumps(dict(summary=summary,rows=rows),
                                                              indent=2,allow_nan=False))
