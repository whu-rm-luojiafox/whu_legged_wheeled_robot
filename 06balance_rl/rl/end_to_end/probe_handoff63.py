"""Counterfactual control-frame tests in MuJoCo, isolated from all viewers.
Delay transfer by holding the last issued motor targets until estimator
confirmation or timeout. This is an ablation, not an alternate live controller.
"""
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
from hashlib import sha256
import json
import numpy as np
from drive import ROOT
from manual_prior import LAUNCH
from manual_v5 import ManualV5
from probe_grip63 import jobs,candidate
from check_transition62 import run

def test(task):
    variant,model,c=task
    source=ManualV5.command
    stat=dict(hold=0)
    record=[]
    def command(s):
        p=s.p
        t=s.index
        active=s.phase=='JUMP' and s.op.enabled and not s.guard and not s.chain_active and not s.absorbing
        if active and t==LAUNCH and not stat['hold']:
            stat.update(z=float(p.d.sensor('chassis_accel').data[2]),touch=bool(s.support.landed),
                        late=bool(s.driver.late))
        if (variant=='wait' and active and t==LAUNCH and s.driver.late and not s.support.landed
                and not s.support.fault and stat['hold']<4):
            stat['hold']+=1
            return s.last_u.copy(),True
        if variant=='early' and active and t==26 and s.driver.late:
            s.index=LAUNCH
        if variant=='no_prior':s.driver.late_prior=None
        if variant=='no_actor':s.driver.land_scale=0.
        return source(s)
    with patch.object(ManualV5,'command',command):
        row=run((c,model))
    return dict(variant=variant,signals=stat,metrics=row)

if __name__=='__main__':
    model=candidate(ROOT/'rl/drive62.json')
    path=ROOT/'results/probe_handoff63.json'
    if path.exists():raise FileExistsError(path)
    variants=['base','wait','early','no_prior','no_actor']
    data=[(variant,model,c) for variant in variants for group,c in jobs() if group=='jump']
    with ProcessPoolExecutor(5) as pool:rows=list(pool.map(test,data))
    stats={}
    for v in variants:
        g=[r for r in rows if r['variant']==v]
        z=[r['metrics'] for r in g]
        stats[v]=dict(passed=sum(r['ok'] for r in z),body=sum(r['body'] for r in z),
            peak_n=max(r['body_peak_n'] for r in z),guard=sum(r['guard_s'] is not None for r in z),
            by_cm={str(h):sum(r['ok'] for r in z if r['height_cm']==-h) for h in (20,25,30,35)})
        print(v,stats[v],flush=True)
    with path.open('x') as fp:
        json.dump(dict(sha256=sha256(model.read_bytes()).hexdigest(),stats=stats,rows=rows),fp,indent=2,allow_nan=False)
