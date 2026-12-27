"""Offline extension study for side and inverted restarts. Never updates a live path."""
from concurrent.futures import ProcessPoolExecutor
import json
import numpy as np
from train_rearm7 import start,rollout,FOLDER,TIMING
from recovery_search import interpolate
from tipped_recovery import POINTS,PERIODS
from righting5 import _suffix

EXTRA = [(10,dt,wait) for dt in (-7,-3,1,5) for wait in (60,98)]
CASES = TIMING + EXTRA


def trial(job):
    n, step, balance = job
    s = start(CASES[n])
    p = s.p
    a = p.d.qpos[p.qp[[0,2,3,5]]]
    ex = np.array([2.885,2.415]*2)
    segments=[]
    lengths=[]
    if balance:
        span=np.max(a)-np.min(a)
        c=float(min(a[0],a[2]) if balance<0 else max(a[0],a[2]))
        segments.append((c,.22,0.))
        lengths.append(max(12, int(np.ceil(span/.135))))
        a=np.array([c+.22,c-.22]*2)
    segments+=list(POINTS[:4])+_suffix()
    lengths+=[max(18,int(np.ceil(np.max(np.abs(a-ex))/step))), *PERIODS[1:]]
    kind=s.kind
    s.path=interpolate(p,segments,lengths)
    if s.kind=='inverted':
        s.kind='tipped'
    s.recheck=len(s.path)+64
    if len(s.path)>218:
        return dict(id=n,kind=kind,inc=step,balance=balance,ticks=len(s.path),skipped=True,ok=False)
    return dict(id=n,kind=kind,inc=step,balance=balance,ticks=len(s.path),**rollout(s,tail=82))


if __name__=='__main__':
    ids=[25,26,27,48,49,50,51,52,53,54,55]
    rows=[]
    with ProcessPoolExecutor(3) as pool:
        for step,balance in [(step,d) for d in (0,1,-1) for step in (.08,.10,.12)]:
            r=list(pool.map(trial,[(j,step,balance) for j in ids]))
            print(step,balance, [(z['id'],z['kind'],int(z['peak']),round(z['rate'],1)) for z in r if z['ok']],flush=True)
            rows.extend(r)
    with (FOLDER/'extended.json').open('x') as f:
        json.dump(dict(rows=rows,extra=EXTRA),f,allow_nan=False,indent=2)
