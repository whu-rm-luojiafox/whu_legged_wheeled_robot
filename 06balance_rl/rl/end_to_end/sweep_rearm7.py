"""Search first-phase settled reorientation pace. Only offline use."""
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import json
from train_rearm7 import start, rollout, FOLDER
from tipped_recovery import POINTS, PERIODS
from recovery_search import interpolate
from righting5 import _suffix


def experiment(job):
    n, step = job
    s = start(n)
    p = s.p
    goal = np.array([2.885,2.415]*2)
    diff = abs(p.d.qpos[p.qp[[0,2,3,5]]]-goal)
    periods = [max(18,int(np.ceil(max(diff) / step))),*PERIODS[1:]]
    s.path=interpolate(p,list(POINTS[:4])+_suffix(), periods)
    if s.kind == 'inverted':
        s.kind='right'
    s.recheck=len(s.path)+64
    return dict(id=n, inc=step, ticks=len(s.path), **rollout(s,tail=72))


if __name__=='__main__':
    ids=[0,1,2,3,5,6,7,8,9,12,13,14,15,25,26,27]
    rows=[]
    with ProcessPoolExecutor(3) as pool:
        for step in [.16,.14,.12,.10,.08,.06]:
            r=list(pool.map(experiment,[(j,step) for j in ids]))
            print(step,[(z['id'],int(z['peak']),round(z['rate'],1)) for z in r if z['ok']],flush=True)
            rows.extend(r)
    with (FOLDER/'sweep.json').open('x') as f:
        json.dump(rows,f,allow_nan=False,indent=2)
