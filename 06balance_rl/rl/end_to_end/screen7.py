"""Fast paired native screening. Reset only before pressing 7, never in flight."""
from concurrent.futures import ProcessPoolExecutor
import argparse, json
from functools import lru_cache
import numpy as np
import mujoco as mj
from drive import ROOT
from bank7 import BANK
from manual7 import ManualV7
from explore6 import candidate
from drive6_runtime import trial_drive

@lru_cache(None)
def states():
    return np.load(BANK)

def trial(job):
    i,run,k,gain=job
    b=states()
    s=ManualV7('1',seed=int(b['seed'][i]))
    s.driver=trial_drive(s,candidate(ROOT/'rl/drive62.json'))
    p=s.p
    p.d.qpos[:]=b['q'][i]
    p.d.qvel[:]=b['v'][i]
    s.last_u=b['last'][i]
    s.driver.frames[:]=b['history'][i]
    s.driver.active=True
    s.op.length=s.op.height=s.driver.height=float(b['height'][i])
    s.op.speed=s.driver.speed=float(b['speed'][i])
    s.driver.heading=s.driver.turn=0.
    s.driver.ref=p.d.qpos[p.qp[1::3]].mean()
    if b['goal'][i]>2:s.key('SHIFT')
    if b['goal'][i]:s.key('W')
    mj.mj_forward(p.m,p.d)
    s.model7=ROOT/f'runs/{run}/step_{k}.onnx'
    s.gain7=gain
    s.key('7')
    started=lift=None
    tilt=0.
    for t in range(160):
        if t==2:s.key('7',False)
        s.tick()
        if s.motion and started is None:started=t
        if s.lift_time is not None and lift is None:lift=round((s.lift_time-s.key_time)*1000,1)
        tilt=max(tilt,p.tilt())
        if s.guard or s.footing.worst>1. or (t>=80 and s.event=='BALANCED'):break
    return dict(i=i,mode=int(b['mode'][i]),height=round(100*b['height'][i],1),
                speed=round(float(b['speed'][i]),3),k=k,gain=gain,started=started,lift=lift,
                rise=round(s.peak,4),body=bool(s.footing.worst>1.),tilt=round(tilt,3),
                balanced=s.event=='BALANCED',guard=s.guard,ok=bool(s.event=='BALANCED' and
                not s.guard and s.footing.worst<=1. and s.peak>.2))


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--run',default='launch7_a')
    cli.add_argument('--k',nargs='+',type=int,required=True)
    cli.add_argument('--gain',type=float,default=1.)
    cli.add_argument('--indices',nargs='+',type=int,default=list(range(0,120,4)))
    a=cli.parse_args()
    dest=ROOT/f'results/screen7_{a.tag}.json'
    if dest.exists():raise FileExistsError(dest)
    with ProcessPoolExecutor(3) as pool:
        rows=list(pool.map(trial,[(i,a.run,k,a.gain) for k in a.k for i in a.indices]))
    for k in a.k:
        g=[r for r in rows if r['k']==k]
        print(k,sum(x['ok'] for x in g),sum(x['body'] for x in g))
        for m in range(3):
            print(m,[(r['height'],r['ok'],r['lift'],r['rise']) for r in g if r['mode']==m])
    with dest.open('x') as f:json.dump(rows,f,indent=2,default=float)
