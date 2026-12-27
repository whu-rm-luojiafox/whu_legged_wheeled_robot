"""Fit a bounded final wheel impulse using simulated incline starts only.

At 140 ms observe shaft speeds, joint angles, gyro and orientation. Regress
the correction which centres pitch at 440 ms by finite differences. No
field data or scene labels are evaluated by the predictor.
"""
import argparse,hashlib,json
from concurrent.futures import ProcessPoolExecutor
import functools
from unittest.mock import patch
import numpy as np
import mujoco as mj
import arena
from manual_live import ManualLive
from manual_prior import REST
from bank_incline import incline,DECK
from drive import ROOT
from landing_feedback import Feedback,push_state

@functools.lru_cache(None)
def setup(flat,path):
    old=arena.chassis.model_xml
    with patch.object(arena.chassis,'model_xml',lambda x:old(x) if flat else incline(old(x))):
        s=ManualLive('1')
    s.feedback=Feedback(ROOT/path)
    return s
def init():
    global bank
    with np.load(ROOT/'runs/incline_starts.npz') as z:bank=dict(z)
def simulate(job):
    idx,path=job
    flat=bool(bank['flat'][idx])
    s=setup(flat,path)
    p=s.p
    rng=np.random.default_rng(idx+71723)
    p.m.actuator_biasprm[6:8,0]=rng.uniform(97,103)
    p.m.geom_friction[:,0]=rng.uniform(.88,1.12)
    v=[]
    for du in (0.,1.):
        mj.mj_resetDataKeyframe(p.m,p.d,0)
        p.d.qpos[:]=bank['q'][idx]
        if flat:p.d.qpos[:3]-=[0.,8.,DECK]
        p.d.qvel[:]=bank['v'][idx]
        p.d.ctrl[:6]=bank['last'][idx]
        p.envelope.update()
        mj.mj_forward(p.m,p.d)
        s.start_motion(REST)
        s.targets[7:9,1::3]+=du
        for t in range(22):
            if t==7:obs=push_state(p)
            s.tick()
        v.append(-p.d.xmat[p.base,6])
    return obs,v[0],v[1]-v[0]
if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--model',default='runs/landing04/step_100.onnx')
    cli.add_argument('--tag',default='push04')
    args=cli.parse_args()
    init()
    with ProcessPoolExecutor(max_workers=4,initializer=init) as pool:
        rows=list(pool.map(simulate,[(i,args.model) for i in range(len(bank['q']))]))
    x,y,slope=map(np.stack,zip(*rows))
    target=-.045
    n=len(x)
    good=(slope<-.015)&(slope>-.06)
    select=good&(np.arange(n)%5!=3)
    val=~select
    mu=x[select].mean(0)
    scale=x[select].std(0)+1e-6
    X=np.c_[(x-mu)/scale,np.ones(n)]
    A=X[select]*slope[select,None]
    par=np.linalg.solve(A.T@A+np.eye(A.shape[1])*.006,A.T@(target-y[select]))
    pred=np.clip(X@par,-4.,4.)
    weights=par[:-1]/scale
    report=dict(model=args.model,sha256=hashlib.sha256((ROOT/args.model).read_bytes()).hexdigest(),target=target,
          train=int(select.sum()),validation=int(val.sum()),median_slope=float(np.median(slope)),
          before=float(np.mean(abs(y[val]-target))),approx_after=float(np.mean(abs(y[val]+pred[val]*slope[val]-target))))
    print(report)
    report['weights']=np.r_[weights,par[-1]-weights@mu].tolist()
    (ROOT/f'results/{args.tag}.json').write_text(json.dumps(report,indent=2))
