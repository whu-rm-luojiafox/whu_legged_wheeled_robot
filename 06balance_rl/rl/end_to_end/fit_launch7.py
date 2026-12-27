"""Native substep trajectory optimization for the independent takeoff PPO prior."""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS'):
    os.environ[key]='1'
from concurrent.futures import ProcessPoolExecutor
import json
import numpy as np
import mujoco as mj
from scipy.optimize import least_squares
from bank7 import approach, Preview62, ROOT, R, REST, RAMP, CRUISE


def profile(n):
    x=(np.arange(n)+1.)/n
    return np.column_stack((np.sin(np.pi*x),np.sin(2*np.pi*x),x**3))


def fit(job):
    ticks, height, n = job
    prev=Preview62()
    goal=approach(prev,.22,ticks,False,7533)
    g=goal.p
    base=goal.last_u.reshape(2,3).mean(0)
    goal.key('7')
    mode=None
    def state(p):
        v=p.d.qvel[p.qv].reshape(2,3).mean(0)
        q=p.d.qpos[p.qp].reshape(2,3).mean(0)
        return np.r_[p.d.xmat[p.base,6],p.d.qvel[4],p.d.qvel[0],p.d.qvel[2],p.d.qpos[2],q[0],q[2],v]
    anchor=state(g)
    post=[]
    for j in range(4):
        u,_=goal.tick()
        if j==0: mode=goal.mode
        post.append(u.copy())
    takeoff=state(g)
    if not goal.motion:raise ValueError(ticks)
    start=approach(prev,height,ticks,False,7533)
    p=start.p
    p.footing=None
    q0=p.d.qpos.copy()
    v0=p.d.qvel.copy()
    a0=start.last_u.reshape(2,3).mean(0)
    dp=base-a0
    frac=(np.arange(n)+1)/n
    alpha=(.5-.5*np.cos(np.pi*frac))[:,None]
    basis=profile(n)
    # Derivative feedforward for the joint impedance loop.
    initial=a0+alpha*dp
    initial[:,[0,2]]+=np.gradient(initial[:,[0,2]],axis=0)*.65
    scale=np.array([.085,3.,.085])
    def plan(x):
        return initial+(basis@x.reshape(3,3))*scale
    def loss(x, report=False):
        p.d.qpos[:],p.d.qvel[:]=q0,v0
        p.d.qacc_warmstart[:]=0.
        mj.mj_forward(p.m,p.d)
        for cmd in plan(x):
            p.advance(np.tile(cmd,2))
        mid=state(p)
        for cmd in post:p.advance(cmd)
        end=state(p)
        if report:return mid-anchor,end-takeoff
        a=(mid-anchor)*[35,1.3,5,3,22,4,4,.10,.08,.10]
        b=(end-takeoff)*[90,3,6,5,32,8,8,.19,.10,.19]
        return np.r_[a,b,x*.075]
    opt=least_squares(loss,np.zeros(9),max_nfev=16,ftol=.001,diff_step=.0005)
    before,after=loss(opt.x,True)
    return dict(mode=mode, ticks=ticks, h=height,n=n, start=a0.tolist(), end=base.tolist(),
                delta=(plan(opt.x)-initial).tolist(),err=round(opt.cost,5),
                mid=before.round(5).tolist(),after=after.round(5).tolist())


if __name__=='__main__':
    path=ROOT/'runs/launch7_prior.json'
    if path.exists():raise FileExistsError(path)
    jobs=[(t,h,n) for t in (0,55,120) for h,n in ((.17,7),(.195,7),(.21,7),(.23,12),(.26,12),(.30,12),(.34,12))]
    with ProcessPoolExecutor(4) as pool:
        rows=[]
        for row in pool.map(fit,jobs):
            print(row['ticks'],row['h'],row['err'],row['after'][:5],flush=True)
            rows.append(row)
    with path.open('x') as f:json.dump(rows,f,indent=2)
