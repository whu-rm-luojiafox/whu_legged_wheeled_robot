"""Native CEM on the last part of the red-road landing, only when W is released."""
import json,sys
from concurrent.futures import ProcessPoolExecutor
import mujoco as mj
import numpy as np
from live_control import Live, RADIUS
from drive import ROOT

def init(path,v):
    global s,p,initial,history,prev
    s=Live('J',step_path=ROOT/'runs'/path)
    s.key('W')
    if v>2:s.key('SHIFT')
    for _ in range(240):
        if s.ready:break
        s.tick()
    s.key('7')
    for _ in range(200):
        s.tick()
        if s.phase=='JUMP' and s.index==14:break
    assert s.index==14
    p=s.p
    initial=(p.d.qpos.copy(),p.d.qvel.copy(),p.d.qacc_warmstart.copy())
    history=s.skill.history.copy()
    prev=s.targets.copy()

def evaluate(params,debug=False):
    c1,c2,e2,w2,start,h0,decay=params
    p.d.qpos[:],p.d.qvel[:],p.d.qacc_warmstart[:]=initial
    s.skill.history[:]=history
    mj.mj_forward(p.m,p.d)
    max_tilt=peak=bad=0
    u=None
    penalty=0.
    for j in range(76):
        if j<14:
            k=14+j
            u=s.skill.command(p,k,prev[k])
            c,e,w=(c1,0.,0.) if k<20 else (c2,e2,w2)
            u+=np.array([c+e,w,c-e]*2)
        else:
            if j==14:
                s.driver.clear(start,h0)
                u=None
            else:
                s.driver.speed=max(0.,s.driver.speed-decay)
            u=s.driver.step(p,(0.,0.,.22),u)
        p.advance(u)
        t=p.tilt()
        v=p.d.qvel[1]
        max_tilt=max(max_tilt,t)
        peak=max(peak,-s.gap)
        bad+=int(p.other_contact())
        penalty+=.018*t+.015*p.d.qvel[4]**2
        if debug and j%5==0:print(j,*(round(x,3) for x in (v,s.gap,t,bad)))
        if t>24 or peak>2.03 or bad>=3:
            return 60+.5*max_tilt+bad+.4*(76-j)+5*max(v,0)
    return float(.65*max_tilt+penalty+18*bad+22*max(0.,peak-1.60)+10*abs(v)+5*peak+max(0.,t-3))

def search(path,v):
    rng=np.random.default_rng(735)
    center=np.array([0.,0.,0.,0.,1.26,.25,.02])
    std=np.array([.045,.067,.047,3.,.21,.025,.011])
    limits=np.array([[-.12,.12],[-.18,.18],[-.12,.12],[-9.,9.],[.85,1.85],[.18,.30],[0.,.055]])
    best=1e6
    with ProcessPoolExecutor(max_workers=5,initializer=init,initargs=(path,v)) as workers:
        for i in range(12):
            pts=np.clip(center+rng.normal(size=(32,len(center)))*std,*limits.T)
            pts[0]=center
            if i:pts[1]=solution
            scores=np.array(list(workers.map(evaluate,pts)))
            elite=pts[scores.argsort()[:7]]
            if scores.min()<best:
                best=scores.min()
                solution=elite[0].copy()
            center=elite.mean(0)
            std=.72*elite.std(0)+.28*std
            row=dict(path=path,v=v,iteration=i,params=solution.tolist(),score=best)
            print(row,flush=True)
            (ROOT/f'results/landing_{v:.1f}.json').write_text(json.dumps(row,indent=2))
if __name__=='__main__':
    search(sys.argv[1],float(sys.argv[2]))
