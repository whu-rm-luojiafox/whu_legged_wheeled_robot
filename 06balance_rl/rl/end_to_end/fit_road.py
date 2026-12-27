"""Robust continuation for release-to-brake on a short sloping deck. CPU only."""
import json,sys
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import mujoco as mj
from live_control import Live
from drive import ROOT
from step_assist import Landing

def capture(args):
    path,v,h,mu,seed=args
    s=Live('J',seed,friction=mu,step_path=ROOT/'runs'/path)
    s.op.length=h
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
    return (p.d.qpos.copy(),p.d.qvel.copy(),p.d.qacc_warmstart.copy(),s.skill.history.copy(),
            s.targets.copy(),s.skill.height,mu)

def init(path,v):
    global s,p,states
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
    p=s.p
    with np.load(ROOT/f'runs/road_{v:.1f}.npz') as f:states=list(zip(*[f[k] for k in f.files]))

def trial(params,state):
    c1,c2,e2,w2,start,h0,decay,e1,w1=params
    q,v,a,hist,base,h,mu=states[state]
    p.d.qpos[:],p.d.qvel[:],p.d.qacc_warmstart[:]=q,v,a
    p.m.geom_friction[:,0]=mu
    s.skill.history[:]=hist
    s.skill.height=h
    mj.mj_forward(p.m,p.d)
    p.monitor=Landing(p,None)
    tilt=peak=loss=0.
    for j in range(68):
        if j<14:
            k=14+j
            u=s.skill.command(p,k,base[k])
            c,e,w=(c1,e1,w1) if k<20 else (c2,e2,w2)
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
        vel=p.d.qvel[1]
        tilt=max(tilt,t)
        peak=max(peak,-s.gap)
        loss+=.016*t+.008*p.d.qvel[4]**2
        if p.monitor.body or p.monitor.face or t>20 or peak>1.93:
            return 43+min(t,45)*.4+(.28*(68-j))+5*max(vel,0.)
    return float(.69*tilt+loss+15*max(0.,peak-1.7)+6*abs(vel)+2*peak+.7*max(0.,t-3))

def evaluate(task):
    params,indices=task
    scores=[trial(params,i) for i in indices]
    return np.mean(scores)+.35*max(scores)

def search(path,v):
    refine='--refine' in sys.argv
    name='robust2' if refine else 'robust'
    rng=np.random.default_rng(924 if refine else 910)
    cases=[(path,v,h,mu,seed) for seed,mu in [(217,1.),(482,.89),(519,1.10)] for h in [.17,.22,.28,.34]]
    if refine:
        cases+=[(path,v,h,mu,seed) for seed,mu in [(31,1.),(724,.88),(332,.96)] for h in [.17,.22,.28,.34]]
    with ProcessPoolExecutor(max_workers=5) as workers:
        data=list(workers.map(capture,cases))
    np.savez(ROOT/f'runs/road_{v:.1f}.npz',*map(np.stack,zip(*data)))
    center=np.array([-.035,-.12,-.03,1.,1.25,.24,.023,0.,0.])
    std=np.array([.045,.055,.04,3.,.14,.023,.01,.05,3.])
    if refine:
        center=np.array(json.loads((ROOT/f'results/robust_{v:.1f}.json').read_text())['params'])
        std*=.27
    limits=np.array([[-.14,.14],[-.22,.15],[-.2,.15],[-10.,10.],[.90,1.65],[.18,.31],[0.,.060],[-.16,.16],[-10.,10.]])
    with ProcessPoolExecutor(max_workers=6,initializer=init,initargs=(path,v)) as workers:
        for i in range(11):
            pts=np.clip(center+rng.normal(size=(20,len(center)))*std,*limits.T)
            pts[0]=center
            if i:pts[1:4]=elite[:3]
            indices=[0,3,5,10] if i<3 else ([4,7,9,2] if i%2 else [0,11,6,1])
            if i==10:indices=range(12)
            if refine:
                indices=[13,16,18,5,3,10] if v>2 else [17,12,22,7,2,8]
                if i%2:indices=[13,16,18,19,20,22] if v>2 else [17,5,13,15,20,23]
                if i==10:
                    indices=range(len(cases))
                    pts=pts[:6]
            scores=np.array(list(workers.map(evaluate,[(x,indices) for x in pts])))
            elite=pts[scores.argsort()[:5]]
            center=elite.mean(0)
            std=.66*elite.std(0)+.34*std
            row=dict(path=path,v=v,iteration=i,params=elite[0].tolist(),score=scores.min())
            print(row,flush=True)
            (ROOT/f'results/{name}_{v:.1f}.json').write_text(json.dumps(row,indent=2))
if __name__=='__main__':search(sys.argv[1],float(sys.argv[2]))
