"""Small bounded native landing trim, with the selected residual PPO head active."""
import json,sys
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import mujoco as mj
from drive import ROOT
from live_control import Live,assist,twin

def capture(i):
    wait=[0,12,35,55,75,110,160,300][i%8]
    mu=[1.,.94,1.07][i//8]
    s=Live('T',seed=31 if i<8 else 500+i,friction=mu)
    s.p.m.actuator_biasprm[6:8,0]=gas=100 if i<8 else 98 if i%2 else 102
    for _ in range(wait):s.tick()
    s.key('W')
    s.key('7')
    p=s.p
    for j in range(130):
        s.tick()
        if s.phase=='JUMP' and s.index==44:
            return p.d.qpos.copy(),p.d.qvel.copy(),p.d.qacc_warmstart.copy(),s.skill.history.copy(),mu,gas
    return None

def init():
    global p,bank,policy,driver
    s=Live('T')
    policy=twin.Rebound(1.8299987316131592)
    p=s.p
    driver=s.driver
    with np.load(ROOT/'runs/pair_landing.npz') as f:bank=list(zip(*(f[k] for k in f.files)))

def trial(x,i,detail=False):
    q,v,a,h,mu,gas=bank[i]
    p.d.qpos[:],p.d.qvel[:],p.d.qacc_warmstart[:]=q,v,a
    p.m.geom_friction[:,0]=mu
    p.m.actuator_biasprm[6:8,0]=gas
    policy.history[:]=h
    p.monitor=assist.Landing(p,(np.array([1.,0.]),-4.02,.3),True)
    p.envelope.update()
    mj.mj_forward(p.m,p.d)
    cost=peak=0.
    for j in range(22):
        if j<6:
            u=policy.command(p,j+44,policy.targets[j+44])
            c,e,w=x[j//2*3:j//2*3+3]
            u+=np.array([c+e,w,c-e]*2)
        else:
            if j==6:
                driver.clear(x[9],x[10])
                u=None
            else:driver.speed=max(0.,driver.speed-.019)
            u=driver.step(p,(0.,0.,.22),u)
        p.advance(u)
        tilt=p.tilt()
        vel=p.d.qvel[0]
        peak=max(peak,tilt)
        cost+=.043*tilt+.06*abs(p.d.qvel[4])+.17*abs(vel-1.55)+.16*abs(p.d.qvel[2])
        cost+=90*max(0.,.175-p.d.ten_length[0])
        if p.monitor.body or tilt>25:return 65+cost+.45*peak
    return cost+.68*peak+.36*tilt+12*p.monitor.crest_back+6*p.monitor.crest+1.8*abs(vel-1.3)
def score(task):
    x,cases=task
    costs=[trial(x,i) for i in cases]
    return np.mean(costs)+.25*max(costs)

if __name__=='__main__':
    dest=ROOT/'results/pair_landing.json'
    if '--capture' in sys.argv:
        with ProcessPoolExecutor(max_workers=6) as pool:
            data=[t for t in pool.map(capture,range(24)) if t is not None]
        print('n',len(data),flush=True)
        np.savez(ROOT/'runs/pair_landing.npz',*map(np.stack,zip(*data)))
    init()
    base=np.array([0.]*9+[1.55,.22])
    print('base',np.round([trial(base,i) for i in range(len(bank))],1),flush=True)
    rng=np.random.default_rng(855)
    with ProcessPoolExecutor(max_workers=8,initializer=init) as pool:
        center=base.copy()
        center[4]=.16
        center[10]=.25
        sd=np.array([.052,.079,2.]*3+[.13,.025])
        hi=np.array([.16,.3,7.]*3+[1.9,.30])
        lo=np.r_[-hi[:9],[1.22,.20]]
        for k in range(15):
            points=np.clip(center+sd*rng.normal(size=(24,len(sd))),lo,hi)
            points[0]=center
            if k:points[1:4]=elite[:3]
            cases=[0,2,3,4,7]+list(rng.choice(range(8,len(bank)),size=3,replace=False))
            if k==14:points=points[:8];cases=range(len(bank))
            scores=np.array(list(pool.map(score,[(x,cases) for x in points])))
            elite=points[scores.argsort()[:6]]
            center=elite.mean(0)
            sd=.4*sd+.6*elite.std(0)
            print(k,round(scores.min(),2),flush=True)
            dest.write_text(json.dumps(dict(params=elite[0].tolist(),score=scores.min()),indent=2))
    print('fitted',np.round([trial(elite[0],i) for i in range(len(bank))],1))
