"""Offline CEM on physical ramp entries. Track the loaded rebound input state."""
import json
from concurrent.futures import ProcessPoolExecutor
import sys
import numpy as np
import mujoco as mj
from drive import ROOT
from live_control import Live, twin
from fit_double import Check

def capture(case):
    x,shift,seed,wait=case
    twin.SPAWN=(-x,0.,0.)
    s=Live('T',seed=seed)
    for _ in range(wait):s.tick()
    s.key('W')
    if shift:s.key('SHIFT')
    p=s.p
    for _ in range(180):
        if s.gap<=(.84 if shift else .76):break
        s.tick()
    return (p.d.qpos.copy(),p.d.qvel.copy(),p.d.qacc_warmstart.copy(),s.last_u,s.gap,s.op.speed)

def init(states):
    global bank,p,path
    bank=states
    p=Live('T').p
    p.footing=None
    path=twin.Rebound(1.83).targets[:22]

def targets(path,x):
    c,e,w=np.array(x).reshape(-1,3).T
    u=path.copy()
    u[:12]+=np.repeat(np.stack([c+e,w,c-e]*2,1),2,axis=0)
    return u

def trial(x,j,verbose=False):
    q,v,a,last,gap,speed=bank[j]
    d=p.d
    d.qpos[:],d.qvel[:],d.qacc_warmstart[:],d.ctrl[:6]=q,v,a,last
    p.envelope.update()
    mj.mj_forward(p.m,d)
    p.monitor=Check()
    tilt=0.
    loss=0.
    support=0
    for k,u in enumerate(targets(path,x)):
        p.advance(u)
        angle=p.tilt()
        tilt=max(tilt,angle)
        z=min(d.xpos[p.wheels,2])-.068
        pos=max(d.xpos[p.wheels,0])+.068+4.82
        if -.03<pos<.09:loss+=120.*max(.226-z,0.)
        if k>16 and z<.2:support+=1
        if angle>18. and not verbose:return 120.+(22-k)*5+angle
        loss+=.016*angle+.24*max(angle-6.,0.)+.08*abs(d.qvel[4])
        if k>=12:loss+=.28*abs(d.qvel[0]-1.78)
        if verbose:print(k,np.round([pos,z,-d.xmat[p.base,6],*d.qvel[[0,2,4]]],3),p.monitor.body,p.monitor.face)
    qi=d.qpos[p.qp].reshape(2,3).mean(0)
    vi=d.qvel[p.qv].reshape(2,3).mean(0)
    val=np.r_[-d.xmat[p.base,6],d.qvel[[0,2,4]],qi[[0,2]],vi[[0,2,1]],pos,z]
    target=[.041,1.70,.285,.31,-.68,.62,.85,-1.5,25.1,.29,.194]
    scale=[.012,.044,.05,.112,.025,.027,.5,.55,1.4,.046,.005]
    loss+=np.sum(np.abs((val-target)/scale))
    loss+=70.*p.monitor.body+45.*p.monitor.face+35.*(support<2)+.08*tilt
    if verbose:print(val,loss)
    return float(loss)

def job(args):
    x,sample=args
    values=[trial(x,j) for j in sample]
    return .6*np.mean(values)+.4*max(values)

def fit(v):
    seed=31
    shift=v>2
    cases=[(x,shift,seed,wait) for x,wait in [(8,0),(8.03,0),(7.99,0),(8,36),(8.4,0),(8,80)]]
    with ProcessPoolExecutor(max_workers=5) as pool:states=list(pool.map(capture,cases))
    init(states)
    rng=np.random.default_rng(int(397*v))
    print('states',v,[(round(a[-2],3),round(a[-1],3)) for a in states],flush=True)
    sigma=np.tile([.052,.046,2.15],6)
    start=np.zeros_like(sigma)
    start[2::3]=[3.,3.,2.,1.,0.,0.]
    best=start.copy()
    dest=ROOT/f'results/centre_{v}.json'
    with ProcessPoolExecutor(max_workers=6,initializer=init,initargs=(states,)) as pool:
        for i in range(22):
            candidates=start+rng.standard_normal((46,len(start)))*sigma
            candidates[0]=best
            cases=[0] if i<14 else [0,1,2]
            scores=np.array(list(pool.map(job,[(x,cases) for x in candidates])))
            elite=candidates[np.argsort(scores)[:8]]
            best=elite[0]
            start=.25*start+.75*elite.mean(0)
            sigma=np.maximum(.3*sigma+.7*elite.std(0),np.tile([.001,.001,.05],6))
            if i%3==0 or i==21:
                errors=[trial(best,k) for k in range(len(states))]
                print(i,v,np.round(errors,1),flush=True)
                dest.write_text(json.dumps(dict(correction=best.tolist(),costs=errors,iteration=i),indent=2))
def check_candidates():
    """Private diagnostic only. Do not register unverified references in Live."""
    results=[]
    for speed in (2.,2.2):
        x=json.loads((ROOT/f'results/centre_{speed}.json').read_text())['correction']
        for start_x in (8.,8.03,7.99):
            old=twin.SPAWN
            try:
                twin.SPAWN=(-start_x,0.,0.)
                s=Live('T')
            finally:twin.SPAWN=old
            s.key('W')
            if speed>2:s.key('SHIFT')
            for _ in range(190):
                if s.gap<=(.84 if speed>2 else .76):break
                s.tick()
            p=s.p
            edge=twin.centre(p)
            assert edge is not None
            gap=s.gap
            vx=float(p.d.qvel[0])
            s.pair_edge=edge
            s.button.press(p.d.time)
            s.start_pair()
            candidate=targets(s.path,x)
            peak=0.
            # Replace the first 22 samples only. Use the ordinary contact
            # interlock and rebound controller after that point.
            for u in candidate[:22]:
                p.advance(u)
                peak=max(peak,p.tilt())
            s.index=22
            for j in range(160):
                if j==9:s.key('W',False)
                s.tick()
                peak=max(peak,p.tilt())
                if peak>25 or s.footing.impact:break
            ok=bool(s.button.count==2 and s.event=='TOP' and not s.footing.impact and
                    p.monitor.ok and not p.monitor.face and peak<25 and p.tilt()<6.)
            results.append(dict(speed=speed,vx=vx,start_x=start_x,gap=gap,peak=peak,
                                body=s.footing.name,hops=s.button.count,ok=ok))
    (ROOT/'results/centre_cruise_candidate.json').write_text(json.dumps(results,indent=2))
    print('Experimental candidate',sum(r['ok'] for r in results),'of',len(results))

if __name__=='__main__':
    if '--check' in sys.argv:check_candidates()
    else:
        for speed in (sys.argv[1:] or ['2.0','2.2']):fit(float(speed))
