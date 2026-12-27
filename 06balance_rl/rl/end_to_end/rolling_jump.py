"""Short flat jump while the drive speed reference is still ramping."""
import json
from functools import lru_cache
import numpy as np
from drive import ROOT,R

def rolling_ready(p,op):
    q=p.d.qpos[p.qp].reshape(2,3).mean(0)
    wheel=p.d.qvel[p.qv[1::3]].mean()*R
    return (abs(op.height-.22)<.002 and abs(op.length-.22)<.002
            and .659<op.speed<op.drive_speed-.005 and abs(op.turn)<.05 and 'W' in op.held
            and .033<p.d.xmat[p.base,6]<.055 and abs(p.d.xmat[p.base,7])<.025
            and abs(p.d.sensor('chassis_gyro').data[1])<.095
            and .29<op.speed-wheel<.49 and -.06<q[0]<.04 and .77<q[2]<.91
            and not op.held.intersection(('S','A','D','Q','E','C','X')) and not op.spin)

@lru_cache(None)
def launch():
    from double_skill import selected_pair
    with np.load(selected_pair()[1]) as z:return z['path'][:16]

@lru_cache(None)
def landing():
    return np.array(json.loads((ROOT/'rl/jump.json').read_text())['rolling'])

def first(p,v):
    path=launch().copy()
    path[:,1::3]+=(v-1.83)/R
    path[:6,1::3]+=np.interp(v,[.5,.80,1.10,1.35,1.83,2.],[-1.52,-1.52,-1.05,-.54,0,.2])
    return path

def tail(x,v):
    c,e,w=np.array(x).reshape(-1,3).T
    w=w+(v-1.83)/R
    return np.repeat(np.stack([c+e,w,c-e]*2,1),2,axis=0)

def rolling_targets(p,op):
    return np.concatenate([first(p,op.speed),tail(landing(),op.speed)])

def standing_ready(p,op):
    q=p.d.qpos[p.qp].reshape(2,3).mean(0)
    return (abs(op.height-.22)<.002 and abs(op.length-.22)<.002
            and abs(op.speed)<.005 and abs(op.turn)<.05 and not op.spin
            and not op.held.intersection(('W','S','A','D','Q','E','C','X'))
            and abs(p.d.xmat[p.base,6])<.010 and abs(p.d.xmat[p.base,7])<.024
            and abs(p.d.sensor('chassis_gyro').data[1])<.04
            and abs(q[0]+.25)<.034 and abs(q[2]-.61)<.035
            and np.max(np.abs(p.d.qvel[p.qv[1::3]]))*R<.064)

def standing_targets(p,op):
    """Shift the 22 cm launch prior to zero wheel speed; no fictitious speed fed to PPO."""
    from fit_quick import quick_prior
    params=json.loads((ROOT/'rl/step.json').read_text())['quick22']
    return quick_prior(0.,.22,params)

class Monitor:
    def __init__(self):self.body=False
    def observe(self,p):
        if p.d.ncon and p.other_contact():self.body=True

def init():
    from live_control import Live
    global p,d,driver
    s=Live('1')
    p=s.p;d=p.d;driver=s.driver

def capture(case):
    from live_control import Live
    n,wait,seed,mu,gas,shift=case
    s=Live('1',seed=seed,friction=mu)
    p=s.p
    p.m.actuator_biasprm[6:8,0]=gas
    for _ in range(wait):s.tick()
    s.key('W')
    if shift:s.key('SHIFT')
    for _ in range(n):s.tick()
    v=s.op.speed
    for u in first(p,v):p.advance(u)
    d=p.d
    return d.qpos.copy(),d.qvel.copy(),d.qacc_warmstart.copy(),v,mu,gas

def trial(x,snapshot,debug=False):
    import mujoco as mj
    q,r,a,v,mu,gas=snapshot
    d.qpos[:],d.qvel[:],d.qacc_warmstart[:]=q,r,a
    p.m.geom_friction[:,0]=mu
    p.m.actuator_biasprm[6:8,0]=gas
    p.envelope.update();mj.mj_forward(p.m,d)
    p.monitor=Monitor()
    path=tail(x,v)
    peak=cost=0
    for j in range(32):
        if j<len(path):u=path[j]
        else:
            if j==len(path):
                driver.clear(v,.24)
                u=None
            u=driver.step(p,(2.,0.,.22),u)
        p.advance(u)
        tilt=p.tilt()
        peak=max(peak,tilt)
        length=d.ten_length[0]
        velocity=d.qvel[0]
        if debug:print(j,*(round(float(f),3) for f in (min(d.xpos[p.wheels,2])-.068,length,velocity,d.qvel[2],-d.xmat[p.base,6],d.qvel[4],*u[:3])),p.monitor.body)
        cost+=.038*tilt+.018*abs(d.qvel[4])+.12*abs(velocity-v)
        if j>7:cost+=.26*abs(d.qvel[2])+25*max(.17-length,0.)
        if p.monitor.body or tilt>24:
            if not debug:return 60+min(tilt,50)+1.3*(32-j)+cost
    return cost+.7*peak+.3*tilt+1.5*abs(velocity-v)

def score(job):
    x,cases=job
    vals=[trial(x,c) for c in cases]
    return np.mean(vals)+.35*max(vals)

def search():
    import sys
    from concurrent.futures import ProcessPoolExecutor
    dest=ROOT/'results/rolling.json'
    rng=np.random.default_rng(284)
    x=np.array([[.12,-.70,21.],[.12,-.39,29.],[.09,-.21,26.],[.03,-.19,26.],[.09,-.19,24.],[.13,-.28,27.],[.14,-.36,26.]]).ravel()
    sigma=np.tile([.095,.118,3.9],7)
    if '--refine' in sys.argv:
        x=landing()
        sigma*=.49
    floor=sigma*.105
    with ProcessPoolExecutor(max_workers=5,initializer=init) as pool:
        cases=[(n,wait,seed,mu,gas,False) for n in [23,34,49,61,66] for wait,seed,mu,gas in [(0,31,1.,100),(50,31,1.,100),(100,567,.92,98),(25,688,1.06,102)]]
        states=list(pool.map(capture,cases))
        for j in range(24):
            points=x+sigma*rng.normal(size=(25,len(x)))
            points=np.clip(points,np.tile([-.26,-.76,6.],7),np.tile([.38,.28,45.],7))
            points[0]=x
            if j:points[1:4]=elite[:3]
            idx=[0,5,12,17] if j<6 else [1,4,9,12,17,3,6,10,15] if j%2 else [0,5,8,13,16,2,7,11,18]
            if j==23:idx=range(len(cases));points=points[:7]
            scores=np.array(list(pool.map(score,[(pt,[states[i] for i in idx]) for pt in points])))
            elite=points[scores.argsort()[:6]]
            x=.15*x+.85*elite.mean(0)
            sigma=np.maximum(floor,.38*sigma+.62*elite.std(0))
            print(j,round(scores.min(),2),round(np.median(scores),2),flush=True)
            dest.write_text(json.dumps(dict(parameters=elite[0].tolist(),score=scores.min(),iteration=j),indent=2))

def verify(case):
    from live_control import Live
    n,wait,seed,mu,gas,shift,release=case
    s=Live('1',seed=seed,friction=mu)
    p=s.p
    p.m.actuator_biasprm[6:8,0]=gas
    for _ in range(wait):s.tick()
    s.key('W')
    if shift:s.key('SHIFT')
    for _ in range(n):s.tick()
    v=s.op.speed
    entry=[float(k) for k in (p.d.qvel[0],-p.d.xmat[p.base,6],p.d.qvel[4],p.d.qpos[p.qp[0]],p.d.qpos[p.qp[2]],p.d.qvel[p.qv[1]]*R)]
    valid=rolling_ready(p,s.op)
    p.monitor=Monitor()
    path=rolling_targets(p,s.op)
    peak=tilt=0.
    lift=None
    for j in range(145):
        if j<len(path):u=path[j]
        else:
            if j==len(path):s.driver.clear(v,.24);u=None
            u=s.driver.step(p,((0. if release else s.op.drive_speed),0.,.22),u)
        p.advance(u)
        tilt=max(tilt,p.tilt())
        peak=max(peak,s.wheel_bottom)
        if lift is None and peak>.005:lift=(j+1)*20
        if tilt>32 or p.monitor.body:break
    ok=bool(valid and peak>.20 and not p.monitor.body and tilt<23 and p.tilt()<6 and lift is not None and lift<=220)
    return dict(ticks=n,wait=wait,seed=seed,mu=mu,gas=gas,shift=shift,release=release,reference=v,entry=entry,valid=bool(valid),lift_ms=lift,peak_z=peak,tilt=tilt,contact=p.monitor.body,final=p.tilt(),ok=ok)

def validate():
    from concurrent.futures import ProcessPoolExecutor
    rng=np.random.default_rng(2741)
    cases=[]
    for i in range(4):
        for n in range(22,74 if i%2 else 67):
            wait=0 if i<2 else int(rng.integers(5,155))
            mu=float(rng.uniform(.86,1.12))
            gas=float(rng.uniform(96,104))
            cases.append((n,wait,1205+len(cases),mu,gas,bool(i%2),bool(i>=2)))
    with ProcessPoolExecutor(max_workers=5) as pool:rows=list(pool.map(verify,cases))
    print('passed',sum(x['ok'] for x in rows),'of',len(rows))
    print('lift ms',sorted(set(str(x['lift_ms']) for x in rows)))
    print('peak min',min(x['peak_z'] for x in rows),'max tilt',max(x['tilt'] for x in rows))
    for x in rows:
        if not x['ok']:print(x)
    (ROOT/'results/rolling_verify.json').write_text(json.dumps(rows,indent=2,allow_nan=False))

def stationary_test(case):
    from live_control import Live
    wait,seed,mu,gas=case
    s=Live('1',seed=seed,friction=mu)
    p=s.p
    p.m.actuator_biasprm[6:8,0]=gas
    for _ in range(wait):s.tick()
    extra=0
    while not standing_ready(p,s.op) and extra<35:s.tick();extra+=1
    valid=standing_ready(p,s.op)
    path=standing_targets(p,s.op)
    p.monitor=Monitor()
    tilt=peak=0.
    lift=None
    start=float(p.d.qpos[0])
    for k in range(130):
        if k<len(path):u=path[k]
        else:
            if k==len(path):
                s.driver.clear(0.,.24)
                u=None
            u=s.driver.step(p,(0.,0.,.22),u)
        p.advance(u)
        peak=max(peak,s.wheel_bottom)
        tilt=max(tilt,p.tilt())
        if lift is None and peak>.005:lift=(k+1)*20
        if p.monitor.body or tilt>28:break
    drift=float(p.d.qpos[0])-start
    ok=bool(valid and not p.monitor.body and tilt<23. and p.tilt()<6. and peak>.20 and lift is not None and lift<=220)
    return dict(wait=wait,extra=extra,seed=seed,mu=mu,gas=gas,lift=lift,rise=peak,tilt=tilt,body=p.monitor.body,drift=drift,ok=ok)

def rest_validation():
    from concurrent.futures import ProcessPoolExecutor
    rng=np.random.default_rng(1920)
    cases=[(wait,1512+i,float(rng.uniform(.85,1.15)),float(rng.uniform(96,104))) for i,wait in enumerate((20,25,34,46,74,100,150,310)*13)]
    with ProcessPoolExecutor(max_workers=5) as pool:rows=list(pool.map(stationary_test,cases))
    print('rest',sum(x['ok'] for x in rows),'of',len(rows))
    for k in ['extra','lift','rise','drift','tilt']:
        vals=[r[k] for r in rows if r[k] is not None]
        print(k,min(vals),max(vals))
    for x in rows:
        if not x['ok']:print(x)
    (ROOT/'results/rolling_stationary.json').write_text(json.dumps(rows,indent=2,allow_nan=False))

if __name__=='__main__':
    import sys
    if '--verify' in sys.argv:validate()
    elif '--rest' in sys.argv:rest_validation()
    else:search()
