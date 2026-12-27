"""Robust continuation for the second launch. Domain snapshots stop at control tick 22."""
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import json,sys
import bench_pair as bench
from drive import ROOT,R
from fit_double import Live,Check,expand
from double_feedback import load,features

def capture():
    bench.bank('field')
    p=bench.p
    out=[]
    for st,g,v in bench.states:
        load(p,st,g)
        p.monitor=Check()
        for u in bench.base[:22]:p.advance(u)
        assert not p.monitor.body and not p.monitor.face
        out.append((p.d.qpos.copy(),p.d.qvel.copy(),p.d.qacc_warmstart.copy(),st[3],u,st[5]))
    np.savez(ROOT/'runs/rebound.npz',*map(np.stack,zip(*out)))

def init():
    global p,bank
    p=Live('F').p
    with np.load(ROOT/'runs/rebound.npz') as f:bank=list(zip(*(f[k] for k in f.files)))

def trial(x,i,debug=False):
    load(p,bank[i],0.)
    p.monitor=Check()
    pitch,gyro=features(p)[:2]
    delta=np.clip(pitch-.025+.035*(gyro-.25),-.075,.075)
    controls=x[:42].reshape(14,3).copy()
    controls[:5]+=delta*x[42:].reshape(5,3)
    cost=peak=0.
    d=p.d
    for j,u in enumerate(expand(controls)):
        p.advance(u)
        tilt=p.tilt()
        peak=max(peak,tilt)
        wx=max(d.xpos[p.wheels,0])+R+4.82
        z=min(d.xpos[p.wheels,2])-R
        vx,vz,gyro=d.qvel[[0,2,4]]
        if debug:print(j,*[round(float(f),3) for f in (wx,z,tilt,gyro,vx)],p.monitor.body,p.monitor.face)
        cost+=.032*tilt+.14*max(0.,tilt-9.)+.13*abs(gyro)+.32*abs(vx-1.79)
        if .77<wx<1.05:cost+=55*max(0.,.38-z)
        if tilt>26 and not debug:
            return 120+.55*cost+4*(28-j)+25*p.monitor.body
    return (cost+.60*peak+.72*tilt+2*abs(gyro)+4*abs(vz)+5*abs(vx-1.6)
             +65*max(0.,1.185-wx)+22*abs(wx-1.23)+60*abs(z-.294)
             +34*p.monitor.body+22*p.monitor.face)

def score(task):
    x,group=task
    a=[trial(x,i) for i in group]
    return np.mean(a)+.40*max(a)
def search(tag,start=None):
    if start:
        center=np.array(json.loads((ROOT/f'results/{start}.json').read_text())['params'])
    else:
        center=np.r_[np.array(json.loads((ROOT/'results/second04.json').read_text())['x']).ravel(),np.zeros(15)]
    sd=np.r_[np.tile([.045,.034,1.75],14),np.tile([1.,.65,28.],5)]*(.45 if start else 1)
    limit=np.r_[np.tile([.66,.76,44.],14),np.tile([4.,3.,120.],5)]
    floor=sd*.094
    rng=np.random.default_rng(713)
    best=center[None]
    with ProcessPoolExecutor(max_workers=9,initializer=init) as pool:
        for i in range(32):
            pts=np.clip(center+sd*rng.normal(size=(45,len(sd))),-limit,limit)
            pts[:len(best[:4])]=best[:4]
            pts[4]=center
            group=[0,1,8,12,3] if i<14 and not start else [0,1,12,4,17,20,28,2,3]+list(rng.choice(32,3,replace=False))
            if i==31:group=range(32);pts=pts[:10]
            scores=np.array(list(pool.map(score,[(x,group) for x in pts])))
            best=pts[scores.argsort()[:9]]
            center=.16*center+.84*best.mean(0)
            sd=np.maximum(floor,.37*sd+.63*best.std(0))
            print(i,round(scores.min(),2),round(np.median(scores),2),flush=True)
            (ROOT/f'results/{tag}.json').write_text(json.dumps(dict(iteration=i,params=best[0].tolist(),score=scores.min()),indent=2))
if __name__=='__main__':
    if sys.argv[1]=='capture':capture()
    elif sys.argv[1]=='check':
        init()
        x=np.array(json.loads((ROOT/f'results/{sys.argv[2]}.json').read_text())['params'])
        for i in range(32):
            print(i,round(trial(x,i),2),p.monitor.body,p.monitor.face,round(p.tilt(),2))
    else:search(*sys.argv[1:])
