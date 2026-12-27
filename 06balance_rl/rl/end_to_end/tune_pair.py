"""Inspect disturbance sensitivity and fit a launch correction using joint and IMU data."""
import numpy as np, json,sys
from concurrent.futures import ProcessPoolExecutor
from live_control import Live,assist,twin
from drive import ROOT
from double_feedback import load,features

def capture(i):
    wait=[0,13,35,55,75,110,160,300,350,550,800,200][i%12]
    mu=[1.,.94,1.07][i//12]
    s=Live('T',seed=31 if i<12 else 500+i,friction=mu)
    s.p.m.actuator_biasprm[6:8,0]=gas=100 if i<12 else 98 if i%2 else 102
    for _ in range(wait):s.tick()
    s.key('W')
    s.key('7')
    p=s.p
    for j in range(90):
        s.tick()
        if s.phase=='JUMP' and s.index==22:
            return p.d.qpos.copy(),p.d.qvel.copy(),p.d.qacc_warmstart.copy(),mu,s.last_u,gas
    return None

def init():
    global p,bank,policy,driver,trim
    s=Live('T')
    policy=twin.Rebound(1.8299987316131592)
    trim=json.loads((ROOT/'rl/double.json').read_text())['landing']
    p=s.p
    driver=s.driver
    with np.load(ROOT/'runs/pair_tune.npz') as f:bank=list(zip(*(f[k] for k in f.files)))

def trial(i,offset=None,stop=50,rule=None):
    load(p,bank[i],0.)
    p.monitor=assist.Landing(p,(np.array([1.,0.]),-4.02,.3),True)
    state=[]
    for j in range(22,stop):
        state.append([*features(p),p.d.qvel[0],max(p.d.xpos[p.wheels,0])+4.888,p.tilt(),p.d.ten_length[0]])
        if j<50:
            u=policy.command(p,j,policy.targets[j])
            if offset and j==offset[0]:
                u+=np.tile(offset[1],2)
            if rule:u=rule(state,j,u)
            if j>=44:
                a=3*((j-44)//2)
                c,e,w=trim[a:a+3]
                u+=np.array([c+e,w,c-e]*2)
        else:
            if j==50:
                driver.clear(trim[9],trim[10])
                u=None
            else:driver.speed=max(0.,driver.speed-.019)
            u=driver.step(p,(0.,0.,.22),u)
        p.advance(u)
    return np.stack(state)

def probe(i):
    a=trial(i)
    values=[]
    for j in range(23,30):
        for du in ([.012,0,.012],[0,1,0],[.012,0,-.012]):
            b=trial(i,(j,du))
            values.append(b[21,[0,8]]-a[21,[0,8]])
    return a,np.stack(values)

if __name__=='__main__':
    if 'capture' in sys.argv:
        with ProcessPoolExecutor(max_workers=7) as pool:states=[t for t in pool.map(capture,range(36)) if t is not None]
        np.savez(ROOT/'runs/pair_tune.npz',*map(np.stack,zip(*states)))
    init()
    with ProcessPoolExecutor(max_workers=8,initializer=init) as pool:
        rows=list(pool.map(probe,range(len(bank))))
    np.savez(ROOT/'runs/pair_probe.npz',*map(np.stack,zip(*rows)))
    # Estimate the pitch sine 14 ticks ahead, using sample 29 (22+7).
    x=np.stack([r[0] for r in rows])
    print('pitch_fit',np.linalg.lstsq(np.c_[x[:,7,:4],np.ones(len(x))],x[:,21,0],rcond=None)[0].tolist())
