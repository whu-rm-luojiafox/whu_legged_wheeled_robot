"""Native CPU V8/V9 manual key protocol. Never restores a stored trigger state."""
import os
os.environ['CUDA_VISIBLE_DEVICES']='-1'
os.environ['OMP_NUM_THREADS']='1'
os.environ['OPENBLAS_NUM_THREADS']='1'
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
import json
from functools import lru_cache
import numpy as np
import mujoco as mj
from check_drive6 import Score
from climb9 import attach,load,predict,ROOT
from explore7 import Preview7,ManualV7,trial_drive,rearm
from explore_perch8 import ManualPerch

@lru_cache(None)
def preview():
    return Preview7()

def cases():
    for edge in [5.3,5.35,5.4,5.45,5.5,2.55]:yield (31,edge,0.,1.,100.,False,False)
    for angle in [-5,-2,2,5]:yield (31,5.4,angle,1.,100.,False,False)
    yield (31,5.4,0.,1.,100.,True,False)
    yield (31,5.4,0.,1.,100.,False,True)

def fresh(n,seed):
    rng=np.random.default_rng(seed)
    for i in range(n):
        yield (seed+i,float(rng.uniform(2.4,5.6)),float(rng.uniform(-5,5)),
               float(rng.uniform(.90,1.10)),float(rng.uniform(96,104)),i%4==2,i%5==4)

def scenario(case,tag,drive=None):
    seed,edge,yaw,mu,gas,boost,steer=case
    view=preview()
    s=ManualV7('9',seed=seed,edge=edge,friction=mu)
    s.driver=trial_drive(s,view.model if drive is None else ROOT/drive)
    s.driver.rearm=rearm
    s.model7,s.gain7=view.actor,view.gain
    p=s.p
    p.m.actuator_biasprm[6:8,0]=gas
    a=np.deg2rad(yaw)/2
    mj.mju_mulQuat(p.d.qpos[3:7],np.array([np.cos(a),0.,0.,np.sin(a)]),p.d.qpos[3:7].copy())
    mj.mj_forward(p.m,p.d)
    if tag=='v8':s.perch=ManualPerch(s,False)
    else:
        param=load(ROOT/'runs'/tag)
        attach(s,lambda x:predict(param,x))
    return s

def tap(s,key):
    s.key(key)
    s.key(key,False)

def evaluate(case,tag,drive=None):
    seed,edge,yaw,mu,gas,boost,steer=case
    s=scenario(case,tag,drive)
    p=s.p
    sc=p.monitor=Score(p,'up10')
    for _ in range(100):s.tick()
    tap(s,'F')
    for _ in range(150):s.tick()
    if boost:s.key('SHIFT')
    s.key('W')
    a=s.perch
    guard=False
    overlaps=0
    tail=[]
    for t in range(351):
        if steer and t in (30,31):s.key('D',t==30)
        s.tick()
        guard|=s.guard
        overlaps+=int(a.k>0 and a.armed and s.drop_index>=0)
        tail.append((min(p.d.xpos[p.wheels,0])-edge,p.tilt(),p.d.qvel[0],p.d.qvel[5]))
        if a.start is not None and p.d.time-a.start>1.699:break
        if a.start is None and s.guard:break
    x,tilt,v,yawrate=np.array(tail[-15:]).T
    support=sum(sc.support)/240.
    crossed=min(x)>.2
    active=a.start is not None
    recovered=(crossed and active and support>=.8 and max(tilt)<=6.
               and np.mean(abs(v-(2.2 if boost else 2.)))<=.35 and np.mean(abs(yawrate))<=.5
               and not guard and s.drop_index<0 and s.phase=='DRIVE' and not s.button.count)
    return dict(case=case,actor=tag,triggered=active,k=a.k,phase=getattr(a,'state','v8'),
                reason=getattr(a,'reason',''),guard=bool(guard),crossed=bool(crossed),
                overlap=overlaps,blocked_drop=getattr(a,'blocked_drop',0),
                recovered=bool(recovered),clean=bool(recovered and not sc.n),
                peak_N=round(sc.peak,2),contact_ms=sc.n*1.25,impulse_Ns=round(sc.impulse,3),
                first=sc.first,parts=sorted(sc.parts),tail_deg=round(max(tilt),3),
                support=round(support,4),x=round(float(x[-1]),4))

def controls(tag,drive):
    case=list(cases())[2]
    s=scenario(case,tag,drive)
    for _ in range(100):s.tick()
    first=s.op.length
    tap(s,'F')
    tap(s,'D')
    assert s.perch.armed
    tap(s,'F')
    assert not s.perch.armed and s.op.length==first
    tap(s,'F')
    tap(s,'7')
    assert not s.perch.armed and s.phase in ('PRELOAD','JUMP')
    s=scenario(case,tag,drive)
    for _ in range(100):s.tick()
    tap(s,'F')
    for _ in range(150):s.tick()
    s.key('W')
    for _ in range(265):
        s.tick()
        if s.perch.k==4:break
    assert s.perch.k==4
    tap(s,'R')
    tap(s,'F')
    assert not s.op.enabled and not s.perch.armed
    original=s.p.substep
    force=[]
    def observe():
        original()
        force.append(float(abs(s.p.d.actuator_force[:6]).max()))
    s.p.substep=observe
    for _ in range(25):s.tick()
    assert max(force)==0. and len(force)==400
    return dict(power_off_check=max(force),substeps=len(force),checks=['steer','cancel','7','R','F_while_off'])

def summary(rows):
    stats={k:sum(bool(r[k]) for r in rows) for k in ('triggered','crossed','recovered','clean','guard','overlap','contact_ms')}
    stats.update(n=len(rows),peak_N=max(r['peak_N'] for r in rows),
                 median_ms=float(np.median([r['contact_ms'] for r in rows])),
                 ticks=dict(Counter(r['k'] for r in rows)))
    return stats

if __name__=='__main__':
    cli=ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--drive')
    cli.add_argument('--models',nargs='+',default=['v8','climb9a/policy.npz'])
    cli.add_argument('--fresh',type=int,default=0)
    cli.add_argument('--seed',type=int,default=960571)
    a=cli.parse_args()
    dest=ROOT/f'results/climb9_{a.tag}.json'
    if dest.exists() or not a.tag.isalnum():raise ValueError('Choose an unused alphanumeric tag')
    trials=list(fresh(a.fresh,a.seed) if a.fresh else cases())
    output=dict(protocol='100 idle, F, 150 idle, W (+ optional shift or D 20ms), monitor 1.7 s after trigger',
                drive=a.drive or str(preview().model.relative_to(ROOT)),sets={})
    for name in a.models:
        checks=controls(name,a.drive) if name!='v8' else {}
        rows=[evaluate(c,name,a.drive) for c in trials]
        stats=summary(rows)
        print(name,stats,flush=True)
        output['sets'][name]=dict(summary=stats,rows=rows,controls=checks,
                 sha256=sha256((ROOT/'runs'/name).read_bytes()).hexdigest() if name!='v8' else None)
    with dest.open('x') as f:json.dump(output,f,allow_nan=False,indent=2)
