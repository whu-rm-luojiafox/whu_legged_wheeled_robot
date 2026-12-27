"""V8 experimental high-stance curb. CPU MuJoCo CEM. Never connected to hardware."""
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import json
import time
import numpy as np
import mujoco as mj
from check_drive6 import Score
from explore7 import Preview7, ManualV7, trial_drive, rearm
from drive import ROOT, R

# Refit mean swing, differential compression and wheel velocity targets.
SEED=np.array([[.54,.12,18.],[1.04,.65,10.],[.78,.865,15.],[.37,.86,18.],[.19,.62,23.]])
STD=np.array([[.19,.18,10.]]*5)
CUTS=[3,6,10,13,17]

def trigger(s):
    d=s.driver
    p=s.p
    rate=p.d.sensor('chassis_gyro').data[1]
    speed=R*p.d.qvel[p.qv[1::3]]
    return (s.op.enabled and not s.guard and s.phase=='DRIVE' and not s.button.down and
            d.height>.285 and d.speed>1.2 and abs(d.turn)<.1 and
            rate>.55 and d.speed-np.mean(speed)>.52 and np.min(speed)<.86)

def targets(params):
    q=params.reshape(-1,3)
    if not np.isfinite(q).all():raise ValueError('Invalid candidate')
    if np.any((q<[-.2,-.06,-5.])|(q>[1.42,.92,40.])):raise ValueError('Out of bounds')
    return [np.array([a-b,w,a+b]*2) for (a,b,w),n in zip(q,np.diff([0,*CUTS])) for _ in range(n)]

def setup(trial):
    seed,h,edge,mu,gas,yaw,boost=trial
    view=Preview7()
    s=ManualV7('9',seed=seed,edge=edge,friction=mu)
    s.driver=trial_drive(s,view.model)
    s.driver.rearm=rearm
    s.version='preview7'
    s.model7,s.gain7=view.actor,view.gain
    s.op.length=h*.01
    p=s.p
    assert abs(p.m.geom_pos[p.step_id,0]-p.m.geom_size[p.step_id,0]-edge)<1e-5
    p.m.actuator_biasprm[6:8,0]=gas
    a=np.deg2rad(yaw)/2
    mj.mju_mulQuat(p.d.qpos[3:7],np.array([np.cos(a),0.,0.,np.sin(a)]),p.d.qpos[3:7].copy())
    mj.mj_forward(p.m,p.d)
    for _ in range(160):s.tick()
    if boost:s.key('SHIFT')
    s.key('W')
    return s

def snapshot(obj):
    return {k:v.copy() if hasattr(v,'copy') else v for k,v in vars(obj).items()
            if type(v) in (list,set,dict,np.ndarray,int,float,bool,np.float64,np.float32,str,type(None)) and k!='frames'}

@lru_cache(None)
def bank(trial):
    s=setup(trial)
    p=s.p
    for _ in range(216):
        s.tick()
        if trigger(s):break
    else:return None
    data={k:getattr(p.d,k).copy() for k in ('qpos','qvel','qacc_warmstart','ctrl')}
    states=[(obj,snapshot(obj)) for obj in (s,s.driver,s.op)]
    return s,data,states,p.d.time

def restore(trial):
    info=bank(trial)
    if info is None:return
    s,data,states,t=info
    p=s.p
    for obj,values in states:
        for k,v in values.items():
            if isinstance(v,np.ndarray):getattr(obj,k)[:]=v
            else:setattr(obj,k,v.copy() if hasattr(v,'copy') else v)
    for k,v in data.items():getattr(p.d,k)[:]=v
    p.d.time=t
    p.envelope.update()
    mj.mj_forward(p.m,p.d)
    p.d.qacc_warmstart[:]=data['qacc_warmstart']
    return s

def run(trial,params,training=True,trace=False):
    s=restore(trial) if training else setup(trial)
    if s is None:return {'loss':99.}
    p=s.p
    seq=targets(params) if params is not None else []
    score=p.monitor=Score(p,'up10')
    original=s.command
    k=0
    def cmd():
        nonlocal k
        u,on=original()
        if k<len(seq) and on and s.phase=='DRIVE' and not s.guard and not s.button.down:
            # Isolated skill arbitration. After the last sample the running H5 regains control.
            u=seq[k]
            k+=1
        return u,on
    d=p.d
    edge=trial[2]
    if not training:
        for _ in range(216):
            s.tick()
            if trigger(s) or s.guard:break
    active=bool(trigger(s))
    if active:s.command=cmd
    x0=float(d.qpos[0]-edge)
    rows=[]
    guard=s.guard
    for j in range(30 if training else 85):
        s.tick()
        wheels=d.xpos[p.wheels]
        a=np.array([min(wheels[:,0])-edge,min(wheels[:,2])-.068,d.qpos[0]-edge,
                    d.qpos[2],p.tilt(),d.qvel[0],d.qvel[4],d.ten_length[0],d.qpos[7],d.qpos[9]])
        rows.append(a)
        if trace:print(j,a.round(3),score.n,s.tilt_ticks,s.drop_index)
        guard|=s.guard
        if guard and training:break
    s.command=original
    x,z,c,h,tilt,v,rate,length,q1,q2=np.transpose(rows)
    forward=np.minimum(x,.32)
    progress=np.clip(z/.20,0.,1.)+2.*np.clip(x,-.24,.18)
    support=sum(score.support)/240.
    stable=(not guard and s.phase=='DRIVE' and s.drop_index<0 and min(x[-15:])>.2 and
            max(tilt[-15:])<=6 and np.mean(np.abs(v[-15:]-s.op.drive_speed))<=.35 and support>=.8)
    cost= (13*guard + .16*max(tilt)+.18*tilt[-1]+.1*abs(rate[-1])+6.*abs(v[-1]-1.7)/2
          +.0014*min(score.peak,6000.)+.018*score.impulse+.012*score.n
          -12*max(progress)-8*progress[-1]-7.*forward[-1]-4*support-7.*min(.28,c[-1]))
    return dict(loss=round(float(cost),4),trial=trial,trigger=active,x0=round(x0,4),
                guard=bool(guard),max_tilt=round(float(max(tilt)),2),tail_tilt=round(float(max(tilt[-15:])),2),
                x=round(float(x[-1]),4),x_peak=round(float(max(x)),4),rise=round(float(max(z)),4),support=round(float(support),3),
                passed=bool(stable),clean=bool(stable and not score.n),ms=score.n*1.25,
                peak=round(float(score.peak),1),impulse=round(float(score.impulse),1),parts=sorted(score.parts),
                count=s.button.count,drop=s.drop_count,commands=k)

def loss(job):
    case,params=job
    return run(case,params)['loss']

CASES=[(31,32,2.55,1.,100.,0,False),(32,33,2.42,.98,99.,0,False),(33,31,2.38,1.03,102.,0,False)]
if __name__=='__main__':
    cli=ArgumentParser()
    cli.add_argument('--tag',default='perch8a')
    cli.add_argument('--iters',type=int,default=22)
    cli.add_argument('--pop',type=int,default=24)
    cli.add_argument('--resume',default='')
    a=cli.parse_args()
    dest=ROOT/'runs'/a.tag
    dest.mkdir(exist_ok=False)
    mean,scale=SEED.copy(),STD.copy()
    if a.resume:
        mean=np.array(json.loads((ROOT/a.resume).read_bytes())['best'])
        scale*=.55
    rng=np.random.default_rng(885493)
    start=time.perf_counter()
    best=1e5
    with ProcessPoolExecutor(3) as pool:
        for it in range(a.iters):
            cand=(mean+scale*rng.normal(size=(a.pop,5,3))).clip([-.2,-.06,-5],[1.42,.92,40])
            cand[0]=mean
            jobs=[(case,params) for case in CASES for params in cand]
            loss_matrix=np.array(list(pool.map(loss,jobs,chunksize=a.pop))).reshape(-1,a.pop)
            costs=loss_matrix.mean(0)+.2*loss_matrix.max(0)
            winners=cand[costs.argsort()[:5]]
            mean=.2*mean+.8*winners.mean(0)
            scale=.25*scale+.75*np.maximum(winners.std(0),[.026,.025,1.2])
            if costs.min()<best:
                best=costs.min()
                champion=cand[costs.argmin()]
            elapsed=round(time.perf_counter()-start,2)
            print(it,elapsed,round(best,3),loss_matrix[:,costs.argmin()],flush=True)
            with (dest/f'iter_{it}.json').open('x') as f:
                json.dump(dict(iter=it,cases=CASES,cuts=CUTS,best=champion.tolist(),cost=best,
                               mean=mean.tolist(),costs=loss_matrix.tolist(),elapsed=elapsed),f,allow_nan=False,indent=2)
