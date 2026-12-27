"""Flat-ground timing probe for W release/Shift changes. Forcing a prior below is offline only."""
from concurrent.futures import ProcessPoolExecutor
import json
import numpy as np
from live_control import Live, RADIUS, rolling_targets
from drive import ROOT


def case(c):
    n,action,delta,mode,seed,mu,gas=c
    s=Live(seed=seed,friction=mu)
    p=s.p
    p.m.actuator_biasprm[6:8,0]=gas
    s.key('W')
    if action in ('unshift','brake2'):s.key('SHIFT')
    for _ in range(n):s.tick()
    def toggle():
        if action=='shift':s.key('SHIFT')
        elif action=='unshift':s.key('SHIFT',False)
        else:s.key('W',False)
    if delta>=0:
        toggle()
        for _ in range(delta):s.tick()
    time=p.d.time
    v=s.op.speed
    wheel=RADIUS*p.d.qvel[p.qv[1::3]].mean()
    vx=p.d.qvel[0]
    gyro=p.d.qvel[4]
    x=p.d.xmat[p.base,6]
    op=s.op
    if mode=='key':
        s.key('7')
        s.key('7',False)
    else:
        if mode.endswith('w'):op.speed=wheel
        if mode.endswith('v'):op.speed=vx
        if mode.startswith('q'):
            s.quick=True
            s.start_step()
            s.stair=False
            p.monitor=None
        elif mode.startswith('r'):s.short_flat(rolling_targets(p,s.op))
        elif mode.startswith('p'):
            s.quick=False
            s.start_step()
            s.stair=False
            p.monitor=None
            s.op.held.add('W')
            s.release_requested=action in ('brake','brake2')
        else:raise ValueError(mode)
    first=s.phase
    tilt=0.
    hit=False
    launch_v=None
    for i in range(184):
        if delta<0 and i==-delta:toggle()
        if i==110 and action in ('shift','unshift'):s.key('W',False)
        s.tick()
        if launch_v is None and s.lift_time is not None:launch_v=float(p.d.qvel[0])
        tilt=max(tilt,p.tilt())
        hit|=s.footing.impact
        if hit or tilt>28 or (s.jump_time is not None and p.d.time-s.jump_time>2.5):break
    lift=round((s.lift_time-time)*1000) if s.lift_time is not None else None
    return dict(n=n,action=action,delta=delta,mode=mode,seed=seed,mu=mu,gas=gas,v=v,wheel=wheel,vx=vx,gyro=gyro,x=x,
                first=first,event=s.event,launch_v=launch_v,lift=lift,tilt=tilt,end=p.tilt(),rise=s.peak,hit=bool(hit),
                ok=bool(lift is not None and s.peak>.20 and not hit and tilt<25. and p.tilt()<6 and s.phase=='DRIVE'))


def run(cases,dest,workers=5):
    with ProcessPoolExecutor(max_workers=workers) as pool:rows=list(pool.map(case,cases))
    (ROOT/f'results/coast_{dest}.json').write_text(json.dumps(rows,indent=2,allow_nan=False,default=float))
    for a,m in sorted(set((r['action'],r['mode']) for r in rows)):
        group=[r for r in rows if (r['action'],r['mode'])==(a,m)]
        print(a,m, sum(r['ok'] for r in group),len(group),[(r['delta'],round(r['tilt'],1),r['lift'],int(r['hit'])) for r in group],flush=True)



def step_case(c):
    velocity,tc,release,mode,seed,mu,gas=c
    s=Live('9',seed,friction=mu)
    p=s.p
    p.m.actuator_biasprm[6:8,0]=gas
    s.key('W')
    if velocity>2:s.key('SHIFT')
    early=max(0,release) if release!=99 else 0
    for _ in range(235):
        if s.gap<=tc*velocity+early*.02*velocity:break
        s.tick()
    if release==99:
        s.key('7')
        s.key('7',False)
        s.key('W',False)
        release=0
    elif release>=0:
        s.key('W',False)
        for _ in range(early):s.tick()
    gap=s.gap
    key=p.d.time
    op=s.op
    v=op.speed
    wheel=RADIUS*p.d.qvel[p.qv[1::3]].mean()
    vx=p.d.qvel[0]
    gyro=p.d.qvel[4]
    x=p.d.xmat[p.base,6]
    if mode=='key':
        if s.button.since is None:
            s.key('7')
            s.key('7',False)
    elif mode=='q':
        s.quick=True
        s.start_step()
        s.release_requested=release>=0
    elif mode in ('p','pr'):
        s.quick=False
        if mode=='pr':s.op.speed=velocity
        s.op.held.add('W')
        s.start_step()
        s.release_requested=release>=0
    first=s.phase
    notice=s.notice
    tilt=0.
    hit=False
    launch_v=None
    for i in range(195):
        if release<0 and i==-release:s.key('W',False)
        s.tick()
        if launch_v is None and s.lift_time is not None:launch_v=float(p.d.qvel[0])
        tilt=max(tilt,p.tilt())
        hit|=s.footing.impact
        if s.event in ('CANCELLED','REJECTED','TOO_LATE','UNSTABLE') or hit or tilt>28:break
    lift=round((s.lift_time-key)*1000) if s.lift_time is not None else None
    a=p.monitor
    return dict(velocity=velocity,tc=tc,release=c[2],mode=mode,seed=seed,mu=mu,gas=gas,v=v,wheel=wheel,vx=vx,gyro=gyro,x=x,gap=gap,
                first=first,event=s.event,notice=notice,launch_v=launch_v,lift=lift,tilt=tilt,end=p.tilt(),rise=s.peak,hit=bool(hit),face=bool(a and a.face),
                ok=bool(lift is not None and a and a.ok and not a.face and p.on_top() and not hit and tilt<25. and p.tilt()<6 and s.phase=='DRIVE'))


def step_run(cases,dest,workers=5):
    with ProcessPoolExecutor(max_workers=workers) as pool:rows=list(pool.map(step_case,cases))
    (ROOT/f'results/coast_{dest}.json').write_text(json.dumps(rows,indent=2,allow_nan=False,default=float))
    for a,m,v in sorted(set((r['tc'],r['mode'],r['velocity']) for r in rows)):
        group=[r for r in rows if (r['tc'],r['mode'],r['velocity'])==(a,m,v)]
        print(a,m,v,sum(r['ok'] for r in group),len(group),[(r['release'],round(r['tilt'],1),r['event']) for r in group if not r['ok']][:14],flush=True)

if __name__=='__main__':
    import sys
    name=sys.argv[1]
    if name=='brake_step':
        rng=np.random.default_rng(4787)
        cases=[(v,t,d,'pr',4620+j,float(rng.uniform(.87,1.14)),float(rng.uniform(97,103)))
               for v in (2.,2.2) for t in (.68,) for d in (1,2,3,4) for j in range(6)]
        step_run(cases,name,4)
        raise SystemExit
    if name=='gate':
        rng=np.random.default_rng(74842)
        cases=[(v,t,d,'q' if t<.5 else 'p',4382+j,float(rng.uniform(.87,1.14)),float(rng.uniform(97,103)))
               for v in (2.,2.2) for t in (.32,.34,.36,.68) for d in (0,1,2,3) for j in range(6)]
        step_run(cases,name,4)
        raise SystemExit
    if name=='step':
        step_run([(v,t,d,m,31,1.,100.) for v in (2.,2.2) for t in (.34,.49,.68) for m in ('key','p' if t>.65 else 'q') for d in (-10,-3,-1,99,0,1,3,5,7,10)],name)
        raise SystemExit
    if name=='stress':
        rng=np.random.default_rng(6419)
        cases=[(v,t,d,'q',2251+j,float(rng.uniform(.88,1.1)),float(rng.uniform(97,103))) for v in (2.,2.2) for t in (.325,.34,.37,.42,.49) for d in (0,2,5,8,10) for j in range(4)]
        step_run(cases,name)
        raise SystemExit
    args={'brake':(('brake',),('key','q','qw','p'),[0,1,2,3,4,5,7,10]),
          'shift':(('shift','unshift'),('key','q','p'),[-10,-3,-1,0,1,2,3,4,5,7,10])}
    acts,modes,deltas=args[name]
    run([(150,a,t,m,31,1.,100.) for a in acts for m in modes for t in deltas],name)
