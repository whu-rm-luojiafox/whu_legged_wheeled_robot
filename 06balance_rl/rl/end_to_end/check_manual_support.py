"""Independent 50 Hz support regression. Contact truth labels data after rollout.

Use --controller live_control:Live for the original keyboard path or pass the
manual V3 controller. The estimator receives the same five signals in both.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from importlib import import_module
import json
import numpy as np
from drive import ROOT
from manual_support import Support

def estimate(p,obs,noise=None):
    d=p.d
    m=d.xmat[p.base]
    signals=(d.sensor('chassis_gyro').data,[-m[6],m[8],m[7]],d.qpos[p.qp],
             d.qvel[p.qv],d.sensor('chassis_accel').data)
    if noise is not None:
        # Illustrative independent white noise. These are not measured IMU specs.
        signals=[np.asarray(x)+noise.normal(0.,std,len(x)) for x,std in
                 zip(signals,(.01,.001,.002,.08,.6))]
    obs.update(*signals)

def run(case):
    controller,course,n,shift,height,held,seed,noisy=case
    module,cls=controller.split(':')
    rng=np.random.default_rng(seed)
    noise=np.random.default_rng(seed+1200) if noisy else None
    s=getattr(import_module(module),cls)(course,seed=seed,friction=float(rng.uniform(.92,1.08)))
    p=s.p
    p.m.actuator_biasprm[6:8,0]=float(rng.uniform(98,102))
    s.op.length=height
    for _ in range(95):s.tick()
    if n:
        s.key('W')
        if shift:s.key('SHIFT')
        if n<0:
            # This line chooses a repeatable time for the *test operator* to
            # ask for a jump. No distance is passed to the controller.
            axis=int(course=='J')
            face=5.405 if axis else p.edge
            gap=.34*(2.2 if shift else 2.)
            for _ in range(210):
                if face-max(p.d.xpos[p.wheels,axis])-.068<=gap:break
                s.tick()
        else:
            for _ in range(n):s.tick()
    segments=[]
    s.key('7')
    if not held:s.key('7',False)
    last=0
    for j in range(230):
        if course!='1' and ((controller=='live_control:Live' and s.phase=='PRELOAD') or
                            (s.phase=='JUMP' and s.index==6)):s.key('W',False)
        if j==165 and held:s.key('7',False)
        s.tick()
        if s.button.count>last:
            last=s.button.count
            obs=Support()
            seg=[]
            segments.append(seg)
        if not segments:continue
        estimate(p,obs,noise)
        f=s.footing
        seg.append((obs.airborne,obs.landed,obs.ready,
                    f.flew,f.touch is not None,sum(f.recent)>=24,f.impact))
    rows=[]
    for seg in segments:
        a=np.asarray(seg)
        def first(i):
            return int(np.flatnonzero(a[:,i])[0]) if a[:,i].any() else None
        air,land,ready,free,touch=map(first,range(5))
        # Some stance transitions produce one isolated contact-free sample.
        # Compare the first event only when truth has a corresponding interval.
        false_air=air is not None and (free is None or air<free)
        false_land=land is not None and (touch is None or land<touch)
        false_ready=ready is not None and (touch is None or ready<touch or not a[ready,5])
        latency=lambda x:20*(x-touch) if x is not None and touch is not None else None
        rows.append(dict(air=air,land=land,ready=ready,free=free,touch=touch,frames=len(seg),
                         land_delay_ms=latency(land),ready_delay_ms=latency(ready),
                         false_air=false_air,false_land=false_land,false_ready=false_ready,
                         body=bool(a[:,6].any())))
    return dict(course=course,n=n,shift=shift,height=height,held=held,seed=seed,hops=rows)

def negative_checks():
    still=[0.]*6
    z=[0.,0.,0.]
    q=[-.2,0.,.6]*2
    def frame(s,a,v,z_acc,accel=True):
        s.update(z,[0.,1.,0.],a,v,[0.,0.,z_acc] if accel else None)
    def simulate():
        s=Support()
        for _ in range(40):frame(s,q,still,9.81)
        assert not (s.airborne or s.landed or s.ready)
        for _ in range(3):frame(s,[.23,0.,.4]*2,[6.,0.,-3.]*2,18.)
        for _ in range(3):frame(s,[-.6,0.,.8]*2,[-6.,0.,8.]*2,1.)
        assert s.airborne
        frame(s,q,[5.,0.,-3.]*2,1.)
        return s
    for mode in ('unloaded','left','right','missing','invalid'):
        s=simulate()
        for _ in range(3):
            velocity=[-4.,0.,3.]*2
            if mode=='left':velocity[:3]=still[:3]
            if mode=='right':velocity[3:]=still[3:]
            frame(s,q,velocity,0. if mode=='unloaded' else np.nan if mode=='invalid' else 20.,mode!='missing')
        for _ in range(80):frame(s,q,still,9.81)
        assert not s.ready and not s.landed,mode
        if mode in ('invalid','missing'):assert s.fault
    s=simulate()
    for _ in range(2):frame(s,q,[-4.,0.,3.]*2,19.)
    assert s.landed and not s.ready
    for _ in range(5):frame(s,q,still,9.81)
    assert s.ready
    frame(s,q,still,0.)
    assert not s.ready
    s.reset()
    assert not s.airborne and not s.landed and not s.ready and not s.fault

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--controller',default='live_control:Live')
    parser.add_argument('--tag',default='baseline')
    parser.add_argument('--workers',type=int,default=3)
    parser.add_argument('--small',action='store_true')
    parser.add_argument('--active',action='store_true',help='Press close to the step for immediate launch')
    parser.add_argument('--noise',action='store_true',help='Add illustrative noise to the observer only')
    args=parser.parse_args()
    negative_checks()
    cases=[('1',n,b,.22,False) for b in [False,True] for n in [0,26,48,90,155]]
    cases+=[('1',n,False,h,False) for h in [.17,.28,.34] for n in [0,160]]
    cases+=[('1',n,b,.22,True) for n in [0,45,151] for b in [False,True]]
    cases+=[(c,n,b,.22,False) for c in ('9','J') for b in (False,True)
            for n in ([-1] if args.active else [120,147])]
    if args.small:cases=cases[::3]
    jobs=[(args.controller,*case,6801+j,args.noise) for j,case in enumerate(cases)]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:rows=list(pool.map(run,jobs))
    hops=[h for row in rows for h in row['hops']]
    totals=dict(cases=len(cases),hops=len(hops),truth=sum(h['touch'] is not None for h in hops))
    totals.update({k:sum(h[k] is not None for h in hops) for k in ('air','land','ready')})
    totals.update({k:sum(h[k] for h in hops) for k in ('false_air','false_land','false_ready','body')})
    dest=ROOT/f'results/manual_support_{args.tag}.json'
    dest.write_text(json.dumps(dict(controller=args.controller,noise=args.noise,totals=totals,rows=rows),indent=2,
                              default=lambda x:x.item(),allow_nan=False),encoding='utf8')
    print(totals)
    for row in rows:
        if not row['hops'] or any(h['ready'] is None or h['false_air'] or h['false_land'] or h['false_ready'] for h in row['hops']):
            print(row)
    assert totals['hops'] and not any(totals[k] for k in ('false_air','false_land','false_ready'))
