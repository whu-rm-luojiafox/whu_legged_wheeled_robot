"""Full-field keyboard tests. Every case starts at rest. No state injection in flight."""
import argparse,itertools,json
from concurrent.futures import ProcessPoolExecutor
from drive import ROOT
import numpy as np
from live_control import Live, assist,twin,RADIUS

def case(params):
    seed,wait,mu,gas,key_at,sign,y,shift,policy=params
    original=twin.SPAWN
    location=(sign*abs(original[0]),y,np.pi if sign>0 else 0.)
    twin.SPAWN=location
    try:s=Live('T',seed,friction=mu,step_path=(ROOT/policy if policy else None))
    finally:twin.SPAWN=original
    p=s.p
    p.m.actuator_biasprm[6:8,0]=gas
    for _ in range(wait):s.tick()
    s.key('W')
    if shift:s.key('SHIFT')
    start=s.gap
    key=lift=cross=second=velocity=None
    peak=0.
    for j in range(269):
        if key is None and s.gap<=key_at:
            key=p.d.time
            s.key('7')
        if s.phase=='JUMP' and s.index==31:
            s.key('W',False)
            s.key('7',False)
        before=-sign*p.d.qvel[0]
        s.tick()
        if s.jump_time is not None:
            if velocity is None:velocity=float(before)
            peak=max(peak,p.tilt())
            if lift is None and s.wheel_bottom-s.launch_z>.005:lift=p.d.time
            if cross is None and s.gap<=0:cross=s.wheel_bottom
            if second is None and p.monitor.lower_first is not None and s.wheel_bottom>.205:second=p.d.time
            if peak>42 or p.d.time-s.jump_time>4:break
        elif j>=75:break
    a=p.monitor
    on_top=s.ledge is not None and assist.supported(p,s.ledge)
    clean=bool(s.button.count==2 and a and a.ok and not a.body and not a.face and peak<25 and p.tilt()<6 and on_top and
               1.08<-s.gap<2.68 and lift and second)
    fmt=lambda x:round(float(x),5) if x is not None else None
    return dict(seed=seed,wait=wait,mu=mu,gas=gas,key_at=key_at,sign=sign,y=y,shift=shift,policy=policy,
                hops=s.button.count,event=s.event,start=fmt(start),key=fmt(s.key_gap),launch=fmt(s.last_gap),vx=fmt(velocity),
                wait_s=fmt(s.jump_time-key if s.jump_time is not None else None),
                lift_s=fmt(lift-s.jump_time if lift else None),key_to_lift=fmt(lift-key if lift else None),
                first_height=fmt(cross),second_lift=fmt(second-s.jump_time if second else None),
                lower_contact=fmt(a.lower_ticks*.00125 if a else 0),body=bool(a and a.body),face=bool(a and a.face),
                crest=bool(a and a.crest),crest_back=bool(a and a.crest_back),upper_fill=fmt(a.fill if a else 0),
                peak=fmt(peak),end=fmt(p.tilt()),distance=fmt(-s.gap),end_speed=fmt(np.linalg.norm(p.d.qvel[:2])),
                ok=clean,clear=bool(clean and not a.crest and not a.crest_back))

def report(rows):
    print('n',len(rows),*[f'{k}={sum(r[k] for r in rows)}' for k in ('ok','clear','body','face','crest','crest_back')],flush=True)

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--screen',action='store_true')
    cli.add_argument('--holdout',action='store_true')
    cli.add_argument('--extended',action='store_true')
    cli.add_argument('--dest',required=True)
    cli.add_argument('--fresh',action='store_true',help='Independent randomized regression after pitch adjustment')
    a=cli.parse_args()
    cases=[]
    if a.screen:
        for i in range(0,101,20):
            path=f'runs/pair02/step_{i}.onnx'
            for j,wait in enumerate((0,15,35,55,75,110,160,300,0,35,75,180,0,20,70,200)):
                cases.append((31 if j<8 else 441+j,wait,[1.,.94,1.07][j//8+(j>=12)],100 if j<8 else (98 if j%2 else 102),.81,-1,0.,False,path))
    elif a.extended or a.fresh:
        rng=np.random.default_rng(991726 if a.fresh else 69277)
        for j in range(72):
            cases.append(((9450 if a.fresh else 8339)+j,int(rng.choice([0,20,40,110,235,358,451,550,700,850])),
                          float(rng.uniform(.9,1.1)),float(rng.uniform(97.,103.)),
                          float(rng.uniform(.67,1.06)),int(rng.choice([-1,1])),
                          float(rng.uniform(-.015,.015)),bool(j%2),None))
    elif a.holdout:
        for j,(sign,wait,offset) in enumerate(itertools.product((-1,1),(0,32,90,210),range(5))):
            cases.append((6510+j,wait,[1.,.94,1.05,.97,1.04][offset],[100,100,100,98,102][offset],
                          (.68,.85,1.,1.12,1.23)[offset],sign,[0.,0.,0.,.012,-.012][offset],bool(j%2),None))
    else:
        for j,(sign,wait) in enumerate(itertools.product((-1,1),(0,10,20,35,45,55,75,100,125,160,200,270))):
            cases.append((31,wait,1.,100.,(.65,.75,1.,1.2)[j%4],sign,0.,bool(j%2),None))
    with ProcessPoolExecutor(max_workers=7) as pool:
        rows=list(pool.map(case,cases))
    for policy in dict.fromkeys(r['policy'] for r in rows):
        print(policy,end=' ')
        report([r for r in rows if r['policy']==policy])
    (ROOT/f'results/{a.dest}.json').write_text(json.dumps(rows,indent=2,allow_nan=False))
