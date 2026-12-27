"""Check red-road keyboard routing and isolated fast-prior launches in native MuJoCo."""
from concurrent.futures import ProcessPoolExecutor
import argparse
import json
from unittest.mock import patch
import numpy as np
from live_control import Live, assist, SPAWNS
from drive import ROOT
from road_fast import road_ready, road_approach


def run(case):
    mode,course,v,seed,wait,mu,gas,gap_key,y=case
    with patch.dict(SPAWNS, {'F':(5.77,y,np.pi/2)}):
        s=Live(course,seed=seed,friction=mu)
    p=s.p
    p.m.actuator_biasprm[6:8,0]=gas
    for _ in range(wait):s.tick()
    s.key('W')
    if v>2:s.key('SHIFT')
    def gap():
        return float(5.405-max(p.d.xpos[p.wheels,1])-.068)
    for i in range(240):
        if gap()<=gap_key:break
        s.tick()
    pressed=gap()
    t0=p.d.time
    edge=assist.find_ledge(p) if course=='F' else None
    matching=road_approach(p,edge)
    measured=assist.field_gap(p,edge) if edge is not None else pressed
    if mode=='isolated':
        for _ in range(30):
            if (assist.field_gap(p,edge) if edge else gap())<=.34*v:break
            s.tick()
    tilt=0.
    stand=bool(s.steady_quick())
    ready=road_ready(p,s.op)
    before=[float(x) for x in (gap(),p.d.xmat[p.base,6],p.d.xmat[p.base,7],p.d.qvel[4],
        .068*p.d.qvel[p.qv[[1,4]]].mean()-s.op.speed,p.d.qvel[1],p.d.xmat[p.base,3])]
    if mode=='isolated':
        s.quick=True
        s.ledge=edge
        s.key_gap=pressed
        s.key_time=t0
        s.start_step()
    else:
        s.key('7')
        s.key('7',False)
    first_lift=None
    for j in range(202):
        if s.phase=='JUMP' and s.index==6:s.key('W',False)
        s.tick()
        tilt=max(tilt,p.tilt())
        if s.jump_time is not None and s.lift_time is not None and first_lift is None:
            first_lift=round((s.lift_time-t0)*1000)
        if p.tilt()>32 or (s.jump_time is None and s.event in ['UNSTABLE','TOO_LATE','CANCELLED','REJECTED']):break
    a=p.monitor
    ok=bool(a and s.event=='TOP' and a.ok and not a.body and not a.face and
            not s.footing.impact and -1.97<gap()<-.08 and p.tilt()<6 and tilt<23 and first_lift)
    return dict(mode=mode,course=course,v=v,seed=seed,wait=wait,mu=mu,gas=gas,gap_key=gap_key,y=y,
                pressed=pressed,scan_gap=measured,matching=matching,stand=stand,ready=ready,
                before=before,launch=s.last_gap,lift_ms=first_lift,
                event=s.event,ok=ok,body=s.footing.name,face=bool(a and a.face),end_gap=gap(),
                end_tilt=p.tilt(),peak_tilt=tilt)


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--live',action='store_true')
    cli.add_argument('--n',type=int,default=12)
    cli.add_argument('--workers',type=int,default=5)
    cli.add_argument('--tag',default='')
    cli.add_argument('--late',action='store_true')
    cli.add_argument('--fresh',action='store_true')
    cli.add_argument('--shift-only',action='store_true')
    cli.add_argument('--alternate',action='store_true')
    args=cli.parse_args()
    mode='live' if args.live else 'isolated'
    rng=np.random.default_rng(722116 if args.alternate else 28127 if args.fresh else 84041)
    cases=[]
    for course in 'JF':
        for v in (2.,2.2):
            for i in range(args.n):
                seed=31 if i<3 else 13493+i
                mu,gas=(1.,100.) if i<3 else (float(rng.uniform(.90,1.10)),float(rng.uniform(97.,103.)))
                wait=[0,35,80,125][i%4]
                gap_key=[1.0,1.20,.315*v,.85][i%4]
                if args.late:gap_key=[.24,.26,.28,.30][i%4]*v+.025
                y=.2 if i<4 or course=='J' else float(rng.uniform(.15,1.15))
                if args.fresh or args.alternate:
                    seed=(23143 if args.alternate else 17382)+i
                    mu,gas=float(rng.uniform(.90,1.10)),float(rng.uniform(97.,103.))
                    wait=int(rng.integers(0,140))
                    gap_key=[.332*v,.35*v,.85,1.,1.2][i%5]
                if not args.shift_only or v>2:
                    cases.append((mode,course,v,seed,wait,mu,gas,gap_key,y))
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows=list(pool.map(run,cases))
    (ROOT/f'results/field_motion_{mode}{args.tag}.json').write_text(json.dumps(rows,indent=2))
    for course in 'JF':
        for v in (2.,2.2):
            group=[r for r in rows if r['course']==course and r['v']==v]
            print(course,v,len(group),{k:sum(r[k] for r in group) for k in ['ok','ready','matching','stand']})
            for r in group:
                if not r['ok']:
                    print(' ',r['seed'],r['event'],r['body'],round(r['peak_tilt'],1),np.round(r['before'],4))
