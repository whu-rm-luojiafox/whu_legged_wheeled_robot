"""Native-MuJoCo keyboard replay for SHIFT accelerations on the 20 cm test step.

Use the integrated keyboard path with no overrides. No state edits during the run.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import numpy as np
import mujoco as mj
from check_free_routes import Live, trial, survey
from drive import ROOT

def approach(case):
    i,x0,yaw,gas,mu,wait,press,hold=case
    s=Live('9',seed=8100+i,friction=mu)
    p=s.p
    # Match check_free_routes: change only the spawn and episode parameters.
    p.d.qpos[:2]=(x0,.04)
    angle=np.pi+yaw
    mj.mju_mulQuat(p.d.qpos[3:7],np.array([np.cos(angle/2),0.,0.,np.sin(angle/2)]),p.d.qpos[3:7].copy())
    p.m.actuator_biasprm[6:8,0]=gas
    mj.mj_forward(p.m,p.d)
    for _ in range(wait):s.tick()
    s.key('W')
    s.key('SHIFT')
    for _ in range(190):
        if survey(p).gap<=press:break
        s.tick()
    initial=survey(p).gap
    s.key('7')
    s.key('7',False)
    peak=lift=0.
    for j in range(233):
        if s.phase=='JUMP' and s.index==hold:s.key('W',False)
        if s.phase=='PRELOAD':s.key('W',False)
        s.tick()
        peak=max(peak,p.tilt())
        lift=max(lift,s.wheel_bottom)
        if peak>36.:break
    a=p.monitor
    ok=(s.event=='TOP' and a and a.ok and not a.body and not a.face and not s.footing.impact
        and peak<20 and p.tilt()<6 and lift>.23 and s.footing.flew)
    return dict(case=case,gap=initial,peak=round(peak,3),tilt=round(p.tilt(),3),event=s.event,
                body=bool(s.footing.impact),face=bool(a and a.face),lift=round(lift,3),ok=bool(ok))


def run(i):
    return trial(('back',i)) if isinstance(i,int) else approach(i)


def cases(n,seed):
    rng=np.random.default_rng(seed)
    for i in range(n):
        yield (i,float(rng.uniform(12.07,12.33)),float(rng.uniform(-.047,.047)),
               float(rng.uniform(97.,103.)),float(rng.uniform(.90,1.1)),int(rng.integers(25,90)),
               1.70 if i%2 else 1.,[6,7,10,12][(i//2)%4])


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--mode',choices=('live',),default='live')
    cli.add_argument('--n',type=int,default=48)
    cli.add_argument('--seed',type=int,default=2452)
    cli.add_argument('--fixed',type=int,default=16)
    cli.add_argument('--workers',type=int,default=4)
    args=cli.parse_args()
    sample=[*range(1,4*args.fixed,4),*cases(args.n,args.seed)]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows=list(pool.map(run,sample))
    (ROOT/f'results/probe_ramp_{args.mode}_{args.seed}.json').write_text(json.dumps(rows,indent=2))
    for group in [rows[:args.fixed],rows[args.fixed:]]:
        print('ok',sum(r['ok'] for r in group),'of',len(group),'impacts',sum(r['body'] for r in group))
        for r in group:
            if not r['ok']:
                print(r.get('i',r.get('case')),r['event'],r['body'],r['peak'])
