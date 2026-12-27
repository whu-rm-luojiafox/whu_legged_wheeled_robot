"""Physical key events and independent rollout matrix. No scene reset at takeoff."""
from concurrent.futures import ProcessPoolExecutor
import argparse,itertools,json
from drive import ROOT
from live_control import Live

def case(args):
    k,v,h,seed,mu,key_offset,model=args
    path=ROOT/'runs'/model if model else None
    s=Live(k,seed=seed,friction=mu,step_path=path)
    s.op.length=h
    s.key('W')
    if v>2:s.key('SHIFT')
    for i in range(240):
        if s.gap-s.goal_gap<=key_offset and s.ready:break
        s.tick()
    s.key('7')
    s.key('7',False)
    peak=0.
    before=None
    for j in range(280):
        if s.jump_time is not None and 'W' in s.op.held:
            if (k=='J' and s.phase=='JUMP') or (k!='J' and s.p.monitor.first is not None and s.p.d.time-s.p.monitor.first>=.6):
                s.key('W',False)
        if s.phase=='ARMED':before=float(s.p.d.qvel[1 if k=='J' else 0])
        s.tick()
        peak=max(peak,s.p.tilt())
        if peak>50 or (s.jump_time is not None and s.p.d.time-s.jump_time>=4.):break
    a=s.p.monitor
    ok=bool(a and a.ok and not a.body and not a.face and peak<25 and s.p.tilt()<6 and s.p.on_top())
    stop_speed=float((s.p.d.qvel[0]**2+s.p.d.qvel[1]**2)**.5)
    return dict(course=k,v=v,h=h,seed=seed,mu=mu,key_margin=key_offset,model=model,approach=before,
                key=s.key_gap,crouch=s.last_gap,event=s.event,peak=peak,end=s.p.tilt(),gap=s.gap,
                body=bool(a and a.body),face=bool(a and a.face),fill=a.fill if a else 0.,
                both_s=a.longest*.00125 if a else 0.,stop_speed=stop_speed,ok=ok)

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--course',default='9')
    cli.add_argument('--model')
    cli.add_argument('--dest',required=True)
    cli.add_argument('--nominal',action='store_true')
    cli.add_argument('--holdout',action='store_true')
    a=cli.parse_args()
    grid=[(31,1.,1.45),(724,.88,.75),(814,1.12,.38),(992,1.,.13)]
    if a.holdout:grid=[(1412,1.02,.25),(2338,.92,.95),(3301,1.08,1.12),(4398,.98,.51)]
    if a.nominal:grid=grid[:1]
    cases=[(k,v,h,seed,mu,offset,a.model) for k,v,h,(seed,mu,offset) in itertools.product(a.course,(2.,2.2),(.17,.22,.28,.34),grid)]
    with ProcessPoolExecutor(max_workers=5) as workers:
        rows=list(workers.map(case,cases))
    print('passed',sum(x['ok'] for x in rows),'of',len(rows),flush=True)
    for x in rows:
        if not x['ok']:print(x)
    (ROOT/'results'/(a.dest+'.json')).write_text(json.dumps(rows,indent=2,allow_nan=False))
