"""Probe only the launch envelope of the centre controller, in native MuJoCo.
Use --batch integrated or --batch integrated_holdout for the current keyboard
controller. All modes starting with 'live' use only keyboard events. The latter
batch replays calibration perturbations and is not an unseen test set.
Modes 'force' and 'trim' bypass supervisor timing on a private plant after a
real W approach to diagnose how the trajectory changes outside the allowed
envelope. Do not count their results as installed-controller tests.
"""
from concurrent.futures import ProcessPoolExecutor
import argparse
import json
import numpy as np
from live_control import Live,SPAWNS,assist,twin
from drive import ROOT

def trial(job):
    n,hold,mode,wait,course,dx,seed,mu,gas,shift=job
    pos=(twin.SPAWN[0]-dx,0.,0.)
    old=twin.SPAWN
    original=SPAWNS['F']
    twin.SPAWN=pos
    SPAWNS['F']=pos
    try:s=Live(course,seed=seed,friction=mu)
    finally:twin.SPAWN=old;SPAWNS['F']=original
    p=s.p
    p.m.actuator_biasprm[6:8,0]=gas
    for _ in range(wait):s.tick()
    s.key('W')
    if shift:s.key('SHIFT')
    for _ in range(n):s.tick()
    edge=twin.centre(p)
    gap=twin.gap(p,edge) if edge is not None else -1.
    start=p.d.time
    info=dict(tick=n,hold=hold,mode=mode,wait=wait,course=course,dx=dx,seed=seed,mu=mu,gas=gas,shift=shift,
              gap=round(gap,4),vx=round(float(p.d.qvel[0]),3),ref=round(float(s.op.speed),3),
              wheel=round(.068*float(p.d.qvel[p.qv[[1,4]]].mean()),4),pitch=round(float(p.d.xmat[p.base,6]),5))
    info['roll_rate']=round(float(p.d.sensor('chassis_gyro').data[0]),6)
    info['wheel_split']=round(abs(.068*float(np.diff(p.d.qvel[p.qv[[1,4]]])[0])),6)
    if mode.endswith('_before'):s.key('W',False)
    s.key('7')
    info['keydown']=s.event
    if mode.startswith('live_') and mode.endswith('_after'):s.key('W',False)
    if not mode.startswith('live') and edge is not None and s.jump_time is None:
        s.pair_edge=edge
        s.ledge=edge
        s.key_gap=gap
        s.key_time=start
        s.start_pair()
        if mode.startswith('trim') and not (n==61 and '_' in mode):
            with np.load(twin.selected_pair()[1]) as z:
                s.path[:9,1::3]=z['path'][:9,1::3]+(s.op.speed-1.83)/.068
        if mode.endswith('_after'):s.key('W',False)
    if not hold:s.key('7',False)
    lift=None
    peak=0.
    face=body=False
    for i in range(203):
        if s.phase=='JUMP' and s.index==31:
            s.key('W',False)
            s.key('7',False)
        s.tick()
        if s.jump_time is None and s.phase!='ARMED' and not s.flat_wait:break
        peak=max(peak,p.tilt())
        body|=s.footing.impact
        if p.monitor is not None:face|=p.monitor.face
        if lift is None and s.lift_time is not None:lift=round(1000*(s.lift_time-start))
        if peak>35:break
    a=p.monitor
    gap_end=twin.gap(p,edge) if edge is not None else -1.
    landed=bool(a and a.ok and assist.supported(p,s.ledge) and p.tilt()<6. and peak<25 and
                not body and not face and s.button.count==1+int(hold) and lift and
                (1.08<-gap_end<2.68 if hold else .10<-gap_end<.75))
    info.update(lift_ms=lift,peak=round(peak,2),end=round(p.tilt(),3),distance=round(-gap_end,3),
                event=s.event,body=bool(body),face=bool(face),crest=bool(a and (a.crest or a.crest_back)),
                count=s.button.count,ok=landed)
    return info

def cases(batch):
    if batch=='integrated':
        return [(n,hold,'live_'+when,wait,course,0.,31,1.,100.,False)
                for wait,course in [(0,'T'),(0,'F'),(65,'T'),(125,'F')]
                for n in (61,62) for when in ('before','after') for hold in (True,False)]
    if batch=='integrated_holdout':
        return [(n,hold,'live_'+('before' if seed%2 else 'after'),wait,course,dx,seed,mu,gas,shift)
                for n,hold,_,wait,course,dx,seed,mu,gas,shift in cases('n62_holdout')]
    if batch=='release':
        return [(n,hold,m+'_'+when,wait,course,0.,31,1.,100.,False)
                for wait,course in [(0,'T'),(0,'F'),(65,'T'),(125,'F')]
                for n in (61,62) for when in ('before','after') for hold in (True,False)
                for m in (('live','trim') if not wait else ('trim',))]
    if batch=='default':
        return [(n,hold,mode,0,'T',0.,31,1.,100.,False) for n in (61,62,63,64,65,66,60,59,58,57,67)
                for mode in ['live','force','trim'] for hold in (True,False)]
    if batch=='n62_holdout':
        rng=np.random.default_rng(983721)
        ans=[]
        for i in range(72):
            wait=int(rng.choice([0,10,25,70,125,215,305]))
            mu=float(rng.uniform(.92,1.08))
            gas=float(rng.uniform(97.,103.))
            ans.extend((62,hold,'trim',wait,'F' if i%2 else 'T',0.,9702+i,mu,gas,bool(i%3)) for hold in (True,False))
        return ans
    if batch=='wider':
        rng=np.random.default_rng(260078)
        ans=[]
        for i in range(68):
            n=60+i%5
            wait=int(rng.choice([0,10,25,70,125,215]))
            dx=float([.59,.5618,.5331,.504,.474][n-60])
            aim=float(rng.uniform([.55,.54,.53,.56,.58][n-60],.64))
            dx=aim-dx-float(np.interp(wait,[0,10,25,70,125,215],[0,.010,.021,.037,.05,.058]))
            mu=float(rng.uniform(.92,1.08))
            gas=float(rng.uniform(97.,103.))
            ans.extend((n,hold,'trim',wait,'F' if i%2 else 'T',dx,8012+i,mu,gas,bool(i%3)) for hold in (True,False))
        return ans
    if batch=='n63' or batch=='n64':
        return [(int(batch[1:]),*j[1:]) for j in cases('n62')]
    if batch=='n62':
        return [(62,hold,'trim',wait,'F' if j%2 else 'T',dx,31+(j if j>=7 else 0),mu,gas,bool(j%2))
                for j,(wait,dx,mu,gas) in enumerate([(0,0,1,100),(10,0,1,100),(20,0,1,100),(40,0,1,100),
                (80,0,1,100),(150,0,1,100),(305,0,1,100)]+[(17*j,0,[.94,1.,1.05][j%3],(98,100,102)[(j//3)%3]) for j in range(16)])
                for hold in (True,False)]
    if batch=='distance':
        return [(n,hold,'trim',0,'T',dx,31,1.,100.,False)
                for n in (60,61,62,63,64,65) for dx in (-.015,.015,.045,.075,.105,.135) for hold in (True,False)]
    if batch=='wait':
        return [(n,hold,'force',wait,'F' if wait==0 else 'T',0.,31,1.,100.,False)
                for wait in (0,20,60,130,300) for n in (60,61,62,63,64,65) for hold in (True,False)]
    if batch=='offset':
        return [(n,hold,'force',0,'F',dx,31,1.,100.,False)
                for dx in (-.06,.03,.06,.09,.12) for n in (60,61,62,63,64,65) for hold in (True,False)]
    raise ValueError(batch)

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--batch',default='default')
    cli.add_argument('--workers',type=int,default=5)
    args=cli.parse_args()
    rows=[]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        for row in pool.map(trial,cases(args.batch)):
            rows.append(row)
            print(*[row[k] for k in ('tick','wait','dx','hold','mode','gap','vx','wheel','count','event','peak','body','face','ok')],flush=True)
    (ROOT/'results'/f'centre_window_{args.batch}.json').write_text(json.dumps(rows,indent=2)+'\n')
    if args.batch.startswith('integrated'):
        launched=[r for r in rows if r['count']>0]
        print('Invocations',len(rows),'accepted',len(launched),'landed',sum(r['ok'] for r in rows))
        assert all(r['mode'].startswith('live') for r in rows)
        if args.batch=='integrated':assert len(launched)==len(rows)
        assert launched and all(r['ok'] for r in launched)
