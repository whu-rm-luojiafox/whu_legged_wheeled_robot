"""Integrated native V10/V11 key tests. No telemetry feeds a control decision."""
import argparse,json
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import numpy as np
from explore11 import Preview11,ROOT,CONFIG
import incident11
from train_recover11 import PHOTOS

@lru_cache(None)
def view(version):
    return Preview11(reference=version=='v10')

def evaluate(job):
    version,kind,case=job
    viewer=view(version)
    idle=kind=='standing'
    if idle:
        cm,seed,force=case
        s=viewer.controller('1',seed)
        s.p.m.actuator_biasprm[6:8,0]=force
        s.op.length=cm*.01
        for _ in range(134):s.tick()
        assert not s.guard
    else:
        s,rows=incident11.restore(*case,viewer=viewer)
    rest=kind in ('jump','standing')
    r=s.recovery9
    p=s.p
    initial=p.d.qpos[:2].copy()
    axis=p.d.xmat[p.base,[0,3]].copy()
    events={}
    history=[]
    contacts={'guide':0.,'body':0.}
    anchor=[]
    activated=kind!='restart'
    drive=activated
    for i in range(400 if kind=='jump' else 310 if kind=='restart' else 200):
        if idle:
            if i in (0,2):s.key('7',i==0)
        elif i<len(rows) and (not activated or kind=='jump'):
            for k in rows[i]['keys']:
                if kind=='jump' and k[1:]!='7':continue
                s.key(k[1:],k[0]=='+')
                if k=='+R' and s.phase in ('SETTLING','RISE','RIGHTING'):activated=True
        s.tick()
        if not activated:continue
        if not drive and s.phase!='DRIVE':continue
        drive=True
        if not history:events['start']=i
        if s.phase=='LAND' and s.driver.active and not s.op.speed and not s.op.turn:
            anchor.append(s.driver.ref)
        for name,value in [('guard',s.guard),('recovery',r.active),('touch',s.support.landed),
                           ('ready',s.support.ready),('timeout',r.unconfirmed),('land',s.phase=='LAND'),
                           ('balanced',s.event=='BALANCED'),('rearm',s.event=='REARMED')]:
            if value:events.setdefault(name,i+1)
        for pair in s.trace9.pairs.values():
            key='guide' if pair['geom'].startswith('roller_') else 'body'
            contacts[key]=max(contacts[key],float(pair['peak_n']))
        dx=p.d.qpos[:2]-initial
        history.append([p.tilt(),np.linalg.norm(p.d.qvel[:2]),s.trace9.both/16,int(s.trace9.active),
                        dx@axis,np.linalg.norm(dx),p.d.qvel[:2]@axis])
    if not history:return dict(version=version,kind=kind,case=case,ok=False,phase=s.phase)
    h=np.asarray(history)
    end=h[-25:]
    stable=(len(end)==25 and s.phase=='DRIVE' and s.op.enabled and not s.guard and not r.active
            and max(end[:,0])<4. and end[:,1].mean()<.15 and np.mean(end[:,2])>.8 and not end[:,3].any())
    ok=stable and (not rest or ('balanced' in events and s.button.count==1))
    return dict(version=version,kind=kind,case=case,ok=bool(ok),stable=bool(stable),
                clean=bool(ok and 'guard' not in events and not sum(contacts.values())),
                phase=s.phase,events=events,reference_cm=round(s.op.length*100,3),
                ref_span_rad=float(np.ptp(anchor)) if anchor else None,
                strategy=getattr(s,'rearm7_tag',''),peak_tilt=h[:,0].max(),end_tilt=h[-1,0],
                end_position=h[-1,4],travel=h[:,5].max(),backward=max(0.,-h[:,4].min()),
                min_v=h[:,6].min(),peak_n=contacts)

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--tag',required=True)
    parser.add_argument('--workers',type=int,default=3)
    args=parser.parse_args()
    out=ROOT/f'results/landing11_{args.tag}.json'
    if out.exists():raise FileExistsError(out)
    cfg=CONFIG.read_bytes()
    tasks={'jump':[(72,420.62)],'restart':[(57,81.10),(61,84.14)],'guide':PHOTOS,
           'standing':[(cm,611200+i,force) for i,cm in enumerate((17,18,19,20,21,22,23,25,27,30,32,34))
                       for force in (97.,103.)]}
    report=dict(config=json.loads(cfg),cases=[])
    with ProcessPoolExecutor(args.workers) as pool:
        for kind,cases in tasks.items():
            for version in ('v10','v11'):
                rows=list(pool.map(evaluate,[(version,kind,case) for case in cases]))
                report['cases'].extend(rows)
                print(kind,version,sum(x['ok'] for x in rows),len(rows),
                    [(x['case'][0],round(x.get('backward',0),3),round(x.get('peak_tilt',0),1),x.get('strategy'))
                     for x in rows if not x['ok'] or kind!='standing'],flush=True)
    assert cfg==CONFIG.read_bytes()
    with out.open('x') as f:json.dump(report,f,allow_nan=False,indent=2,default=float)
