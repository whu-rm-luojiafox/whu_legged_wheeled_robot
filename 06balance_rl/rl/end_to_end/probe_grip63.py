"""Paired V6.2 dry-run. Alter sliding friction on the two tires only.
The actor still sees the ordinary IMU/encoder input. World contacts are
inspected by a read-only scoring hook, never by the controller.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from collections import Counter
from hashlib import sha256
import json
from unittest.mock import patch
import numpy as np
from drive import ROOT
import check_transition62 as jump
import check_chain61 as chain
import check_drop62 as drop
from manual_v5 import ManualV5
from explore6 import candidate

def jobs():
    for c in jump.cases():
        if c['scene']!='down16':continue
        for h in (20,25,30,35):
            yield ('jump', dict(c,scene=f'down{h}',height_cm=-h))
    for c in drop.cases():
        if c['drop_cm']==30:yield ('coast',c)
    for seed in (69301,69304):
        for ticks in (58,60,61,62,63,64,66):
            yield ('T',(ticks,seed))

def one(job):
    model,kind,c,level=job
    init=ManualV5.__init__
    seen=set()
    meta={}
    def create(s,*args,**kwargs):
        init(s,*args,**kwargs)
        p=s.p
        tires=set(map(int,p.wheel_geoms))
        base=float(p.m.geom_friction[p.wheel_geoms[0],0])
        value=base if level==0 else level
        meta.update(original=base,requested=value)
        p.m.geom_friction[list(tires),0]=value
        tick=s.tick
        def sample():
            result=tick()
            # Actual solver coefficient. Downsample for diagnostics only.
            for contact in p.d.contact:
                if contact.geom[0] in tires or contact.geom[1] in tires:
                    seen.add(round(float(contact.friction[0]),6))
            return result
        s.tick=sample
    with patch.object(ManualV5,'__init__',create):
        if kind=='jump':row=jump.run((c,model))
        elif kind=='coast':row=drop.run((c,model))
        else:row=chain.run((model,*c))
    return dict(group=kind,level=level,**meta,effective=sorted(seen),metrics=row)

def summary(rows):
    result={}
    for group in ('jump20','jump25','jump30','jump35','jump','coast','T'):
        subset=[r for r in rows if r['group']==group or (r['group']=='jump' and
                group=='jump'+str(-r['metrics']['height_cm']))]
        by={}
        for level in (0,1.2,1.4):
            cases=[r for r in subset if r['level']==level]
            key='base' if not level else str(level)
            z=[r['metrics'] for r in cases]
            if not level:ref=z
            p=[r['body_peak_n'] for r in z]
            by[key]=dict(total=len(z),passed=sum(r['ok'] for r in z),body=sum(f>0 for f in p),
                     peak_n=round(max(p),1),median_n=round(float(np.median(p)),1),
                     gained=sum(not a['ok'] and b['ok'] for a,b in zip(ref,z)),
                     lost=sum(a['ok'] and not b['ok'] for a,b in zip(ref,z)),
                     no_flight=sum('no_flight' in r['fail'] for r in z),
                     failures=dict(Counter(c for r in z for c in r['fail'])))
        result[group]=by
        print(group,[(key,s['passed'],s['body'],s['gained'],s['lost']) for key,s in by.items()],flush=True)
    return result

if __name__=='__main__':
    arg=argparse.ArgumentParser()
    arg.add_argument('--workers',type=int,default=4)
    opt=arg.parse_args()
    path=ROOT/'results/probe_grip63.json'
    if path.exists():raise FileExistsError(path)
    model=candidate(ROOT/'rl/drive62.json')
    batch=[(model,kind,c,mu) for kind,c in jobs() for mu in (0,1.2,1.4)]
    rows=[]
    print(len(batch),'runs',flush=True)
    with ProcessPoolExecutor(opt.workers) as pool:
        for n,r in enumerate(pool.map(one,batch)):
            rows.append(r)
            if (n+1)%24==0:print(n+1,flush=True)
    report=dict(sha256=sha256(model.read_bytes()).hexdigest(),levels='0=as built, other values set only two tire sliding coefficients',
                summary=summary(rows),rows=rows)
    with path.open('x') as fp:json.dump(report,fp,indent=2,allow_nan=False)
