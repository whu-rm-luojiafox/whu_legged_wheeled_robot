"""W-only native MuJoCo checks around H5's 20-40 mm step transition.
python -B check_micro6.py --tag h5 [--model path/to/candidate.onnx]
Uses the three check_drive6 quick setup cases. No 7, no geometry in commands.
"""
import argparse
from drive6_runtime import routing
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import json
import math
from pathlib import Path
import re
from unittest.mock import patch
import xml.etree.ElementTree as ET

import numpy as np
import mujoco as mj
import check_drive6 as base
from drive import ROOT, selected, DT

STEPS_MM = {'up025': (25,1), 'up030': (30,1), 'up035': (35,1), 'four025': (25,4)}
PITCH = .35

def run(job):
    c,model=job
    name=c['name']
    mm,n=STEPS_MM[name]
    h=mm*.001
    edge=c['edge_m']
    original=base.arena.spring_model

    # Keep the same 4 m long platform as check_drive6. Add three top slabs
    # for the four-riser case before compiling the static collision geometry.
    def terrain(source):
        xml=original(source)
        world=xml.find('worldbody')
        attrs=world.find("geom[@name='step']").attrib
        for j in range(1,n):
            x0=edge+j*PITCH
            x1=edge+((j+1)*PITCH if j<n-1 else 4.)
            ET.SubElement(world,'geom',dict(attrs,name=f'top{j}',
                size=f'{(x1-x0)*.5} 1 {h*j*.5}',pos=f'{(x0+x1)*.5} 0 {h*(1+j*.5)}'))
        return xml
    with patch.dict(base.TERRAIN,{name:mm*.1}),patch.object(base.arena,'spring_model',terrain):
        s=base.setup(c,model)
        p=s.p
        score=p.monitor=base.Score(p,name)
    targets=[p.step_id]+[p.m.geom(f'top{i}').id for i in range(1,n)]
    score.surfaces.update(targets)
    score.target=targets[-1]
    for j,g in enumerate(targets):
        geo=p.m.geom(g)
        assert math.isclose(geo.pos[0]-geo.size[0],edge+j*PITCH)
        assert math.isclose(geo.pos[2]+geo.size[2],(j+1)*h)

    rows=[]
    guard=False
    ticks=180 if n>1 else 153
    for k in range(-c['wait_ticks'],ticks):
        if k==0:
            if c['boost']:s.key('SHIFT')
            s.key('W')
        s.tick()
        guard|=s.guard
        x=p.d.xmat[p.base]
        v=p.d.qvel[:2]@x[[0,3]]/max(.01,math.hypot(x[0],x[3]))
        rows.append((v,p.d.qvel[5],p.tilt(),min(p.d.xpos[p.wheels,0])))
    a=np.asarray(rows)
    if not np.isfinite(a).all():raise ValueError(c)
    assert score.time==len(rows)*round(DT/score.dt)
    tail=a[-15:]
    requested=2.2 if c['boost'] else 2.
    v_err=float(np.mean(abs(tail[:,0]-requested)))
    w_err=float(np.mean(abs(tail[:,1])))
    support=sum(score.support)/score.support.maxlen
    crossed=bool(min(tail[:,3])>edge+(n-1)*PITCH+.20)
    stuck=not crossed and bool(np.mean(abs(tail[:,0]))<.30)
    fail=[]
    if support<.8:fail.append('support')
    if guard:fail.append('guard')
    if max(a[:,2])>45 or max(tail[:,2])>6:fail.append('tilt')
    if s.phase!='DRIVE' or s.drop_index>=0:fail.append('phase')
    if s.button.count:fail.append('unrequested_jump')
    if v_err>.35:fail.append('speed')
    if w_err>.50:fail.append('yaw')
    if not crossed:fail.append('progress')
    if stuck:fail.append('stuck')
    return dict(**c,height_mm=mm,risers=n,drive_ticks=ticks,physics_steps=score.time,
                ok=not fail,clean=not fail and score.n==0,fail=fail,crossed=crossed,stuck=stuck,
                guard=bool(guard),drop_triggers=s.drop_count,peak_tilt=round(float(max(a[:,2])),3),
                tail_tilt=round(float(tail[:,2].mean()),3),target_v=requested,
                v_end=round(float(tail[:,0].mean()),4),x_end=round(float(tail[:,3].mean()),3),
                v_mae=round(v_err,4),yaw_mae=round(w_err,4),support=round(support,4),
                face_ms=round(score.face*score.dt*1000,3),body=bool(score.n),
                body_ms=round(score.n*score.dt*1000,3),longest_ms=round(score.longest*score.dt*1000,3),
                body_peak_n=round(score.peak,2),body_impulse_ns=round(score.impulse,4),
                peak_part=score.peak_geom,parts=sorted(score.parts),first=score.first)

def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--tag',required=True)
    cli.add_argument('--full',action='store_true',help='20 separate held-out approaches per terrain')
    cli.add_argument('--model',type=Path)
    cli.add_argument('--workers',type=int,default=3)
    args=cli.parse_args()
    if not re.fullmatch('[A-Za-z0-9_-]+',args.tag):cli.error('Invalid tag')
    suffix='_full' if args.full else ''
    output=ROOT/'results'/f'micro6_{args.tag}{suffix}.json'
    if output.exists():raise FileExistsError(output)
    path=args.model or selected()
    path=next((f.resolve() for f in (path,ROOT/path,ROOT/'runs'/path) if f.is_file()),None)
    if path is None:cli.error('Cannot locate ONNX file')
    digest=sha256(path.read_bytes()).hexdigest()
    conditions=[c for c in base.cases(False) if c['name']=='up02']
    if args.full:
        conditions=[]
        for i in range(20):
            seed=639400+i
            rng=np.random.default_rng(seed)
            conditions.append(dict(seed=seed,ref_cm=[22,20,22,26,30,22,18,32,24,28][i%10],
                yaw_deg=float(rng.uniform(-6.,6.)),mu=float(rng.uniform(.78,1.11)),
                gas_N=float(rng.uniform(93.,107.)),edge_m=float(rng.uniform(2.1,2.42)),
                wait_ticks=int(rng.integers(81,119)),boost=i%3==2))
    jobs=[(dict(c,name=name),str(path)) for name in STEPS_MM for c in conditions]
    with ProcessPoolExecutor(args.workers) as pool:
        rows=list(pool.map(run,jobs))
    assert sha256(path.read_bytes()).hexdigest()==digest
    summary={}
    for name in STEPS_MM:
        g=[r for r in rows if r['name']==name]
        summary[name]=base.summary(g)
        summary[name]['median']={k:round(float(np.median([r[k] for r in g])),4)
                      for k in ('peak_tilt','body_ms','body_peak_n','body_impulse_ns','support','v_mae')}
        print(name,summary[name])
    data=dict(model=str(path),sha256=digest,mujoco=mj.__version__,summary=summary,rows=rows,
              criteria='Same as check_drive6 v1. Single: 3.06 s. Four: 3.60 s at 35 cm pitch. W only, SHIFT for third seed. No 7. Last 300 ms: both wheels >20 cm beyond final edge, dual support >=80%, tilt <=6 deg, speed MAE <=.35 and yaw MAE <=.5. No guard or phase fault. Peak tilt <=45 deg. Clean additionally forbids any loaded nonwheel contact throughout. Simulated peak N is per point. Three fixed conditions, not an independent success rate.')
    data['routing']=routing(path)
    if args.full:
        data['criteria']=data['criteria'].split('Three fixed')[0].replace('SHIFT for third seed','SHIFT every third case')+'20 held-out conditions, seeds 639400 to 639419.'
    with output.open('x',encoding='utf8') as f:json.dump(data,f,indent=2,allow_nan=False)
    print(output)
if __name__=='__main__':main()
