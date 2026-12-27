"""V8 CPU-only validation. All geometry and force signals belong to the scorer.
Run from rl/end_to_end with python -B check_blind8.py --mode off --tag v7.
Use --mode release for the V7.1 reflex overlay. --model is a packed drive ONNX.
"""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS'):
    os.environ[key]='1'
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import json
from pathlib import Path
import re
from unittest.mock import patch

import mujoco as mj
import numpy as np
from check_climb71 import base, ROOT, default, ManualV7, attach
from drive import DT

SEED=80461907
TERRAIN={'up03':3,'up05':5}
ORDER=('up05','up03','up04','up06','stairs03','down10','down20','flat')
FOLLOW=(135,46,100)


def cases():
    rng=np.random.default_rng(SEED)
    # A new seed space. Use the same approach distribution across the single risers.
    heights=(22,18,28,24,30,20,26,32)
    for j in range(32):
        sign=-1 if j%4 in (0,3) else 1
        yaw=sign*float(rng.uniform(4.,9.) if j%3==1 else rng.uniform(0.,3.8))
        c=dict(seed=SEED+j,ref_cm=heights[j%8],yaw_deg=yaw,
               mu=float(rng.uniform(.86,1.1)),gas_N=float(rng.uniform(94,106)),
               wait_ticks=int(rng.integers(91,122)),edge_m=float(rng.uniform(2.12,2.50)),
               boost=(j%3==2))
        yield dict(c,name='up05')
        if j<12:
            for name in ('up03','up04','up06'):
                yield dict(c,name=name)
        if j<8:
            # The legacy five-riser course is only two metres wide.
            yield dict(c,name='stairs03',yaw_deg=yaw*.48)
            for name in ('down10','down20'):
                yield dict(c,name=name)
    for j,name in enumerate(('forward','fast','reverse','left','right','spin','spin_rev','height','idle')):
        yield dict(name=name,seed=SEED+100+j,ref_cm=22,yaw_deg=0.,mu=1.,gas_N=100.,
                   wait_ticks=110,edge_m=2.25,boost=name=='fast')


def follow(s,c):
    # Same state, no reinitialization. Inputs depend on elapsed ticks only.
    p=s.p
    score=p.monitor
    before=score.time
    s.key('W',False)
    if c['boost']:s.key('SHIFT',False)
    stages=[]
    for (stage,ticks) in zip(('stop','reverse','restop'),FOLLOW):
        if stage=='reverse':s.key('S')
        if stage=='restop':s.key('S',False)
        trace=[]
        start_x=p.d.qpos[0]
        guard=False
        for _ in range(ticks):
            s.tick()
            forward=p.d.xmat[p.base,[0,3]]
            v=float(p.d.qvel[:2]@forward/max(.01,np.linalg.norm(forward)))
            trace.append((v,float(p.d.qvel[5]),float(p.tilt()),min(p.d.xpos[p.wheels,0])))
            guard|=bool(s.guard)
        a=np.array(trace)
        if not np.isfinite(a).all():raise ValueError('Nonfinite post-crossing trace')
        tail=a[-15:]
        support=sum(score.support)/score.support.maxlen
        dx=float(p.d.qpos[0]-start_x)
        success=(not guard and not s.button.count and s.phase=='DRIVE' and s.drop_index<0
                 and min(a[:,3])>c['edge_m'] and max(a[:,2])<=45.
                 and max(tail[:,2])<=6 and support>=.80 and np.abs(tail[:,1]).mean()<=.35)
        if stage=='reverse':
            # At 0.03 m/s per 20 ms, the last 300 ms request averages -1.17 m/s.
            success=success and tail[:,0].mean()<-.65 and dx<-.20
        else:
            success=success and np.abs(tail[:,0]).mean()<=.18
        stages.append(dict(stage=stage,ok=bool(success),guard=guard,dx=round(dx,4),
                           tail_v=round(float(tail[:,0].mean()),4),
                           tail_abs_v=round(float(np.abs(tail[:,0]).mean()),4),
                           tail_tilt=round(float(max(tail[:,2])),3),support=round(support,4),
                           min_axle_x=round(float(min(a[:,3])),3)))
    if score.time-before!=sum(FOLLOW)*round(DT/score.dt):raise RuntimeError('Missing substeps')
    return stages


def run(job):
    c,mode,model=job
    name=c['name']
    setup=base.setup
    create_xml=base.arena.spring_model
    status={'s':None,'max_y':0.,'max_x':-np.inf,'actions':Counter()}
    # Widen and extend the 5 cm deck (incl. braking allowance) before compilation.
    # Preserve its leading edge, thickness, contacts and vertical position.
    def terrain(source):
        xml=create_xml(source)
        if name=='up05':
            xml.find("worldbody/geom[@name='step']").set('size','5 3 .1')
        elif name not in base.FLAT and name!='stairs03':
            xml.find("worldbody/geom[@name='step']").set('size','2 3 .1')
        return xml
    def capture(row,path):
        cfg=dict(row)
        if name=='up05':cfg['edge_m']+=3.
        s=setup(cfg,path)
        p=s.p
        if name=='up05':
            p.edge=row['edge_m']
            edge=p.d.geom_xpos[p.step_id,0]-p.m.geom_size[p.step_id,0]
            top=p.d.geom_xpos[p.step_id,2]+p.m.geom_size[p.step_id,2]
            if abs(edge-p.edge)>1e-7 or abs(top-.05)>1e-7:raise AssertionError('Wrong curb')
        if name=='stairs03':
            s.footing.surfaces.update(p.m.geom(f'riser{i}').id for i in range(1,5))
        if mode=='release':attach(s,path,'release')
        tick=s.tick
        def record():
            r=tick()
            axles=p.d.xpos[p.wheels,:2]
            status['max_x']=max(status['max_x'],float(max(axles[:,0])))
            status['max_y']=max(status['max_y'],float(max(abs(axles[:,1]))))
            action=getattr(s.driver,'assist','')
            if action:status['actions'][action]+=1
            return r
        s.tick=record
        status['s']=s
        return s
    with patch.object(base,'ManualV5',ManualV7),patch.dict(base.TERRAIN,TERRAIN),\
         patch.object(base.arena,'spring_model',terrain),patch.object(base,'setup',capture):
        row=base.run((c,model))
        s=status['s']
        p=s.p
        flat=name in base.FLAT
        def bounds():
            if flat:return True
            half_y=float(p.m.geom_size[p.step_id,1])
            in_lane=status['max_y']+.07<half_y
            if base.TERRAIN[name]<0:return in_lane
            return in_lane and status['max_x']+.07<p.d.geom_xpos[p.step_id,0]+p.m.geom_size[p.step_id,0]
        if not bounds():
            row['ok']=row['clean']=False
            row['fail'].append('bounds')
        if name=='up05':
            stages=follow(s,c)
            row.update(follow=stages,post_clean=bool(row['clean'] and all(a['ok'] for a in stages)
                       and p.monitor.n==0 and bounds()))
        row.update(lane_ok=bool(bounds()),max_axle_y=round(status['max_y'],4),
                   max_axle_x=round(status['max_x'],4),actions=dict(status['actions']),
                   whole_body_ms=round(p.monitor.n*p.monitor.dt*1000,3),
                   whole_peak_n=round(p.monitor.peak,2),whole_substeps=p.monitor.time)
        return row


def summary(rows):
    g=base.summary(rows)
    g['peak_n']=max(r['body_peak_n'] for r in rows)
    g['lane_exits']=sum(not r['lane_ok'] for r in rows)
    if all('follow' in r for r in rows):
        g['post_clean']=sum(r['post_clean'] for r in rows)
        g['post_stages_after_clean']={r['stage']:sum(q['clean'] and q['follow'][i]['ok'] for q in rows)
                                       for i,r in enumerate(rows[0]['follow'])}
    return g


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--tag',required=True)
    cli.add_argument('--workers',type=int,choices=(1,2,3),default=3)
    cli.add_argument('--mode',choices=('off','release'),default='off')
    cli.add_argument('--model',type=Path)
    cli.add_argument('--only',choices=ORDER)
    opt=cli.parse_args()
    if not re.fullmatch('[A-Za-z0-9_-]+',opt.tag):cli.error('Invalid tag')
    out=ROOT/f'results/blind8_{opt.tag}.json'
    if out.exists():raise FileExistsError(out)
    path=default() if opt.model is None else opt.model
    model=next((x.resolve() for x in (path,ROOT/path,ROOT/'runs'/path) if x.is_file()),None)
    if model is None:cli.error('Cannot find model')
    if base.routing(model)!='landing62':cli.error('Supply a packed landing62 drive combo')
    digest=sha256(model.read_bytes()).hexdigest()
    group=lambda c:'flat' if c['name'] in base.FLAT else c['name']
    tests=[c for c in cases() if opt.only is None or group(c)==opt.only]
    jobs=[(c,opt.mode,model) for c in tests]
    print(opt.mode,model,digest,len(jobs),flush=True)
    with ProcessPoolExecutor(opt.workers) as pool:
        rows=list(pool.map(run,jobs))
    if sha256(model.read_bytes()).hexdigest()!=digest:raise ValueError('Weights changed during run')
    stats={k:summary([r for r in rows if group(r)==k]) for k in ORDER if opt.only in (None,k)}
    data=dict(mode=opt.mode,model=str(model),model_sha256=digest,mujoco=mj.__version__,seed=SEED,
              suite='blind8-v1',script_sha256=sha256(Path(__file__).read_bytes()).hexdigest(),
              criteria='No jump key. check_drive6 clean + course bounds through W. '
              '5 cm additionally releases W for 2.70 s, S for 0.92 s then release S for 2 s. '
              'post_clean requires clean plus no contacts except wheels, supported, upright, '
              'stopped, reversed and stopped again. No guard. Geometry only for scoring.',
              scores=stats,rows=rows)
    with out.open('x',encoding='utf8') as f:json.dump(data,f,indent=2,allow_nan=False)
    for k,g in stats.items():print(k,g)
