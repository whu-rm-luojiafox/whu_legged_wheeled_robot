"""Native CPU, keyboard-only drive regression. All geometry and impulses are offline scores.
Run python -B check_drive6.py --tag h5 --quick or --full [--model path/to/drive.onnx].
No controller manifests, safety limits, firmware or hardware are changed.
"""
import argparse
from drive6_runtime import routing
from collections import Counter, deque
from concurrent.futures import ProcessPoolExecutor
import hashlib
import json
import math
from pathlib import Path
import re
from unittest.mock import patch
import xml.etree.ElementTree as ET

import numpy as np
import mujoco as mj

import arena
from drive6_runtime import trial_drive
from drive import DT, Drive, ROOT, selected
from live_control import STEPS
from manual_v5 import ManualV5

# Signed height is the change in floor height, cm per riser.
TERRAIN = {'up02':2, 'up04':4, 'up06':6, 'up10':10, 'stairs03':3,
           'down04':-4, 'down10':-10, 'down20':-20}
FLAT = ('forward','reverse','left','height','right','spin','idle','fast','spin_rev')
def cases(full):
    # Explicit nominal command cases always included. Quick and full use disjoint seeds.
    designs = ([(22,0,False),(20,4,False),(28,-4,True),(32,0,False),(22,-6,False),
                (24,6,True),(18,0,False),(30,-3,False),(22,2,True),(26,0,False)]
               if full else [(22,0,False),(28,-4,False),(22,4,True)])
    for j,(h,yaw,boost) in enumerate(designs):
        seed=(168100 if full else 164100)+j
        rng=np.random.default_rng(seed)
        mu,gas,x,wait=(1.,100.,2.25,100) if not j else (
            float(rng.uniform(.78,1.11)),float(rng.uniform(93,107)),float(rng.uniform(2.10,2.42)),int(rng.integers(81,119)))
        for name in list(TERRAIN)+list(FLAT):
            if name in FLAT and (j >= (3 if full else 1) or (not full and name not in FLAT[:4])):continue
            if not full and name in ('down04','down20','up10') and j>0:continue
            if not full and name in ('stairs03','up06','down10') and j>1:continue
            yield dict(name=name,seed=seed,ref_cm=22 if name=='height' else h,
                       yaw_deg=yaw if name in TERRAIN else 0,mu=mu,gas_N=gas,
                       edge_m=x,wait_ticks=wait,boost=bool(boost and name in TERRAIN or name=='fast'))

def setup(c,model):
    name=c['name']
    height=TERRAIN.get(name,0)*.01
    edge=c['edge_m']-(4. if height<0 else 0.)
    course='8' if height else '1'
    original=arena.spring_model
    def terrain(source):
        xml=original(source)
        if name=='stairs03':
            world=xml.find('worldbody')
            attrs=world.find("geom[@name='step']").attrib
            for i in range(1,5):
                lo,hi=edge+.35*i,edge+(.35*(i+1) if i<4 else 4.)
                top=(i+1)*height
                ET.SubElement(world,'geom',dict(attrs,name=f'riser{i}',size=f'{(hi-lo)/2} 1 {height/2*i}',
                                  pos=f'{(lo+hi)/2} 0 {(top+height)/2}'))
        return xml
    with patch.dict(STEPS,{'8':(STEPS['8'][0],abs(height))}),patch.object(arena,'spring_model',terrain):
        s=ManualV5(course,seed=c['seed'],edge=edge,friction=c['mu'])
    s.driver=trial_drive(s,model)
    p=s.p
    p.m.actuator_biasprm[6:8,0]=c['gas_N']
    p.d.qpos[2]+=max(0.,-height)
    a=math.radians(c['yaw_deg'])/2
    mj.mju_mulQuat(p.d.qpos[3:7],np.array([math.cos(a),0.,0.,math.sin(a)]),p.d.qpos[3:7].copy())
    mj.mj_forward(p.m,p.d)
    s.op.length=c['ref_cm']/100
    return s

class Score:
    """Observe all physical substeps; no contact data goes to the policy."""
    def __init__(self,p,name):
        self.dt=p.m.opt.timestep
        self.surfaces={p.floor_id,p.step_id}
        self.target=p.step_id if TERRAIN.get(name,0)>0 else p.floor_id
        if name=='stairs03':
            self.surfaces.update(p.m.geom(f'riser{i}').id for i in range(1,5))
            self.target=p.m.geom('riser4').id
        self.bits={int(g):1<<j for j,g in enumerate(p.wheel_geoms)}
        self.force=np.zeros(6)
        self.n=self.streak=self.longest=self.time=self.face=0
        self.peak=self.impulse=0.
        self.parts=set()
        self.first=self.peak_geom=None
        self.support=deque(maxlen=round(.30/self.dt))
    def observe(self,p):
        self.time+=1
        both=0
        body=0.
        face=False
        for i,c in enumerate(p.d.contact):
            a,b=c.geom
            if b in self.surfaces:a,b=b,a
            if a not in self.surfaces or c.dist>0:continue
            mj.mj_contactForce(p.m,p.d,i,self.force)
            f=float(self.force[0])
            if f<=0:continue
            if b in self.bits:
                if f>1:
                    if abs(c.frame[2])>.8:
                        if a==self.target:both|=self.bits[b]
                    else:face=True
                continue
            g=p.m.geom(b).name or p.m.body(p.m.geom_bodyid[b]).name
            if not self.first:self.first=dict(geom=g,surface=p.m.geom(a).name,t_s=round(self.time*self.dt,6))
            self.parts.add(g)
            body+=f
            if f>self.peak:self.peak,self.peak_geom=f,g
        self.support.append(both==3)
        self.impulse+=body*self.dt
        self.n+=int(body>0)
        self.face+=int(face)
        self.streak=self.streak+1 if body>0 else 0
        self.longest=max(self.streak,self.longest)

def run(job):
    c,model=job
    name=c['name']
    s=setup(c,model)
    p=s.p
    score=p.monitor=Score(p,name)
    flat=name in FLAT
    action={'reverse':'S','left':'A','right':'D','spin':'Q','spin_rev':'E','height':'X','idle':''}.get(name,'W')
    vx={'W':2.2 if c['boost'] else 2.,'S':-2.}.get(action,0.)
    yaw={'A':2.,'D':-2.,'Q':8.,'E':-8.}.get(action,0.)
    rows=[]
    guard=False
    # Five risers span 1.4 m more than a single edge. Leave the final
    # 300 ms for support measurement even with a modest loss of speed.
    drive_ticks=180 if flat or name=='stairs03' else 153
    for k in range(-c['wait_ticks'],drive_ticks+(135 if flat else 0)):
        if k==0:
            if c['boost']:s.key('SHIFT')
            if action:s.key(action)
        if name=='height' and k==76:
            s.key('X',False)
            s.key('C')
        if k==drive_ticks:
            if action:s.key('C' if action=='X' else action,False)
            if c['boost']:s.key('SHIFT',False)
        s.tick()
        guard|=s.guard
        x=p.d.xmat[p.base]
        v=p.d.qvel[:2]@x[[0,3]]/max(.01,math.hypot(x[0],x[3]))
        rows.append((v,p.d.qvel[5],p.tilt(),p.d.ten_length[:2].mean(),min(p.d.xpos[p.wheels,0])))
    data=np.asarray(rows)
    if not np.isfinite(data).all():raise ValueError(f'Nonfinite trace {c}')
    a=data[c['wait_ticks']:c['wait_ticks']+drive_ticks]
    tail=a[-15:]
    v,w,tilt,length,x=data[-15:].mean(0)
    fail=[]
    support=sum(score.support)/score.support.maxlen
    if support<.8:fail.append('support')
    if guard:fail.append('guard')
    if data[:,2].max()>45 or max(data[-15:,2])>6:fail.append('tilt')
    if s.phase!='DRIVE' or s.drop_index>=0:fail.append('phase')
    if s.button.count:fail.append('unrequested_jump')
    v_err=float(np.mean(abs(tail[:,0]-vx)))
    w_err=float(np.mean(abs(tail[:,1]-yaw)))
    if v_err>.35:fail.append('speed')
    if w_err>(.85 if abs(yaw)>3 else .50):fail.append('yaw')
    if name=='height' and (max(a[:,3])<.29 or min(a[-15:,3])>.205):fail.append('height')
    if flat and (np.mean(abs(data[-15:,0]))>.18 or np.mean(abs(data[-15:,1]))>.35):fail.append('stop')
    goal_x=c['edge_m']+(1.4 if name=='stairs03' else 0.)+.20
    crossed=not flat and min(tail[:,4])>goal_x
    stuck=not flat and not crossed and np.mean(abs(tail[:,0]))<.30
    if not flat and not crossed:fail.append('progress')
    if stuck:fail.append('stuck')
    if score.time!=len(rows)*round(DT/score.dt):raise AssertionError('Missing physical substeps')
    return dict(**c,drive_ticks=drive_ticks,ok=not fail,clean=not fail and score.n==0,fail=fail,
                crossed=bool(crossed),stuck=bool(stuck),guard=bool(guard),drop_triggers=s.drop_count,
                target_v=vx,target_yaw=yaw,v_end=round(float(v),4),yaw_end=round(float(w),4),
                v_mae=round(v_err,4),yaw_mae=round(w_err,4),x_end=round(float(x),3),
                peak_tilt=round(float(data[:,2].max()),2),tail_tilt=round(float(tilt),2),
                max_length_cm=round(float(max(a[:,3]))*100,2),end_length_cm=round(float(length)*100,2),
                support=round(support,4),face_ms=round(score.face*score.dt*1000,3),
                body=bool(score.n),body_ms=round(score.n*score.dt*1000,3),
                longest_ms=round(score.longest*score.dt*1000,3),body_peak_n=round(score.peak,2),
                body_impulse_ns=round(score.impulse,4),peak_part=score.peak_geom,parts=sorted(score.parts),
                first=score.first,physics_steps=score.time)

def summary(g):
    return dict(n=len(g),**{k:sum(r[k] for r in g) for k in ('ok','clean','body','guard','stuck','crossed')},
                recovered_after_body=sum(r['ok'] and r['body'] for r in g),
                failures=dict(Counter(k for r in g for k in r['fail'])))

def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--model',type=Path,default=None)
    cli.add_argument('--workers',type=int,default=3)
    cli.add_argument('--tag',required=True)
    group=cli.add_mutually_exclusive_group()
    group.add_argument('--quick',action='store_true')
    group.add_argument('--full',action='store_true')
    args=cli.parse_args()
    if not re.fullmatch('[A-Za-z0-9_-]+',args.tag):cli.error('Use alphanumeric report tags, _ or -')
    suite='full' if args.full else 'quick'
    dest=ROOT/'results'/f'drive6_{args.tag}_{suite}.json'
    if dest.exists():raise FileExistsError(dest)
    path=args.model or selected()
    path=next((f.resolve() for f in (path,ROOT/path,ROOT/'runs'/path) if f.is_file()),None)
    if not path:cli.error('Cannot locate ONNX file')
    d=Drive(path)
    if d.h!=5 or d.net.get_outputs()[0].shape[-1]!=6:raise ValueError('Expected H5 drive contract')
    digest=hashlib.sha256(path.read_bytes()).hexdigest()
    jobs=[(case,str(path)) for case in cases(args.full)]
    print(path,suite,len(jobs),flush=True)
    with ProcessPoolExecutor(args.workers) as pool:
        rows=list(pool.map(run,jobs))
    if digest!=hashlib.sha256(path.read_bytes()).hexdigest():raise ValueError('Model changed mid-test')
    groups={k:summary([r for r in rows if r['name'] in names])
            for k,names in [('all',list(TERRAIN)+list(FLAT)),('flat',FLAT),('steps',list(TERRAIN)[:5]),
                            ('drops',list(TERRAIN)[5:])]+[(k,[k]) for k in TERRAIN]}
    data=dict(evaluator='drive6-v3',routing=routing(path),model=str(path),sha256=digest,suite=suite,mujoco=mj.__version__,
              criteria='No 7. Clock only. ok: tracked, no guard, final 300ms both tires loaded on target >=80%, final tilt <=6 deg, speed MAE <=0.35 m/s. Flat also stops. clean: ok & zero load-bearing nonwheel contact over all substeps. body_peak_n: largest individual simulated normal force. first time includes settling. crossed: both axles >20 cm beyond last edge for final 300 ms. Drive 3.06 s for single steps and drops, 3.60 s for stairs and flat; 2.70 s additional stop on flat.',
              summary=groups,rows=rows)
    with dest.open('x',encoding='utf8') as f:json.dump(data,f,indent=2,allow_nan=False)
    for k,z in groups.items():print(k,z['ok'],'/',z['n'],'clean',z['clean'],'body',z['body'],'guard',z['guard'],flush=True)
    print(dest)

if __name__=='__main__':main()