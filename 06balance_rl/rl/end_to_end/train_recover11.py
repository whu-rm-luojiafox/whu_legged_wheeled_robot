"""CPU MuJoCo search for a bounded proprioceptive unloading/levelling skill.
No marker, terrain or score signal is supplied to the skill. Calibration episodes
come from the same incidents as the two photo replays, not a generalization set.
"""
import os
os.environ['OMP_NUM_THREADS']='1'
os.environ['OPENBLAS_NUM_THREADS']='1'
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import argparse,time,json
import numpy as np
import mujoco as mj
from drive import ROOT
import recover11 as policy
import incident11

FRONT=(5,18.50,'d24f5e9481')
REAR=(79,441.04,'16b1211c3a')
CASES=(FRONT,REAR)
PHOTOS=((6,23.34,FRONT[2]),(78,439.,REAR[2]))

@lru_cache(None)
def sample(case):
    s,_=incident11.restore(*case)
    policy.attach(s,policy.INIT)
    r=next(row for row in incident11.take(case[0],case[2]) if row['t']==case[1])
    return s,r

def reset(case,params):
    s,r=sample(case)
    p=s.p; d=p.d
    mj.mj_resetData(p.m,d)
    source=r['plant_state']
    for k in ('qpos','qvel','ctrl'):
        getattr(d,k)[:]=source[k]
    d.time=case[1]
    p.envelope.update()
    mj.mj_forward(p.m,d)
    d.qacc_warmstart[:]=source['warmstart']
    b=r['drive_state']
    s.driver.frames[:]=b['frames']
    s.last_u=np.asarray(b['applied'])
    for k in ('ref','speed','turn','height','heading'):
        setattr(s.driver,k,b[k]);setattr(s.op,k,b[k])
    s.op.length=b['length'];s.op.enabled=True;s.op.stop();s.driver.active=True
    s.guard=r['guard'];s.severe=False;s.phase='DRIVE'
    s.recovery9.reset()
    s.side11.reset()
    s.side11.params=params
    s.recovery9.unconfirmed=r['v9']['unconfirmed']
    s.upright=s.tilt_ticks=s.cooldown=s.unloaded=0
    s.event=r['event'];s.button.reset()
    s.drop_index=-1;s.drop_delay=0;s.motion=False
    s.load10={k:[0.,0.] for k in ('guide','body')}
    return s

def trial(job):
    case,params,length,*offset=job
    s=reset(case,params)
    if offset:
        from stress_recover11 import turn
        turn(s,*offset)
    p=s.p
    xy=p.d.qpos[:2].copy()
    tail=[];peak=travel=impulse=0.
    clear=hit=0
    early=False
    for i in range(length):
        s.tick()
        if i<11:continue
        if not s.trace9.active:clear+=1
        elif clear>3:hit+=1
        dx=float(np.linalg.norm(p.d.qpos[:2]-xy))
        speed=float(np.linalg.norm(p.d.qvel[:2]))
        travel=max(travel,dx);peak=max(peak,speed)
        tilt=p.tilt()
        tail.append([tilt,speed])
        impulse+=sum(sum(c['normal_n']) for c in s.trace9.pairs.values())*s.trace9.dt
        if tilt>36 or s.severe or travel>.48 or s.load10['body'][1]>80.:
            early=True
            break
    a=np.max(tail[-12:],axis=0)
    g,b=s.load10['guide'],s.load10['body']
    success=not early and not s.guard and not s.recovery9.active and a[0]<4 and a[1]<.15
    cost=(20*early+15*(not success)+.9*a[0]+8*a[1]+20*travel+2*peak+
          .006*g[1]+.03*b[1]+.9*hit+.05*impulse+.002*g[0]+20*(b[0]>0))
    return [round(float(z),5) for z in (cost,success,travel,peak,*a,*g,*b,hit)]

def select_peak(source,tag):
    """Choose lowest worst guide peak among body-contact-free candidates.

    Example: select_peak('recover11d','recover11e'). Simulation length of the
    search is shorter than the 4 s replay and may expire before guard release.
    The selected policy still needs full audit_recover11 and stress_recover11.
    """
    for name in (source,tag):
        if not name.isalnum() or not name.startswith('recover11'):raise ValueError(name)
    folder=ROOT/'runs'/source
    best=float('inf')
    picked=None
    for path in sorted(folder.glob('iter_*.json')):
        data=json.loads(path.read_bytes())
        for idx,rows in enumerate(data['rows']):
            if any(r[8]>0 or r[9]>0 or r[4]>4 or r[5]>.15 for r in rows):continue
            worst=max(r[7] for r in rows)
            if worst>=best:continue
            best=worst
            picked=dict(data['best'])
            picked.update(params=data['population'][idx],rows=rows,loss=data['scores'][idx],
                iteration=int(path.stem.split('_')[-1]),
                selection='Lowest max guide peak across four configurations without body contact',
                source=path.relative_to(ROOT).as_posix(),candidate=idx)
    if picked is None:raise ValueError('No stable, body-contact-free candidate')
    dest=ROOT/'runs'/tag/'policy.json'
    if dest.exists():
        if json.loads(dest.read_bytes())!=picked:raise FileExistsError(dest)
    else:
        dest.parent.mkdir(exist_ok=False)
        with dest.open('x') as f:json.dump(picked,f,indent=2,allow_nan=False)
    print('Selected',picked['source'],picked['candidate'],best)

def train(a):
    rng=np.random.default_rng(a.seed)
    out=ROOT/'runs'/a.tag
    if not a.tag.isalnum() or not a.tag.startswith('recover11'):raise ValueError(a.tag)
    out.mkdir(exist_ok=False)
    start=time.time()
    mean=policy.INIT.copy();sd=policy.SIGMA.copy()
    stress=bool(a.robust or a.offset or a.refine)
    if stress:
        mean=policy.policy('recover11b' if a.robust or a.refine else 'recover11a').copy()
        sd*=.12 if a.refine else (.27 if a.robust else .55)
        sd[7:]=0.
    best=None
    with ProcessPoolExecutor(max_workers=3) as pool:
        for i in range(a.iters):
            pop=np.clip(rng.normal(mean,sd,(a.n,len(mean))),policy.LOW,policy.HIGH)
            pop[0]=mean if best is None else best['params']
            if i==0 and not stress:pop[1,7:]=[.15,1.5,.003]
            cases=[[c] for c in CASES]
            if stress:cases=[[FRONT],[FRONT,False,-2.],[FRONT,True,2.]]
            if a.robust:
                cases=[[FRONT],[FRONT,True,-2.],[(9,41.20,FRONT[2])],[(4,15.28,FRONT[2])],[(11,50.,FRONT[2])]]
            if a.refine:
                cases=[[PHOTOS[0]],[FRONT,True,-2.],[(10,44.62,FRONT[2])],[(4,15.18,FRONT[2])]]
            jobs=[(case[0],v,a.length,*case[1:]) for v in pop for case in cases]
            rows=np.asarray(list(pool.map(trial,jobs))).reshape(a.n,-1,11)
            scores=rows[:,:,0].mean(1)+.35*rows[:,:,0].max(1)
            order=np.argsort(scores)
            elite=pop[order[:max(3,a.n//4)]]
            mean=.82*elite.mean(0)+.18*mean
            sd=np.maximum(.77*elite.std(0)+.23*sd,policy.SIGMA*.09)
            if stress:sd[7:]=0.
            idx=order[0]
            if best is None or scores[idx]<best['loss']:
                best=dict(schema=policy.SCHEMA,params=pop[idx].tolist(),loss=float(scores[idx]),
                     rows=rows[idx].tolist(),iteration=i,cases=cases,args=vars(a))
            print(i,round(best['loss'],2),np.round(np.array(best['rows'])[:,[1,2,3,4,7,10]],2).tolist(),round(time.time()-start,2),flush=True)
            with (out/f'iter_{i}.json').open('x') as f:json.dump(dict(best=best,scores=scores.tolist(),population=pop.tolist(),rows=rows.tolist()),f,allow_nan=False)
    best.update(seconds=round(time.time()-start,3))
    with (out/'policy.json').open('x') as f:json.dump(best,f,indent=2,allow_nan=False)

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--offset',action='store_true')
    cli.add_argument('--robust',action='store_true')
    cli.add_argument('--refine',action='store_true',help='Include the target front replay as a calibration state')
    cli.add_argument('--seed',type=int,default=8301221)
    cli.add_argument('--n',type=int,default=12)
    cli.add_argument('--iters',type=int,default=6)
    cli.add_argument('--length',type=int,default=121)
    cli.add_argument('--select-peak',help='Source run for low-impact candidate selection')
    args=cli.parse_args()
    if args.select_peak:select_peak(args.select_peak,args.tag)
    else:
        del args.select_peak
        train(args)
