"""Independent paired moving + standing F starts. No logged or initial trigger states."""
from climb11_cases import cases,setup,approach,view,ROOT,climb11,tap
from check_drive6 import Score
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from collections import defaultdict
import json
import numpy as np
import mujoco as mj

def trial(job):
    c,mode,field,*horizon=job
    after=horizon[0] if horizon else (70 if field else 147)
    if field:
        s=view().controller('T',c[0])
        if mode!='v10':
            climb11.attach(s,None if mode in ('base','single') else ROOT/mode,chain=mode!='single')
        p=s.p
        p.m.actuator_biasprm[6:8,0]=c[4]
        p.m.geom_friction[:,0]=c[3]
        a=np.deg2rad(c[2])/2
        mj.mju_mulQuat(p.d.qpos[3:7],np.array([np.cos(a),0.,0.,np.sin(a)]),p.d.qpos[3:7].copy())
        mj.mj_forward(p.m,p.d)
        edge,depth=-4.82,.80
    else:
        s=setup(c,mode,True,True)
        p=s.p
        edge,depth=c[1],c[-1]
    score=p.monitor=Score(p,'up10')
    score.surfaces.update(s.footing.surfaces)
    if depth and not field:score.target=p.m.geom('upper11').id
    a=s.perch
    peak=defaultdict(float)
    impulse=defaultdict(float)
    ms=defaultdict(float)
    states=[]
    start=None
    guard=False
    pos=0.
    trigger_height=None
    tail=[]
    for i in approach(s,c):
        s.tick()
        if start is None and a.start is not None:
            start=i
            trigger_height=float(s.op.height)
        parts={}
        for row in s.trace9.pairs.values():
            key='roller' if row['geom'].startswith('roller_') else 'body'
            parts.setdefault(key,set()).update(j for j,x in enumerate(row['normal_n']) if x>0.)
            peak[key]=max(peak[key],row['peak_n'])
            impulse[key]+=sum(row['normal_n'])*s.trace9.dt
        for key,times in parts.items():ms[key]+=len(times)*s.trace9.dt*1000
        count=getattr(a,'count',int(a.start is not None))
        state=(a.state,count)
        if not states or states[-1][:2]!=state:states.append((*state,i,a.reason))
        guard|=s.guard
        x=min(p.d.xpos[p.wheels,0])-edge-depth
        wheels=min(p.d.xpos[p.wheels,2])-.068
        pos=max(pos,x)
        support=s.trace9.both/16 if field else sum(list(score.support)[-16:])/16
        tail.append((x,p.tilt(),p.d.qvel[0],p.d.qvel[5],wheels,support,s.op.height,
                     float(p.d.ten_length[:2].mean())))
        if guard or (start is not None and i-start>=after):break
    x,tilt,v,w,z,support,h,actual=np.array(tail[-15:]).T
    high=.27 if depth else .17
    passed=min(x)>(.20 if not depth else .25) and min(z)>high
    controlled=bool(passed and not guard and start is not None and support.mean()>=.8
                    and max(tilt)<=6. and np.mean(abs(v-(2.2 if c[5] else 2.)))<=.35
                    and np.mean(abs(w))<=.5 and s.phase=='DRIVE' and s.drop_index<0 and not s.button.count)
    lowered=abs(h[-1]-.22)<.002 and abs(actual[-1]-.22)<.025
    return dict(case=c,states=states,idx=i,course='T' if field else 'double' if depth else 'single',
                triggered=start is not None,count=count,t0=start,trigger_height=trigger_height,guard=bool(guard),
                crossed=bool(passed),controlled=controlled,lowered=bool(lowered),x=x[-1],z=z[-1],
                low_and_controlled=bool(lowered and controlled),v=v[-1],tilt=tilt[-1],legs=actual[-1],
                h=h[-1],support=support.mean(),roller_N=peak['roller'],other_N=peak['body'],
                guide_ms=ms['roller'],body_ms=ms['body'],roller_Ns=impulse['roller'],
                other_Ns=impulse['body'],clean=bool(controlled and not sum(ms.values())))

def summary(rows):
    return dict(n=len(rows),**{k:sum(bool(x[k]) for x in rows) for k in (
        'triggered','crossed','controlled','guard','low_and_controlled','guide_ms','body_ms','clean')},
        two=sum(x['count']==2 for x in rows),guide_max=max(x['roller_N'] for x in rows),
        other_max=max(x['other_N'] for x in rows),guide_ms_mean=np.mean([x['guide_ms'] for x in rows]),
        guide_Ns_mean=np.mean([x['roller_Ns'] for x in rows]))

if __name__=='__main__':
    cli=ArgumentParser()
    cli.add_argument('--models',nargs='+',default=['v10','base'])
    cli.add_argument('--sets',nargs='+',default=['single','double'])
    cli.add_argument('--n',type=int,default=8)
    cli.add_argument('--tag',required=True)
    cli.add_argument('--field-ticks',type=int,default=70)
    cli.add_argument('--seed',type=int,default=672710)
    cli.add_argument('--workers',type=int,choices=(1,2),default=1)
    a=cli.parse_args()
    path=ROOT/f'results/climb11_{a.tag}.json'
    if path.exists() or not a.tag.isalnum():raise FileExistsError(path)
    data=dict(args=vars(a),sets={})
    with ProcessPoolExecutor(a.workers) as pool:
        for group in a.sets:
            group_cases=list(cases(a.n,a.seed,group!='single'))
            if group=='field':group_cases[0]=(31,1.255,0.,1.,100.,False,False,0,.8)
            data['sets'][group]={}
            for name in a.models:
                rows=list(pool.map(trial,[(c,name,group=='field',a.field_ticks if group=='field' else 147)
                                         for c in group_cases]))
                stats=summary(rows)
                print(group,name,stats,flush=True)
                data['sets'][group][name]=dict(rows=rows,stats=stats)
    with path.open('x') as f:json.dump(data,f,allow_nan=False,indent=2,default=float)
