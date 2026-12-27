"""Full real-time command path, no state restoration during paired checks."""
from argparse import ArgumentParser
from collections import deque
from concurrent.futures import ProcessPoolExecutor
import json
import numpy as np
from fit_perch8 import setup, trigger, targets, ROOT, CASES, Score

def load(tag):
    cfg=json.loads((ROOT/'runs'/tag/'iter_21.json').read_bytes())
    return targets(np.asarray(cfg['best']))

class Perch:
    """One operator-authorized high approach. No access to geometry or simulation truth."""
    def __init__(self,s,tag='perch8a'):
        self.s=s
        self.seq=load(tag) if tag else []
        self.start=None
        self.abort=False
        self.k=0
        self.original=s.command
        s.command=self.command

    def command(self):
        s=self.s
        u,on=self.original()
        if (not on or not s.op.enabled or s.phase!='DRIVE' or s.button.down or s.guard
                or 'W' not in s.op.held or s.op.spin):
            if self.start is not None:self.abort=True
            return u,on
        if self.start is None and trigger(s):
            self.start=s.p.d.time
        if self.start is not None and not self.abort and self.k<len(self.seq):
            u=self.seq[self.k]
            self.k+=1
        return u,on

def trials(n,seed):
    rng=np.random.default_rng(seed)
    for i in range(n):
        yield (int(rng.integers(71000,99000)),[30,31,32,33,34][i%5],
               float(rng.uniform(2.32,3.10)),float(rng.uniform(.9,1.09)),float(rng.uniform(96,104)),
               0. if i<n//2 else float(rng.uniform(-3,3)),bool(i%4==3))

def test(job):
    trial,tag,group=job
    s=setup(trial)
    p=s.p
    monitor=p.monitor=Score(p,'up10')
    skill=Perch(s,tag)
    vx=2.2 if trial[-1] else 2.
    guard=False
    data=[]
    drops=0
    for t in range(290):
        s.tick()
        guard|=s.guard
        if skill.start is not None and s.drop_index>=0 and 0<skill.k<len(skill.seq):drops+=1
        q=p.d
        x=min(q.xpos[p.wheels,0])-trial[2]
        data.append((x,p.tilt(),q.qvel[0],q.qvel[5],min(q.xpos[p.wheels,2])-.068,q.qpos[0]-trial[2],q.ten_length[:2].min()))
        if skill.start is not None and p.d.time-skill.start>1.699:break
        if guard and skill.start is None:break
    a=np.array(data)
    tail=a[-15:]
    support=sum(monitor.support)/240.
    error=float(np.mean(abs(tail[:,2]-vx)))
    yaw=float(np.mean(abs(tail[:,3])))
    crossed=bool(min(tail[:,0])>.2)
    ok=bool(crossed and support>=.8 and max(tail[:,1])<=6. and error<=.35 and yaw<=.5
            and not guard and s.drop_index<0 and s.phase=='DRIVE' and s.button.count==0)
    return dict(trial=trial,skill=tag or 'v7',group=group,trigger=bool(skill.start is not None),
                commands=skill.k,overlap=drops,drop_count=s.drop_count,guard=bool(guard),
                peak_tilt=round(max(a[:,1]),2),tail_tilt=round(max(tail[:,1]),2),tail_support=round(support,3),
                peak_wheel=round(max(a[:,4]),4),min_leg=round(min(a[:,6]),4),
                v_mae=round(error,3),yaw_mae=round(yaw,3),x=round(a[-1,0],3),crossed=crossed,
                passed=ok,clean=ok and not monitor.n,contact_ms=monitor.n*1.25,peak_N=round(monitor.peak,2),
                impulse_Ns=round(monitor.impulse,2),peak_part=monitor.peak_geom,parts=sorted(monitor.parts),jumps=s.button.count)

if __name__=='__main__':
    cli=ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--n',type=int,default=20)
    cli.add_argument('--seed',type=int,default=847510)
    cli.add_argument('--policy',default='perch8a')
    args=cli.parse_args()
    out=ROOT/f'results/perch8_{args.tag}.json'
    if out.exists():raise FileExistsError(out)
    cases=[(c,'fit') for c in CASES]+[(c,'novel') for c in trials(args.n,args.seed)]
    jobs=[(c,t,g) for c,g in cases for t in ('',args.policy)]
    with ProcessPoolExecutor(3) as pool:
        rows=list(pool.map(test,jobs))
    with out.open('x') as f:json.dump(rows,f,allow_nan=False,indent=2)
    for g in ('fit','novel'):
        for t in ('v7',args.policy):
            r=[x for x in rows if x['group']==g and x['skill']==t]
            print(g,t,len(r),{k:sum(x[k] for x in r) for k in ('trigger','crossed','passed','clean','guard','jumps')},
                  round(np.median([x['peak_N'] for x in r])),round(max(x['peak_N'] for x in r)))
