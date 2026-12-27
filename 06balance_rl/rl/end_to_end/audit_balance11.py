"""Choose one drive on the dev grid. Score two frozen runs under unseen incoming commands."""
import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
from dataclasses import replace
from functools import lru_cache
import numpy as np
import mujoco as mj
from drive import ROOT
import audit_drive10 as blind
from explore10 import Preview10

BASE='terrain10_g2/60'

def rank(score):
    rates=score['rates']
    return (rates['flat'][1],-score['hard'],sum(rates[k][1] for k in ('up04','up05','up06')),
            -score['guards'],-score['peak'],-rates['up05'][5])


@lru_cache(None)
def preview(key):
    v=Preview10()
    v.config=replace(v.config,drive=blind.selection(key)[0].drive)
    v.trial=v.config.drive
    assert v.model==v.config.drive
    return v


def side_run(job):
    key,seed,target,y=job
    s=preview(key).controller('=',seed)
    p=s.p
    assert s.op.enabled
    p.d.qpos[1]=y
    mj.mj_forward(p.m,p.d)
    s.op.length=target/100.
    tail=[]
    guard=False
    seen=False
    for j in range(340):
        if j==110:s.key('W')
        if j==208:s.key('W',False)
        s.tick()
        guard|=s.guard
        w=p.d.xpos[p.wheels]
        seen|=bool(s.trace9.both and abs(w[0,2]-w[1,2])>.035)
        tail.append((p.tilt(),s.trace9.both/16.,np.linalg.norm(p.d.qvel[:2]),w[:,0].min()))
    a=np.array(tail[-15:])
    crossed=bool(a[:,3].min()>2.45)
    good=bool(crossed and seen and not guard and s.phase=='DRIVE' and s.op.enabled and
              a[:,0].max()<=6. and a[:,1].mean()>=.8 and a[:,2].mean()<.18)
    return dict(seed=seed,ref_cm=target,start_y=y,loaded_split=seen,guard=bool(guard),
                crossed=crossed,stable=good,clean=good and not any(v[0] for v in s.load10.values()),
                load=s.load10,tilt_tail_max=float(a[:,0].max()),speed_tail=float(a[:,2].mean()))


def main():
    a=argparse.ArgumentParser()
    a.add_argument('--tag',required=True)
    a.add_argument('--screen',required=True)
    a.add_argument('--seed',type=int,default=281130401)
    opt=a.parse_args()
    report=ROOT/f'results/balance11_{opt.tag}.json'
    if report.exists() or not opt.tag.isalnum():raise ValueError(report)
    source=ROOT/f'results/screen10_{opt.screen}.json'
    dev=json.loads(source.read_bytes())['sets']
    ranks={k:rank(v['score']) for k,v in dev.items()}
    choice=max((k for k in dev if k!=BASE),key=ranks.get)
    print('Locked dev ranks',ranks,choice,flush=True)
    out=dict(seed=opt.seed,development=source.name,ranks=ranks,trial=choice,reference=BASE,sets={})
    cases=[c for c in blind.old.scenarios(opt.seed)
           if c['name'] in ('up05','up06','down20','forward','height','spin','fast')
           and (c['name']!='up05' or c['seed']<opt.seed+16)]
    with ProcessPoolExecutor(2) as pool:
        for key in (BASE,choice):
            model=blind.selection(key)[0].drive
            rows=list(pool.map(blind.run,[(c,'guides',key) for c in cases]))
            stats=blind.summary(rows)
            print(key,{k:[s['pass_count'],s['n'],s['guard'],s['body_count'],s['guide_only']] for k,s in stats.items()},flush=True)
            split=list(pool.map(side_run,[(key,opt.seed+100+h,h,y) for h in (18,20,22,28) for y in (-1.,1.)]))
            side={k:sum(v[k] for v in split) for k in ('loaded_split','crossed','guard','stable','clean')}
            print('5cm lateral',side,flush=True)
            out['sets'][key]=dict(rows=rows,stats=stats,side_rows=split,side_stats=side,
                                  sha256=sha256(model.read_bytes()).hexdigest())
    with report.open('x') as f:json.dump(out,f,allow_nan=False,indent=2)
if __name__=='__main__':main()
