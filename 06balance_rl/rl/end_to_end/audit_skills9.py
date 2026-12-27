"""Integrated V9 manual-key diagnostics. Terrain geometry is used by the scorer only."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import json
from unittest.mock import patch
import audit_climb9 as ac
import audit_recover9 as ar
import audit7
import check_handoff6 as h
from runtime9 import ROOT,CONFIG,install
from explore9 import Preview9

@lru_cache(None)
def view():
    v=Preview9()
    assert v.model==v.config.drive
    return v

def climb(case):
    v=view()
    name=str(v.config.climb.relative_to(ROOT/'runs').as_posix())
    # Keep the CLI's physical initial conditions. Install the entire V9 stack.
    with patch.object(ac,'attach',lambda s,actor:install(s,v.config,False)):
        if case is None:return ac.controls(name,v.model)
        return ac.evaluate(case,name,v.model)

def jump(item):
    course,tick=item
    v=view()
    original=h.ContactLog
    def target(p,c,axis,edge):
        if c.course=='9':
            edge=float(p.m.geom_pos[p.step_id,0]-p.m.geom_size[p.step_id,0])
        return original(p,c,axis,edge)
    with patch.object(h,'scene',lambda model,ticks,course='1':audit7.scene(v,course,ticks)),patch.object(h,'ContactLog',target):
        if course=='9':return h.jump(v.model,'manual20',tick,1,1,6,course)
        return h.jump(v.model,'double',tick,33,2,33,course)

def recovery(case):
    return ar.test(view(),case,True)

def pose(course):
    s=view().controller(course,31)
    for _ in range(100):s.tick()
    start=s.p.tilt()
    enabled=s.op.enabled
    if not enabled:ac.tap(s,'R')
    tail=[]
    for _ in range(400):
        s.tick()
        tail.append((s.p.tilt(),bool(s.footing.loaded)))
    last=tail[-25:]
    return dict(course=course,initial_tilt=start,initially_enabled=enabled,phase=s.phase,
                guard=bool(s.guard),enabled=bool(s.op.enabled),peak_tail_deg=max(r[0] for r in last),
                loaded=sum(r[1] for r in last)/len(last))

def main(args):
    if not args.tag.isalnum():raise ValueError('Choose an alphanumeric tag')
    dest=ROOT/f'results/skills9_{args.tag}.json'
    if dest.exists():raise FileExistsError(dest)
    v=view()
    data=dict(config=json.loads(CONFIG.read_bytes()),climb_keys=climb(None),
              recovery_keys=[ar.test(v,ar.CASES[12],True,key) for key in ('R',' ')],
              jump_off=[audit7.test(v.controller('1',6203),.34,46,99,i) for i in (1,6,14,21,30,45)],
              keys=ar.jumps(v))
    print('keys',[(x['label'],x['ok']) for x in data['keys']],flush=True)
    with ProcessPoolExecutor(args.workers) as pool:
        for section,fn,items in [('manual20',jump,[('9',i) for i in range(149,169)]),
                    ('double',jump,[('T',i) for i in range(55,68)]),
                    ('recovery',recovery,ar.CASES),('pose',pose,'23456'),
                    ('climb12',climb,ac.cases()),('climb32',climb,ac.fresh(32,813152))]:
            rows=list(pool.map(fn,items))
            if fn==climb:
                stats=ac.summary(rows)
                data[section+'_stats']=stats
            elif fn==pose:stats=rows
            else:stats=sum(bool(r.get('ok',r.get('controllable'))) for r in rows)
            print(section,stats,flush=True)
            data[section]=rows
    with dest.open('x') as out:json.dump(data,out,indent=2,allow_nan=False,default=float)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--tag',required=True)
    p.add_argument('--workers',type=int,default=3)
    main(p.parse_args())
