"""Replay the V9 key tests in the exact V10 viewer and use separate F load categories."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import json
from unittest.mock import patch
import audit_skills9 as base
import audit_climb10 as ac
from explore10 import Preview10,CONFIG,ROOT

@lru_cache(None)
def current():
    return Preview10()

def test(job):
    key,c=job
    with patch.object(base,'view',current):
        if key=='F':
            return ac.audit(c,None,'guides',str(current().model.relative_to(ROOT)))
        if key=='recovery':return base.recovery(c)
        if key=='pose':return base.pose(c)
        return base.jump(c)

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    a=cli.parse_args()
    dest=ROOT/f'results/skills10_{a.tag}.json'
    if dest.exists():raise FileExistsError(dest)
    cfg=CONFIG.read_bytes()
    v=current()
    report=dict(config=json.loads(cfg),climb_keys=test(('F',None)),
                recovery_keys=[base.ar.test(v,base.ar.CASES[12],True,k) for k in ('R',' ')],
                jump_off=[base.audit7.test(v.controller('1',6203),.34,46,99,i) for i in (1,6,14,21,30,45)])
    groups={'manual20':[('9',i) for i in range(149,169)],'double':[('T',i) for i in range(55,68)],
            'pose':'23456','recovery':base.ar.CASES,'F':list(base.ac.fresh(32,813152))}
    with ProcessPoolExecutor(4) as pool:
        pending={k:pool.map(test,[(k,c) for c in cases]) for k,cases in groups.items()}
        report['keys']=base.ar.jumps(v)
        with patch.object(base.h,'scene',lambda model,ticks,course='1':base.audit7.scene(v,course,ticks)):
            report['hold_longer']=base.h.jump(v.model,'hold_still_longer',0,140,3)
        print('keys',[(r['label'],r['fail']) for r in report['keys']],flush=True)
        for key,it in pending.items():
            rows=report[key]=list(it)
            if key=='F':
                report['F_stats']=ac.summarize(rows)
                print('F',{k:x for k,x in report['F_stats'].items() if not isinstance(x,dict)},flush=True)
            elif key!='pose':print(key,sum(r.get('controllable',r.get('ok',False)) for r in rows),len(rows),flush=True)
            else:print('pose',[(r['phase'],r['peak_tail_deg']) for r in rows],flush=True)
    assert CONFIG.read_bytes()==cfg
    with dest.open('x') as f:json.dump(report,f,allow_nan=False,default=float,indent=2)
