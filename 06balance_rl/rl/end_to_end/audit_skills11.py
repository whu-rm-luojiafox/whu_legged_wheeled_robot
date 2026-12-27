"""V11 native qualification. Keep V10 control tests and unmodified success criteria."""
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from unittest.mock import patch
import argparse,json
import audit_skills9 as base
from explore11 import Preview11,CONFIG,ROOT

@lru_cache(None)
def view():
    return Preview11()

def evaluate(job):
    group,case=job
    with patch.object(base,'view',view):
        if group=='recovery':return base.recovery(case)
        if group=='pose':return base.pose(case)
        if group=='off':return base.audit7.test(view().controller('1',6203),.34,46,99,case)
        if group=='stop':return base.ar.test(view(),base.ar.CASES[12],True,case)
        return base.jump(case)

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--workers',type=int,default=3)
    args=cli.parse_args()
    cfg=CONFIG.read_bytes()
    dest=ROOT/f'results/skills11_{args.tag}.json'
    if dest.exists():raise FileExistsError(dest)
    report=dict(config=json.loads(cfg))
    groups={'off':[1,6,14,21,30,45],'stop':['R',' '],'manual20':[('9',i) for i in range(149,169)],
            'double':[('T',i) for i in range(55,68)],'pose':'23456','recovery':base.ar.CASES}
    with ProcessPoolExecutor(args.workers) as pool:
        pending={k:pool.map(evaluate,[(k,c) for c in cases]) for k,cases in groups.items()}
        report['keys']=base.ar.jumps(view())
        print('keys',[(r['label'],r['fail']) for r in report['keys']],flush=True)
        for key,it in pending.items():
            rows=report[key]=list(it)
            if key=='pose':print('pose',[(r['phase'],r['peak_tail_deg']) for r in rows],flush=True)
            elif key in ('stop','off'):print(key,len(rows),flush=True)
            else:print(key,sum(r.get('controllable',r.get('ok',False)) for r in rows),len(rows),flush=True)
    assert CONFIG.read_bytes()==cfg
    with dest.open('x') as f:json.dump(report,f,allow_nan=False,default=float,indent=2)
