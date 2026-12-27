"""In-memory study of drivetrain handoff when the operator releases W.
No calls to terrain, contacts or velocity truth in the proposed controller.
"""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import json
import re
from unittest.mock import patch
from check_manual_routes import ROOT, Case, trial
from manual_live import ManualLive, CRUISE, selected_manual

def probe(job):
    c,i,seed,extra,limit,model,bias=job
    original=ManualLive.drive_tick
    info={'braked':0,'delayed':0,'entry':None}
    def drive(s):
        d=s.driver
        if (s.motion and s.mode==CRUISE and s.phase in ('LAND','DRIVE')
                and s.since_launch<125 and s.command_input()==(0.,0.)):
            pitch=-s.p.d.xmat[s.p.base,6]
            roll=s.p.d.xmat[s.p.base,7]
            rate=s.p.d.sensor('chassis_gyro').data[1]
            if info['entry'] is None:info['entry']=[float(x) for x in (pitch,roll,rate,s.jump_speed)]
            if limit and (abs(pitch)>.16 or abs(roll)>.085 or abs(rate)>1.5):
                info['delayed']+=1
            elif not d.active:
                d.start_speed=max(0.,s.jump_speed-bias)
            elif d.speed>.03:
                d.speed=max(.03,d.speed-extra)
                info['braked']+=1
            # Evaluate the original unmodified H5 call here, so a later
            # integration cannot apply the same brake a second time.
            op=s.op
            height=.22 if s.phase=='LAND' else op.length
            u=d.step(s.p,(0.,0.,height),s.last_u if d.active else None)
            op.speed,op.turn,op.height=d.speed,d.turn,d.height
            op.heading=op.target_heading=d.heading
            op.ref=d.ref
            return u,True
        return original(s)
    with patch.object(ManualLive,'drive_tick',drive), patch('manual_live.selected_manual',return_value=model):
        r=trial((c,i,seed))
    return dict(**r,extra=extra,limit=limit,bias=bias,**info)

def cases(late):
    for v in (2.,2.2):
        for label,scene,k in [('flat','1',1),('9','9',1),('blue','F',-1),('red','F',1)]:
            yield Case(label,scene,v,150,release_w=late,side=k,gap=None if scene=='1' else .34*v)

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--extra',nargs='+',type=float,default=[0.,.015,.022,.030])
    cli.add_argument('--bias',nargs='+',type=float,default=[0.])
    cli.add_argument('--limit',action='store_true')
    cli.add_argument('--n',type=int,default=0)
    cli.add_argument('--seed',type=int,default=37800)
    cli.add_argument('--release',type=int,nargs='+',default=[6])
    cli.add_argument('--workers',type=int,default=4)
    cli.add_argument('--tag',required=True)
    cli.add_argument('--model',default=None)
    a=cli.parse_args()
    if not re.fullmatch('[a-zA-Z0-9_-]+',a.tag):cli.error('invalid result tag')
    path=ROOT/a.model if a.model else selected_manual()
    jobs=[(c,i,a.seed,x,a.limit,path,bias) for bias in a.bias for x in a.extra for late in a.release
          for c in cases(late) for i in range(1+a.n)]
    with ProcessPoolExecutor(max_workers=a.workers) as pool:
        rows=list(pool.map(probe,jobs))
    doc=dict(config=vars(a),model=str(path),rows=rows)
    (ROOT/f'results/manual_routes_stop_{a.tag}.json').write_text(json.dumps(doc,indent=2,allow_nan=False))
    for bias,x in [(b,x) for b in a.bias for x in a.extra]:
        group=[r for r in rows if r['extra']==x and r['bias']==bias]
        print(bias,x,sum(r['ok'] for r in group),'/',len(group),
              dict(Counter(k for r in group for k in r['fail'])))
        for r in group:
            if a.n==0 or not r['ok']:
                print(r['label'],r['speed'],r['bias'],r['seed'],r['release_w'],r['fail'],r['peak_tilt'],
                      r['final_speed'],r['final_xy'],r['delayed'])
