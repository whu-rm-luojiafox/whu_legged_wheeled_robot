"""Independent substep test for V5, including the short stance between two hops.

The standard manual route test requires static BALANCED after every hop. Here
a rebound must instead show an actual dual-wheel stance first, with blinded
proprioceptive confirmation. The last hop still needs the original recovery.
"""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from importlib import import_module
import json
from unittest.mock import patch
from chain5 import ChainMixin
import manual_live
from drive import ROOT, DT
from check_manual_routes import cases,extra_cases,trial,Case


class Candidate(ChainMixin,manual_live.ManualLive):
    chain_enabled=True


def run(job):
    case,i,seed,ctrl=job
    base=Candidate if ctrl=='candidate' else getattr(import_module(ctrl.split(':')[0]),ctrl.split(':')[1])
    records=[]
    last_guard=[]
    world=[]
    class Audit(base):
        def command(self):
            before=self.button.count
            obs=self.support
            airborne,landed,ready=obs.airborne,obs.landed,obs.ready
            out=super().command()
            if self.button.count>before and self.event=='REBOUND':
                records.append(dict(previous_hop=before,airborne=bool(airborne),loaded=bool(landed),
                                    flat_ready=bool(ready),held=bool(self.button.repeat and self.button.down),
                                    loaded_ms=round(1000*self.footing.loaded*self.p.m.opt.timestep,3)))
            return out
        def tick(self):
            if not world:world.append((type(self.p).__name__,len(self.p.surfaces) if self.p.field else 2))
            result=super().tick()
            last_guard[:]=[bool(self.guard)]
            return result
    with patch.object(manual_live,'ManualLive',Audit):
        r=trial((case,i,seed))
    r['rebound']=records
    r['arena'],r['surfaces']=world[0]
    r['guard_end']=last_guard[-1]
    if last_guard[-1]:r['fail'].append('guard_end')
    if records:
        starts=r['starts_s']
        # No excluded first-hop body/face contact or synthetic bounce.
        for rec in records:
            n=rec['previous_hop']
            if (not n or n>=len(starts) or n>len(r['arcs']) or not rec['airborne']
                    or not rec['held'] or not rec['loaded'] or rec['loaded_ms']<5.
                    or r['arcs'][n-1]['both_s'] is None
                    or r['arcs'][n-1]['both_s']>starts[n]-.01):
                r['fail'].append('premature')
        # V4 records the final BALANCED event twice when a hop is dynamic.
        # Keep only the first sample after the second launch; unlike the V4
        # bookkeeping this is not a declaration of static balance on hop one.
        r['balanced_s']=[t for t in r['balanced_s'] if t>starts[-1]][:1]
        if (len(starts)==case.hops==2 and len(records)==1 and r['balanced_s']
                and r['event']=='BALANCED' and r['phase']=='DRIVE' and 'recovery' in r['fail']):
            r['fail'].remove('recovery')
        if not r['balanced_s'] and 'recovery' not in r['fail']:
            r['fail'].append('recovery')
    r['ok']=not r['fail']
    return r


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--controller',default='manual_v5:ManualV5')
    p.add_argument('--tag',default='chain5_routes')
    p.add_argument('--seed',type=int,default=38618)
    p.add_argument('--extra',type=int,default=0,help='new seeds per key timing, no nominal samples')
    p.add_argument('--workers',type=int,choices=(1,2,3),default=3)
    p.add_argument('--controls',action='store_true')
    args=p.parse_args()
    jobs=[]
    for c in (*cases(True),*extra_cases()):
        if c.course!='T' or c.hops!=2 and not args.controls:continue
        for i in (range(1,args.extra+1) if args.extra else range(4 if c.gap==.56 else 3)):
            jobs.append((c,i,args.seed,args.controller))
    if args.controls:
        jobs.extend((Case('flat-hold',speed=2.,drive_ticks=k,hops=2),0,args.seed,args.controller)
                    for k in [57,59,60,61,62,63,64,65])
    rows=[]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        for r in pool.map(run,jobs):
            rows.append(r)
            print(r['label'],r['seed'],r['actual_gap'],r['starts_s'],r['balanced_s'],r['fail'],r['peak_tilt'],
                  r['final_xy'],r['rebound'],flush=True)
    summary={}
    for name in dict.fromkeys(r['label'] for r in rows):
        g=[r for r in rows if r['label']==name]
        summary[name]=dict(passed=sum(r['ok'] for r in g),count=len(g),
                           dynamic=sum(bool(r['rebound']) for r in g),
                           failures=dict(Counter(k for r in g for k in r['fail'])))
    print(summary)
    path=ROOT/f'results/{args.tag}.json'
    path.write_text(json.dumps(dict(options=vars(args),summary=summary,rows=rows),indent=2,allow_nan=False))

if __name__=='__main__':main()
