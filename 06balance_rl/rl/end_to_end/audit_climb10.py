"""Re-run identical operator commands on V9 and V10 under the same chassis geometry."""
import os
os.environ['CUDA_VISIBLE_DEVICES']='-1'
os.environ['OMP_NUM_THREADS']='1'
os.environ['OPENBLAS_NUM_THREADS']='1'
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from collections import defaultdict
from contextlib import nullcontext
from dataclasses import replace
from functools import lru_cache
from hashlib import sha256
import json
from unittest.mock import patch
import numpy as np
import audit_climb9 as ac
import runtime9
import climb10
from drive import ROOT

def context(legacy):
    if legacy is True:return nullcontext()
    from geometry10 import geometry
    return geometry('guides' if legacy=='guides' else 'split')

def variant(cli):
    opts=cli.add_mutually_exclusive_group()
    opts.add_argument('--legacy',action='store_true')
    opts.add_argument('--guides',action='store_const',const='guides',dest='legacy')

@lru_cache(None)
def config(drive):
    model=runtime9.Model.checked()
    return replace(model,drive=ROOT/drive) if drive else model

def model_name(model):
    return model.climb.relative_to(ROOT/'runs').as_posix()

def create(case,legacy,drive,diagnose=False):
    model=config(drive)
    with context(legacy),patch.object(ac,'attach',lambda s,actor:runtime9.install(s,model,diagnose)):
        s=ac.scenario(case,model_name(model),model.drive)
    return s

def audit(case,candidate,legacy=False,drive=None,f_after_w=None):
    model=config(drive)
    by_part=defaultdict(float)
    stats={'first_face':None,'trigger_s':None,'early':False,'f_s':None}
    tap=ac.tap
    def authorize(s,key):
        if key!='F' or f_after_w is None:
            if key=='F':stats['f_s']=float(s.p.d.time)
            return tap(s,key)
        # Moving approach. Defer the same F key press until W has been held
        # for a specified number of control ticks, regardless of robot pose.
        tick=s.tick
        elapsed=0
        def moving():
            nonlocal elapsed
            if 'W' in s.op.held:
                if elapsed==f_after_w:
                    stats['f_s']=float(s.p.d.time)
                    tap(s,key)
                    s.tick=tick
                elapsed+=1
            return tick()
        s.tick=moving
    for g in ['roller','other']:
        stats.update({g+'_peak_N':0.,g+'_ms':0.,g+'_Ns':0.})
    def install(s,actor):
        if legacy=='guides':
            assert s.p.m.nq==29 and s.p.m.nv==28
            assert sum(s.p.m.geom(i).name.startswith('roller_') for i in range(s.p.m.ngeom))==8
        runtime9.install(s,model,True)
        if candidate:climb10.attach(s,ROOT/candidate)
        tick=s.tick
        def measure():
            out=tick()
            book=s.trace9
            if book.wheel_faces and stats['first_face'] is None:stats['first_face']=float(s.p.d.time)
            if s.perch.start is not None:stats['trigger_s']=s.perch.start
            if getattr(s.perch.actor,'early',False):stats['early']=True
            loaded={}
            for pair in book.pairs.values():
                part=book.alias.get(pair['geom'],pair['geom'])
                impulse=sum(pair['normal_n'])*book.dt
                by_part[part]+=impulse
                g='roller' if part.startswith('roller_') else 'other'
                stats[g+'_peak_N']=max(stats[g+'_peak_N'],pair['peak_n'])
                stats[g+'_Ns']+=impulse
                loaded.setdefault(g,set()).update(j for j,v in enumerate(pair['normal_n']) if v>0.)
            for g,steps in loaded.items():stats[g+'_ms']+=len(steps)*book.dt*1000
            return out
        s.tick=measure
    with context(legacy),patch.object(ac,'attach',install):
        if case is None:return ac.controls(model_name(model),model.drive)
        with patch.object(ac,'tap',authorize):
            row=ac.evaluate(case,model_name(model),model.drive)
    row.update(stats,actor=candidate or 'v9',by_part_Ns={k:round(v,4) for k,v in by_part.items()})
    if abs(sum(by_part.values())-row['impulse_Ns'])>.002:raise AssertionError('Impulse trace mismatch')
    return row

def summarize(rows):
    out=ac.summary(rows)
    out['contact_episodes']=out.pop('contact_ms')
    out['early_handoffs']=sum(r['early'] for r in rows)
    out['median_Ns']=round(float(np.median([r['impulse_Ns'] for r in rows])),3)
    out['median_peak_N']=round(float(np.median([r['peak_N'] for r in rows])),2)
    out['p95_peak_N']=round(float(np.percentile([r['peak_N'] for r in rows],95)),2)
    out['mean_ms']=round(float(np.mean([r['contact_ms'] for r in rows])),3)
    out['mean_Ns']=round(float(np.mean([r['impulse_Ns'] for r in rows])),3)
    for g in ['roller','other']:
        out[g+'_contact_episodes']=sum(r[g+'_ms']>0 for r in rows)
        out[g+'_peak_N']=round(max(r[g+'_peak_N'] for r in rows),2)
        for unit in ['ms','Ns','peak_N']:
            out[g+'_mean_'+unit]=round(float(np.mean([r[g+'_'+unit] for r in rows])),3)
    out['part_episodes']={k:sum(k in r['by_part_Ns'] for r in rows) for k in sorted({g for r in rows for g in r['by_part_Ns']})}
    out['mean_part_Ns']={k:round(float(np.mean([r['by_part_Ns'].get(k,0.) for r in rows])),4) for k in out['part_episodes']}
    return out

def evaluate(job):
    return audit(*job)

if __name__=='__main__':
    cli=ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--models',nargs='+',default=['v9'])
    variant(cli)
    cli.add_argument('--n',type=int,default=0)
    cli.add_argument('--seed',type=int,default=702341)
    cli.add_argument('--drive')
    cli.add_argument('--f-after-w',type=int,choices=range(41),metavar='0..40')
    cli.add_argument('--short-approach',action='store_true',
                     help='Halve initial distance to the step for a low-preparation-time stress test.')
    cli.add_argument('--workers',type=int,choices=[1,2],default=1)
    args=cli.parse_args()
    dest=ROOT/f'results/climb10_{args.tag}.json'
    if not args.tag.isalnum() or dest.exists():raise FileExistsError(dest)
    test=list(ac.fresh(args.n,args.seed) if args.n else ac.cases())
    if args.short_approach:test=[(c[0],.5*c[1],*c[2:]) for c in test]
    report=dict(args=vars(args),drive=str(config(args.drive).drive.relative_to(ROOT)),sets={})
    for tag in args.models:
        path=None if tag=='v9' else tag
        controls=audit(None,path,args.legacy,args.drive)
        jobs=[(c,path,args.legacy,args.drive,args.f_after_w) for c in test]
        if args.workers==2:
            with ProcessPoolExecutor(2) as pool:rows=list(pool.map(evaluate,jobs))
        else:rows=list(map(evaluate,jobs))
        summary=summarize(rows)
        print(tag,{k:v for k,v in summary.items() if not isinstance(v,dict) or k=='ticks'},flush=True)
        report['sets'][tag]=dict(summary=summary,controls=controls,rows=rows,
                        sha256=sha256((ROOT/path).read_bytes()).hexdigest() if path else None)
    with dest.open('x') as f:json.dump(report,f,allow_nan=False,indent=2,default=float)
