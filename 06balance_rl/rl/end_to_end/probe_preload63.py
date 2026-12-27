"""Offline V6.2 ablations. Keep physical dynamics continuous and use only keyboard events."""
import json
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
from hashlib import sha256
import numpy as np
import drive
from drive import ROOT
from manual_live import ManualLive
from probe_height63 import run,preview,HEIGHTS

def test(job):
    workflow,leg,route=job
    original=ManualLive.drive_tick
    ready=ManualLive.launch_mode
    slew=drive.slew
    def decision(s):
        if workflow!='no_ref_check':return ready(s)
        ref=s.op.height
        try:
            s.op.height=.22
            return ready(s)
        finally:
            s.op.height=ref
    def driver(s):
        if s.phase!='PRELOAD' or workflow=='no_ref_check':return original(s)
        def changed(value,target,low,high,step):
            if low==.17 and high==.34 and step==.0015:step*=int(workflow)
            return slew(value,target,low,high,step)
        with patch.object(drive,'slew',changed):
            return original(s)
    with patch.object(ManualLive,'drive_tick',driver),patch.object(ManualLive,'launch_mode',decision):
        return dict(variant=workflow,**run((leg,route,31)))

if __name__=='__main__':
    out=ROOT/'results/probe_preload63.json'
    if out.exists():raise FileExistsError(out)
    variants=('1','2','4','no_ref_check')
    tasks=[(v,h,r) for v in variants for r in ('cruise','ramp','T') for h in HEIGHTS]
    with ProcessPoolExecutor(4) as pool:rows=list(pool.map(test,tasks))
    for v in variants:
        for r in ('cruise','ramp','T'):
            g=[c for c in rows if c['variant']==v and c['route']==r]
            print(v,r,[c['action_ms'] for c in g],sum(c['clean_recovery'] for c in g),
                  sum(c['body_ms'] is not None for c in g),flush=True)
    report=dict(sha256=sha256(preview().model.read_bytes()).hexdigest(),
        meaning='1, 2 and 4 are PRELOAD-only height slew multipliers. no_ref_check ignores the ramp reference only during launch_mode. Single tap, seed 31. T diagnostics are single hops only.',rows=rows)
    with out.open('x') as fp:json.dump(report,fp,indent=2,allow_nan=False)
