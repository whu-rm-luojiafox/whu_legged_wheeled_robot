"""Paired comparison of pitch correction gains at the loaded extension."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import json
from unittest.mock import patch
from drive import ROOT
from bank7 import approach
from explore7 import Preview7
from manual7 import Stroke
from audit7 import test
from pitch7 import trim
import numpy as np

view=lru_cache(None)(Preview7)
def run(args):
    h,t,boost,moving,release,gain=args
    v=view()
    s=v.controller('1',6201)
    s.pitch_feedback=False
    s.paired_trim=False
    original=Stroke.target
    offsets=[]
    def control(a,s):
        if a.k==a.prefix+4:
            a.test7=trim(s)
            offsets.append(a.test7)
        action=original(a,s)
        if a.k>a.prefix+4:action[1::3]+=gain*a.test7
        return action
    if boost:s.key('SHIFT')
    with patch.object(Stroke,'target',control):
        r=test(s,h,t,release,adjust=moving)
    return dict(**r,gain=gain,boost=boost,trim=offsets,ok=bool(not r['guard'] and not r['body'] and r['balanced']))

def jobs():
    for h in (.17,.20,.26,.30,.34):
        for t in (0,37,46,55,105,118,147):
            yield h,t,False,None,2
        yield h,126,True,None,2
    for h,key in [(.18,'X'),(.23,'X'),(.28,'C'),(.34,'C')]:
        for t in (0,46,118):
            yield h,t,False,key,2

if __name__=='__main__':
    dest=ROOT/'results/tune_pitch7.json'
    if dest.exists():raise FileExistsError(dest)
    with ProcessPoolExecutor(6) as pool:
        rows=list(pool.map(run,[(*j,g) for j in jobs() for g in (0.,.65,1.)]))
    with dest.open('x') as f:json.dump(rows,f,indent=2,allow_nan=False,default=float)
    for i in range(0,len(rows),3):
        a,b,c=rows[i:i+3]
        if not all(x['ok'] for x in (a,b,c)):
            print(a['h'],a['drive_ticks'],a['adjust'],a['trim'],a['ok'],b['ok'],c['ok'])
    print([sum(r['ok'] for r in rows[j::3]) for j in range(3)])
