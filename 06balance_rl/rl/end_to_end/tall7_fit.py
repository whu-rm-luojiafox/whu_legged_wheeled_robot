"""Small-signal identification for high-posture acceleration after preloading."""
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from unittest.mock import patch
import numpy as np
import json
from drive import ROOT
from bank7 import approach
from manual7 import Stroke
from explore7 import Preview7
from pitch7 import features

preview=lru_cache(None)(Preview7)

def evaluate(job):
    h,t,action=job
    s=approach(preview(),h,t,False,8813)
    s.paired_trim=False
    p=s.p
    x=[]
    orig=Stroke.target
    def execute(a,s):
        k=a.k-a.prefix
        if k==0:x.append(features(s))
        cmd=orig(a,s)
        if 0<=k<4:
            cmd[1::3]+=action
        return cmd
    s.key('7')
    s.key('7',False)
    with patch.object(Stroke,'target',execute):
        for i in range(40):
            s.tick()
            if s.index==12:break
    return [h,t,s.stroke.prefix,x[0].tolist(),float(p.d.xmat[p.base,6]),float(p.d.qvel[4]),float(p.d.qvel[0]),s.stroke.pitch_trim]

if __name__=='__main__':
    dst=ROOT/'results/tall7_sensitivity.json'
    if dst.exists():raise FileExistsError(dst)
    jobs=[(h,t,g) for h in (.311,.32,.33,.34) for t in range(29,67,3) for g in (0.,1.5,-1.5)]
    with ProcessPoolExecutor(6) as pool:
        rows=list(pool.map(evaluate,jobs))
    with dst.open('x') as f:json.dump(rows,f,indent=1)
    for j in range(0,len(rows),3):
        a,b,c=rows[j:j+3]
        print(*a[:3],np.round(a[4:],3),np.round((np.array(b[4:])-c[4:])/3,3))
