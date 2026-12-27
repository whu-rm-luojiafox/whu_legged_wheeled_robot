"""Test alternative loaded stroke feedback on an independent timing grid."""
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
import json
import numpy as np
from audit7 import test
from drive import ROOT
from tune_pitch7 import view
from pitch7 import gains,features,trim
from stroke7 import planned
import manual7

def check(args):
    h,t,gain=args
    s=view().controller('1',62740)
    s.paired_trim=False
    data=[]
    def feedback(s):
        y=trim(s)
        if s.mode==1:
            row=gains()[f'{s.mode}:{s.stroke.prefix}']
            raw=float(np.dot(features(s)-row['mean'],row['coef'])+row['offset'])
            y=np.clip(raw*gain,-6.4,6.4)
        elif s.mode==2 and gain!=4:
            y-=gain
        data.append(y)
        return y
    def plan(m,h,v,**kw):
        if gain==4 and m==2:
            a=planned(m,h,2.2,**kw)
            a[0:,1::3]+=(v-2.2)/manual7.R
            return a
        return planned(m,h,v,**kw)
    with patch.object(manual7,'planned',plan),patch.object(manual7,'trim',feedback):
        r=test(s,h,t,2)
    return dict(**r,gain=gain,trim=data,ok=bool(not r['guard'] and not r['body'] and r['balanced']))

if __name__=='__main__':
    dest=ROOT/'results/sweep_pitch7.json'
    if dest.exists():raise FileExistsError(dest)
    jobs=[(h,t,g) for h in (.32,.34) for t in (30,36,42,45,50,58,63) for g in (1.,1.45,1.9)]
    jobs+=[(h,t,g) for h in (.17,.19,.20) for t in (105,120,145,158) for g in (0.,.6,1.2,4)]
    with ProcessPoolExecutor(5) as pool:rows=list(pool.map(check,jobs))
    with dest.open('x') as f:json.dump(rows,f,indent=2,allow_nan=False,default=float)
    for h in sorted(set(x[0] for x in jobs)):
        for g in sorted(set(x[2] for x in jobs if x[0]==h)):
            cases=[r for r in rows if r['h']==h and r['gain']==g]
            print(h,g,sum(r['ok'] for r in cases),[(r['drive_ticks'],np.round(r['trim'][0],2)) for r in cases if not r['ok']])
