"""Ablate clearance and odometry tracking independently in an offline replay."""
from replay71 import *
from itertools import product
from concurrent.futures import ProcessPoolExecutor

def test(case):
    begin,h,cap=case
    def adjust(s,i):
        if i>=begin:
            if h:s.op.length=h
            if cap:
                d=s.driver
                d.ref=min(d.ref,s.p.d.qpos[s.p.qp[1::3]].mean()+cap/R)
    r=run(hook=adjust,start=37,extra=35)
    print(begin,h,cap,r['end'],r['peak_tilt'],r['ms'],r['peak'],r['guard'],r['tail_tilt'],flush=True)
    return dict(h=h,begin=begin,cap=cap,**r)

if __name__=='__main__':
    out=ROOT/'results/sweep71.json'
    if out.exists():raise FileExistsError(out)
    cases=[(37,h,c) for c in (0,.32) for h in (0,.22,.245,.27,.30)]
    cases+=[(k,.25,c) for k in (86,94,112,132) for c in (0,.32)]
    with ProcessPoolExecutor(2) as pool:
        rows=list(pool.map(test,cases))
    with out.open('x') as f:json.dump(rows,f,indent=2,allow_nan=False)
