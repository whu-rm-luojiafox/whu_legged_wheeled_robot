"""Paired timing and delay cost of a candidate tighter cruise envelope."""
import json
from unittest.mock import patch
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from manual7 import ManualV7,CRUISE
from drive import ROOT,R
from check_timing7 import run,summary

def check(case):
    item,strict=case
    orig=ManualV7.custom_mode
    def mode(s):
        value=orig(s)
        if not strict and s.wait7=='boost settling':
            return CRUISE
        if value==CRUISE and s.op.speed>2.1 and strict:
            wheel=R*s.p.d.qvel[s.p.qv[1::3]].mean()
            if s.p.d.xmat[s.p.base,6]>.015 or abs(wheel-s.op.speed)>.09:
                return None
        return value
    with patch.object(ManualV7,'custom_mode',mode):
        return run((*item,False))

if __name__=='__main__':
    dest=ROOT/'results/boost7.json'
    if dest.exists():raise FileExistsError(dest)
    rng=np.random.default_rng(7359820)
    extra=[(h,int(rng.integers(84,137)),'shift',int(rng.integers(100000,999999))) for h in range(17,35) for _ in range(3)]
    inputs=[(r['requested_cm'],r['drive_ticks'],'shift',r['seed']) for r in
         json.loads((ROOT/'results/timing7_blind.json').read_bytes())['rows'] if r['route']=='shift']
    jobs=[(case,strict) for case in inputs+extra for strict in (False,True)]
    with ProcessPoolExecutor(5) as pool:
        rows=list(pool.map(check,jobs))
    with dest.open('x') as f:
        json.dump(rows,f,indent=2,allow_nan=False)
    for group in [rows[:72],rows[72:]]:
        for i in range(2):
            subset=group[i::2]
            print(summary(subset),max(r['action_ms'] for r in subset))
        print([(r['requested_cm'],r['drive_ticks'],r['action_ms'],s['action_ms'],r['clean_recovery'],s['clean_recovery']) for r,s in zip(group[::2],group[1::2]) if r['action_ms']!=s['action_ms']])
