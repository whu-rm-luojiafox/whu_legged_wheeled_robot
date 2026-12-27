"""Choose a compact velocity-matched takeoff on physical flat-ground roll-ins."""
import json
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
import stroke7
from check_launch7 import run, ROOT


def experiment(job):
    h,n,seed=job
    lib=json.loads((ROOT/'runs/fast7.json').read_bytes())
    with patch('manual7.planned',lambda m,h,v,**kw: stroke7.planned(m,h,v)), patch.object(
            stroke7,'library',lambda:lib),patch.object(stroke7,'length',lambda _:n):
        return dict(prefix=n,**run((h,'shift',seed,'runs/launch7_b/step_40.onnx',1.)))


if __name__=='__main__':
    dest=ROOT/'results/compact7.json'
    if dest.exists():raise FileExistsError(dest)
    jobs=[(h,n,seed) for seed in (31,7013) for n in (0,2,6) for h in range(17,22)]
    with ProcessPoolExecutor(4) as pool:rows=list(pool.map(experiment,jobs))
    for n in (0,2,6):
        print(n,[(r['requested_cm'],r['clean_recovery'],r['lift_ms']) for r in rows if r['prefix']==n])
    with dest.open('x') as f:json.dump(rows,f,indent=2)
