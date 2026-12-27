"""T, same fixed timing suite across H5, V6 and V6.1."""
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
from hashlib import sha256
import json
import check_chain5_timing as suite
from drive import ROOT, selected
from drive6_runtime import trial_drive
from explore6 import candidate
from manual_v5 import ManualV5

def run(job):
    model,n,seed=job
    def create(*args,**kwargs):
        s=ManualV5(*args,**kwargs)
        s.driver=trial_drive(s,model)
        return s
    with patch.object(suite,'ManualV5',create):
        return suite.check((n,seed))

if __name__=='__main__':
    timing=[58,60,61,62,63,64,66]
    data={}
    with ProcessPoolExecutor(max_workers=4) as pool:
        for name,model in [('h5',selected()),('v6',candidate(ROOT/'rl/drive6.json')),
                           ('v61',candidate(ROOT/'rl/drive61.json'))]:
            jobs=[(model,n,seed) for n in timing for seed in range(69301,69305)]
            rows=list(pool.map(run,jobs))
            summary=dict(n=len(rows),passed=sum(r['ok'] for r in rows),
                     body=sum(r['body'] for r in rows),premature=sum('premature' in r['fail'] for r in rows))
            print(name,summary,flush=True)
            data[name]=dict(model=str(model),sha256=sha256(model.read_bytes()).hexdigest(),summary=summary,rows=rows)
    with (ROOT/'results/chain61_timing.json').open('x') as f:
        json.dump(data,f,indent=2,allow_nan=False)
