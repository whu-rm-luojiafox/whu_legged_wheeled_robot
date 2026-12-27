"""Offline model selection only. Does not switch any live policy."""
import json
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import onnxruntime as ort
import manual_v5
from check_drop5 import fieldtest
from replay_descent5 import run
from drive import ROOT

@lru_cache(None)
def load(k):
    opts=ort.SessionOptions()
    opts.intra_op_num_threads=1
    return ort.InferenceSession(str(ROOT/f'runs/drop05/step_{k}.onnx'),opts,providers=['CPUExecutionProvider'])

def measure(job):
    k,case=job
    manual_v5.drop_policy=lambda:load(k)
    return fieldtest((5,*case)) if case else run(manual_v5.ManualV5)

if __name__=='__main__':
    results={}
    cases=[(h,a,s) for ang,seeds in [((0,12),(31,38619,38620)),((-12,7),(62117,62118,62119,62120))]
        for a in ang for h in (.18,.22,.28) for s in seeds]
    with ProcessPoolExecutor(3) as pool:
        for k in (100,120,140,160):
            inc,*rows=pool.map(measure,[(k,c) for c in [None,*cases]])
            stats=dict(body=sum(r['body'] for r in rows),guard=sum(r['guard'] for r in rows),
                       high=sum(r['end']>6. for r in rows),repeat=sum(r['triggers']>1 for r in rows))
            print(k,inc,stats,flush=True)
            results[k]=dict(stats=stats,incident=inc,rows=rows)
            (ROOT/'results/drop5_selection.json').write_text(json.dumps(results,indent=1))
