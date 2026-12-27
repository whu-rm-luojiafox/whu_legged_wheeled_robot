"""Run the timing ablation on paired V6.2 holdout entries plus unseen lower decks."""
import json
from hashlib import sha256
from concurrent.futures import ProcessPoolExecutor
from probe_handoff63 import test,candidate,ROOT
from holdout62 import cases

def run(pair):
    model,c=pair
    return dict(c=c,orig=test(('base',model,c)),wait=test(('wait',model,c)))

if __name__=='__main__':
    path=ROOT/'results/probe_wait63.json'
    if path.exists():raise FileExistsError(path)
    model=candidate(ROOT/'rl/drive62.json')
    levels=(10,15,20,25,30,35)
    jobs=[]
    for c in cases():
        if c['height_cm']==-20:
            for h in levels:
                jobs.append((model,dict(c,scene=str(-h),height_cm=-h)))
    with ProcessPoolExecutor(6) as pool:
        pairs=list(pool.map(run,jobs))
    summary={}
    for h in levels:
        g=[r for r in pairs if r['c']['height_cm']==-h]
        a,b=([r[k]['metrics'] for r in g] for k in ('orig','wait'))
        summary[h]=dict(passed=[sum(r['ok'] for r in z) for z in (a,b)],
                        body=[sum(r['body'] for r in z) for z in (a,b)],
                        changed=sum(r['wait']['signals']['hold']>0 for r in g),
                        gained=sum(not x['ok'] and y['ok'] for x,y in zip(a,b)),
                        lost=sum(x['ok'] and not y['ok'] for x,y in zip(a,b)))
        print(h,summary[h])
    with path.open('x') as fp:
        json.dump(dict(sha256=sha256(model.read_bytes()).hexdigest(),pairs=pairs,summary=summary),fp,indent=2,allow_nan=False)
