"""Compare one captured incident plus nearby offsets. Never invoked from a viewer."""
import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
from incident61 import LOG, ROOT, evaluate

def run(job):
    path,x,y=job
    r=evaluate(path,x,y)
    r['clean']=bool(r['peak_n']==0. and not r['guard'] and 'guard' not in r['events']
                    and r['phase']=='DRIVE' and r['end_tilt']<=6)
    return r

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--model',required=True)
    a=parser.parse_args()
    path=ROOT/a.model
    key=sha256(path.read_bytes()).hexdigest()
    jobs=[(path,x,y) for x in (0.,-.06,-.03,.03,.06) for y in (0.,-.05,.05)]
    with ProcessPoolExecutor(3) as pool:
        rows=list(pool.map(run,jobs))
    out=dict(model=str(path),sha256=key,source_hash=sha256(LOG.read_bytes()).hexdigest(),
             criteria='Before the first manual disable: no body load, no guard, end DRIVE and tilt <=6 deg. One recorded approach, 14 synthetic translated starting poses.',
             clean=sum(r['clean'] for r in rows), body=sum(r['peak_n']>0 for r in rows),
             guards=sum('guard' in r['events'] for r in rows),rows=rows)
    print(key[:10],out['clean'],out['body'],out['guards'],rows[0],flush=True)
    with (ROOT/f'results/landing61_{key[:12]}.json').open('x') as f:
        json.dump(out,f,indent=2,allow_nan=False)
