"""Compare the two finalists on the deck with different approach angles and heights."""
import json
from concurrent.futures import ProcessPoolExecutor
from compare_drop5 import measure
from check_drop5 import fieldtest
from drive import ROOT

if __name__=='__main__':
    cases=[(h,a,k) for h in (.19,.24,.27) for a in (-18,-6,10,17) for k in (75826,75827)]
    out={}
    with ProcessPoolExecutor(3) as pool:
        for k in (4,100,160):
            if k==4:rows=list(pool.map(fieldtest,[(4,*case) for case in cases]))
            else:rows=list(pool.map(measure,[(k,case) for case in cases]))
            stats=dict(body=sum(r['body'] for r in rows),guard=sum(r['guard'] for r in rows),
                high=sum(r['end']>6. for r in rows),repeat=sum(r['triggers']>1 for r in rows))
            print(k,stats,flush=True)
            out[k]=dict(stats=stats,rows=rows)
            (ROOT/'results/drop5_validation.json').write_text(json.dumps(out,indent=1))
