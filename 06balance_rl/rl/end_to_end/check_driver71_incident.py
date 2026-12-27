"""V7 drive weight ablations only, using recorded F key edges without assistance."""
import json
from hashlib import sha256
import argparse
from drive import ROOT,Drive,selected
from drive6_runtime import trial_drive
from explore7 import Preview7
from replay71 import run,CONTACT

def simulate():
    preview=Preview7()
    paths=[preview.model]+[ROOT/f'runs/rough71_{k}/combo_{it}.onnx'
                         for k,steps in [('a',(20,40,60)),('b',(20,40))] for it in steps]
    s=preview.controller('F',31)
    results=[]
    for path in paths:
        # Reuse the scene mesh but always create a fresh H5 and route state.
        s.driver=Drive(selected())
        s.driver=trial_drive(s,path)
        r=run(s=s,start=37)
        results.append(dict(model=str(path.relative_to(ROOT)),sha256=sha256(path.read_bytes()).hexdigest(),**r))
        print(path.name,path.parent.name,r['ms'],r['peak'],r['guard'],r['tail_tilt'],r['end'],r['clean'],flush=True)
    return results


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--tag',required=True)
    args=parser.parse_args()
    dest=ROOT/f'results/drive71_incident_{args.tag}.json'
    if dest.exists():raise FileExistsError(dest)
    rows=simulate()
    with dest.open('x') as f:
        json.dump(dict(source=sha256(CONTACT.read_bytes()).hexdigest(),start=37,rows=rows),f,indent=2,allow_nan=False)
