"""Export actual DRIVE observations for a host-only X-CUBE-AI check."""
import argparse
import json
import numpy as np
import torch
from drive import ROOT, selected, Drive
from driver6 import Driver6
from check_drive6 import cases,setup
from explore6 import candidate

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--v61',action='store_true')
    v61=parser.parse_args().v61
    model=candidate(ROOT/('rl/drive61.json' if v61 else 'rl/drive6.json'))
    dest=ROOT/'results'/('st61_final' if v61 else 'st6_'+model.parent.name.split('_')[-1]+model.stem.split('_')[-1])
    dest.mkdir(parents=True,exist_ok=True)
    samples=[]
    for case in list(cases(False))[:8]:
        s=setup(case,model)
        for k in range(-case['wait_ticks'],146):
            if k==0:s.key('W')
            s.tick()
            if s.driver.using_trial and k>=80:
                samples.append(s.driver.obs.copy())
    net=Drive(model).net
    actor=Driver6().eval()
    ckpt=model.with_name(model.stem.replace('drive','checkpoint')+'.pt')
    if v61:
        from hashlib import sha256
        src=ROOT/'runs/rough61_b/drive_80.onnx'
        if sha256(src.read_bytes()).hexdigest()!=net.get_modelmeta().custom_metadata_map['source_sha256']:
            raise ValueError('Checkpoint and tagged graph mismatch')
        ckpt=src.with_name('checkpoint_80.pt')
    actor.load_state_dict(torch.load(ckpt,map_location='cpu',weights_only=True)['actor'])
    x=torch.tensor(np.stack(samples))
    with torch.no_grad():
        active=actor.gate(x).flatten().numpy()>0.
    chosen=[]
    for mask in (active,~active):
        ids=np.flatnonzero(mask)
        assert len(ids)>0
        chosen.extend(ids[np.linspace(0,len(ids)-1,min(len(ids),64),dtype=int)])
    x=x[chosen]
    y=actor(x).detach().numpy()
    ort=np.stack([net.run(None,{'observation':v.numpy()[None]})[0][0] for v in x])
    np.testing.assert_allclose(ort,y,atol=3e-5,rtol=1e-5)
    np.save(dest/'obs.npy',x.numpy())
    np.save(dest/'targets.npy',y)
    report=dict(samples=len(x),active=int(active[chosen].sum()),max_error=float(abs(ort-y).max()),
                model=str(model.relative_to(ROOT)))
    print(report)
    (dest/'fixtures.json').write_text(json.dumps(report,indent=2))

if __name__=='__main__':
    main()
