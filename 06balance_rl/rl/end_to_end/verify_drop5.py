"""CPU numeric parity on the H5 handoff bank across all 11 descent phases."""
import hashlib,json
import numpy as np
import torch
from torch import nn
from drive import ROOT,selected
from manual_v5 import drop_policy
from drop_features5 import IDX,SCALE,LIMIT,STEPS,WIDTH,features,correction

def check():
    cfg=json.loads((ROOT/'rl/drop5.json').read_text())
    net=drop_policy()
    path=ROOT/cfg['path']
    with np.load(ROOT/'runs/drop5_bank.npz') as bank:
        assert bank['drive_hash'].item()==hashlib.sha256(selected().read_bytes()).hexdigest()
        frames=bank['history'].astype(np.float32)
    model=nn.Sequential(nn.Linear(WIDTH,48),nn.Tanh(),nn.Linear(48,32),nn.Tanh(),nn.Linear(32,6))
    model.load_state_dict(torch.load(path.with_suffix('.pt'),weights_only=True,map_location='cpu'))
    model.eval()
    src=torch.from_numpy(frames)
    scaled=(src[:,:,IDX]*torch.from_numpy(SCALE)).clamp(-4.,4.).flatten(1)
    stats=[]
    with torch.inference_mode():
        for k in range(STEPS):
            basis=2*torch.eye(STEPS)[k].expand(len(src),-1)
            x=torch.cat((basis,scaled,src[:,-1,16:18]*.5),1)
            y=model(x).tanh()
            c,e,w,r,b,t=(y*torch.from_numpy(LIMIT)*min(1.,(STEPS-k)/3)).unbind(1)
            targets=torch.stack((c+e+r+b,w+t,c-e+r-b,c+e-r-b,w-t,c-e-r+b),1)
            obs=np.stack([features(f,k) for f in frames])
            output=np.stack([net.run(['correction'],{'proprio':f[None]})[0][0] for f in obs])
            actual=np.stack([correction(v,k) for v in output])
            stats.append([np.max(np.abs(a.numpy()-b)) for a,b in ((x,obs),(y,output),(targets,actual))])
    peak=np.max(stats,axis=0)
    assert np.all(peak<=[1e-6,2e-6,2e-5]),peak
    res=dict(samples=len(frames)*STEPS,phases=STEPS,max_input=float(peak[0]),max_output=float(peak[1]),
             max_delta=float(peak[2]),sha256=cfg['sha256'],bytes=path.stat().st_size)
    print(res)
    (ROOT/'results/drop5_parity.json').write_text(json.dumps(res,indent=2))
if __name__=='__main__':check()
