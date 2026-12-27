"""Feed actual launch observations to ONNX, PyTorch and X-CUBE-AI host C."""
from pathlib import Path
import subprocess, argparse, json
from hashlib import sha256
import numpy as np
import torch
from train_step import make_net
from drive import ROOT
from explore7 import Preview7
from stroke7 import NIN


def validate(preview,dest,exe):
    samples=[]
    for h in (.17,.19,.20,.24,.26,.29,.32,.34):
        for wait in (0,46,112):
            s=preview.controller('1',713)
            s.op.length=h
            for i in range(-170,wait):
                if i==0:s.key('W')
                s.tick()
            s.key('7')
            s.key('7',False)
            for i in range(70):
                s.tick()
                a=s.stroke
                if a is not None and a.k:
                    samples.append((a.obs.copy(),a.trace))
                    if a.k>=len(a.path):break
    x,y=[np.array(v,np.float32) for v in zip(*samples)]
    assert x.shape[1]==NIN and y.shape[1]==3 and len(x)>150
    net=make_net(NIN,3)
    net.load_state_dict(torch.load(preview.actor.with_suffix('.pt'),map_location='cpu',weights_only=True))
    with torch.no_grad():expected=net(torch.from_numpy(x)).tanh().numpy()
    np.testing.assert_allclose(y,expected,atol=2e-5,rtol=0)
    np.save(dest/'obs.npy',x)
    np.save(dest/'targets.npy',y)
    with (dest/'validate.log').open('wb') as log:
        subprocess.run([exe,'validate','--target','stm32f4','-O','time','-m',preview.actor,
                        '-vi','obs.npy','-vo','targets.npy','-w','host','-o','validate'],
                       check=True,cwd=dest,stdout=log,stderr=subprocess.STDOUT)
    z=np.load(dest/'validate/network_val_c_outputs_1.npy').reshape(y.shape)
    np.testing.assert_allclose(z,y,atol=2e-5,rtol=0.)
    result=dict(sha256=sha256(preview.actor.read_bytes()).hexdigest(),samples=len(x),
                torch_vs_ort_max_abs=float(abs(y-expected).max()),host_c_vs_ort_max_abs=float(abs(y-z).max()))
    print(result)
    (dest/'comparison.json').write_text(json.dumps(result,indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--exe',type=Path,required=True)
    parser.add_argument('--tag',default='st7')
    parser.add_argument('--experiment',type=Path)
    args=parser.parse_args()
    path=ROOT/'results'/args.tag
    path.mkdir(exist_ok=False)
    preview=Preview7(experiment=(ROOT/args.experiment,1.)) if args.experiment else Preview7()
    validate(preview,path,args.exe)
